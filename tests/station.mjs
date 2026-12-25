// Run from the project root with node tests/station.mjs. Use the application's
// own terrain and engine; serve the packaged terrain from disk for this test.
import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import {build} from 'esbuild';
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js';
import {Vector3,Raycaster,DoubleSide} from 'three';

const bundle=await build({stdin:{contents:[
  'terrainLoader','rsiEngine','station','lidarScanner',
].map(name=>"export * from './src/sim/"+name+"';").join('\n'),resolveDir:process.cwd()},
  bundle:true,format:'esm',platform:'node',write:false});
const {loadWild1kmTerrain,RsiSimulationEngine,LivoxMid360Scanner,stationHit,bodyRadius}=
  await import('data:text/javascript;base64,'+Buffer.from(bundle.outputFiles[0].contents).toString('base64'));
globalThis.self=globalThis;
globalThis.createImageBitmap=async()=>({width:1,height:1});
const fetchBlob=globalThis.fetch;
globalThis.fetch=async url=>url.startsWith('blob:')?fetchBlob(url):new Response(readFileSync('public'+url));

function engine(t,robotId,start,goal,speedMultiplier=4){
  const route={...t.tasks.splits.dev[0],start_xyz:[...start,0]};
  const terrain={...t,tasks:{...t.tasks,splits:{...t.tasks.splits,dev:[route]}}};
  return new RsiSimulationEngine(terrain,{sceneId:t.sceneId,robotId,routeId:route.route_id,
    customGoal:goal,speedMultiplier,dynamicObstacles:false,asyncLatencyNoise:false,
    slamId:'fast_livo2',mappingId:'coremem_dual',cameraMode:'follow'});
}
function validatePath(t,path,pad) {
  for(let i=1;i<path.length;i++) {
    const [x,y]=path[i-1],[a,b]=path[i];
    assert.equal(stationHit(t.station,x,y,a,b,pad),undefined,'path crosses wall');
  }
}
function run(t,e) {
  e.start();
  const s=e.getSnapshot();
  const r=bodyRadius[e.getConfig().robotId];
  validatePath(t,s.plannedPath,r);
  for(let i=0;i<1000 && s.status==='running';i++) {
    const [x,y]=s.poseGt;
    e.step(.1);
    assert.equal(stationHit(t.station,x,y,s.poseGt[0],s.poseGt[1],r),undefined);
  }
  assert.equal(s.status,'arrived',JSON.stringify([s.status,s.statusMessage,s.poseGt]));
  assert.equal(s.collisionCount,0);
  return s;
}

for(const key of 'ABC') {
  const t=await loadWild1kmTerrain('wild_'+key);
  const {scene}=await new GLTFLoader().parseAsync(await (await fetch('/assets/substations/'+key+'.glb')).arrayBuffer(),'');
  scene.updateMatrixWorld(true);
  scene.traverse(o=>{if(o.isMesh)o.material.side=DoubleSide});
  const probes=[
    [114,-30,1,0,'围栏'],[206,-30,-1,0,'围栏'],[160,3,0,-1,'围栏'],
    [178,-64,0,1,'围栏'],[160,-64,0,1,'关闭的大门'],
    [165,-47,0,-1,'控制楼'],[135,-39,1,0,'防火墙'],
    [142,-34,0,-1,'变压器'],
  ];
  if(key==='C') probes.push([165,-24,1,0,'设备库']);
  if(key==='B') probes.push([160,-34,0,-1,'变压器']);
  for(const [x,y,dx,dy,part] of probes) {
    const hit=stationHit(t.station,x,y,x+dx*8,y+dy*8,0);
    assert.equal(hit?.part,part);
    const ray=new Raycaster(new Vector3(x-160,part==='变压器'?1.5:.75,-y-30),new Vector3(dx,0,-dy),0,8);
    const real=ray.intersectObject(scene,true)[0];
    assert.ok(real,part+' missing GLB surface');
    const delta=real.distance-hit.fraction*8;
    assert.ok(delta>=-.08&&delta<1.1,part+' offset '+delta);
    // Corrupt the controller's next target and force straight motion even
    // though a normal goal across the perimeter would be rejected.
    for (const robot of ['go2','go1_sss','hunter_se','g1']) {
      const e=engine(t,robot,[114,-30],[109,-30]);
      e.start();
      const s=e.getSnapshot();
      // Explicitly initialize both frames for this forced impact. Changing GT alone
      // must not reset the estimator or silently rotate the controller.
      const spawn=[x,y,t.station[0].z,Math.atan2(dy,dx)];
      e.setInitialPoses(spawn, [...spawn]);
      s.plannedPath=[[x,y,0],[x+dx*10,y+dy*10,0]];
      for(let k=0;k<40;k++)e.step(.1);
      assert.equal(s.status,'stopped_blocked',part+' '+robot+' '+s.poseGt);
      assert.equal(s.velocityMps,0);
      assert.equal(s.collisionCount,1);
      assert.ok(s.statusMessage.includes(part),s.statusMessage);
      const gap=hit.fraction*8-Math.hypot(x-s.poseGt[0],y-s.poseGt[1])-bodyRadius[robot];
      assert.ok(gap>=-1e-7&&gap<=.005001,JSON.stringify([part,robot,gap]));
    }
  }
  // Closed targets, opposite sides within the old 2.5 m arrival radius,
  // and goals inside a building must not be reported as success.
  for(const [from,to] of [[[114,-30],[121,-30]],[[115,-30],[117,-30]],
      [[160,-64],[160,-56]],[[165,-47],[165,-54]],[[160,-63],[160,-61.42]]]){
    const e=engine(t,'go2',from,to);
    e.start();e.step(.1);
    assert.equal(e.getSnapshot().status,'stopped_blocked');
    assert.equal(e.getSnapshot().pathLengthM,0);
    assert.equal(e.getSnapshot().plannedPath.length,0);
  }
  const retry=engine(t,'go2',[114,-30],[121,-30],1.5);
  retry.start();
  assert.equal(retry.getSnapshot().status,'stopped_blocked');
  retry.updateConfig({customGoal:[114,-18]});
  run(t,retry);
  const exterior=run(t,engine(t,'go2',[114,-30],[215,-30]));
  run(t,engine(t,'go1_sss',[114,-30],[215,-30]));
  const aisle=run(t,engine(t,'go2',[131,-50],[131,-10]));
  const building=run(t,engine(t,'go2',[150,-54],[170,-54]));
  if(process.env.STATION_REPORT_DIR) {
    const routes=[exterior,aisle,building].map(s=>({
      trace:[...s.gtPath,s.poseGt].map(([x,y])=>[x,y]),plan:s.plannedPath,
      status:s.status,collisions:s.collisionCount,
    }));
    writeFileSync(process.env.STATION_REPORT_DIR+'/'+key+'.json',JSON.stringify({
      key,boxes:t.station.map(b=>[b.stationPart,...b.rectXY]),routes,
    }));
  }
  const long=engine(t,'go2',[-350,-360],[440,150]).getSnapshot().plannedPath;
  assert.ok(long.length>2);
  validatePath(t,long,.5);
  // One frame can cross the entire fence even with both endpoints clear.
  assert.ok(stationHit(t.station,110,-30,210,-30,.5));
  assert.ok(stationHit(t.station,114,0,117,3,.5)); // diagonal corner
  assert.ok(!stationHit(t.station,114,0,117,3,0));
  assert.ok(!stationHit(t.station,110,-64,210,-64,.5));
  const scan=new LivoxMid360Scanner().scanTick(t,exterior,[113,-30,t.station[0].z+.6],0,0);
  assert.ok(scan.polarHits.some(h=>h.isObstacle&&Math.abs(h.angleRad)<1e-6&&Math.abs(h.distM-2.89)<.04));
  console.log(key,t.station.length,'colliders,',probes.length,'GLB probes,',4*probes.length,
    'forced stops, 5 blocked goals, 4 detours/aisles, retry, corner, long route & LiDAR OK');
}
assert.equal((await loadWild1kmTerrain('highlands_1km')).station,undefined);
console.log('Original terrain has no station collisions. PASS');
