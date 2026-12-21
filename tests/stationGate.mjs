// Run from the project root with node tests/station.mjs. Use the application's
// own terrain and engine; serve the packaged terrain from disk for this test.
import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import {build} from 'esbuild';
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js';
import {Vector3,Raycaster,DoubleSide} from 'three';

const bundle=await build({stdin:{contents:[
  'terrainLoader','rsiEngine','station','lidarScanner','stationGate',
].map(name=>"export * from './src/sim/"+name+"';").join('\n'),resolveDir:process.cwd()},
  bundle:true,format:'esm',platform:'node',write:false});
const {fitStationGate,loadWild1kmTerrain,RsiSimulationEngine,LivoxMid360Scanner,stationHit,bodyRadius}=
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


for(const open of [false,true]){
 const t=await loadWild1kmTerrain('wild_A',open);
 const {scene}=await new GLTFLoader().parseAsync(await (await fetch('/assets/substations/A.glb')).arrayBuffer(),'');
 fitStationGate(scene,open);
 scene.traverse(o=>{if(o.isMesh)o.material.side=DoubleSide});
 for(const h of [.35,.76,1.22,1.67,2.25]){
  for(let n=-30;n<=30;n++){
    const ray=new Raycaster(new Vector3(n/10,h,35),new Vector3(0,0,-1),0,5);
    const hit=ray.intersectObject(scene,true)[0];
    if(open)assert.ok(!hit, JSON.stringify([n,h,hit?.object.name,hit?.point]));
    if(!open&&n===0&&h===.76)assert.ok(hit,'closed latch');
  }
 }
 for(const x of [158.4,160,161.6]){
   const hit=stationHit(t.station,x,-65,x,-59.8,.5);
   assert.equal(hit?.part,open?undefined:'关闭的大门');
   const e=engine(t,'go2',[x,-65],[x,-59.8],1);
   if(open)run(t,e);
   else {e.start();assert.equal(e.getSnapshot().status,'stopped_blocked')}
 }
 if(open)for(const sign of [-1,1]){
    const hit=stationHit(t.station,160,-63,160+sign*5,-63,0);
    assert.equal(hit?.part,'外开门扇');
    assert.ok(Math.abs(hit.fraction*5-3.17)<1e-5);
    const ray=new Raycaster(new Vector3(0,.82,33),new Vector3(sign,0,0),0,4);
    assert.ok(Math.abs(ray.intersectObject(scene,true)[0].distance-3.17)<.08);
 }
 console.log(open?'open':'closed','305 aperture rays, Go2 ×3 OK');
}
for(const id of ['wild_B','wild_C'])assert.deepEqual((await loadWild1kmTerrain(id,true)).station,(await loadWild1kmTerrain(id,false)).station)
