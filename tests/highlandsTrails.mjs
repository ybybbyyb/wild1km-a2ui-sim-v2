import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {buildSync} from 'esbuild';

const code=buildSync({stdin:{resolveDir:process.cwd(),contents:
  ['terrainLoader','profiles','rsiEngine'].map(n=>"export * from './src/sim/"+n+"'").join(';')},
  bundle:true,write:false,format:'esm',platform:'node'}).outputFiles[0].contents;
const M=await import('data:text/javascript;base64,'+Buffer.from(code).toString('base64'));
globalThis.fetch=async url=>new Response(readFileSync('public'+url));
const t=await M.loadSceneTerrain('highlands_1km'),base=t.tasks.splits.dev[0];
const runs=[["steep0", -297.39868771482503, 88.2202703657714, -321.2336231859117, 73.52687555418572, 480], ["side0", -323.38627790919105, 236.96981125221305, -316.73118309370363, 264.1674161650886, 480], ["turn0", -460.4072263486519, -360.76911054590914, -454.6318127409594, -333.3712165089566, 480], ["gap25", 126.25, 368.5, 126.25, 347.5, 390], ["trunk", -210, -352.5, -214.5, -356, 100]];
for(const [name,x,y,gx,gy,budget] of runs){
  const route={...base,start_xyz:[x,y,M.sampleTerrainHeight(t,x,y)],
    goal_xyz:[gx,gy,M.sampleTerrainHeight(t,gx,gy)],initial_yaw_rad:Math.atan2(gy-y,gx-x),goal_distance_m:Math.hypot(gy-y,gx-x)};
  const sim=new M.RsiSimulationEngine({...t,tasks:{...t.tasks,splits:{...t.tasks.splits,dev:[route]}}},
    {sceneId:t.sceneId,robotId:'go2',routeId:route.route_id,slamId:'glam_submap_1km',mappingId:'3dgs_physics',
    onlineLocalMapping:true,rsiNavEnabled:true,rsiNavModuleId:'regime_cegis_54d',
    underlyingModules:M.createDefaultUnderlyingModules('regime_cegis_54d','ts_demo_template'),
    cameraMode:'follow',asyncLatencyNoise:false,dynamicObstacles:false,speedMultiplier:1.5,customGoal:[gx,gy]});
  const s=sim.getSnapshot();
  sim.start();
  let stall=0,peak=0,last=0,flips=0;
  for(let i=0;i<budget && s.status==='running';i++){
    sim.step(1/15);
    assert.equal(s.contactEventCount,0);
    assert.equal(s.maxPenetrationM,0);
    stall=s.velocityMps<.01?stall+1:0;peak=Math.max(peak,stall);
    const w=s.rsiNavState.chosenW;
    if(Math.abs(w)>.25){if(w*last<0)flips++;last=w}
  }
  if(name==='steep0'||name==='trunk'){
    assert.equal(s.status,'stopped_blocked');
    assert.equal(s.velocityMps,0);
    if (name==='trunk') {
      // Rejected at validation. No controller action is emitted.
      assert.equal(s.pathLengthM,0);
      assert.equal(s.rsiNavState.chosenV,undefined);
      assert.equal(s.rsiNavState.chosenW,undefined);
    } else {
      assert.equal(s.rsiNavState.chosenV,0);
      assert.equal(s.rsiNavState.chosenW,0);
    }
    const pose=[...s.poseGt];sim.step(.5);assert.deepEqual(s.poseGt,pose);
    if(name==='trunk')assert.equal(s.stepCount,0);
    else assert.ok(peak<=60 && flips<15);
  }else{
    assert.equal(s.outcome,'arrived_clean');
    if(name==='side0')assert.ok(peak<=6 && flips<=11);
  }
  console.log(name,s.status,s.stepCount,peak,flips);
}
