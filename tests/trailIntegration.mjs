// Run from the project root. No network, external bridge or plant commands.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {buildSync} from 'esbuild';
const bundle=buildSync({stdin:{resolveDir:process.cwd(),contents:
 ['terrainLoader','rsiEngine','profiles','onlinePerception','localLayers','trailGoal'].map(n=>"export * from './src/sim/"+n+"'").join(';')},
 platform:'node',bundle:true,write:false,format:'esm'});
const M=await import('data:text/javascript;base64,'+Buffer.from(bundle.outputFiles[0].contents).toString('base64'));
globalThis.fetch=async url=>new Response(readFileSync('public'+url));
const t=await M.loadSceneTerrain('highlands_1km');
const cfg={sceneId:t.sceneId,robotId:'go2',routeId:t.tasks.splits.dev[0].route_id,
  slamId:'ekf_odom_lidar_2d',mappingId:'3dgs_physics',onlineLocalMapping:true,
  rsiNavEnabled:true,rsiNavModuleId:'regime_cegis_54d',asyncLatencyNoise:false,
  speedMultiplier:1.5,cameraMode:'follow',dynamicObstacles:false,customGoal:null};
const make=(terrain,extra={})=>new M.RsiSimulationEngine(terrain,{...cfg,sceneId:terrain.sceneId,routeId:terrain.tasks.splits.dev[0].route_id,...extra});
let pairs=0;
for(const slamId of Object.keys(M.SLAM_PROFILES))for(const mappingId of Object.keys(M.MAPPING_PROFILES)){
 const e=make(t,{slamId,mappingId});
 assert.equal(e.getNavigationTerrain(),e.getLocalObservations().patch);
 assert.notEqual(e.getNavigationTerrain(),t);
 e.start();e.step(.05);
 const grid=M.localLayers(e);
 assert.ok(grid.cells.includes(0)&&grid.cells.includes(1));
 assert.ok(grid.slope.some(v=>v>0));assert.equal(grid.hasMemory,mappingId==='coremem_dual');
 if(grid.hasMemory)assert.ok(grid.cells.includes(3));
 e.updateConfig({onlineLocalMapping:false});assert.equal(e.getNavigationTerrain(),t);
 assert.equal(M.localLayers(e),undefined);
 e.updateConfig({onlineLocalMapping:true});assert.notEqual(e.getNavigationTerrain(),t);
 pairs++;
}
assert.equal(M.onlineEnabled({...cfg,onlineLocalMapping:undefined}),false);
assert.equal(M.onlineEnabled({...cfg,onlineLocalMapping:undefined,mappingId:'voxel_raycaster'}),true);
const e=make(t);e.perception.patch=undefined;assert.throws(()=>e.getNavigationTerrain(),/阻止/);
assert.match(M.goalError(t,'go2',-214.5,-356),/碰撞/);
assert.match(M.goalError(t,'go2',500,0),/区域/);
assert.equal(M.goalError(t,'go2',-250,-31),'');
const si=t.slopesDeg.findIndex((x,i)=>x>36&&i>t.cols&&i<t.heights.length-t.cols&&i%t.cols>0&&i%t.cols<t.cols-1);
assert.match(M.goalError(t,'go2',t.minX+si%t.cols*t.stepX,t.minY+Math.floor(si/t.cols)*t.stepY),/坡度/);
const replay=make(t);replay.injectSelfCheck(8);
assert.ok(M.localLayers(replay).cells.includes(2));assert.equal(replay.liveClient.hardware_output_enabled,false);
console.log(pairs,'SLAM/map combinations, occupancy, unknown, slopes, memory, goal rejection and no fallback OK');
const seen=new Set();
for(const id of ['hercules_outdoor','wild_A','wild_B','wild_C']){
 const terrain=await M.loadSceneTerrain(id);
 const counts={};for(const c of terrain.surfaceClasses){seen.add(c);counts[c]=(counts[c]??0)+1}
 assert.ok(terrain.surfaceEstimated && counts.unknown && counts.rock && counts.gravel);
 assert.ok(terrain.roughnessGrid.some(v=>v>0));
 assert.ok(!counts.wet_mud && !counts.ice_slick);
 const robot=make(terrain);
 const patch=robot.getNavigationTerrain();
 assert.ok(patch.surfaceEstimated && patch.roughnessGrid.some(Number.isFinite));
 const slips=()=>['gravel','rock','tall_grass'].map(c=>robot.evidenceModel.getSurfacePrior(c).meanSlip);
 const before=slips();robot.start();for(let n=0;n<20;n++)robot.step(1/15);
 console.log(id,counts,'EVORA slip prior',before,'feedback',slips(),'motion',robot.getSnapshot().pathLengthM);
 assert.notDeepEqual(slips(),before);
}
assert.ok(seen.size>=4);
const r=t.tasks.splits.dev[0],route={...r,goal_xyz:[r.start_xyz[0]+3,r.start_xyz[1],r.start_xyz[2]],goal_distance_m:3};
const small={...t,tasks:{...t.tasks,splits:{dev:[route],protection:[route],confirm:[]}}};
let timer=0,updates=0;const tick=setInterval(()=>timer++,1);
const asyncResult=await make(small).generateInSlices(()=>updates++,()=>false);clearInterval(tick);
const syncResult=make(small).triggerRsiGeneration();
assert.equal(asyncResult.status,syncResult.status);assert.equal(asyncResult.rolloutSteps,syncResult.rolloutSteps);
assert.ok(updates&&timer);console.log('async and sync',asyncResult.status,asyncResult.rolloutSteps,'progress',updates,'timer ticks',timer);
