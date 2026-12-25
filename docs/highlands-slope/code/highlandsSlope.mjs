// From the project root: node tests/highlandsSlope.mjs
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {build} from 'esbuild';
const bundle=await build({stdin:{resolveDir:process.cwd(),contents:
  ['outdoorPerceptionStack','terrainLoader','rsiEngine','profiles'].map(n=>"export * from './src/sim/"+n+"';").join('\n')},
  bundle:true,write:false,platform:'node',format:'esm'});
const {OutdoorSubmapSlamBackend,loadSceneTerrain,RsiSimulationEngine,createDefaultUnderlyingModules}=
  await import('data:text/javascript;base64,'+Buffer.from(bundle.outputFiles[0].contents).toString('base64'));
function observe(samples) {
  const backend=new OutdoorSubmapSlamBackend({cellSizeM:.5});
  for(const [i,point] of samples.entries()) backend.stepOdometryAndMap({
    deltaX:0,deltaY:0,deltaYaw:0,timeSec:i*.2,staticObservations:[point]});
  return backend.exportActiveTerrainPatch(4).obstacles;
}
const foot={x:.01,y:.04,z:0,groundReturn:true};
const high={x:.49,y:.04,z:.25,groundReturn:true};
const trunk={...foot,z:.36,groundReturn:false};
for(const points of [[foot,high],[high,foot]]) assert.equal(observe(points).length,0);
for(const points of [[foot,trunk,high],[trunk,foot,high],[high,trunk,foot]]) {
  assert.equal(observe(points).length,1,'trunk hit must survive return reordering');
}
assert.equal(observe([foot,high,{...trunk,z:.12}]).length,0,'ground relief is not an obstacle top');
assert.equal(observe([foot,trunk].map(({x,y,z})=>({x,y,z}))).length,1,'raw XYZ fallback');
console.log('slope, tree, mixed scan order and raw XYZ checks passed');
if (!process.argv.includes('--quick')) {
  globalThis.fetch=async url=>new Response(readFileSync('public'+url));
  const sceneId='highlands_1km',terrain=await loadSceneTerrain(sceneId);
  const cfg={sceneId,robotId:'go2',routeId:'dev_00',slamId:'glam_submap_1km',mappingId:'3dgs_physics',
    rsiNavEnabled:true,rsiNavModuleId:'regime_cegis_54d',onlineLocalMapping:true,customGoal:[-320,-34],
    underlyingModules:createDefaultUnderlyingModules('regime_cegis_54d','ts_demo_template'),
    cameraMode:'follow',dynamicObstacles:false,asyncLatencyNoise:false,speedMultiplier:1.5};
  const engine=new RsiSimulationEngine(terrain,cfg);
  engine.start();
  const s=engine.getSnapshot();
  for(let i=0;i<3800 && s.status==='running';i++)engine.step(1/15);
  console.log(s.outcome,s.stepCount,s.remainingDistM,s.contactEventCount,s.maxPenetrationM);
  assert.equal(s.outcome,'arrived_clean');
  assert.ok(s.remainingDistM<=terrain.tasks.goal_success_radius_m && s.pathLengthM>330);
  assert.equal(s.contactEventCount,0);
  assert.equal(s.maxPenetrationM,0);
  assert.equal(s.perception.gnss.accepted,0);
}
