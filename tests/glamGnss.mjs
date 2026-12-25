// Run from project root with node tests/glamGnss.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/rsiEngine';",
      "export * from './src/sim/profiles';",
    ].join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const {
  loadWild1kmTerrain,
  RsiSimulationEngine,
  createDefaultUnderlyingModules,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

const terrain = await loadWild1kmTerrain('highlands_1km');
const cfg = {
  sceneId:'highlands_1km', robotId:'go2', routeId:'dev_00', slamId:'glam_submap_1km',
  mappingId:'3dgs_physics', onlineLocalMapping:true, rsiNavEnabled:true,
  rsiNavModuleId:'regime_cegis_54d', underlyingModules:createDefaultUnderlyingModules('regime_cegis_54d'),
  asyncLatencyNoise:false, dynamicObstacles:false, cameraMode:'follow',
  speedMultiplier:1.5, customGoal:[-250,-31],
};
const n=81;
const flat = { ...terrain, cols:n, rows:n, gridSize:n, minX:-20, minY:-20, maxX:20, maxY:20,
  stepX:.5, stepY:.5, stepM:.5, heights:new Float32Array(n*n), slopesDeg:new Float32Array(n*n),
  obstacles:[], station:undefined, validCells:new Uint8Array(n*n).fill(1),
  tasks:{...terrain.tasks,splits:{dev:[{...terrain.tasks.splits.dev[0],start_xyz:[0,0,0]}],protection:[],confirm:[]}} };
function make() {
  return new RsiSimulationEngine(flat,{...cfg,speedMultiplier:1,customGoal:[16,0]});
}
const fix = (t,x,y) => ({ schema:'gnss_enu_v1', coord_frame:'ENU', hardware_output_enabled:false,
  fix_valid:true, sim_time_sec:t, gnss_xy_m:[x,y], std_m:.2 });
function send(e, msg) { e.liveClient.ingestRawMessage(JSON.stringify(msg)); }

// Independent instrument fixture. Neither the estimated nor the physical pose is sampled to form fixes.
const e = make(), s = e.getSnapshot();
e.setInitialPoses([11.8,0,0,0],[15.999,0,0,0]);
e.start();
for(let i=0;i<40 && s.status==='running';i++) e.step(.1);
console.log('stationary',s.status,s.poseSlam,s.velocityMps,s.simTimeSec);
assert.equal(s.status,'paused');
assert.match(s.statusMessage,/GNSS/);
const stalled=[...s.poseSlam];
const sample=fix(s.simTimeSec,11.86,-.03);
for(const bad of [{hardware_output_enabled:true},{fix_valid:false},{gnss_xy_m:undefined},
    {std_m:4},{gnss_xy_m:[100,100]},{sim_time_sec:0},{sim_time_sec:s.simTimeSec+1}]) {
  send(e,{...sample,...bad});
  assert.deepEqual(s.poseSlam,stalled);
  assert.equal(s.status,'paused');
}
assert.equal(e.liveClient.getStats().rejectedPackets,7);
send(e,{...sample,gt_pose_enu:[400,500,0,1]});
assert.equal(s.status,'running');
assert.equal(s.liveSource,undefined);
assert.equal(s.perception.gnss.accepted,1);
assert.ok(s.perception.gnss.correctionM > 3.9);
assert.deepEqual(s.plannedPath[0].slice(0,2),s.poseSlam.slice(0,2));
assert.ok(s.perception.activeCells>0);
const corrected=[...s.poseSlam];
send(e,sample);
assert.deepEqual(s.poseSlam,corrected);
assert.equal(s.perception.submaps.gnssAnchorCount,1);
e.step(.1);
assert.ok(s.rsiNavState.chosenV>0);
for(let i=0;i<60 && s.status==='running';i++) e.step(.1);
assert.equal(s.outcome,'arrived_clean');
assert.ok(s.remainingDistM<=flat.tasks.goal_success_radius_m);
console.log('4.2 m premature stop recovered',s.outcome,s.perception.gnss);

// Fixed survey observations on a stationary robot. Changing either published GT or
// the private initial physical displacement must not change the GNSS solution.
for(const offset of [0,5]) {
  const robot=make();
  robot.setInitialPoses([offset,-1,0,0],[4.2,0,0,0]);
  robot.getSnapshot().poseGt[0]+=100;
  send(robot,fix(0,.04,-.02));
  assert.ok(Math.abs(robot.getSnapshot().poseSlam[0]-.2)<1e-8);
  assert.equal(robot.getSnapshot().perception.gnss.accepted,1);
  robot.resetSimulation();
  assert.equal(robot.getSnapshot().perception.gnss.accepted,0);
}

// Valid 10 Hz packets are decimated to 0.5 Hz. A 300 ms measurement delay must
// be compensated using estimated displacement, not a rewind of the current pose.
const stream=make();
stream.start();
const ss=stream.getSnapshot();
send(stream,fix(0,.02,0));
for(let i=1;i<=20;i++) {
  stream.step(.1);
  if(i<17)send(stream,fix(i/10,.15*i,.01));
}
const before=ss.poseSlam[0];
send(stream,fix(1.7,2.55,.01));
assert.ok(ss.poseSlam[0]>2.85 && Math.abs(ss.poseSlam[0]-before)<.25);
assert.equal(ss.perception.gnss.accepted,2);
assert.equal(ss.perception.gnss.throttled,16);
for(let i=0;i<55;i++)stream.step(.1);
assert.equal(ss.perception.gnss.accepted,2);
assert.ok(ss.perception.gnss.ageSec>5);
stream.pause();
send(stream,fix(7.5,11.4,.04));
assert.equal(ss.status,'paused');
assert.equal(ss.perception.gnss.accepted,3);
console.log('delayed fixes, throttling, outage, isolation and reset passed');

if(!process.argv.includes('--quick')) {
  // Only RAF intervals in 0.1 ms units from the failing 1.5x run. No trajectory or anchors.
  const frames=JSON.parse(readFileSync(new URL('./fixtures/glam-frame-times.json',import.meta.url)));
  assert.equal(frames.length,8769);
  const route=new RsiSimulationEngine(terrain,cfg);
  const r=route.getSnapshot();
  route.start();
  let peak=0;
  for (const ticks of frames) {
    route.step(ticks/10000);
    peak=Math.max(peak,r.ateM);
    if(r.status!=='running')break;
  }
  console.log('Highlands dev_00',r.outcome,{peak,ate:r.ateM,remaining:r.remainingDistM,steps:r.stepCount,contacts:r.contactEventCount});
  assert.equal(r.perception.gnss.accepted,0);
  assert.equal(r.outcome,'arrived_clean');
  assert.ok(r.pathLengthM>320 && r.remainingDistM<=terrain.tasks.goal_success_radius_m);
  assert.ok(peak<1 && r.contactEventCount===0);
}
