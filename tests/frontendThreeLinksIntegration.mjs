// Run from project root with node tests/frontendThreeLinksIntegration.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/rsiEngine';",
      "export * from './src/sim/profiles';",
      "export * from './src/sim/runtimeStore';",
      "export * from './src/a2ui/simulationAgent';",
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
  simRuntimeStore,
  WildSimA2uiAgent,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

const terrain = await loadWild1kmTerrain('wild_A');
const baseRoute = terrain.tasks.splits.dev[0];

function flat(surface = 'gravel', obstacle = false) {
  const n = 81;
  const route = { ...baseRoute, start_xyz: [0, 0, 0], goal_xyz: [16, 0, 0], initial_yaw_rad: 0 };
  return { ...terrain, minX: -20, minY: -20, maxX: 20, maxY: 20,
    stepX: 0.5, stepY: 0.5, stepM: 0.5, rows: n, cols: n, gridSize: n,
    heights: new Float32Array(n*n), slopesDeg: new Float32Array(n*n),
    surfaceClasses: Array(n*n).fill(surface),
    roughnessGrid: new Float32Array(n*n).fill(surface === 'tall_grass' ? 0.36 : 0.04),
    validCells: new Uint8Array(n*n).fill(1), station: undefined,
    obstacles: obstacle ? [{ kind: 'rocks', collidable: true, x: 4, y: 2, z: 0, radius: 0.6, yaw: 0, scale: 1 }] : [],
    tasks: { ...terrain.tasks, splits: { dev: [route], protection: [], confirm: [] } } };
}
function make(t, controllerId = 'auto', extra = {}) {
  const mods = createDefaultUnderlyingModules('symbolic_guard_56');
  mods.controllerId = controllerId;
  const e = new RsiSimulationEngine(t, {
    sceneId: 'wild_A', robotId: 'go2', slamId: 'glam_submap_1km', mappingId: 'coremem_dual',
    rsiNavEnabled: true, rsiNavModuleId: 'symbolic_guard_56', underlyingModules: mods,
    routeId: baseRoute.route_id, asyncLatencyNoise: false, dynamicObstacles: false,
    speedMultiplier: 1, cameraMode: 'follow', customGoal: null, ...extra,
  });
  e.start();
  return e;
}

for (const id of ['guarded_arc', 'dwa', 'mppi', 'guarded_pursuit', 'pure_pursuit']) {
  const t = flat('gravel', true);
  const e = make(t, id), shifted = make(t, id);
  const snap = e.getSnapshot(), other = shifted.getSnapshot();
  other.poseGt[0] += 100;
  other.poseGt[1] += 100;
  e.step(.1);
  shifted.step(.1);
  assert.deepEqual(other.rsiNavState, snap.rsiNavState, id + ' used GT for motion');
  assert.deepEqual(shifted.getNavigationTerrain().obstacles, e.getNavigationTerrain().obstacles);
  assert.equal(snap.rsiNavState.activeBackend, id);
  assert.ok(snap.rsiNavState.arcPreview.length && snap.rsiNavState.chosenV > 0, id);
  const patch = e.getNavigationTerrain();
  assert.notEqual(patch, t);
  assert.ok(patch.obstacles.some(o => o.sizeXY) && patch.validCells.includes(0));
  assert.ok(patch.validCells.includes(1) && patch.heights.length === patch.slopesDeg.length);
  assert.ok(snap.perception.activeCells > 0 && snap.perception.submaps.activeSubmapCount > 0);
  assert.equal(e.getLidarFrame().cloudCount, snap.perception.bodyPointCount);
  const biased = make(t, id);
  biased.getSnapshot().poseSlam = [100, 100, 0, 0];
  biased.step(.1);
  assert.deepEqual(biased.getSnapshot().plannedPath[0].slice(0, 2), [100, 100]);
  assert.ok(biased.getNavigationTerrain().obstacles.some(o => o.x > 102 && o.y > 100));
  assert.notDeepEqual([other.rsiNavState.chosenV, other.rsiNavState.chosenW],
    [biased.getSnapshot().rsiNavState.chosenV, biased.getSnapshot().rsiNavState.chosenW]);
  for (let i = 0; i < 20; i++) {
    other.poseGt[0] += 100;
    other.poseGt[1] += 100;
    e.step(.1);
    shifted.step(.1);
    assert.deepEqual(other.poseSlam, snap.poseSlam);
    assert.deepEqual(other.rsiNavState, snap.rsiNavState);
  }
  assert.ok(snap.pathLengthM > 0.4 && snap.collisionCount === 0, id);
}
console.log('GLAM + five controllers, GT isolation, SLAM-biased planning and OBB projection passed');

// Online mode must not even read a precomputed road polyline.
for (const key of ['drive', 'miami']) {
  const t = flat();
  t[key] = {};
  Object.defineProperty(t.tasks.splits.dev[0], 'astar_path_xy_m', {
    get() { assert.fail('offline path read by online planner'); }
  });
  const e = make(t, 'guarded_arc', {mappingId:'voxel_raycaster', slamId:'ekf_odom_lidar_2d'});
  e.step(.1);
  assert.ok(e.getSnapshot().perception.activeCells);
  assert.notEqual(e.getNavigationTerrain(), t);
}
const off = flat();
assert.equal(make(off, 'guarded_arc', {onlineLocalMapping:false}).getNavigationTerrain(), off);
const anchored = make(flat());
anchored.applyGnssAnchor([1,0], .5);
assert.equal(anchored.getSnapshot().perception.submaps.gnssAnchorCount, 1);
assert.equal(anchored.getSnapshot().plannedPath[0][0], .8);

const grass = make(flat('tall_grass')), wet = make(flat('wet_mud'));
grass.step(.1);
wet.step(.1);
const g = grass.getSnapshot().rsiNavState, w = wet.getSnapshot().rsiNavState;
assert.ok(g.evidence.isFalseObstacle && w.evidence.travSigmaBoost > .08);
assert.ok(!g.activePredicates.includes('noisy_scan') && w.activePredicates.includes('noisy_scan'));
assert.ok(w.statTravEnabled && w.activeBackend === 'guarded_arc');
assert.ok(w.travLowerBound < g.travLowerBound && w.chosenV < g.chosenV);
assert.ok(w.firedRules.some(s => s.includes('stat_trav')));
const mem = make(flat('gravel', true), 'guarded_arc', { slamId: 'ekf_odom_lidar_2d', asyncLatencyNoise: true });
const before = mem.getSnapshot().perception.coverage;
for (let i = 0; i < 65; i++) mem.step(.1);
const after = mem.getSnapshot().perception.coverage;
assert.ok(after.coarseCells > before.coarseCells && after.fineCells > before.fineCells);
assert.ok(after.semanticTargets > 0);
assert.equal(mem.getSnapshot().perception.gate, 'admitted');
const view = readFileSync('src/a2ui/components/WildTerrainViewport.tsx','utf8');
assert.doesNotMatch(view, /paint(?:Terrain|Flipped)Colors\([^)]*gtPath/);
assert.match(view, /paintFlippedColors\(refs, cfg.mappingId, snap.slamPath, ROBOT_PROFILES\[cfg.robotId\].sensorRangeM/);
console.log('EVORA grass/wet speeds', g.chosenV, w.chosenV, 'CoReMem cells', after.coarseCells, after.fineCells);

const agent = new WildSimA2uiAgent(flat());
const e = agent.engine;
const controls = agent.processor.getSurface('control-surface');
for (const id of ['live_url','ws_connect','ws_disconnect','ws_single','ws_sequence','online_mapping']) {
  assert.ok(controls.componentsModel.get(id), id);
}
assert.equal(e.getConfig().slamId,'glam_submap_1km');
const initial = [...e.getSnapshot().poseGt];
agent.handleAction({name:'ws_single'});
agent.handleAction({name:'ws_sequence'});
const snap = e.getSnapshot(), client = e.liveClient;
assert.equal(snap.liveStream.receivedPackets,9);
assert.equal(snap.liveStream.latestLwir.encoding,'png16');
assert.ok(controls.componentsModel.get('lwir_desc'));
assert.equal(snap.liveStream.maxSensorSkewMs,2);
assert.equal(snap.liveSource,'replay');
assert.ok(Math.abs(snap.poseSlam[0] - 0.7) < 1e-9);
assert.deepEqual(snap.poseGt,initial);
assert.ok(snap.perception.activeCells && snap.perception.obstacleCount);
assert.ok(snap.rsiNavState.arcPreview.length && snap.rsiNavState.chosenV > 0);
assert.ok(Number.isFinite(snap.rsiNavState.chosenW));
assert.equal(client.hardware_output_enabled,false);
assert.throws(()=>client.sendActuationCommand({v:1}),/hardware_output_enabled/);
assert.equal(client.ingestRawMessage({schema:'hercules_cosysairsim_v1',hardware_output_enabled:true}),null);
assert.equal(snap.liveStream.rejectedPackets,1);
assert.equal(JSON.parse(agent.processor.getSurface('telemetry-surface').dataModel.get('/telemetry/perceptionJson')).liveSource, 'replay');

const originalWS = globalThis.WebSocket;
let socket;
globalThis.WebSocket = class {
  constructor(url) { this.url = url; socket = this; }
  close() { this.closed = true; }
  send() { assert.fail('read-only bridge must never send'); }
};
try {
  agent.handleAction({name:'ws_connect'});
  socket.onopen();
  // Standalone LWIR packets must never become localization input.
  const ir = {schema:'lwir_frame_v1', hardware_output_enabled:false, frame_id:12,
    lwir:{timestamp_ns:500000000, width:640, height:512, encoding:'png16', min_temp_c:8.5, max_temp_c:37.2,
      uri:'camera://thermal/12', gt_pose_enu:[100,100,100,1]}};
  e.start();
  const before = e.getSnapshot();
  const pose = [...before.poseSlam], nav = before.rsiNavState;
  socket.onmessage({data:JSON.stringify(ir)});
  assert.equal(before.status,'running');
  assert.equal(before.liveSource,undefined);
  assert.deepEqual(before.poseSlam,pose);
  assert.equal(before.rsiNavState,nav);
  assert.equal(client.getLatestObservation(),null);
  const infrared = client.getLatestLwirFrame();
  assert.equal(infrared.uri,ir.lwir.uri);
  assert.ok(Object.isFrozen(infrared) && !('gt_pose_enu' in infrared));
  assert.equal(before.liveStream.latestLwir.frameId,12);
  assert.ok(!('uri' in before.liveStream.latestLwir));
  const rejected = client.getStats().rejectedPackets;
  for (const bad of [{hardware_output_enabled:true},{frame_id:-1},
    ...[{width:0},{timestamp_ns:-1},{encoding:'bogus'},{max_temp_c:2}].map(p=>({lwir:{...ir.lwir,...p}}))]) {
    socket.onmessage({data:JSON.stringify({...ir,...bad})});
    assert.equal(client.getLatestLwirFrame(),infrared);
  }
  assert.equal(client.getStats().rejectedPackets,rejected+6);
  const points = [];
  for(let x=-2;x<4;x+=.25) for(let y=-2;y<2;y+=.25) points.push(x,y,0);
  const packet = {schema:'hercules_cosysairsim_v1',hardware_output_enabled:false,coord_frame:'ENU',
    frame_id:99,timestamp_ns:123456789,sim_time_sec:3,slam_pose_enu:[2,1,0,-.1],gt_pose_enu:[102,101,0,1],
    sensors:{lidar:{frame_id:'base_link',timestamp_ns:124456789,point_count:points.length/3,points_xyz:points}}};
  socket.onmessage({data:JSON.stringify(packet)});
  const stream = e.getSnapshot();
  assert.equal(stream.liveSource,'websocket');
  assert.deepEqual(stream.poseSlam,packet.slam_pose_enu);
  assert.equal('gt_pose_enu' in client.getLatestObservation(),false);
  assert.ok(stream.rsiNavState.chosenV > 0 && stream.rsiNavState.arcPreview.length);
  assert.deepEqual(stream.plannedPath[0].slice(0,2),[2,1]);
  assert.ok(stream.liveStream.connected && stream.liveStream.maxSensorSkewMs === 1);
  e.step(.2);
  assert.deepEqual(stream.poseSlam,packet.slam_pose_enu);
  const freeSpeed = stream.rsiNavState.chosenV;
  const scan = packet.sensors.lidar;
  for (let y = -2; y <= 2; y += .25) scan.points_xyz.push(.75, y, .4);
  scan.point_count = scan.points_xyz.length / 3;
  packet.sensors.lwir={...ir.lwir,timestamp_ns:packet.timestamp_ns};
  socket.onmessage({data:JSON.stringify({...packet, frame_id:100, sim_time_sec:3.1})});
  assert.equal(stream.liveStream.latestLwir.frameId,100);
  assert.ok(!('gt_pose_enu' in client.getLatestObservation().lwir));
  assert.ok(stream.perception.obstacleCount > 0);
  assert.ok(stream.rsiNavState.chosenV < freeSpeed);
  assert.ok(stream.rsiNavState.activePredicates.includes('tight_clearance'));
} finally {
  agent.dispose();
  globalThis.WebSocket = originalWS;
}
assert.ok(socket.closed && !socket.onmessage && !client.getStats().connected);
assert.equal(client.getLatestLwirFrame(),null);
assert.equal(client.getStats().latestLwir,undefined);
assert.equal(simRuntimeStore.getFrameListenerCount(),0);
console.log('A2UI replay, WebSocket ingress, SLAM-only advice and teardown passed');
