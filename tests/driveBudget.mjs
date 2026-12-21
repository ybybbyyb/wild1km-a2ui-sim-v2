// Run from project root: node tests/driveBudget.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['terrainLoader', 'rsiEngine', 'profiles']
      .map((name) => `export * from './src/sim/${name}';`)
      .join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const { loadSceneTerrain, RsiSimulationEngine, ROBOT_PROFILES, computeFairRouteBudget } = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
globalThis.fetch = async (url) => new Response(readFileSync('public' + url));

const drive = await loadSceneTerrain('ashara_drive');
const allRoutes = [
  ...drive.tasks.splits.dev,
  ...drive.tasks.splits.protection,
  ...drive.tasks.splits.confirm,
];
assert.equal(allRoutes.length, 12, 'ashara_drive should have 12 routes');

// 1. Verify step(0.2) advances simTimeSec by full 0.2s (no silent 0.1s truncation)
{
  const e = new RsiSimulationEngine(drive, {
    sceneId: 'ashara_drive',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: 'coremem_dual',
    rsiNavEnabled: false,
    routeId: allRoutes[0].route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  });
  e.start();
  e.step(0.2);
  const s = e.getSnapshot();
  assert.ok(Math.abs(s.simTimeSec - 0.2) < 1e-6, `Expected simTimeSec=0.2, got ${s.simTimeSec}`);
  assert.equal(s.stepCount, 2, '0.2s should run two 0.1s physics sub-steps');
}

// 2. Verify 12/12 obstacle-free upper bound on ashara_drive
const dt = 0.2;
let cleanCount = 0;
for (const r of allRoutes) {
  const budget = computeFairRouteBudget(r, ROBOT_PROFILES.go2, drive, dt);
  assert.ok(budget >= 260, `Fair budget must exceed broken 260 cap, got ${budget}`);
  const e = new RsiSimulationEngine(drive, {
    sceneId: 'ashara_drive',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: 'coremem_dual',
    rsiNavEnabled: true,
    rsiNavModuleId: 'symbolic_guard_56',
    routeId: r.route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  });
  e.start();
  for (let i = 0; i < budget && e.getSnapshot().status === 'running'; i++) {
    e.step(dt);
  }
  if (e.getSnapshot().status === 'running') e.markTimeout();
  const s = e.getSnapshot();
  if (s.outcome === 'arrived_clean') cleanCount++;
  assert.equal(s.outcome, 'arrived_clean', `Drive route ${r.route_id} failed upper bound: ${s.outcome}`);
  assert.equal(s.collisionCount, 0);
}
assert.equal(cleanCount, 12);
console.log(`ashara_drive obstacle-free upper bound PASSED: ${cleanCount}/12`);

// 3. Run ashara_drive with injected static + dynamic obstacles under fair budget
let obsClean = 0;
let obsMaxPen = 0;
for (const r of allRoutes) {
  const poly = r.astar_path_xy_m || [r.start_xyz, r.goal_xyz];
  const mid = poly[Math.floor(poly.length * 0.5)];
  const terrainWithObs = {
    ...drive,
    obstacles: [
      {
        kind: 'rocks',
        x: mid[0],
        y: mid[1],
        z: 0,
        radius: 0.95,
        scale: 1,
        yaw: 0,
        collidable: true,
      },
    ],
  };
  const budget = computeFairRouteBudget(r, ROBOT_PROFILES.go2, terrainWithObs, dt);
  const e = new RsiSimulationEngine(terrainWithObs, {
    sceneId: 'ashara_drive',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: 'coremem_dual',
    rsiNavEnabled: true,
    rsiNavModuleId: 'symbolic_guard_56',
    routeId: r.route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: true,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  });
  e.start();
  for (let i = 0; i < budget && e.getSnapshot().status === 'running'; i++) {
    e.step(dt);
  }
  if (e.getSnapshot().status === 'running') e.markTimeout();
  const s = e.getSnapshot();
  obsMaxPen = Math.max(obsMaxPen, s.maxPenetrationM);
  if (s.outcome === 'arrived_clean') obsClean++;
  assert.ok(s.maxPenetrationM <= 0.005, `Penetration exceeded tolerance on ${r.route_id}: ${s.maxPenetrationM}`);
}
console.log(`ashara_drive with obstacles PASSED: clean=${obsClean}/12, maxPenetrationM=${obsMaxPen.toFixed(4)}`);
