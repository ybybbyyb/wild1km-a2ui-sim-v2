// Run from project root: node tests/slamIsolationAndCollisionStop.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/rsiEngine';",
      "export * from './src/sim/profiles';",
      "export * from './src/sim/station';",
    ].join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const { loadWild1kmTerrain, RsiSimulationEngine, SLAM_PROFILES, bodyRadius } = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const origFetch = globalThis.fetch;
globalThis.fetch = async (url) =>
  String(url).startsWith('blob:') ? origFetch(url) : new Response(readFileSync('public' + url));

const wildA = await loadWild1kmTerrain('wild_A');
const devRoute = wildA.tasks.splits.dev[0];

// 1. Black-box +100m SLAM bias injection across ALL 6 SLAM schemes (including default fast_livo2)
for (const slamId of Object.keys(SLAM_PROFILES)) {
  const mk = () =>
    new RsiSimulationEngine(wildA, {
      sceneId: 'wild_A',
      robotId: 'go2',
      slamId,
      mappingId: 'coremem_dual',
      rsiNavEnabled: true,
      rsiNavModuleId: 'guarded_arc',
      routeId: devRoute.route_id,
      asyncLatencyNoise: false,
      dynamicObstacles: false,
      speedMultiplier: 1.0,
      cameraMode: 'follow',
      customGoal: null,
    });
  const cleanEng = mk();
  const biasedEng = mk();
  cleanEng.start();
  biasedEng.start();
  for (let i = 0; i < 25; i++) {
    if (cleanEng.getSnapshot().status === 'running') cleanEng.step(0.1);
    if (biasedEng.getSnapshot().status === 'running') {
      const s = biasedEng.getSnapshot();
      s.poseSlam = [s.poseSlam[0] + 100, s.poseSlam[1] + 100, s.poseSlam[2], s.poseSlam[3] + 1.2];
      biasedEng.step(0.1);
    }
  }
  const trajDiff = Math.hypot(
    cleanEng.getSnapshot().poseGt[0] - biasedEng.getSnapshot().poseGt[0],
    cleanEng.getSnapshot().poseGt[1] - biasedEng.getSnapshot().poseGt[1]
  );
  assert.ok(
    trajDiff > 0.5,
    `SLAM GT leak detected on ${slamId}: +100m SLAM bias produced only ${trajDiff.toFixed(6)}m trajectory change`
  );
}
console.log('1. All 6 SLAM modes (including default fast_livo2) strictly consume poseSlam (+100m bias check PASSED)');

// 2. EKF blackout drift replan start-point isolation check
{
  const eEkf = new RsiSimulationEngine(wildA, {
    sceneId: 'wild_A',
    robotId: 'go2',
    slamId: 'ekf_odom_lidar_2d',
    mappingId: 'coremem_dual',
    rsiNavEnabled: true,
    rsiNavModuleId: 'guarded_arc',
    routeId: devRoute.route_id,
    asyncLatencyNoise: true,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  });
  eEkf.setSlamBlackoutWindow(0.0, 10.0);
  eEkf.start();
  for (let i = 0; i < 40 && eEkf.getSnapshot().status === 'running'; i++) {
    eEkf.step(0.1);
  }
  const gtBefore = [...eEkf.getSnapshot().poseGt];
  const slamBefore = [...eEkf.getSnapshot().poseSlam];
  const driftM = Math.hypot(gtBefore[0] - slamBefore[0], gtBefore[1] - slamBefore[1]);
  assert.ok(driftM > 0.03, `Expected measurable EKF blackout drift, got ${driftM}`);

  // Trigger replan via mapping switch
  eEkf.updateConfig({ mappingId: 'elevation_slope' });
  const replanStart = eEkf.getSnapshot().plannedPath[0];
  const distToSlam = Math.hypot(replanStart[0] - slamBefore[0], replanStart[1] - slamBefore[1]);
  const distToGt = Math.hypot(replanStart[0] - gtBefore[0], replanStart[1] - gtBefore[1]);
  assert.ok(
    distToSlam <= 1e-6,
    `Replan start leaked poseGt! distToSlam=${distToSlam}, distToGt=${distToGt}`
  );
  assert.ok(
    Math.abs(distToGt - driftM) <= 1e-5,
    `Expected replan start to diverge from poseGt by exact SLAM drift (${driftM}), got ${distToGt}`
  );
  console.log(
    `2. EKF blackout replan isolation PASSED: drift=${driftM.toFixed(4)}m, distToSlam=${distToSlam.toFixed(6)}m, distToGt=${distToGt.toFixed(4)}m`
  );
}

// 3. ROCK-STOP-CHECK: first-frame ordinary rock contact must stop immediately (zero post-contact sliding)
{
  const rockObs = [{ kind: 'rocks', x: 0, y: 0, z: 0, collidable: true, radius: 1, scale: 1, yaw: 0 }];
  const t = {
    ...wildA,
    cols: 41,
    rows: 41,
    gridSize: 41,
    minX: -20,
    maxX: 20,
    minY: -20,
    maxY: 20,
    stepX: 1,
    stepY: 1,
    stepM: 1,
    minZ: 0,
    maxZ: 0,
    heights: new Float32Array(41 * 41),
    slopesDeg: new Float32Array(41 * 41),
    station: undefined,
    obstacles: rockObs,
    tasks: {
      ...wildA.tasks,
      splits: {
        dev: [
          {
            ...devRoute,
            route_id: 'ROCK-STOP-CHECK',
            start_xyz: [-1.6, 0, 0],
            goal_xyz: [5, 0, 0],
            goal_distance_m: 6.6,
            initial_yaw_rad: 0,
            max_nav_steps: 400,
          },
        ],
        protection: [],
        confirm: [],
      },
    },
  };
  const eng = new RsiSimulationEngine(t, {
    sceneId: 'wild_A',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: 'coremem_dual',
    rsiNavEnabled: false,
    routeId: 'ROCK-STOP-CHECK',
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  });
  eng.start();
  eng.getSnapshot().plannedPath = [
    [-1.6, 0, 0],
    [5, 0, 0],
  ];
  eng.getSnapshot().poseGt = [-1.6, 0, 0, 0];
  for (let i = 0; i < 40 && eng.getSnapshot().status === 'running'; i++) {
    eng.step(0.1);
  }
  const fin = eng.getSnapshot();
  assert.equal(fin.stepCount, 1, `Expected immediate stop on step 1 contact, ran ${fin.stepCount} steps`);
  assert.equal(fin.status, 'stopped_blocked');
  assert.equal(fin.outcome, 'stopped_blocked');
  assert.equal(fin.velocityMps, 0);
  assert.equal(fin.contactEventCount, 1);
  assert.equal(fin.spl, 0);
  const centerDistAtStop = Math.hypot(fin.poseGt[0], fin.poseGt[1]);
  assert.ok(
    centerDistAtStop >= 1.0 + bodyRadius.go2 - 0.008 && fin.poseGt[0] <= -1.49,
    `Rock penetrated or slid past: pos=(${fin.poseGt[0]}, ${fin.poseGt[1]}), r=${centerDistAtStop}`
  );
  const stopPos = [...fin.poseGt];
  eng.step(0.5);
  assert.equal(
    Math.hypot(eng.getSnapshot().poseGt[0] - stopPos[0], eng.getSnapshot().poseGt[1] - stopPos[1]),
    0,
    'Post-collision step() must produce zero sliding/movement'
  );
  assert.ok(
    fin.statusMessage.includes('已碰撞刹停') && !fin.statusMessage.includes('安全'),
    `Unexpected stop statusMessage: ${fin.statusMessage}`
  );
  console.log(
    `3. ROCK-STOP-CHECK PASSED: stopped at step=${fin.stepCount}, pos=(${fin.poseGt[0].toFixed(4)}, ${fin.poseGt[1].toFixed(4)}), r=${centerDistAtStop.toFixed(4)}m, outcome=${fin.outcome}`
  );
}
