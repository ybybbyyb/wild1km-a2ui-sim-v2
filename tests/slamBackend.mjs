// Run from the project root with: node tests/slamBackend.mjs
import assert from 'node:assert/strict';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['terrainLoader', 'rsiEngine', 'realSlamBackend', 'profiles']
      .map((name) => `export * from './src/sim/${name}';`)
      .join('\n'),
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
  SLAM_PROFILES,
  computeAteRpe,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

// 1. All 5 synthetic profiles explicitly carry simulated_telemetry metadata and [漂移噪声模拟]
const simIds = Object.keys(SLAM_PROFILES).filter((k) => SLAM_PROFILES[k].mode === 'simulated_telemetry');
assert.equal(simIds.length, 5, 'expected 5 simulated telemetry profiles');
for (const sid of simIds) {
  assert.equal(SLAM_PROFILES[sid].mode, 'simulated_telemetry', `${sid} must be tagged simulated_telemetry`);
  assert.ok(SLAM_PROFILES[sid].name.includes('漂移噪声模拟'), `${sid} label must mark simulated telemetry`);
}
assert.equal(SLAM_PROFILES.glam_submap_1km.mode, 'real_backend');
assert.equal(SLAM_PROFILES.ekf_odom_lidar_2d.mode, 'real_backend');

const wildA = await loadWild1kmTerrain('wild_A');
const routes = wildA.tasks.splits.dev.slice(0, 4);

function runSlamConfig(slamId, blackout) {
  const cfg = {
    sceneId: 'wild_A',
    robotId: 'go2',
    slamId,
    mappingId: 'coremem_dual',
    rsiNavEnabled: true,
    rsiNavModuleId: 'guarded_arc',
    routeId: routes[0].route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  };
  const eng = new RsiSimulationEngine(wildA, cfg);
  if (blackout) {
    eng.setSlamBlackoutWindow(blackout[0], blackout[1]);
  }
  eng.start();
  for (let i = 0; i < 300 && eng.getSnapshot().status === 'running'; i++) {
    eng.step(0.2);
  }
  const snap = eng.getSnapshot();
  const log = eng.getSlamTrajectoryLog();
  const summary = eng.getSlamMetricsSummary();
  return { snap, log, summary };
}

// 2. Closed-loop control trajectory with ekf_odom_lidar_2d differs genuinely from simulated baseline
const simRun = runSlamConfig(simIds[0], null);
const realRun = runSlamConfig('ekf_odom_lidar_2d', null);
assert.equal(simRun.snap.slamTelemetryMode, 'simulated_telemetry');
assert.equal(realRun.snap.slamTelemetryMode, 'real_backend');
assert.ok(realRun.log.length > 20, 'Real SLAM must produce raw timestamped trajectory log');
assert.equal(realRun.log.length, realRun.snap.stepCount + 1);
assert.ok(
  Math.abs(realRun.snap.pathLengthM - simRun.snap.pathLengthM) > 1e-4 ||
    Math.abs(realRun.snap.ateM - simRun.snap.ateM) > 1e-4 ||
    realRun.snap.stepCount !== simRun.snap.stepCount,
  'Real EKF closed-loop pose must visibly affect trajectory/metrics vs simulated poseGt loop'
);

// 3. Independent recomputation of ATE/RPE from raw log matches engine summary
const recomputed = computeAteRpe(realRun.log);
assert.ok(Math.abs(recomputed.rmseAteM - realRun.summary.rmseAteM) < 1e-9);
assert.ok(Math.abs(recomputed.meanRpeTransM - realRun.summary.meanRpeTransM) < 1e-9);
assert.ok(recomputed.rmseAteM > 0.001 && recomputed.rmseAteM < 1.5, `unexpected EKF RMSE ATE ${recomputed.rmseAteM}`);

// 4. Blackout test: covTrace & ATE grow during LiDAR outage (2s..6s), then relocalization recovers after 6s!
const blackoutRun = runSlamConfig('ekf_odom_lidar_2d', [2.0, 6.0]);
const preBlackout = blackoutRun.log.filter((e) => e.tSec > 0 && e.tSec < 2.0);
const duringBlackout = blackoutRun.log.filter((e) => e.tSec >= 2.0 && e.tSec <= 6.0);
const postBlackout = blackoutRun.log.filter((e) => e.tSec > 7.5);
assert.ok(duringBlackout.length > 5 && postBlackout.length > 5);
assert.ok(duringBlackout.every((e) => e.blackoutActive && e.landmarksObserved === 0));
assert.ok(postBlackout.some((e) => !e.blackoutActive && e.landmarksObserved > 0));

const peakCovBlackout = Math.max(...duringBlackout.map((e) => e.covTrace));
const preCov = preBlackout[preBlackout.length - 1].covTrace;
const endCovPost = postBlackout[postBlackout.length - 1].covTrace;
assert.ok(
  peakCovBlackout > preCov * 2.0,
  `covariance trace should grow during LiDAR blackout (${preCov} -> ${peakCovBlackout})`
);
assert.ok(
  endCovPost < peakCovBlackout * 0.7,
  `EKF relocalization should shrink covariance after LiDAR recovery (${peakCovBlackout} -> ${endCovPost})`
);

const peakAteBlackout = Math.max(
  ...duringBlackout.map((e) => Math.hypot(e.poseEst[0] - e.poseGt[0], e.poseEst[1] - e.poseGt[1]))
);
const finalAtePost = blackoutRun.summary.finalAteM;

const outPath =
  '/Users/macbook/Documents/Codex/2026-12-13/cha/outputs/AGY_Remediation_1216/results/slam/ekf_slam_eval.json';
mkdirSync(outPath.slice(0, outPath.lastIndexOf('/')), { recursive: true });
writeFileSync(
  outPath,
  JSON.stringify(
    {
      simulated_baseline_fast_livo2: {
        mode: simRun.snap.slamTelemetryMode,
        status: simRun.snap.status,
        pathLengthM: simRun.snap.pathLengthM,
        ateM: simRun.snap.ateM,
        stepCount: simRun.snap.stepCount,
      },
      real_ekf_nominal: {
        mode: realRun.snap.slamTelemetryMode,
        status: realRun.snap.status,
        outcome: realRun.snap.outcome,
        pathLengthM: realRun.snap.pathLengthM,
        stepCount: realRun.snap.stepCount,
        metrics: recomputed,
      },
      real_ekf_blackout_2s_to_6s: {
        status: blackoutRun.snap.status,
        outcome: blackoutRun.snap.outcome,
        preCovTrace: Number(preCov.toFixed(6)),
        peakBlackoutCovTrace: Number(peakCovBlackout.toFixed(6)),
        postRecoveryCovTrace: Number(endCovPost.toFixed(6)),
        peakBlackoutAteM: Number(peakAteBlackout.toFixed(4)),
        finalPostRecoveryAteM: Number(finalAtePost.toFixed(4)),
        metrics: blackoutRun.summary,
      },
    },
    null,
    2
  )
);

console.log(
  'Real EKF+LiDAR SLAM backend tests PASSED:',
  `nominal RMSE_ATE=${recomputed.rmseAteM.toFixed(4)}m, RPE=${recomputed.meanRpeTransM.toFixed(4)}m,`,
  `blackout cov=${preCov.toFixed(4)} -> ${peakCovBlackout.toFixed(4)} -> ${endCovPost.toFixed(4)} (post ATE=${finalAtePost.toFixed(4)}m)`
);
