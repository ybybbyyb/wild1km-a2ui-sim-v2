// Run from project root: node tests/nav3rAdapter.mjs
import assert from 'node:assert/strict';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['nav3rAdapter', 'miami', 'rsiEngine', 'rsiNavModules', 'collision', 'terrainLoader']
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
  openglYUpToRsiZUp,
  rsiZUpToOpenglYUp,
  calibrateAndGateDepthFrame,
  Nav3RToRsiPatchAdapter,
  PersistentSemanticProposer,
  computeSlopesFromHeightGrid,
  buildMiamiObstacleInstances,
  RsiSimulationEngine,
  sweptCollision,
  sampleTerrainSlopeDeg,
} = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

// 1. Coordinate conversion round-trip (OpenGL Y-up <-> RSI Z-up)
{
  const rsiPt = [3.5, -2.25, 1.4];
  const glPt = rsiZUpToOpenglYUp(rsiPt);
  const back = openglYUpToRsiZUp(glPt);
  assert.ok(Math.abs(back[0] - rsiPt[0]) < 1e-9);
  assert.ok(Math.abs(back[1] - rsiPt[1]) < 1e-9);
  assert.ok(Math.abs(back[2] - rsiPt[2]) < 1e-9);
  console.log('1. OpenGL Y-up <-> RSI Z-up coordinate round-trip PASSED');
}

// 2. Miami finite-difference slope computation & boundary safety + compact OBB wall proxy
{
  const rows = 21;
  const cols = 21;
  const stepM = 1.0;
  const heights = new Float32Array(rows * cols);
  const validCells = new Uint8Array(rows * cols);
  const targetSlopeDeg = 28.0;
  const grad = Math.tan((targetSlopeDeg * Math.PI) / 180);

  for (let r = 3; r <= 17; r++) {
    for (let c = 3; c <= 17; c++) {
      validCells[r * cols + c] = 1;
      heights[r * cols + c] = 5.0 + (c - 3) * stepM * grad;
    }
  }
  const slopes = computeSlopesFromHeightGrid(heights, validCells, rows, cols, stepM, stepM);
  const interiorSlope = slopes[10 * cols + 10];
  const edgeValidSlope = slopes[10 * cols + 3];
  const invalidSlope = slopes[10 * cols + 1];

  assert.ok(Math.abs(interiorSlope - targetSlopeDeg) < 0.05, `interior slope=${interiorSlope}`);
  assert.ok(Math.abs(edgeValidSlope - targetSlopeDeg) < 0.05, `edge slope=${edgeValidSlope}`);
  assert.equal(invalidSlope, 0, 'invalid cells must have 0 slope');

  // Compact OBB doorway: two 0.22m walls with a 1.30m gap between y=-0.65 and y=+0.65
  const obs = buildMiamiObstacleInstances([
    { x: 5, y: 2.65, z: 0, radius: 2.0, size_xy_m: [0.22, 4.0], yaw: 0, height_m: 2.5 },
    { x: 5, y: -2.65, z: 0, radius: 2.0, size_xy_m: [0.22, 4.0], yaw: 0, height_m: 2.5 },
    { x: 10, y: 10, z: 0, radius: 0.6, height_m: 1.8 }, // legacy cylinder
  ]);
  assert.deepEqual(obs[0].sizeXY, [0.22, 4.0]);
  assert.equal(obs[2].sizeXY, undefined);
  assert.equal(obs[2].radius, 0.6);

  const mockTerrain = {
    sceneId: 'ashara_miami',
    isSmall3dgs: false,
    rows,
    cols,
    gridSize: cols,
    minX: -10,
    maxX: 10,
    minY: -10,
    maxY: 10,
    stepX: 1,
    stepY: 1,
    stepM: 1,
    minZ: 0,
    maxZ: 10,
    heights: new Float32Array(rows * cols),
    slopesDeg: new Float32Array(rows * cols),
    obstacles: obs,
    tasks: { schema: 't', seed: 1, usd: '', goal_success_radius_m: 1, splits: { dev: [], protection: [], confirm: [] } },
    buildMeta: {
      seed: 1, step_m: 1, source: 't', height_m: [0, 10], slope_deg_p50_p90_p99_max: [0, 0, 0, 0],
      vertices: rows * cols, triangles: 0, counts: { rocks: 0, trees: 0, bushes: 0, logs: 0 }, safe_candidates: 0, usd_sha256: '',
    },
  };
  // Robot (radius 0.50m) passes cleanly through the 1.30m doorway at y=0
  const doorHit = sweptCollision(mockTerrain, [], 3, 0, 7, 0, 0.5, { bodyHeightM: 0.6 });
  assert.equal(doorHit, null, 'compact OBB doorway must allow 0.50m robot through 1.30m gap');
  // Robot hits the thin 0.22m wall at y=2.0
  const wallHit = sweptCollision(mockTerrain, [], 3, 2.0, 7, 2.0, 0.5, { bodyHeightM: 0.6 });
  assert.ok(wallHit !== null, 'thin 0.22m OBB wall must block robot');
  console.log('2. Miami finite-difference slopes & compact OBB doorway/wall proxies PASSED');
}

// 3. Transactional depth affine calibration & admission gate
{
  const N = 256;
  const pred = new Float32Array(N);
  const sens = new Float32Array(N);
  for (let i = 0; i < N; i++) {
    pred[i] = 0.5 + (i / N) * 2.5;
    // True affine relation D = 1.35 * pred + 0.25 with tiny deterministic jitter
    sens[i] = 1.35 * pred[i] + 0.25 + ((i % 5) - 2) * 0.005;
  }
  const ok = calibrateAndGateDepthFrame(pred, sens, { translationM: 0.15 });
  assert.equal(ok.admitted, true);
  assert.equal(ok.usedAffine, true);
  assert.ok(Math.abs(ok.scale - 1.35) < 0.02, `scale=${ok.scale}`);
  assert.ok(Math.abs(ok.bias - 0.25) < 0.03, `bias=${ok.bias}`);
  assert.ok(ok.e50M <= 0.10 && ok.e90M <= 0.20);
  assert.equal(ok.rsiGuardSignal.markLocalUnknown, false);

  // Corrupted frame (heavy noise / outliers) must be rejected and raise RSI guard signal
  const badPred = new Float32Array(N);
  for (let i = 0; i < N; i++) {
    badPred[i] = pred[i] + (i % 2 === 0 ? 1.2 : -0.9);
  }
  const rej = calibrateAndGateDepthFrame(badPred, sens, { translationM: 0.15 });
  assert.equal(rej.admitted, false);
  assert.equal(rej.reason, 'residual_exceeded');
  assert.equal(rej.rsiGuardSignal.markLocalUnknown, true);
  assert.ok(rej.rsiGuardSignal.travSigmaBoost > 0.08);
  assert.equal(rej.rsiGuardSignal.suggestedAction, 'route:guarded_arc');

  // Insufficient matches (< 128) must be rejected
  const sparse = calibrateAndGateDepthFrame(pred.subarray(0, 80), sens.subarray(0, 80));
  assert.equal(sparse.admitted, false);
  assert.equal(sparse.reason, 'insufficient_matches');
  console.log('3. Transactional depth affine calibration & RSI guard signal PASSED');
}

// 4. Nav3RToRsiPatchAdapter: 12m rolling window, lower-envelope ground, dynamic filter, decay, OBB clustering
{
  const adapter = new Nav3RToRsiPatchAdapter({
    windowRadiusM: 12.0,
    cellSizeM: 0.5,
    decayTauSec: 2.0,
    minConfidence: 0.15,
  });

  // Ingest sloped ground + overhead canopy (z = ground + 2.5m, must NOT distort ground or block Go2)
  // + static wall at x=4, y in [-1, 1], z in [ground+0.3, ground+1.2]
  const pts = [];
  const slopeGrad = Math.tan((15 * Math.PI) / 180);
  for (let x = -6; x <= 8; x += 0.5) {
    for (let y = -5; y <= 5; y += 0.5) {
      const gz = x * slopeGrad;
      pts.push({ x, y, z: gz, confidence: 0.95 });
      pts.push({ x, y, z: gz + 2.5, confidence: 0.9 }); // canopy
    }
  }
  for (let y = -1.0; y <= 1.0; y += 0.5) {
    const gz = 4.0 * slopeGrad;
    pts.push({ x: 4.0, y, z: gz + 0.35, confidence: 0.95 });
    pts.push({ x: 4.0, y, z: gz + 0.55, confidence: 0.95 });
  }
  // Convert to OpenGL Y-up to verify ingestion transform
  const glPts = pts.map((p) => {
    const [gx, gy, gz] = rsiZUpToOpenglYUp([p.x, p.y, p.z]);
    return { x: gx, y: gy, z: gz, confidence: p.confidence };
  });
  adapter.ingestFrame({ robotPoseRsi: [0, 0, 0], timeSec: 0, points: glPts, coordinateFrame: 'opengl_yup' });

  // Dynamic pedestrian moving > 1.8m across frames must be filtered out
  for (let k = 0; k <= 5; k++) {
    const px = 2.0 + k * 0.6; // total disp = 3.0m > 1.8m
    adapter.ingestFrame({
      robotPoseRsi: [0, 0, 0],
      timeSec: 0.2 * (k + 1),
      points: [{ x: px, y: 2.5, z: px * slopeGrad + 0.45, confidence: 0.9, trackId: 'ped_1' }],
      coordinateFrame: 'rsi_zup',
    });
  }
  assert.ok(adapter.getGuardTelemetry().dynamicPointsFiltered >= 2, 'dynamic track must be filtered');

  // Patch built at t=1.2s must preserve ground slope (~15 deg), ignore canopy, and extract wall OBB
  const patch = adapter.buildTerrainPatch();
  const s = sampleTerrainSlopeDeg(patch, 0, 0);
  assert.ok(Math.abs(s - 15.0) < 1.5, `expected ~15 deg ground slope, got ${s}`);
  assert.ok(patch.obstacles.length >= 1, 'static wall must be clustered into OBB');
  const wallObs = patch.obstacles.find((o) => Math.abs(o.x - 4.0) < 0.75);
  assert.ok(wallObs && wallObs.sizeXY && wallObs.zRange, 'wall must be an OBB with sizeXY and zRange');

  // Verify rejected depth frame does NOT freeze map, only raises travSigmaBoost
  const badPredArr = Float32Array.from({ length: 200 }, (_, i) => 1.0 + (i % 3) * 0.8);
  const badSensArr = Float32Array.from({ length: 200 }, (_, i) => 4.0 - (i % 2) * 2.5);
  const badGate = calibrateAndGateDepthFrame(badPredArr, badSensArr);
  const rejRes = adapter.ingestFrame({
    robotPoseRsi: [0, 0, 0],
    timeSec: 1.5,
    points: [{ x: 1, y: 0, z: 99, confidence: 1 }],
    coordinateFrame: 'rsi_zup',
    depthGate: badGate,
  });
  assert.equal(rejRes.admitted, false);
  assert.ok(adapter.getGuardTelemetry().activeCellCount > 50, 'map must not be wiped/frozen on gate reject');
  assert.ok(adapter.getGuardTelemetry().currentTravSigmaBoost > 0.08);

  // Verify confidence time-decay prunes stale SLAM-drift ghost cells after 10s without observation
  adapter.stepWindowAndDecay(0, 0, 12.0);
  assert.equal(adapter.getGuardTelemetry().activeCellCount, 0, 'stale unrefreshed cells must decay away');
  assert.ok(adapter.getGuardTelemetry().decayedCellsPruned > 0);

  // Verify 12m rolling window evicts old cells when robot travels 50m
  adapter.ingestFrame({
    robotPoseRsi: [0, 0, 0],
    timeSec: 12.5,
    points: [{ x: 0, y: 0, z: 0, confidence: 1 }],
    coordinateFrame: 'rsi_zup',
  });
  adapter.stepWindowAndDecay(50, 0, 13.0);
  assert.equal(adapter.getGuardTelemetry().activeCellCount, 0, 'out-of-window cells must be evicted');
  assert.ok(adapter.getGuardTelemetry().evictedOutOfWindowCells > 0);
  console.log('4. Nav3RToRsiPatchAdapter (window, lower-env ground, dynamic filter, decay, OBB) PASSED');
}

// 5. Generic validCells unknown-pit rejection in RsiSimulationEngine (NO isSmall3dgs/drive/miami flags!)
{
  const cols = 41;
  const rows = 29;
  const stepM = 0.5;
  const heights = new Float32Array(rows * cols);
  const slopesDeg = new Float32Array(rows * cols);
  const validCells = new Uint8Array(rows * cols).fill(1);
  // Carve an unobserved pit (validCells = 0) directly on the straight line between (2, 7) and (18, 7)
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const x = c * stepM;
      const y = r * stepM;
      if (x >= 8.5 && x <= 11.5 && y >= 6.0 && y <= 8.0) {
        validCells[r * cols + c] = 0;
      }
    }
  }
  const customTerrain = {
    sceneId: 'wild_A', // intentionally NOT small3dgs, drive, or miami!
    isSmall3dgs: false,
    rows,
    cols,
    gridSize: cols,
    minX: 0,
    maxX: (cols - 1) * stepM,
    minY: 0,
    maxY: (rows - 1) * stepM,
    stepX: stepM,
    stepY: stepM,
    stepM,
    minZ: 0,
    maxZ: 1,
    heights,
    slopesDeg,
    validCells,
    obstacles: [],
    tasks: {
      schema: 'custom_ext_recon_v1',
      seed: 1,
      usd: '',
      goal_success_radius_m: 1.0,
      splits: {
        dev: [
          {
            start_idx: 0,
            goal_idx: 1,
            start_xyz: [2, 7, 0],
            goal_xyz: [18, 7, 0],
            goal_distance_m: 16,
            initial_yaw_rad: 0,
            elev_delta_m: 0,
            slope_ratio: 0,
            start_clearance_m: 3,
            goal_clearance_m: 3,
            corridor_obstacles: 0,
            obstacle_types: {},
            route_id: 'EXT-PIT-01',
            split: 'dev',
            max_nav_steps: 240,
          },
        ],
        protection: [],
        confirm: [],
      },
    },
    buildMeta: {
      seed: 1, step_m: stepM, source: 'external_recon', height_m: [0, 1], slope_deg_p50_p90_p99_max: [0, 0, 0, 0],
      vertices: rows * cols, triangles: 0, counts: { rocks: 0, trees: 0, bushes: 0, logs: 0 }, safe_candidates: 1, usd_sha256: '',
    },
  };

  const eng = new RsiSimulationEngine(customTerrain, {
    sceneId: 'wild_A',
    robotId: 'go2',
    slamId: 'ekf_odom_lidar_2d',
    mappingId: '3dgs_physics',
    rsiNavEnabled: true,
    rsiNavModuleId: 'regime_cegis_54d',
    routeId: 'EXT-PIT-01',
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1,
    cameraMode: 'follow',
    customGoal: null,
  });
  eng.start();
  // Verify A* plannedPath detours around the unknown pit
  const planned = eng.getSnapshot().plannedPath;
  assert.ok(
    planned.some(([, py]) => Math.abs(py - 7.0) > 1.2),
    'A* planner must detour around validCells=0 pit even without isSmall3dgs/drive/miami flags'
  );
  let enteredPit = false;
  for (let i = 0; i < 450; i++) {
    eng.step(0.1);
    const snap = eng.getSnapshot();
    const [gx, gy] = snap.poseGt;
    if (gx >= 8.7 && gx <= 11.3 && gy >= 6.2 && gy <= 7.8) {
      enteredPit = true;
    }
    if (snap.status !== 'running') break;
  }
  const finalSnap = eng.getSnapshot();
  assert.equal(enteredPit, false, 'robot must route around validCells=0 unknown pit on custom TerrainData');
  assert.equal(finalSnap.status, 'arrived', `expected arrived, got ${finalSnap.status}`);
  console.log('5. Generic validCells=0 unknown-pit rejection on custom TerrainData PASSED');
}

// 6. 1-2Hz PersistentSemanticProposer
{
  const proposer = new PersistentSemanticProposer({ minIntervalSec: 0.5, requiredPersistence: 2, maxDriftM: 1.0 });
  const r1 = proposer.submitDetections(0.0, [
    { label: 'transformer_bay', x: 12.0, y: -4.0, z: 0.8, confidence: 0.82, timestampSec: 0.0 },
  ]);
  assert.equal(r1.ran, true);
  assert.equal(r1.proposal, null, 'single-frame detection must wait for persistence=2');

  // Rate-limited within 0.5s window
  const rFast = proposer.submitDetections(0.2, [
    { label: 'transformer_bay', x: 12.1, y: -4.0, z: 0.8, confidence: 0.85, timestampSec: 0.2 },
  ]);
  assert.equal(rFast.ran, false, 'calls faster than 2Hz must be rate-limited');

  // Second frame at 0.55s within 1.0m drift -> verified proposal emitted
  const r2 = proposer.submitDetections(0.55, [
    { label: 'transformer_bay', x: 12.3, y: -4.2, z: 0.85, confidence: 0.88, timestampSec: 0.55 },
  ]);
  assert.equal(r2.ran, true);
  assert.ok(r2.proposal !== null);
  assert.equal(r2.proposal.label, 'transformer_bay');
  assert.equal(r2.proposal.persistenceCount, 2);
  console.log('6. 1-2Hz PersistentSemanticProposer PASSED');
}

console.log('ALL NAV3R ADAPTER & RSI CONTRACT TESTS PASSED.');
