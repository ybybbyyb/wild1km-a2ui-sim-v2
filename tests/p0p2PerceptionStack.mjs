// Run from project root: node tests/p0p2PerceptionStack.mjs
import assert from 'node:assert/strict';
import { performance } from 'node:perf_hooks';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['evidentialTraversability', 'outdoorPerceptionStack', 'rsiEngine', 'collision']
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
  EvidentialTraversabilityModel,
  DynamicStreetSplitter,
  LocalOccupancyPatchAdapter,
  OutdoorSubmapSlamBackend,
  OutdoorCoReMemProposer,
  RsiSimulationEngine,
} = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

// 1. P0 EVORA / WVN / CSG-Nav: tall grass false obstacle vs slippery flat ground + online WVN slip calibration
{
  const model = new EvidentialTraversabilityModel();

  const grass = model.evaluateCell({
    slopeDeg: 4.0,
    roughnessM: 0.35, // looks rough/tall geometrically
    unknownRatio: 0.05,
    surfaceClass: 'tall_grass',
    semanticConfidence: 0.9,
  });
  const wetMud = model.evaluateCell({
    slopeDeg: 1.0, // geometrically flat!
    roughnessM: 0.02,
    unknownRatio: 0.05,
    surfaceClass: 'wet_mud',
    semanticConfidence: 0.9,
  });
  const lowConf = model.evaluateCell({
    slopeDeg: 6.0,
    roughnessM: 0.15,
    unknownRatio: 0.35,
    surfaceClass: 'tall_grass',
    semanticConfidence: 0.2, // CSG-Nav low confidence fallback
  });

  assert.equal(grass.isFalseObstacle, true, 'tall grass with high conf & low slip must be flagged as false obstacle');
  assert.equal(grass.effectiveValid, true);
  assert.ok(wetMud.aleatoricRisk > 0.65, `wet flat mud must have high aleatoricRisk, got ${wetMud.aleatoricRisk}`);
  assert.ok(wetMud.travSigmaBoost > 0.08, `wet mud must elevate travSigmaBoost > 0.08, got ${wetMud.travSigmaBoost}`);
  assert.equal(wetMud.guardSignal.suggestedAction, 'route:guarded_arc');
  assert.ok(wetMud.continuousRiskCost > grass.continuousRiskCost * 2, 'wet mud risk must exceed tall grass');
  assert.equal(lowConf.isFalseObstacle, false, 'low semantic confidence must disable false-obstacle override');
  assert.ok(lowConf.travSigmaBoost > 0.08, 'CSG-Nav low confidence fallback must raise travSigmaBoost');

  // WVN online proprioceptive slip feedback: gravel becomes slick -> risk rises
  const gravelBefore = model.evaluateCell({
    slopeDeg: 3.0, roughnessM: 0.05, unknownRatio: 0.0, surfaceClass: 'gravel', semanticConfidence: 0.9,
  });
  for (let i = 0; i < 8; i++) model.updateSlipFeedback('gravel', 0.72, 3.0);
  const gravelAfter = model.evaluateCell({
    slopeDeg: 3.0, roughnessM: 0.05, unknownRatio: 0.0, surfaceClass: 'gravel', semanticConfidence: 0.9,
  });
  assert.ok(gravelAfter.aleatoricRisk > gravelBefore.aleatoricRisk + 0.3, 'WVN slip feedback must raise gravel risk');
  console.log('1. P0 EVORA/WVN/CSG-Nav (tall grass vs wet mud, WVN calibration, CSG-Nav gate) PASSED');
}

// 2. P1 DynamicStreetSplitter (OmniRe / Street Gaussians static OBB + dynamic rigid/non-rigid separation)
{
  const splitter = new DynamicStreetSplitter({ motionDispThresholdM: 1.8, cellSizeM: 0.5 });
  const frames = [];
  for (let f = 0; f < 6; f++) {
    const tSec = f * 0.4;
    const carX = -2.0 + f * 1.5; // moves 7.5m (rigid dynamic)
    const pedY = -1.0 + f * 0.4; // moves 2.0m (non-rigid dynamic)
    const pts = [];
    // Static road & roadside wall at y=3.5
    for (let x = -4; x <= 10; x += 0.5) {
      for (let y = -3; y <= 4; y += 0.5) {
        pts.push({ x, y, z: 0.0, confidence: 0.95 });
      }
      pts.push({ x, y: 3.5, z: 0.45, confidence: 0.95 });
    }
    // Dynamic vehicle & pedestrian points (must be stripped from static map)
    pts.push({ x: carX, y: 0.0, z: 0.5, confidence: 0.95 });
    pts.push({ x: 3.0, y: pedY, z: 0.5, confidence: 0.95 });

    frames.push({
      tSec,
      points: pts,
      actors: [
        { id: 'car_1', cls: 'VEHICLE', x: carX, y: 0.0, z: 0.0, yaw: 0, l: 4.2, w: 1.8, h: 1.5 },
        { id: 'ped_1', cls: 'PEDESTRIAN', x: 3.0, y: pedY, z: 0.0, yaw: Math.PI / 2, l: 0.6, w: 0.6, h: 1.7 },
        { id: 'parked_1', cls: 'STATIC_PROP', x: 8.0, y: -2.5, z: 0.0, yaw: 0, l: 1.0, w: 1.0, h: 1.2 },
      ],
    });
  }
  const split = splitter.splitSequence(frames);
  assert.equal(split.dynamicTracks.length, 2, 'must extract moving vehicle + pedestrian');
  assert.ok(split.dynamicTracks.some((t) => t.id === 'ped_1' && t.isNonRigid));
  assert.ok(split.dynamicTracks.some((t) => t.id === 'car_1' && !t.isNonRigid));
  assert.ok(split.removedDynamicPointCount >= 10, 'dynamic actor points must be stripped from static terrain');
  assert.ok(split.staticTerrain.obstacles.length >= 1, 'static roadside wall must be preserved as OBB');
  assert.equal(split.replayDynamicObstacles.length, 2);
  console.log('2. P1 DynamicStreetSplitter (static OBB + rigid/non-rigid dynamic replay) PASSED');
}

// 3. P1 LocalOccupancyPatchAdapter (WalkOCC 3D occupancy -> TerrainData closed-loop navigation)
{
  const occ = new LocalOccupancyPatchAdapter({ windowRadiusM: 10.0, cellSizeM: 0.5, bodyHeightM: 0.60 });
  const voxels = [];
  for (let x = -2; x <= 10; x += 0.5) {
    for (let y = -4; y <= 4; y += 0.5) {
      voxels.push({ x, y, z: 0.0, occupancyProb: 0.92, confidence: 0.9 });
      voxels.push({ x, y, z: 2.2, occupancyProb: 0.9, confidence: 0.9 }); // high overhang (above Go2 0.60m)
    }
  }
  // Low-confidence noise voxel (must be rejected)
  voxels.push({ x: 3.0, y: 0.0, z: 0.4, occupancyProb: 0.8, confidence: 0.1 });
  // Thin static barrier at x=5, y in [-0.5, 0.5]
  voxels.push({ x: 5.0, y: -0.5, z: 0.4, occupancyProb: 0.95, confidence: 0.92 });
  voxels.push({ x: 5.0, y: 0.0, z: 0.4, occupancyProb: 0.95, confidence: 0.92 });
  voxels.push({ x: 5.0, y: 0.5, z: 0.4, occupancyProb: 0.95, confidence: 0.92 });

  const upd = occ.updateOccupancy({ robotPoseRsi: [4, 0, 0], timeSec: 0, voxels });
  assert.ok(upd.acceptedVoxels > 100);
  assert.equal(upd.rejectedLowConf, 1);

  const patch = occ.buildLocalPatch({
    tasks: {
      schema: 'walkocc_test_v1',
      seed: 1,
      usd: '',
      goal_success_radius_m: 1.0,
      splits: {
        dev: [{
          start_idx: 0, goal_idx: 1, start_xyz: [1, 0, 0], goal_xyz: [8.5, 0, 0],
          goal_distance_m: 7.5, initial_yaw_rad: 0, elev_delta_m: 0, slope_ratio: 0,
          start_clearance_m: 2, goal_clearance_m: 2, corridor_obstacles: 1, obstacle_types: {},
          route_id: 'OCC-01', split: 'dev', max_nav_steps: 200,
        }],
        protection: [], confirm: [],
      },
    },
  });
  assert.ok(patch.obstacles.length >= 1, 'thin barrier must be extracted as OBB');
  const eng = new RsiSimulationEngine(patch, {
    sceneId: 'ashara_miami',
    robotId: 'go2',
    slamId: 'ekf_odom_lidar_2d',
    mappingId: '3dgs_physics',
    rsiNavEnabled: true,
    rsiNavModuleId: 'regime_cegis_54d',
    routeId: 'OCC-01',
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1,
    cameraMode: 'follow',
    customGoal: null,
  });
  eng.start();
  for (let i = 0; i < 200; i++) {
    eng.step(0.1);
    if (eng.getSnapshot().status !== 'running') break;
  }
  const snap = eng.getSnapshot();
  assert.equal(snap.collisionCount, 0, 'closed-loop nav on WalkOCC patch must have 0 collisions');
  assert.equal(snap.status, 'arrived', `expected arrived, got ${snap.status}`);
  console.log('3. P1 LocalOccupancyPatchAdapter (3D occupancy -> closed-loop RsiSimulationEngine) PASSED');
}

// 4. P2 OutdoorSubmapSlamBackend (1,050m travel, constant O(1) active submaps, archive/revisit, GNSS anchor)
{
  const backend = new OutdoorSubmapSlamBackend({ tileSizeM: 25.0, cellSizeM: 1.0, maxActiveSubmaps: 9 });
  const stepTimesMs = [];
  let trueX = 0;

  // Drive 1,050m in 210 steps of 5m with synthetic drift + periodic GNSS anchor every 50m
  for (let step = 0; step < 210; step++) {
    const t0 = performance.now();
    trueX += 5.0;
    backend.stepOdometryAndMap({
      deltaX: 5.0,
      deltaY: 0.0,
      deltaYaw: 0.0,
      driftIncrementXY: [0.06, 0.03],
      timeSec: step * 0.5,
      staticObservations: [
        { x: trueX, y: 0, z: 0.1 * Math.sin(trueX / 20), confidence: 0.9 },
        { x: trueX, y: 2.0, z: 0.0, confidence: 0.9 },
      ],
    });
    if ((step + 1) % 10 === 0) {
      backend.applyGnssAnchor([trueX, 0], 0.25);
    }
    stepTimesMs.push(performance.now() - t0);
  }

  const stats1km = backend.getStats();
  assert.ok(stats1km.activeSubmapCount <= 9, `active submaps must stay <= 9, got ${stats1km.activeSubmapCount}`);
  assert.ok(stats1km.archivedSubmapCount >= 30, `archived submaps should be >= 30 over 1km, got ${stats1km.archivedSubmapCount}`);
  assert.ok(stats1km.estimatedDriftM < 0.2, `GNSS-anchored drift must stay < 0.2m over 1km, got ${stats1km.estimatedDriftM}`);

  // Revisit origin submap -> verify restoration from archive
  backend.stepOdometryAndMap({
    deltaX: -trueX, deltaY: 0, deltaYaw: 0, timeSec: 120.0,
    staticObservations: [{ x: 2.0, y: 0, z: 0, confidence: 0.95 }],
  });
  assert.ok(backend.getStats().totalRevisitRestores >= 1, 'revisiting origin must restore archived submap');
  const exported = backend.exportActiveTerrainPatch(12.0);
  assert.ok(exported.validCells && exported.slopesDeg.length === exported.rows * exported.cols);

  stepTimesMs.sort((a, b) => a - b);
  const p95Ms = stepTimesMs[Math.floor(stepTimesMs.length * 0.95)];
  assert.ok(p95Ms < 5.0, `p95 submap step ${p95Ms.toFixed(3)}ms exceeded 5ms budget`);
  console.log(`4. P2 OutdoorSubmapSlamBackend (1050m, active=${stats1km.activeSubmapCount}, archived=${stats1km.archivedSubmapCount}, drift=${stats1km.estimatedDriftM.toFixed(4)}m, p95=${p95Ms.toFixed(3)}ms) PASSED`);
}

// 5. P2 OutdoorCoReMemProposer (multi-res coverage + 2Hz persistence gate + outdoor vocabulary)
{
  const coremem = new OutdoorCoReMemProposer({ coarseResM: 4.0, fineResM: 1.0, minIntervalSec: 0.5 });
  // Indoor label must be ignored; outdoor label requires 2 persistent frames
  const r1 = coremem.submitOutdoorDetections({
    timeSec: 0.0,
    robotXY: [0, 0],
    detections: [
      { label: 'sofa', x: 5, y: 0, z: 0.5, confidence: 0.99, timestampSec: 0.0 },
      { label: 'substation_gate', x: 18.0, y: -3.0, z: 1.5, confidence: 0.85, timestampSec: 0.0 },
    ],
  });
  assert.equal(r1.ran, true);
  assert.equal(r1.proposal, null);

  const rFast = coremem.submitOutdoorDetections({
    timeSec: 0.25,
    robotXY: [2, 0],
    detections: [{ label: 'substation_gate', x: 18.1, y: -3.1, z: 1.5, confidence: 0.88, timestampSec: 0.25 }],
  });
  assert.equal(rFast.ran, false);

  const r2 = coremem.submitOutdoorDetections({
    timeSec: 0.6,
    robotXY: [4, 0],
    detections: [{ label: 'substation_gate', x: 18.2, y: -3.1, z: 1.6, confidence: 0.91, timestampSec: 0.6 }],
  });
  assert.equal(r2.ran, true);
  assert.ok(r2.proposal !== null);
  assert.equal(r2.proposal.label, 'substation_gate');
  assert.equal(r2.proposal.persistenceCount, 2);
  assert.ok(r2.proposal.coarseCoverageRatio > 0 && r2.proposal.fineCoverageRatio > 0);
  console.log('5. P2 OutdoorCoReMemProposer (multi-res coverage + 2Hz outdoor persistence gate) PASSED');
}

console.log('ALL P0-P2 PERCEPTION STACK TESTS PASSED.');
