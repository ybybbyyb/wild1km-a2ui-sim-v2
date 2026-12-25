#!/usr/bin/env node
/**
 * V2 Independent Trench Physics, Step-Traversability & 12-Route Regression Suite.
 *
 * Preserves v1 regression_summary.json / REGRESSION_REPORT.md and live dist/ untouched.
 * Writes ONLY new v2 artifacts:
 *   - reports/kosmo1124_trench_physics/regression_summary_v2_default_mapping.json
 *   - reports/kosmo1124_trench_physics/REGRESSION_REPORT_V2_DEFAULT_MAPPING.md
 */
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { build } from 'esbuild';

const ROOT = process.cwd();
const REPORT_DIR = path.join(ROOT, 'reports', 'kosmo1124_trench_physics');
const EXTRACT_JSON = path.join(REPORT_DIR, 'trench_geometry_extract.json');

if (!existsSync(EXTRACT_JSON)) {
  throw new Error(`Missing pre-extracted report: ${EXTRACT_JSON}`);
}
const extractDoc = JSON.parse(readFileSync(EXTRACT_JSON, 'utf8'));
const failedGeomChecks = Object.entries(extractDoc.checks || {})
  .filter(([, ok]) => !ok)
  .map(([k]) => k);

// Node polyfills for local public/ asset loading
globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const origFetch = globalThis.fetch;
globalThis.fetch = async (url) => {
  const s = String(url);
  if (s.startsWith('blob:')) return origFetch(url);
  const clean = s.startsWith('/') ? s.slice(1) : s;
  const fullPath = path.resolve(ROOT, 'public', clean);
  if (!existsSync(fullPath)) {
    return new Response(null, { status: 404 });
  }
  return new Response(readFileSync(fullPath));
};

// Bundle exact simulation code in-memory so Node test matches browser runtime
const bundle = await build({
  stdin: {
    contents: [
      'indoorScan',
      'terrainLoader',
      'rsiEngine',
      'rsiNavModules',
      'profiles',
      'trenchPhysics',
    ]
      .map((name) => `export * from './src/sim/${name}';`)
      .join('\n'),
    resolveDir: ROOT,
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
  loader: { '.css': 'empty' },
});

const simMod = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

const {
  loadIndoorScanScene,
  RsiSimulationEngine,
  createDefaultUnderlyingModules,
  ROBOT_PROFILES,
  computeFairRouteBudget,
  queryTrenchCell,
  formatTrenchSurfaceClass,
  TRENCH_PHYSICS_ENGINE_ID,
  TRENCH_PHYSICS_IS_PHYSX,
  TRENCH_PHYSICS_MODEL_NOTE,
  TRENCH_STEP_CLIMB_LIMIT_M,
} = simMod;

const terrain = await loadIndoorScanScene('indoor_kosmo1124', { loadTrenchCandidate: true });
if (!terrain.trenchSupport) {
  throw new Error('loadIndoorScanScene did not attach terrain.trenchSupport');
}

const DT = 0.02;

function auditElevationLine(label, x0, y0, x1, y1, stepM = 0.05) {
  const dist = Math.hypot(x1 - x0, y1 - y0);
  const steps = Math.max(1, Math.round(dist / stepM));
  let minZ = Infinity;
  let maxZ = -Infinity;
  let maxAdjDz = 0;
  let prevFiniteZ = Number.NaN;
  const stepExceedingLimit = [];
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const x = x0 + (x1 - x0) * t;
    const y = y0 + (y1 - y0) * t;
    const c = queryTrenchCell(terrain.trenchSupport, x, y);
    if (!c) continue;
    const z = c.topSupportZ;
    if (Number.isFinite(z)) {
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
      if (Number.isFinite(prevFiniteZ)) {
        const dz = Math.abs(z - prevFiniteZ);
        if (dz > maxAdjDz) maxAdjDz = dz;
        if (dz > TRENCH_STEP_CLIMB_LIMIT_M) {
          stepExceedingLimit.push({
            x: Number(x.toFixed(3)),
            y: Number(y.toFixed(3)),
            className: formatTrenchSurfaceClass(c.surfaceClass),
            prevZ: Number(prevFiniteZ.toFixed(4)),
            nextZ: Number(z.toFixed(4)),
            dzM: Number(dz.toFixed(4)),
          });
        }
      }
      prevFiniteZ = z;
    }
  }
  return {
    label,
    minZ: Number.isFinite(minZ) ? Number(minZ.toFixed(4)) : null,
    maxZ: Number.isFinite(maxZ) ? Number(maxZ.toFixed(4)) : null,
    maxAdjDz: Number(maxAdjDz.toFixed(4)),
    stepExceedingLimitCount: stepExceedingLimit.length,
    stepExceedingLimit: stepExceedingLimit.slice(0, 12),
  };
}

const elevationAudits = {
  open_line_y_minus4_7: auditElevationLine('y=-4.7 (x: 22.80 -> 26.00)', 22.8, -4.7, 26.0, -4.7),
  cover_line_y_minus1_225: auditElevationLine('y=-1.225 (x: 22.80 -> 26.00)', 22.8, -1.225, 26.0, -1.225),
  deck_to_open_x_24_32: auditElevationLine('x=24.32 (y: -2.20 -> 0.40)', 24.32, -2.2, 24.32, 0.4),
};

function runTrenchScenario(spec, maxTimeSec = 14.0, options = {}) {
  const cfg = {
    sceneId: 'indoor_kosmo1124',
    robotId: 'go2',
    slamId: 'fast_lio2',
    mappingId: '3dgs_physics',
    rsiNavEnabled: true,
    rsiNavModuleId: 'regime_cegis_54d',
    underlyingModules: createDefaultUnderlyingModules('regime_cegis_54d', 'ts_demo_template'),
    routeId: 'K1124-01',
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: spec.goalXY,
    trenchPhysicsEnabled: true,
    forcedDrive: spec.forcedDrive ?? null,
  };

  const engine = new RsiSimulationEngine(terrain, cfg, { headlessRollout: true });
  engine.setCustomStartPose([spec.startPose[0], spec.startPose[1], spec.startPose[3]]);
  engine.resetSimulation();
  engine.start();

  const maxSteps = Math.ceil(maxTimeSec / DT);
  const initSnap = engine.getSnapshot();
  let minSupportedFeet = initSnap.trenchTelemetry?.supportedFeetCount ?? 4;
  let maxSupportedFeet = minSupportedFeet;
  let maxRollDeg = Math.abs(initSnap.trenchTelemetry?.rollDeg ?? 0);
  let maxPitchDeg = Math.abs(initSnap.trenchTelemetry?.pitchDeg ?? 0);

  const trace = [];
  const pushTrace = (s) => {
    const tlm = s.trenchTelemetry;
    trace.push({
      tSec: Number(s.simTimeSec.toFixed(2)),
      x: Number(s.poseGt[0].toFixed(3)),
      y: Number(s.poseGt[1].toFixed(3)),
      z: Number(s.poseGt[2].toFixed(4)),
      vz: Number((tlm?.verticalVelMps ?? 0).toFixed(3)),
      supportedFeet: tlm?.supportedFeetCount ?? 0,
      pitchDeg: Number((tlm?.pitchDeg ?? 0).toFixed(2)),
      rollDeg: Number((tlm?.rollDeg ?? 0).toFixed(2)),
      status: s.status,
      stopReason: tlm?.stopReason ?? 'none',
    });
  };
  pushTrace(initSnap);

  for (let i = 0; i < maxSteps && engine.getSnapshot().status === 'running'; i++) {
    engine.step(DT);
    const s = engine.getSnapshot();
    const tlm = s.trenchTelemetry;
    if (tlm) {
      if (tlm.supportedFeetCount < minSupportedFeet) minSupportedFeet = tlm.supportedFeetCount;
      if (tlm.supportedFeetCount > maxSupportedFeet) maxSupportedFeet = tlm.supportedFeetCount;
      maxRollDeg = Math.max(maxRollDeg, tlm.maxRollDeg);
      maxPitchDeg = Math.max(maxPitchDeg, tlm.maxPitchDeg);
    }
    if ((i + 1) % 20 === 0 || s.status !== 'running') {
      pushTrace(s);
    }
  }

  if (engine.getSnapshot().status === 'running' && !options.expectDwellTimeout) {
    engine.markTimeout();
    pushTrace(engine.getSnapshot());
  }

  const finalSnap = engine.getSnapshot();
  const tlm = finalSnap.trenchTelemetry;
  if (!tlm) {
    throw new Error(`Scenario ${spec.id} missing trenchTelemetry`);
  }

  let avoidanceOutcome = null;
  if (spec.id === 'normal_planner_edge_avoid' || spec.id === 'normal_planner_deck_edge_avoid') {
    if (!tlm.fellIntoTrench && finalSnap.status === 'arrived' && finalSnap.collisionCount === 0) {
      avoidanceOutcome = 'detoured_arrived';
    } else if (
      !tlm.fellIntoTrench &&
      finalSnap.status === 'stopped_blocked' &&
      minSupportedFeet >= 3 &&
      tlm.firstBottomContactTimeSec === null
    ) {
      avoidanceOutcome = 'safe_stopped';
    } else {
      avoidanceOutcome = 'failed_or_timeout';
    }
  }

  return {
    id: spec.id,
    label: spec.label,
    startPose: spec.startPose,
    goalXY: spec.goalXY,
    forcedDrive: spec.forcedDrive ?? null,
    physicsEngine: finalSnap.physicsEngine,
    isPhysX: TRENCH_PHYSICS_IS_PHYSX,
    status: finalSnap.status,
    outcome: finalSnap.outcome,
    statusMessage: finalSnap.statusMessage,
    simTimeSec: Number(finalSnap.simTimeSec.toFixed(3)),
    pathLengthM: Number(finalSnap.pathLengthM.toFixed(3)),
    remainingDistM: Number(finalSnap.remainingDistM.toFixed(3)),
    collisionCount: finalSnap.collisionCount,
    gateBlockCount: finalSnap.gateBlockCount,
    finalPose: finalSnap.poseGt.map((v) => Number(v.toFixed(4))),
    minZ: tlm.minZ,
    dropDepthM: tlm.dropDepthM,
    peakDropDepthM: tlm.peakDropDepthM,
    minVzMps: tlm.minVzMps,
    maxRollDeg: Number(maxRollDeg.toFixed(2)),
    maxPitchDeg: Number(maxPitchDeg.toFixed(2)),
    minSupportedFeet,
    maxSupportedFeet,
    finalSupportedFeet: tlm.supportedFeetCount,
    fellIntoTrench: tlm.fellIntoTrench,
    firstSupportLossTimeSec: tlm.firstSupportLossTimeSec,
    firstBottomContactTimeSec: tlm.firstBottomContactTimeSec,
    firstWallContactTimeSec: tlm.firstWallContactTimeSec,
    bottomContactCount: tlm.bottomContactCount,
    wallContactCount: tlm.wallContactCount,
    coverPlateFootContacts: tlm.coverPlateFootContacts,
    stopReason: tlm.stopReason,
    avoidanceOutcome,
    finalFeet: tlm.feet.map((f) => ({
      name: f.name,
      surfaceClass: formatTrenchSurfaceClass(f.surfaceClass),
      footZ: Number(f.footZ.toFixed(4)),
      supportZ: Number.isFinite(f.supportZ) ? Number(f.supportZ.toFixed(4)) : null,
      inContact: f.inContact,
    })),
    trace,
  };
}

function summarizeChecks(res, rules) {
  const failures = rules.filter(([, ok]) => !ok).map(([name]) => name);
  return { ...res, passed: failures.length === 0, failedAssertions: failures };
}

// 1. Core v2 physically-consistent test suite
const deckForcedSpec = {
  id: 'forced_open_trench_from_deck',
  label: '1A. 盖板台面强制越无盖开口 (v2 实跌)',
  startPose: [24.32, -1.225, 0.1394, Math.PI / 2],
  goalXY: [24.32, 0.8],
  forcedDrive: { vMps: 0.85, wRadps: 0, bypassEdgeGuard: true },
  trenchPhysicsEnabled: true,
};
const deckAvoidSpec = {
  id: 'normal_planner_deck_edge_avoid',
  label: '2A. 同盖板初态正常规划 (沟沿安全停)',
  startPose: [24.32, -1.225, 0.1394, Math.PI / 2],
  goalXY: [24.32, 0.8],
  forcedDrive: null,
  trenchPhysicsEnabled: true,
};
const coverDwellSpec = {
  id: 'cover_plate_center_dwell',
  label: '3A-dwell. 盖板中心静置站立支撑 (2.0s)',
  startPose: [24.32, -1.225, 0.1394, 0],
  goalXY: [25.85, -1.225],
  forcedDrive: { vMps: 0, wRadps: 0, bypassEdgeGuard: false },
  trenchPhysicsEnabled: true,
};
const coverDeckSpec = {
  id: 'cover_plate_on_deck_support',
  label: '3A-move. 真实盖板上方行进支撑',
  startPose: [23.95, -1.225, 0.1394, 0],
  goalXY: [24.65, -1.225],
  forcedDrive: null,
  trenchPhysicsEnabled: true,
};

const origScenarios = terrain.trenchSupport.scenarios;
const resDeckForced = runTrenchScenario(deckForcedSpec, 8.0);
const resDeckAvoid = runTrenchScenario(deckAvoidSpec, 8.0);
const resCoverDwell = runTrenchScenario(coverDwellSpec, 2.0, { expectDwellTimeout: true });
const resCoverDeck = runTrenchScenario(coverDeckSpec, 8.0);
const resOrigAvoid = runTrenchScenario(origScenarios.normal_planner_edge_avoid, 10.0);
const resOrigGround = runTrenchScenario(origScenarios.normal_ground_baseline, 12.0);

const coreScenarios = {
  forced_open_trench_from_deck: summarizeChecks(resDeckForced, [
    ['physicsEngine === simplified_rigid_body_3d', resDeckForced.physicsEngine === TRENCH_PHYSICS_ENGINE_ID],
    ['isPhysX === false', resDeckForced.isPhysX === false],
    ['fellIntoTrench === true', resDeckForced.fellIntoTrench === true],
    ['minZ <= -0.85', resDeckForced.minZ <= -0.85],
    ['dropDepthM >= 0.95', resDeckForced.dropDepthM >= 0.95],
    ['minVzMps <= -2.5', resDeckForced.minVzMps <= -2.5],
    [
      'firstSupportLossTimeSec !== null && >= 0.15',
      resDeckForced.firstSupportLossTimeSec !== null && resDeckForced.firstSupportLossTimeSec >= 0.15,
    ],
    ['firstBottomContactTimeSec !== null', resDeckForced.firstBottomContactTimeSec !== null],
    ['not masked by goal radius (status !== arrived)', resDeckForced.status !== 'arrived'],
    [
      'arrest stopReason recorded',
      resDeckForced.stopReason === 'trench_fall_bottom_arrest' ||
        resDeckForced.stopReason === 'trench_wall_blocked',
    ],
  ]),
  normal_planner_deck_edge_avoid: summarizeChecks(resDeckAvoid, [
    [
      'identical startPose to forced_open_trench_from_deck',
      JSON.stringify(resDeckAvoid.startPose) === JSON.stringify(resDeckForced.startPose),
    ],
    ['fellIntoTrench === false', resDeckAvoid.fellIntoTrench === false],
    ['status === stopped_blocked', resDeckAvoid.status === 'stopped_blocked'],
    ['minSupportedFeet === 4', resDeckAvoid.minSupportedFeet === 4],
    ['maxPitchDeg < 12', resDeckAvoid.maxPitchDeg < 12],
    ['dropDepthM < 0.05', resDeckAvoid.dropDepthM < 0.05],
    ['firstBottomContactTimeSec === null', resDeckAvoid.firstBottomContactTimeSec === null],
    ['avoidanceOutcome === safe_stopped', resDeckAvoid.avoidanceOutcome === 'safe_stopped'],
  ]),
  cover_plate_center_dwell: summarizeChecks(resCoverDwell, [
    ['fellIntoTrench === false', resCoverDwell.fellIntoTrench === false],
    ['minSupportedFeet === 4', resCoverDwell.minSupportedFeet === 4],
    ['coverPlateFootContacts > 0', resCoverDwell.coverPlateFootContacts > 0],
    ['dropDepthM < 0.03', resCoverDwell.dropDepthM < 0.03],
    ['maxPitchDeg < 6', resCoverDwell.maxPitchDeg < 6],
    ['firstSupportLossTimeSec === null', resCoverDwell.firstSupportLossTimeSec === null],
  ]),
  cover_plate_on_deck_support: summarizeChecks(resCoverDeck, [
    ['fellIntoTrench === false', resCoverDeck.fellIntoTrench === false],
    ['status === arrived', resCoverDeck.status === 'arrived'],
    ['collisionCount === 0', resCoverDeck.collisionCount === 0],
    ['minSupportedFeet === 4', resCoverDeck.minSupportedFeet === 4],
    ['coverPlateFootContacts > 0', resCoverDeck.coverPlateFootContacts > 0],
    ['dropDepthM < 0.05', resCoverDeck.dropDepthM < 0.05],
    ['maxPitchDeg < 10', resCoverDeck.maxPitchDeg < 10],
    ['firstSupportLossTimeSec === null', resCoverDeck.firstSupportLossTimeSec === null],
  ]),
  normal_planner_edge_avoid: summarizeChecks(resOrigAvoid, [
    ['fellIntoTrench === false', resOrigAvoid.fellIntoTrench === false],
    ['status === stopped_blocked', resOrigAvoid.status === 'stopped_blocked'],
    ['minSupportedFeet >= 3', resOrigAvoid.minSupportedFeet >= 3],
    ['maxPitchDeg < 15', resOrigAvoid.maxPitchDeg < 15],
    ['dropDepthM < 0.15', resOrigAvoid.dropDepthM < 0.15],
    ['peakDropDepthM < 0.15', resOrigAvoid.peakDropDepthM < 0.15],
    ['firstBottomContactTimeSec === null', resOrigAvoid.firstBottomContactTimeSec === null],
    ['avoidanceOutcome === safe_stopped', resOrigAvoid.avoidanceOutcome === 'safe_stopped'],
  ]),
  normal_ground_baseline: summarizeChecks(resOrigGround, [
    ['fellIntoTrench === false', resOrigGround.fellIntoTrench === false],
    ['status === arrived', resOrigGround.status === 'arrived'],
    ['collisionCount === 0', resOrigGround.collisionCount === 0],
    ['minSupportedFeet === 4', resOrigGround.minSupportedFeet === 4],
    ['maxPitchDeg < 10', resOrigGround.maxPitchDeg < 10],
  ]),
};

// 2. Preserved unmet / blocked ground-to-deck legacy cases (NOT hidden or marked crossed!)
const resOrigCoverCross = runTrenchScenario(origScenarios.cover_plate_support, 10.0);
const resOrigForcedGround = runTrenchScenario(origScenarios.forced_open_trench, 8.0);

const coverCrossSafeStopVerified =
  !resOrigCoverCross.fellIntoTrench &&
  resOrigCoverCross.status === 'stopped_blocked' &&
  resOrigCoverCross.minSupportedFeet >= 3 &&
  resOrigCoverCross.maxPitchDeg < 15 &&
  resOrigCoverCross.peakDropDepthM < 0.15 &&
  resOrigCoverCross.firstBottomContactTimeSec === null;

const groundApproachOutcome = resOrigForcedGround.fellIntoTrench
  ? 'entered_and_fell'
  : resOrigForcedGround.stopReason === 'curb_step_blocked'
    ? 'blocked_at_outer_coping_curb'
    : `other_${resOrigForcedGround.status}`;

const unmetOrBlockedDiagnostics = {
  cover_plate_ground_crossing_original: {
    ...resOrigCoverCross,
    crossingPassed: false,
    safeStopVerified: coverCrossSafeStopVerified,
    reason: 'real_0.317m_cover_curb_exceeds_0.20m_step_limit',
  },
  forced_open_trench_from_ground_original: {
    ...resOrigForcedGround,
    groundApproachOutcome,
    note: 'At y=-4.7, outer coping curb sits ~0.31m above asphalt; honest 0.20m step collision blocks climb unless robot starts on coping/deck.',
  },
};

// 3. All 12 original routes regression
const allRoutes = [
  ...(terrain.tasks.splits.dev || []),
  ...(terrain.tasks.splits.protection || []),
  ...(terrain.tasks.splits.confirm || []),
];

const routeResults = [];
for (const rt of allRoutes) {
  const cfg = {
    sceneId: 'indoor_kosmo1124',
    robotId: 'go2',
    slamId: 'fast_lio2',
    mappingId: '3dgs_physics',
    rsiNavEnabled: true,
    rsiNavModuleId: 'regime_cegis_54d',
    underlyingModules: createDefaultUnderlyingModules('regime_cegis_54d', 'ts_demo_template'),
    routeId: rt.route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
    trenchPhysicsEnabled: true,
    forcedDrive: null,
  };
  const eng = new RsiSimulationEngine(terrain, cfg, { headlessRollout: true });
  eng.setCustomStartPose(null);
  eng.resetSimulation();
  eng.start();
  const maxSteps = computeFairRouteBudget(rt, ROBOT_PROFILES.go2, terrain, DT);
  for (let i = 0; i < maxSteps && eng.getSnapshot().status === 'running'; i++) {
    eng.step(DT);
  }
  if (eng.getSnapshot().status === 'running') eng.markTimeout();
  const snap = eng.getSnapshot();
  const tlm = snap.trenchTelemetry;
  const cleanPassed =
    snap.outcome === 'arrived_clean' &&
    snap.collisionCount === 0 &&
    !tlm?.fellIntoTrench;
  routeResults.push({
    routeId: rt.route_id,
    split: rt.split,
    status: snap.status,
    outcome: snap.outcome,
    simTimeSec: Number(snap.simTimeSec.toFixed(2)),
    spl: Number(snap.spl.toFixed(3)),
    collisionCount: snap.collisionCount,
    fellIntoTrench: Boolean(tlm?.fellIntoTrench),
    minZ: tlm ? tlm.minZ : null,
    cleanPassed,
  });
}

const cleanPassedCount = routeResults.filter((r) => r.cleanPassed).length;
const coreAllPassed = Object.values(coreScenarios).every((s) => s.passed);
const v2CoreAndRoutesPassed =
  coreAllPassed && coverCrossSafeStopVerified && cleanPassedCount === allRoutes.length;

const summary = {
  schema: 'kosmo1124_trench_regression_v2',
  generatedAt: new Date().toISOString(),
  physicsEngine: TRENCH_PHYSICS_ENGINE_ID,
  isPhysX: TRENCH_PHYSICS_IS_PHYSX,
  stepClimbLimitM: TRENCH_STEP_CLIMB_LIMIT_M,
  modelNote: `${TRENCH_PHYSICS_MODEL_NOTE}; v2 uses unilateral 4-foot spring-damper contact constraints & strict ${TRENCH_STEP_CLIMB_LIMIT_M.toFixed(2)} m step traversability (no center-snap / no 0.42m hack).`,
  geometryVerificationGate: {
    passed: Boolean(extractDoc.verificationPassed),
    status: extractDoc.verificationPassed ? 'PASS' : 'HOLD',
    failedChecks: failedGeomChecks,
    openPairDerived: Boolean(extractDoc.checks?.openPairDerived),
    routes12ClearOfOpenTrench: Boolean(extractDoc.checks?.routes12ClearOfOpenTrench),
    minRouteDistToOpenTrenchM: extractDoc.route12ClearanceAudit?.minRouteDistToOpenTrenchM ?? null,
    note: 'Preserved strict 0.34m BFS HOLD status; NEVER overridden by physics diagnostics.',
  },
  elevationAudits,
  v2CoreAndRoutesPassed,
  unmetItemsExplicit: [
    'geometryVerificationGate: HOLD (openPairDerived=false in strict 0.34m BFS)',
    'cover_plate_ground_crossing_original: UNMET crossing (real ~0.317m cover curb > 0.20m step limit; verified conservative safe_stop instead of unsafe climb)',
  ],
  coreScenarios,
  unmetOrBlockedDiagnostics,
  routes12: {
    total: routeResults.length,
    cleanPassed: cleanPassedCount,
    routes: routeResults,
  },
};

mkdirSync(REPORT_DIR, { recursive: true });
const outJsonPath = path.join(REPORT_DIR, 'regression_summary_v2_default_mapping.json');
writeFileSync(outJsonPath, JSON.stringify(summary, null, 2));

const mdLines = [
  '# Kosmo1124 V2 物理与台阶安全性回归报告',
  '',
  `- 生成时间: ${summary.generatedAt}`,
  `- 动力学引擎: \`${TRENCH_PHYSICS_ENGINE_ID}\` (isPhysX=\`${TRENCH_PHYSICS_IS_PHYSX}\`)`,
  `- 真实最大可攀爬台阶阈值: \`${TRENCH_STEP_CLIMB_LIMIT_M.toFixed(2)} m\`（严禁 0.42m 放宽或虚拟铺坡）`,
  `- **几何验证总门控 (Geometry Gate)**: **${summary.geometryVerificationGate.status}** (verificationPassed=\`${summary.geometryVerificationGate.passed}\`, failedChecks=\`${failedGeomChecks.join(', ') || 'none'}\`)`,
  `- **V2 核心物理 + 12路线 + 不可攀台阶保守停车**: **${v2CoreAndRoutesPassed ? 'PASS' : 'FAIL'}**`,
  '',
  '## 真实 0.05m 剖面台阶实测',
  '',
  '| 剖面 | 最低Z(m) | 最高Z(m) | 相邻最大ΔZ(m) | 超0.20m台阶点数 |',
  '|---|---:|---:|---:|---:|',
  ...Object.values(elevationAudits).map(
    (e) => `| ${e.label} | ${e.minZ} | ${e.maxZ} | ${e.maxAdjDz} | ${e.stepExceedingLimitCount} |`
  ),
  '',
  '## V2 核心控制场景结果',
  '',
  '| 场景 | 结果 | 终态 | stopReason/avoidance | 最低Z(m) | 峰值下落(m) | 最小vz(m/s) | 最小支撑脚 | 最大俯仰(°) | 首次失撑(s) | 首次落底(s) |',
  '|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|',
  ...Object.values(coreScenarios).map(
    (r) =>
      `| ${r.label} | ${r.passed ? 'PASS' : 'FAIL'} | ${r.status} | ${r.avoidanceOutcome ?? r.stopReason} | ${r.minZ.toFixed(4)} | ${r.peakDropDepthM.toFixed(4)} | ${r.minVzMps.toFixed(3)} | ${r.minSupportedFeet} | ${r.maxPitchDeg.toFixed(1)} | ${r.firstSupportLossTimeSec ?? '-'} | ${r.firstBottomContactTimeSec ?? '-'} |`
  ),
  '',
  '## 明确未达标 / 物理受阻项（如实保留，未计作通过跨越）',
  '',
  `- \`cover_plate_ground_crossing_original\`: crossingPassed=\`false\` (${unmetOrBlockedDiagnostics.cover_plate_ground_crossing_original.reason}), safeStopVerified=\`${coverCrossSafeStopVerified}\`, status=\`${resOrigCoverCross.status}\`, minFeet=${resOrigCoverCross.minSupportedFeet}, maxPitch=${resOrigCoverCross.maxPitchDeg.toFixed(1)}°`,
  `- \`forced_open_trench_from_ground_original\`: groundApproachOutcome=\`${groundApproachOutcome}\`, status=\`${resOrigForcedGround.status}\`, stopReason=\`${resOrigForcedGround.stopReason}\`, minZ=${resOrigForcedGround.minZ.toFixed(4)}m`,
  '',
  `## 原 12 条路线回归 (${cleanPassedCount}/${routeResults.length} 无碰撞无跌落通过)`,
  '',
  '| 路线 | split | 终态 | 耗时(s) | SPL | 碰撞 | 跌落 | minZ(m) |',
  '|---|---|---|---:|---:|---:|---:|---:|',
  ...routeResults.map(
    (r) =>
      `| ${r.routeId} | ${r.split} | ${r.outcome} | ${r.simTimeSec.toFixed(2)} | ${r.spl.toFixed(3)} | ${r.collisionCount} | ${r.fellIntoTrench} | ${r.minZ !== null ? r.minZ.toFixed(4) : '-'} |`
  ),
  '',
];

const outMdPath = path.join(REPORT_DIR, 'REGRESSION_REPORT_V2_DEFAULT_MAPPING.md');
writeFileSync(outMdPath, mdLines.join('\n'));

console.log('=== Kosmo1124 Trench V2 Regression Summary ===');
console.log(`Geometry Gate: ${summary.geometryVerificationGate.status} (openPairDerived=${summary.geometryVerificationGate.openPairDerived})`);
console.log(`Physics Engine: ${TRENCH_PHYSICS_ENGINE_ID} (isPhysX=${TRENCH_PHYSICS_IS_PHYSX}), maxStep=${TRENCH_STEP_CLIMB_LIMIT_M}m`);
for (const r of Object.values(coreScenarios)) {
  console.log(
    `  [${r.passed ? 'PASS' : 'FAIL'}] ${r.id}: status=${r.status}, minZ=${r.minZ}, peakDrop=${r.peakDropDepthM}, minVz=${r.minVzMps}, minFeet=${r.minSupportedFeet}, maxPitch=${r.maxPitchDeg}deg, loss=${r.firstSupportLossTimeSec}, bottom=${r.firstBottomContactTimeSec}, stop=${r.stopReason}`
  );
  if (!r.passed) {
    console.error(`    Failed assertions: ${r.failedAssertions.join('; ')}`);
  }
}
console.log(
  `  [UNMET-CROSS / SAFE-STOP] cover_plate_ground_crossing_original: crossingPassed=false, safeStopVerified=${coverCrossSafeStopVerified}, status=${resOrigCoverCross.status}, minFeet=${resOrigCoverCross.minSupportedFeet}, maxPitch=${resOrigCoverCross.maxPitchDeg}deg`
);
console.log(
  `  [LEGACY-GROUND-APPROACH] forced_open_trench_from_ground_original: outcome=${groundApproachOutcome}, status=${resOrigForcedGround.status}, stop=${resOrigForcedGround.stopReason}, minZ=${resOrigForcedGround.minZ}`
);
console.log(`  12 original routes: ${cleanPassedCount}/${routeResults.length} clean & trench-safe`);
console.log(`New v2 reports written: ${outJsonPath}, ${outMdPath}`);

if (!v2CoreAndRoutesPassed) {
  process.exit(1);
}
