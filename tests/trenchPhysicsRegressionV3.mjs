#!/usr/bin/env node
/**
 * V3 Targeted Safe-Stop & Full Trench Physics Regression Suite.
 *
 * Preserves v1 and v2 reports, dist/, and live 5294/5394 previews untouched.
 * Writes ONLY new v3 artifacts:
 *   - reports/kosmo1124_trench_physics/regression_summary_v3.json
 *   - reports/kosmo1124_trench_physics/REGRESSION_REPORT_V3.md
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

function runTrenchScenario(spec, maxTimeSec = 12.0, options = {}) {
  const mappingId = options.mappingId ?? '3dgs_physics';
  const cfg = {
    sceneId: 'indoor_kosmo1124',
    robotId: 'go2',
    slamId: 'fast_lio2',
    mappingId,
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
  if (
    spec.id === 'normal_planner_edge_avoid' ||
    spec.id === 'normal_planner_deck_edge_avoid' ||
    spec.id === 'normal_planner_deck_edge_avoid_coremem'
  ) {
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
    mappingId,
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

const deckForcedSpec = {
  id: 'forced_open_trench_from_deck',
  label: '1A. 盖板台面强制越无盖开口 (实跌落底)',
  startPose: [24.32, -1.225, 0.1394, Math.PI / 2],
  goalXY: [24.32, 0.8],
  forcedDrive: { vMps: 0.85, wRadps: 0, bypassEdgeGuard: true },
};
const deckAvoidSpec = {
  id: 'normal_planner_deck_edge_avoid',
  label: '2A. 同盖板初态正常规划 (3dgs_physics 沟沿稳停)',
  startPose: [24.32, -1.225, 0.1394, Math.PI / 2],
  goalXY: [24.32, 0.8],
  forcedDrive: null,
};
const deckAvoidCoreMemSpec = {
  id: 'normal_planner_deck_edge_avoid_coremem',
  label: '2A-cm. 同盖板初态正常规划 (coremem_dual 沟沿稳停)',
  startPose: [24.32, -1.225, 0.1394, Math.PI / 2],
  goalXY: [24.32, 0.8],
  forcedDrive: null,
};
const coverDwellSpec = {
  id: 'cover_plate_center_dwell',
  label: '3A-dwell. 盖板中心静置站立支撑 (2.0s)',
  startPose: [24.32, -1.225, 0.1394, 0],
  goalXY: [25.85, -1.225],
  forcedDrive: { vMps: 0, wRadps: 0, bypassEdgeGuard: false },
};
const coverDeckSpec = {
  id: 'cover_plate_on_deck_support',
  label: '3A-move. 真实盖板上方行进支撑',
  startPose: [23.95, -1.225, 0.1394, 0],
  goalXY: [24.65, -1.225],
  forcedDrive: null,
};

const origScenarios = terrain.trenchSupport.scenarios;
const resDeckForced = runTrenchScenario(deckForcedSpec, 8.0, { mappingId: '3dgs_physics' });
const resDeckAvoid = runTrenchScenario(deckAvoidSpec, 8.0, { mappingId: '3dgs_physics' });
const resDeckAvoidCm = runTrenchScenario(deckAvoidCoreMemSpec, 8.0, { mappingId: 'coremem_dual' });
const resCoverDwell = runTrenchScenario(coverDwellSpec, 2.0, {
  mappingId: '3dgs_physics',
  expectDwellTimeout: true,
});
const resCoverDeck = runTrenchScenario(coverDeckSpec, 8.0, { mappingId: '3dgs_physics' });
const resOrigAvoid = runTrenchScenario(origScenarios.normal_planner_edge_avoid, 10.0, {
  mappingId: '3dgs_physics',
});
const resOrigGround = runTrenchScenario(origScenarios.normal_ground_baseline, 12.0, {
  mappingId: '3dgs_physics',
});

const deckAvoidAssertions = (r) => [
  [
    'identical startPose to forced_open_trench_from_deck',
    JSON.stringify(r.startPose) === JSON.stringify(resDeckForced.startPose),
  ],
  ['fellIntoTrench === false', r.fellIntoTrench === false],
  ['status === stopped_blocked', r.status === 'stopped_blocked'],
  ['minSupportedFeet === 4', r.minSupportedFeet === 4],
  ['maxPitchDeg < 12', r.maxPitchDeg < 12],
  ['dropDepthM < 0.05', r.dropDepthM < 0.05],
  ['firstBottomContactTimeSec === null', r.firstBottomContactTimeSec === null],
  ['avoidanceOutcome === safe_stopped', r.avoidanceOutcome === 'safe_stopped'],
];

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
  normal_planner_deck_edge_avoid: summarizeChecks(resDeckAvoid, deckAvoidAssertions(resDeckAvoid)),
  normal_planner_deck_edge_avoid_coremem: summarizeChecks(
    resDeckAvoidCm,
    deckAvoidAssertions(resDeckAvoidCm)
  ),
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

// Preserved honest unmet / blocked ground-to-deck legacy cases
const resOrigCoverCross = runTrenchScenario(origScenarios.cover_plate_support, 10.0, {
  mappingId: '3dgs_physics',
});
const resOrigForcedGround = runTrenchScenario(origScenarios.forced_open_trench, 8.0, {
  mappingId: '3dgs_physics',
});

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

// All 12 original routes regression (mappingId: 3dgs_physics)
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
const v3CoreAndRoutesPassed =
  coreAllPassed && coverCrossSafeStopVerified && cleanPassedCount === allRoutes.length;

const summary = {
  schema: 'kosmo1124_trench_regression_v3',
  generatedAt: new Date().toISOString(),
  physicsEngine: TRENCH_PHYSICS_ENGINE_ID,
  isPhysX: TRENCH_PHYSICS_IS_PHYSX,
  stepClimbLimitM: TRENCH_STEP_CLIMB_LIMIT_M,
  modelNote: `${TRENCH_PHYSICS_MODEL_NOTE}; v3 fixes terminal safe-stop detection on Deck/Ground when A* finds no safe route across open trench or >0.20m steps.`,
  geometryVerificationGate: {
    passed: Boolean(extractDoc.verificationPassed),
    status: extractDoc.verificationPassed ? 'PASS' : 'HOLD',
    failedChecks: failedGeomChecks,
    openPairDerived: Boolean(extractDoc.checks?.openPairDerived),
    routes12ClearOfOpenTrench: Boolean(extractDoc.checks?.routes12ClearOfOpenTrench),
    minRouteDistToOpenTrenchM: extractDoc.route12ClearanceAudit?.minRouteDistToOpenTrenchM ?? null,
    note: 'Preserved strict 0.34m BFS HOLD status; NEVER overridden by physics diagnostics.',
  },
  v3CoreAndRoutesPassed,
  unmetItemsExplicit: [
    'geometryVerificationGate: HOLD (openPairDerived=false in strict 0.34m BFS)',
    'cover_plate_ground_crossing_original: UNMET crossing (real ~0.317m cover curb > 0.20m step limit; verified conservative safe_stop)',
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
const outJsonPath = path.join(REPORT_DIR, 'regression_summary_v3.json');
writeFileSync(outJsonPath, JSON.stringify(summary, null, 2));

const mdLines = [
  '# Kosmo1124 V3 终态安全停机与电缆沟物理回归报告',
  '',
  `- 生成时间: ${summary.generatedAt}`,
  `- 动力学引擎: \`${TRENCH_PHYSICS_ENGINE_ID}\` (isPhysX=\`${TRENCH_PHYSICS_IS_PHYSX}\`)`,
  `- 真实最大可攀爬台阶阈值: \`${TRENCH_STEP_CLIMB_LIMIT_M.toFixed(2)} m\``,
  `- **几何验证总门控 (Geometry Gate)**: **${summary.geometryVerificationGate.status}** (verificationPassed=\`${summary.geometryVerificationGate.passed}\`, failedChecks=\`${failedGeomChecks.join(', ') || 'none'}\`)`,
  `- **V3 核心物理 + Deck稳停 + 12路线回归**: **${v3CoreAndRoutesPassed ? 'PASS' : 'FAIL'}**`,
  '',
  '## V3 核心控制场景结果',
  '',
  '| 场景 | mapping | 结果 | 终态 | stop/avoidance | 耗时(s) | 最低Z(m) | 峰值下落(m) | 最小支撑脚 | 最大俯仰(°) |',
  '|---|---|---:|---|---|---:|---:|---:|---:|---:|',
  ...Object.values(coreScenarios).map(
    (r) =>
      `| ${r.label} | ${r.mappingId} | ${r.passed ? 'PASS' : 'FAIL'} | ${r.status} | ${r.avoidanceOutcome ?? r.stopReason} | ${r.simTimeSec.toFixed(2)} | ${r.minZ.toFixed(4)} | ${r.peakDropDepthM.toFixed(4)} | ${r.minSupportedFeet} | ${r.maxPitchDeg.toFixed(1)} |`
  ),
  '',
  '## 明确未达标 / 物理受阻项（如实保留，未计作通过跨越）',
  '',
  `- \`cover_plate_ground_crossing_original\`: crossingPassed=\`false\` (${unmetOrBlockedDiagnostics.cover_plate_ground_crossing_original.reason}), safeStopVerified=\`${coverCrossSafeStopVerified}\`, status=\`${resOrigCoverCross.status}\``,
  `- \`forced_open_trench_from_ground_original\`: groundApproachOutcome=\`${groundApproachOutcome}\`, status=\`${resOrigForcedGround.status}\`, stopReason=\`${resOrigForcedGround.stopReason}\``,
  '',
  `## 原 12 条路线回归 (${cleanPassedCount}/${routeResults.length} 无碰撞无跌落通过)`,
  '',
];

const outMdPath = path.join(REPORT_DIR, 'REGRESSION_REPORT_V3.md');
writeFileSync(outMdPath, mdLines.join('\n'));

console.log('=== Kosmo1124 Trench V3 Regression Summary ===');
console.log(`Geometry Gate: ${summary.geometryVerificationGate.status} (openPairDerived=${summary.geometryVerificationGate.openPairDerived})`);
console.log(`Physics Engine: ${TRENCH_PHYSICS_ENGINE_ID} (isPhysX=${TRENCH_PHYSICS_IS_PHYSX})`);
for (const r of Object.values(coreScenarios)) {
  console.log(
    `  [${r.passed ? 'PASS' : 'FAIL'}] ${r.id} (${r.mappingId}): status=${r.status}, t=${r.simTimeSec}s, minZ=${r.minZ}, peakDrop=${r.peakDropDepthM}, minFeet=${r.minSupportedFeet}, maxPitch=${r.maxPitchDeg}deg, gateBlocks=${r.gateBlockCount}, avoid=${r.avoidanceOutcome}`
  );
  if (!r.passed) {
    console.error(`    Failed assertions: ${r.failedAssertions.join('; ')}`);
  }
}
console.log(`  12 original routes (3dgs_physics): ${cleanPassedCount}/${routeResults.length} clean & trench-safe`);
console.log(`New v3 reports written: ${outJsonPath}, ${outMdPath}`);

if (!v3CoreAndRoutesPassed) {
  process.exit(1);
}
