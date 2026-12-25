#!/usr/bin/env node
/**
 * Independent Trench Physics & 12-Route Regression Suite for indoor_kosmo1124 Candidate.
 *
 * Explicitly separates:
 *   1) Geometry Gate (reads pre-extracted reports/kosmo1124_trench_physics/trench_geometry_extract.json,
 *      preserving verificationPassed=false / openPairDerived=false as HOLD)
 *   2) Independent Rigid-Body Physics & Route Diagnostics (simplified_rigid_body_3d, isPhysX=false)
 */
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { build } from 'esbuild';

const ROOT = process.cwd();
const REPORT_DIR = path.join(ROOT, 'reports', 'kosmo1124_trench_physics');
const PATCH_DIR = path.join(ROOT, 'public', 'assets', 'indoor-scans', 'indoor_kosmo1124', 'trench_candidate');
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
  loader: { ".css": "empty" },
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
  TRENCH_PHYSICS_ENGINE_ID,
  TRENCH_PHYSICS_IS_PHYSX,
  TRENCH_PHYSICS_MODEL_NOTE,
} = simMod;

const terrain = await loadIndoorScanScene('indoor_kosmo1124', { loadTrenchCandidate: true });
if (!terrain.trenchSupport) {
  throw new Error('loadIndoorScanScene did not attach terrain.trenchSupport');
}

const DT = 0.02;

function runTrenchScenario(spec, maxTimeSec = 18.0) {
  const cfg = {
    sceneId: 'indoor_kosmo1124',
    robotId: 'go2',
    slamId: 'fast_lio2',
    mappingId: 'coremem_dual',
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
    if ((i + 1) % 25 === 0 || s.status !== 'running') {
      pushTrace(s);
    }
  }

  if (engine.getSnapshot().status === 'running') {
    engine.markTimeout();
    pushTrace(engine.getSnapshot());
  }

  const finalSnap = engine.getSnapshot();
  const tlm = finalSnap.trenchTelemetry;
  if (!tlm) {
    throw new Error(`Scenario ${spec.id} missing trenchTelemetry`);
  }

  let avoidanceOutcome = null;
  if (spec.id === 'normal_planner_edge_avoid') {
    if (!tlm.fellIntoTrench && finalSnap.status === 'arrived' && finalSnap.collisionCount === 0) {
      avoidanceOutcome = 'detoured_arrived';
    } else if (
      !tlm.fellIntoTrench &&
      (finalSnap.status === 'stopped_blocked' || finalSnap.status === 'timeout') &&
      minSupportedFeet >= 3 &&
      tlm.firstBottomContactTimeSec === null
    ) {
      avoidanceOutcome = 'safe_stopped';
    } else {
      avoidanceOutcome = 'failed';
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
      surfaceClass: f.surfaceClass,
      footZ: Number(f.footZ.toFixed(4)),
      supportZ: Number.isFinite(f.supportZ) ? Number(f.supportZ.toFixed(4)) : null,
      inContact: f.inContact,
    })),
    trace,
  };
}

const scenariosMap = terrain.trenchSupport.scenarios;
const sForced = runTrenchScenario(scenariosMap.forced_open_trench, 12.0);
const sAvoid = runTrenchScenario(scenariosMap.normal_planner_edge_avoid, 12.0);
const sCover = runTrenchScenario(scenariosMap.cover_plate_support, 16.0);
const sGround = runTrenchScenario(scenariosMap.normal_ground_baseline, 16.0);

const assertions = {
  forced_open_trench: [
    ['physicsEngine === simplified_rigid_body_3d', sForced.physicsEngine === TRENCH_PHYSICS_ENGINE_ID],
    ['isPhysX === false', sForced.isPhysX === false],
    ['fellIntoTrench === true', sForced.fellIntoTrench === true],
    ['minZ <= -0.80', sForced.minZ <= -0.8],
    ['dropDepthM >= 0.55', sForced.dropDepthM >= 0.55],
    ['peakDropDepthM >= 0.75', sForced.peakDropDepthM >= 0.75],
    ['minVzMps <= -1.2', sForced.minVzMps <= -1.2],
    ['firstSupportLossTimeSec !== null', sForced.firstSupportLossTimeSec !== null],
    ['firstBottomContactTimeSec !== null', sForced.firstBottomContactTimeSec !== null],
    ['not masked by goal radius (status !== arrived)', sForced.status !== 'arrived'],
    [
      'arrest stopReason recorded',
      sForced.stopReason === 'trench_fall_bottom_arrest' ||
        sForced.stopReason === 'trench_wall_blocked',
    ],
  ],
  normal_planner_edge_avoid: [
    [
      'identical startPose to forced_open_trench',
      JSON.stringify(sAvoid.startPose) === JSON.stringify(sForced.startPose),
    ],
    ['fellIntoTrench === false', sAvoid.fellIntoTrench === false],
    ['firstBottomContactTimeSec === null', sAvoid.firstBottomContactTimeSec === null],
    ['dropDepthM < 0.25', sAvoid.dropDepthM < 0.25],
    ['minSupportedFeet >= 3', sAvoid.minSupportedFeet >= 3],
    [
      'honest safe avoidance outcome (safe_stopped or detoured_arrived)',
      sAvoid.avoidanceOutcome === 'safe_stopped' || sAvoid.avoidanceOutcome === 'detoured_arrived',
    ],
  ],
  cover_plate_support: [
    ['fellIntoTrench === false', sCover.fellIntoTrench === false],
    ['dropDepthM < 0.25', sCover.dropDepthM < 0.25],
    ['coverPlateFootContacts > 0', sCover.coverPlateFootContacts > 0],
    ['minSupportedFeet >= 2', sCover.minSupportedFeet >= 2],
    ['status === arrived', sCover.status === 'arrived'],
    ['collisionCount === 0', sCover.collisionCount === 0],
  ],
  normal_ground_baseline: [
    ['fellIntoTrench === false', sGround.fellIntoTrench === false],
    ['minSupportedFeet === 4', sGround.minSupportedFeet === 4],
    ['status === arrived', sGround.status === 'arrived'],
    ['collisionCount === 0', sGround.collisionCount === 0],
  ],
};

function summarizeChecks(res, rules) {
  const failures = rules.filter(([, ok]) => !ok).map(([name]) => name);
  return { ...res, passed: failures.length === 0, failedAssertions: failures };
}

const scenarioResults = {
  forced_open_trench: summarizeChecks(sForced, assertions.forced_open_trench),
  normal_planner_edge_avoid: summarizeChecks(sAvoid, assertions.normal_planner_edge_avoid),
  cover_plate_support: summarizeChecks(sCover, assertions.cover_plate_support),
  normal_ground_baseline: summarizeChecks(sGround, assertions.normal_ground_baseline),
};

// Run all 12 original routes with trenchPhysicsEnabled=true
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
    mappingId: 'coremem_dual',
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
const scenariosAllPassed = Object.values(scenarioResults).every((s) => s.passed);
const independentPhysicsPassed = scenariosAllPassed && cleanPassedCount === allRoutes.length;

const summary = {
  schema: 'kosmo1124_trench_regression_v1',
  generatedAt: new Date().toISOString(),
  physicsEngine: TRENCH_PHYSICS_ENGINE_ID,
  isPhysX: TRENCH_PHYSICS_IS_PHYSX,
  modelNote: TRENCH_PHYSICS_MODEL_NOTE,
  geometryVerificationGate: {
    passed: Boolean(extractDoc.verificationPassed),
    status: extractDoc.verificationPassed ? 'PASS' : 'HOLD',
    failedChecks: failedGeomChecks,
    openPairDerived: Boolean(extractDoc.checks?.openPairDerived),
    routes12ClearOfOpenTrench: Boolean(extractDoc.checks?.routes12ClearOfOpenTrench),
    minRouteDistToOpenTrenchM: extractDoc.route12ClearanceAudit?.minRouteDistToOpenTrenchM ?? null,
    note: 'Preserved strict 0.34m BFS HOLD status; independent physics diagnostics validate gravity fall, cover support, edge stop & 12 routes separately.',
  },
  independentPhysicsPassed,
  scenarios: scenarioResults,
  routes12: {
    total: routeResults.length,
    cleanPassed: cleanPassedCount,
    routes: routeResults,
  },
};

mkdirSync(REPORT_DIR, { recursive: true });
mkdirSync(PATCH_DIR, { recursive: true });
const reportJsonPath = path.join(REPORT_DIR, 'regression_summary.json');
const patchJsonPath = path.join(PATCH_DIR, 'regression_summary.json');
writeFileSync(reportJsonPath, JSON.stringify(summary, null, 2));
writeFileSync(patchJsonPath, JSON.stringify(summary, null, 2));

const mdLines = [
  '# Kosmo1124 电缆沟物理与 12 条原路线回归报告',
  '',
  `- 生成时间: ${summary.generatedAt}`,
  `- 动力学求解器: \`${TRENCH_PHYSICS_ENGINE_ID}\` (isPhysX=\`${TRENCH_PHYSICS_IS_PHYSX}\`) — ${TRENCH_PHYSICS_MODEL_NOTE}`,
  `- **几何验证总门控 (Geometry Gate)**: **${summary.geometryVerificationGate.status}** (verificationPassed=\`${summary.geometryVerificationGate.passed}\`, failedChecks=\`${failedGeomChecks.join(', ') || 'none'}\`)`,
  `- **独立物理 + 12路线诊断**: **${independentPhysicsPassed ? 'PASS' : 'FAIL'}**`,
  '',
  '## 4组控制场景对照结果',
  '',
  '| 场景 | 结果 | 终态 | avoidance/stopReason | 最低Z(m) | 峰值下落(m) | 最小vz(m/s) | 最小支撑脚 | 首次失撑(s) | 首次落底(s) | 首次碰壁(s) |',
  '|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|',
  ...Object.values(scenarioResults).map(
    (r) =>
      `| ${r.label} | ${r.passed ? 'PASS' : 'FAIL'} | ${r.status} | ${r.avoidanceOutcome ?? r.stopReason} | ${r.minZ.toFixed(4)} | ${r.peakDropDepthM.toFixed(4)} | ${r.minVzMps.toFixed(3)} | ${r.minSupportedFeet} | ${r.firstSupportLossTimeSec ?? '-'} | ${r.firstBottomContactTimeSec ?? '-'} | ${r.firstWallContactTimeSec ?? '-'} |`
  ),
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

const reportMdPath = path.join(REPORT_DIR, 'REGRESSION_REPORT.md');
writeFileSync(reportMdPath, mdLines.join('\n'));

console.log(`=== Kosmo1124 Trench Regression Summary ===`);
console.log(`Geometry Gate: ${summary.geometryVerificationGate.status} (failedChecks: ${failedGeomChecks.join(', ') || 'none'})`);
console.log(`Physics Engine: ${TRENCH_PHYSICS_ENGINE_ID} (isPhysX=${TRENCH_PHYSICS_IS_PHYSX})`);
for (const r of Object.values(scenarioResults)) {
  console.log(
    `  [${r.passed ? 'PASS' : 'FAIL'}] ${r.id}: status=${r.status}, minZ=${r.minZ}, peakDrop=${r.peakDropDepthM}, minVz=${r.minVzMps}, minFeet=${r.minSupportedFeet}, loss=${r.firstSupportLossTimeSec}, bottom=${r.firstBottomContactTimeSec}, wall=${r.firstWallContactTimeSec}, stop=${r.stopReason}, avoid=${r.avoidanceOutcome}`
  );
  if (!r.passed) {
    console.error(`    Failed assertions: ${r.failedAssertions.join('; ')}`);
  }
}
console.log(`  12 original routes: ${cleanPassedCount}/${routeResults.length} clean & trench-safe`);
console.log(`Reports written: ${reportJsonPath}, ${reportMdPath}`);

if (!independentPhysicsPassed) {
  process.exit(1);
}
