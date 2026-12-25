// Run from the project root with: node tests/rsiRuleAblation.mjs
import assert from 'node:assert/strict';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['terrainLoader', 'rsiEngine', 'rsiNavModules', 'profiles']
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
  DEFAULT_SYMBOLIC_GUARD_RULES,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

function makeSyntheticTerrain(opts) {
  const {
    sceneId = 'diag_rsi_scene',
    gridSize = 81,
    stepM = 0.25,
    obstacles = [],
    slopeRidge = false,
    routes = [],
  } = opts;
  const half = ((gridSize - 1) * stepM) / 2;
  const heights = new Float32Array(gridSize * gridSize);
  const slopesDeg = new Float32Array(gridSize * gridSize);
  const validCells = new Uint8Array(gridSize * gridSize).fill(1);
  for (let r = 0; r < gridSize; r++) {
    const y = -half + r * stepM;
    for (let c = 0; c < gridSize; c++) {
      const x = -half + c * stepM;
      const idx = r * gridSize + c;
      if (slopeRidge && x > -1.0 && x < 4.5) {
        // 21.5 deg full-width ridge triggers contact_loss_seen (> 0.72 * 28 deg = 20.16 deg) safely under go2 maxSlopeDeg=28
        heights[idx] = Math.max(0, x + 1.0) * Math.tan((21.5 * Math.PI) / 180);
        slopesDeg[idx] = 21.5;
      } else {
        heights[idx] = 0;
        slopesDeg[idx] = 0;
      }
    }
  }
  const routeList = routes.map((r, i) => ({
    route_id: r.route_id,
    route_family: r.route_family || 'diagnostic',
    start_idx: r.start_idx ?? 100 + i,
    start_xyz: [r.start_xyz[0], r.start_xyz[1], 0],
    goal_xyz: [r.goal_xyz[0], r.goal_xyz[1], 0],
    goal_distance_m: Math.hypot(r.goal_xyz[0] - r.start_xyz[0], r.goal_xyz[1] - r.start_xyz[1]),
    path_length_m: Math.hypot(r.goal_xyz[0] - r.start_xyz[0], r.goal_xyz[1] - r.start_xyz[1]),
    optimal_cost_m: Math.hypot(r.goal_xyz[0] - r.start_xyz[0], r.goal_xyz[1] - r.start_xyz[1]),
    max_nav_steps: r.max_nav_steps ?? 160,
    initial_yaw_rad: r.initial_yaw_rad ?? Math.atan2(r.goal_xyz[1] - r.start_xyz[1], r.goal_xyz[0] - r.start_xyz[0]),
    optimal_path_xy_m: [r.start_xyz, r.goal_xyz],
    astar_path_xy_m: r.astar_path_xy_m || [r.start_xyz, r.goal_xyz],
  }));

  return {
    sceneId,
    isSmall3dgs: false,
    rows: gridSize,
    cols: gridSize,
    gridSize,
    minX: -half,
    maxX: half,
    minY: -half,
    maxY: half,
    stepX: stepM,
    stepY: stepM,
    stepM,
    minZ: 0,
    maxZ: slopeRidge ? 2.5 : 0,
    heights,
    slopesDeg,
    validCells,
    obstacles,
    buildMeta: { seed: 20261216 },
    tasks: {
      goal_success_radius_m: 0.65,
      splits: {
        dev: routeList,
        protection: routeList,
        confirm: routeList,
      },
    },
  };
}

function makeConfig(terrain, routeId, overrides = {}) {
  return {
    sceneId: terrain.sceneId,
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: 'coremem_dual',
    rsiNavEnabled: true,
    rsiNavModuleId: 'symbolic_guard_56',
    routeId,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
    ...overrides,
  };
}

// 1. wild_A Gen 1 pure symbolic rule must NOT bundle speed/margin and must reject untriggered rule
const wildA = await loadWild1kmTerrain('wild_A');
const wildEngine = new RsiSimulationEngine(
  wildA,
  makeConfig(wildA, wildA.tasks.splits.dev[0].route_id)
);
const wildGen1 = wildEngine.triggerRsiGeneration({ proposalType: 'symbolic_rule' });
assert.equal(wildGen1.proposalType, 'symbolic_rule');
assert.equal(
  wildGen1.status,
  'REJECTED',
  'wild_A untriggered recent_blocks rule must NOT be promoted via bundled speed/margin'
);
assert.equal(wildGen1.actionDiffCount, 0, 'untriggered recent_blocks must have 0 action diff');
assert.ok(
  wildGen1.reason.includes('untriggered'),
  `expected untriggered reason, got: ${wildGen1.reason}`
);

// 2. Paired rule-ON vs rule-OFF diagnostic scenarios at strictly identical speed/margin/cadence/dt/map
const diagnostics = {};

// D1: tight_clearance -> extended_survey:on (narrow flanked corridor forcing freeRadiusM < 1.61m)
{
  const terrainD1 = makeSyntheticTerrain({
    sceneId: 'diag_tight_extended',
    obstacles: [
      { kind: 'barrier_wall', x: 1.8, y: 6.0, z: 0, radius: 4.8, sizeXY: [0.5, 9.4], scale: 1, yaw: 0, collidable: true },
      { kind: 'barrier_wall', x: 1.8, y: -6.0, z: 0, radius: 4.8, sizeXY: [0.5, 9.4], scale: 1, yaw: 0, collidable: true },
      { kind: 'rocks', x: 4.2, y: 0.25, z: 0, radius: 0.55, scale: 1, yaw: 0, collidable: true },
    ],
    routes: [{ route_id: 'd1_tight', start_xyz: [-2, 0], goal_xyz: [6.5, 0] }],
  });
  const eng = new RsiSimulationEngine(terrainD1, makeConfig(terrainD1, 'd1_tight'));
  const basePol = { marginBonusM: 0, reviewCadence: 1.0, speedBonusMps: 0, guardRules: [] };
  const rulePol = {
    marginBonusM: 0,
    reviewCadence: 1.0,
    speedBonusMps: 0,
    guardRules: [{ predicate: 'tight_clearance', action: 'extended_survey:on' }],
  };
  const paired = eng.comparePoliciesPairedRollout(terrainD1.tasks.splits.dev, basePol, rulePol);
  assert.ok((paired.candEval.ruleFireCounts['tight_clearance → extended_survey:on'] || 0) > 0, 'tight_clearance rule should fire');
  assert.ok(paired.actionDiffCount > 0, 'extended_survey:on must change chosen actions at identical speed/margin/cadence');
  assert.equal(paired.candEval.collisions, 0);
  diagnostics.d1_tight_extended_survey = paired;
}

// D2: occluded_cue -> route:guarded_arc (plus noisy_scan -> stat_trav:0.55)
{
  const terrainD2 = makeSyntheticTerrain({
    sceneId: 'diag_occluded_arc',
    obstacles: [
      { kind: 'barrier_wall', x: 2.0, y: 6.2, z: 0, radius: 4.8, sizeXY: [0.5, 9.2], scale: 1, yaw: 0, collidable: true },
      { kind: 'barrier_wall', x: 2.0, y: -6.2, z: 0, radius: 4.8, sizeXY: [0.5, 9.2], scale: 1, yaw: 0, collidable: true },
    ],
    routes: [{ route_id: 'd2_occluded', start_xyz: [-2, 0], goal_xyz: [6.0, 0] }],
  });
  const eng = new RsiSimulationEngine(
    terrainD2,
    makeConfig(terrainD2, 'd2_occluded', { asyncLatencyNoise: true })
  );
  const basePol = { marginBonusM: 0, reviewCadence: 1.0, speedBonusMps: 0, guardRules: [] };
  const rulePol = {
    marginBonusM: 0,
    reviewCadence: 1.0,
    speedBonusMps: 0,
    guardRules: [
      { predicate: 'occluded_cue', action: 'route:guarded_arc' },
      { predicate: 'noisy_scan', action: 'stat_trav:0.55' },
    ],
  };
  const paired = eng.comparePoliciesPairedRollout(terrainD2.tasks.splits.dev, basePol, rulePol);
  assert.ok((paired.candEval.ruleFireCounts['occluded_cue → route:guarded_arc'] || 0) > 0, 'occluded_cue should fire');
  assert.ok((paired.candEval.ruleFireCounts['noisy_scan → stat_trav:0.55'] || 0) > 0, 'noisy_scan should fire');
  assert.ok(paired.actionDiffCount > 0);
  assert.equal(paired.candEval.collisions, 0);
  diagnostics.d2_occluded_and_noisy_scan = paired;
}

// D3: recent_blocks -> bypass_replan:on (narrow staggered bottleneck causes blocks in guarded_pursuit until bypass_replan triggers)
{
  const terrainD3 = makeSyntheticTerrain({
    sceneId: 'diag_recent_blocks',
    obstacles: [
      { kind: 'barrier_wall', x: 1.5, y: 6.1, z: 0, radius: 4.8, sizeXY: [1.8, 9.2], scale: 1, yaw: 0, collidable: true },
      { kind: 'barrier_wall', x: 1.5, y: -6.1, z: 0, radius: 4.8, sizeXY: [1.8, 9.2], scale: 1, yaw: 0, collidable: true },
      { kind: 'rocks', x: 1.5, y: 0.45, z: 0, radius: 0.55, scale: 1, yaw: 0, collidable: true },
    ],
    routes: [
      {
        route_id: 'd3_recent_blocks',
        start_xyz: [-2.0, 0],
        goal_xyz: [6.0, 0],
      },
    ],
  });
  const eng = new RsiSimulationEngine(terrainD3, makeConfig(terrainD3, 'd3_recent_blocks'));
  const basePol = { marginBonusM: 0, reviewCadence: 1.0, speedBonusMps: 0, guardRules: [] };
  const rulePol = {
    marginBonusM: 0,
    reviewCadence: 1.0,
    speedBonusMps: 0,
    guardRules: [
      { predicate: 'recent_blocks', action: 'bypass_replan:on' },
      { predicate: 'recent_blocks', action: 'route:guarded_arc' },
    ],
  };
  const paired = eng.comparePoliciesPairedRollout(terrainD3.tasks.splits.dev, basePol, rulePol);
  assert.ok((paired.candEval.ruleFireCounts['recent_blocks → bypass_replan:on'] || 0) > 0, 'recent_blocks should trigger');
  assert.ok(paired.actionDiffCount > 0, 'bypass_replan:on should alter trajectory/replan action');
  assert.equal(paired.candEval.collisions, 0);
  diagnostics.d3_recent_blocks_bypass = paired;
}

// D4: contact_loss_seen + blackout_active on steep noisy slope
{
  const terrainD4 = makeSyntheticTerrain({
    sceneId: 'diag_contact_loss_blackout',
    slopeRidge: true,
    obstacles: [
      { kind: 'rocks', x: 2.0, y: 1.2, z: 0, radius: 0.5, scale: 1, yaw: 0, collidable: true },
    ],
    routes: [{ route_id: 'd4_slope_blackout', start_xyz: [-2, 0], goal_xyz: [6, 0] }],
  });
  const eng = new RsiSimulationEngine(
    terrainD4,
    makeConfig(terrainD4, 'd4_slope_blackout', { asyncLatencyNoise: true })
  );
  const basePol = { marginBonusM: 0, reviewCadence: 1.0, speedBonusMps: 0, guardRules: [] };
  const rulePol = {
    marginBonusM: 0,
    reviewCadence: 1.0,
    speedBonusMps: 0,
    guardRules: [
      { predicate: 'contact_loss_seen', action: 'stat_trav:0.55' },
      { predicate: 'blackout_active', action: 'cruise_speed:0.80' },
    ],
  };
  const paired = eng.comparePoliciesPairedRollout(terrainD4.tasks.splits.dev, basePol, rulePol);
  assert.ok((paired.candEval.ruleFireCounts['contact_loss_seen → stat_trav:0.55'] || 0) > 0);
  assert.ok((paired.candEval.ruleFireCounts['blackout_active → cruise_speed:0.80'] || 0) > 0);
  assert.ok(paired.actionDiffCount > 0);
  assert.equal(paired.candEval.collisions, 0);
  diagnostics.d4_contact_loss_blackout = paired;
}

// D5: recovery_mode with dynamic obstacles + 5-way decoupled separation
const terrainFiveWay = makeSyntheticTerrain({
  sceneId: 'diag_five_way',
  gridSize: 97,
  obstacles: [
    { kind: 'rocks', x: 2.0, y: 1.95, z: 0, radius: 0.75, scale: 1, yaw: 0, collidable: true },
    { kind: 'rocks', x: 4.5, y: -1.95, z: 0, radius: 0.75, scale: 1, yaw: 0, collidable: true },
  ],
  routes: [{ route_id: 'd5_recovery', start_xyz: [-4.0, 0], goal_xyz: [9.0, 0] }],
});
const eng5 = new RsiSimulationEngine(
  terrainFiveWay,
  makeConfig(terrainFiveWay, 'd5_recovery', { asyncLatencyNoise: true, dynamicObstacles: true })
);
const polOriginal = {
  marginBonusM: 0,
  reviewCadence: 1.0,
  speedBonusMps: 0,
  guardRules: DEFAULT_SYMBOLIC_GUARD_RULES,
};
const polSpeedOnly = {
  marginBonusM: 0.06,
  reviewCadence: 1.14,
  speedBonusMps: 0.12,
  guardRules: DEFAULT_SYMBOLIC_GUARD_RULES,
};
const extraRule = { predicate: 'tight_clearance', action: 'extended_survey:on' };
const extraRule2 = { predicate: 'occluded_cue', action: 'cruise_speed:0.80' };
const polRuleOnly = {
  marginBonusM: 0,
  reviewCadence: 1.0,
  speedBonusMps: 0,
  guardRules: [...DEFAULT_SYMBOLIC_GUARD_RULES, extraRule, extraRule2],
};
const polNoNewRule = {
  marginBonusM: 0.06,
  reviewCadence: 1.14,
  speedBonusMps: 0.12,
  guardRules: DEFAULT_SYMBOLIC_GUARD_RULES,
};
const polFull = {
  marginBonusM: 0.06,
  reviewCadence: 1.14,
  speedBonusMps: 0.12,
  guardRules: [...DEFAULT_SYMBOLIC_GUARD_RULES, extraRule, extraRule2],
};

const cmpRuleVsOrig = eng5.comparePoliciesPairedRollout(
  terrainFiveWay.tasks.splits.dev,
  polOriginal,
  polRuleOnly
);
const cmpFullVsNoRule = eng5.comparePoliciesPairedRollout(
  terrainFiveWay.tasks.splits.dev,
  polNoNewRule,
  polFull
);
const cmpSpeedVsOrig = eng5.comparePoliciesPairedRollout(
  terrainFiveWay.tasks.splits.dev,
  polOriginal,
  polSpeedOnly
);
assert.ok(cmpRuleVsOrig.actionDiffCount > 0, '5-way: ruleOnly must differ from original on diagnostic terrain');
assert.ok(cmpFullVsNoRule.actionDiffCount > 0, '5-way: full must differ from noNewRule');
assert.equal(cmpRuleVsOrig.candEval.collisions, 0);
assert.equal(cmpFullVsNoRule.candEval.collisions, 0);

// Also verify triggerRsiGeneration zero-collision gate rejects parameter tuning that collides (no speed-for-safety)
const unsafeTerrain = makeSyntheticTerrain({
  sceneId: 'diag_unsafe_speedup',
  obstacles: [
    { kind: 'rocks', x: 0.5, y: 0.25, z: 0, radius: 0.45, scale: 1, yaw: 0, collidable: true },
  ],
  routes: [{ route_id: 'u1', start_xyz: [-2, 0], goal_xyz: [4, 0] }],
});
const engUnsafe = new RsiSimulationEngine(unsafeTerrain, makeConfig(unsafeTerrain, 'u1'));
// Force Gen 2 param tuning (-0.10m margin, +0.20 m/s speed) after Gen 1
engUnsafe.triggerRsiGeneration({ proposalType: 'param_tuning' });
const gen2Param = engUnsafe.triggerRsiGeneration({ proposalType: 'param_tuning' });
if (gen2Param.devCollisions > 0 || gen2Param.protectionCollisions > 0) {
  assert.equal(gen2Param.status, 'REJECTED', 'colliding candidate must be REJECTED regardless of speed');
}

const outPath =
  '/Users/macbook/Documents/Codex/2026-12-13/cha/outputs/AGY_Remediation_1216/results/rsi_frontend/ablation_after.json';
mkdirSync(outPath.slice(0, outPath.lastIndexOf('/')), { recursive: true });
writeFileSync(
  outPath,
  JSON.stringify(
    {
      wild_a_gen1_pure_rule: wildGen1,
      diagnostics,
      five_way_diagnostic: {
        original: cmpRuleVsOrig.baseEval,
        speedOnly: cmpSpeedVsOrig.candEval,
        ruleOnly: cmpRuleVsOrig.candEval,
        noNewRule: cmpFullVsNoRule.baseEval,
        full: cmpFullVsNoRule.candEval,
        ruleOnly_vs_original_actionDiff: cmpRuleVsOrig.actionDiffCount,
        ruleOnly_vs_original_firstDiff: cmpRuleVsOrig.firstActionDiff,
        full_vs_noNewRule_actionDiff: cmpFullVsNoRule.actionDiffCount,
        full_vs_noNewRule_firstDiff: cmpFullVsNoRule.firstActionDiff,
      },
    },
    null,
    2
  )
);

console.log(
  'RSI rule ablation checks PASSED:',
  `wildA Gen1=${wildGen1.status} (${wildGen1.actionDiffCount} action diffs),`,
  `D1=${diagnostics.d1_tight_extended_survey.actionDiffCount},`,
  `D2=${diagnostics.d2_occluded_and_noisy_scan.actionDiffCount},`,
  `D3=${diagnostics.d3_recent_blocks_bypass.actionDiffCount},`,
  `D4=${diagnostics.d4_contact_loss_blackout.actionDiffCount},`,
  `5-way rule-only diff=${cmpRuleVsOrig.actionDiffCount},`,
  `5-way full-vs-noNewRule diff=${cmpFullVsNoRule.actionDiffCount}`
);
