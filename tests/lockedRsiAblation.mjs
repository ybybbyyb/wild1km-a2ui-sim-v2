// Run from project root: node tests/lockedRsiAblation.mjs
import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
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

const { loadSceneTerrain, RsiSimulationEngine } = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const origFetch = globalThis.fetch;
globalThis.fetch = async (url) =>
  String(url).startsWith('blob:') ? origFetch(url) : new Response(readFileSync('public' + url));

// 1. Verify full-branch firstActionDiff logging across ALL RSI modules & baseline_astar in triggerRsiGeneration()
const stump = await loadSceneTerrain('stump');
const modulesToTest = [
  { rsiNavEnabled: false, rsiNavModuleId: 'regime_cegis_54d', label: 'baseline_astar' },
  { rsiNavEnabled: true, rsiNavModuleId: 'guarded_pursuit', label: 'guarded_pursuit' },
  { rsiNavEnabled: true, rsiNavModuleId: 'guarded_arc', label: 'guarded_arc' },
  { rsiNavEnabled: true, rsiNavModuleId: 'regime_cegis_54d', label: 'regime_cegis_54d' },
  { rsiNavEnabled: true, rsiNavModuleId: 'symbolic_guard_56', label: 'symbolic_guard_56' },
];

for (const m of modulesToTest) {
  const eng = new RsiSimulationEngine(
    stump,
    {
      sceneId: 'stump',
      robotId: 'go2',
      slamId: 'ekf_odom_lidar_2d',
      mappingId: 'coremem_dual',
      rsiNavEnabled: m.rsiNavEnabled,
      rsiNavModuleId: m.rsiNavModuleId,
      routeId: stump.tasks.splits.dev[0].route_id,
      asyncLatencyNoise: true,
      dynamicObstacles: true,
      speedMultiplier: 1.0,
      cameraMode: 'follow',
      customGoal: null,
    },
    { headlessRollout: true }
  );
  const rec = eng.triggerRsiGeneration(
    m.rsiNavModuleId === 'symbolic_guard_56' ? { proposalType: 'param_tuning' } : undefined
  );
  assert.equal(rec.evalMode, 'closed_loop_rollout');
  assert.equal(typeof rec.actionDiffCount, 'number');
  if (rec.actionDiffCount > 0) {
    assert.ok(
      rec.firstActionDiff !== null && rec.firstActionDiff !== undefined,
      `Expected non-null firstActionDiff when actionDiffCount=${rec.actionDiffCount} on branch ${m.label}`
    );
    assert.equal(typeof rec.firstActionDiff.routeId, 'string');
    assert.equal(typeof rec.firstActionDiff.step, 'number');
    assert.notEqual(
      rec.firstActionDiff.baselineAction,
      rec.firstActionDiff.candidateAction,
      `firstActionDiff actions must differ on branch ${m.label}`
    );
  }
}
console.log('1. Full-branch triggerRsiGeneration firstActionDiff check PASSED across all 5 controller/module branches');

// 2. Verify locked 4-variable 16-seed ablation artifact integrity & lock invariants
const ablationPath = 'public/assets/rsi-campaigns/locked_4var_16seeds_ablation.json';
assert.ok(existsSync(ablationPath), `Missing ablation receipt at ${ablationPath}`);
const doc = JSON.parse(readFileSync(ablationPath, 'utf8'));

assert.equal(doc.schema, 'a2ui_locked_4var_ablation_v1');
assert.equal(doc.seedsEvaluated, 16);
assert.equal(doc.seeds.length, 16);
assert.equal(doc.summary.wins + doc.summary.ties + doc.summary.losses, 16);

// Verify 4-variable lock invariants on every single seed and every evaluated policy
for (const s of doc.seeds) {
  assert.equal(s.evalBudgetPerArm, doc.lockedVariables.budgetLock.pairedEvalCallsPerArmPerSeed);
  assert.equal(s.fullRsi.params.speedBonusMps, 0, `Speed lock broken on Full RSI seed ${s.seed}`);
  assert.equal(
    s.noHistoryEqualBudget.params.speedBonusMps,
    0,
    `Speed lock broken on No-History seed ${s.seed}`
  );
  for (const r of [...s.fullRsi.guardRules, ...s.noHistoryEqualBudget.guardRules]) {
    assert.ok(!r.action.startsWith('cruise_speed:'), `Speed rule leaked on seed ${s.seed}: ${r.action}`);
    assert.ok(!r.action.startsWith('route:'), `Route rule leaked on seed ${s.seed}: ${r.action}`);
  }
  if (s.pairedConfirmActionDiffCount > 0) {
    assert.ok(
      s.firstDivergence !== null,
      `Missing firstDivergence on seed ${s.seed} with pairedConfirmActionDiffCount=${s.pairedConfirmActionDiffCount}`
    );
    assert.notEqual(s.firstDivergence.noHistoryAction, s.firstDivergence.fullRsiAction);
  }
  if (s.verdict === 'LOSS') {
    assert.ok(
      s.firstDivergence !== null,
      `Negative/LOSS seed ${s.seed} MUST record exact firstDivergence`
    );
  }
}
console.log(
  `2. Locked 4-variable 16-seed ablation receipt PASSED: ${doc.summary.wins}W / ${doc.summary.ties}T / ${doc.summary.losses}L, divergingSeeds=${doc.summary.divergingSeedCount}, steps=${doc.totalRolloutSteps}`
);
