// Run from the project root with: node tests/parityCheck.mjs
import assert from 'node:assert/strict';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['terrainLoader', 'rsiEngine', 'pythonPolicyBridge']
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
  validateExportedPolicyContract,
  compareParityTrace,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

const policyPkg = JSON.parse(
  readFileSync('public/assets/policies/step6_reference_policy.json', 'utf8')
);
const refTrace = JSON.parse(
  readFileSync(
    '/Users/macbook/Documents/Codex/2026-12-13/cha/outputs/AGY_Remediation_1216/results/parity/python_reference_trace.json',
    'utf8'
  )
);

// 1. Validate exported Python policy schema, units, hash, and exact step-by-step parity
const validRules = validateExportedPolicyContract(policyPkg);
assert.equal(validRules.length, policyPkg.guard_rules.length);
assert.equal(policyPkg.policy_hash, refTrace.policy_hash);

const parity = compareParityTrace(
  policyPkg,
  refTrace.observations,
  refTrace.expected_steps
);
assert.equal(
  parity.divergenceCount,
  0,
  `Expected 0 step divergences between Python and TS policy bridge, got: ${JSON.stringify(parity.firstDivergence)}`
);
assert.equal(parity.firstDivergence, null);

// 2. Deliberate 1-rule mutation must pinpoint exact step 4 firstDivergence
const mutatedPkg = structuredClone(policyPkg);
mutatedPkg.guard_rules = mutatedPkg.guard_rules.filter(
  (r) => r.predicate !== 'blackout_active'
);
const mutParity = compareParityTrace(
  mutatedPkg,
  refTrace.observations,
  refTrace.expected_steps
);
assert.ok(mutParity.divergenceCount >= 1);
assert.ok(mutParity.firstDivergence !== null);
assert.equal(mutParity.firstDivergence.step, 4);

// 3. Engine loads Python-exported policy on real wild_A terrain, executes end-to-end with python_export provenance
const wildA = await loadWild1kmTerrain('wild_A');
const engine = new RsiSimulationEngine(wildA, {
  sceneId: 'wild_A',
  robotId: 'go2',
  slamId: 'fast_livo2',
  mappingId: 'coremem_dual',
  rsiNavEnabled: true,
  rsiNavModuleId: 'symbolic_guard_56',
  routeId: wildA.tasks.splits.dev[0].route_id,
  asyncLatencyNoise: true,
  dynamicObstacles: false,
  speedMultiplier: 1.0,
  cameraMode: 'follow',
  customGoal: null,
});
engine.loadExportedPythonPolicy(policyPkg);
assert.equal(engine.getSnapshot().rsiNavState.policySource, 'python_export');
assert.equal(engine.getSnapshot().rsiNavState.policyHash, policyPkg.policy_hash);

engine.start();
for (let i = 0; i < 400 && engine.getSnapshot().status === 'running'; i++) {
  engine.step(0.2);
}
const finalSnap = engine.getSnapshot();
assert.equal(finalSnap.rsiNavState.policySource, 'python_export');
assert.equal(finalSnap.rsiNavState.policyHash, policyPkg.policy_hash);
assert.equal(finalSnap.collisionCount, 0);
assert.ok(
  Object.keys(finalSnap.rsiNavState.ruleFireCounts || {}).length > 0,
  'Python-exported guard rules should fire on noisy wild_A rollout'
);

const reportPath =
  '/Users/macbook/Documents/Codex/2026-12-13/cha/outputs/AGY_Remediation_1216/results/parity/parity_report.json';
mkdirSync(reportPath.slice(0, reportPath.lastIndexOf('/')), { recursive: true });
writeFileSync(
  reportPath,
  JSON.stringify(
    {
      policy_hash: policyPkg.policy_hash,
      python_config_fingerprint: policyPkg.python_config_fingerprint,
      units: policyPkg.units,
      total_reference_steps: parity.totalSteps,
      divergence_count: parity.divergenceCount,
      first_divergence: parity.firstDivergence,
      mutation_test_first_divergence: mutParity.firstDivergence,
      wild_a_closed_loop_with_python_export: {
        status: finalSnap.status,
        outcome: finalSnap.outcome,
        collisions: finalSnap.collisionCount,
        policySource: finalSnap.rsiNavState.policySource,
        policyHash: finalSnap.rsiNavState.policyHash,
        ruleFireCounts: finalSnap.rsiNavState.ruleFireCounts,
      },
    },
    null,
    2
  )
);

console.log(
  'Cross-system parity check PASSED:',
  `steps=${parity.totalSteps},`,
  `divergences=${parity.divergenceCount},`,
  `mutation_first_div_step=${mutParity.firstDivergence.step},`,
  `wildA=${finalSnap.outcome},`,
  `fires=${Object.keys(finalSnap.rsiNavState.ruleFireCounts || {}).length}`
);
