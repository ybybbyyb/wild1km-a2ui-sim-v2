// Run from the project root with: node tests/parityCheck.mjs
import assert from 'node:assert/strict';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      `export * from './src/sim/terrainLoader';`,
      `export * from './src/sim/rsiEngine';`,
      `export * from './src/sim/pythonPolicyBridge';`,
      `export * from './src/a2ui/simulationAgent';`,
    ].join('\n'),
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
  WildSimA2uiAgent,
  validateExportedPolicyContract,
  verifyPolicySignature,
  compareParityTrace,
  compareRealControllerTrace,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

const synthPkg = JSON.parse(
  readFileSync('public/assets/policies/step6_reference_policy.json', 'utf8')
);
const evolvedPkg = JSON.parse(
  readFileSync('public/assets/policies/step6_v2_evolved.json', 'utf8')
);
const refTrace = JSON.parse(
  readFileSync(
    '/Users/macbook/Documents/Codex/2026-12-13/cha/outputs/AGY_Remediation_1216/results/parity/python_reference_trace.json',
    'utf8'
  )
);
const realControllerTrace = JSON.parse(
  readFileSync(
    '/Users/macbook/Documents/Codex/2026-12-13/cha/outputs/AGY_Remediation_1216/results/parity/real_controller_parity_trace.json',
    'utf8'
  )
);

// 1. Retained synthetic sample explicitly tagged and verified on 7-step schema trace
assert.equal(synthPkg.artifact_kind, 'synthetic_example');
assert.equal(synthPkg.is_synthetic_example, true);
assert.equal(verifyPolicySignature(synthPkg), true);
assert.throws(
  () => validateExportedPolicyContract(synthPkg),
  /Synthetic reference example/
);
const synthRules = validateExportedPolicyContract(synthPkg, { allowSyntheticExample: true });
assert.equal(synthRules.length, synthPkg.guard_rules.length);
assert.equal(synthPkg.policy_hash, refTrace.policy_hash);

const parity = compareParityTrace(
  synthPkg,
  refTrace.observations,
  refTrace.expected_steps
);
assert.equal(
  parity.divergenceCount,
  0,
  `Expected 0 step divergences on synthetic trace, got: ${JSON.stringify(parity.firstDivergence)}`
);
const mutatedSynth = structuredClone(synthPkg);
mutatedSynth.guard_rules = mutatedSynth.guard_rules.filter(
  (r) => r.predicate !== 'blackout_active'
);
assert.equal(verifyPolicySignature(mutatedSynth), false);
const mutParity = compareParityTrace(
  mutatedSynth,
  refTrace.observations,
  refTrace.expected_steps
);
assert.ok(mutParity.divergenceCount >= 1 && mutParity.firstDivergence !== null);
assert.equal(mutParity.firstDivergence.step, 4);

// 2. Real Step 6 V2 evolved policy contract, signature, units, parent, and training record
assert.equal(evolvedPkg.artifact_kind, 'evolved_policy');
assert.equal(evolvedPkg.is_synthetic_example, false);
assert.equal(evolvedPkg.arm, 'A5_full_rsi');
assert.equal(evolvedPkg.seed, 0);
assert.ok(evolvedPkg.parent_hash && evolvedPkg.parent_hash.length === 64);
assert.ok(evolvedPkg.effective_depth >= 2);
assert.ok(Array.isArray(evolvedPkg.lineage) && evolvedPkg.lineage.length >= 2);
assert.ok(evolvedPkg.training_record && evolvedPkg.training_record.overall);
assert.equal(verifyPolicySignature(evolvedPkg), true);
const evolvedRules = validateExportedPolicyContract(evolvedPkg);
assert.equal(evolvedRules.length, evolvedPkg.guard_rules.length);

// Tamper rejection checks (signature, parent_hash, units, guard_rules)
for (const [field, badVal] of [
  ['parent_hash', '0'.repeat(64)],
  ['signature_sha256', 'f'.repeat(64)],
  ['units', { ...evolvedPkg.units, speed: 'km/h' }],
  ['guard_rules', evolvedPkg.guard_rules.slice(0, 1)],
]) {
  const tampered = structuredClone(evolvedPkg);
  tampered[field] = badVal;
  assert.equal(verifyPolicySignature(tampered), false, `Tampered ${field} must fail verifyPolicySignature`);
  assert.throws(() => validateExportedPolicyContract(tampered));
}

// 3. Real Python AsyncVerificationGate + GuardedPursuit/GuardedArcPursuit trace parity
const realCtrlParity = compareRealControllerTrace(evolvedPkg, realControllerTrace);
assert.equal(realCtrlParity.comparisonScope, 'rule_trigger_and_backend_routing_only');
assert.equal(realCtrlParity.simStepsCompared, false);
assert.equal(
  realCtrlParity.divergenceCount,
  0,
  `Expected 0 divergences on real Python controller trace, got: ${JSON.stringify(realCtrlParity.firstDivergence)}`
);
assert.ok(realCtrlParity.totalSteps >= 20);
assert.ok(realCtrlParity.firedRuleSteps > 0, 'Real controller trace must fire evolved rules');
assert.ok(realCtrlParity.routedOverrideSteps > 0, 'Real controller trace must trigger route overrides');

// Explicit negative control proving sim_steps (low-level v, w) are NOT checked by compareRealControllerTrace
const mutSimStepsTrace = structuredClone(realControllerTrace);
for (const s of mutSimStepsTrace.steps) {
  if (Array.isArray(s.sim_steps)) {
    s.sim_steps = s.sim_steps.map((vw) => [-(vw[0] ?? 0) - 1.25, -(vw[1] ?? 0) + 0.75, vw[2] ?? 0.1]);
  }
}
const mutSimStepsParity = compareRealControllerTrace(evolvedPkg, mutSimStepsTrace);
assert.equal(mutSimStepsParity.comparisonScope, 'rule_trigger_and_backend_routing_only');
assert.equal(mutSimStepsParity.simStepsCompared, false);
assert.equal(mutSimStepsParity.divergenceCount, 0);

const mutatedEvolved = structuredClone(evolvedPkg);
mutatedEvolved.guard_rules = mutatedEvolved.guard_rules.filter(
  (r) => r.predicate !== 'contact_loss_seen'
);
const mutRealCtrlParity = compareRealControllerTrace(mutatedEvolved, realControllerTrace);
assert.ok(mutRealCtrlParity.divergenceCount >= 1 && mutRealCtrlParity.firstDivergence !== null);
assert.equal(mutRealCtrlParity.firstDivergence.field, 'fired_rules');

// 4. Live WildSimA2uiAgent loading, telemetry propagation, TS demo toggle, & closed-loop RsiSimulationEngine steps
const wildA = await loadWild1kmTerrain('wild_A');
const agent = new WildSimA2uiAgent(wildA);
await new Promise((r) => setTimeout(r, 25));

agent.loadPythonPolicyPackage(evolvedPkg);
const telAfterLoad = JSON.parse(
  agent.processor.getSurface('telemetry-surface').dataModel.get('/telemetry/rsiNavStateJson')
);
assert.equal(telAfterLoad.policySource, 'python_export');
assert.equal(telAfterLoad.policyHash, evolvedPkg.policy_hash);
assert.equal(telAfterLoad.exportedPolicyMeta?.artifactKind, 'evolved_policy');
assert.equal(telAfterLoad.exportedPolicyMeta?.signatureVerified, true);
assert.equal(telAfterLoad.exportedPolicyMeta?.parentHash, evolvedPkg.parent_hash);
assert.equal(telAfterLoad.exportedPolicyMeta?.effectiveDepth, evolvedPkg.effective_depth);

agent.revertToTsDemoMode();
const telAfterDemo = JSON.parse(
  agent.processor.getSurface('telemetry-surface').dataModel.get('/telemetry/rsiNavStateJson')
);
assert.equal(telAfterDemo.policySource, 'ts_demo_template');
assert.equal(telAfterDemo.exportedPolicyMeta, undefined);
agent.dispose();

// Closed-loop RsiSimulationEngine comparison: evolved Python policy vs no-rules baseline on same wild_A route
const makeClosedLoopEngine = (withEvolvedPolicy) => {
  const e = new RsiSimulationEngine(
    wildA,
    {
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
    },
    { headlessRollout: true, recordStepTrace: true }
  );
  if (withEvolvedPolicy) {
    e.loadExportedPythonPolicy(evolvedPkg);
  } else {
    e.applyPolicyParams({
      marginBonusM: 0,
      reviewCadence: 1.0,
      speedBonusMps: 0,
      guardRules: [],
      policySource: 'ts_demo_template',
    });
  }
  e.start();
  for (let i = 0; i < 400 && e.getSnapshot().status === 'running'; i++) {
    e.step(0.2);
  }
  return e;
};

const evolvedEngine = makeClosedLoopEngine(true);
const baseEngine = makeClosedLoopEngine(false);
const evolvedSnap = evolvedEngine.getSnapshot();
const evolvedTrace = evolvedEngine.getStepActionTrace();
const baseTrace = baseEngine.getStepActionTrace();

assert.equal(evolvedSnap.rsiNavState.policySource, 'python_export');
assert.equal(evolvedSnap.rsiNavState.policyHash, evolvedPkg.policy_hash);
assert.equal(evolvedSnap.rsiNavState.exportedPolicyMeta?.signatureVerified, true);
assert.equal(evolvedSnap.collisionCount, 0);
assert.ok(
  Object.keys(evolvedSnap.rsiNavState.ruleFireCounts || {}).length > 0,
  'Real Python evolved guard rules must fire on closed-loop wild_A rollout'
);
let closedLoopActionDiffs = 0;
let firstClosedLoopDiff = null;
for (let i = 0; i < Math.min(evolvedTrace.length, baseTrace.length); i++) {
  if (evolvedTrace[i].actionSig !== baseTrace[i].actionSig) {
    closedLoopActionDiffs++;
    if (!firstClosedLoopDiff) {
      firstClosedLoopDiff = {
        step: evolvedTrace[i].step,
        firedRules: evolvedTrace[i].firedRules,
        baselineActionSig: baseTrace[i].actionSig,
        evolvedActionSig: evolvedTrace[i].actionSig,
      };
    }
  }
}
assert.ok(
  closedLoopActionDiffs > 0,
  'Evolved Python guard rules must change real closed-loop RsiSimulationEngine control output'
);

const reportPath =
  '/Users/macbook/Documents/Codex/2026-12-13/cha/outputs/AGY_Remediation_1216/results/parity/parity_report.json';
mkdirSync(reportPath.slice(0, reportPath.lastIndexOf('/')), { recursive: true });
writeFileSync(
  reportPath,
  JSON.stringify(
    {
      synthetic_example_check: {
        artifact_kind: synthPkg.artifact_kind,
        is_synthetic_example: synthPkg.is_synthetic_example,
        policy_hash: synthPkg.policy_hash,
        total_reference_steps: parity.totalSteps,
        divergence_count: parity.divergenceCount,
        mutation_first_div_step: mutParity.firstDivergence.step,
      },
      evolved_policy: {
        artifact_kind: evolvedPkg.artifact_kind,
        is_synthetic_example: evolvedPkg.is_synthetic_example,
        version: evolvedPkg.version,
        arm: evolvedPkg.arm,
        seed: evolvedPkg.seed,
        parent_hash: evolvedPkg.parent_hash,
        policy_hash: evolvedPkg.policy_hash,
        signature_sha256: evolvedPkg.signature_sha256,
        effective_depth: evolvedPkg.effective_depth,
        python_config_fingerprint: evolvedPkg.python_config_fingerprint,
        guard_rules: evolvedPkg.guard_rules,
      },
      real_python_controller_parity: realCtrlParity,
      real_controller_mutation_first_diff: mutRealCtrlParity.firstDivergence,
      parity_scope_separation: {
        rule_and_routing_decision_parity: {
          verified_identical: true,
          comparison_scope: realCtrlParity.comparisonScope,
          sim_steps_compared: realCtrlParity.simStepsCompared,
          mutated_sim_steps_divergence_count: mutSimStepsParity.divergenceCount,
          scope: 'Same-input active_predicates + pre_rule_config across Python AsyncVerificationGate vs TS applyPythonScaffoldGuardRules',
          total_steps: realCtrlParity.totalSteps,
          divergence_count: realCtrlParity.divergenceCount,
        },
        low_level_velocity_command_vw_parity: {
          verified_identical: false,
          reason:
            'Different closed-loop simulators & kinematic planners: Python uses OutdoorContinuousSim + discrete-grant GuardedPursuit/GuardedArcPursuit; TypeScript uses continuous wild_A terrain + A*/unicycle-arc closed-loop steps. Therefore Python vs TS (v, w) commands are NOT claimed identical and are reported separately.',
        },
      },
      wild_a_closed_loop_with_evolved_policy: {
        status: evolvedSnap.status,
        outcome: evolvedSnap.outcome,
        collisions: evolvedSnap.collisionCount,
        policySource: evolvedSnap.rsiNavState.policySource,
        policyHash: evolvedSnap.rsiNavState.policyHash,
        signatureVerified: evolvedSnap.rsiNavState.exportedPolicyMeta?.signatureVerified,
        ruleFireCounts: evolvedSnap.rsiNavState.ruleFireCounts,
        closedLoopActionDiffs,
        firstClosedLoopDiff,
      },
    },
    null,
    2
  )
);

console.log(
  'Cross-system parity check PASSED:',
  `real_ctrl_steps=${realCtrlParity.totalSteps},`,
  `real_ctrl_div=${realCtrlParity.divergenceCount},`,
  `real_ctrl_fired=${realCtrlParity.firedRuleSteps},`,
  `wildA_diffs=${closedLoopActionDiffs},`,
  `wildA=${evolvedSnap.outcome}`
);
