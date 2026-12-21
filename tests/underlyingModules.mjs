// Run from the project root with: node tests/underlyingModules.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/rsiEngine';",
      "export * from './src/sim/profiles';",
      "export * from './src/sim/runtimeStore';",
      "export * from './src/a2ui/simulationAgent';",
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
  createDefaultUnderlyingModules,
  getDefaultMechanismsForModule,
  simRuntimeStore,
  WildSimA2uiAgent,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

const terrain = await loadWild1kmTerrain('wild_A');
const baseRoute = terrain.tasks.splits.dev[0];

function makeEngineWithUnderlying(moduleId, controllerId, mechanismsPatch = {}) {
  const mods = createDefaultUnderlyingModules(moduleId, 'ts_demo_template');
  mods.controllerId = controllerId;
  mods.mechanisms = { ...mods.mechanisms, ...mechanismsPatch };
  return new RsiSimulationEngine(terrain, {
    sceneId: 'wild_A',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: 'coremem_dual',
    rsiNavEnabled: controllerId !== 'baseline_astar',
    rsiNavModuleId: moduleId,
    underlyingModules: mods,
    routeId: baseRoute.route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 3.0,
    cameraMode: 'follow',
    customGoal: null,
  });
}

// 1. All local controllers run safely, match activeBackend, make forward progress, and preview arcs
const controllers = ['baseline_astar', 'guarded_pursuit', 'guarded_arc', 'pure_pursuit', 'dwa', 'mppi'];
const determinismResults = {};
for (const ctrl of controllers) {
  const runOnce = () => {
    const e = makeEngineWithUnderlying('regime_cegis_54d', ctrl);
    e.start();
    let sawArcs = false;
    for (let i = 0; i < 100 && e.getSnapshot().status === 'running'; i++) {
      e.step(0.08);
      if (e.getSnapshot().rsiNavState.arcPreview.length > 0) sawArcs = true;
    }
    return { snap: e.getSnapshot(), sawArcs };
  };

  const r1 = runOnce();
  assert.equal(r1.snap.rsiNavState.activeBackend, ctrl, `controller ${ctrl} backend mismatch`);
  assert.ok(r1.snap.pathLengthM > 1.0, `controller ${ctrl} should make forward progress`);
  assert.equal(r1.snap.collisionCount, 0, `controller ${ctrl} should have zero collisions`);
  if (ctrl !== 'baseline_astar') {
    assert.ok(r1.sawArcs, `controller ${ctrl} should produce arcPreview`);
  }
  if (ctrl === 'dwa' || ctrl === 'mppi') {
    const r2 = runOnce();
    assert.deepEqual(r2.snap.poseGt, r1.snap.poseGt, `${ctrl} must be deterministic`);
    assert.equal(r2.snap.pathLengthM, r1.snap.pathLengthM, `${ctrl} pathLengthM must match`);
    determinismResults[ctrl] = r1.snap.pathLengthM.toFixed(2);
  }
}

// 2. Sub-mechanism independence
{
  // symbolicRules: false on symbolic_guard_56 yields 0 fired rules
  const eNoSym = makeEngineWithUnderlying('symbolic_guard_56', 'auto', { symbolicRules: false });
  eNoSym.start();
  for (let i = 0; i < 30 && eNoSym.getSnapshot().status === 'running'; i++) {
    eNoSym.step(0.08);
    assert.equal(eNoSym.getSnapshot().rsiNavState.firedRules.length, 0);
  }

  // symbolicRules: true on guarded_pursuit enables activeGuardRules >= 4
  const eWithSym = makeEngineWithUnderlying('guarded_pursuit', 'auto', { symbolicRules: true });
  eWithSym.start();
  eWithSym.step(0.08);
  assert.ok(eWithSym.getSnapshot().rsiNavState.activeGuardRules.length >= 4);

  // statTravGate: true forces statTravEnabled === true
  const eStat = makeEngineWithUnderlying('guarded_pursuit', 'auto', { statTravGate: true });
  eStat.start();
  eStat.step(0.08);
  assert.equal(eStat.getSnapshot().rsiNavState.statTravEnabled, true);

  // extendedSurvey: true sets extendedSurveyEnabled === true
  const eExt = makeEngineWithUnderlying('guarded_pursuit', 'auto', { extendedSurvey: true });
  eExt.start();
  eExt.step(0.08);
  assert.equal(eExt.getSnapshot().rsiNavState.extendedSurveyEnabled, true);

  // bypassReplan: true sets bypassReplanEnabled === true
  const eReplan = makeEngineWithUnderlying('guarded_pursuit', 'auto', { bypassReplan: true });
  eReplan.start();
  eReplan.step(0.08);
  assert.equal(eReplan.getSnapshot().rsiNavState.bypassReplanEnabled, true);

  // regimeRouter: false on regime_cegis_54d keeps activeBackend === 'guarded_pursuit'
  const eNoRegime = makeEngineWithUnderlying('regime_cegis_54d', 'auto', { regimeRouter: false });
  eNoRegime.start();
  eNoRegime.step(0.08);
  assert.equal(eNoRegime.getSnapshot().rsiNavState.activeBackend, 'guarded_pursuit');
}

// 3. Policy source switching (Python evolved export vs TS demo template + synthetic rejection)
{
  const evolvedPkg = JSON.parse(readFileSync('public/assets/policies/step6_v2_evolved.json', 'utf8'));
  const synthPkg = JSON.parse(readFileSync('public/assets/policies/step6_reference_policy.json', 'utf8'));
  const e = makeEngineWithUnderlying('regime_cegis_54d', 'auto');
  assert.throws(() => e.loadExportedPythonPolicy(synthPkg), /Synthetic reference example/);
  e.loadExportedPythonPolicy(evolvedPkg);
  let snap = e.getSnapshot();
  assert.equal(snap.rsiNavState.policySource, 'python_export');
  assert.equal(snap.rsiNavState.policyHash, evolvedPkg.policy_hash);
  assert.equal(snap.rsiNavState.exportedPolicyMeta?.signatureVerified, true);
  assert.equal(snap.rsiNavState.exportedPolicyMeta?.artifactKind, 'evolved_policy');
  assert.equal(snap.rsiNavState.activeGuardRules.length, evolvedPkg.guard_rules.length);
  assert.equal(e.getEffectiveUnderlyingModules().policySource, 'python_export');

  e.resetToTsTemplatePolicy();
  snap = e.getSnapshot();
  assert.equal(snap.rsiNavState.policySource, 'ts_demo_template');
  assert.equal(snap.rsiNavState.exportedPolicyMeta, undefined);
  assert.equal(e.getEffectiveUnderlyingModules().policySource, 'ts_demo_template');
}

// 4. A2UI WildSimA2uiAgent end-to-end protocol check
{
  const agent = new WildSimA2uiAgent(terrain);
  // Wait a microtask tick for async loadExternalEvidence() to resolve
  await new Promise((r) => setTimeout(r, 20));

  const ctrlSurf = agent.processor.getSurface('control-surface');
  const telSurf = agent.processor.getSurface('telemetry-surface');
  assert.ok(ctrlSurf, 'control-surface should exist');
  assert.ok(telSurf, 'telemetry-surface should exist');

  for (const id of [
    'controller_picker',
    'policy_source_picker',
    'chk_mech_regime',
    'chk_mech_cegis',
    'chk_mech_stat_trav',
    'chk_mech_symbolic',
    'chk_mech_survey',
    'chk_mech_replan',
    'chk_isaac45_ref',
  ]) {
    assert.ok(ctrlSurf.componentsModel.get(id), `control-surface missing component ${id}`);
  }

  agent.processor.processMessages([
    {
      version: '1.0',
      updateDataModel: { surfaceId: 'control-surface', path: '/config/controllerId', value: ['mppi'] },
    },
    {
      version: '1.0',
      updateDataModel: { surfaceId: 'control-surface', path: '/config/mechStatTravGate', value: true },
    },
    {
      version: '1.0',
      updateDataModel: { surfaceId: 'control-surface', path: '/config/isaac45RefEnabled', value: false },
    },
    {
      version: '1.0',
      updateDataModel: {
        surfaceId: 'control-surface',
        path: '/config/policySource',
        value: ['python_export'],
      },
    },
  ]);

  await new Promise((r) => setTimeout(r, 20));

  const mods = agent.engine.getEffectiveUnderlyingModules();
  assert.equal(mods.controllerId, 'mppi');
  assert.equal(mods.mechanisms.statTravGate, true);
  assert.equal(mods.isaac45RefEnabled, false);
  assert.equal(mods.policySource, 'python_export');
  assert.equal(telSurf.dataModel.get('/telemetry/isaac45RefEnabled'), false);
  assert.equal(
    JSON.parse(String(telSurf.dataModel.get('/telemetry/rsiNavStateJson'))).policySource,
    'python_export'
  );

  // Verify default mechanisms helper integrity
  assert.deepEqual(getDefaultMechanismsForModule('guarded_pursuit').regimeRouter, false);

  agent.dispose();
  assert.equal(simRuntimeStore.getFrameListenerCount(), 0);
}

console.log(
  'All A2UI pluggable underlying module tests PASSED.',
  `DWA/MPPI determinism=${JSON.stringify(determinismResults)}`
);
