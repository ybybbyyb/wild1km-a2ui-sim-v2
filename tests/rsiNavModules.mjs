// Run from the project root with: node tests/rsiNavModules.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['terrainLoader', 'rsiEngine', 'profiles']
      .map((name) => `export * from './src/sim/${name}';`)
      .join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const { loadWild1kmTerrain, RsiSimulationEngine, RSI_NAV_PROFILES } = await import(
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

function makeEngine(rsiNavEnabled, rsiNavModuleId) {
  return new RsiSimulationEngine(terrain, {
    sceneId: 'wild_A',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: 'coremem_dual',
    rsiNavEnabled,
    rsiNavModuleId,
    routeId: baseRoute.route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 3.0,
    cameraMode: 'follow',
    customGoal: null,
  });
}

// 1. Baseline mode (optional RSI module disabled)
{
  const e = makeEngine(false, 'regime_cegis_54d');
  e.start();
  for (let i = 0; i < 60 && e.getSnapshot().status === 'running'; i++) e.step(0.08);
  const s = e.getSnapshot();
  assert.equal(s.rsiNavState.enabled, false);
  assert.equal(s.rsiNavState.activeBackend, 'baseline_astar');
  assert.equal(s.rsiNavState.arcPreview.length, 0);
  assert.ok(s.pathLengthM > 1.0, 'baseline should make forward progress');
}

// 2. All 4 RSI underlying navigation modules run, issue grants, preview arcs, and advance safely
for (const modId of Object.keys(RSI_NAV_PROFILES)) {
  const e = makeEngine(true, modId);
  e.start();
  let sawArcs = false;
  for (let i = 0; i < 120 && e.getSnapshot().status === 'running'; i++) {
    e.step(0.08);
    if (e.getSnapshot().rsiNavState.arcPreview.length > 0) sawArcs = true;
  }
  const s = e.getSnapshot();
  assert.equal(s.rsiNavState.enabled, true, `${modId} should be enabled`);
  assert.equal(s.rsiNavState.moduleId, modId);
  assert.ok(s.rsiNavState.grantVersion > 0, `${modId} should advance grantVersion`);
  assert.ok(sawArcs, `${modId} should produce candidate arc previews`);
  assert.ok(s.pathLengthM > 1.0, `${modId} should advance along route`);
  assert.equal(s.collisionCount, 0, `${modId} should have zero collisions`);
}

// 3. Mid-run toggling OFF and ON cleanly switches backend
{
  const e = makeEngine(true, 'guarded_arc');
  e.start();
  e.step(0.08);
  assert.equal(e.getSnapshot().rsiNavState.activeBackend, 'guarded_arc');

  e.updateConfig({ rsiNavEnabled: false });
  e.step(0.08);
  assert.equal(e.getSnapshot().rsiNavState.enabled, false);
  assert.equal(e.getSnapshot().rsiNavState.activeBackend, 'baseline_astar');

  e.updateConfig({ rsiNavEnabled: true, rsiNavModuleId: 'symbolic_guard_56' });
  e.step(0.08);
  const s = e.getSnapshot();
  assert.equal(s.rsiNavState.enabled, true);
  assert.equal(s.rsiNavState.moduleId, 'symbolic_guard_56');
  assert.ok(s.rsiNavState.activeGuardRules.length >= 4);
}

// 4. Outer-loop RSI evolution uses REAL closed-loop trajectory rollouts (zero algebraic formula)
{
  const t0 = performance.now();
  const cegis = makeEngine(true, 'regime_cegis_54d');
  const rec1 = cegis.triggerRsiGeneration();
  assert.equal(rec1.evalMode, 'closed_loop_rollout');
  assert.equal(rec1.rolloutRoutes, 16, 'should evaluate all 8 dev + 8 protection routes');
  assert.ok(rec1.rolloutSteps > 200, `expected real trajectory steps, got ${rec1.rolloutSteps}`);

  const rec2 = cegis.triggerRsiGeneration();
  assert.equal(rec2.evalMode, 'closed_loop_rollout');
  assert.ok(rec2.rolloutSteps > 200);

  const sym = makeEngine(true, 'symbolic_guard_56');
  const beforeRules = sym.getSnapshot().rsiNavState.activeGuardRules.length;
  const symRec = sym.triggerRsiGeneration();
  assert.equal(symRec.evalMode, 'closed_loop_rollout');
  assert.equal(symRec.rolloutRoutes, 16);
  assert.ok(symRec.rolloutSteps > 200);
  if (symRec.status === 'PROMOTED') {
    assert.equal(sym.getSnapshot().rsiNavState.activeGuardRules.length, beforeRules + 1);
  }
  const elapsedMs = performance.now() - t0;
  console.log(
    `Closed-loop outer RSI rollouts verified in ${elapsedMs.toFixed(1)} ms:`,
    `CEGIS Gen1=${rec1.status} (${rec1.rolloutSteps} steps, ΔSPL=${rec1.devDeltaSpl}, Δt=${rec1.devDeltaTimeSec}s)`,
    `Gen2=${rec2.status} (${rec2.rolloutSteps} steps)`,
    `Sym56 Gen1=${symRec.status} (${symRec.rolloutSteps} steps, Δt=${symRec.devDeltaTimeSec}s)`
  );
}

console.log('All optional FieldHarness-RSI underlying navigation module tests PASSED.');
