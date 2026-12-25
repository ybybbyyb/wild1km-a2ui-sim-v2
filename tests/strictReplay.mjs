// Run from A2UI root after building the Python packages.
import assert from 'node:assert/strict';
import {existsSync, mkdirSync, readFileSync, writeFileSync} from 'node:fs';
import {build} from 'esbuild';
const RELOAD_DIR='public/assets/policies';
const OUT_PATH=process.argv[2] || './rsi-replay.json';
globalThis.fetch = async (url) => {
  const rel = url.startsWith('/') ? `public${url}` : `public/${url}`;
  return new Response(readFileSync(rel));
};

const bundle = await build({
  stdin: {
    contents: ['terrainLoader', 'rsiEngine', 'pythonPolicyBridge', 'profiles']
      .map((name) => `export * from './src/sim/${name}';`)
      .join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const { loadWild1kmTerrain, RsiSimulationEngine } = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

function parseActionSig(sig) {
  const parts = String(sig || '').split('|');
  const kv = { backend: parts[0] || '' };
  for (const p of parts.slice(1)) {
    const [k, v] = p.split('=');
    if (k && v !== undefined) kv[k] = Number(v);
  }
  return kv;
}

function makeEngine(terrain, routeId, { policyPkg = null, ruleFilter = null }) {
  const e = new RsiSimulationEngine(
    terrain,
    {
      sceneId: terrain.sceneId,
      robotId: 'go2',
      slamId: 'fast_livo2',
      mappingId: 'coremem_dual',
      rsiNavEnabled: true,
      rsiNavModuleId: 'symbolic_guard_56',
      routeId,
      asyncLatencyNoise: true,
      dynamicObstacles: false,
      speedMultiplier: 1.0,
      cameraMode: 'follow',
      customGoal: null,
    },
    { headlessRollout: true, recordStepTrace: true }
  );
  if (policyPkg) {
    if (ruleFilter) {
      e.applyPolicyParams({
        marginBonusM: policyPkg.params?.margin_bonus_m ?? 0,
        reviewCadence: policyPkg.params?.review_cadence ?? 1.0,
        speedBonusMps: policyPkg.params?.speed_bonus_mps ?? 0,
        guardRules: policyPkg.guard_rules.filter(ruleFilter),
        policySource: 'ts_demo_template',
      });
    } else {
      e.loadExportedPythonPolicy(policyPkg);
    }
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
  for (let i = 0; i < 420 && e.getSnapshot().status === 'running'; i++) {
    e.step(0.2);
  }
  return { snap: e.getSnapshot(), trace: e.getStepActionTrace() };
}

function comparePairedTraces(baseRun, candRun) {
  const bTr = baseRun.trace;
  const cTr = candRun.trace;
  const n = Math.min(bTr.length, cTr.length);
  let firedRuleSteps = 0;
  let backendRouteDiffSteps = 0;
  let numericVwDiffSteps = 0;
  let maxAbsDv = 0;
  let maxAbsDw = 0;
  let firstFired = null;
  let firstRouteDiff = null;
  let firstNumericDiff = null;

  for (let i = 0; i < n; i++) {
    const ba = parseActionSig(bTr[i].actionSig);
    const ca = parseActionSig(cTr[i].actionSig);
    const fired = Array.isArray(cTr[i].firedRules) ? cTr[i].firedRules : [];
    if (fired.length > 0) {
      firedRuleSteps++;
      if (!firstFired) firstFired = { step: cTr[i].step, firedRules: fired };
    }
    if (ba.backend !== ca.backend) {
      backendRouteDiffSteps++;
      if (!firstRouteDiff) firstRouteDiff = { step: cTr[i].step, base: ba.backend, cand: ca.backend };
    }
    ba.v=bTr[i].v; ba.w=bTr[i].w; ca.v=cTr[i].v; ca.w=cTr[i].w;
    assert.ok([ba.v,ba.w,ca.v,ca.w].every(Number.isFinite));
    assert.equal(bTr[i].step,cTr[i].step);
    const dv = Math.abs((ca.v ?? 0) - (ba.v ?? 0));
    const dw = Math.abs((ca.w ?? 0) - (ba.w ?? 0));
    maxAbsDv = Math.max(maxAbsDv, dv);
    maxAbsDw = Math.max(maxAbsDw, dw);
    if (dv > 1e-6 || dw > 1e-6) {
      numericVwDiffSteps++;
      if (!firstNumericDiff) {
        firstNumericDiff = {
          step: cTr[i].step,
          firedRules: fired,
          base_backend: ba.backend,
          cand_backend: ca.backend,
          base_v_mps: ba.v,
          cand_v_mps: ca.v,
          base_w_radps: ba.w,
          cand_w_radps: ca.w,
          abs_dv_mps: Number(dv.toFixed(6)),
          abs_dw_radps: Number(dw.toFixed(6)),
        };
      }
    }
  }
  return {
    baseStatus: baseRun.snap.status,
    candStatus: candRun.snap.status,
    baseCollisions: baseRun.snap.collisionCount,
    candCollisions: candRun.snap.collisionCount,
    baseSteps: bTr.length,
    candSteps: cTr.length,
    firedRuleSteps,
    backendRouteDiffSteps,
    numericVwDiffSteps,
    maxAbsDvMps: Number(maxAbsDv.toFixed(6)),
    maxAbsDwRadps: Number(maxAbsDw.toFixed(6)),
    firstFired,
    firstRouteDiff,
    firstNumericDiff,
  };
}

const terrains = {
  wild_A: await loadWild1kmTerrain('wild_A'),
  wild_B: await loadWild1kmTerrain('wild_B'),
  wild_C: await loadWild1kmTerrain('wild_C'),
};

const policyFiles = {
  gen1_reloaded: `${RELOAD_DIR}/gen1.json`,
  gen2_reloaded: `${RELOAD_DIR}/gen2.json`,
  synced_evolved_v2: 'public/assets/policies/step6_v2_evolved.json',
};

for (const [k, p] of Object.entries(policyFiles)) {
  assert.ok(existsSync(p), `Missing policy file ${k}: ${p}`);
}

const pkgs = Object.fromEntries(
  Object.entries(policyFiles).map(([k, p]) => [k, JSON.parse(readFileSync(p, 'utf8'))])
);

// Fail-closed negative check: synthetic_example and tampered policy rejected by loadExportedPythonPolicy
const synthPath = 'public/assets/policies/step6_reference_policy.json';
if (existsSync(synthPath)) {
  const synthPkg = JSON.parse(readFileSync(synthPath, 'utf8'));
  const probe = new RsiSimulationEngine(
    terrains.wild_A,
    {
      sceneId: 'wild_A',
      robotId: 'go2',
      slamId: 'fast_livo2',
      mappingId: 'coremem_dual',
      rsiNavEnabled: true,
      rsiNavModuleId: 'symbolic_guard_56',
      routeId: terrains.wild_A.tasks.splits.dev[0].route_id,
      asyncLatencyNoise: false,
      dynamicObstacles: false,
      speedMultiplier: 1.0,
      cameraMode: 'follow',
      customGoal: null,
    },
    { headlessRollout: true }
  );
  assert.throws(() => probe.loadExportedPythonPolicy(synthPkg), /synthetic/i);
  const tampered = JSON.parse(JSON.stringify(pkgs.gen2_reloaded));
  tampered.signature_sha256 = '0'.repeat(64);
  assert.throws(() => probe.loadExportedPythonPolicy(tampered));
}

const results = [];
for (const [policyName, pkg] of Object.entries(pkgs)) {
  for (const [sceneId, terrain] of Object.entries(terrains)) {
    const routes = [
      ...terrain.tasks.splits.dev.slice(0, 2),
      ...terrain.tasks.splits.protection.slice(0, 2),
    ];
    for (const r of routes) {
      const baseRun = makeEngine(terrain, r.route_id, { policyPkg: null });
      const candRun = makeEngine(terrain, r.route_id, { policyPkg: pkg });
      assert.equal(candRun.snap.rsiNavState.policySource, 'python_export');
      assert.equal(candRun.snap.rsiNavState.policyHash, pkg.policy_hash);
      assert.equal(candRun.snap.collisionCount, 0, `Unexpected collision in ${policyName} ${sceneId} ${r.route_id}`);
      const cmp = comparePairedTraces(baseRun, candRun);
      results.push({ policyName, sceneId, routeId: r.route_id, ...cmp });
    }
  }
}

// Direct Gen 2 vs Gen 1 paired numeric (v, w) comparison on identical routes & equal parameters
const gen2VsGen1 = [];
for (const [sceneId, terrain] of Object.entries(terrains)) {
  for (const r of terrain.tasks.splits.dev.slice(0, 3)) {
    const g1Run = makeEngine(terrain, r.route_id, { policyPkg: pkgs.gen1_reloaded });
    const g2Run = makeEngine(terrain, r.route_id, { policyPkg: pkgs.gen2_reloaded });
    assert.equal(g1Run.snap.collisionCount, 0);
    assert.equal(g2Run.snap.collisionCount, 0);
    gen2VsGen1.push({ sceneId, routeId: r.route_id, ...comparePairedTraces(g1Run, g2Run) });
  }
}

const totalNumericStepsVsBase = results.reduce((s, r) => s + r.numericVwDiffSteps, 0);
const totalNumericStepsGen2VsGen1 = gen2VsGen1.reduce((s, r) => s + r.numericVwDiffSteps, 0);
assert.ok(totalNumericStepsGen2VsGen1 > 0);
assert.ok(totalNumericStepsVsBase > 0, 'Reloaded Python policies must produce >0 genuine numeric (v, w) diffs vs baseline');

const report = {
  schema: 'a2ui_reload_numeric_vw_diff_v1',
  note: 'Strictly measures numeric |Δv|>1e-6 or |Δw|>1e-6 separately from firedRules/backend strings.',
  policies_checked: Object.fromEntries(
    Object.entries(pkgs).map(([k, v]) => [k, { path: policyFiles[k], policy_hash: v.policy_hash, version: v.version, guard_rules: v.guard_rules }])
  ),
  total_paired_routes_vs_baseline: results.length,
  total_numeric_vw_diff_steps_vs_baseline: totalNumericStepsVsBase,
  total_routes_with_numeric_vw_diff_vs_baseline: results.filter((r) => r.numericVwDiffSteps > 0).length,
  total_numeric_vw_diff_steps_gen2_vs_gen1: totalNumericStepsGen2VsGen1,
  all_zero_collisions: results.every((r) => r.candCollisions === 0) && gen2VsGen1.every((r) => r.candCollisions === 0),
  sample_nonzero_vs_baseline: results.filter((r) => r.numericVwDiffSteps > 0).slice(0, 6),
  all_vs_baseline: results,
  gen2_vs_gen1: gen2VsGen1,
};

mkdirSync(OUT_PATH.slice(0, OUT_PATH.lastIndexOf('/')), { recursive: true });
writeFileSync(OUT_PATH, JSON.stringify(report, null, 2));
console.log(
  JSON.stringify(
    {
      total_paired_routes_vs_baseline: report.total_paired_routes_vs_baseline,
      routes_with_numeric_vw_diff: report.total_routes_with_numeric_vw_diff_vs_baseline,
      total_numeric_vw_diff_steps_vs_baseline: report.total_numeric_vw_diff_steps_vs_baseline,
      total_numeric_vw_diff_steps_gen2_vs_gen1: report.total_numeric_vw_diff_steps_gen2_vs_gen1,
      all_zero_collisions: report.all_zero_collisions,
      first_sample: report.sample_nonzero_vs_baseline[0] || null,
    },
    null,
    2
  )
);
