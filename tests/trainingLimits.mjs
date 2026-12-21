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
      asyncLatencyNoise: noise,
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
  assert.equal(e.getSnapshot().rsiNavState.effectiveSpeedCapMps,policyPkg.profile.max_cruise_speed_mps);
  assert.equal(e.getSnapshot().rsiNavState.effectiveArcMarginM,policyPkg.profile.arc_clearance_margin_m);
  e.start();
  for (let i = 0; i < 420 && e.getSnapshot().status === 'running'; i++) {
    e.step(0.2);
  }
  return { snap: e.getSnapshot(), trace: e.getStepActionTrace(), e };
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


const training=JSON.parse(readFileSync(RELOAD_DIR+'/gen2_training.json'));
const orig=pkgs.gen2_reloaded;
assert.equal(orig.policy_hash,training.policy_hash);
assert.notEqual(orig.signature_sha256,training.signature_sha256);
assert.deepEqual(orig.guard_rules,training.guard_rules);
for(const k of ['max_cruise_speed_mps','arc_clearance_margin_m','arc_turn_threshold_rad','route_open_clearance_m'])
  assert.equal(training.profile[k],training.scaffold_config[k]);
const rows=[];
for(var noise of [true,false]){
  for(const [scene,t] of Object.entries(terrains)){
    for(const r of t.tasks.splits.dev.slice(0,4)){
      const a=makeEngine(t,r.route_id,{policyPkg:orig}), b=makeEngine(t,r.route_id,{policyPkg:training});
      const cmp=comparePairedTraces(a,b);
      console.log(scene,r.route_id,noise,cmp.baseStatus,cmp.candStatus,cmp.baseCollisions,cmp.candCollisions,cmp.numericVwDiffSteps)
      rows.push({scene,noise,route:r.route_id,...cmp});
      const bad=structuredClone(training);
      bad.profile.max_cruise_speed_mps=1.4;
      assert.throws(()=>b.e.loadExportedPythonPolicy(bad));
      b.e.resetToTsTemplatePolicy();
      assert.equal(b.e.getSnapshot().rsiNavState.effectiveSpeedCapMps,1.4);
    }
  }
}
writeFileSync(OUT_PATH,JSON.stringify(rows,null,2));
assert.ok(rows.every(r=>r.candStatus==='arrived' && r.candCollisions===0 && r.numericVwDiffSteps>0));
