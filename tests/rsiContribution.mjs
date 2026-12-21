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


const rows=[];
for(var noise of [true,false]){
  for(const [scene,terrain] of Object.entries(terrains)){
    for(const r of terrain.tasks.splits.dev.slice(0,4)){
      const opts={policyPkg:pkgs.gen2_reloaded};
      const full=makeEngine(terrain,r.route_id,opts);
      const none=makeEngine(terrain,r.route_id,{...opts,ruleFilter:()=>false});
      const contact=makeEngine(terrain,r.route_id,{...opts,ruleFilter:q=>q.predicate==='contact_loss_seen'});
      const noisy=makeEngine(terrain,r.route_id,{...opts,ruleFilter:q=>q.predicate==='noisy_scan'});
      const row={noise,scene,route:r.route_id};
      for(const [name,a,b] of [['contactOnly',none,contact],['contactContribution',noisy,full],['noisyContribution',contact,full],['combined',none,full]]){
        assert.equal(a.snap.collisionCount+b.snap.collisionCount,0);
        row[name]=comparePairedTraces(a,b);
      }
      rows.push(row);
      console.log(scene,r.route_id,noise,...['contactOnly','contactContribution','noisyContribution','combined'].map(k=>row[k].numericVwDiffSteps));
    }
  }
}
writeFileSync(OUT_PATH,JSON.stringify(rows,null,2));
