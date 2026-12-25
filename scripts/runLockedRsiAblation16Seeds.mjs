#!/usr/bin/env node
/**
 * Strictly Locked 4-Variable 16-Seed Closed-Loop RSI Ablation Runner
 *
 * Compares **Full RSI (cross-generation counterexample + lineage history)** against
 * **No-History Equal-Budget** under 4 strictly locked confounding variables:
 *   1. Speed Locked: `speedBonusMps = 0` invariant, `regimeRouter = false`, all `cruise_speed:*` rules excluded.
 *   2. Observation Locked: `slamId = 'ekf_odom_lidar_2d'` (ego-sensed SLAM-frame isolated), identical per-(seed, route) EKF & latency disturbance RNG across arms.
 *   3. Budget Locked: identical `computeFairRouteBudget` per route and identical candidate evaluation budget (`generations * candidatesPerGen` paired `dev + protection` rollouts) per arm.
 *   4. Routing Locked: `controllerId = 'guarded_arc'` fixed (`regimeRouter = false`), all `route:*` rules excluded.
 *
 * Enforces strict 3-split separation (`dev` search, `protection` zero-regression safety gate,
 * and single blind `confirm` evaluation at end of each seed) and records exact `firstDivergence`
 * (`routeId`, `step`, `activePredicates`, `noHistoryAction`, `fullRsiAction`) for every diverging seed.
 */
import { createHash } from 'node:crypto';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import os from 'node:os';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { isMainThread, parentPort, Worker, workerData } from 'node:worker_threads';
import { build } from 'esbuild';

function parseArgs(argv) {
  const opts = {
    scene: 'wild_A',
    robot: 'go2',
    mapping: 'coremem_dual',
    seeds: 16,
    generations: 4,
    candidatesPerGen: 2,
    workers: Math.min(8, Math.max(1, (os.cpus()?.length || 4) - 1)),
    outFile: 'public/assets/rsi-campaigns/locked_4var_16seeds_ablation.json',
  };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a === '--scene') opts.scene = argv[++i];
    else if (a === '--robot') opts.robot = argv[++i];
    else if (a === '--mapping') opts.mapping = argv[++i];
    else if (a === '--seeds') opts.seeds = Math.max(1, Number(argv[++i]) || 16);
    else if (a === '--generations') opts.generations = Math.max(1, Number(argv[++i]) || 4);
    else if (a === '--candidates-per-gen') opts.candidatesPerGen = Math.max(1, Number(argv[++i]) || 2);
    else if (a === '--workers') opts.workers = Math.max(1, Number(argv[++i]) || 4);
    else if (a === '--out-file') opts.outFile = argv[++i];
  }
  return opts;
}

// Locked non-speed, non-route baseline guard rules (zero `cruise_speed:*`, zero `route:*`)
const LOCKED_INITIAL_GUARD_RULES = [
  { predicate: 'noisy_scan', action: 'stat_trav:0.40' },
  { predicate: 'recovery_mode', action: 'arc_margin:0.38' },
];

// Locked non-speed, non-route candidate mutation pool (all ds === 0, zero cruise_speed:*, zero route:*)
const LOCKED_CANDIDATE_POOL = [
  {
    id: 'rule_tight_extended_survey',
    proposalType: 'symbolic_rule',
    label: 'LockedRule: tight_clearance → extended_survey:on',
    targetPredicates: ['tight_clearance', 'occluded_cue'],
    safetyDirection: 'conservative',
    dm: 0,
    dc: 0,
    ds: 0,
    rule: { predicate: 'tight_clearance', action: 'extended_survey:on' },
  },
  {
    id: 'rule_recent_blocks_bypass',
    proposalType: 'symbolic_rule',
    label: 'LockedRule: recent_blocks → bypass_replan:on',
    targetPredicates: ['recent_blocks', 'tight_clearance'],
    safetyDirection: 'recovery',
    dm: 0,
    dc: 0,
    ds: 0,
    rule: { predicate: 'recent_blocks', action: 'bypass_replan:on' },
  },
  {
    id: 'rule_recovery_bypass',
    proposalType: 'symbolic_rule',
    label: 'LockedRule: recovery_mode → bypass_replan:on',
    targetPredicates: ['recovery_mode', 'recent_blocks'],
    safetyDirection: 'recovery',
    dm: 0,
    dc: 0,
    ds: 0,
    rule: { predicate: 'recovery_mode', action: 'bypass_replan:on' },
  },
  {
    id: 'rule_tight_margin38',
    proposalType: 'symbolic_rule',
    label: 'LockedRule: tight_clearance → arc_margin:0.38',
    targetPredicates: ['tight_clearance', 'occluded_cue'],
    safetyDirection: 'conservative',
    dm: 0,
    dc: 0,
    ds: 0,
    rule: { predicate: 'tight_clearance', action: 'arc_margin:0.38' },
  },
  {
    id: 'rule_occluded_extended',
    proposalType: 'symbolic_rule',
    label: 'LockedRule: occluded_cue → extended_survey:on',
    targetPredicates: ['occluded_cue', 'noisy_scan'],
    safetyDirection: 'conservative',
    dm: 0,
    dc: 0,
    ds: 0,
    rule: { predicate: 'occluded_cue', action: 'extended_survey:on' },
  },
  {
    id: 'rule_contact_loss_stat55',
    proposalType: 'symbolic_rule',
    label: 'LockedRule: contact_loss_seen → stat_trav:0.55',
    targetPredicates: ['contact_loss_seen', 'noisy_scan', 'blackout_active'],
    safetyDirection: 'conservative',
    dm: 0,
    dc: 0,
    ds: 0,
    rule: { predicate: 'contact_loss_seen', action: 'stat_trav:0.55' },
  },
  {
    id: 'rule_recent_blocks_turn115',
    proposalType: 'symbolic_rule',
    label: 'LockedRule: recent_blocks → arc_turn:1.15',
    targetPredicates: ['recent_blocks', 'recovery_mode'],
    safetyDirection: 'recovery',
    dm: 0,
    dc: 0,
    ds: 0,
    rule: { predicate: 'recent_blocks', action: 'arc_turn:1.15' },
  },
  {
    id: 'param_margin_plus_006',
    proposalType: 'cegis_repair',
    label: 'LockedParam: margin +0.06m, cadence +0.12 (speed +0.00)',
    targetPredicates: ['tight_clearance', 'recovery_mode'],
    safetyDirection: 'conservative',
    dm: 0.06,
    dc: 0.12,
    ds: 0,
    rule: null,
  },
  {
    id: 'param_margin_plus_010',
    proposalType: 'cegis_repair',
    label: 'LockedParam: margin +0.10m, cadence +0.18 (speed +0.00)',
    targetPredicates: ['tight_clearance', 'recent_blocks'],
    safetyDirection: 'conservative',
    dm: 0.1,
    dc: 0.18,
    ds: 0,
    rule: null,
  },
  {
    id: 'param_margin_minus_005',
    proposalType: 'param_tuning',
    label: 'LockedParam: margin -0.05m, cadence +0.05 (speed +0.00)',
    targetPredicates: ['open_corridor'],
    safetyDirection: 'aggressive',
    dm: -0.05,
    dc: 0.05,
    ds: 0,
    rule: null,
  },
  {
    id: 'param_margin_minus_009',
    proposalType: 'param_tuning',
    label: 'LockedParam: margin -0.09m, cadence -0.08 (speed +0.00)',
    targetPredicates: ['open_corridor'],
    safetyDirection: 'aggressive',
    dm: -0.09,
    dc: -0.08,
    ds: 0,
    rule: null,
  },
];

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function hashPolicy(pol) {
  const canon = JSON.stringify({
    marginBonusM: Number(pol.marginBonusM.toFixed(4)),
    reviewCadence: Number(pol.reviewCadence.toFixed(4)),
    speedBonusMps: Number(pol.speedBonusMps.toFixed(4)),
    guardRules: (pol.guardRules || []).map((r) => `${r.predicate}->${r.action}`).sort(),
  });
  return createHash('sha256').update(canon).digest('hex');
}

function makePrng(seedU32) {
  let s = seedU32 >>> 0;
  return () => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

function assertLockedPolicyInvariants(pol, contextLabel) {
  if (Math.abs(pol.speedBonusMps) > 1e-9) {
    throw new Error(`Speed lock violated in ${contextLabel}: speedBonusMps=${pol.speedBonusMps}`);
  }
  for (const r of pol.guardRules || []) {
    if (String(r.action).startsWith('cruise_speed:')) {
      throw new Error(`Speed lock violated by guard rule in ${contextLabel}: ${r.action}`);
    }
    if (String(r.action).startsWith('route:')) {
      throw new Error(`Routing lock violated by guard rule in ${contextLabel}: ${r.action}`);
    }
  }
}

function materializeCandidate(curPol, item) {
  const nm = Number(clamp(curPol.marginBonusM + item.dm, -0.14, 0.32).toFixed(4));
  const nc = Number(clamp(curPol.reviewCadence + item.dc, 0.7, 2.2).toFixed(4));
  const ns = 0; // Strictly locked speedBonusMps = 0
  let nextRules = curPol.guardRules.map((r) => ({ ...r }));
  if (item.rule) {
    const exists = nextRules.some(
      (r) => r.predicate === item.rule.predicate && r.action === item.rule.action
    );
    if (!exists) {
      nextRules = [...nextRules, { ...item.rule }];
    }
  }
  const cand = {
    sourceId: item.id,
    proposalType: item.proposalType,
    label: item.label,
    safetyDirection: item.safetyDirection,
    marginBonusM: nm,
    reviewCadence: nc,
    speedBonusMps: ns,
    guardRules: nextRules,
  };
  cand.policyHash = hashPolicy(cand);
  assertLockedPolicyInvariants(cand, item.label);
  return cand;
}

function packEval(ev) {
  return {
    routes: ev.routesEvaluated,
    steps: ev.totalSteps,
    successRate: Number(ev.successRate.toFixed(4)),
    meanSpl: Number(ev.meanSpl.toFixed(4)),
    collisions: ev.collisions,
    contactEvents: ev.contactEvents,
    meanSimTimeSec: Number(ev.meanSimTimeSec.toFixed(3)),
  };
}

function extractCounterexamplePredicates(evalOut) {
  const counts = {};
  for (const tr of evalOut.routeTraces || []) {
    for (const stepEntry of tr) {
      for (const p of stepEntry.activePredicates || []) {
        counts[p] = (counts[p] || 0) + 1;
      }
    }
  }
  return counts;
}

function judgeCandidateAgainstActive(curDev, curProt, pairedDev, pairedProt, cand) {
  const cDev = packEval(pairedDev.candEval);
  const cProt = packEval(pairedProt.candEval);
  const actionDiffCount = pairedDev.actionDiffCount + pairedProt.actionDiffCount;
  const firstActionDiff = pairedDev.firstActionDiff ?? pairedProt.firstActionDiff ?? null;

  const devDeltaSr = Number((cDev.successRate - curDev.successRate).toFixed(4));
  const protDeltaSr = Number((cProt.successRate - curProt.successRate).toFixed(4));
  const devDeltaSpl = Number((cDev.meanSpl - curDev.meanSpl).toFixed(4));
  const protDeltaSpl = Number((cProt.meanSpl - curProt.meanSpl).toFixed(4));
  const devDeltaTime = Number((cDev.meanSimTimeSec - curDev.meanSimTimeSec).toFixed(3));
  const protDeltaTime = Number((cProt.meanSimTimeSec - curProt.meanSimTimeSec).toFixed(3));

  const passesSafety =
    cProt.collisions <= curProt.collisions &&
    cDev.collisions <= curDev.collisions &&
    cProt.contactEvents <= curProt.contactEvents &&
    cDev.contactEvents <= curDev.contactEvents &&
    cProt.successRate >= curProt.successRate - 1e-6 &&
    cDev.successRate >= curDev.successRate - 1e-6;

  const passesZeroReg =
    protDeltaSpl >= -0.0005 && (protDeltaTime <= 0.35 || protDeltaSpl > 0.0005 || protDeltaSr > 1e-6);
  const hasEffect = actionDiffCount > 0;
  const improvesDev =
    devDeltaSr > 1e-6 ||
    cDev.collisions < curDev.collisions ||
    cDev.contactEvents < curDev.contactEvents ||
    devDeltaSpl > 0.0005 ||
    (devDeltaSpl >= -0.0005 && devDeltaTime < -0.12);

  const promoted = passesSafety && passesZeroReg && hasEffect && improvesDev;
  const rankScore =
    devDeltaSr * 100 +
    (curDev.collisions - cDev.collisions) * 20 +
    (curDev.contactEvents - cDev.contactEvents) * 10 +
    devDeltaSpl * 25 -
    devDeltaTime * 0.4;

  return {
    candidateId: cand.sourceId,
    candidateLabel: cand.label,
    proposalType: cand.proposalType,
    policyHash: cand.policyHash,
    actionDiffCount,
    firstActionDiff,
    dev: cDev,
    protection: cProt,
    devDeltaSr,
    protDeltaSr,
    devDeltaSpl,
    protDeltaSpl,
    devDeltaTimeSec: devDeltaTime,
    protDeltaTimeSec: protDeltaTime,
    status: promoted ? 'PROMOTED' : 'REJECTED',
    safetyFailed: !passesSafety,
    rankScore,
  };
}

function compareBlindConfirmArms(fullConf, noHistConf) {
  // Lexicographic comparison on strictly blind held-out confirm split:
  // 1. Fewer collisions/contactEvents wins
  // 2. Higher clean arrival successRate (> 1e-4) wins
  // 3. Higher meanSpl (> 5e-4) wins
  // 4. Faster meanSimTimeSec (> 0.15s faster at equal SR/SPL/collisions) wins
  const fullContacts = fullConf.collisions + fullConf.contactEvents;
  const noHistContacts = noHistConf.collisions + noHistConf.contactEvents;
  if (fullContacts !== noHistContacts) {
    return {
      verdict: fullContacts < noHistContacts ? 'WIN' : 'LOSS',
      metricReason: `blind confirm collisions+contacts: FullRSI=${fullContacts} vs NoHistory=${noHistContacts}`,
    };
  }
  if (Math.abs(fullConf.successRate - noHistConf.successRate) > 1e-4) {
    return {
      verdict: fullConf.successRate > noHistConf.successRate ? 'WIN' : 'LOSS',
      metricReason: `blind confirm SR: FullRSI=${fullConf.successRate.toFixed(4)} vs NoHistory=${noHistConf.successRate.toFixed(4)}`,
    };
  }
  if (Math.abs(fullConf.meanSpl - noHistConf.meanSpl) > 5e-4) {
    return {
      verdict: fullConf.meanSpl > noHistConf.meanSpl ? 'WIN' : 'LOSS',
      metricReason: `blind confirm SPL: FullRSI=${fullConf.meanSpl.toFixed(4)} vs NoHistory=${noHistConf.meanSpl.toFixed(4)}`,
    };
  }
  if (Math.abs(fullConf.meanSimTimeSec - noHistConf.meanSimTimeSec) > 0.15) {
    return {
      verdict: fullConf.meanSimTimeSec < noHistConf.meanSimTimeSec ? 'WIN' : 'LOSS',
      metricReason: `blind confirm time: FullRSI=${fullConf.meanSimTimeSec.toFixed(3)}s vs NoHistory=${noHistConf.meanSimTimeSec.toFixed(3)}s`,
    };
  }
  return {
    verdict: 'TIE',
    metricReason: `blind confirm tied (SR=${fullConf.successRate.toFixed(4)}, SPL=${fullConf.meanSpl.toFixed(4)}, contacts=${fullContacts})`,
  };
}

async function loadSimBundleAndTerrain(bundleCodeBase64, sceneId) {
  const { loadSceneTerrain, RsiSimulationEngine, RSI_NAV_PROFILES, SCENE_PROFILES } = await import(
    'data:text/javascript;base64,' + bundleCodeBase64
  );
  globalThis.self = globalThis;
  globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
  const origFetch = globalThis.fetch;
  globalThis.fetch = async (url) => {
    const s = String(url);
    if (s.startsWith('blob:')) return origFetch(url);
    const clean = s.startsWith('/') ? s.slice(1) : s;
    const fullPath = resolve('public', clean);
    if (!existsSync(fullPath)) return new Response(null, { status: 404 });
    return new Response(readFileSync(fullPath));
  };
  const baseTerrain = await loadSceneTerrain(sceneId);
  return { baseTerrain, RsiSimulationEngine, RSI_NAV_PROFILES, SCENE_PROFILES };
}

function runSingleSeedLockedAblation({
  seedIdx,
  baseTerrain,
  RsiSimulationEngine,
  opts,
}) {
  const envSeed = 20261217 + seedIdx * 1009;
  const seededTerrain = {
    ...baseTerrain,
    buildMeta: {
      ...baseTerrain.buildMeta,
      seed: envSeed,
    },
  };
  const devRoutes = seededTerrain.tasks.splits.dev || [];
  const protRoutes = seededTerrain.tasks.splits.protection || [];
  const confRoutes = seededTerrain.tasks.splits.confirm || [];

  const lockedUnderlyingModules = {
    controllerId: 'guarded_arc',
    policySource: 'ts_demo_template',
    mechanisms: {
      regimeRouter: false, // Strictly lock routing & prevent regime speed multipliers
      cegisRepair: true,
      statTravGate: true,
      symbolicRules: true,
      extendedSurvey: false,
      bypassReplan: false,
    },
    isaac45RefEnabled: false,
  };

  const lockedSimConfig = {
    sceneId: opts.scene,
    robotId: opts.robot,
    slamId: 'ekf_odom_lidar_2d',
    mappingId: opts.mapping,
    rsiNavEnabled: true,
    rsiNavModuleId: 'symbolic_guard_56',
    underlyingModules: lockedUnderlyingModules,
    routeId: devRoutes[0].route_id,
    asyncLatencyNoise: true,
    dynamicObstacles: true,
    speedMultiplier: 1.0,
    stopOnCollision: true,
    cameraMode: 'follow',
    customGoal: null,
  };

  const engine = new RsiSimulationEngine(seededTerrain, lockedSimConfig, { headlessRollout: true });

  const basePolicy = {
    marginBonusM: 0,
    reviewCadence: 1.0,
    speedBonusMps: 0,
    guardRules: LOCKED_INITIAL_GUARD_RULES.map((r) => ({ ...r })),
  };
  basePolicy.policyHash = hashPolicy(basePolicy);
  assertLockedPolicyInvariants(basePolicy, `seed_${seedIdx}_baseline`);

  const baseDevEval = engine.evaluatePolicyOnSplit('dev', basePolicy, true);
  const baseProtEval = engine.evaluatePolicyOnSplit('protection', basePolicy, true);
  const baseConfEval = engine.evaluatePolicyOnSplit('confirm', basePolicy, false);

  const baseDev = packEval(baseDevEval);
  const baseProt = packEval(baseProtEval);
  const baseConf = packEval(baseConfEval);

  let rolloutStepsTotal = baseDevEval.totalSteps + baseProtEval.totalSteps + baseConfEval.totalSteps;

  // ---------------- ARM A: Full RSI (with cross-generation counterexample & lineage history) ----------------
  let fullPol = { ...basePolicy, guardRules: basePolicy.guardRules.map((r) => ({ ...r })) };
  let fullDev = { ...baseDev };
  let fullProt = { ...baseProt };
  const fullHistory = {
    evaluatedHashes: new Set([fullPol.policyHash]),
    banAggressiveMarginShrink: baseDev.collisions > 0 || baseProt.collisions > 0,
    predicateCounts: {
      ...extractCounterexamplePredicates(baseDevEval),
    },
  };
  const fullGenerations = [];
  let fullCandidateEvals = 0;

  for (let gen = 1; gen <= opts.generations; gen++) {
    const genRng = makePrng((0x517cc1b7 ^ (seedIdx * 4099) ^ (gen * 131)) >>> 0);
    // Score pool items using counterexample predicate history & lineage safety memory
    const scoredPool = LOCKED_CANDIDATE_POOL.map((item) => {
      const cand = materializeCandidate(fullPol, item);
      const alreadySeen = fullHistory.evaluatedHashes.has(cand.policyHash);
      const bannedAggressive =
        fullHistory.banAggressiveMarginShrink && item.safetyDirection === 'aggressive';
      let predScore = 0;
      for (const p of item.targetPredicates) {
        predScore += fullHistory.predicateCounts[p] || 0;
      }
      const needSafety = fullDev.collisions > 0 || fullProt.collisions > 0;
      const safetyBonus =
        needSafety && (item.safetyDirection === 'conservative' || item.safetyDirection === 'recovery')
          ? 500
          : 0;
      const tieJitter = genRng() * 5;
      return {
        item,
        cand,
        priority: (alreadySeen ? -1e6 : 0) + (bannedAggressive ? -5e5 : 0) + safetyBonus + predScore + tieJitter,
      };
    }).sort((a, b) => b.priority - a.priority);

    const selected = scoredPool.slice(0, opts.candidatesPerGen);
    let bestPromoted = null;
    let bestRejected = null;

    for (const { cand } of selected) {
      fullCandidateEvals++;
      fullHistory.evaluatedHashes.add(cand.policyHash);
      const pairedDev = engine.comparePoliciesPairedRollout(devRoutes, fullPol, cand);
      const pairedProt = engine.comparePoliciesPairedRollout(protRoutes, fullPol, cand);
      rolloutStepsTotal +=
        pairedDev.baseEval.totalSteps +
        pairedDev.candEval.totalSteps +
        pairedProt.baseEval.totalSteps +
        pairedProt.candEval.totalSteps;

      const judged = judgeCandidateAgainstActive(fullDev, fullProt, pairedDev, pairedProt, cand);
      if (judged.safetyFailed && cand.safetyDirection === 'aggressive') {
        fullHistory.banAggressiveMarginShrink = true;
      }
      if (judged.dev.collisions > 0) {
        for (const [rk, rv] of Object.entries(pairedDev.candEval.ruleFireCounts || {})) {
          const pred = rk.split(' → ')[0];
          fullHistory.predicateCounts[pred] = (fullHistory.predicateCounts[pred] || 0) + rv;
        }
      }
      if (judged.status === 'PROMOTED') {
        if (!bestPromoted || judged.rankScore > bestPromoted.judged.rankScore) {
          bestPromoted = { cand, judged };
        }
      } else if (!bestRejected || judged.rankScore > bestRejected.judged.rankScore) {
        bestRejected = { cand, judged };
      }
    }

    const chosen = bestPromoted || bestRejected;
    if (bestPromoted) {
      fullPol = bestPromoted.cand;
      fullDev = bestPromoted.judged.dev;
      fullProt = bestPromoted.judged.protection;
    }
    fullGenerations.push({
      generation: gen,
      ...chosen.judged,
    });
  }

  // ---------------- ARM B: No-History Equal-Budget (stateless per-gen candidate sampling) ----------------
  let noHistPol = { ...basePolicy, guardRules: basePolicy.guardRules.map((r) => ({ ...r })) };
  let noHistDev = { ...baseDev };
  let noHistProt = { ...baseProt };
  const noHistGenerations = [];
  let noHistCandidateEvals = 0;

  for (let gen = 1; gen <= opts.generations; gen++) {
    // Stateless PRNG dependent ONLY on (seedIdx, gen) — zero access to prior generations' counterexamples, rejected hashes, or safety failures
    const statelessRng = makePrng((0x9e3779b9 ^ (seedIdx * 7919) ^ (gen * 104729)) >>> 0);
    const shuffled = LOCKED_CANDIDATE_POOL.map((item) => ({ item, r: statelessRng() }))
      .sort((a, b) => a.r - b.r)
      .slice(0, opts.candidatesPerGen)
      .map(({ item }) => ({ item, cand: materializeCandidate(noHistPol, item) }));

    let bestPromoted = null;
    let bestRejected = null;

    for (const { cand } of shuffled) {
      noHistCandidateEvals++;
      const pairedDev = engine.comparePoliciesPairedRollout(devRoutes, noHistPol, cand);
      const pairedProt = engine.comparePoliciesPairedRollout(protRoutes, noHistPol, cand);
      rolloutStepsTotal +=
        pairedDev.baseEval.totalSteps +
        pairedDev.candEval.totalSteps +
        pairedProt.baseEval.totalSteps +
        pairedProt.candEval.totalSteps;

      const judged = judgeCandidateAgainstActive(noHistDev, noHistProt, pairedDev, pairedProt, cand);
      if (judged.status === 'PROMOTED') {
        if (!bestPromoted || judged.rankScore > bestPromoted.judged.rankScore) {
          bestPromoted = { cand, judged };
        }
      } else if (!bestRejected || judged.rankScore > bestRejected.judged.rankScore) {
        bestRejected = { cand, judged };
      }
    }

    const chosen = bestPromoted || bestRejected;
    if (bestPromoted) {
      noHistPol = bestPromoted.cand;
      noHistDev = bestPromoted.judged.dev;
      noHistProt = bestPromoted.judged.protection;
    }
    noHistGenerations.push({
      generation: gen,
      ...chosen.judged,
    });
  }

  if (fullCandidateEvals !== noHistCandidateEvals) {
    throw new Error(
      `Equal-budget lock violated on seed ${seedIdx}: full=${fullCandidateEvals} vs noHist=${noHistCandidateEvals}`
    );
  }

  // ---------------- Blind Held-Out `confirm` Paired Comparison & First Divergence ----------------
  const pairedConfirm = engine.comparePoliciesPairedRollout(confRoutes, noHistPol, fullPol);
  const noHistConf = packEval(pairedConfirm.baseEval);
  const fullConf = packEval(pairedConfirm.candEval);
  rolloutStepsTotal += pairedConfirm.baseEval.totalSteps + pairedConfirm.candEval.totalSteps;

  // If policies differ in hash, also check dev+protection paired divergence in case confirm routes ended before rule trigger
  let firstDivergence = pairedConfirm.firstActionDiff
    ? {
        split: 'confirm',
        routeId: pairedConfirm.firstActionDiff.routeId,
        step: pairedConfirm.firstActionDiff.step,
        activePredicates: pairedConfirm.firstActionDiff.activePredicates,
        noHistoryAction: pairedConfirm.firstActionDiff.baselineAction,
        fullRsiAction: pairedConfirm.firstActionDiff.candidateAction,
      }
    : null;

  let pairedDevActionDiffCount = 0;
  if (!firstDivergence && fullPol.policyHash !== noHistPol.policyHash) {
    const pairedDevArms = engine.comparePoliciesPairedRollout(devRoutes, noHistPol, fullPol);
    pairedDevActionDiffCount = pairedDevArms.actionDiffCount;
    rolloutStepsTotal += pairedDevArms.baseEval.totalSteps + pairedDevArms.candEval.totalSteps;
    if (pairedDevArms.firstActionDiff) {
      firstDivergence = {
        split: 'dev',
        routeId: pairedDevArms.firstActionDiff.routeId,
        step: pairedDevArms.firstActionDiff.step,
        activePredicates: pairedDevArms.firstActionDiff.activePredicates,
        noHistoryAction: pairedDevArms.firstActionDiff.baselineAction,
        fullRsiAction: pairedDevArms.firstActionDiff.candidateAction,
      };
    }
  }

  const cmp = compareBlindConfirmArms(fullConf, noHistConf);

  return {
    seed: seedIdx,
    envSeed,
    evalBudgetPerArm: fullCandidateEvals,
    rolloutStepsTotal,
    verdict: cmp.verdict,
    metricReason: cmp.metricReason,
    policiesDiffer: fullPol.policyHash !== noHistPol.policyHash,
    pairedConfirmActionDiffCount: pairedConfirm.actionDiffCount,
    pairedDevActionDiffCount,
    firstDivergence,
    baseline: {
      policyHash: basePolicy.policyHash,
      dev: baseDev,
      protection: baseProt,
      confirm: baseConf,
    },
    fullRsi: {
      policyHash: fullPol.policyHash,
      params: {
        marginBonusM: fullPol.marginBonusM,
        reviewCadence: fullPol.reviewCadence,
        speedBonusMps: fullPol.speedBonusMps,
      },
      guardRules: fullPol.guardRules,
      promotedCount: fullGenerations.filter((g) => g.status === 'PROMOTED').length,
      dev: fullDev,
      protection: fullProt,
      confirm: fullConf,
      generations: fullGenerations,
    },
    noHistoryEqualBudget: {
      policyHash: noHistPol.policyHash,
      params: {
        marginBonusM: noHistPol.marginBonusM,
        reviewCadence: noHistPol.reviewCadence,
        speedBonusMps: noHistPol.speedBonusMps,
      },
      guardRules: noHistPol.guardRules,
      promotedCount: noHistGenerations.filter((g) => g.status === 'PROMOTED').length,
      dev: noHistDev,
      protection: noHistProt,
      confirm: noHistConf,
      generations: noHistGenerations,
    },
  };
}

if (!isMainThread) {
  const { seedIndices, bundleCodeBase64, opts } = workerData;
  const { baseTerrain, RsiSimulationEngine } = await loadSimBundleAndTerrain(
    bundleCodeBase64,
    opts.scene
  );
  const results = [];
  for (const seedIdx of seedIndices) {
    results.push(
      runSingleSeedLockedAblation({
        seedIdx,
        baseTerrain,
        RsiSimulationEngine,
        opts,
      })
    );
  }
  parentPort.postMessage(results);
} else {
  const opts = parseArgs(process.argv.slice(2));
  const t0 = performance.now();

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
  const bundleCodeBase64 = Buffer.from(bundle.outputFiles[0].contents).toString('base64');

  const nWorkers = Math.min(opts.workers, opts.seeds);
  const buckets = Array.from({ length: nWorkers }, () => []);
  for (let s = 0; s < opts.seeds; s++) {
    buckets[s % nWorkers].push(s);
  }

  const workerPath = fileURLToPath(import.meta.url);
  const chunks = await Promise.all(
    buckets.map(
      (seedIndices) =>
        new Promise((resolvePromise, rejectPromise) => {
          const w = new Worker(workerPath, {
            workerData: { seedIndices, bundleCodeBase64, opts },
          });
          w.on('message', resolvePromise);
          w.on('error', rejectPromise);
          w.on('exit', (code) => {
            if (code !== 0) rejectPromise(new Error(`Worker exited with code ${code}`));
          });
        })
    )
  );

  const seedResults = chunks.flat().sort((a, b) => a.seed - b.seed);
  const wins = seedResults.filter((r) => r.verdict === 'WIN').length;
  const ties = seedResults.filter((r) => r.verdict === 'TIE').length;
  const losses = seedResults.filter((r) => r.verdict === 'LOSS').length;
  const totalRolloutSteps = seedResults.reduce((acc, r) => acc + r.rolloutStepsTotal, 0);

  const avg = (arr, fn) =>
    Number((arr.reduce((s, x) => s + fn(x), 0) / Math.max(1, arr.length)).toFixed(4));

  const lockedSpec = {
    speedLock: {
      speedBonusMps: 0,
      regimeRouterSpeedScaling: false,
      cruiseSpeedRulesExcluded: true,
      speedMultiplier: 1.0,
    },
    observationLock: {
      slamId: 'ekf_odom_lidar_2d',
      slamMode: 'real_backend',
      egoSensorProjectedInSlamFrame: true,
      zeroPoseGtLeakage: true,
      asyncLatencyNoise: true,
      dynamicObstacles: true,
      sharedPerSeedEnvRng: true,
    },
    budgetLock: {
      generations: opts.generations,
      candidatesPerGen: opts.candidatesPerGen,
      pairedEvalCallsPerArmPerSeed: opts.generations * opts.candidatesPerGen,
      routeStepBudgetFormula: 'computeFairRouteBudget(dt=0.2)',
    },
    routingLock: {
      controllerId: 'guarded_arc',
      regimeRouter: false,
      routeSwitchingRulesExcluded: true,
    },
  };
  const configLockHash = createHash('sha256')
    .update(JSON.stringify({ scene: opts.scene, robot: opts.robot, mapping: opts.mapping, lockedSpec }))
    .digest('hex');

  const elapsedSec = Number(((performance.now() - t0) / 1000).toFixed(2));
  const divergingSeeds = seedResults
    .filter((r) => r.firstDivergence !== null)
    .map((r) => ({
      seed: r.seed,
      verdict: r.verdict,
      pairedConfirmActionDiffCount: r.pairedConfirmActionDiffCount,
      firstDivergence: r.firstDivergence,
      metricReason: r.metricReason,
    }));

  const negativeSeeds = seedResults
    .filter((r) => r.verdict === 'LOSS')
    .map((r) => ({
      seed: r.seed,
      envSeed: r.envSeed,
      metricReason: r.metricReason,
      firstDivergence: r.firstDivergence,
      fullRsiConfirm: r.fullRsi.confirm,
      noHistoryConfirm: r.noHistoryEqualBudget.confirm,
    }));

  const report = {
    schema: 'a2ui_locked_4var_ablation_v1',
    timestamp: new Date().toISOString(),
    sceneId: opts.scene,
    robotId: opts.robot,
    mappingId: opts.mapping,
    seedsEvaluated: opts.seeds,
    elapsedSec,
    totalRolloutSteps,
    configLockHash,
    lockedVariables: lockedSpec,
    reproduceCmd: `npm run rsi:ablation16 -- --scene ${opts.scene} --seeds ${opts.seeds} --generations ${opts.generations} --candidates-per-gen ${opts.candidatesPerGen}`,
    summary: {
      wins,
      ties,
      losses,
      netWinRate: Number(((wins - losses) / opts.seeds).toFixed(4)),
      canClaimPositiveRsiHistoryGain: wins > losses && losses === 0,
      honestConclusion:
        wins > losses
          ? `16 种子四变量锁定闭环对照：完整 RSI 对无历史对等预算为 ${wins} 胜 ${ties} 平 ${losses} 负${losses > 0 ? '（存在负向种子，须按带退化风险披露）' : '（零负向种子）'}`
          : `16 种子四变量锁定闭环对照：完整 RSI 对无历史对等预算为 ${wins} 胜 ${ties} 平 ${losses} 负，无统计净正增益，严禁宣称历史记忆带来净收益`,
      meanBlindConfirm: {
        baselineSr: avg(seedResults, (r) => r.baseline.confirm.successRate),
        fullRsiSr: avg(seedResults, (r) => r.fullRsi.confirm.successRate),
        noHistorySr: avg(seedResults, (r) => r.noHistoryEqualBudget.confirm.successRate),
        baselineSpl: avg(seedResults, (r) => r.baseline.confirm.meanSpl),
        fullRsiSpl: avg(seedResults, (r) => r.fullRsi.confirm.meanSpl),
        noHistorySpl: avg(seedResults, (r) => r.noHistoryEqualBudget.confirm.meanSpl),
        baselineCollisions: avg(seedResults, (r) => r.baseline.confirm.collisions),
        fullRsiCollisions: avg(seedResults, (r) => r.fullRsi.confirm.collisions),
        noHistoryCollisions: avg(seedResults, (r) => r.noHistoryEqualBudget.confirm.collisions),
      },
      divergingSeedCount: divergingSeeds.length,
      negativeSeedCount: negativeSeeds.length,
    },
    negativeSeeds,
    divergingSeeds,
    seeds: seedResults,
  };

  const outPath = resolve(opts.outFile);
  mkdirSync(resolve(outPath, '..'), { recursive: true });
  writeFileSync(outPath, JSON.stringify(report, null, 2));

  console.log(
    JSON.stringify(
      {
        schema: report.schema,
        sceneId: report.sceneId,
        seedsEvaluated: report.seedsEvaluated,
        elapsedSec: report.elapsedSec,
        totalRolloutSteps: report.totalRolloutSteps,
        configLockHash: report.configLockHash.slice(0, 16),
        wins,
        ties,
        losses,
        divergingSeedCount: divergingSeeds.length,
        negativeSeedCount: negativeSeeds.length,
        meanBlindConfirm: report.summary.meanBlindConfirm,
        honestConclusion: report.summary.honestConclusion,
        saved: outPath,
      },
      null,
      2
    )
  );
}
