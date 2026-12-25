#!/usr/bin/env node
/**
 * Headless A2UI Closed-Loop RSI Optimization Campaign Runner
 *
 * Executes real multi-generation closed-loop trajectory rollouts on the exact A2UI
 * `RsiSimulationEngine` (including continuous swept collision detection, real EKF+LiDAR SLAM,
 * FieldHarness-RSI underlying navigation modules, and paired action-diff verification).
 *
 * Enforces strict 3-split separation:
 *   - `dev`: candidate search & E1 attribution
 *   - `protection`: strict zero-regression safety & SPL gate
 *   - `confirm`: strictly blind held-out evaluation (Gen 0 baseline vs final promoted policy only)
 *
 * Persists campaign deliverables under `public/assets/rsi-campaigns/` so the live A2UI UI
 * automatically loads and lets the user apply any verified optimized policy in one click.
 */
import { createHash } from 'node:crypto';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { build } from 'esbuild';

function parseArgs(argv) {
  const opts = {
    scene: 'wild_A',
    module: 'regime_cegis_54d',
    robot: 'go2',
    slam: 'fast_livo2',
    mapping: 'coremem_dual',
    generations: 5,
    latency: false,
    dynamic: false,
    label: '',
    outDir: 'public/assets/rsi-campaigns',
  };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a === '--scene') opts.scene = argv[++i];
    else if (a === '--module') opts.module = argv[++i];
    else if (a === '--robot') opts.robot = argv[++i];
    else if (a === '--slam') opts.slam = argv[++i];
    else if (a === '--mapping') opts.mapping = argv[++i];
    else if (a === '--generations') opts.generations = Math.max(1, Number(argv[++i]) || 5);
    else if (a === '--latency') opts.latency = true;
    else if (a === '--dynamic') opts.dynamic = true;
    else if (a === '--label') opts.label = argv[++i] || '';
    else if (a === '--out-dir') opts.outDir = argv[++i];
    else if (a === '--help' || a === '-h') {
      console.log(
        'Usage: node scripts/runRsiCampaign.mjs [--scene wild_A] [--module regime_cegis_54d|symbolic_guard_56|guarded_arc|guarded_pursuit] [--robot go2] [--slam fast_livo2|ekf_lidar_real] [--mapping coremem_dual] [--generations 5] [--latency] [--dynamic] [--label name]'
      );
      process.exit(0);
    }
  }
  return opts;
}

const opts = parseArgs(process.argv.slice(2));
const tStart = performance.now();

// Bundle exact A2UI simulation modules in-memory so CLI & Web UI share 100% identical physics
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
  loadSceneTerrain,
  RsiSimulationEngine,
  RSI_NAV_PROFILES,
  SCENE_PROFILES,
  DEFAULT_SYMBOLIC_GUARD_RULES,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

if (!SCENE_PROFILES[opts.scene]) {
  throw new Error(`Unknown scene "${opts.scene}". Available: ${Object.keys(SCENE_PROFILES).join(', ')}`);
}
if (!RSI_NAV_PROFILES[opts.module]) {
  throw new Error(`Unknown module "${opts.module}". Available: ${Object.keys(RSI_NAV_PROFILES).join(', ')}`);
}

// Node polyfills for local public/ asset loading
globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const origFetch = globalThis.fetch;
globalThis.fetch = async (url) => {
  const s = String(url);
  if (s.startsWith('blob:')) return origFetch(url);
  const clean = s.startsWith('/') ? s.slice(1) : s;
  const fullPath = resolve('public', clean);
  if (!existsSync(fullPath)) {
    return new Response(null, { status: 404 });
  }
  return new Response(readFileSync(fullPath));
};

const terrain = await loadSceneTerrain(opts.scene);
const devRoutes = terrain.tasks.splits.dev || [];
const protRoutes = terrain.tasks.splits.protection || [];
const confRoutes = terrain.tasks.splits.confirm || [];
if (devRoutes.length === 0 || protRoutes.length === 0) {
  throw new Error(`Scene ${opts.scene} missing dev/protection splits`);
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

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

const baseCfg = {
  sceneId: opts.scene,
  robotId: opts.robot,
  slamId: opts.slam,
  mappingId: opts.mapping,
  rsiNavEnabled: true,
  rsiNavModuleId: opts.module,
  routeId: devRoutes[0].route_id,
  asyncLatencyNoise: opts.latency,
  dynamicObstacles: opts.dynamic,
  speedMultiplier: 1.0,
  cameraMode: 'follow',
  customGoal: null,
};

const engine = new RsiSimulationEngine(terrain, baseCfg, { headlessRollout: true });

// Initial Gen 0 baseline policy
let activePolicy = {
  marginBonusM: 0,
  reviewCadence: 1.0,
  speedBonusMps: 0,
  guardRules: opts.module === 'symbolic_guard_56' ? DEFAULT_SYMBOLIC_GUARD_RULES.map((r) => ({ ...r })) : [],
};
activePolicy.policyHash = hashPolicy(activePolicy);

let totalRolloutSteps = 0;

function packSplit(ev) {
  totalRolloutSteps += ev.totalSteps;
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

// Baseline evaluation on dev, protection, and blind confirm
const baseDevRaw = engine.evaluatePolicyOnSplit('dev', activePolicy);
const baseProtRaw = engine.evaluatePolicyOnSplit('protection', activePolicy);
const baseConfRaw = engine.evaluatePolicyOnSplit('confirm', activePolicy);

let curDev = packSplit(baseDevRaw);
let curProt = packSplit(baseProtRaw);
const baselineSummary = {
  policyHash: activePolicy.policyHash,
  dev: { ...curDev },
  protection: { ...curProt },
  confirm: packSplit(baseConfRaw),
};

// Candidate pools: pure symbolic rules (zero bundled params) + bounded continuous param mutations
const SYMBOLIC_RULE_POOL = [
  { label: 'Rule: tight_clearance → extended_survey:on', rule: { predicate: 'tight_clearance', action: 'extended_survey:on' } },
  { label: 'Rule: tight_clearance → arc_margin:0.38', rule: { predicate: 'tight_clearance', action: 'arc_margin:0.38' } },
  { label: 'Rule: occluded_cue → route:guarded_arc', rule: { predicate: 'occluded_cue', action: 'route:guarded_arc' } },
  { label: 'Rule: noisy_scan → stat_trav:0.55', rule: { predicate: 'noisy_scan', action: 'stat_trav:0.55' } },
  { label: 'Rule: contact_loss_seen → stat_trav:0.55', rule: { predicate: 'contact_loss_seen', action: 'stat_trav:0.55' } },
  { label: 'Rule: recovery_mode → bypass_replan:on', rule: { predicate: 'recovery_mode', action: 'bypass_replan:on' } },
  { label: 'Rule: recent_blocks → arc_margin:0.38', rule: { predicate: 'recent_blocks', action: 'arc_margin:0.38' } },
  { label: 'Rule: open_corridor → cruise_speed:1.40', rule: { predicate: 'open_corridor', action: 'cruise_speed:1.40' } },
  { label: 'Rule: blackout_active → cruise_speed:0.80', rule: { predicate: 'blackout_active', action: 'cruise_speed:0.80' } },
];

function buildGenerationCandidates(gen, curPol, curDevStats, hadSafetyReject) {
  const cands = [];
  const needSafetyRepair = hadSafetyReject || curDevStats.collisions > 0 || curDevStats.contactEvents > 0 || curDevStats.successRate < 1.0;

  if (opts.module === 'symbolic_guard_56') {
    // Try pure symbolic rules first (strictly 0 param delta!)
    for (let k = 0; k < 2; k++) {
      const item = SYMBOLIC_RULE_POOL[(gen * 2 + k - 2) % SYMBOLIC_RULE_POOL.length];
      const already = curPol.guardRules.some(
        (r) => r.predicate === item.rule.predicate && r.action === item.rule.action
      );
      if (!already) {
        cands.push({
          proposalType: 'symbolic_rule',
          label: item.label,
          marginBonusM: curPol.marginBonusM,
          reviewCadence: curPol.reviewCadence,
          speedBonusMps: curPol.speedBonusMps,
          guardRules: [...curPol.guardRules, { ...item.rule }],
        });
      }
    }
  }

  // Bounded parameter tuning proposals (explicitly labeled param_tuning, never disguised as pure rule!)
  const paramDeltas = needSafetyRepair
    ? [
        { tag: 'CEGIS-SafetyMargin+0.08', dm: 0.08, ds: -0.06, dc: 0.15 },
        { tag: 'CEGIS-ArcMargin+0.12', dm: 0.12, ds: -0.10, dc: 0.20 },
        { tag: 'Balanced+0.05m/+0.12mps', dm: 0.05, ds: 0.12, dc: 0.10 },
      ]
    : [
        { tag: `CruiseOpt-G${gen} (+0.14m/s, +0.03m)`, dm: 0.03, ds: 0.14, dc: 0.10 },
        { tag: `MarginTrim-G${gen} (+0.18m/s, -0.04m)`, dm: -0.04, ds: 0.18, dc: 0.05 },
        { tag: `SafeSpeed-G${gen} (+0.10m/s, +0.06m)`, dm: 0.06, ds: 0.10, dc: 0.15 },
      ];

  for (const d of paramDeltas) {
    const nm = Number(clamp(curPol.marginBonusM + d.dm, -0.15, 0.35).toFixed(4));
    const ns = Number(clamp(curPol.speedBonusMps + d.ds, -0.25, 0.45).toFixed(4));
    const nc = Number(clamp(curPol.reviewCadence + d.dc, 0.6, 2.5).toFixed(4));
    if (nm === curPol.marginBonusM && ns === curPol.speedBonusMps && nc === curPol.reviewCadence) {
      continue;
    }
    cands.push({
      proposalType: needSafetyRepair ? 'cegis_repair' : 'param_tuning',
      label: d.tag,
      marginBonusM: nm,
      reviewCadence: nc,
      speedBonusMps: ns,
      guardRules: curPol.guardRules.map((r) => ({ ...r })),
    });
  }
  return cands;
}

const generations = [];
let promotedCount = 0;
let rejectedCount = 0;
let cegisRepairs = 0;
let hadSafetyReject = false;

for (let gen = 1; gen <= opts.generations; gen++) {
  const candidates = buildGenerationCandidates(gen, activePolicy, curDev, hadSafetyReject);
  let best = null;
  let bestReject = null;

  for (const cand of candidates) {
    const candPol = {
      marginBonusM: cand.marginBonusM,
      reviewCadence: cand.reviewCadence,
      speedBonusMps: cand.speedBonusMps,
      guardRules: cand.guardRules,
      policyHash: hashPolicy(cand),
    };

    const pairedDev = engine.comparePoliciesPairedRollout(devRoutes, activePolicy, candPol);
    const pairedProt = engine.comparePoliciesPairedRollout(protRoutes, activePolicy, candPol);
    const cDev = packSplit(pairedDev.candEval);
    const cProt = packSplit(pairedProt.candEval);
    // Also count baseline paired replay steps
    totalRolloutSteps += pairedDev.baseEval.totalSteps + pairedProt.baseEval.totalSteps;

    const actionDiffCount = pairedDev.actionDiffCount + pairedProt.actionDiffCount;
    const firstActionDiff = pairedDev.firstActionDiff ?? pairedProt.firstActionDiff ?? null;
    const combinedFireCounts = { ...(pairedDev.candEval.ruleFireCounts || {}) };
    for (const [rk, rv] of Object.entries(pairedProt.candEval.ruleFireCounts || {})) {
      combinedFireCounts[rk] = (combinedFireCounts[rk] || 0) + rv;
    }
    const devDeltaSpl = Number((cDev.meanSpl - curDev.meanSpl).toFixed(4));
    const protDeltaSpl = Number((cProt.meanSpl - curProt.meanSpl).toFixed(4));
    const devDeltaSr = Number((cDev.successRate - curDev.successRate).toFixed(4));
    const protDeltaSr = Number((cProt.successRate - curProt.successRate).toFixed(4));
    const devDeltaTime = Number((cDev.meanSimTimeSec - curDev.meanSimTimeSec).toFixed(3));
    const protDeltaTime = Number((cProt.meanSimTimeSec - curProt.meanSimTimeSec).toFixed(3));

    const passesSafety =
      cProt.collisions <= curProt.collisions &&
      cDev.collisions <= curDev.collisions &&
      cProt.contactEvents <= curProt.contactEvents &&
      cDev.contactEvents <= curDev.contactEvents &&
      cProt.successRate >= curProt.successRate - 1e-6 &&
      cDev.successRate >= curDev.successRate - 1e-6;

    const passesZeroReg = protDeltaSpl >= -0.0005 && (protDeltaTime <= 0.35 || protDeltaSpl > 0.0005);
    const hasEffect = actionDiffCount > 0;
    const improvesDev =
      devDeltaSr > 1e-6 ||
      cDev.collisions < curDev.collisions ||
      cDev.contactEvents < curDev.contactEvents ||
      devDeltaSpl > 0.0005 ||
      (devDeltaSpl >= -0.0005 && devDeltaTime < -0.12);

    const passed = passesSafety && passesZeroReg && hasEffect && improvesDev;
    const rankScore =
      devDeltaSr * 100 +
      (curDev.collisions - cDev.collisions) * 20 +
      (curDev.contactEvents - cDev.contactEvents) * 10 +
      devDeltaSpl * 25 -
      devDeltaTime * 0.4;

    const entry = {
      generation: gen,
      proposalType: cand.proposalType,
      candidateLabel: cand.label,
      policyHash: candPol.policyHash,
      parentHash: activePolicy.policyHash,
      actionDiffCount,
      firstActionDiff,
      ruleFireCounts: combinedFireCounts,
      dev: cDev,
      protection: cProt,
      devDeltaSr,
      protDeltaSr,
      devDeltaSpl,
      protDeltaSpl,
      devDeltaTimeSec: devDeltaTime,
      protDeltaTimeSec: protDeltaTime,
      status: passed ? 'PROMOTED' : 'REJECTED',
      reason: passed
        ? `双集零退化门通过 (actionDiff=${actionDiffCount}, Dev ΔSR=${(devDeltaSr * 100).toFixed(1)}%, ΔSPL=${devDeltaSpl >= 0 ? '+' : ''}${devDeltaSpl.toFixed(4)}, Δt=${devDeltaTime.toFixed(2)}s)`
        : !hasEffect
          ? '候选策略未触发任何动作差异 (actionDiff=0)，拒绝无效应晋升'
          : !passesSafety
            ? `安全门拦截 (碰撞 ${cDev.collisions}/${cProt.collisions}, 接触 ${cDev.contactEvents}/${cProt.contactEvents})`
            : !passesZeroReg
              ? `Protection 集退化 (ΔSPL=${protDeltaSpl.toFixed(4)}, Δt=${protDeltaTime.toFixed(2)}s)`
              : `Dev 集无净收益 (ΔSPL=${devDeltaSpl.toFixed(4)}, Δt=${devDeltaTime.toFixed(2)}s)`,
      _pol: candPol,
      _rank: rankScore,
      _safetyFail: !passesSafety,
    };

    if (passed) {
      if (!best || entry._rank > best._rank) best = entry;
    } else if (!bestReject || entry._rank > bestReject._rank) {
      bestReject = entry;
    }
  }

  const chosen = best || bestReject;
  if (!chosen) break;

  if (chosen.status === 'PROMOTED') {
    activePolicy = chosen._pol;
    curDev = chosen.dev;
    curProt = chosen.protection;
    promotedCount++;
    if (chosen.proposalType === 'cegis_repair') cegisRepairs++;
    hadSafetyReject = false;
  } else {
    rejectedCount++;
    if (chosen._safetyFail) hadSafetyReject = true;
  }

  const { _pol, _rank, _safetyFail, ...cleanEntry } = chosen;
  generations.push(cleanEntry);
}

// Final strictly blind held-out evaluation on `confirm` split (NEVER touched during Gen 1..N!)
const finalConfRaw = engine.evaluatePolicyOnSplit('confirm', activePolicy);
const finalConf = packSplit(finalConfRaw);

const elapsedSec = Number(((performance.now() - tStart) / 1000).toFixed(2));
const tsTag = new Date().toISOString().replace(/[-:T]/g, '').slice(0, 14);
const faultTag = [opts.latency ? 'R2lat' : '', opts.dynamic ? 'R3dyn' : ''].filter(Boolean).join('_') || 'clean';
const campaignId = opts.label
  ? opts.label.replace(/[^a-zA-Z0-9_-]/g, '_')
  : `${opts.scene}_${opts.module}_${faultTag}_${tsTag}`;

const record = {
  schema: 'a2ui_rsi_campaign_v1',
  campaignId,
  timestamp: new Date().toISOString(),
  elapsedSec,
  totalRolloutSteps,
  config: {
    sceneId: opts.scene,
    sceneName: SCENE_PROFILES[opts.scene].shortName,
    robotId: opts.robot,
    slamId: opts.slam,
    mappingId: opts.mapping,
    rsiNavModuleId: opts.module,
    moduleName: RSI_NAV_PROFILES[opts.module].shortName,
    asyncLatencyNoise: opts.latency,
    dynamicObstacles: opts.dynamic,
    generationsRequested: opts.generations,
  },
  reproduceCmd: `npm run rsi:campaign -- --scene ${opts.scene} --module ${opts.module} --robot ${opts.robot} --slam ${opts.slam} --mapping ${opts.mapping} --generations ${opts.generations}${opts.latency ? ' --latency' : ''}${opts.dynamic ? ' --dynamic' : ''}`,
  baseline: baselineSummary,
  final: {
    versionLabel: `v${promotedCount} (${campaignId.slice(0, 18)})`,
    policyHash: activePolicy.policyHash,
    params: {
      marginBonusM: activePolicy.marginBonusM,
      reviewCadence: activePolicy.reviewCadence,
      speedBonusMps: activePolicy.speedBonusMps,
    },
    guardRules: activePolicy.guardRules,
    dev: curDev,
    protection: curProt,
    confirm: finalConf,
  },
  deltas: {
    devDeltaSr: Number((curDev.successRate - baselineSummary.dev.successRate).toFixed(4)),
    devDeltaSpl: Number((curDev.meanSpl - baselineSummary.dev.meanSpl).toFixed(4)),
    devDeltaTimeSec: Number((curDev.meanSimTimeSec - baselineSummary.dev.meanSimTimeSec).toFixed(3)),
    protDeltaSr: Number((curProt.successRate - baselineSummary.protection.successRate).toFixed(4)),
    protDeltaSpl: Number((curProt.meanSpl - baselineSummary.protection.meanSpl).toFixed(4)),
    protDeltaTimeSec: Number((curProt.meanSimTimeSec - baselineSummary.protection.meanSimTimeSec).toFixed(3)),
    confirmDeltaSr: Number((finalConf.successRate - baselineSummary.confirm.successRate).toFixed(4)),
    confirmDeltaSpl: Number((finalConf.meanSpl - baselineSummary.confirm.meanSpl).toFixed(4)),
    confirmDeltaTimeSec: Number((finalConf.meanSimTimeSec - baselineSummary.confirm.meanSimTimeSec).toFixed(3)),
    confirmDeltaCollisions: finalConf.collisions - baselineSummary.confirm.collisions,
    confirmDeltaContacts: finalConf.contactEvents - baselineSummary.confirm.contactEvents,
  },
  stats: {
    promotedCount,
    rejectedCount,
    cegisRepairs,
  },
  generations,
};

mkdirSync(opts.outDir, { recursive: true });
const outFile = resolve(opts.outDir, `${campaignId}.json`);
writeFileSync(outFile, JSON.stringify(record, null, 2));

const indexPath = resolve(opts.outDir, 'campaigns_index.json');
let indexDoc = { schema: 'a2ui_rsi_campaigns_index_v1', updatedAt: record.timestamp, campaigns: [] };
if (existsSync(indexPath)) {
  try {
    const prev = JSON.parse(readFileSync(indexPath, 'utf8'));
    if (Array.isArray(prev.campaigns)) indexDoc.campaigns = prev.campaigns;
  } catch {
    // ignore malformed index
  }
}

const summaryEntry = {
  campaignId: record.campaignId,
  timestamp: record.timestamp,
  file: `/assets/rsi-campaigns/${campaignId}.json`,
  config: record.config,
  totalRolloutSteps: record.totalRolloutSteps,
  elapsedSec: record.elapsedSec,
  stats: record.stats,
  baseline: record.baseline,
  final: record.final,
  deltas: record.deltas,
  reproduceCmd: record.reproduceCmd,
};

indexDoc.updatedAt = record.timestamp;
indexDoc.campaigns = [
  summaryEntry,
  ...indexDoc.campaigns.filter((c) => c.campaignId !== record.campaignId),
].slice(0, 24);
writeFileSync(indexPath, JSON.stringify(indexDoc, null, 2));

console.log(
  JSON.stringify(
    {
      campaignId: record.campaignId,
      scene: opts.scene,
      module: opts.module,
      slam: opts.slam,
      faults: faultTag,
      elapsedSec,
      totalRolloutSteps,
      promoted: `${promotedCount}/${opts.generations}`,
      dev: `${(baselineSummary.dev.successRate * 100).toFixed(0)}%→${(curDev.successRate * 100).toFixed(0)}% SR | SPL ${baselineSummary.dev.meanSpl.toFixed(3)}→${curDev.meanSpl.toFixed(3)} | Δt ${record.deltas.devDeltaTimeSec}s`,
      protection: `${(baselineSummary.protection.successRate * 100).toFixed(0)}%→${(curProt.successRate * 100).toFixed(0)}% SR | SPL ${baselineSummary.protection.meanSpl.toFixed(3)}→${curProt.meanSpl.toFixed(3)} | Δt ${record.deltas.protDeltaTimeSec}s`,
      blind_confirm: `${(baselineSummary.confirm.successRate * 100).toFixed(0)}%→${(finalConf.successRate * 100).toFixed(0)}% SR | SPL ${baselineSummary.confirm.meanSpl.toFixed(3)}→${finalConf.meanSpl.toFixed(3)} | col ${baselineSummary.confirm.collisions}→${finalConf.collisions} | Δt ${record.deltas.confirmDeltaTimeSec}s`,
      saved: outFile,
    },
    null,
    2
  )
);
