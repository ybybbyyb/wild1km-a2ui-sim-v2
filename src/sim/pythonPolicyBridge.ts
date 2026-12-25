import { classifyRegime, observeGuardPredicates } from './rsiNavModules';
import type { FieldHarnessBackend, GuardPredicate, GuardRule } from './types';

export interface ExportedPythonPolicy {
  schema: 'agl_symbolic_policy_v1';
  policy_source: 'python_export';
  version: string;
  arm: string;
  seed: number;
  python_config_fingerprint: string;
  policy_hash: string;
  units: {
    distance: 'm';
    speed: 'm/s';
    angle: 'rad';
    slope: 'deg';
    time: 's';
    percentage: '0..100';
  };
  profile: {
    default_backend: FieldHarnessBackend;
    uses_regime_router: boolean;
    uses_symbolic_rules: boolean;
    max_cruise_speed_mps: number;
    arc_turn_threshold_rad: number;
    arc_clearance_margin_m: number;
    route_open_clearance_m: number;
  };
  params: {
    margin_bonus_m: number;
    review_cadence: number;
    speed_bonus_mps: number;
  };
  guard_rules: Array<{ predicate: GuardPredicate; action: GuardRule['action'] }>;
}

export interface PythonReferenceObs {
  step: number;
  small_3dgs?: boolean;
  robot_max_speed_mps: number;
  max_slope_deg: number;
  mapping_safety_margin_m: number;
  dt_s: number;
  free_radius_m: number;
  async_latency_noise: boolean;
  trav_sigma: number;
  slope_deg: number;
  valid_scan_pct: number;
  consecutive_blocks: number;
  evading_dynamic: boolean;
  held_detour_steps: number;
  simulated_blocked?: boolean;
  expected_terminal_status?: string;
}

export interface PolicyParityStepOutput {
  step: number;
  regime: string;
  active_predicates: string[];
  fired_rules: string[];
  active_backend: string;
  stat_trav_enabled: boolean;
  trav_threshold: number;
  effective_arc_margin_m: number;
  effective_speed_cap_mps: number;
  effective_turn_threshold_rad: number;
  extended_survey_enabled: boolean;
  bypass_replan_enabled: boolean;
  request_bypass_replan: boolean;
  terminal_status: string;
  action_sig: string;
}

export interface ParityDivergence {
  step: number;
  field: string;
  pythonValue: unknown;
  tsValue: unknown;
  pythonActionSig: string;
  tsActionSig: string;
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function round(v: number, digits: number): number {
  const f = Math.pow(10, digits);
  return Math.round((v + Number.EPSILON) * f) / f;
}

export function validateExportedPolicyContract(pkg: ExportedPythonPolicy): GuardRule[] {
  if (pkg.schema !== 'agl_symbolic_policy_v1') {
    throw new Error(`Invalid schema: ${pkg.schema}`);
  }
  if (pkg.units.distance !== 'm' || pkg.units.speed !== 'm/s' || pkg.units.angle !== 'rad') {
    throw new Error(`Unit contract mismatch: ${JSON.stringify(pkg.units)}`);
  }
  if (!pkg.policy_hash || pkg.policy_hash.length < 32) {
    throw new Error('Invalid policy_hash');
  }
  return pkg.guard_rules.map((r) => ({ predicate: r.predicate, action: r.action }));
}

export function evaluateExportedPolicyObs(
  pkg: ExportedPythonPolicy,
  obs: PythonReferenceObs
): PolicyParityStepOutput {
  const prof = pkg.profile;
  const small = Boolean(obs.small_3dgs);
  const openClearanceM = prof.route_open_clearance_m * (small ? 0.6 : 1.4);

  const regime = classifyRegime(
    obs.free_radius_m,
    openClearanceM,
    obs.evading_dynamic,
    obs.held_detour_steps,
    obs.async_latency_noise,
    obs.valid_scan_pct
  );

  const activePredicates = observeGuardPredicates({
    freeRadiusM: obs.free_radius_m,
    openClearanceM,
    asyncLatencyNoise: obs.async_latency_noise,
    travSigma: obs.trav_sigma,
    slopeDeg: obs.slope_deg,
    maxSlopeDeg: obs.max_slope_deg,
    validScanPct: obs.valid_scan_pct,
    consecutiveBlocks: obs.consecutive_blocks,
    evadingDynamic: obs.evading_dynamic,
    heldDetourSteps: obs.held_detour_steps,
  });

  let activeBackend = prof.default_backend;
  let statTravEnabled = false;
  let travThreshold = 0.4;
  let extendedSurveyEnabled = false;
  let bypassReplanEnabled = false;
  let effSpeedCap = clamp(
    Math.min(obs.robot_max_speed_mps, prof.max_cruise_speed_mps + pkg.params.speed_bonus_mps),
    0.55,
    obs.robot_max_speed_mps
  );
  let effArcMargin = clamp(
    (prof.arc_clearance_margin_m + pkg.params.margin_bonus_m * 0.5 + obs.mapping_safety_margin_m * 0.15) *
      (small ? 0.55 : 1.0),
    0.12,
    0.85
  );
  let effTurnThresh = prof.arc_turn_threshold_rad;

  if (prof.uses_regime_router) {
    if (regime === 'regime:open') {
      activeBackend = 'guarded_pursuit';
      effSpeedCap = Math.min(obs.robot_max_speed_mps, effSpeedCap * 1.12);
    } else if (regime === 'regime:tight') {
      activeBackend = 'guarded_arc';
      effArcMargin = Math.max(effArcMargin, small ? 0.2 : 0.34);
      effSpeedCap = Math.min(effSpeedCap, obs.robot_max_speed_mps * 0.82);
    } else if (regime === 'regime:detour') {
      activeBackend = 'guarded_arc';
      effArcMargin = Math.max(effArcMargin, small ? 0.22 : 0.38);
      effSpeedCap = Math.min(effSpeedCap, obs.robot_max_speed_mps * 0.72);
    } else if (regime === 'regime:dropout') {
      activeBackend = 'guarded_arc';
      statTravEnabled = true;
      travThreshold = 0.4;
      effSpeedCap = Math.min(effSpeedCap, obs.robot_max_speed_mps * 0.75);
    }
  }

  const predSet = new Set(activePredicates);
  const firedRules: string[] = [];
  if (prof.uses_symbolic_rules) {
    for (const rule of pkg.guard_rules) {
      if (!predSet.has(rule.predicate)) continue;
      firedRules.push(`${rule.predicate} → ${rule.action}`);
      if (rule.action === 'route:guarded_arc') activeBackend = 'guarded_arc';
      else if (rule.action === 'route:guarded_pursuit') activeBackend = 'guarded_pursuit';
      else if (rule.action === 'stat_trav:0.40') {
        statTravEnabled = true;
        travThreshold = 0.4;
      } else if (rule.action === 'stat_trav:0.55') {
        statTravEnabled = true;
        travThreshold = 0.55;
      } else if (rule.action === 'arc_margin:0.33') {
        effArcMargin = Math.max(effArcMargin, 0.33 * (small ? 0.58 : 1.0));
      } else if (rule.action === 'arc_margin:0.38') {
        effArcMargin = Math.max(effArcMargin, 0.38 * (small ? 0.58 : 1.0));
      } else if (rule.action === 'cruise_speed:1.40') {
        effSpeedCap = Math.min(obs.robot_max_speed_mps, Math.max(effSpeedCap, 1.4));
      } else if (rule.action === 'cruise_speed:1.15') {
        effSpeedCap = Math.min(obs.robot_max_speed_mps, 1.15);
      } else if (rule.action === 'cruise_speed:0.80') {
        effSpeedCap = Math.min(obs.robot_max_speed_mps, 0.8);
      } else if (rule.action === 'arc_turn:1.15') {
        effTurnThresh = 1.15;
      } else if (rule.action === 'extended_survey:on') {
        extendedSurveyEnabled = true;
      } else if (rule.action === 'bypass_replan:on') {
        bypassReplanEnabled = true;
      }
    }
  }

  const requestBypassReplan = Boolean(
    bypassReplanEnabled && (Boolean(obs.simulated_blocked) || obs.consecutive_blocks >= 1)
  );
  const terminalStatus = obs.expected_terminal_status ?? 'running';
  const actionSig =
    `${activeBackend}|cap=${round(effSpeedCap, 4)}|margin=${round(effArcMargin, 4)}` +
    `|turn=${round(effTurnThresh, 4)}|trav=${statTravEnabled ? 1 : 0}:${round(travThreshold, 2)}` +
    `|ext=${extendedSurveyEnabled ? 1 : 0}|replan=${requestBypassReplan ? 1 : 0}`;

  return {
    step: obs.step,
    regime,
    active_predicates: activePredicates,
    fired_rules: firedRules,
    active_backend: activeBackend,
    stat_trav_enabled: statTravEnabled,
    trav_threshold: round(travThreshold, 4),
    effective_arc_margin_m: round(effArcMargin, 6),
    effective_speed_cap_mps: round(effSpeedCap, 6),
    effective_turn_threshold_rad: round(effTurnThresh, 6),
    extended_survey_enabled: extendedSurveyEnabled,
    bypass_replan_enabled: bypassReplanEnabled,
    request_bypass_replan: requestBypassReplan,
    terminal_status: terminalStatus,
    action_sig: actionSig,
  };
}

export function compareParityTrace(
  pkg: ExportedPythonPolicy,
  observations: PythonReferenceObs[],
  expectedSteps: PolicyParityStepOutput[]
): {
  totalSteps: number;
  divergenceCount: number;
  firstDivergence: ParityDivergence | null;
  tsSteps: PolicyParityStepOutput[];
} {
  const tsSteps = observations.map((obs) => evaluateExportedPolicyObs(pkg, obs));
  let divergenceCount = 0;
  let firstDivergence: ParityDivergence | null = null;
  const checkFields: Array<keyof PolicyParityStepOutput> = [
    'regime',
    'active_predicates',
    'fired_rules',
    'active_backend',
    'stat_trav_enabled',
    'trav_threshold',
    'effective_arc_margin_m',
    'effective_speed_cap_mps',
    'effective_turn_threshold_rad',
    'extended_survey_enabled',
    'bypass_replan_enabled',
    'request_bypass_replan',
    'terminal_status',
    'action_sig',
  ];

  const n = Math.max(expectedSteps.length, tsSteps.length);
  for (let i = 0; i < n; i++) {
    const py = expectedSteps[i];
    const ts = tsSteps[i];
    if (!py || !ts) {
      divergenceCount++;
      if (!firstDivergence) {
        firstDivergence = {
          step: i,
          field: 'step_presence',
          pythonValue: Boolean(py),
          tsValue: Boolean(ts),
          pythonActionSig: py?.action_sig ?? '<missing>',
          tsActionSig: ts?.action_sig ?? '<missing>',
        };
      }
      continue;
    }
    let stepMismatchField: string | null = null;
    for (const f of checkFields) {
      const pv = py[f];
      const tv = ts[f];
      const same =
        typeof pv === 'number' && typeof tv === 'number'
          ? Math.abs(pv - tv) <= 1e-6
          : JSON.stringify(pv) === JSON.stringify(tv);
      if (!same) {
        stepMismatchField = String(f);
        break;
      }
    }
    if (stepMismatchField) {
      divergenceCount++;
      if (!firstDivergence) {
        firstDivergence = {
          step: i,
          field: stepMismatchField,
          pythonValue: py[stepMismatchField as keyof PolicyParityStepOutput],
          tsValue: ts[stepMismatchField as keyof PolicyParityStepOutput],
          pythonActionSig: py.action_sig,
          tsActionSig: ts.action_sig,
        };
      }
    }
  }

  return {
    totalSteps: n,
    divergenceCount,
    firstDivergence,
    tsSteps,
  };
}
