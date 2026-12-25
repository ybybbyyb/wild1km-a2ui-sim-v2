import {
  applyPythonScaffoldGuardRules,
  applySymbolicGuardRules,
  classifyRegime,
  observeGuardPredicates,
  type PythonScaffoldConfig,
} from './rsiNavModules';
import type { FieldHarnessBackend, GuardPredicate, GuardRule, RsiNavBackend } from './types';

export interface ExportedPythonPolicy {
  schema: 'agl_symbolic_policy_v1';
  artifact_kind?: 'evolved_policy' | 'synthetic_example';
  is_synthetic_example?: boolean;
  description?: string;
  policy_source: 'python_export';
  version: string;
  arm: string;
  seed: number;
  parent_hash?: string | null;
  effective_depth?: number;
  python_config_fingerprint: string;
  policy_hash: string;
  signature_sha256?: string;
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
  training_record?: Record<string, unknown> | null;
  lineage?: Array<Record<string, unknown>>;
  scaffold_config?: Record<string, unknown>;
}

export interface RealControllerTraceStep {
  case: string;
  submit_idx: number;
  regime: string;
  default_backend: string;
  pre_rule_config: PythonScaffoldConfig;
  obs_snapshot?: Record<string, unknown>;
  active_predicates: string[];
  fired_rules: string[];
  routed_backend: string;
  route_override: string | null;
  post_rule_config: PythonScaffoldConfig;
  sim_steps?: number[][];
  event_code?: string;
  committed?: boolean;
  terminal_status: string;
}

export interface RealControllerParityTrace {
  schema: 'agl_real_controller_trace_v1';
  python_config_fingerprint: string;
  guard_rules: Array<{ predicate: string; action: string }>;
  episodes: Array<{
    case: string;
    seed: number;
    submits: number;
    success: boolean;
    collided: boolean;
    terminal_status: string;
  }>;
  steps: RealControllerTraceStep[];
}

export interface RealControllerParityResult {
  comparisonScope: 'rule_trigger_and_backend_routing_only';
  simStepsCompared: false;
  totalSteps: number;
  episodesChecked: number;
  firedRuleSteps: number;
  routedOverrideSteps: number;
  divergenceCount: number;
  firstDivergence: {
    stepIndex: number;
    caseName: string;
    submitIdx: number;
    field: string;
    pythonValue: unknown;
    tsValue: unknown;
  } | null;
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

const SHA256_K = new Uint32Array([
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
]);

export function sha256Hex(utf8Str: string): string {
  const bytes = new TextEncoder().encode(utf8Str);
  const bitLenHi = Math.floor((bytes.length * 8) / 0x100000000);
  const bitLenLo = (bytes.length * 8) >>> 0;
  const paddedLen = Math.ceil((bytes.length + 9) / 64) * 64;
  const padded = new Uint8Array(paddedLen);
  padded.set(bytes);
  padded[bytes.length] = 0x80;
  const view = new DataView(padded.buffer);
  view.setUint32(paddedLen - 8, bitLenHi, false);
  view.setUint32(paddedLen - 4, bitLenLo, false);

  const h = new Uint32Array([
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
  ]);
  const w = new Uint32Array(64);
  const rotr = (x: number, n: number) => (x >>> n) | (x << (32 - n));

  for (let offset = 0; offset < paddedLen; offset += 64) {
    for (let i = 0; i < 16; i++) w[i] = view.getUint32(offset + i * 4, false);
    for (let i = 16; i < 64; i++) {
      const s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >>> 3);
      const s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >>> 10);
      w[i] = (w[i - 16] + s0 + w[i - 7] + s1) >>> 0;
    }
    let [a, b, c, d, e, f, g, hh] = h;
    for (let i = 0; i < 64; i++) {
      const S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const ch = (e & f) ^ (~e & g);
      const temp1 = (hh + S1 + ch + SHA256_K[i] + w[i]) >>> 0;
      const S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const maj = (a & b) ^ (a & c) ^ (b & c);
      const temp2 = (S0 + maj) >>> 0;
      hh = g;
      g = f;
      f = e;
      e = (d + temp1) >>> 0;
      d = c;
      c = b;
      b = a;
      a = (temp1 + temp2) >>> 0;
    }
    h[0] = (h[0] + a) >>> 0;
    h[1] = (h[1] + b) >>> 0;
    h[2] = (h[2] + c) >>> 0;
    h[3] = (h[3] + d) >>> 0;
    h[4] = (h[4] + e) >>> 0;
    h[5] = (h[5] + f) >>> 0;
    h[6] = (h[6] + g) >>> 0;
    h[7] = (h[7] + hh) >>> 0;
  }

  let out = '';
  for (let i = 0; i < 8; i++) out += h[i].toString(16).padStart(8, '0');
  return out;
}

const SIGNED_POLICY_FIELDS = [
  'schema',
  'artifact_kind',
  'is_synthetic_example',
  'policy_source',
  'version',
  'arm',
  'seed',
  'parent_hash',
  'python_config_fingerprint',
  'policy_hash',
  'units',
  'profile',
  'params',
  'guard_rules',
  'training_record',
  'lineage',
] as const;

export function canonicalizePolicyValue(val: unknown): unknown {
  if (val === null || val === undefined || typeof val === 'boolean' || typeof val === 'string') {
    return val === undefined ? null : val;
  }
  if (typeof val === 'number') {
    if (!Number.isFinite(val)) {
      throw new Error(`Non-finite float in policy package: ${val}`);
    }
    const rInt = Math.round(val);
    if (Math.abs(val - rInt) <= 1e-12) {
      return rInt;
    }
    return Number(val.toFixed(8));
  }
  if (Array.isArray(val)) {
    return val.map((x) => canonicalizePolicyValue(x));
  }
  if (typeof val === 'object') {
    const src = val as Record<string, unknown>;
    const sorted: Record<string, unknown> = {};
    for (const k of Object.keys(src).sort()) {
      sorted[k] = canonicalizePolicyValue(src[k]);
    }
    return sorted;
  }
  return val;
}

export function computePolicySignature(pkg: ExportedPythonPolicy): string {
  const body: Record<string, unknown> = {};
  for (const field of SIGNED_POLICY_FIELDS) {
    body[field] = (pkg as unknown as Record<string, unknown>)[field] ?? null;
  }
  const canonicalJson = JSON.stringify(canonicalizePolicyValue(body));
  return sha256Hex(canonicalJson);
}

export function verifyPolicySignature(pkg: ExportedPythonPolicy): boolean {
  if (!pkg || pkg.schema !== 'agl_symbolic_policy_v1') return false;
  if (
    !pkg.units ||
    pkg.units.distance !== 'm' ||
    pkg.units.speed !== 'm/s' ||
    pkg.units.angle !== 'rad' ||
    pkg.units.slope !== 'deg' ||
    pkg.units.time !== 's' ||
    pkg.units.percentage !== '0..100'
  ) {
    return false;
  }
  if (!pkg.policy_hash || !/^[0-9a-f]{64}$/.test(pkg.policy_hash)) return false;
  if (!pkg.signature_sha256 || !/^[0-9a-f]{64}$/.test(pkg.signature_sha256)) return false;
  return pkg.signature_sha256 === computePolicySignature(pkg);
}

export function validateExportedPolicyContract(
  pkg: ExportedPythonPolicy,
  options?: { allowSyntheticExample?: boolean }
): GuardRule[] {
  const allowSynthetic = options?.allowSyntheticExample ?? false;
  if (pkg.schema !== 'agl_symbolic_policy_v1') {
    throw new Error(`Invalid schema: ${pkg.schema}`);
  }
  if (
    !pkg.units ||
    pkg.units.distance !== 'm' ||
    pkg.units.speed !== 'm/s' ||
    pkg.units.angle !== 'rad' ||
    pkg.units.slope !== 'deg' ||
    pkg.units.time !== 's' ||
    pkg.units.percentage !== '0..100'
  ) {
    throw new Error(`Unit contract mismatch: ${JSON.stringify(pkg.units)}`);
  }
  if (!pkg.policy_hash || !/^[0-9a-f]{64}$/.test(pkg.policy_hash)) {
    throw new Error('Invalid policy_hash');
  }
  if (!pkg.signature_sha256 || !verifyPolicySignature(pkg)) {
    throw new Error('Signature verification failed (SHA-256 mismatch or missing signature_sha256)');
  }
  if (!allowSynthetic) {
    if (pkg.is_synthetic_example || pkg.artifact_kind !== 'evolved_policy') {
      throw new Error('Synthetic reference example cannot be loaded as an evolved policy without allowSyntheticExample');
    }
    if (!pkg.parent_hash || pkg.parent_hash.length < 16) {
      throw new Error('Missing parent_hash on evolved policy');
    }
    if ((pkg.effective_depth ?? 0) < 1) {
      throw new Error('Evolved policy must have effective_depth >= 1');
    }
    if (!Array.isArray(pkg.lineage) || pkg.lineage.length === 0 || !pkg.training_record) {
      throw new Error('Evolved policy missing lineage or training_record provenance');
    }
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

  let activeBackend: Exclude<RsiNavBackend, 'baseline_astar'> = prof.default_backend;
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

  let firedRules: string[] = [];
  if (prof.uses_symbolic_rules) {
    const applied = applySymbolicGuardRules(
      {
        activeBackend,
        statTravEnabled,
        travThreshold,
        effectiveArcMarginM: effArcMargin,
        effectiveSpeedCapMps: effSpeedCap,
        effectiveTurnThresholdRad: effTurnThresh,
        extendedSurveyEnabled,
        bypassReplanEnabled,
      },
      activePredicates,
      pkg.guard_rules,
      { smallRobot: small, robotMaxSpeedMps: obs.robot_max_speed_mps }
    );
    activeBackend = applied.state.activeBackend;
    statTravEnabled = applied.state.statTravEnabled;
    travThreshold = applied.state.travThreshold;
    effArcMargin = applied.state.effectiveArcMarginM;
    effSpeedCap = applied.state.effectiveSpeedCapMps;
    effTurnThresh = applied.state.effectiveTurnThresholdRad;
    extendedSurveyEnabled = applied.state.extendedSurveyEnabled;
    bypassReplanEnabled = applied.state.bypassReplanEnabled;
    firedRules = applied.firedRules;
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

export function compareRealControllerTrace(
  pkg: ExportedPythonPolicy,
  trace: RealControllerParityTrace
): RealControllerParityResult {
  if (trace.schema !== 'agl_real_controller_trace_v1') {
    throw new Error(`Invalid real controller trace schema: ${trace.schema}`);
  }
  let firedRuleSteps = 0;
  let routedOverrideSteps = 0;
  let divergenceCount = 0;
  let firstDivergence: RealControllerParityResult['firstDivergence'] = null;

  const cfgKeys: Array<keyof PythonScaffoldConfig> = [
    'max_cruise_speed_mps',
    'arc_clearance_margin_m',
    'arc_turn_threshold_rad',
    'statistical_traversability_enabled',
    'tau_trav',
    'extended_survey_enabled',
    'bypass_replan_enabled',
  ];

  for (let i = 0; i < trace.steps.length; i++) {
    const py = trace.steps[i];
    const ts = applyPythonScaffoldGuardRules(
      py.pre_rule_config,
      py.active_predicates,
      pkg.guard_rules,
      py.default_backend
    );
    if (ts.firedRules.length > 0) firedRuleSteps++;
    if (ts.routeOverride) routedOverrideSteps++;

    const recordDiff = (field: string, pythonValue: unknown, tsValue: unknown) => {
      divergenceCount++;
      if (!firstDivergence) {
        firstDivergence = {
          stepIndex: i,
          caseName: py.case,
          submitIdx: py.submit_idx,
          field,
          pythonValue,
          tsValue,
        };
      }
    };

    if (JSON.stringify(py.fired_rules) !== JSON.stringify(ts.firedRules)) {
      recordDiff('fired_rules', py.fired_rules, ts.firedRules);
      continue;
    }
    if ((py.route_override ?? null) !== (ts.routeOverride ?? null)) {
      recordDiff('route_override', py.route_override, ts.routeOverride);
      continue;
    }
    if (py.routed_backend !== ts.routedBackend) {
      recordDiff('routed_backend', py.routed_backend, ts.routedBackend);
      continue;
    }
    for (const k of cfgKeys) {
      const pv = py.post_rule_config[k];
      const tv = ts.postRuleConfig[k];
      const same =
        typeof pv === 'number' && typeof tv === 'number'
          ? Math.abs(pv - tv) <= 1e-6
          : pv === tv;
      if (!same) {
        recordDiff(`post_rule_config.${String(k)}`, pv, tv);
        break;
      }
    }
  }

  return {
    comparisonScope: 'rule_trigger_and_backend_routing_only',
    simStepsCompared: false,
    totalSteps: trace.steps.length,
    episodesChecked: trace.episodes.length,
    firedRuleSteps,
    routedOverrideSteps,
    divergenceCount,
    firstDivergence,
  };
}
