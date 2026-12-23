import type {ExportedPythonPolicy} from './pythonPolicyBridge';
import {
  getRobotBodyHeightM,
  getRobotCollisionRadius,
  isObstacleCollidableAt,
  obstacleDistanceXY,
  sweptCollision,
} from './collision';
import { getDefaultMechanismsForModule, RSI_NAV_PROFILES } from './profiles';
import { stationHit } from './station';
import { isTerrainValidCell, sampleTerrainHeight, sampleTerrainSlopeDeg } from './terrainLoader';
import {
  queryTrenchCell,
  queryTrenchPlanHazard,
  TRENCH_STEP_CLIMB_LIMIT_M,
} from './trenchPhysics';
import type {
  DynamicObstacle,
  GuardPredicate,
  GuardRule,
  LocalControllerId,
  MappingProfile,
  ObstacleInstance,
  RobotProfile,
  RsiArcCandidate,
  RsiMechanismFlags,
  RsiNavBackend,
  RsiNavModuleId,
  RsiNavRuntimeState,
  RsiRegime,
  TerrainData,
  UnderlyingModuleConfig,
} from './types';

function wrapAngle(a: number): number {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

export const DEFAULT_SYMBOLIC_GUARD_RULES: GuardRule[] = [
  { predicate: 'tight_clearance', action: 'route:guarded_arc' },
  { predicate: 'noisy_scan', action: 'stat_trav:0.40' },
  { predicate: 'recovery_mode', action: 'arc_margin:0.38' },
  { predicate: 'open_corridor', action: 'cruise_speed:1.40' },
];

export const SYMBOLIC_CANDIDATE_RULES: Array<{
  label: string;
  rule: GuardRule;
  marginDelta: number;
  cadenceDelta: number;
  speedDelta: number;
}> = [
  {
    label: 'DSL 纯规则: recent_blocks → bypass_replan:on (连续受阻重规划)',
    rule: { predicate: 'recent_blocks', action: 'bypass_replan:on' },
    marginDelta: 0,
    cadenceDelta: 0,
    speedDelta: 0,
  },
  {
    label: 'DSL 纯规则: occluded_cue → route:guarded_arc (弱语义保护)',
    rule: { predicate: 'occluded_cue', action: 'route:guarded_arc' },
    marginDelta: 0,
    cadenceDelta: 0,
    speedDelta: 0,
  },
  {
    label: 'DSL 纯规则: contact_loss_seen → stat_trav:0.55 (陡坡/失真统计门控)',
    rule: { predicate: 'contact_loss_seen', action: 'stat_trav:0.55' },
    marginDelta: 0,
    cadenceDelta: 0,
    speedDelta: 0,
  },
  {
    label: 'DSL 纯规则: tight_clearance → extended_survey:on (窄道扩展前瞻)',
    rule: { predicate: 'tight_clearance', action: 'extended_survey:on' },
    marginDelta: 0,
    cadenceDelta: 0,
    speedDelta: 0,
  },
  {
    label: 'DSL 纯规则: blackout_active → cruise_speed:0.80 (盲区降速保护)',
    rule: { predicate: 'blackout_active', action: 'cruise_speed:0.80' },
    marginDelta: 0,
    cadenceDelta: 0,
    speedDelta: 0,
  },
];

export const PARAM_TUNING_CANDIDATES: Array<{
  label: string;
  marginDelta: number;
  cadenceDelta: number;
  speedDelta: number;
}> = [
  {
    label: '参数调优 P1: 净空裕度 +0.06m + 复核频率 +0.14 + 巡航 +0.12m/s',
    marginDelta: 0.06,
    cadenceDelta: 0.14,
    speedDelta: 0.12,
  },
  {
    label: '参数调优 P2: 激进提速 +0.20m/s (净空 -0.10m)',
    marginDelta: -0.1,
    cadenceDelta: -0.12,
    speedDelta: 0.2,
  },
  {
    label: '参数调优 P3: 稳健裕度 +0.05m + 复核频率 +0.20',
    marginDelta: 0.05,
    cadenceDelta: 0.2,
    speedDelta: 0.0,
  },
];

export function createInitialRsiNavState(
  enabled: boolean,
  moduleId: RsiNavModuleId,
  underlyingModules?: UnderlyingModuleConfig
): RsiNavRuntimeState {
  const profile = RSI_NAV_PROFILES[moduleId];
  const defaultMechs = getDefaultMechanismsForModule(moduleId);
  const activeMechanisms: RsiMechanismFlags = underlyingModules
    ? { ...underlyingModules.mechanisms }
    : defaultMechs;
  const controllerId: LocalControllerId = underlyingModules?.controllerId ?? 'auto';
  const activeBackend: RsiNavBackend =
    controllerId === 'baseline_astar' || (!enabled && controllerId === 'auto')
      ? 'baseline_astar'
      : controllerId === 'auto'
        ? profile.defaultBackend
        : controllerId;

  return {
    enabled: controllerId === 'baseline_astar' ? false : enabled || controllerId !== 'auto',
    moduleId,
    activeBackend,
    regime: 'regime:open',
    grantVersion: 0,
    freeRadiusM: 6.0,
    travLowerBound: 1.0,
    travThreshold: 0.4,
    statTravEnabled: activeMechanisms.statTravGate,
    effectiveSpeedCapMps: profile.maxCruiseSpeedMps,
    effectiveArcMarginM: profile.arcClearanceMarginM,
    activePredicates: ['open_corridor'],
    firedRules: [],
    activeGuardRules: activeMechanisms.symbolicRules
      ? DEFAULT_SYMBOLIC_GUARD_RULES.map((r) => ({ ...r }))
      : [],
    cegisCounterexampleCount: 0,
    cegisRepairCount: 0,
    lineageRollbackCount: 0,
    arcPreview: [],
    policySource: underlyingModules?.policySource ?? 'ts_demo_template',
    controllerId,
    activeMechanisms,
    extendedSurveyEnabled: activeMechanisms.extendedSurvey,
    bypassReplanEnabled: activeMechanisms.bypassReplan,
  };
}

interface LocalObstaclePoint {
  lx: number;
  ly: number;
  radius: number;
}

function collectLocalObstacles(
  terrain: TerrainData,
  dynamicObstacles: DynamicObstacle[],
  px: number,
  py: number,
  yaw: number,
  searchRadiusM: number,
  bodyHeightM: number
): { points: LocalObstaclePoint[]; nearbyStatic: ObstacleInstance[]; freeRadiusM: number } {
  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);
  const points: LocalObstaclePoint[] = [];
  const nearbyStatic: ObstacleInstance[] = [];
  let minClearance = searchRadiusM;

  for (const o of terrain.obstacles) {
    if (o.stationPart) continue;
    if (!isObstacleCollidableAt(terrain, o, o.x, o.y, bodyHeightM)) continue;
    const surfDist = obstacleDistanceXY(o, px, py);
    if (surfDist > searchRadiusM) continue;
    nearbyStatic.push(o);
    if (surfDist < minClearance) minClearance = surfDist;
    const dx = o.x - px;
    const dy = o.y - py;
    const lx = cosY * dx + sinY * dy;
    const ly = -sinY * dx + cosY * dy;
    const effRadius = Math.max(0.05, Math.hypot(dx, dy) - surfDist);
    points.push({ lx, ly, radius: effRadius });
  }

  for (const d of dynamicObstacles) {
    if (!d.active) continue;
    const dx = d.x - px;
    const dy = d.y - py;
    const distCenter = Math.hypot(dx, dy);
    if (distCenter - d.radius > searchRadiusM) continue;
    const surfDist = Math.max(0, distCenter - d.radius);
    if (surfDist < minClearance) minClearance = surfDist;
    const lx = cosY * dx + sinY * dy;
    const ly = -sinY * dx + cosY * dy;
    points.push({ lx, ly, radius: d.radius });
  }

  // Probe substation walls along 8 radial rays so freeRadiusM reflects fences/buildings too
  if (terrain.station && terrain.station.length > 0) {
    const probeDist = Math.min(searchRadiusM, 6.0);
    for (let k = 0; k < 8; k++) {
      const ang = yaw + (k * Math.PI) / 4;
      const hit = stationHit(
        terrain.station,
        px,
        py,
        px + Math.cos(ang) * probeDist,
        py + Math.sin(ang) * probeDist,
        0.05
      );
      if (hit) {
        const hitDist = hit.fraction * probeDist;
        if (hitDist < minClearance) minClearance = hitDist;
        const localAng = (k * Math.PI) / 4;
        points.push({
          lx: Math.cos(localAng) * hitDist,
          ly: Math.sin(localAng) * hitDist,
          radius: 0.18,
        });
      }
    }
  }

  return { points, nearbyStatic, freeRadiusM: minClearance };
}

export interface RsiNavStepInput {
  policyProfile?: ExportedPythonPolicy['profile'];
  terrain: TerrainData;
  robot: RobotProfile;
  mapping: MappingProfile;
  moduleId: RsiNavModuleId;
  poseGt: [number, number, number, number];
  targetXY: [number, number];
  dt: number;
  slopeDeg: number;
  validScanPct: number;
  rayHits: Array<[number, number, number, boolean]>;
  dynamicObstacles: DynamicObstacle[];
  asyncLatencyNoise: boolean;
  evadingDynamic: boolean;
  heldDetourSteps: number;
  consecutiveBlocks: number;
  activeMarginBonusM: number;
  activeSpeedBonusMps: number;
  activeGuardRules: GuardRule[];
  prevGrantVersion: number;
  cegisCounterexampleCount: number;
  cegisRepairCount: number;
  lineageRollbackCount: number;
  controllerId?: LocalControllerId;
  mechanisms?: Partial<RsiMechanismFlags>;
  prevV?: number;
  prevW?: number;
}

export interface RsiNavStepResult {
  newYaw: number;
  travelDist: number;
  blocked: boolean;
  gateSlowdown: number;
  nextHeldDetourSteps: number;
  extendedSurveyEnabled: boolean;
  bypassReplanEnabled: boolean;
  requestBypassReplan: boolean;
  activeBackend: Exclude<RsiNavBackend, 'baseline_astar'>;
  chosenV: number;
  chosenW: number;
  state: RsiNavRuntimeState;
}

export function classifyRegime(
  freeRadiusM: number,
  openClearanceM: number,
  evading: boolean,
  heldDetourSteps: number,
  asyncLatencyNoise: boolean,
  validScanPct: number
): RsiRegime {
  if (evading || heldDetourSteps > 0) return 'regime:detour';
  if (asyncLatencyNoise && validScanPct < 99.1) return 'regime:dropout';
  if (freeRadiusM < openClearanceM) return 'regime:tight';
  return 'regime:open';
}

export function observeGuardPredicates(params: {
  freeRadiusM: number;
  openClearanceM: number;
  asyncLatencyNoise: boolean;
  travSigma: number;
  slopeDeg: number;
  maxSlopeDeg: number;
  validScanPct: number;
  consecutiveBlocks: number;
  evadingDynamic: boolean;
  heldDetourSteps: number;
}): GuardPredicate[] {
  const preds: GuardPredicate[] = [];
  if (params.asyncLatencyNoise && params.freeRadiusM < params.openClearanceM * 1.45) {
    preds.push('occluded_cue');
  }
  if (params.freeRadiusM < params.openClearanceM) {
    preds.push('tight_clearance');
  }
  if (params.asyncLatencyNoise || params.travSigma > 0.08) {
    preds.push('noisy_scan');
  }
  if (params.slopeDeg > params.maxSlopeDeg * 0.72 || params.validScanPct < 99.0) {
    preds.push('contact_loss_seen');
  }
  if (params.consecutiveBlocks >= 2) {
    preds.push('recent_blocks');
  }
  if (params.asyncLatencyNoise && params.validScanPct < 98.75) {
    preds.push('blackout_active');
  }
  if (params.evadingDynamic || params.heldDetourSteps > 0) {
    preds.push('recovery_mode');
  }
  if (!params.asyncLatencyNoise && params.freeRadiusM >= params.openClearanceM) {
    preds.push('open_corridor');
  }
  return preds;
}

export interface SymbolicGuardState {
  activeBackend: Exclude<RsiNavBackend, 'baseline_astar'>;
  statTravEnabled: boolean;
  travThreshold: number;
  effectiveArcMarginM: number;
  effectiveSpeedCapMps: number;
  effectiveTurnThresholdRad: number;
  extendedSurveyEnabled: boolean;
  bypassReplanEnabled: boolean;
}

export function applySymbolicGuardRules(
  initial: SymbolicGuardState,
  activePredicates: readonly string[],
  guardRules: readonly GuardRule[],
  opts: { smallRobot: boolean; robotMaxSpeedMps: number }
): { state: SymbolicGuardState; firedRules: string[] } {
  const next: SymbolicGuardState = { ...initial };
  const firedRules: string[] = [];
  if (guardRules.length === 0 || activePredicates.length === 0) {
    return { state: next, firedRules };
  }
  const predSet = new Set(activePredicates);
  const scale = opts.smallRobot ? 0.58 : 1.0;
  for (const rule of guardRules) {
    if (!predSet.has(rule.predicate)) continue;
    firedRules.push(`${rule.predicate} → ${rule.action}`);
    if (rule.action === 'route:guarded_arc') {
      next.activeBackend = 'guarded_arc';
    } else if (rule.action === 'route:guarded_pursuit') {
      next.activeBackend = 'guarded_pursuit';
    } else if (rule.action === 'stat_trav:0.40') {
      next.statTravEnabled = true;
      next.travThreshold = 0.4;
    } else if (rule.action === 'stat_trav:0.55') {
      next.statTravEnabled = true;
      next.travThreshold = 0.55;
    } else if (rule.action === 'arc_margin:0.33') {
      next.effectiveArcMarginM = Math.max(next.effectiveArcMarginM, 0.33 * scale);
    } else if (rule.action === 'arc_margin:0.38') {
      next.effectiveArcMarginM = Math.max(next.effectiveArcMarginM, 0.38 * scale);
    } else if (rule.action === 'cruise_speed:1.40') {
      next.effectiveSpeedCapMps = Math.min(
        opts.robotMaxSpeedMps,
        Math.max(next.effectiveSpeedCapMps, 1.4)
      );
    } else if (rule.action === 'cruise_speed:1.15') {
      next.effectiveSpeedCapMps = Math.min(opts.robotMaxSpeedMps, 1.15);
    } else if (rule.action === 'cruise_speed:0.80') {
      next.effectiveSpeedCapMps = Math.min(opts.robotMaxSpeedMps, 0.8);
    } else if (rule.action === 'arc_turn:1.15') {
      next.effectiveTurnThresholdRad = 1.15;
    } else if (rule.action === 'extended_survey:on') {
      next.extendedSurveyEnabled = true;
    } else if (rule.action === 'bypass_replan:on') {
      next.bypassReplanEnabled = true;
    }
  }
  return { state: next, firedRules };
}

export interface PythonScaffoldConfig {
  max_cruise_speed_mps: number;
  arc_clearance_margin_m: number;
  arc_turn_threshold_rad: number;
  statistical_traversability_enabled: boolean;
  tau_trav: number;
  extended_survey_enabled: boolean;
  bypass_replan_enabled: boolean;
}

export function applyPythonScaffoldGuardRules(
  preRuleConfig: PythonScaffoldConfig,
  activePredicates: readonly string[],
  guardRules: ReadonlyArray<{ predicate: string; action: string }>,
  defaultBackend = 'guarded_pursuit'
): {
  postRuleConfig: PythonScaffoldConfig;
  firedRules: string[];
  routeOverride: 'guarded_arc' | 'guarded_pursuit' | null;
  routedBackend: string;
} {
  const next: PythonScaffoldConfig = { ...preRuleConfig };
  const firedRules: string[] = [];
  let routeOverride: 'guarded_arc' | 'guarded_pursuit' | null = null;
  if (guardRules.length > 0 && activePredicates.length > 0) {
    const predSet = new Set(activePredicates);
    for (const rule of guardRules) {
      if (!predSet.has(rule.predicate)) continue;
      firedRules.push(`${rule.predicate} → ${rule.action}`);
      if (rule.action === 'route:guarded_arc') {
        routeOverride = 'guarded_arc';
      } else if (rule.action === 'route:guarded_pursuit') {
        routeOverride = 'guarded_pursuit';
      } else if (rule.action === 'stat_trav:0.40') {
        next.statistical_traversability_enabled = true;
        next.tau_trav = 0.4;
      } else if (rule.action === 'stat_trav:0.55') {
        next.statistical_traversability_enabled = true;
        next.tau_trav = 0.55;
      } else if (rule.action === 'arc_margin:0.33') {
        next.arc_clearance_margin_m = 0.33;
      } else if (rule.action === 'arc_margin:0.38') {
        next.arc_clearance_margin_m = 0.38;
      } else if (rule.action === 'extended_survey:on') {
        next.extended_survey_enabled = true;
      } else if (rule.action === 'cruise_speed:1.15') {
        next.max_cruise_speed_mps = 1.15;
      } else if (rule.action === 'cruise_speed:1.40') {
        next.max_cruise_speed_mps = 1.4;
      } else if (rule.action === 'cruise_speed:0.80') {
        next.max_cruise_speed_mps = 0.8;
      } else if (rule.action === 'arc_turn:1.15') {
        next.arc_turn_threshold_rad = 1.15;
      } else if (rule.action === 'bypass_replan:on') {
        next.bypass_replan_enabled = true;
      }
    }
  }
  const routedBackend = routeOverride ?? defaultBackend;
  return {
    postRuleConfig: next,
    firedRules,
    routeOverride,
    routedBackend,
  };
}

function evalUnicycleArc(
  v: number,
  w: number,
  horizon: number,
  px: number,
  py: number,
  yaw: number,
  terrain: TerrainData,
  localObs: LocalObstaclePoint[],
  nearbyStatic: ObstacleInstance[],
  dynamicObstacles: DynamicObstacle[],
  marginM: number,
  robotRadius: number,
  bodyHeightM: number,
  maxSlopeDeg: number,
  scaleFactor: number
): { safe: boolean; minClearance: number; endLocal: [number, number]; worldPts: Array<[number, number, number]> } {
  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);
  const worldPts: Array<[number, number, number]> = [
    [px, py, sampleTerrainHeight(terrain, px, py)],
  ];
  let safe = true;
  let minClearance = 8.0 * scaleFactor;
  let prevWx = px;
  let prevWy = py;
  const startTrenchCell = terrain.trenchSupport
    ? queryTrenchCell(terrain.trenchSupport, px, py)
    : null;
  let prevWz =
    startTrenchCell && Number.isFinite(startTrenchCell.topSupportZ)
      ? startTrenchCell.topSupportZ
      : sampleTerrainHeight(terrain, px, py);
  let lx = 0;
  let ly = 0;

  for (let k = 1; k <= 5; k++) {
    const t = (horizon * k) / 5;
    if (Math.abs(w) > 1e-4) {
      lx = (v * Math.sin(w * t)) / w;
      ly = (v * (1 - Math.cos(w * t))) / w;
    } else {
      lx = v * t;
      ly = 0;
    }
    const wx = clamp(px + lx * cosY - ly * sinY, terrain.minX + 0.08, terrain.maxX - 0.08);
    const wy = clamp(py + lx * sinY + ly * cosY, terrain.minY + 0.08, terrain.maxY - 0.08);
    const wz = sampleTerrainHeight(terrain, wx, wy);
    worldPts.push([wx, wy, wz]);

    if (
      sweptCollision(terrain, dynamicObstacles, prevWx, prevWy, wx, wy, robotRadius, {
        dtSec: horizon / 5,
        staticObstacles: nearbyStatic,
        bodyHeightM,
      })
    ) {
      safe = false;
      minClearance = 0;
    }
    const trenchCell = terrain.trenchSupport
      ? queryTrenchCell(terrain.trenchSupport, wx, wy)
      : null;
    if (terrain.trenchSupport && trenchCell !== null) {
      const thz = queryTrenchPlanHazard(terrain.trenchSupport, wx, wy, robotRadius, 0.12, prevWz);
      const stepJump =
        Number.isFinite(trenchCell.topSupportZ) && Number.isFinite(prevWz)
          ? Math.abs(trenchCell.topSupportZ - prevWz)
          : 0;
      if (!thz.safe || stepJump > TRENCH_STEP_CLIMB_LIMIT_M) {
        safe = false;
        minClearance = Math.min(minClearance, 0.02);
      } else if (thz.nearEdge) {
        minClearance = Math.min(minClearance, 0.18);
      }
      if (Number.isFinite(trenchCell.topSupportZ)) {
        prevWz = trenchCell.topSupportZ;
      }
    } else if (
      (terrain.isSmall3dgs || terrain.drive || terrain.miami) &&
      !isTerrainValidCell(terrain, wx, wy)
    ) {
      safe = false;
      minClearance = Math.min(minClearance, 0.05);
    }
    const slope = trenchCell
      ? (Math.acos(clamp(trenchCell.normal[2], -1, 1)) * 180) / Math.PI
      : sampleTerrainSlopeDeg(terrain, wx, wy);
    if (slope > maxSlopeDeg * 1.15) {
      safe = false;
      minClearance = Math.min(minClearance, 0.08);
    }

    for (const o of localObs) {
      const dist = Math.hypot(o.lx - lx, o.ly - ly) - o.radius;
      const adjusted = dist - 0.085 * Math.hypot(o.lx, o.ly);
      if (adjusted < minClearance) minClearance = adjusted;
      if (adjusted < marginM + (v * horizon) / 10) {
        safe = false;
      }
    }

    prevWx = wx;
    prevWy = wy;
  }

  return { safe, minClearance: Math.max(0, minClearance), endLocal: [lx, ly], worldPts };
}

const RECOVERY_OFFSETS_RAD = [0.45, -0.45, 0.9, -0.9, 1.4, -1.4, 2.0, -2.0, 2.7, -2.7];

/**
 * Choose a non-chattering recovery yaw rate when all forward arcs are blocked,
 * probing candidate headings with the same safety evaluator instead of flipping around bearing ≈ 0.
 */
function pickSafeRecoveryYawRate(params: {
  px: number;
  py: number;
  pyaw: number;
  desiredYaw: number;
  bearing: number;
  prevW: number;
  vTop: number;
  scaleFactor: number;
  horizon: number;
  maxTurnRate: number;
  terrain: TerrainData;
  localObs: LocalObstaclePoint[];
  nearbyStatic: ObstacleInstance[];
  dynamicObstacles: DynamicObstacle[];
  marginM: number;
  robotRadius: number;
  bodyHeightM: number;
  maxSlopeDeg: number;
}): number {
  if (!params.terrain.trenchSupport) {
    return (params.bearing >= 0 ? 1 : -1) * Math.min(1.2, params.maxTurnRate);
  }
  const probeV = Math.max(0.12 * params.scaleFactor, Math.min(params.vTop, 0.35 * params.scaleFactor));
  const prevSign = Math.abs(params.prevW) > 0.1 ? Math.sign(params.prevW) : 0;
  let bestScore = -Infinity;
  let bestOffset = 0;

  for (const offset of RECOVERY_OFFSETS_RAD) {
    const candYaw = wrapAngle(params.pyaw + offset);
    const res = evalUnicycleArc(
      probeV,
      0,
      params.horizon,
      params.px,
      params.py,
      candYaw,
      params.terrain,
      params.localObs,
      params.nearbyStatic,
      params.dynamicObstacles,
      params.marginM,
      params.robotRadius,
      params.bodyHeightM,
      params.maxSlopeDeg,
      params.scaleFactor
    );
    if (!res.safe) continue;
    const goalErr = Math.abs(wrapAngle(params.desiredYaw - candYaw));
    const consistencyBonus = prevSign !== 0 && Math.sign(offset) === prevSign ? 0.12 : 0;
    const score = -goalErr + 0.08 * res.minClearance + consistencyBonus;
    if (score > bestScore) {
      bestScore = score;
      bestOffset = offset;
    }
  }

  const turnMag = Math.min(1.2, params.maxTurnRate);
  if (bestOffset !== 0) {
    return clamp(Math.sign(bestOffset) * turnMag, -params.maxTurnRate, params.maxTurnRate);
  }
  const fallbackSign = prevSign !== 0 ? prevSign : params.bearing >= 0 ? 1 : -1;
  return clamp(fallbackSign * turnMag, -params.maxTurnRate, params.maxTurnRate);
}

export function stepRsiUnderlyingNav(input: RsiNavStepInput): RsiNavStepResult {
  const {
    terrain,
    robot,
    mapping,
    moduleId,
    poseGt,
    targetXY,
    dt,
    slopeDeg,
    validScanPct,
    rayHits,
    dynamicObstacles,
    asyncLatencyNoise,
    evadingDynamic,
    heldDetourSteps,
    consecutiveBlocks,
    activeMarginBonusM,
    activeSpeedBonusMps,
    activeGuardRules,
    prevGrantVersion,
    cegisCounterexampleCount,
    cegisRepairCount,
    lineageRollbackCount,
  } = input;

  const limits=input.policyProfile;
  const profile = limits ? {
    defaultBackend: limits.default_backend,
    maxCruiseSpeedMps: limits.max_cruise_speed_mps,
    arcClearanceMarginM: limits.arc_clearance_margin_m,
    arcTurnThresholdRad: limits.arc_turn_threshold_rad,
    routeOpenClearanceM: limits.route_open_clearance_m,
  } : RSI_NAV_PROFILES[moduleId];
  const small = terrain.isSmall3dgs;
  const scaleFactor = small ? 0.55 : 1.0;
  const [px, py, , pyaw] = poseGt;
  const dx = targetXY[0] - px;
  const dy = targetXY[1] - py;
  const distToTarget = Math.hypot(dx, dy);
  const desiredYaw = Math.atan2(dy, dx);
  const bearing = wrapAngle(desiredYaw - pyaw);
  const localTargetX = Math.cos(bearing) * distToTarget;
  const localTargetY = Math.sin(bearing) * distToTarget;

  // 1. Measure online observable local clearance & statistical traversability
  const bodyHeightM = getRobotBodyHeightM(robot.id);
  const searchRadiusM = small ? 3.5 : 8.0;
  const { points: localObs, nearbyStatic, freeRadiusM } = collectLocalObstacles(
    terrain,
    dynamicObstacles,
    px,
    py,
    pyaw,
    searchRadiusM,
    bodyHeightM
  );
  const openClearanceM = profile.routeOpenClearanceM * (small ? 0.6 : 1.4);

  const okRays = rayHits.filter((r) => r[3]).length;
  const travMu = rayHits.length > 0 ? okRays / rayHits.length : 1.0;
  const travSigma =
    Math.sqrt(Math.max(0.0001, travMu * (1 - travMu))) * 0.45 +
    (asyncLatencyNoise ? 0.11 : 0.02);
  const travLowerBound = clamp(travMu - 1.0 * travSigma, 0, 1);

  // 2. Online regime classification & predicate observation
  const regime = classifyRegime(
    freeRadiusM,
    openClearanceM,
    evadingDynamic,
    heldDetourSteps,
    asyncLatencyNoise,
    validScanPct
  );

  const activePredicates = observeGuardPredicates({
    freeRadiusM,
    openClearanceM,
    asyncLatencyNoise,
    travSigma,
    slopeDeg,
    maxSlopeDeg: robot.maxSlopeDeg,
    validScanPct,
    consecutiveBlocks,
    evadingDynamic,
    heldDetourSteps,
  });

  // 3. Resolve effective backend & bounds from module policy (regime router + guard rules)
  const defaultMechs = getDefaultMechanismsForModule(moduleId);
  const activeMechanisms: RsiMechanismFlags = {
    regimeRouter: input.mechanisms?.regimeRouter ?? defaultMechs.regimeRouter,
    cegisRepair: input.mechanisms?.cegisRepair ?? defaultMechs.cegisRepair,
    statTravGate: input.mechanisms?.statTravGate ?? defaultMechs.statTravGate,
    symbolicRules: input.mechanisms?.symbolicRules ?? defaultMechs.symbolicRules,
    extendedSurvey: input.mechanisms?.extendedSurvey ?? defaultMechs.extendedSurvey,
    bypassReplan: input.mechanisms?.bypassReplan ?? defaultMechs.bypassReplan,
  };

  let activeBackend: Exclude<RsiNavBackend, 'baseline_astar'> = profile.defaultBackend;
  let statTravEnabled = activeMechanisms.statTravGate;
  let travThreshold = 0.4;
  let extendedSurveyEnabled = activeMechanisms.extendedSurvey;
  let bypassReplanEnabled = activeMechanisms.bypassReplan;
  let effectiveSpeedCapMps = clamp(
    Math.min(robot.maxSpeedMps, profile.maxCruiseSpeedMps + activeSpeedBonusMps),
    0.55,
    robot.maxSpeedMps
  );
  let effectiveArcMarginM = clamp(
    (profile.arcClearanceMarginM + activeMarginBonusM * 0.5 + mapping.safetyMarginM * 0.15) *
      (small ? 0.55 : 1.0),
    0.12,
    0.85
  );
  let effectiveTurnThresholdRad = profile.arcTurnThresholdRad;
  const firedRules: string[] = [];

  if (activeMechanisms.regimeRouter) {
    if (regime === 'regime:open') {
      activeBackend = 'guarded_pursuit';
      effectiveSpeedCapMps = Math.min(robot.maxSpeedMps, effectiveSpeedCapMps * 1.12);
    } else if (regime === 'regime:tight') {
      activeBackend = 'guarded_arc';
      effectiveArcMarginM = Math.max(effectiveArcMarginM, small ? 0.2 : 0.34);
      effectiveSpeedCapMps = Math.min(effectiveSpeedCapMps, robot.maxSpeedMps * 0.82);
    } else if (regime === 'regime:detour') {
      activeBackend = 'guarded_arc';
      effectiveArcMarginM = Math.max(effectiveArcMarginM, small ? 0.22 : 0.38);
      effectiveSpeedCapMps = Math.min(effectiveSpeedCapMps, robot.maxSpeedMps * 0.72);
    } else if (regime === 'regime:dropout') {
      activeBackend = 'guarded_arc';
      statTravEnabled = true;
      travThreshold = 0.4;
      effectiveSpeedCapMps = Math.min(effectiveSpeedCapMps, robot.maxSpeedMps * 0.75);
    }
  }

  if (activeMechanisms.symbolicRules && activeGuardRules.length > 0) {
    const applied = applySymbolicGuardRules(
      {
        activeBackend,
        statTravEnabled,
        travThreshold,
        effectiveArcMarginM,
        effectiveSpeedCapMps,
        effectiveTurnThresholdRad,
        extendedSurveyEnabled,
        bypassReplanEnabled,
      },
      activePredicates,
      activeGuardRules,
      { smallRobot: small, robotMaxSpeedMps: robot.maxSpeedMps }
    );
    activeBackend = applied.state.activeBackend;
    statTravEnabled = applied.state.statTravEnabled;
    travThreshold = applied.state.travThreshold;
    effectiveArcMarginM = applied.state.effectiveArcMarginM;
    effectiveSpeedCapMps = applied.state.effectiveSpeedCapMps;
    effectiveTurnThresholdRad = applied.state.effectiveTurnThresholdRad;
    extendedSurveyEnabled = applied.state.extendedSurveyEnabled;
    bypassReplanEnabled = applied.state.bypassReplanEnabled;
    firedRules.push(...applied.firedRules);
  }




  const requestedController = input.controllerId ?? 'auto';
  if (
    requestedController === 'guarded_pursuit' ||
    requestedController === 'guarded_arc' ||
    requestedController === 'pure_pursuit' ||
    requestedController === 'dwa' ||
    requestedController === 'mppi'
  ) {
    activeBackend = requestedController;
  }

  let effectiveLocalObs = localObs;
  let effectiveNearbyStatic = nearbyStatic;
  if (extendedSurveyEnabled) {
    const expanded = collectLocalObstacles(
      terrain,
      dynamicObstacles,
      px,
      py,
      pyaw,
      searchRadiusM * 1.45,
      bodyHeightM
    );
    effectiveLocalObs = expanded.points;
    effectiveNearbyStatic = expanded.nearbyStatic;
  }

  const slopeFactor = clamp(1 - (slopeDeg / (robot.maxSlopeDeg * 1.3)) * 0.45, 0.38, 1.0);
  const latencyFactor = asyncLatencyNoise ? 0.88 : 1.0;
  const travFactor = statTravEnabled && travLowerBound < travThreshold ? 0.55 : 1.0;
  const vTop = Math.min(
    effectiveSpeedCapMps * scaleFactor * slopeFactor * latencyFactor * travFactor,
    distToTarget / Math.max(dt, 0.05)
  );
  const maxTurnRate = robot.maxTurnRateRad * (small ? 1.45 : 1.0);
  const baseHorizon = Math.max(0.35, dt + 0.25) * (small ? 0.65 : 1.0);
  const horizon = extendedSurveyEnabled ? baseHorizon * 1.25 : baseHorizon;
  const robotRadius = getRobotCollisionRadius(robot.id, terrain);
  const arcPreview: RsiArcCandidate[] = [];

  let chosenV = 0;
  let chosenW = 0;
  let blocked = false;
  let nextHeldDetourSteps = Math.max(0, heldDetourSteps - 1);

  if (activeBackend === 'guarded_pursuit') {
    // GuardedPursuit: bounded steering + coasting-arc speed tier step-down
    chosenW = clamp(bearing / (dt + 0.15), -maxTurnRate, maxTurnRate);
    const speedTiers = Array.from(
      new Set([
        vTop,
        Math.min(vTop, 1.45 * scaleFactor),
        Math.min(vTop, 1.0 * scaleFactor),
        Math.min(vTop, 0.65 * scaleFactor),
        Math.min(vTop, 0.35 * scaleFactor),
        Math.min(vTop, 0.15 * scaleFactor),
      ])
    ).filter((s) => s > 0.02);

    if (Math.abs(bearing) < 0.85) {
      let picked = false;
      for (const spd of speedTiers) {
        const res = evalUnicycleArc(
          spd,
          chosenW,
          horizon,
          px,
          py,
          pyaw,
          terrain,
          effectiveLocalObs,
          effectiveNearbyStatic,
          dynamicObstacles,
          effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          robot.maxSlopeDeg,
          scaleFactor
        );
        if (res.safe) {
          chosenV = spd;
          picked = true;
          arcPreview.push({ points: res.worldPts, selected: true, safe: true });
          break;
        } else if (arcPreview.length < 2) {
          arcPreview.push({ points: res.worldPts, selected: false, safe: false });
        }
      }
      if (!picked) {
        chosenV = 0;
        blocked = true;
        nextHeldDetourSteps = Math.max(nextHeldDetourSteps, 2);
      }
    } else {
      // Turn in place toward target before advancing
      chosenV = 0;
    }
  } else if (activeBackend === 'pure_pursuit') {
    // Classical PurePursuit: curvature lookahead controller + curvature speed scaling & swept safety check
    if (distToTarget < 1e-4) {
      chosenV = 0;
      chosenW = 0;
    } else if (Math.abs(bearing) > 1.05 && distToTarget > (small ? 0.35 : 0.7)) {
      chosenV = 0;
      chosenW = clamp(bearing / (dt + 0.15), -maxTurnRate, maxTurnRate);
    } else {
      const lookahead =
        clamp(0.65 * vTop + 0.55 * scaleFactor, 0.45 * scaleFactor, 3.2 * scaleFactor) *
        (extendedSurveyEnabled ? 1.25 : 1.0);
      const tScale = Math.min(1, lookahead / Math.max(1e-4, distToTarget));
      const lxL = localTargetX * tScale;
      const lyL = localTargetY * tScale;
      const chordSq = Math.max(0.0625 * scaleFactor * scaleFactor, lxL * lxL + lyL * lyL);
      const kappa = (2 * lyL) / chordSq;
      const vCurv = clamp(vTop / (1 + 0.75 * Math.abs(kappa)), 0.08 * scaleFactor, vTop);
      const speedLadder = Array.from(new Set([vCurv, 0.58 * vCurv, 0.28 * vCurv])).filter(
        (s) => s > 0.02
      );
      let picked = false;
      for (const spd of speedLadder) {
        const wCand = clamp(kappa * spd, -maxTurnRate, maxTurnRate);
        const res = evalUnicycleArc(
          spd,
          wCand,
          horizon,
          px,
          py,
          pyaw,
          terrain,
          effectiveLocalObs,
          effectiveNearbyStatic,
          dynamicObstacles,
          effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          robot.maxSlopeDeg,
          scaleFactor
        );
        if (res.safe) {
          chosenV = spd;
          chosenW = wCand;
          picked = true;
          arcPreview.push({ points: res.worldPts, selected: true, safe: true });
          break;
        } else if (arcPreview.length < 2) {
          arcPreview.push({ points: res.worldPts, selected: false, safe: false });
        }
      }
      if (!picked) {
        chosenV = 0;
        chosenW = pickSafeRecoveryYawRate({
          px,
          py,
          pyaw,
          desiredYaw,
          bearing,
          prevW: input.prevW ?? 0,
          vTop,
          scaleFactor,
          horizon,
          maxTurnRate,
          terrain,
          localObs: effectiveLocalObs,
          nearbyStatic: effectiveNearbyStatic,
          dynamicObstacles,
          marginM: effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          maxSlopeDeg: robot.maxSlopeDeg,
        });
        blocked = true;
        nextHeldDetourSteps = Math.max(nextHeldDetourSteps, 2);
      }
    }
  } else if (activeBackend === 'dwa') {
    // Classical Dynamic Window Approach: velocity/yaw-rate window constrained by accel limits
    if (distToTarget > (small ? 0.4 : 0.85) && Math.abs(bearing) > effectiveTurnThresholdRad) {
      chosenV = 0;
      chosenW = clamp(bearing / (dt + 0.15), -maxTurnRate, maxTurnRate);
    } else {
      const prevV = input.prevV ?? 0;
      const prevW = input.prevW ?? 0;
      const vAccel = 2.4 * scaleFactor;
      const wAccel = 3.2;
      const winDt = Math.max(dt, 0.2);
      const vLo = clamp(prevV - vAccel * winDt, 0.12 * scaleFactor, vTop);
      const vHi = clamp(prevV + vAccel * winDt, 0.25 * scaleFactor, vTop);
      const vMin = Math.min(vLo, vHi);
      const vMax = Math.max(vLo, vHi);
      const vSamples = Array.from(
        new Set([
          vMax,
          vMin + (vMax - vMin) * 0.67,
          vMin + (vMax - vMin) * 0.33,
          vMin,
          Math.min(vTop, 0.35 * scaleFactor),
        ])
      ).filter((s) => s > 0.02);

      const wLo = clamp(prevW - wAccel * winDt, -maxTurnRate, maxTurnRate);
      const wHi = clamp(prevW + wAccel * winDt, -maxTurnRate, maxTurnRate);
      const nW = extendedSurveyEnabled || bypassReplanEnabled ? 9 : 7;
      const wRaw: number[] = [0, clamp(bearing / (dt + 0.15), -maxTurnRate, maxTurnRate)];
      for (let i = 0; i < nW; i++) {
        wRaw.push(wLo + ((wHi - wLo) * i) / Math.max(1, nW - 1));
      }
      const wSamples = Array.from(new Set(wRaw));

      let bestScore = -Infinity;
      let bestChoice: { v: number; w: number; pts: Array<[number, number, number]> } | null = null;
      const perWPreview: Array<{ pts: Array<[number, number, number]>; safe: boolean; score: number }> = [];

      for (const w of wSamples) {
        let bestForW: { pts: Array<[number, number, number]>; safe: boolean; score: number } | null =
          null;
        for (const v of vSamples) {
          const res = evalUnicycleArc(
            v,
            w,
            horizon,
            px,
            py,
            pyaw,
            terrain,
            effectiveLocalObs,
            effectiveNearbyStatic,
            dynamicObstacles,
            effectiveArcMarginM,
            robotRadius,
            bodyHeightM,
            robot.maxSlopeDeg,
            scaleFactor
          );
          const residual = Math.hypot(
            res.endLocal[0] - localTargetX,
            res.endLocal[1] - localTargetY
          );
          const headingErr = Math.abs(wrapAngle(bearing - w * horizon));
          const headingScore = (Math.PI - headingErr) / Math.PI;
          const clearScore = Math.min(res.minClearance, 1.5 * scaleFactor) / (1.5 * scaleFactor);
          const velScore = v / Math.max(0.1, vTop);
          const progPenalty = residual / Math.max(0.5, distToTarget + 0.5);
          const score = 0.55 * headingScore + 0.28 * clearScore + 0.22 * velScore - 0.35 * progPenalty;

          if (!bestForW || (res.safe && !bestForW.safe) || (res.safe === bestForW.safe && score > bestForW.score)) {
            bestForW = { pts: res.worldPts, safe: res.safe, score };
          }
          if (res.safe && score > bestScore) {
            bestScore = score;
            bestChoice = { v, w, pts: res.worldPts };
          }
        }
        if (bestForW) perWPreview.push(bestForW);
      }

      if (bestChoice) {
        chosenV = bestChoice.v;
        chosenW = bestChoice.w;
        for (const cand of perWPreview.slice(0, 9)) {
          arcPreview.push({
            points: cand.pts,
            safe: cand.safe,
            selected: cand.pts === bestChoice.pts,
          });
        }
        if (!arcPreview.some((a) => a.selected)) {
          arcPreview.push({ points: bestChoice.pts, safe: true, selected: true });
        }
      } else {
        chosenV = 0;
        chosenW = pickSafeRecoveryYawRate({
          px,
          py,
          pyaw,
          desiredYaw,
          bearing,
          prevW: input.prevW ?? 0,
          vTop,
          scaleFactor,
          horizon,
          maxTurnRate,
          terrain,
          localObs: effectiveLocalObs,
          nearbyStatic: effectiveNearbyStatic,
          dynamicObstacles,
          marginM: effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          maxSlopeDeg: robot.maxSlopeDeg,
        });
        blocked = true;
        nextHeldDetourSteps = Math.max(nextHeldDetourSteps, 3);
        for (const cand of perWPreview.slice(0, 4)) {
          arcPreview.push({ points: cand.pts, safe: false, selected: false });
        }
      }
    }
  } else if (activeBackend === 'mppi') {
    // Deterministic seeded Model Predictive Path Integral controller
    if (distToTarget > (small ? 0.4 : 0.85) && Math.abs(bearing) > effectiveTurnThresholdRad) {
      chosenV = 0;
      chosenW = clamp(bearing / (dt + 0.15), -maxTurnRate, maxTurnRate);
    } else {
      let mppiSeed =
        (((prevGrantVersion + 1) * 2654435761) ^
          Math.imul(Math.round(px * 100), 1597334677) ^
          Math.imul(Math.round(py * 100), 3812015801)) >>>
        0;
      const nextRand = (): number => {
        mppiSeed = (Math.imul(mppiSeed, 1664525) + 1013904223) >>> 0;
        return mppiSeed / 4294967296;
      };
      const triNoise = (): number => nextRand() + nextRand() - 1;

      const prevV = input.prevV ?? 0;
      const prevW = input.prevW ?? 0;
      const vNom = clamp(
        vTop * (1 - 0.35 * Math.min(1, Math.abs(bearing))),
        0.1 * scaleFactor,
        vTop
      );
      const wNom = clamp(1.6 * bearing, -maxTurnRate, maxTurnRate);
      const K = extendedSurveyEnabled ? 24 : 16;
      const sigmaV = 0.35 * vTop;
      const sigmaW = 0.65 * maxTurnRate;
      const mppiHorizon = horizon * 1.15;
      const clearThreshold = effectiveArcMarginM * 1.6;

      interface MppiSample {
        v: number;
        w: number;
        cost: number;
        safe: boolean;
        pts: Array<[number, number, number]>;
      }
      const samples: MppiSample[] = [];
      for (let k = 0; k < K; k++) {
        const vk =
          k === 0
            ? vNom
            : clamp(vNom + triNoise() * sigmaV, 0.06 * scaleFactor, vTop);
        const wk =
          k === 0
            ? wNom
            : clamp(wNom + triNoise() * sigmaW, -maxTurnRate, maxTurnRate);
        const res = evalUnicycleArc(
          vk,
          wk,
          mppiHorizon,
          px,
          py,
          pyaw,
          terrain,
          effectiveLocalObs,
          effectiveNearbyStatic,
          dynamicObstacles,
          effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          robot.maxSlopeDeg,
          scaleFactor
        );
        const residual = Math.hypot(
          res.endLocal[0] - localTargetX,
          res.endLocal[1] - localTargetY
        );
        const headingErr = Math.abs(wrapAngle(bearing - wk * mppiHorizon));
        const clearancePenalty =
          res.minClearance < clearThreshold ? 2.4 * (clearThreshold - res.minClearance) : 0;
        const cost =
          1.6 * residual +
          0.3 * headingErr +
          clearancePenalty +
          (res.safe ? 0 : 25.0) +
          0.08 * Math.abs(wk - prevW) +
          0.05 * Math.abs(vk - prevV);
        samples.push({ v: vk, w: wk, cost, safe: res.safe, pts: res.worldPts });
      }

      const safeSamples = samples.filter((s) => s.safe);
      if (safeSamples.length > 0) {
        let minSafeJ = Infinity;
        let bestSample = safeSamples[0];
        for (const s of safeSamples) {
          if (s.cost < minSafeJ) {
            minSafeJ = s.cost;
            bestSample = s;
          }
        }
        let wSum = 0;
        let vAcc = 0;
        let wAcc = 0;
        const lambda = 0.65;
        for (const s of safeSamples) {
          const wt = Math.exp(-(s.cost - minSafeJ) / lambda);
          wSum += wt;
          vAcc += wt * s.v;
          wAcc += wt * s.w;
        }
        const vBar = clamp(vAcc / Math.max(1e-6, wSum), 0.06 * scaleFactor, vTop);
        const wBar = clamp(wAcc / Math.max(1e-6, wSum), -maxTurnRate, maxTurnRate);
        const avgRes = evalUnicycleArc(
          vBar,
          wBar,
          mppiHorizon,
          px,
          py,
          pyaw,
          terrain,
          effectiveLocalObs,
          effectiveNearbyStatic,
          dynamicObstacles,
          effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          robot.maxSlopeDeg,
          scaleFactor
        );

        if (avgRes.safe) {
          chosenV = vBar;
          chosenW = wBar;
          for (const s of samples.slice(0, 10)) {
            arcPreview.push({ points: s.pts, safe: s.safe, selected: false });
          }
          arcPreview.push({ points: avgRes.worldPts, safe: true, selected: true });
        } else {
          chosenV = bestSample.v;
          chosenW = bestSample.w;
          for (const s of samples.slice(0, 10)) {
            arcPreview.push({
              points: s.pts,
              safe: s.safe,
              selected: s === bestSample,
            });
          }
          if (!arcPreview.some((a) => a.selected)) {
            arcPreview.push({ points: bestSample.pts, safe: true, selected: true });
          }
        }
      } else {
        chosenV = 0;
        chosenW = pickSafeRecoveryYawRate({
          px,
          py,
          pyaw,
          desiredYaw,
          bearing,
          prevW: input.prevW ?? 0,
          vTop,
          scaleFactor,
          horizon,
          maxTurnRate,
          terrain,
          localObs: effectiveLocalObs,
          nearbyStatic: effectiveNearbyStatic,
          dynamicObstacles,
          marginM: effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          maxSlopeDeg: robot.maxSlopeDeg,
        });
        blocked = true;
        nextHeldDetourSteps = Math.max(nextHeldDetourSteps, 3);
        for (const s of samples.slice(0, 4)) {
          arcPreview.push({ points: s.pts, safe: false, selected: false });
        }
      }
    }
  } else {
    // GuardedArcPursuit: unicycle candidate arc sampler & clearance-scored selector
    const turnThresh = effectiveTurnThresholdRad;
    if (distToTarget > (small ? 0.45 : 0.9) && Math.abs(bearing) > turnThresh) {
      chosenV = 0;
      chosenW = clamp(bearing / (dt + 0.15), -maxTurnRate, maxTurnRate);
    } else {
      const baseAngles = [
        clamp(2 * bearing, -maxTurnRate, maxTurnRate),
        0,
        Math.min(0.8, maxTurnRate),
        -Math.min(0.8, maxTurnRate),
        Math.min(1.5, maxTurnRate),
        -Math.min(1.5, maxTurnRate),
      ];
      if (extendedSurveyEnabled || bypassReplanEnabled) {
        baseAngles.push(
          Math.min(0.4, maxTurnRate),
          -Math.min(0.4, maxTurnRate),
          Math.min(1.15, maxTurnRate),
          -Math.min(1.15, maxTurnRate)
        );
      }
      if (bypassReplanEnabled) {
        baseAngles.push(maxTurnRate, -maxTurnRate);
      }
      const wCandidates = Array.from(new Set(baseAngles));
      const speedCandidates = Array.from(
        new Set([
          vTop,
          Math.min(vTop, 0.85 * scaleFactor),
          Math.min(vTop, 0.35 * scaleFactor),
        ])
      ).filter((s) => s > 0.02);

      let bestScore = -Infinity;
      let bestChoice: { v: number; w: number; pts: Array<[number, number, number]> } | null = null;
      const evaluatedForPreview: Array<{
        pts: Array<[number, number, number]>;
        safe: boolean;
        score: number;
      }> = [];

      for (const w of wCandidates) {
        let bestForW: { pts: Array<[number, number, number]>; safe: boolean; score: number } | null =
          null;
        for (const v of speedCandidates) {
          const res = evalUnicycleArc(
            v,
            w,
            horizon,
            px,
            py,
            pyaw,
            terrain,
            effectiveLocalObs,
            effectiveNearbyStatic,
            dynamicObstacles,
            effectiveArcMarginM,
            robotRadius,
            bodyHeightM,
            robot.maxSlopeDeg,
            scaleFactor
          );
          const residual = Math.hypot(
            res.endLocal[0] - localTargetX,
            res.endLocal[1] - localTargetY
          );
          const headingErr = Math.abs(wrapAngle(bearing - w * horizon));
          const score =
            -residual - 0.16 * headingErr + 0.1 * Math.min(res.minClearance, 1.2) + v * 0.18;

          if (!bestForW || (res.safe && !bestForW.safe) || (res.safe === bestForW.safe && score > bestForW.score)) {
            bestForW = { pts: res.worldPts, safe: res.safe, score };
          }
          if (res.safe && score > bestScore) {
            bestScore = score;
            bestChoice = { v, w, pts: res.worldPts };
          }
        }
        if (bestForW) evaluatedForPreview.push(bestForW);
      }

      if (bestChoice) {
        chosenV = bestChoice.v;
        chosenW = bestChoice.w;
        for (const cand of evaluatedForPreview) {
          arcPreview.push({
            points: cand.pts,
            safe: cand.safe,
            selected: cand.pts === bestChoice.pts,
          });
        }
      } else {
        // Safe in-place turn recovery when all forward arcs are blocked
        chosenV = 0;
        chosenW = pickSafeRecoveryYawRate({
          px,
          py,
          pyaw,
          desiredYaw,
          bearing,
          prevW: input.prevW ?? 0,
          vTop,
          scaleFactor,
          horizon,
          maxTurnRate,
          terrain,
          localObs: effectiveLocalObs,
          nearbyStatic: effectiveNearbyStatic,
          dynamicObstacles,
          marginM: effectiveArcMarginM,
          robotRadius,
          bodyHeightM,
          maxSlopeDeg: robot.maxSlopeDeg,
        });
        blocked = true;
        nextHeldDetourSteps = Math.max(nextHeldDetourSteps, 3);
        for (const cand of evaluatedForPreview.slice(0, 4)) {
          arcPreview.push({ points: cand.pts, safe: false, selected: false });
        }
      }
    }
  }

  if (evadingDynamic) {
    nextHeldDetourSteps = Math.max(nextHeldDetourSteps, 2);
  }

  const newYaw = wrapAngle(pyaw + clamp(chosenW * dt, -maxTurnRate * dt, maxTurnRate * dt));
  const travelDist = Math.min(chosenV * dt, distToTarget);
  const gateSlowdown = vTop > 1e-4 ? clamp(chosenV / vTop, 0.15, 1.0) : 0.25;

  const state: RsiNavRuntimeState = {
    enabled: true,
    moduleId,
    activeBackend,
    regime,
    grantVersion: prevGrantVersion + 1,
    freeRadiusM: Number(freeRadiusM.toFixed(2)),
    travLowerBound: Number(travLowerBound.toFixed(2)),
    travThreshold,
    statTravEnabled,
    effectiveSpeedCapMps: Number(effectiveSpeedCapMps.toFixed(2)),
    effectiveArcMarginM: Number(effectiveArcMarginM.toFixed(2)),
    activePredicates,
    firedRules,
    activeGuardRules,
    cegisCounterexampleCount,
    cegisRepairCount,
    lineageRollbackCount,
    arcPreview,
    controllerId: requestedController,
    activeMechanisms,
    extendedSurveyEnabled,
    bypassReplanEnabled,
  };

  const requestBypassReplan = bypassReplanEnabled && (blocked || consecutiveBlocks >= 1);

  return {
    newYaw,
    travelDist,
    blocked,
    gateSlowdown,
    nextHeldDetourSteps,
    extendedSurveyEnabled,
    bypassReplanEnabled,
    requestBypassReplan,
    activeBackend,
    chosenV,
    chosenW,
    state,
  };
}
