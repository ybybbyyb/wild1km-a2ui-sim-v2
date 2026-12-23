import { locked } from './lockedPaths';
import { siteRoutes } from './kosmoRoutes';
import {
  getRobotBodyHeightM,
  getRobotCollisionRadius,
  isObstacleCollidableAt,
  obstacleDistanceXY,
  sweptCollision,
} from './collision';
import { insideFence, stationHit, yardDistance } from './station';
import { sampleCanopyLightFactor, sampleGroundSurface } from './groundMaterials';
import {
  CONTROLLER_PROFILES,
  createDefaultUnderlyingModules,
  getDefaultMechanismsForModule,
  MAPPING_PROFILES,
  ROBOT_PROFILES,
  RSI_NAV_PROFILES,
  SCENE_PROFILES,
  SLAM_PROFILES,
} from './profiles';
import {
  createInitialRsiNavState,
  DEFAULT_SYMBOLIC_GUARD_RULES,
  PARAM_TUNING_CANDIDATES,
  stepRsiUnderlyingNav,
  SYMBOLIC_CANDIDATE_RULES,
} from './rsiNavModules';
import {
  computeAteRpe,
  EkfOdomLidar2DBackend,
  type SlamMetricsSummary,
  type SlamTrajectoryEntry,
} from './realSlamBackend';
import {
  isTerrainValidCell,
  sampleTerrainHeight,
  sampleTerrainNormal,
  sampleTerrainSlopeDeg,
} from './terrainLoader';
import {
  validateExportedPolicyContract,
  type ExportedPythonPolicy,
} from './pythonPolicyBridge';
import {
  buildTrenchTelemetry,
  createTrenchRigidBodyState,
  evaluateMultiFootSupport,
  queryTrenchCell,
  queryTrenchPlanHazard,
  queryTrenchStepSegmentSafe,
  sampleSupportForElevation,
  stepTrenchRigidBody,
  TRENCH_PHYSICS_ENGINE_ID,
  TRENCH_STEP_CLIMB_LIMIT_M,
  type TrenchRigidBodyState,
} from './trenchPhysics';
import type {
  DynamicObstacle,
  ExportedPolicyMeta,
  GuardRule,
  LlmProposalInput,
  PolicyDiffSummary,
  RobotProfile,
  RsiGenerationRecord,
  RsiNavModuleId,
  SimConfig,
  SimSnapshot,
  TaskRoute,
  TerrainData,
  UnderlyingModuleConfig,
} from './types';

function hashPolicySpec(policy: {
  marginBonusM: number;
  reviewCadence: number;
  speedBonusMps: number;
  guardRules: GuardRule[];
}): string {
  const canon = JSON.stringify({
    marginBonusM: Number(policy.marginBonusM.toFixed(6)),
    reviewCadence: Number(policy.reviewCadence.toFixed(6)),
    speedBonusMps: Number(policy.speedBonusMps.toFixed(6)),
    guardRules: [...policy.guardRules]
      .map((r) => `${r.predicate}:${r.action}`)
      .sort(),
  });
  let h = 0x811c9dc5;
  for (let i = 0; i < canon.length; i++) {
    h ^= canon.charCodeAt(i);
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return `fnv1a_${h.toString(16).padStart(8, '0')}`;
}

function wrapAngle(a: number): number {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

const validMaskHasVoidCache = new WeakMap<Uint8Array, boolean>();

function hasInvalidTerrainCells(terrain: TerrainData): boolean {
  if (!terrain.validCells) return false;
  let cached = validMaskHasVoidCache.get(terrain.validCells);
  if (cached === undefined) {
    cached = false;
    for (let i = 0; i < terrain.validCells.length; i++) {
      if (terrain.validCells[i] === 0) {
        cached = true;
        break;
      }
    }
    validMaskHasVoidCache.set(terrain.validCells, cached);
  }
  return cached;
}

function segmentValidCells(
  terrain: TerrainData,
  x0: number,
  y0: number,
  x1: number,
  y1: number
): boolean {
  if (!terrain.validCells) return true;
  const dist = Math.hypot(x1 - x0, y1 - y0);
  const ds = Math.max(0.08, 0.45 * Math.min(terrain.stepX, terrain.stepY));
  const steps = Math.max(2, Math.ceil(dist / ds));
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    if (!isTerrainValidCell(terrain, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)) {
      return false;
    }
  }
  return true;
}

/**
 * Freeze a fair time & step budget from polyline length, robot speed, turn rate, and scene scale.
 */
export function computeFairRouteBudget(
  route: TaskRoute,
  robot: RobotProfile,
  terrain: TerrainData,
  dtSec: number
): number {
  let pathLenM = 0;
  let totalTurnRad = 0;
  const poly = route.astar_path_xy_m;
  if (poly && poly.length >= 2) {
    let prevAng: number | null = null;
    for (let i = 1; i < poly.length; i++) {
      const dx = poly[i][0] - poly[i - 1][0];
      const dy = poly[i][1] - poly[i - 1][1];
      const seg = Math.hypot(dx, dy);
      pathLenM += seg;
      if (seg > 1e-4) {
        const ang = Math.atan2(dy, dx);
        if (prevAng !== null) {
          totalTurnRad += Math.abs(wrapAngle(ang - prevAng));
        }
        prevAng = ang;
      }
    }
  } else {
    pathLenM = Math.max(
      route.goal_distance_m || 0,
      1.25 * Math.hypot(route.goal_xyz[0] - route.start_xyz[0], route.goal_xyz[1] - route.start_xyz[1])
    );
    totalTurnRad = Math.PI * 0.5;
  }

  const scaleFactor = terrain.isSmall3dgs ? 0.55 : 1.0;
  const vEff = Math.max(0.25, robot.maxSpeedMps * scaleFactor * 0.72);
  const turnRate = Math.max(0.4, robot.maxTurnRateRad * (terrain.isSmall3dgs ? 1.45 : 1.0));
  const bufferSec = terrain.isSmall3dgs ? 6.0 : 12.0;
  const budgetSec = pathLenM / vEff + totalTurnRad / turnRate + bufferSec;
  const stepDt = Math.max(0.02, dtSec);
  return Math.max(route.max_nav_steps || 0, Math.ceil(budgetSec / stepDt), 120);
}

export class RsiSimulationEngine {
  private terrain: TerrainData;
  private config: SimConfig;
  private snapshot: SimSnapshot;
  private waypointIdx = 1;
  private rngState = 1337;
  private gateReviewTimer = 0;
  private slamDriftX = 0;
  private slamDriftY = 0;
  private slamDriftYaw = 0;
  private activeMarginBonusM = 0;
  private activeReviewCadence = 1.0;
  private activeSpeedBonusMps = 0;
  private policyProfile?: ExportedPythonPolicy['profile'];
  private heldDetourSteps = 0;
  private consecutiveBlocks = 0;
  private activeGuardRules: GuardRule[] = [];
  private cegisCounterexampleCount = 0;
  private cegisRepairCount = 0;
  private lineageRollbackCount = 0;
  private pendingCegisRepair = false;
  private policySource: 'ts_demo_template' | 'python_export' = 'ts_demo_template';
  private policyHash = '';
  private exportedPolicyMeta: ExportedPolicyMeta | undefined = undefined;
  private realSlamBackend: EkfOdomLidar2DBackend | null = null;
  private blackoutWindow: [number, number] | null = null;
  private lastReplanStep = -10;
  private lastChosenV = 0;
  private lastChosenW = 0;
  private lastNavActionSig = '';
  private stepActionTrace: Array<{
    step: number;
    activePredicates: string[];
    firedRules: string[];
    actionSig: string;
    v: number;
    w: number;
  }> = [];
  private readonly recordStepTrace: boolean;
  private readonly headlessRollout: boolean;
  private trenchBody: TrenchRigidBodyState | null = null;
  private trenchEdgeHoldSteps = 0;
  private customStartPose: [number, number, number] | null = null;
  private cachedBaseEvalKey = '';
  private policyVersions = new Map<
    number,
    {
      versionLabel: string;
      marginBonusM: number;
      reviewCadence: number;
      speedBonusMps: number;
      guardRules: GuardRule[];
      policyHash: string;
    }
  >();
  private cachedBaseEval: {
    dev: {
      meanSpl: number;
      successRate: number;
      collisions: number;
      contactEvents: number;
      meanSimTimeSec: number;
      totalSteps: number;
      routesEvaluated: number;
      ruleFireCounts: Record<string, number>;
    };
    protection: {
      meanSpl: number;
      successRate: number;
      collisions: number;
      contactEvents: number;
      meanSimTimeSec: number;
      totalSteps: number;
      routesEvaluated: number;
      ruleFireCounts: Record<string, number>;
    };
  } | null = null;

  private getRsiNavEnabled(): boolean {
    return Boolean(this.config.rsiNavEnabled);
  }

  private getRsiNavModuleId(): RsiNavModuleId {
    return this.config.rsiNavModuleId ?? 'regime_cegis_54d';
  }

  public getEffectiveUnderlyingModules(): UnderlyingModuleConfig {
    const u = this.config.underlyingModules;
    if (u) {
      return {
        controllerId: u.controllerId,
        policySource: u.policySource,
        mechanisms: { ...u.mechanisms },
        isaac45RefEnabled: u.isaac45RefEnabled,
      };
    }
    return createDefaultUnderlyingModules(this.getRsiNavModuleId(), this.policySource);
  }

  private invalidateRolloutCache(): void {
    this.cachedBaseEvalKey = '';
    this.cachedBaseEval = null;
  }

  public applyPolicyParams(params: {
    profile?: ExportedPythonPolicy['profile'];
    marginBonusM: number;
    reviewCadence: number;
    speedBonusMps: number;
    guardRules: GuardRule[];
    policySource?: 'ts_demo_template' | 'python_export';
    policyHash?: string;
    exportedPolicyMeta?: ExportedPolicyMeta;
  }): void {
    this.policyProfile = params.profile ? {...params.profile} : undefined;
    this.activeMarginBonusM = params.marginBonusM;
    this.activeReviewCadence = params.reviewCadence;
    this.activeSpeedBonusMps = params.speedBonusMps;
    this.activeGuardRules = params.guardRules.map((r) => ({ ...r }));
    this.policySource = params.policySource ?? 'ts_demo_template';
    this.policyHash = params.policyHash ?? hashPolicySpec(params);
    this.exportedPolicyMeta = params.exportedPolicyMeta;
    this.invalidateRolloutCache();
    this.resetSimulation();
  }

  public loadExportedPythonPolicy(
    pkg: ExportedPythonPolicy,
    options?: { allowSyntheticExample?: boolean }
  ): void {
    const validatedRules = validateExportedPolicyContract(pkg, options);
    const p=pkg.profile;
    if(!p || !['guarded_pursuit','guarded_arc'].includes(p.default_backend) ||
      ![p.arc_turn_threshold_rad,p.arc_clearance_margin_m,p.route_open_clearance_m,p.max_cruise_speed_mps]
        .every(v=>Number.isFinite(v)&&v>0) || p.arc_turn_threshold_rad>Math.PI) {
      throw new Error('Invalid Python controller profile');
    }
    const prevMods = this.getEffectiveUnderlyingModules();
    this.config.rsiNavEnabled = true;
    this.config.rsiNavModuleId = 'symbolic_guard_56';
    this.config.underlyingModules = {
      controllerId: prevMods.controllerId === 'baseline_astar' ? 'auto' : prevMods.controllerId,
      policySource: 'python_export',
      mechanisms: {
        ...prevMods.mechanisms,
        regimeRouter: pkg.profile?.uses_regime_router ?? true,
        symbolicRules: pkg.profile?.uses_symbolic_rules ?? true,
      },
      isaac45RefEnabled: prevMods.isaac45RefEnabled,
    };
    const overall = (pkg.training_record?.overall ?? undefined) as
      | { sr?: number; collisions_total?: number }
      | undefined;
    const isSynth = Boolean(pkg.is_synthetic_example || pkg.artifact_kind === 'synthetic_example');
    const meta: ExportedPolicyMeta = {
      artifactKind: isSynth ? 'synthetic_example' : 'evolved_policy',
      isSyntheticExample: isSynth,
      version: pkg.version,
      arm: pkg.arm,
      seed: pkg.seed,
      parentHash: pkg.parent_hash ?? null,
      policyHash: pkg.policy_hash,
      signatureSha256: pkg.signature_sha256 ?? '',
      signatureVerified: true,
      effectiveDepth: Number(pkg.effective_depth ?? 0),
      promotions:
        typeof pkg.training_record?.promotions === 'number'
          ? pkg.training_record.promotions
          : undefined,
      overallSr: typeof overall?.sr === 'number' ? overall.sr : undefined,
      collisionsTotal:
        typeof overall?.collisions_total === 'number' ? overall.collisions_total : undefined,
      simCalls:
        typeof pkg.training_record?.sim_calls === 'number'
          ? pkg.training_record.sim_calls
          : undefined,
    };
    this.applyPolicyParams({
      profile: pkg.profile,
      marginBonusM: pkg.params.margin_bonus_m,
      reviewCadence: pkg.params.review_cadence,
      speedBonusMps: pkg.params.speed_bonus_mps,
      guardRules: validatedRules,
      policySource: 'python_export',
      policyHash: pkg.policy_hash,
      exportedPolicyMeta: meta,
    });
    this.snapshot.activePolicyVersion = isSynth
      ? `${pkg.version} [示例·${pkg.policy_hash.slice(0, 8)}]`
      : `${pkg.version} [摘要已核验·${pkg.policy_hash.slice(0, 8)}]`;
    this.snapshot.statusMessage = isSynth
      ? `已加载 Python 示例策略 ${pkg.version} (${validatedRules.length} 条规则 · 仅作schema示例)`
      : `已加载 Python 导出演化策略 ${pkg.version} (${validatedRules.length} 条规则 · depth ${meta.effectiveDepth} · SHA-256 摘要已核验)`;
  }

  public resetToTsTemplatePolicy(): void {
    const mods = this.getEffectiveUnderlyingModules();
    const nextRules = mods.mechanisms.symbolicRules
      ? DEFAULT_SYMBOLIC_GUARD_RULES.map((r) => ({ ...r }))
      : [];
    mods.policySource = 'ts_demo_template';
    if (this.config.underlyingModules) {
      this.config.underlyingModules = mods;
    }
    this.applyPolicyParams({
      marginBonusM: 0,
      reviewCadence: 1.0,
      speedBonusMps: 0,
      guardRules: nextRules,
      policySource: 'ts_demo_template',
      exportedPolicyMeta: undefined,
    });
    this.snapshot.activePolicyVersion = 'v0 (TS demo baseline)';
    this.snapshot.statusMessage = '已切换至 TS 演示模板策略 (非 Python 演化)';
  }

  public getCurrentPolicyParams(): {
    marginBonusM: number;
    reviewCadence: number;
    speedBonusMps: number;
    guardRules: GuardRule[];
    policySource: 'ts_demo_template' | 'python_export';
    policyHash: string;
  } {
    const rules = this.activeGuardRules.map((r) => ({ ...r }));
    return {
      marginBonusM: this.activeMarginBonusM,
      reviewCadence: this.activeReviewCadence,
      speedBonusMps: this.activeSpeedBonusMps,
      guardRules: rules,
      policySource: this.policySource,
      policyHash:
        this.policyHash ||
        hashPolicySpec({
          marginBonusM: this.activeMarginBonusM,
          reviewCadence: this.activeReviewCadence,
          speedBonusMps: this.activeSpeedBonusMps,
          guardRules: rules,
        }),
    };
  }

  public evaluatePolicyOnSplit(
    splitKey: 'dev' | 'protection' | 'confirm',
    policy: {
      marginBonusM: number;
      reviewCadence: number;
      speedBonusMps: number;
      guardRules: GuardRule[];
      policySource?: 'ts_demo_template' | 'python_export';
      policyHash?: string;
    },
    collectTrace = false
  ) {
    const routes = this.terrain.tasks.splits[splitKey] || [];
    return this.evaluateSplitByRollout(routes, policy, collectTrace);
  }

  public applyVerifiedCampaignPolicy(opts: {
    campaignId: string;
    versionLabel: string;
    moduleId: RsiNavModuleId;
    marginBonusM: number;
    reviewCadence: number;
    speedBonusMps: number;
    guardRules: GuardRule[];
    policyHash: string;
  }): void {
    const prevMods = this.getEffectiveUnderlyingModules();
    this.config.rsiNavEnabled = true;
    this.config.rsiNavModuleId = opts.moduleId;
    this.config.underlyingModules = {
      controllerId: 'auto',
      policySource: 'ts_demo_template',
      mechanisms: getDefaultMechanismsForModule(opts.moduleId),
      isaac45RefEnabled: prevMods.isaac45RefEnabled,
    };
    this.applyPolicyParams({
      marginBonusM: opts.marginBonusM,
      reviewCadence: opts.reviewCadence,
      speedBonusMps: opts.speedBonusMps,
      guardRules: opts.guardRules,
      policySource: 'ts_demo_template',
      policyHash: opts.policyHash,
    });
    this.snapshot.activePolicyVersion = `${opts.versionLabel} [${opts.policyHash.slice(0, 8)}]`;
    this.snapshot.statusMessage = `已加载验证优化策略 ${opts.campaignId} · ${opts.versionLabel} (裕度 ${opts.marginBonusM >= 0 ? '+' : ''}${opts.marginBonusM.toFixed(2)}m · 提速 ${opts.speedBonusMps >= 0 ? '+' : ''}${opts.speedBonusMps.toFixed(2)}m/s · ${opts.guardRules.length} 规则)`;
  }

  private syncRsiNavIdleState(): void {
    const effectiveMods = this.getEffectiveUnderlyingModules();
    const enabled = this.getRsiNavEnabled() && effectiveMods.controllerId !== 'baseline_astar';
    const moduleId = this.getRsiNavModuleId();
    const base = createInitialRsiNavState(enabled, moduleId, effectiveMods);
    if(this.policyProfile){
      base.effectiveSpeedCapMps=this.policyProfile.max_cruise_speed_mps;
      base.effectiveArcMarginM=this.policyProfile.arc_clearance_margin_m;
    }
    const activeRules = effectiveMods.mechanisms.symbolicRules
      ? this.activeGuardRules.map((r) => ({ ...r }))
      : [];
    const currentHash =
      this.policyHash ||
      hashPolicySpec({
        marginBonusM: this.activeMarginBonusM,
        reviewCadence: this.activeReviewCadence,
        speedBonusMps: this.activeSpeedBonusMps,
        guardRules: activeRules,
      });
    this.snapshot.rsiNavState = {
      ...base,
      enabled,
      activeBackend: !enabled
        ? 'baseline_astar'
        : effectiveMods.controllerId === 'auto'
          ? this.policyProfile?.default_backend ?? RSI_NAV_PROFILES[moduleId].defaultBackend
          : effectiveMods.controllerId,
      activeGuardRules: activeRules,
      cegisCounterexampleCount: this.cegisCounterexampleCount,
      cegisRepairCount: this.cegisRepairCount,
      lineageRollbackCount: this.lineageRollbackCount,
      policySource: this.policySource,
      policyHash: currentHash,
      exportedPolicyMeta: this.exportedPolicyMeta,
      ruleFireCounts: {},
    };
  }

  constructor(
    terrain: TerrainData,
    initialConfig: SimConfig,
    opts?: { headlessRollout?: boolean; recordStepTrace?: boolean }
  ) {
    this.terrain = terrain;
    this.config = {
      ...initialConfig,
      underlyingModules: initialConfig.underlyingModules
        ? {
            ...initialConfig.underlyingModules,
            mechanisms: { ...initialConfig.underlyingModules.mechanisms },
          }
        : undefined,
    };
    this.headlessRollout = Boolean(opts?.headlessRollout);
    this.recordStepTrace = Boolean(opts?.recordStepTrace);
    if (this.getEffectiveUnderlyingModules().mechanisms.symbolicRules) {
      this.activeGuardRules = DEFAULT_SYMBOLIC_GUARD_RULES.map((r) => ({ ...r }));
    }
    this.policyHash = hashPolicySpec({
      marginBonusM: this.activeMarginBonusM,
      reviewCadence: this.activeReviewCadence,
      speedBonusMps: this.activeSpeedBonusMps,
      guardRules: this.activeGuardRules,
    });
    this.policyVersions.clear();
    this.policyVersions.set(0, {
      versionLabel: 'v0 (baseline)',
      marginBonusM: this.activeMarginBonusM,
      reviewCadence: this.activeReviewCadence,
      speedBonusMps: this.activeSpeedBonusMps,
      guardRules: this.activeGuardRules.map((r) => ({ ...r })),
      policyHash: this.policyHash,
    });
    const ledger: RsiGenerationRecord[] = [
      {
        generation: 0,
        timestamp: new Date().toLocaleTimeString('zh-CN', { hour12: false }),
        candidateLabel: 'v0 基线策略 (安全门控冻结)',
        devDeltaSpl: 0,
        protectionDeltaSpl: 0,
        devCollisions: 1,
        protectionCollisions: 1,
        baselineDevCollisions: 1,
        baselineProtectionCollisions: 1,
        status: 'BASELINE',
        reason: '初始冻结基线 · Dev/Protection 双集零退化门就绪',
      },
    ];
    this.snapshot = {
      status: 'ready',
      outcome: 'ready',
      stepCount: 0,
      simTimeSec: 0,
      poseGt: [0, 0, 0, 0],
      poseSlam: [0, 0, 0, 0],
      velocityMps: 0,
      currentSlopeDeg: 0,
      groundClearanceM: ROBOT_PROFILES[initialConfig.robotId].nominalClearanceM,
      ateM: 0,
      rpeM: 0,
      spl: 0,
      pathLengthM: 0,
      optimalDistanceM: 20,
      remainingDistM: 20,
      validScanPct: 100,
      reviewCount: 0,
      gateBlockCount: 0,
      collisionCount: 0,
      contactEventCount: 0,
      contactDurationSec: 0,
      maxPenetrationM: 0,
      inContact: false,
      slamTelemetryMode: SLAM_PROFILES[initialConfig.slamId].mode,
      memoryWrittenCount: 0,
      memoryRevokedCount: 0,
      memoryProtectedCount: 0,
      activeRoute: null,
      gtPath: [],
      slamPath: [],
      plannedPath: [],
      rayHits: [],
      anchors: [],
      dynamicObstacles: [],
      telemetryHistory: [],
      rsiLedger: ledger,
      activePolicyVersion: 'v0 (baseline)',
      statusMessage: '已加载 Highlands 1×1km 实景高程与 24 条标准任务，可随时切换平台并启动仿真',
      rsiNavState: createInitialRsiNavState(
        Boolean(initialConfig.rsiNavEnabled),
        initialConfig.rsiNavModuleId ?? 'regime_cegis_54d',
        this.config.underlyingModules
      ),
    };
    this.syncRsiNavIdleState();
    this.resetSimulation();
  }

  private rand(): number {
    this.rngState = (this.rngState * 1664525 + 1013904223) >>> 0;
    return this.rngState / 4294967296;
  }

  private randSigned(): number {
    return this.rand() * 2 - 1;
  }

  public getAllRoutes(): TaskRoute[] {
    const { dev, protection, confirm } = this.terrain.tasks.splits;
    return [...dev, ...protection, ...confirm];
  }

  public getConfig(): SimConfig {
    return {
      ...this.config,
      underlyingModules: this.config.underlyingModules
        ? {
            ...this.config.underlyingModules,
            mechanisms: { ...this.config.underlyingModules.mechanisms },
          }
        : undefined,
    };
  }

  public getSnapshot(): SimSnapshot {
    return this.snapshot;
  }

  public setCustomStartPose(pose: [number, number, number] | null): void {
    this.customStartPose = pose ? [pose[0], pose[1], pose[2]] : null;
    this.resetSimulation();
  }

  public switchTerrain(newTerrain: TerrainData): void {
    this.terrain = newTerrain;
    this.trenchBody = null;
    this.customStartPose = null;
    this.config.forcedDrive = null;
    this.policyProfile=undefined;
    this.exportedPolicyMeta=undefined;
    this.policySource='ts_demo_template';
    if(this.config.underlyingModules)this.config.underlyingModules.policySource=this.policySource;
    this.policyHash='';
    const firstRoute = newTerrain.tasks.splits.dev[0] || this.getAllRoutes()[0];
    this.config.sceneId = newTerrain.sceneId;
    this.config.customGoal = null;
    this.config.trenchPhysicsEnabled = Boolean(newTerrain.trenchSupport);
    if (firstRoute) {
      this.config.routeId = firstRoute.route_id;
    }
    this.activeMarginBonusM = 0;
    this.activeReviewCadence = 1.0;
    this.activeSpeedBonusMps = 0;
    this.heldDetourSteps = 0;
    this.consecutiveBlocks = 0;
    this.trenchEdgeHoldSteps = 0;
    this.lastReplanStep = -10;
    this.lastChosenV = 0;
    this.lastChosenW = 0;
    this.lastNavActionSig = '';
    this.stepActionTrace = [];
    this.realSlamBackend = null;
    this.cegisCounterexampleCount = 0;
    this.cegisRepairCount = 0;
    this.lineageRollbackCount = 0;
    this.pendingCegisRepair = false;
    this.activeGuardRules = this.getEffectiveUnderlyingModules().mechanisms.symbolicRules
      ? DEFAULT_SYMBOLIC_GUARD_RULES.map((r) => ({ ...r }))
      : [];
    this.invalidateRolloutCache();
    this.policyHash = hashPolicySpec({
      marginBonusM: this.activeMarginBonusM,
      reviewCadence: this.activeReviewCadence,
      speedBonusMps: this.activeSpeedBonusMps,
      guardRules: this.activeGuardRules,
    });
    this.policyVersions.clear();
    this.policyVersions.set(0, {
      versionLabel: 'v0 (baseline)',
      marginBonusM: this.activeMarginBonusM,
      reviewCadence: this.activeReviewCadence,
      speedBonusMps: this.activeSpeedBonusMps,
      guardRules: this.activeGuardRules.map((r) => ({ ...r })),
      policyHash: this.policyHash,
    });
    this.snapshot.activePolicyVersion = 'v0 (baseline)';
    const sceneShortName = SCENE_PROFILES[newTerrain.sceneId]?.shortName ?? newTerrain.sceneId;
    this.snapshot.rsiLedger = [
      {
        generation: 0,
        timestamp: new Date().toLocaleTimeString('zh-CN', { hour12: false }),
        candidateLabel: `v0 基线策略 (${sceneShortName})`,
        devDeltaSpl: 0,
        protectionDeltaSpl: 0,
        devCollisions: 1,
        protectionCollisions: 1,
        baselineDevCollisions: 1,
        baselineProtectionCollisions: 1,
        status: 'BASELINE',
        reason: `${sceneShortName} · Dev (${newTerrain.tasks.splits.dev.length}) / Protection (${newTerrain.tasks.splits.protection.length}) 双集零退化门就绪`,
      },
    ];
    this.resetSimulation();
  }

  public updateConfig(patch: Partial<SimConfig>): void {
    const routeChanged = patch.routeId !== undefined && patch.routeId !== this.config.routeId;
    const customGoalChanged =
      patch.customGoal !== undefined &&
      (patch.customGoal?.[0] !== this.config.customGoal?.[0] ||
        patch.customGoal?.[1] !== this.config.customGoal?.[1]);
    const forcedChanged =
      patch.forcedDrive !== undefined &&
      (Boolean(patch.forcedDrive) !== Boolean(this.config.forcedDrive) ||
        patch.forcedDrive?.vMps !== this.config.forcedDrive?.vMps ||
        patch.forcedDrive?.wRadps !== this.config.forcedDrive?.wRadps ||
        patch.forcedDrive?.bypassEdgeGuard !== this.config.forcedDrive?.bypassEdgeGuard);
    const trenchChanged =
      (patch.trenchPhysicsEnabled !== undefined &&
        patch.trenchPhysicsEnabled !== this.config.trenchPhysicsEnabled) ||
      forcedChanged;
    const dynChanged =
      patch.dynamicObstacles !== undefined &&
      patch.dynamicObstacles !== this.config.dynamicObstacles;
    const robotChanged = patch.robotId !== undefined && patch.robotId !== this.config.robotId;
    const rsiEnabledChanged =
      patch.rsiNavEnabled !== undefined && patch.rsiNavEnabled !== this.config.rsiNavEnabled;
    const rsiModuleChanged =
      patch.rsiNavModuleId !== undefined && patch.rsiNavModuleId !== this.config.rsiNavModuleId;
    const underlyingChanged = patch.underlyingModules !== undefined;

    this.config = {
      ...this.config,
      ...patch,
      underlyingModules: patch.underlyingModules
        ? {
            controllerId: patch.underlyingModules.controllerId,
            policySource: patch.underlyingModules.policySource,
            mechanisms: { ...patch.underlyingModules.mechanisms },
            isaac45RefEnabled: patch.underlyingModules.isaac45RefEnabled,
          }
        : this.config.underlyingModules,
    };

    if (rsiModuleChanged && !underlyingChanged && this.config.underlyingModules) {
      this.config.underlyingModules = {
        ...this.config.underlyingModules,
        controllerId: 'auto',
        mechanisms: getDefaultMechanismsForModule(this.getRsiNavModuleId()),
      };
    }

    if (underlyingChanged && patch.rsiNavEnabled === undefined && this.config.underlyingModules) {
      if (this.config.underlyingModules.controllerId === 'baseline_astar') {
        this.config.rsiNavEnabled = false;
      } else if (this.config.underlyingModules.controllerId !== 'auto') {
        this.config.rsiNavEnabled = true;
      }
    }

    if (
      patch.robotId !== undefined ||
      patch.slamId !== undefined ||
      patch.mappingId !== undefined ||
      patch.asyncLatencyNoise !== undefined ||
      patch.dynamicObstacles !== undefined ||
      rsiEnabledChanged ||
      rsiModuleChanged ||
      underlyingChanged
    ) {
      this.invalidateRolloutCache();
    }

    if (rsiEnabledChanged || rsiModuleChanged || underlyingChanged) {
      this.heldDetourSteps = 0;
      this.consecutiveBlocks = 0;
      this.pendingCegisRepair = false;
      this.lastChosenV = 0;
      this.lastChosenW = 0;
      if (
        this.getEffectiveUnderlyingModules().mechanisms.symbolicRules &&
        this.activeGuardRules.length === 0
      ) {
        this.activeGuardRules = DEFAULT_SYMBOLIC_GUARD_RULES.map((r) => ({ ...r }));
      }
      this.syncRsiNavIdleState();
    }

    if (routeChanged || customGoalChanged || trenchChanged) {
      this.resetSimulation();
      return;
    }

    if (robotChanged) {
      this.snapshot.groundClearanceM = ROBOT_PROFILES[this.config.robotId].nominalClearanceM;
    }
    if (patch.slamId !== undefined) {
      this.snapshot.slamTelemetryMode = SLAM_PROFILES[this.config.slamId].mode;
    }

    if (dynChanged) {
      if (this.config.dynamicObstacles) {
        this.spawnDynamicObstacles();
      } else {
        this.snapshot.dynamicObstacles = [];
        // Trigger revocation if mapping supports it
        if (MAPPING_PROFILES[this.config.mappingId].supportsMemoryRevoke) {
          for (const a of this.snapshot.anchors) {
            if (a.status !== 'revoked') {
              a.status = 'revoked';
              this.snapshot.memoryRevokedCount++;
            }
          }
        }
      }
    }

    // Recompute planned path when mapping or robot changes
    if (patch.mappingId !== undefined || patch.robotId !== undefined) {
      const start: [number, number] = [this.snapshot.poseGt[0], this.snapshot.poseGt[1]];
      const goal = this.getGoalXY();
      this.snapshot.plannedPath = this.planSlopeAwarePath(start, goal);
      this.checkStationRoute();
      this.waypointIdx = 1;
    }

    if (
      patch.robotId !== undefined ||
      patch.slamId !== undefined ||
      patch.mappingId !== undefined ||
      rsiEnabledChanged ||
      rsiModuleChanged ||
      underlyingChanged
    ) {
      const effectiveMods = this.getEffectiveUnderlyingModules();
      const ctrlLabel =
        effectiveMods.controllerId === 'auto'
          ? RSI_NAV_PROFILES[this.getRsiNavModuleId()].shortName
          : CONTROLLER_PROFILES[effectiveMods.controllerId].shortName;
      const navLabel =
        this.getRsiNavEnabled() && effectiveMods.controllerId !== 'baseline_astar'
          ? `RSI 底层 [${ctrlLabel}]`
          : '基线 A* 导航';
      if (this.snapshot.status === 'running') {
        this.snapshot.statusMessage =
          this.snapshot.contactEventCount > 0
            ? `${ROBOT_PROFILES[this.config.robotId].shortName} 运行中（已发生物理接触 ${this.snapshot.contactEventCount} 次 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`
            : `${ROBOT_PROFILES[this.config.robotId].shortName} 正在使用 ${SLAM_PROFILES[this.config.slamId].shortName} + ${navLabel} 执行导航`;
      } else if (rsiEnabledChanged || rsiModuleChanged || underlyingChanged) {
        this.snapshot.statusMessage = `已切换底层导航模块 → ${navLabel} (${MAPPING_PROFILES[this.config.mappingId].shortName})`;
      }
    }
  }

  private checkStationRoute(): void {
    const [x, y] = this.snapshot.poseGt;
    const [gx, gy] = this.getGoalXY();
    const radius = getRobotCollisionRadius(this.config.robotId, this.terrain);
    const bodyHeightM = getRobotBodyHeightM(this.config.robotId);

    if (this.terrain.miami && this.terrain.miamiIntegrity && !this.terrain.miamiIntegrity.physicsEnabled) {
      this.snapshot.plannedPath = [];
      this.snapshot.status = 'stopped_blocked';
      this.snapshot.outcome = 'stopped_blocked';
      this.snapshot.velocityMps = 0;
      this.snapshot.statusMessage =
        this.terrain.miamiIntegrity.warnings[0] || 'Miami 碰撞数据缺失或损坏，已禁用物理导航模式';
      return;
    }

    // Check if goal lies strictly inside a non-station solid obstacle (e.g., wall or rock core)
    const goalInsideObstacle = sweptCollision(this.terrain, [], gx, gy, gx, gy, 0.02, {
      ignoreStation: true,
      ignoreDynamic: true,
      bodyHeightM,
    });
    if (goalInsideObstacle) {
      this.snapshot.plannedPath = [];
      this.snapshot.status = 'stopped_blocked';
      this.snapshot.outcome = 'stopped_blocked';
      this.snapshot.velocityMps = 0;
      this.snapshot.statusMessage = `目标位于${goalInsideObstacle.label}内部，无法抵达`;
      return;
    }

    // Preserve the recorded endpoints. Do not spawn a driving episode in
    // a trench or replace a failed route with a straight line through a void.
    const site = this.terrain.trenchSupport?.siteGround;
    if (site && !this.config.forcedDrive && !this.config.customGoal) {
      const audit = !this.customStartPose && locked[this.config.routeId];
      if (audit && audit.status!=='connected') {
        this.snapshot.plannedPath=[];
        this.snapshot.status=this.snapshot.outcome='stopped_blocked';
        this.snapshot.velocityMps=0;
        this.snapshot.statusMessage=audit.status==='reject_start'
          ? '原起点沟沿净空不足，已阻止启动' : '原起终点之间无连续安全通道，已阻止启动';
        return;
      }
      const startOK = this.segmentTrenchSafe(x,y,x,y,radius,0);
      const goalOK = this.segmentTrenchSafe(gx,gy,gx,gy,radius,0);
      if (!startOK || !goalOK || !this.snapshot.plannedPath.length) {
        this.snapshot.plannedPath = [];
        this.snapshot.status = this.snapshot.outcome = 'stopped_blocked';
        this.snapshot.velocityMps = 0;
        this.snapshot.statusMessage = !startOK ? '起点缺少安全支撑，已阻止启动' :
          !goalOK ? '终点靠近沟口或高差过大，已阻止启动' : '未找到连续支撑的安全路线，已停车';
        return;
      }
    }
    if (!this.terrain.station || this.snapshot.plannedPath.length) return;
    const hit =
      stationHit(this.terrain.station, gx, gy, gx, gy, radius) ??
      stationHit(this.terrain.station, x, y, x, y, radius);
    this.snapshot.status = 'stopped_blocked';
    this.snapshot.outcome = 'stopped_blocked';
    this.snapshot.velocityMps = 0;
    this.snapshot.statusMessage = hit
      ? `起点或目标与变电站${hit.part}重叠，请重新选点`
      : this.terrain.station.some(b=>b.stationPart==='关闭的大门') && insideFence(x, y) !== insideFence(gx, gy)
        ? '变电站大门已关闭，请选择围栏同侧的目标'
        : '没有足够空间绕开变电站障碍，请重新选点';
  }

  public start(): void {
    if (
      this.snapshot.status === 'arrived' ||
      this.snapshot.status === 'stopped_blocked' ||
      this.snapshot.status === 'timeout'
    ) {
      this.resetSimulation();
    }
    if (this.snapshot.status === 'stopped_blocked') return;
    this.snapshot.status = 'running';
    this.snapshot.outcome = 'running';
    const navLabel = this.getRsiNavEnabled()
      ? `RSI 底层 [${RSI_NAV_PROFILES[this.getRsiNavModuleId()].shortName}]`
      : '基线 A* 导航';
    this.snapshot.statusMessage = `${ROBOT_PROFILES[this.config.robotId].shortName} 正在使用 ${SLAM_PROFILES[this.config.slamId].shortName} + ${navLabel} 执行导航`;
  }

  public pause(): void {
    if (this.snapshot.status === 'running') {
      this.snapshot.status = 'paused';
      this.snapshot.outcome = 'paused';
      this.snapshot.statusMessage = '仿真已暂停，可切换 SLAM / 建图方案后继续';
    }
  }

  public markTimeout(): void {
    if (this.snapshot.status === 'running') {
      this.snapshot.status = 'timeout';
      this.snapshot.outcome = 'timeout';
      this.snapshot.velocityMps = 0;
      this.snapshot.statusMessage = `导航超时未抵达 (余距 ${this.snapshot.remainingDistM.toFixed(2)} m · 碰撞事件 ${this.snapshot.contactEventCount})`;
    }
  }

  private getGoalXY(): [number, number] {
    if (this.config.customGoal) return this.config.customGoal;
    const route =
      this.getAllRoutes().find((r) => r.route_id === this.config.routeId) ||
      this.terrain.tasks.splits.dev[0];
    return [route.goal_xyz[0], route.goal_xyz[1]];
  }

  public resetSimulation(): void {
    const routes = this.getAllRoutes();
    const route =
      routes.find((r) => r.route_id === this.config.routeId) || this.terrain.tasks.splits.dev[0];
    this.config.routeId = route.route_id;

    const sx = this.customStartPose ? this.customStartPose[0] : route.start_xyz[0];
    const sy = this.customStartPose ? this.customStartPose[1] : route.start_xyz[1];
    const goalXY = this.getGoalXY();
    const gx = goalXY[0];
    const gy = goalXY[1];

    const yaw = this.customStartPose
      ? this.customStartPose[2]
      : this.config.customGoal
        ? Math.atan2(gy - sy, gx - sx)
        : route.initial_yaw_rad;

    const useTrenchPhysics = Boolean(
      this.terrain.trenchSupport && this.config.trenchPhysicsEnabled
    );
    this.trenchBody =
      useTrenchPhysics && this.terrain.trenchSupport
        ? createTrenchRigidBodyState(
            this.terrain.trenchSupport,
            this.terrain,
            this.config.robotId,
            sx,
            sy,
            yaw
          )
        : null;
    const sz = this.trenchBody ? this.trenchBody.z : sampleTerrainHeight(this.terrain, sx, sy);

    const robot = ROBOT_PROFILES[this.config.robotId];
    const optDist = Math.hypot(gx - sx, gy - sy);

    this.rngState = (this.terrain.buildMeta.seed || 20261212) + route.start_idx * 31;
    this.slamDriftX = 0;
    this.slamDriftY = 0;
    this.slamDriftYaw = 0;
    this.gateReviewTimer = 0;
    this.waypointIdx = 1;
    this.heldDetourSteps = 0;
    this.consecutiveBlocks = 0;
    this.trenchEdgeHoldSteps = 0;
    this.lastReplanStep = -10;
    this.lastChosenV = 0;
    this.lastChosenW = 0;
    this.lastNavActionSig = '';
    this.stepActionTrace = [];
    this.realSlamBackend =
      SLAM_PROFILES[this.config.slamId].mode === 'real_backend'
        ? new EkfOdomLidar2DBackend(this.terrain, [sx, sy, yaw], {
            seed: (this.terrain.buildMeta.seed || 20261216) + route.start_idx * 97,
          })
        : null;
    if (this.realSlamBackend && this.blackoutWindow) {
      this.realSlamBackend.setBlackoutWindow(this.blackoutWindow[0], this.blackoutWindow[1]);
    }

    const planned = this.planSlopeAwarePath([sx, sy], [gx, gy]);
    const startSurf = sampleGroundSurface(this.terrain, sx, sy);
    const startCanopyLight = sampleCanopyLightFactor(this.terrain, sx, sy);

    this.snapshot = {
      ...this.snapshot,
      status: 'ready',
      outcome: 'ready',
      stepCount: 0,
      simTimeSec: 0,
      poseGt: [sx, sy, sz, yaw],
      poseSlam: [sx, sy, sz, yaw],
      velocityMps: 0,
      currentSlopeDeg: sampleTerrainSlopeDeg(this.terrain, sx, sy),
      groundClearanceM: robot.nominalClearanceM,
      surfaceMaterialId: startSurf.id,
      surfaceLabel: startSurf.label,
      surfaceFriction: startSurf.friction,
      surfaceSlipPct: Math.round(startSurf.slipFactor * 100),
      surfaceSinkageM: startSurf.sinkageM,
      canopyLightFactor: startCanopyLight,
      ateM: 0,
      rpeM: 0,
      spl: 0,
      pathLengthM: 0,
      optimalDistanceM: optDist,
      remainingDistM: optDist,
      validScanPct: 100,
      reviewCount: 0,
      gateBlockCount: 0,
      collisionCount: 0,
      contactEventCount: 0,
      contactDurationSec: 0,
      maxPenetrationM: 0,
      inContact: false,
      slamTelemetryMode: SLAM_PROFILES[this.config.slamId].mode,
      memoryWrittenCount: 0,
      memoryRevokedCount: 0,
      memoryProtectedCount: 0,
      activeRoute: route,
      gtPath: [[sx, sy, sz]],
      slamPath: [[sx, sy, sz]],
      plannedPath: planned,
      rayHits: this.computeRayScan(sx, sy, yaw),
      anchors: [],
      dynamicObstacles: [],
      telemetryHistory: [{ step: 0, ateM: 0, rpeM: 0, clearanceM: robot.nominalClearanceM }],
      physicsEngine: this.trenchBody ? TRENCH_PHYSICS_ENGINE_ID : 'kinematic_heightfield',
      poseAttitude: this.trenchBody ? [this.trenchBody.roll, this.trenchBody.pitch] : [0, 0],
      verticalVelMps: this.trenchBody ? this.trenchBody.vz : 0,
      trenchTelemetry:
        this.trenchBody && this.terrain.trenchSupport
          ? buildTrenchTelemetry(
              this.trenchBody,
              evaluateMultiFootSupport(
                this.terrain.trenchSupport,
                this.terrain,
                this.config.robotId,
                sx,
                sy,
                sz,
                yaw,
                this.trenchBody.roll,
                this.trenchBody.pitch
              )
            )
          : undefined,
      statusMessage: `就绪 · ${SCENE_PROFILES[this.terrain.sceneId]?.shortName ?? this.terrain.sceneId} · 任务 ${route.route_id} (${optDist.toFixed(1)} m) · 按 "开始 RSI 导航" 启动`,
    };

    this.syncRsiNavIdleState();
    this.checkStationRoute();
    if (this.config.dynamicObstacles) {
      this.spawnDynamicObstacles();
    }
  }

  private spawnDynamicObstacles(): void {
    const path = this.snapshot.plannedPath;
    if (path.length < 4) return;
    const small = this.terrain.isSmall3dgs;
    const obs: DynamicObstacle[] = [];
    const fractions = small ? [0.35, 0.68] : [0.28, 0.52, 0.74];
    const offsetM = small ? 1.05 : 3.8;
    const spdMps = small ? 0.24 : 0.45;
    const obsRadius = small ? 0.3 : 0.95;

    fractions.forEach((f, idx) => {
      const pIdx = clamp(Math.floor(path.length * f), 1, path.length - 2);
      const pt = path[pIdx];
      const next = path[pIdx + 1];
      const dirX = next[0] - pt[0];
      const dirY = next[1] - pt[1];
      const len = Math.hypot(dirX, dirY) || 1;
      const perpX = -dirY / len;
      const perpY = dirX / len;
      const side = idx % 2 === 0 ? 1 : -1;
      obs.push({
        id: `dyn_${idx}`,
        x: pt[0] + perpX * side * offsetM,
        y: pt[1] + perpY * side * offsetM,
        vx: -perpX * side * spdMps,
        vy: -perpY * side * spdMps,
        radius: obsRadius,
        active: true,
      });
    });
    this.snapshot.dynamicObstacles = obs;
  }

  private segmentTrenchSafe(
    x0: number,
    y0: number,
    x1: number,
    y1: number,
    radius: number,
    edgeMarginM = 0.08,
    startRefZ?: number
  ): boolean {
    const patch = this.terrain.trenchSupport;
    if (!patch) return true;
    return queryTrenchStepSegmentSafe(patch, x0, y0, x1, y1, radius, edgeMarginM, startRefZ).safe;
  }

  private planSlopeAwarePath(
    start: [number, number],
    goal: [number, number]
  ): Array<[number, number, number]> {
    const small = this.terrain.isSmall3dgs;
    const station = this.terrain.station;
    const radius = getRobotCollisionRadius(this.config.robotId, this.terrain);
    const bodyHeightM = getRobotBodyHeightM(this.config.robotId);
    if (this.terrain.trenchSupport?.siteGround && !this.config.customGoal &&
        !this.customStartPose && this.config.robotId === 'go2' && siteRoutes[this.config.routeId]) {
      const route = this.getAllRoutes().find(r => r.route_id === this.config.routeId);
      const audit=locked[this.config.routeId];
      if (audit && audit.status!=='connected') return [];
      const line = route?.astar_path_xy_m;
      if (line && line.length>1) {
        let first=0;
        for (let i=1;i<line.length;i++) {
          if (Math.hypot(line[i][0]-start[0],line[i][1]-start[1]) <
              Math.hypot(line[first][0]-start[0],line[first][1]-start[1])) first=i;
        }
        const last = line.length-1;
        const pts=[start,...line.slice(Math.min(first+1,last))];
        if (pts.every(([x,y],i)=>{
          if (!i) return true;
          const [a,b]=pts[i-1];
          return this.segmentTrenchSafe(a,b,x,y,radius) &&
            !sweptCollision(this.terrain, [], a,b,x,y,radius,{bodyHeightM,ignoreDynamic:true});
        })) return pts.map(([x,y])=>[x,y,sampleTerrainHeight(this.terrain,x,y)]);
      }
    }
    if ((this.terrain.drive || this.terrain.miami) && !this.config.customGoal) {
      const route = this.getAllRoutes().find((r) => r.route_id === this.config.routeId);
      if (route?.astar_path_xy_m?.length) {
        const path = route.astar_path_xy_m;
        let closest = 0;
        for (let i = 1; i < path.length; i++) {
          if (Math.hypot(path[i][0] - start[0], path[i][1] - start[1]) < Math.hypot(path[closest][0] - start[0], path[closest][1] - start[1])) {
            closest = i;
          }
        }
        const sliced = path.slice(Math.min(closest, path.length - 2));
        const blockedByStatic = sliced.some((pt, i) =>
          i > 0 &&
          sweptCollision(this.terrain, [], sliced[i - 1][0], sliced[i - 1][1], pt[0], pt[1], radius, {
            ignoreDynamic: true,
            bodyHeightM,
          })
        );
        if (!blockedByStatic) {
          return sliced.map(([x, y]) => [x, y, sampleTerrainHeight(this.terrain, x, y)]);
        }
      }
    }
    const inYard = !!station && insideFence(...start);
    const entering = !!station && inYard !== insideFence(...goal);
    if (station && ((entering && !station.some(b=>b.stationPart==='外开门扇')) ||
        stationHit(station,...start,...start,radius) || stationHit(station,...goal,...goal,radius))) {
      return [];
    }
    const crosses = stationHit(station,...start,...goal,radius);
    const enforceValidCells = Boolean(
      (small || this.terrain.drive || this.terrain.miami) && hasInvalidTerrainCells(this.terrain)
    );
    const trenchPatch = this.terrain.trenchSupport;
    const startTrenchCell = trenchPatch ? queryTrenchCell(trenchPatch, start[0], start[1]) : null;
    const goalTrenchCell = trenchPatch ? queryTrenchCell(trenchPatch, goal[0], goal[1]) : null;
    const startRefZ =
      this.trenchBody && Math.hypot(this.trenchBody.x - start[0], this.trenchBody.y - start[1]) < 0.25
        ? this.trenchBody.z
        : startTrenchCell && Number.isFinite(startTrenchCell.topSupportZ)
          ? startTrenchCell.topSupportZ
          : undefined;
    const startIsValid = trenchPatch && startTrenchCell
      ? queryTrenchPlanHazard(trenchPatch, start[0], start[1], radius, 0.08, startRefZ).safe
      : !enforceValidCells || isTerrainValidCell(this.terrain, start[0], start[1]);
    const goalIsValid = trenchPatch && goalTrenchCell
      ? queryTrenchPlanHazard(trenchPatch, goal[0], goal[1], radius, 0.08).safe
      : !enforceValidCells || isTerrainValidCell(this.terrain, goal[0], goal[1]);
    const pad = small
      ? enforceValidCells && this.terrain.indoorScan?.meta.is_outdoor
        ? (trenchPatch?.siteGround ? 8 : 6)
        : 3.0
      : entering
        ? 45
        : inYard
          ? 18
          : crosses
            ? 53
            : 45;
    const rawMinX = Math.max(this.terrain.minX + 0.08, Math.min(start[0], goal[0]) - pad);
    const maxX = Math.min(this.terrain.maxX - 0.08, Math.max(start[0], goal[0]) + pad);
    const rawMinY = Math.max(this.terrain.minY + 0.08, Math.min(start[1], goal[1]) - pad);
    const maxY = Math.min(this.terrain.maxY - 0.08, Math.max(start[1], goal[1]) + pad);
    const minX = enforceValidCells
      ? Math.max(
          this.terrain.minX,
          this.terrain.minX + Math.floor((rawMinX - this.terrain.minX) / this.terrain.stepX) * this.terrain.stepX
        )
      : rawMinX;
    const minY = enforceValidCells
      ? Math.max(
          this.terrain.minY,
          this.terrain.minY + Math.floor((rawMinY - this.terrain.minY) / this.terrain.stepY) * this.terrain.stepY
        )
      : rawMinY;

    const overlapsTrench = Boolean(
      trenchPatch &&
        maxX >= trenchPatch.grid.minX &&
        minX <= trenchPatch.grid.maxX &&
        maxY >= trenchPatch.grid.minY &&
        minY <= trenchPatch.grid.maxY
    );

    // Use finer cells inside the yard or when aligning to validCells/trench voids.
    const cellM = overlapsTrench
      ? Math.max(0.12, (maxX - minX) / 130, (maxY - minY) / 130)
      : enforceValidCells
        ? Math.max(
            0.16,
            trenchPatch?.siteGround ? 0.25 : Math.min(this.terrain.stepX, this.terrain.stepY),
            (maxX - minX) / 130,
            (maxY - minY) / 130
          )
        : small
          ? Math.max(0.16, this.terrain.stepX * 2)
          : entering
            ? Math.max(.6,(maxX-minX)/130,(maxY-minY)/130)
            : inYard
              ? .65
              : crosses
                ? Math.max(2.5,(maxX-minX)/125,(maxY-minY)/125)
                : 2.5;
    const cols = Math.max(6, Math.ceil((maxX - minX) / cellM) + 1);
    const rows = Math.max(6, Math.ceil((maxY - minY) / cellM) + 1);
    const total = rows * cols;

    if (total > 18000 && !crosses && !trenchPatch?.siteGround) {
      // Direct geodesic-interpolated fallback for huge custom goals across 1km
      const pts: Array<[number, number, number]> = [];
      const segs = 40;
      for (let i = 0; i <= segs; i++) {
        const t = i / segs;
        const x = start[0] + (goal[0] - start[0]) * t;
        const y = start[1] + (goal[1] - start[1]) * t;
        pts.push([x, y, sampleTerrainHeight(this.terrain, x, y)]);
      }
      return pts;
    }

    const robot = ROBOT_PROFILES[this.config.robotId];
    const mapping = MAPPING_PROFILES[this.config.mappingId];
    const margin = (mapping.safetyMarginM + this.activeMarginBonusM) * (small ? 0.45 : 1.0);

    // Pre-filter nearby static obstacles
    const obsExpand = small ? 1.5 : 5;
    const nearObs = this.terrain.obstacles.filter(
      (o) =>
        isObstacleCollidableAt(this.terrain, o, o.x, o.y, bodyHeightM) &&
        !o.stationPart &&
        o.x + o.radius >= minX - obsExpand &&
        o.x - o.radius <= maxX + obsExpand &&
        o.y + o.radius >= minY - obsExpand &&
        o.y - o.radius <= maxY + obsExpand
    );

    // Limit long detours to the obstacles within each row's clearance band.
    const costGrid = new Float32Array(total);
    for (let r = 0; r < rows; r++) {
      const y = minY + r * cellM;
      const rowObs = station && nearObs.length > 100
        ? nearObs.filter(o => Math.abs(o.y-y) <= o.radius + margin + 1.5)
        : nearObs;
      for (let c = 0; c < cols; c++) {
        const x = minX + c * cellM;
        const tCell = trenchPatch ? queryTrenchCell(trenchPatch, x, y) : null;
        const slope = tCell
          ? (Math.acos(clamp(tCell.normal[2], -1, 1)) * 180) / Math.PI
          : sampleTerrainSlopeDeg(this.terrain, x, y);
        let penalty = 1 + (slope / Math.max(10, robot.maxSlopeDeg)) * 1.8;
        if (this.terrain.surfaceGrid) {
          penalty += sampleGroundSurface(this.terrain, x, y).astarCostAdd;
        }
        if (slope > robot.maxSlopeDeg) penalty += 35;
        if (trenchPatch && tCell) {
          const thz = queryTrenchPlanHazard(trenchPatch, x, y, radius, 0.10);
          if (!thz.safe) {
            penalty += 450;
          } else if (thz.nearEdge) {
            penalty += 18.0;
          }
        } else if ((small || this.terrain.drive || this.terrain.miami) && !isTerrainValidCell(this.terrain, x, y)) {
          penalty += 200;
        } else if (
          enforceValidCells &&
          (!isTerrainValidCell(this.terrain, x + this.terrain.stepX, y) ||
            !isTerrainValidCell(this.terrain, x - this.terrain.stepX, y) ||
            !isTerrainValidCell(this.terrain, x, y + this.terrain.stepY) ||
            !isTerrainValidCell(this.terrain, x, y - this.terrain.stepY))
        ) {
          penalty += 6.0;
        }

        for (const o of rowObs) {
          const d = obstacleDistanceXY(o, x, y);
          // Leave turning room along parked chassis without closing narrow routes.
          if (o.parkedVehicle && d < radius + 0.75) penalty += 12;
          if (d < radius) {
            penalty += 500;
            break;
          } else if (d < margin) {
            penalty += 120;
            break;
          } else if (d < margin + (small ? 0.35 : 1.5)) {
            penalty += 3.5;
          }
        }
        // Leave clearance for the turn at a fence corner.
        if (station && !inYard && yardDistance(x,y) < 1.6) penalty += 16;
        costGrid[r * cols + c] = penalty;
      }
    }

    const toIdx = (x: number, y: number): [number, number] => [
      clamp(Math.round((x - minX) / cellM), 0, cols - 1),
      clamp(Math.round((y - minY) / cellM), 0, rows - 1),
    ];

    const [sc, sr] = toIdx(start[0], start[1]);
    const [gc, gr] = toIdx(goal[0], goal[1]);
    const startCell = sr * cols + sc;
    const goalCell = gr * cols + gc;

    if (station && startCell === goalCell) {
      return crosses ? [] : [start,goal].map(([x,y]) => [x,y,sampleTerrainHeight(this.terrain,x,y)]);
    }
    const gScore = new Float32Array(total).fill(Infinity);
    const parent = new Int32Array(total).fill(-1);
    const closed = new Uint8Array(total);
    gScore[startCell] = 0;

    // Simple binary min-heap on [fScore, cellIdx]
    const heap: Array<[number, number]> = [[Math.hypot(gc - sc, gr - sr), startCell]];
    const pushHeap = (item: [number, number]) => {
      heap.push(item);
      let i = heap.length - 1;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (heap[p][0] <= heap[i][0]) break;
        [heap[p], heap[i]] = [heap[i], heap[p]];
        i = p;
      }
    };
    const popHeap = (): [number, number] | undefined => {
      const top = heap[0];
      const last = heap.pop();
      if (heap.length > 0 && last) {
        heap[0] = last;
        let i = 0;
        while (true) {
          let best = i;
          const l = 2 * i + 1;
          const r = 2 * i + 2;
          if (l < heap.length && heap[l][0] < heap[best][0]) best = l;
          if (r < heap.length && heap[r][0] < heap[best][0]) best = r;
          if (best === i) break;
          [heap[i], heap[best]] = [heap[best], heap[i]];
          i = best;
        }
      }
      return top;
    };

    const dirs = [
      [1, 0, 1],
      [-1, 0, 1],
      [0, 1, 1],
      [0, -1, 1],
      [1, 1, 1.414],
      [1, -1, 1.414],
      [-1, 1, 1.414],
      [-1, -1, 1.414],
    ];

    let found = false;
    while (heap.length > 0) {
      const cur = popHeap();
      if (!cur) break;
      const idx = cur[1];
      if (idx === goalCell) {
        found = true;
        break;
      }
      if (closed[idx]) continue;
      closed[idx] = 1;

      const cr = Math.floor(idx / cols);
      const cc = idx % cols;
      for (const [dc, dr, dist] of dirs) {
        const nc = cc + dc;
        const nr = cr + dr;
        if (nc < 0 || nc >= cols || nr < 0 || nr >= rows) continue;
        const nIdx = nr * cols + nc;
        if (closed[nIdx]) continue;
        // An edge can cross a thin wall or obstacle even when both cell centres are free.
        const ex0 = idx === startCell ? start[0] : minX + cc * cellM;
        const ey0 = idx === startCell ? start[1] : minY + cr * cellM;
        const ex1 = nIdx === goalCell ? goal[0] : minX + nc * cellM;
        const ey1 = nIdx === goalCell ? goal[1] : minY + nr * cellM;
        const midX = 0.5 * (ex0 + ex1);
        const midY = 0.5 * (ey0 + ey1);
        const edgeInTrench = Boolean(trenchPatch && queryTrenchCell(trenchPatch, midX, midY));
        if (!edgeInTrench && trenchPatch?.siteGround && !this.config.forcedDrive &&
            !this.segmentTrenchSafe(ex0, ey0, ex1, ey1, radius)) continue;
        if (edgeInTrench && trenchPatch && !this.config.forcedDrive) {
          const eCell = queryTrenchCell(trenchPatch, ex0, ey0);
          const edgeRefZ =
            eCell && Number.isFinite(eCell.topSupportZ) ? eCell.topSupportZ : startRefZ;
          if (
            (startIsValid || idx !== startCell) &&
            !this.segmentTrenchSafe(ex0, ey0, ex1, ey1, radius, 0.08, edgeRefZ)
          ) {
            continue;
          }
        } else if (
          enforceValidCells &&
          goalIsValid &&
          (startIsValid || idx !== startCell) &&
          !segmentValidCells(this.terrain, ex0, ey0, ex1, ey1)
        ) {
          continue;
        }
        if (
          sweptCollision(this.terrain, [], ex0, ey0, ex1, ey1, radius, {
            staticObstacles: nearObs,
            ignoreDynamic: true,
            bodyHeightM,
            allowEscapingOverlap: idx === startCell,
          })
        ) {
          continue;
        }
        const stepCost = dist * cellM * 0.5 * (costGrid[idx] + costGrid[nIdx]);
        const ng = gScore[idx] + stepCost;
        if (ng < gScore[nIdx]) {
          gScore[nIdx] = ng;
          parent[nIdx] = idx;
          const h = Math.hypot(gc - nc, gr - nr) * cellM;
          pushHeap([ng + h, nIdx]);
        }
      }
    }

    if (!found) {
      if (station || (trenchPatch?.siteGround && !this.config.forcedDrive)) return [];
      if (
        trenchPatch &&
        !this.config.forcedDrive &&
        !this.segmentTrenchSafe(start[0], start[1], goal[0], goal[1], radius, 0.08, startRefZ)
      ) {
        return [];
      }
      const activeRoute = this.getAllRoutes().find((r) => r.route_id === this.config.routeId);
      if (small && !this.config.customGoal && activeRoute?.astar_path_xy_m?.length) {
        return activeRoute.astar_path_xy_m.map(([px, py]) => [
          px,
          py,
          sampleTerrainHeight(this.terrain, px, py),
        ]);
      }
      return [
        [start[0], start[1], sampleTerrainHeight(this.terrain, start[0], start[1])],
        [goal[0], goal[1], sampleTerrainHeight(this.terrain, goal[0], goal[1])],
      ];
    }

    const rawPts: Array<[number, number, number]> = [];
    let curr = goalCell;
    while (curr !== -1) {
      const r = Math.floor(curr / cols);
      const c = curr % cols;
      const x = curr === startCell ? start[0] : curr === goalCell ? goal[0] : minX + c * cellM;
      const y = curr === startCell ? start[1] : curr === goalCell ? goal[1] : minY + r * cellM;
      rawPts.push([x, y, sampleTerrainHeight(this.terrain, x, y)]);
      if (curr === startCell) break;
      curr = parent[curr];
    }
    rawPts.reverse();

    // Light Chaikin smoothing on interior waypoints
    if (rawPts.length > 4) {
      const smoothed: Array<[number, number, number]> = [rawPts[0]];
      for (let i = 1; i < rawPts.length - 1; i++) {
        const x = 0.25 * rawPts[i - 1][0] + 0.5 * rawPts[i][0] + 0.25 * rawPts[i + 1][0];
        const y = 0.25 * rawPts[i - 1][1] + 0.5 * rawPts[i][1] + 0.25 * rawPts[i + 1][1];
        smoothed.push([x, y, sampleTerrainHeight(this.terrain, x, y)]);
      }
      smoothed.push(rawPts[rawPts.length - 1]);
      if (
        smoothed.some(([x, y], i) => {
          if (i === 0) return false;
          const sx0 = smoothed[i - 1][0];
          const sy0 = smoothed[i - 1][1];
          const inTrench = Boolean(
            trenchPatch &&
              (queryTrenchCell(trenchPatch, sx0, sy0) || queryTrenchCell(trenchPatch, x, y))
          );
          const sCell = trenchPatch ? queryTrenchCell(trenchPatch, sx0, sy0) : null;
          const sRefZ = sCell && Number.isFinite(sCell.topSupportZ) ? sCell.topSupportZ : startRefZ;
          const maskBad =
            inTrench && trenchPatch && !this.config.forcedDrive
              ? !this.segmentTrenchSafe(sx0, sy0, x, y, radius, 0.08, sRefZ)
              : enforceValidCells && goalIsValid && !segmentValidCells(this.terrain, sx0, sy0, x, y);
          return (
            maskBad ||
            (trenchPatch?.siteGround && !this.config.forcedDrive &&
              !this.segmentTrenchSafe(sx0, sy0, x, y, radius)) ||
            sweptCollision(this.terrain, [], sx0, sy0, x, y, radius, {
              staticObstacles: nearObs,
              ignoreDynamic: true,
              bodyHeightM,
            })
          );
        })
      ) {
        return rawPts;
      }
      return smoothed;
    }
    return rawPts;
  }

  private computeRayScan(
    rx: number,
    ry: number,
    yaw: number
  ): Array<[number, number, number, boolean]> {
    // 1.6 x 1.0 m body-frame RayCaster grid (5 x 4 = 20 rays)
    const small = this.terrain.isSmall3dgs;
    const hits: Array<[number, number, number, boolean]> = [];
    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);
    const stepX = small ? 0.26 : 0.4;
    const stepY = small ? 0.22 : 0.33;
    for (let ix = -2; ix <= 2; ix++) {
      for (let iy = -1.5; iy <= 1.5; iy += 1.0) {
        const lx = ix * stepX;
        const ly = iy * stepY;
        const wx = clamp(rx + lx * cosY - ly * sinY, this.terrain.minX, this.terrain.maxX);
        const wy = clamp(ry + lx * sinY + ly * cosY, this.terrain.minY, this.terrain.maxY);
        const tPatch = this.terrain.trenchSupport;
        const inPatch = Boolean(tPatch && queryTrenchCell(tPatch, wx, wy));
        let wz: number;
        let slope: number;
        let cellOk: boolean;
        if (tPatch && inPatch) {
          const sq = sampleSupportForElevation(tPatch, this.terrain, wx, wy, this.snapshot.poseGt[2]);
          wz = Number.isFinite(sq.supportZ) ? sq.supportZ : sampleTerrainHeight(this.terrain, wx, wy);
          slope = (Math.acos(clamp(sq.normal[2], -1, 1)) * 180) / Math.PI;
          cellOk = queryTrenchPlanHazard(tPatch, wx, wy, 0.14, 0.04).safe;
        } else {
          wz = sampleTerrainHeight(this.terrain, wx, wy);
          slope = sampleTerrainSlopeDeg(this.terrain, wx, wy);
          cellOk = isTerrainValidCell(this.terrain, wx, wy);
        }
        const traversable =
          cellOk &&
          !sweptCollision(this.terrain, this.snapshot.dynamicObstacles, rx, ry, wx, wy, 0.05, {
            bodyHeightM: getRobotBodyHeightM(this.config.robotId),
            allowEscapingOverlap: true,
          }) &&
          slope <= ROBOT_PROFILES[this.config.robotId].maxSlopeDeg;
        hits.push([wx, wy, wz, traversable]);
      }
    }
    return hits;
  }

  public step(dtSec: number): void {
    if (this.snapshot.status !== 'running') return;
    const totalDt = Math.max(0, Math.min(1.0, dtSec)) * this.config.speedMultiplier;
    if (totalDt <= 0) return;
    const maxSubstep = 0.1;
    const nSub = Math.max(1, Math.ceil(totalDt / maxSubstep));
    const subDt = totalDt / nSub;
    for (let s = 0; s < nSub && this.snapshot.status === 'running'; s++) {
      this.stepSingle(subDt);
    }
  }

  private stepSingle(dt: number): void {
    if (this.snapshot.status !== 'running') return;

    const small = this.terrain.isSmall3dgs;
    const robot = ROBOT_PROFILES[this.config.robotId];
    const slam = SLAM_PROFILES[this.config.slamId];
    const mapping = MAPPING_PROFILES[this.config.mappingId];

    // Prepare dynamic obstacle velocities before continuous relative sweep
    for (const d of this.snapshot.dynamicObstacles) {
      if (!d.active) continue;
      if (Math.hypot(d.x - this.snapshot.poseGt[0], d.y - this.snapshot.poseGt[1]) > (small ? 4.5 : 22)) {
        d.vx = -d.vx;
        d.vy = -d.vy;
      }
    }

    const [px, py, , pyaw] = this.snapshot.poseGt;
    const goalXY = this.getGoalXY();
    const distToGoal = Math.hypot(goalXY[0] - px, goalXY[1] - py);

    const goalRadius =
      typeof this.config.goalSuccessRadiusM === 'number' &&
      Number.isFinite(this.config.goalSuccessRadiusM) &&
      this.config.goalSuccessRadiusM > 0
        ? this.config.goalSuccessRadiusM
        : this.terrain.tasks.goal_success_radius_m || (small ? 0.45 : 2.5);
    const station = this.terrain.station;
    const radius = getRobotCollisionRadius(robot.id, this.terrain);
    const bodyHeightM = getRobotBodyHeightM(robot.id);
    const byStation = !!station && yardDistance(px, py) < 6;

    const goalBlocked = Boolean(
      sweptCollision(this.terrain, [], goalXY[0], goalXY[1], goalXY[0], goalXY[1], 0.02, {
        ignoreStation: true,
        ignoreDynamic: true,
        bodyHeightM,
      })
    );
    const curZForCheck = this.trenchBody
      ? this.trenchBody.z
      : sampleTerrainHeight(this.terrain, px, py);
    const trenchUnstableOrFallen = Boolean(
      this.trenchBody &&
        (this.trenchBody.fellIntoTrench ||
          Math.abs(this.trenchBody.vz) > 0.25 ||
          (this.trenchBody.zeroSupportDurationSec > 0.12 &&
            this.trenchBody.peakZ - this.trenchBody.z > 0.22) ||
          Math.abs(this.trenchBody.pitch) > 0.35 ||
          Math.abs(this.trenchBody.roll) > 0.35 ||
          (this.terrain.trenchSupport &&
            this.trenchBody.z < this.terrain.trenchSupport.groundRefZ - 0.35) ||
          (this.snapshot.trenchTelemetry && !this.snapshot.trenchTelemetry.staticallySupported))
    );
    const finalGoalStepUnsafe = Boolean(
      !this.config.forcedDrive &&
        this.terrain.trenchSupport &&
        !this.segmentTrenchSafe(px, py, goalXY[0], goalXY[1], radius, 0.04, curZForCheck)
    );
    const arrivalBlocked =
      trenchUnstableOrFallen ||
      finalGoalStepUnsafe ||
      goalBlocked ||
      Boolean(
        sweptCollision(this.terrain, [], px, py, goalXY[0], goalXY[1], radius, {
          ignoreDynamic: true,
          bodyHeightM,
          allowEscapingOverlap: true,
        })
      );

    if (distToGoal <= goalRadius && !arrivalBlocked) {
      this.snapshot.status = 'arrived';
      this.snapshot.velocityMps = 0;
      const opt = this.snapshot.optimalDistanceM;
      const len = Math.max(opt, this.snapshot.pathLengthM);
      const clean = this.snapshot.collisionCount === 0 && this.snapshot.contactEventCount === 0;
      this.snapshot.outcome = clean ? 'arrived_clean' : 'arrived_with_contact';
      this.snapshot.spl = clean ? opt / len : 0;
      this.snapshot.remainingDistM = distToGoal;
      this.snapshot.statusMessage = clean
        ? `安全抵达目标 (SPL ${this.snapshot.spl.toFixed(3)} · ATE ${this.snapshot.ateM.toFixed(3)} m · 碰撞 0)`
        : `发生接触后抵达 (非零碰撞 · 接触 ${this.snapshot.contactEventCount} 次 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m · SPL 0.000)`;
      return;
    }

    // Find current target waypoint using estimated SLAM pose in real_backend mode (GT is eval-only)
    const ctrlPose: [number, number, number, number] =
      slam.mode === 'real_backend' ? this.snapshot.poseSlam : this.snapshot.poseGt;
    const [cxCtrl, cyCtrl, , cyawCtrl] = ctrlPose;
    const path = this.snapshot.plannedPath;
    const narrowApproach = this.config.routeId==='K1124-06' && this.config.robotId==='go2' &&
      !!this.terrain.trenchSupport?.siteGround && !this.customStartPose && !this.config.customGoal;
    const wpReach = narrowApproach ? .12 : small ? 0.32 : byStation ? 0.42 : 2.2;
    const enforceValidCells = Boolean(
      (small || this.terrain.drive || this.terrain.miami) && hasInvalidTerrainCells(this.terrain)
    );
    while (this.waypointIdx < path.length - 1) {
      const wp = path[this.waypointIdx];
      const next = path[this.waypointIdx + 1];
      const segSafe = this.terrain.trenchSupport && !this.config.forcedDrive
        ? this.segmentTrenchSafe(px, py, next[0], next[1], radius, 0.08, curZForCheck)
        : !enforceValidCells || segmentValidCells(this.terrain, px, py, next[0], next[1]);
      if (
        Math.hypot(wp[0] - cxCtrl, wp[1] - cyCtrl) < wpReach &&
        segSafe &&
        !sweptCollision(this.terrain, [], px, py, next[0], next[1], radius, {
          ignoreDynamic: true,
          bodyHeightM,
          allowEscapingOverlap: true,
        })
      ) {
        this.waypointIdx++;
      } else {
        break;
      }
    }
    const target = path[this.waypointIdx] || [goalXY[0], goalXY[1], 0];
    let desiredYaw = Math.atan2(target[1] - cyCtrl, target[0] - cxCtrl);

    // Local reactive avoidance + Harness Gate + CoReMem anchor handling
    let gateSlowdown = 1.0;
    let evadingDynamic = false;
    const margin = (mapping.safetyMarginM + this.activeMarginBonusM) * (small ? 0.45 : 1.0);

    for (const d of this.snapshot.dynamicObstacles) {
      if (!d.active) continue;
      const dist = Math.hypot(d.x - px, d.y - py);
      const rawDetect = robot.hasLidar30m ? 14 : robot.hasMonocularRgb10m ? 10 : 4.5;
      const detectRange = small ? Math.min(4.5, rawDetect) : rawDetect;
      if (dist < detectRange) {
        const angToObs = wrapAngle(Math.atan2(d.y - py, d.x - px) - pyaw);
        if (Math.abs(angToObs) < (robot.fovDeg * Math.PI) / 360) {
          // Write or protect CoReMem memory anchor
          const existing = this.snapshot.anchors.find((a) => a.id === `anchor_${d.id}`);
          if (!existing && mapping.supportsMemoryRevoke) {
            const az = sampleTerrainHeight(this.terrain, d.x, d.y);
            this.snapshot.anchors.push({
              id: `anchor_${d.id}`,
              x: d.x,
              y: d.y,
              z: az,
              radius: d.radius,
              status: 'written',
              createdStep: this.snapshot.stepCount,
              grazingAngleDeg: Math.abs((angToObs * 180) / Math.PI),
            });
            this.snapshot.memoryWrittenCount++;
          } else if (existing && existing.status === 'written') {
            const grazingDeg = Math.abs((angToObs * 180) / Math.PI);
            existing.grazingAngleDeg = grazingDeg;
            if (grazingDeg > 68 && mapping.id === 'coremem_dual') {
              existing.status = 'protected';
              this.snapshot.memoryProtectedCount++;
            }
          }

          const evadeDist = (small ? 1.45 : 4.5) + d.radius + margin;
          if (dist < evadeDist) {
            evadingDynamic = true;
            const evadeSign = angToObs >= 0 ? -1 : 1;
            desiredYaw += evadeSign * 0.85;
            gateSlowdown = Math.min(gateSlowdown, 0.45);
            this.snapshot.gateBlockCount++;
          }
        }
      }
    }

    // Revoke stale anchors once robot passes & obstacle moves away (if mapping supports revoke)
    if (mapping.supportsMemoryRevoke) {
      for (const a of this.snapshot.anchors) {
        if (a.status === 'revoked') continue;
        const dyn = this.snapshot.dynamicObstacles.find((d) => `anchor_${d.id}` === a.id);
        const distAnchorToRobot = Math.hypot(a.x - px, a.y - py);
        if (
          dyn &&
          Math.hypot(dyn.x - a.x, dyn.y - a.y) > (small ? 1.0 : 2.8) &&
          distAnchorToRobot < (small ? 3.5 : 10)
        ) {
          a.status = 'revoked';
          this.snapshot.memoryRevokedCount++;
        }
      }
    }

    // Mild baseline reactive steering near static colliders (hard contact enforced by sweptCollision below)
    const repelRange = small ? 0.55 : radius + 1.0;
    for (const o of this.terrain.obstacles) {
      if (o.stationPart || !isObstacleCollidableAt(this.terrain, o, o.x, o.y, bodyHeightM)) continue;
      const dist = obstacleDistanceXY(o, cxCtrl, cyCtrl);
      if (dist < repelRange) {
        const angToObs = wrapAngle(Math.atan2(o.y - cyCtrl, o.x - cxCtrl) - cyawCtrl);
        if (Math.abs(angToObs) < 0.9) {
          const w = 1 - dist / repelRange;
          desiredYaw += (angToObs >= 0 ? -1 : 1) * 0.55 * w;
          gateSlowdown = Math.min(gateSlowdown, 1 - 0.35 * w);
        }
      }
    }

    // Harness review cadence
    this.gateReviewTimer += dt;
    const reviewInterval = (0.35 * mapping.reviewCostFactor) / this.activeReviewCadence;
    if (this.gateReviewTimer >= reviewInterval) {
      this.gateReviewTimer = 0;
      this.snapshot.reviewCount++;
    }

    // Motion integration (optional FieldHarness-RSI underlying navigation module vs baseline A*)
    const slopeDeg = sampleTerrainSlopeDeg(this.terrain, px, py);
    const surface = sampleGroundSurface(this.terrain, px, py);
    let newYaw: number;
    let travel: number;
    let navBlockedThisStep = false;

    const effectiveMods = this.getEffectiveUnderlyingModules();
    const useUnderlyingNav =
      this.getRsiNavEnabled() && effectiveMods.controllerId !== 'baseline_astar';
    const forced = this.config.forcedDrive;

    if (forced && this.trenchBody && this.terrain.trenchSupport) {
      newYaw = wrapAngle(pyaw + forced.wRadps * dt);
      travel = forced.vMps * dt;
      this.lastChosenV = forced.vMps;
      this.lastChosenW = forced.wRadps;
      this.snapshot.rsiNavState = {
        ...this.snapshot.rsiNavState,
        enabled: false,
        activeBackend: 'baseline_astar',
        controllerId: effectiveMods.controllerId,
        activeMechanisms: effectiveMods.mechanisms,
        arcPreview: [],
      };
    } else if (useUnderlyingNav) {
      const navRes = stepRsiUnderlyingNav({
        policyProfile:this.policyProfile,
        terrain: this.terrain,
        robot,
        mapping,
        moduleId: this.getRsiNavModuleId(),
        poseGt: ctrlPose,
        targetXY: [target[0], target[1]],
        dt,
        slopeDeg,
        validScanPct: this.snapshot.validScanPct,
        rayHits: this.snapshot.rayHits,
        dynamicObstacles: this.snapshot.dynamicObstacles,
        asyncLatencyNoise: this.config.asyncLatencyNoise,
        evadingDynamic,
        heldDetourSteps: this.heldDetourSteps,
        consecutiveBlocks: this.consecutiveBlocks,
        activeMarginBonusM: this.activeMarginBonusM,
        activeSpeedBonusMps: this.activeSpeedBonusMps,
        activeGuardRules: this.activeGuardRules,
        prevGrantVersion: this.snapshot.rsiNavState.grantVersion,
        cegisCounterexampleCount: this.cegisCounterexampleCount,
        cegisRepairCount: this.cegisRepairCount,
        lineageRollbackCount: this.lineageRollbackCount,
        controllerId: effectiveMods.controllerId,
        mechanisms: effectiveMods.mechanisms,
        prevV: this.lastChosenV,
        prevW: this.lastChosenW,
      });
      newYaw = navRes.newYaw;
      travel = narrowApproach ? Math.min(navRes.travelDist,.28*dt) : navRes.travelDist;
      this.lastChosenV = navRes.chosenV;
      this.lastChosenW = navRes.chosenW;
      this.heldDetourSteps = navRes.nextHeldDetourSteps;
      navBlockedThisStep = navRes.blocked;
      if (navRes.blocked) {
        this.consecutiveBlocks++;
        this.snapshot.gateBlockCount++;
      } else {
        this.consecutiveBlocks = 0;
      }
      let triggeredReplan = false;
      if (navRes.requestBypassReplan && this.snapshot.stepCount - this.lastReplanStep >= 3) {
        const replanned = this.planSlopeAwarePath([px, py], goalXY);
        if (replanned.length >= 2) {
          this.snapshot.plannedPath = replanned;
          this.waypointIdx = 1;
          this.lastReplanStep = this.snapshot.stepCount;
          this.heldDetourSteps = Math.max(this.heldDetourSteps, 3);
          triggeredReplan = true;
        }
      }
      const prevCounts = this.snapshot.rsiNavState.ruleFireCounts ?? {};
      const nextCounts: Record<string, number> = { ...prevCounts };
      for (const r of navRes.state.firedRules) {
        nextCounts[r] = (nextCounts[r] ?? 0) + 1;
      }
      const currentHash =
        this.policyHash ||
        hashPolicySpec({
          marginBonusM: this.activeMarginBonusM,
          reviewCadence: this.activeReviewCadence,
          speedBonusMps: this.activeSpeedBonusMps,
          guardRules: this.activeGuardRules,
        });
      this.lastNavActionSig = `${navRes.activeBackend}|v=${navRes.chosenV.toFixed(3)}|w=${navRes.chosenW.toFixed(3)}|replan=${triggeredReplan ? 1 : 0}|blk=${navRes.blocked ? 1 : 0}`;
      if (this.recordStepTrace) {
        this.stepActionTrace.push({
          step: this.snapshot.stepCount,
          activePredicates: [...navRes.state.activePredicates],
          firedRules: [...navRes.state.firedRules],
          actionSig: this.lastNavActionSig,
          v: navRes.chosenV, w: navRes.chosenW,
        });
      }
      this.snapshot.rsiNavState = {
        ...navRes.state,
        policySource: this.policySource,
        policyHash: currentHash,
        exportedPolicyMeta: this.exportedPolicyMeta,
        ruleFireCounts: nextCounts,
      };
    } else {
      const yawDiff = wrapAngle(desiredYaw - cyawCtrl);
      const maxTurn = robot.maxTurnRateRad * dt * (small ? 1.45 : 1.0);
      newYaw = wrapAngle(pyaw + clamp(yawDiff, -maxTurn, maxTurn));

      const slopeFactor = clamp(1 - (slopeDeg / (robot.maxSlopeDeg * 1.3)) * 0.45, 0.35, 1.0);
      const latencyFactor = this.config.asyncLatencyNoise ? 0.86 : 1.0;
      const speed =
        robot.maxSpeedMps * (small ? 0.55 : 1.0) * slopeFactor * gateSlowdown * latencyFactor;

      // Turn in place before a sharp bend and never overshoot a tight waypoint.
      travel = byStation
        ? Math.abs(yawDiff) > 0.42
          ? 0
          : Math.min(speed * dt, Math.hypot(target[0] - px, target[1] - py))
        : speed * dt;
      this.lastChosenV = travel / Math.max(1e-4, dt);
      this.lastChosenW = 0;

      this.snapshot.rsiNavState = {
        ...this.snapshot.rsiNavState,
        enabled: false,
        activeBackend: 'baseline_astar',
        controllerId: effectiveMods.controllerId,
        activeMechanisms: effectiveMods.mechanisms,
        arcPreview: [],
      };
    }

    // Apply surface traction, turn damping & downhill slip outside substation yard
    if (!byStation && this.terrain.surfaceGrid) {
      const dYaw = wrapAngle(newYaw - pyaw);
      newYaw = wrapAngle(pyaw + dYaw * surface.turnDamping);
      const wadingMul = surface.waterDepthM > 0.05 ? 0.78 : 1.0;
      travel *= surface.speedFactor * wadingMul;
    }

    let nx = clamp(
      px + Math.cos(newYaw) * travel,
      this.terrain.minX + 0.08,
      this.terrain.maxX - 0.08
    );
    let ny = clamp(
      py + Math.sin(newYaw) * travel,
      this.terrain.minY + 0.08,
      this.terrain.maxY - 0.08
    );

    if (!byStation && this.terrain.surfaceGrid && surface.slipFactor > 0.05 && slopeDeg > 4.0 && travel > 1e-4) {
      const [tnx, tny] = sampleTerrainNormal(this.terrain, px, py);
      const gLen = Math.hypot(tnx, tny);
      if (gLen > 1e-4) {
        // Normal XY points downhill on a heightfield z(x, y)
        const slopeRad = (slopeDeg * Math.PI) / 180;
        const slipDist = surface.slipFactor * Math.sin(slopeRad) * dt * 0.42;
        nx = clamp(nx + (tnx / gLen) * slipDist, this.terrain.minX + 0.08, this.terrain.maxX - 0.08);
        ny = clamp(ny + (tny / gLen) * slipDist, this.terrain.minY + 0.08, this.terrain.maxY - 0.08);
      }
    }

    // Normal planner high-res 0.05m trench & step-height safety guard (active unless forcedDrive bypasses it)
    if (!forced && this.terrain.trenchSupport) {
      const nextInPatch = queryTrenchCell(this.terrain.trenchSupport, nx, ny) !== null;
      const nextHazard = nextInPatch
        ? queryTrenchPlanHazard(this.terrain.trenchSupport, nx, ny, radius, 0.08, curZForCheck)
        : null;
      const nextSegOk = this.segmentTrenchSafe(px, py, nx, ny, radius, 0.08, curZForCheck);
      const nextSafe = (!nextHazard || nextHazard.safe) && nextSegOk;

      const curInPatch = queryTrenchCell(this.terrain.trenchSupport, px, py) !== null;
      const curSafe =
        !curInPatch ? this.segmentTrenchSafe(px, py, px, py, radius, 0.06) :
        queryTrenchPlanHazard(this.terrain.trenchSupport, px, py, radius, 0.06, curZForCheck).safe;

      const noSafeGlobalPath =
        path.length === 0 &&
        (curInPatch || this.terrain.trenchSupport.siteGround) &&
        !this.segmentTrenchSafe(px, py, goalXY[0], goalXY[1], radius, 0.08, curZForCheck);

      const blockedByTrenchBarrier =
        (!nextSafe && curSafe) ||
        (noSafeGlobalPath && (navBlockedThisStep || travel < 1e-3));

      if (blockedByTrenchBarrier) {
        if (!nextSafe && curSafe) {
          nx = px;
          ny = py;
          travel = 0;
          if (!navBlockedThisStep) {
            this.snapshot.gateBlockCount++;
          }
        }
        this.trenchEdgeHoldSteps++;
      } else {
        this.trenchEdgeHoldSteps = 0;
      }

      const isPhysicallyStandstillAndSupported = Boolean(
        !this.trenchBody ||
          (!this.trenchBody.fellIntoTrench &&
            Math.hypot(this.trenchBody.vx, this.trenchBody.vy) < 0.05 &&
            Math.abs(this.trenchBody.vz) < 0.05 &&
            Math.abs(this.trenchBody.pitch) < 0.25 &&
            Math.abs(this.trenchBody.roll) < 0.25 &&
            (this.snapshot.trenchTelemetry?.staticallySupported ?? true))
      );

      if (
        this.trenchEdgeHoldSteps >= 12 &&
        isPhysicallyStandstillAndSupported &&
        this.snapshot.status === 'running'
      ) {
        this.snapshot.status = 'stopped_blocked';
        this.snapshot.outcome = 'stopped_blocked';
        this.snapshot.velocityMps = 0;
        this.snapshot.statusMessage =
          `沟沿/台阶安全护栏触发：前方存在无盖沟口、未知缺测或 >${TRENCH_STEP_CLIMB_LIMIT_M.toFixed(2)} m 实测台阶且连续无可行动作，已在安全姿态稳停（未跌落）`;
      }
    }

    // Unified continuous swept collision across substation, static terrain obstacles, and dynamic obstacles
    const contact = sweptCollision(this.terrain, this.snapshot.dynamicObstacles, px, py, nx, ny, radius, {
      dtSec: dt,
      bodyHeightM,
      allowEscapingOverlap: true,
    });
    if (contact) {
      if (!this.snapshot.inContact) {
        this.snapshot.contactEventCount++;
        this.snapshot.collisionCount++;
        this.snapshot.inContact = true;
      }
      this.snapshot.contactDurationSec += dt;
      this.snapshot.maxPenetrationM = Math.max(this.snapshot.maxPenetrationM, contact.penetrationM);
      this.snapshot.gateBlockCount++;

      if (contact.isStation || (forced && !contact.isDynamic && this.config.sceneId === 'indoor_kosmo1124')) {
        const fraction = Math.max(0, contact.fraction - 0.005 / Math.max(travel, 0.005));
        nx = px + (nx - px) * fraction;
        ny = py + (ny - py) * fraction;
        this.snapshot.status = 'stopped_blocked';
        this.snapshot.outcome = 'stopped_blocked';
        this.snapshot.statusMessage = `变电站${contact.label}阻挡，机器人已刹停，请重新规划`;
      } else {
        this.snapshot.statusMessage = `与${contact.label}发生物理接触（接触 ${this.snapshot.contactEventCount} 次 · 正在避让/重规划 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
        let blockedThisStep = false;
        if (contact.initialOverlap) {
          // Push gently outward along contact normal if safe, otherwise hold position
          const pushDist = Math.min(Math.max(0.02, contact.penetrationM + 0.004), robot.maxSpeedMps * dt);
          const ux = clamp(px + contact.normalX * pushDist, this.terrain.minX + 0.08, this.terrain.maxX - 0.08);
          const uy = clamp(py + contact.normalY * pushDist, this.terrain.minY + 0.08, this.terrain.maxY - 0.08);
          const pushBlocked = sweptCollision(
            this.terrain,
            this.snapshot.dynamicObstacles,
            px,
            py,
            ux,
            uy,
            radius,
            { dtSec: dt, bodyHeightM, allowEscapingOverlap: true }
          );
          if (!pushBlocked) {
            nx = ux;
            ny = uy;
          } else {
            nx = px;
            ny = py;
            blockedThisStep = true;
          }
        } else {
          const eps = 0.004;
          const safeFrac = Math.max(0, contact.fraction - eps / Math.max(travel, eps));
          const cx = px + (nx - px) * safeFrac;
          const cy = py + (ny - py) * safeFrac;
          const remDist = Math.max(0, (1 - safeFrac) * travel) * 0.72;
          const tx = -contact.normalY;
          const ty = contact.normalX;
          const goalVecX = goalXY[0] - cx;
          const goalVecY = goalXY[1] - cy;
          const slideSign =
            tx * goalVecX + ty * goalVecY >= 0
              ? 1
              : tx * Math.cos(desiredYaw) + ty * Math.sin(desiredYaw) >= 0
                ? 1
                : -1;
          const sx = clamp(cx + slideSign * tx * remDist, this.terrain.minX + 0.08, this.terrain.maxX - 0.08);
          const sy = clamp(cy + slideSign * ty * remDist, this.terrain.minY + 0.08, this.terrain.maxY - 0.08);
          const slideBlocked =
            remDist > 1e-4
              ? sweptCollision(this.terrain, this.snapshot.dynamicObstacles, cx, cy, sx, sy, radius, {
                  dtSec: dt,
                  bodyHeightM,
                  allowEscapingOverlap: true,
                })
              : null;
          if (!slideBlocked && remDist > 1e-4) {
            nx = sx;
            ny = sy;
            newYaw = wrapAngle(Math.atan2(ny - cy, nx - cx));
          } else {
            nx = cx;
            ny = cy;
            blockedThisStep = true;
            if (this.consecutiveBlocks + 1 === 2) {
              const replanned = this.planSlopeAwarePath([cx, cy], goalXY);
              if (replanned.length >= 2) {
                this.snapshot.plannedPath = replanned;
                this.waypointIdx = 1;
              }
            }
          }
        }
        if (blockedThisStep) {
          this.consecutiveBlocks++;
          if (this.consecutiveBlocks >= 10) {
            this.snapshot.status = 'stopped_blocked';
            this.snapshot.outcome = 'stopped_blocked';
            this.snapshot.statusMessage = `${contact.label}阻挡，已停靠（接触 ${this.snapshot.contactEventCount} 次 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
          }
        }
      }
    } else {
      this.snapshot.inContact = false;
    }

    // Advance dynamic obstacles after continuous relative sweep over dt, preventing dynamic bodies from tunneling into the robot
    for (const d of this.snapshot.dynamicObstacles) {
      if (!d.active) continue;
      const nextDx = d.x + d.vx * dt;
      const nextDy = d.y + d.vy * dt;
      const distAfter = Math.hypot(nx - nextDx, ny - nextDy);
      const minSep = d.radius + radius;
      if (distAfter < minSep) {
        if (!this.snapshot.inContact) {
          this.snapshot.contactEventCount++;
          this.snapshot.collisionCount++;
          this.snapshot.inContact = true;
        }
        this.snapshot.contactDurationSec += dt;
        if (this.snapshot.status === 'running') {
          this.snapshot.statusMessage = `与动态障碍发生物理接触（接触 ${this.snapshot.contactEventCount} 次 · 正在避让 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
        }
        // Push robot clear if static-free, otherwise yield/bounce dynamic obstacle so bodies never interpenetrate
        const ux = distAfter > 1e-6 ? (nx - nextDx) / distAfter : 0;
        const uy = distAfter > 1e-6 ? (ny - nextDy) / distAfter : 1;
        const need = minSep - distAfter + 0.005;
        const rx = clamp(nx + ux * need, this.terrain.minX + 0.08, this.terrain.maxX - 0.08);
        const ry = clamp(ny + uy * need, this.terrain.minY + 0.08, this.terrain.maxY - 0.08);
        const staticHit = sweptCollision(this.terrain, [], nx, ny, rx, ry, radius, {
          ignoreDynamic: true,
          bodyHeightM,
          allowEscapingOverlap: true,
        });
        if (!staticHit && need <= robot.maxSpeedMps * dt * 1.5) {
          nx = rx;
          ny = ry;
          d.x = nextDx;
          d.y = nextDy;
        } else {
          // Rigid contact bounce/stop for the dynamic obstacle rather than overlapping robot
          d.vx = -d.vx;
          d.vy = -d.vy;
        }
      } else {
        d.x = nextDx;
        d.y = nextDy;
      }
    }

    // Measure true geometric post-step penetration against static/dynamic obstacles (independent audit metric)
    const postOverlap = sweptCollision(this.terrain, this.snapshot.dynamicObstacles, nx, ny, nx, ny, radius, {
      dtSec: 0,
      bodyHeightM,
    });
    if (postOverlap && postOverlap.penetrationM > 1e-4) {
      if (!this.snapshot.inContact) {
        this.snapshot.contactEventCount++;
        this.snapshot.collisionCount++;
        this.snapshot.inContact = true;
      }
      this.snapshot.maxPenetrationM = Math.max(this.snapshot.maxPenetrationM, postOverlap.penetrationM);
      if (this.snapshot.status === 'running') {
        this.snapshot.statusMessage = `检测到${postOverlap.label}残留接触（接触 ${this.snapshot.contactEventCount} 次 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
      }
    }
    let nz: number;
    if (this.trenchBody && this.terrain.trenchSupport) {
      const effDist = Math.hypot(nx - px, ny - py);
      const cmdV = forced
        ? contact
          ? 0
          : forced.vMps
        : contact || this.snapshot.status !== 'running'
          ? 0
          : effDist / Math.max(1e-4, dt);
      const cmdW = forced ? forced.wRadps : wrapAngle(newYaw - pyaw) / Math.max(1e-4, dt);
      if (contact) {
        this.trenchBody.x = nx;
        this.trenchBody.y = ny;
        this.trenchBody.vx = 0;
        this.trenchBody.vy = 0;
      }
      const footEval = stepTrenchRigidBody(
        this.terrain.trenchSupport,
        this.terrain,
        this.config.robotId,
        this.trenchBody,
        cmdV,
        cmdW,
        dt
      );
      nx = clamp(this.trenchBody.x, this.terrain.minX + 0.08, this.terrain.maxX - 0.08);
      ny = clamp(this.trenchBody.y, this.terrain.minY + 0.08, this.terrain.maxY - 0.08);
      this.trenchBody.x = nx;
      this.trenchBody.y = ny;
      nz = this.trenchBody.z;
      newYaw = this.trenchBody.yaw;

      const telem = buildTrenchTelemetry(this.trenchBody, footEval);
      this.snapshot.physicsEngine = TRENCH_PHYSICS_ENGINE_ID;
      this.snapshot.poseAttitude = [this.trenchBody.roll, this.trenchBody.pitch];
      this.snapshot.verticalVelMps = this.trenchBody.vz;
      this.snapshot.trenchTelemetry = telem;

      if (
        this.trenchBody.stopReason === 'trench_fall_bottom_arrest' ||
        this.trenchBody.stopReason === 'trench_wall_blocked'
      ) {
        this.snapshot.status = 'stopped_blocked';
        this.snapshot.outcome = 'stopped_blocked';
        this.snapshot.statusMessage =
          `失稳坠入电缆沟并触底/碰壁停滞 (${this.trenchBody.stopReason} · 最低高程 ${telem.minZ.toFixed(3)} m · 最小竖速 ${telem.minVzMps.toFixed(2)} m/s · 首次触底 ${telem.firstBottomContactTimeSec ?? 'N/A'} s)`;
      } else if (this.trenchBody.stopReason === 'curb_step_blocked') {
        this.snapshot.status = 'stopped_blocked';
        this.snapshot.outcome = 'stopped_blocked';
        this.snapshot.statusMessage =
          `实测台阶高差超过 ${TRENCH_STEP_CLIMB_LIMIT_M.toFixed(2)} m 不可攀爬，已在路缘/沟壁前停滞 (curb_step_blocked · Z=${telem.minZ.toFixed(3)} m)`;
      }
    } else {
      nz = sampleTerrainHeight(this.terrain, nx, ny);
      this.snapshot.physicsEngine = 'kinematic_heightfield';
      this.snapshot.poseAttitude = [0, 0];
      this.snapshot.verticalVelMps = 0;
    }
    const stepDist = Math.hypot(nx - px, ny - py);

    // Update SLAM pose estimate: real 2D EKF+LiDAR backend vs synthetic drift telemetry
    let sx: number;
    let sy: number;
    let sz: number;
    let syaw: number;
    let ate: number;
    let rpe: number;
    const validScanPctNow = this.config.asyncLatencyNoise ? 98.4 + this.rand() * 1.6 : 100.0;

    if (slam.mode === 'real_backend') {
      if (!this.realSlamBackend) {
        this.realSlamBackend = new EkfOdomLidar2DBackend(this.terrain, [px, py, pyaw], {
          seed: (this.terrain.buildMeta.seed || 20261216) + 97,
        });
        if (this.blackoutWindow) {
          this.realSlamBackend.setBlackoutWindow(this.blackoutWindow[0], this.blackoutWindow[1]);
        }
      }
      const ekfStep = this.realSlamBackend.step({
        tSec: this.snapshot.simTimeSec + dt,
        dtSec: dt,
        nextGtPose: [nx, ny, newYaw],
        slopeDeg,
        asyncLatencyNoise: this.config.asyncLatencyNoise,
        validScanPct: validScanPctNow,
      });
      sx = ekfStep.poseEst[0];
      sy = ekfStep.poseEst[1];
      sz = sampleTerrainHeight(this.terrain, sx, sy);
      syaw = ekfStep.poseEst[2];
      ate = ekfStep.ateM;
      rpe = ekfStep.rpeM;
    } else {
      const noiseFactor =
        slam.noiseMultiplier *
        (this.config.asyncLatencyNoise ? 1.55 : 1.0) *
        (1 + (slopeDeg / 35) * slam.degradationSensitivity);

      const driftInc = slam.driftRatePerM * stepDist * noiseFactor * surface.slamNoiseMul;
      this.slamDriftX += this.randSigned() * driftInc * 1.45;
      this.slamDriftY += this.randSigned() * driftInc * 1.45;
      this.slamDriftYaw += this.randSigned() * 0.0025 * noiseFactor;

      // Periodic loop-closure / map-matching correction
      if (this.snapshot.stepCount % 25 === 0) {
        const pull = clamp(slam.loopClosureGain * 0.32, 0.04, 0.4);
        this.slamDriftX *= 1 - pull;
        this.slamDriftY *= 1 - pull;
      }

      sx = nx + this.slamDriftX;
      sy = ny + this.slamDriftY;
      sz = sampleTerrainHeight(this.terrain, sx, sy);
      syaw = wrapAngle(newYaw + this.slamDriftYaw);

      ate =
        Math.hypot(sx - nx, sy - ny) +
        slam.baselineAteM * (small ? 0.35 : 1.0) * (0.45 + 0.1 * this.rand());
      rpe = slam.rpeBaseM * noiseFactor * (0.8 + 0.4 * this.rand());
    }
    const clearance = clamp(
      robot.nominalClearanceM - surface.sinkageM - (slopeDeg > 18 ? 0.018 : 0.006) * this.rand(),
      0.14,
      0.85
    );

    this.snapshot.stepCount++;
    this.snapshot.simTimeSec += dt;
    this.snapshot.poseGt = [nx, ny, nz, newYaw];
    this.snapshot.poseSlam = [sx, sy, sz, syaw];
    this.snapshot.slamTelemetryMode = slam.mode;
    this.snapshot.velocityMps =
      contact || !dt || this.snapshot.status !== 'running' ? 0 : stepDist / dt;
    this.snapshot.currentSlopeDeg = sampleTerrainSlopeDeg(this.terrain, nx, ny);
    this.snapshot.groundClearanceM = clearance;
    this.snapshot.surfaceMaterialId = surface.id;
    this.snapshot.surfaceLabel = surface.label;
    this.snapshot.surfaceFriction = surface.friction;
    this.snapshot.surfaceSlipPct = Math.round(surface.slipFactor * 100);
    this.snapshot.surfaceSinkageM = surface.sinkageM;
    this.snapshot.canopyLightFactor = sampleCanopyLightFactor(this.terrain, nx, ny);
    this.snapshot.ateM = ate;
    this.snapshot.rpeM = rpe;
    this.snapshot.pathLengthM += stepDist;
    this.snapshot.remainingDistM = Math.hypot(goalXY[0] - nx, goalXY[1] - ny);
    this.snapshot.validScanPct = validScanPctNow;

    if (
      !this.headlessRollout &&
      (contact ||
        this.snapshot.stepCount % 2 === 0 ||
        Boolean(this.trenchBody?.fellIntoTrench) ||
        Math.abs(this.trenchBody?.vz ?? 0) > 0.15)
    ) {
      this.snapshot.gtPath.push([nx, ny, nz]);
      this.snapshot.slamPath.push([sx, sy, sz]);
      this.snapshot.rayHits = this.computeRayScan(nx, ny, newYaw);
    } else if (this.headlessRollout && this.snapshot.stepCount % 2 === 0) {
      this.snapshot.rayHits = this.computeRayScan(nx, ny, newYaw);
    }

    if (!this.headlessRollout && this.snapshot.stepCount % 3 === 0) {
      this.snapshot.telemetryHistory.push({
        step: this.snapshot.stepCount,
        ateM: Number(ate.toFixed(4)),
        rpeM: Number(rpe.toFixed(4)),
        clearanceM: Number(clearance.toFixed(4)),
      });
      if (this.snapshot.telemetryHistory.length > 80) {
        this.snapshot.telemetryHistory.shift();
      }
    }
  }

  public setSlamBlackoutWindow(startSec: number, endSec: number): void {
    this.blackoutWindow = [startSec, endSec];
    this.realSlamBackend?.setBlackoutWindow(startSec, endSec);
  }

  public getSlamTrajectoryLog(): SlamTrajectoryEntry[] {
    return this.realSlamBackend ? this.realSlamBackend.getTrajectoryLog() : [];
  }

  public getSlamMetricsSummary(): SlamMetricsSummary | null {
    return this.realSlamBackend ? computeAteRpe(this.realSlamBackend.getTrajectoryLog()) : null;
  }

  public getStepActionTrace() {
    return this.stepActionTrace;
  }

  public comparePoliciesPairedRollout(
    routes: TaskRoute[],
    basePolicy: {
      marginBonusM: number;
      reviewCadence: number;
      speedBonusMps: number;
      guardRules: GuardRule[];
      policySource?: 'ts_demo_template' | 'python_export';
      policyHash?: string;
    },
    candPolicy: {
      marginBonusM: number;
      reviewCadence: number;
      speedBonusMps: number;
      guardRules: GuardRule[];
      policySource?: 'ts_demo_template' | 'python_export';
      policyHash?: string;
    }
  ): {
    baseEval: {
      meanSpl: number;
      successRate: number;
      collisions: number;
      contactEvents: number;
      meanSimTimeSec: number;
      totalSteps: number;
      routesEvaluated: number;
      ruleFireCounts: Record<string, number>;
    };
    candEval: {
      meanSpl: number;
      successRate: number;
      collisions: number;
      contactEvents: number;
      meanSimTimeSec: number;
      totalSteps: number;
      routesEvaluated: number;
      ruleFireCounts: Record<string, number>;
    };
    actionDiffCount: number;
    firstActionDiff: {
      routeId: string;
      step: number;
      activePredicates: string[];
      baselineAction: string;
      candidateAction: string;
    } | null;
  } {
    const baseEval = this.evaluateSplitByRollout(routes, basePolicy, true);
    const candEval = this.evaluateSplitByRollout(routes, candPolicy, true);
    let actionDiffCount = 0;
    let firstActionDiff: {
      routeId: string;
      step: number;
      activePredicates: string[];
      baselineAction: string;
      candidateAction: string;
    } | null = null;

    for (let ri = 0; ri < routes.length; ri++) {
      const bTr = baseEval.routeTraces[ri] ?? [];
      const cTr = candEval.routeTraces[ri] ?? [];
      // Only paired, finite controls count. A label, replan flag or longer trace is not a control change.
      const nSteps = Math.min(bTr.length, cTr.length);
      for (let si = 0; si < nSteps; si++) {
        const a=bTr[si], b=cTr[si];
        if (a.step!==b.step || ![a.v,a.w,b.v,b.w].every(Number.isFinite)) {
          throw new Error('RSI 控制轨迹无效或步号未对齐');
        }
        if (Math.abs(a.v-b.v)>1e-6 || Math.abs(a.w-b.w)>1e-6) {
          const ba = a.actionSig, ca = b.actionSig;
          actionDiffCount++;
          if (!firstActionDiff) {
            const preds = cTr[si]?.activePredicates ?? bTr[si]?.activePredicates ?? [];
            firstActionDiff = {
              routeId: routes[ri].route_id,
              step: a.step,
              activePredicates: preds,
              baselineAction: ba,
              candidateAction: ca,
            };
          }
        }
      }
    }

    return {
      baseEval: {
        meanSpl: baseEval.meanSpl,
        successRate: baseEval.successRate,
        collisions: baseEval.collisions,
        contactEvents: baseEval.contactEvents,
        meanSimTimeSec: baseEval.meanSimTimeSec,
        totalSteps: baseEval.totalSteps,
        routesEvaluated: baseEval.routesEvaluated,
        ruleFireCounts: baseEval.ruleFireCounts,
      },
      candEval: {
        meanSpl: candEval.meanSpl,
        successRate: candEval.successRate,
        collisions: candEval.collisions,
        contactEvents: candEval.contactEvents,
        meanSimTimeSec: candEval.meanSimTimeSec,
        totalSteps: candEval.totalSteps,
        routesEvaluated: candEval.routesEvaluated,
        ruleFireCounts: candEval.ruleFireCounts,
      },
      actionDiffCount,
      firstActionDiff,
    };
  }

  private evaluateSplitByRollout(
    routes: TaskRoute[],
    policy: {
      marginBonusM: number;
      reviewCadence: number;
      speedBonusMps: number;
      guardRules: GuardRule[];
      policySource?: 'ts_demo_template' | 'python_export';
      policyHash?: string;
    },
    collectTrace = false
  ): {
    meanSpl: number;
    successRate: number;
    collisions: number;
    contactEvents: number;
    meanSimTimeSec: number;
    totalSteps: number;
    routesEvaluated: number;
    ruleFireCounts: Record<string, number>;
    routeTraces: Array<
      Array<{
        step: number;
        activePredicates: string[];
        firedRules: string[];
        actionSig: string;
        v: number;
        w: number;
      }>
    >;
  } {
    let splSum = 0;
    let successCount = 0;
    let totalCollisions = 0;
    let totalContactEvents = 0;
    let simTimeSum = 0;
    let totalSteps = 0;
    const ruleFireCounts: Record<string, number> = {};
    const routeTraces: Array<
      Array<{
        step: number;
        activePredicates: string[];
        firedRules: string[];
        actionSig: string;
        v: number;
        w: number;
      }>
    > = [];
    const robot = ROBOT_PROFILES[this.config.robotId];
    const dtRollout = 0.2;

    for (const r of routes) {
      const padM = this.terrain.isSmall3dgs ? 6 : 55;
      const rxMin = Math.min(r.start_xyz[0], r.goal_xyz[0]) - padM;
      const rxMax = Math.max(r.start_xyz[0], r.goal_xyz[0]) + padM;
      const ryMin = Math.min(r.start_xyz[1], r.goal_xyz[1]) - padM;
      const ryMax = Math.max(r.start_xyz[1], r.goal_xyz[1]) + padM;
      const localTerrain: TerrainData =
        this.terrain.obstacles.length > 200
          ? {
              ...this.terrain,
              obstacles: this.terrain.obstacles.filter(
                (o) =>
                  o.x + o.radius >= rxMin &&
                  o.x - o.radius <= rxMax &&
                  o.y + o.radius >= ryMin &&
                  o.y - o.radius <= ryMax
              ),
            }
          : this.terrain;
      const rolloutCfg: SimConfig = {
        ...this.config,
        underlyingModules: this.config.underlyingModules
          ? {
              ...this.config.underlyingModules,
              mechanisms: { ...this.config.underlyingModules.mechanisms },
            }
          : undefined,
        routeId: r.route_id,
        customGoal: null,
        speedMultiplier: 1.0,
      };
      const sim = new RsiSimulationEngine(localTerrain, rolloutCfg, {
        headlessRollout: true,
        recordStepTrace: collectTrace,
      });
      sim.applyPolicyParams({...policy,profile:this.policyProfile});
      sim.start();
      const maxSteps = computeFairRouteBudget(r, robot, this.terrain, dtRollout);
      for (let i = 0; i < maxSteps && sim.getSnapshot().status === 'running'; i++) {
        sim.step(dtRollout);
      }
      if (sim.getSnapshot().status === 'running') {
        sim.markTimeout();
      }
      const s = sim.getSnapshot();
      const arrived = s.outcome === 'arrived_clean' && s.collisionCount === 0 && s.contactEventCount === 0;
      if (arrived) {
        successCount++;
        splSum += s.spl;
      }
      totalCollisions += s.collisionCount;
      totalContactEvents += s.contactEventCount;
      simTimeSum += s.simTimeSec;
      totalSteps += s.stepCount;
      const rCounts = s.rsiNavState.ruleFireCounts ?? {};
      for (const [k, v] of Object.entries(rCounts)) {
        ruleFireCounts[k] = (ruleFireCounts[k] ?? 0) + v;
      }
      if (collectTrace) {
        routeTraces.push(sim.getStepActionTrace());
      }
    }

    const n = Math.max(1, routes.length);
    return {
      meanSpl: splSum / n,
      successRate: successCount / n,
      collisions: totalCollisions,
      contactEvents: totalContactEvents,
      meanSimTimeSec: simTimeSum / n,
      totalSteps,
      routesEvaluated: routes.length,
      ruleFireCounts,
      routeTraces,
    };
  }

  // Outer-loop RSI candidate evaluation via real closed-loop trajectory rollouts on dev & protection splits
  public triggerRsiGeneration(opts?: {
    proposalType?: 'symbolic_rule' | 'param_tuning';
  }): RsiGenerationRecord {
    const genNum = this.snapshot.rsiLedger.length;
    const { dev, protection } = this.terrain.tasks.splits;

    // Candidate parameter / rule mutation adapted to the optional RSI underlying module
    const effectiveMods = this.getEffectiveUnderlyingModules();
    const rsiEnabled = this.getRsiNavEnabled() && effectiveMods.controllerId !== 'baseline_astar';
    const moduleId = this.getRsiNavModuleId();
    const proposalType: 'symbolic_rule' | 'param_tuning' | 'ts_demo_template' =
      rsiEnabled && effectiveMods.mechanisms.symbolicRules
        ? opts?.proposalType ?? 'symbolic_rule'
        : 'param_tuning';
    let candLabel = '';
    let candMarginDelta = 0;
    let candCadenceDelta = 0;
    let candSpeedDelta = 0;
    let proposedRule: GuardRule | null = null;
    let isCegisRepairStep = false;

    if (!rsiEnabled) {
      const candidates = [
        {
          label: `C${genNum}: 复核节奏 ×1.18 + 净空裕度 +0.08m`,
          marginDelta: 0.08,
          cadenceDelta: 0.18,
          speedDelta: 0,
        },
        {
          label: `C${genNum}: 激进缩短绕行半径 (裕度 -0.10m)`,
          marginDelta: -0.1,
          cadenceDelta: -0.12,
          speedDelta: 0,
        },
        {
          label: `C${genNum}: 观察方向掠射保护 + 门控同步增强`,
          marginDelta: 0.06,
          cadenceDelta: 0.25,
          speedDelta: 0,
        },
      ];
      const c = candidates[(genNum - 1) % candidates.length];
      candLabel = c.label;
      candMarginDelta = c.marginDelta;
      candCadenceDelta = c.cadenceDelta;
      candSpeedDelta = c.speedDelta;
    } else if (moduleId === 'guarded_pursuit') {
      const candidates = [
        {
          label: `GP-C${genNum}: 异步门控提速 +0.12m/s + 滑行弧净空 +0.04m`,
          marginDelta: 0.04,
          cadenceDelta: 0.15,
          speedDelta: 0.12,
        },
        {
          label: `GP-C${genNum}: 激进巡航提速 +0.25m/s (净空 -0.12m)`,
          marginDelta: -0.12,
          cadenceDelta: -0.1,
          speedDelta: 0.25,
        },
        {
          label: `GP-C${genNum}: 动态障记忆撤回优化 + 稳健提速 +0.08m/s`,
          marginDelta: 0.03,
          cadenceDelta: 0.18,
          speedDelta: 0.08,
        },
      ];
      const c = candidates[(genNum - 1) % candidates.length];
      candLabel = c.label;
      candMarginDelta = c.marginDelta;
      candCadenceDelta = c.cadenceDelta;
      candSpeedDelta = c.speedDelta;
    } else if (moduleId === 'guarded_arc') {
      const candidates = [
        {
          label: `Arc-C${genNum}: 弧线扫掠裕度 +0.05m + 巡航提速 +0.12m/s`,
          marginDelta: 0.05,
          cadenceDelta: 0.12,
          speedDelta: 0.12,
        },
        {
          label: `Arc-C${genNum}: 激进缩减弧线裕度 (-0.14m)`,
          marginDelta: -0.14,
          cadenceDelta: -0.08,
          speedDelta: 0.2,
        },
        {
          label: `Arc-C${genNum}: 紧窄廊道双速弧线采样 +0.04m`,
          marginDelta: 0.04,
          cadenceDelta: 0.16,
          speedDelta: 0.1,
        },
      ];
      const c = candidates[(genNum - 1) % candidates.length];
      candLabel = c.label;
      candMarginDelta = c.marginDelta;
      candCadenceDelta = c.cadenceDelta;
      candSpeedDelta = c.speedDelta;
    } else if (moduleId === 'regime_cegis_54d') {
      if (this.pendingCegisRepair) {
        isCegisRepairStep = true;
        candLabel = `CEGIS-Repair#${this.cegisRepairCount + 1}: 反例定位 regime:tight → 弧线安全修复 +0.06m`;
        candMarginDelta = 0.06;
        candCadenceDelta = 0.16;
        candSpeedDelta = 0.1;
      } else {
        const candidates = [
          {
            label: `54D-E1 C${genNum}: regime:open 提速 +0.14m/s + tight 切 GuardedArc`,
            marginDelta: 0.04,
            cadenceDelta: 0.14,
            speedDelta: 0.14,
          },
          {
            label: `54D-TPE C${genNum}: 激进跨 Regime 压缩净空 (-0.14m)`,
            marginDelta: -0.14,
            cadenceDelta: -0.12,
            speedDelta: 0.22,
          },
          {
            label: `54D-E1 C${genNum}: regime:dropout 统计可通行门控 +0.05m`,
            marginDelta: 0.05,
            cadenceDelta: 0.18,
            speedDelta: 0.09,
          },
        ];
        const c = candidates[(genNum - 1) % candidates.length];
        candLabel = c.label;
        candMarginDelta = c.marginDelta;
        candCadenceDelta = c.cadenceDelta;
        candSpeedDelta = c.speedDelta;
      }
    } else if (proposalType === 'param_tuning') {
      const c = PARAM_TUNING_CANDIDATES[(genNum - 1) % PARAM_TUNING_CANDIDATES.length];
      candLabel = `Sym56-Param-G${genNum} [TS 演示模式]: ${c.label}`;
      candMarginDelta = c.marginDelta;
      candCadenceDelta = c.cadenceDelta;
      candSpeedDelta = c.speedDelta;
      proposedRule = null;
    } else {
      const c = SYMBOLIC_CANDIDATE_RULES[(genNum - 1) % SYMBOLIC_CANDIDATE_RULES.length];
      candLabel = `Sym56-Rule-G${genNum} [TS 演示模式]: ${c.label}`;
      candMarginDelta = 0;
      candCadenceDelta = 0;
      candSpeedDelta = 0;
      proposedRule = { ...c.rule };
    }

    const basePolicy = {
      marginBonusM: this.activeMarginBonusM,
      reviewCadence: this.activeReviewCadence,
      speedBonusMps: this.activeSpeedBonusMps,
      guardRules: this.activeGuardRules,
      policySource: this.policySource,
      policyHash: hashPolicySpec({
        marginBonusM: this.activeMarginBonusM,
        reviewCadence: this.activeReviewCadence,
        speedBonusMps: this.activeSpeedBonusMps,
        guardRules: this.activeGuardRules,
      }),
    };
    const baseKey = JSON.stringify({
      scene: this.terrain.sceneId,
      robot: this.config.robotId,
      slam: this.config.slamId,
      map: this.config.mappingId,
      rsiOn: rsiEnabled,
      rsiMod: moduleId,
      underlying: effectiveMods,
      lat: this.config.asyncLatencyNoise,
      dyn: this.config.dynamicObstacles,
      basePolicy,
    });

    if (!this.cachedBaseEval || this.cachedBaseEvalKey !== baseKey) {
      this.cachedBaseEval = {
        dev: this.evaluateSplitByRollout(dev, basePolicy),
        protection: this.evaluateSplitByRollout(protection, basePolicy),
      };
      this.cachedBaseEvalKey = baseKey;
    }
    const baseDev = this.cachedBaseEval.dev;
    const baseProt = this.cachedBaseEval.protection;

    const candMargin = this.activeMarginBonusM + candMarginDelta;
    const candCadence = this.activeReviewCadence + candCadenceDelta;
    const candSpeedBonus = clamp(this.activeSpeedBonusMps + candSpeedDelta, -0.25, 0.45);
    const candRules = proposedRule
      ? this.activeGuardRules.some(
          (r) => r.predicate === proposedRule!.predicate && r.action === proposedRule!.action
        )
        ? this.activeGuardRules
        : [...this.activeGuardRules, proposedRule]
      : this.activeGuardRules;

    const candHash = hashPolicySpec({
      marginBonusM: candMargin,
      reviewCadence: candCadence,
      speedBonusMps: candSpeedBonus,
      guardRules: candRules,
    });
    const candPolicy = {
      marginBonusM: candMargin,
      reviewCadence: candCadence,
      speedBonusMps: candSpeedBonus,
      guardRules: candRules,
      policySource: this.policySource,
      policyHash: candHash,
    };

    let candDev: {
      meanSpl: number;
      successRate: number;
      collisions: number;
      contactEvents: number;
      meanSimTimeSec: number;
      totalSteps: number;
      routesEvaluated: number;
      ruleFireCounts: Record<string, number>;
    };
    let candProt: typeof candDev;
    let actionDiffCount = 0;
    let firstActionDiff: {
      routeId: string;
      step: number;
      activePredicates: string[];
      baselineAction: string;
      candidateAction: string;
    } | null = null;

    if (proposedRule) {
      const devPaired = this.comparePoliciesPairedRollout(dev, basePolicy, candPolicy);
      const protPaired = this.comparePoliciesPairedRollout(protection, basePolicy, candPolicy);
      candDev = devPaired.candEval;
      candProt = protPaired.candEval;
      actionDiffCount = devPaired.actionDiffCount + protPaired.actionDiffCount;
      firstActionDiff = devPaired.firstActionDiff ?? protPaired.firstActionDiff;
    } else {
      candDev = this.evaluateSplitByRollout(dev, candPolicy, false);
      candProt = this.evaluateSplitByRollout(protection, candPolicy, false);
    }

    const combinedFireCounts: Record<string, number> = { ...candDev.ruleFireCounts };
    for (const [k, v] of Object.entries(candProt.ruleFireCounts)) {
      combinedFireCounts[k] = (combinedFireCounts[k] ?? 0) + v;
    }
    const proposedRuleKey = proposedRule
      ? `${proposedRule.predicate} → ${proposedRule.action}`
      : '';
    const proposedFireCount = proposedRuleKey ? combinedFireCounts[proposedRuleKey] ?? 0 : 0;

    const devDelta = candDev.meanSpl - baseDev.meanSpl;
    const protDelta = candProt.meanSpl - baseProt.meanSpl;
    const devDeltaTimeSec = candDev.meanSimTimeSec - baseDev.meanSimTimeSec;
    const protDeltaTimeSec = candProt.meanSimTimeSec - baseProt.meanSimTimeSec;
    const totalRolloutRoutes = candDev.routesEvaluated + candProt.routesEvaluated;
    const totalRolloutSteps = candDev.totalSteps + candProt.totalSteps;

    // Dual-set zero-regression protection gate evaluated strictly on real rollout trajectories:
    const passesSafety =
      candProt.collisions === 0 &&
      candDev.collisions === 0 &&
      candProt.contactEvents <= baseProt.contactEvents &&
      candDev.contactEvents <= baseDev.contactEvents &&
      candProt.successRate >= baseProt.successRate - 1e-6 &&
      candDev.successRate >= baseDev.successRate - 1e-6;
    const passesZeroRegression =
      protDelta >= -0.0005 && (protDeltaTimeSec <= 0.25 || protDelta > 0.0005);
    const passesMechanismCheck =
      !proposedRule || (proposedFireCount > 0 && actionDiffCount > 0);
    const improvesDev =
      devDelta > 0.0005 ||
      candDev.successRate > baseDev.successRate + 1e-6 ||
      candDev.collisions < baseDev.collisions ||
      candDev.contactEvents < baseDev.contactEvents ||
      (devDelta >= -0.0005 && devDeltaTimeSec < -0.15);
    const promoted =
      passesSafety && passesZeroRegression && passesMechanismCheck && improvesDev;

    let reason = '';
    if (promoted) {
      this.activeMarginBonusM = candMargin;
      this.activeReviewCadence = candCadence;
      this.activeSpeedBonusMps = candSpeedBonus;
      this.policyHash = candHash;
      if (isCegisRepairStep) {
        this.cegisRepairCount++;
        this.pendingCegisRepair = false;
      }
      if (proposedRule) {
        this.activeGuardRules = candRules;
      }
      this.cachedBaseEval = { dev: candDev, protection: candProt };
      this.cachedBaseEvalKey = JSON.stringify({
        scene: this.terrain.sceneId,
        robot: this.config.robotId,
        slam: this.config.slamId,
        map: this.config.mappingId,
        rsiOn: rsiEnabled,
        rsiMod: moduleId,
        underlying: effectiveMods,
        lat: this.config.asyncLatencyNoise,
        dyn: this.config.dynamicObstacles,
        basePolicy: candPolicy,
      });
      this.snapshot.activePolicyVersion = `v${genNum} (${candLabel.split(':')[0]})`;
      this.policyVersions.set(genNum, {
        versionLabel: this.snapshot.activePolicyVersion,
        marginBonusM: this.activeMarginBonusM,
        reviewCadence: this.activeReviewCadence,
        speedBonusMps: this.activeSpeedBonusMps,
        guardRules: this.activeGuardRules.map((r) => ({ ...r })),
        policyHash: this.policyHash,
      });
      reason = proposedRule
        ? `实测重放 ${totalRolloutRoutes} 条轨迹 (${totalRolloutSteps} 步) 同速规则通过双集门控，规则 ${proposedRuleKey} 命中 ${proposedFireCount} 次、线速度或角速度变化 ${actionDiffCount} 步 (Δt ${devDeltaTimeSec.toFixed(2)}s)`
        : isCegisRepairStep
          ? `CEGIS 反例修复经 ${totalRolloutRoutes} 条轨迹闭环验证通过 (Dev SR ${(candDev.successRate * 100).toFixed(0)}% · Δt ${devDeltaTimeSec.toFixed(2)}s)`
          : `经 ${totalRolloutRoutes} 条真实轨迹闭环重放通过双集零退化门 (Dev ΔSPL ${devDelta >= 0 ? '+' : ''}${devDelta.toFixed(4)} · Δt ${devDeltaTimeSec.toFixed(2)}s)`;
    } else if (!passesSafety) {
      if (rsiEnabled && (effectiveMods.mechanisms.cegisRepair || effectiveMods.mechanisms.symbolicRules)) {
        this.cegisCounterexampleCount++;
        if (effectiveMods.mechanisms.cegisRepair && !effectiveMods.mechanisms.symbolicRules) {
          this.pendingCegisRepair = true;
          this.lineageRollbackCount++;
        }
      }
      reason = `真实重放 ${totalRolloutRoutes} 条轨迹未通过零碰撞/安全门 (Dev 碰撞 ${candDev.collisions} · Prot 碰撞 ${candProt.collisions} vs 基线 ${baseProt.collisions})`;
    } else if (!passesMechanismCheck) {
      reason = `untriggered: 同速规则 ${proposedRuleKey} 命中 ${proposedFireCount} 次、线速度或角速度变化 ${actionDiffCount} 步，未触发真实机制作用，拒绝无效晋升`;
    } else if (!passesZeroRegression) {
      if (rsiEnabled && effectiveMods.mechanisms.cegisRepair && !effectiveMods.mechanisms.symbolicRules) {
        this.cegisCounterexampleCount++;
        this.pendingCegisRepair = true;
        this.lineageRollbackCount++;
      }
      reason = `实测 Protection 集退化 (ΔSPL ${protDelta >= 0 ? '+' : ''}${protDelta.toFixed(4)} · Δt ${protDeltaTimeSec >= 0 ? '+' : ''}${protDeltaTimeSec.toFixed(2)}s)，零退化门拒绝`;
    } else {
      if (rsiEnabled && effectiveMods.mechanisms.cegisRepair && !effectiveMods.mechanisms.symbolicRules) {
        this.cegisCounterexampleCount++;
        this.pendingCegisRepair = true;
        this.lineageRollbackCount++;
      }
      reason = `经 ${totalRolloutRoutes} 条真实轨迹闭环重放，Dev 集无净收益 (ΔSPL ${devDelta >= 0 ? '+' : ''}${devDelta.toFixed(4)} · Δt ${devDeltaTimeSec >= 0 ? '+' : ''}${devDeltaTimeSec.toFixed(2)}s)，保留当前基线`;
    }

    this.snapshot.rsiNavState = {
      ...this.snapshot.rsiNavState,
      activeGuardRules: effectiveMods.mechanisms.symbolicRules
        ? this.activeGuardRules.map((r) => ({ ...r }))
        : [],
      cegisCounterexampleCount: this.cegisCounterexampleCount,
      cegisRepairCount: this.cegisRepairCount,
      lineageRollbackCount: this.lineageRollbackCount,
      policySource: this.policySource,
      policyHash: this.policyHash || basePolicy.policyHash,
      exportedPolicyMeta: this.exportedPolicyMeta,
      ruleFireCounts: combinedFireCounts,
    };

    const policyDiff: PolicyDiffSummary = {
      marginBefore: Number(basePolicy.marginBonusM.toFixed(3)),
      marginAfter: Number(candMargin.toFixed(3)),
      cadenceBefore: Number(basePolicy.reviewCadence.toFixed(3)),
      cadenceAfter: Number(candCadence.toFixed(3)),
      speedBefore: Number(basePolicy.speedBonusMps.toFixed(3)),
      speedAfter: Number(candSpeedBonus.toFixed(3)),
      addedRule: proposedRule ? `${proposedRule.predicate} → ${proposedRule.action}` : null,
    };

    const record: RsiGenerationRecord = {
      generation: genNum,
      timestamp: new Date().toLocaleTimeString('zh-CN', { hour12: false }),
      candidateLabel: candLabel,
      versionAfter: this.snapshot.activePolicyVersion,
      proposalType,
      evalMode: 'closed_loop_rollout',
      rolloutRoutes: totalRolloutRoutes,
      rolloutSteps: totalRolloutSteps,
      devMeanSpl: Number(candDev.meanSpl.toFixed(4)),
      protectionMeanSpl: Number(candProt.meanSpl.toFixed(4)),
      baselineDevMeanSpl: Number(baseDev.meanSpl.toFixed(4)),
      baselineProtectionMeanSpl: Number(baseProt.meanSpl.toFixed(4)),
      devSuccessRate: Number(candDev.successRate.toFixed(4)),
      protectionSuccessRate: Number(candProt.successRate.toFixed(4)),
      baselineDevSuccessRate: Number(baseDev.successRate.toFixed(4)),
      baselineProtectionSuccessRate: Number(baseProt.successRate.toFixed(4)),
      devDeltaTimeSec: Number(devDeltaTimeSec.toFixed(2)),
      devDeltaSpl: Number(devDelta.toFixed(4)),
      protectionDeltaSpl: Number(protDelta.toFixed(4)),
      devCollisions: candDev.collisions,
      protectionCollisions: candProt.collisions,
      baselineDevCollisions: baseDev.collisions,
      baselineProtectionCollisions: baseProt.collisions,
      ruleFireCounts: combinedFireCounts,
      actionDiffCount,
      firstActionDiff,
      policyHash: candHash,
      parentHash: basePolicy.policyHash,
      policyDiff,
      status: promoted ? 'PROMOTED' : 'REJECTED',
      reason,
    };

    this.snapshot.rsiLedger = [...this.snapshot.rsiLedger, record];
    this.snapshot.statusMessage = promoted
      ? `RSI Gen ${genNum} 闭环重放晋升 (${totalRolloutRoutes} 轨/${totalRolloutSteps} 步 · ΔSPL ${devDelta >= 0 ? '+' : ''}${devDelta.toFixed(4)} · Δt ${devDeltaTimeSec.toFixed(2)}s)`
      : `RSI Gen ${genNum} 闭环重放被双集门拦截 (${totalRolloutRoutes} 轨/${totalRolloutSteps} 步)，保持 ${this.snapshot.activePolicyVersion}`;

    return record;
  }

  public getCheckoutableGenerations(): number[] {
    return Array.from(this.policyVersions.keys()).sort((a, b) => a - b);
  }

  public checkoutPolicyVersion(generation: number): boolean {
    const snap = this.policyVersions.get(generation);
    if (!snap) return false;
    this.activeMarginBonusM = snap.marginBonusM;
    this.activeReviewCadence = snap.reviewCadence;
    this.activeSpeedBonusMps = snap.speedBonusMps;
    this.activeGuardRules = snap.guardRules.map((r) => ({ ...r }));
    this.policyHash = snap.policyHash;
    this.snapshot.activePolicyVersion = snap.versionLabel;
    this.invalidateRolloutCache();
    this.snapshot.rsiNavState = {
      ...this.snapshot.rsiNavState,
      activeGuardRules: this.getEffectiveUnderlyingModules().mechanisms.symbolicRules
        ? this.activeGuardRules.map((r) => ({ ...r }))
        : [],
      policyHash: this.policyHash,
    };
    this.snapshot.statusMessage = `已切换至策略版本 ${snap.versionLabel} (裕度 ${snap.marginBonusM >= 0 ? '+' : ''}${snap.marginBonusM.toFixed(2)}m · 提速 ${snap.speedBonusMps >= 0 ? '+' : ''}${snap.speedBonusMps.toFixed(2)}m/s · ${snap.guardRules.length} 规则)`;
    this.resetSimulation();
    return true;
  }

  public buildLlmEvolutionContext(): Record<string, unknown> {
    const effectiveMods = this.getEffectiveUnderlyingModules();
    const rsiEnabled = this.getRsiNavEnabled() && effectiveMods.controllerId !== 'baseline_astar';
    const sceneMeta = SCENE_PROFILES[this.terrain.sceneId];
    const baseEval = this.cachedBaseEval;
    const negativeLessons = this.snapshot.rsiLedger
      .slice(-8)
      .filter((r) => r.generation > 0)
      .map((r) => ({
        generation: r.generation,
        label: r.candidateLabel,
        status: r.status,
        devDeltaSpl: r.devDeltaSpl,
        protectionDeltaSpl: r.protectionDeltaSpl,
        devDeltaTimeSec: r.devDeltaTimeSec ?? 0,
        reason: r.reason,
      }));

    return {
      sceneId: this.terrain.sceneId,
      sceneName: sceneMeta?.shortName ?? this.terrain.sceneId,
      moduleId: this.getRsiNavModuleId(),
      robotId: this.config.robotId,
      slamId: this.config.slamId,
      asyncLatencyNoise: this.config.asyncLatencyNoise,
      dynamicObstacles: this.config.dynamicObstacles,
      currentVersion: this.snapshot.activePolicyVersion,
      generation: this.snapshot.rsiLedger.length,
      symbolicRulesEnabled: Boolean(rsiEnabled && effectiveMods.mechanisms.symbolicRules),
      activePolicy: {
        marginBonusM: Number(this.activeMarginBonusM.toFixed(3)),
        reviewCadence: Number(this.activeReviewCadence.toFixed(3)),
        speedBonusMps: Number(this.activeSpeedBonusMps.toFixed(3)),
        guardRules: this.activeGuardRules.map((r) => ({ ...r })),
      },
      baselineMetrics: baseEval
        ? {
            devMeanSpl: Number(baseEval.dev.meanSpl.toFixed(4)),
            devSuccessRate: Number(baseEval.dev.successRate.toFixed(4)),
            devCollisions: baseEval.dev.collisions,
            devMeanSimTimeSec: Number(baseEval.dev.meanSimTimeSec.toFixed(2)),
            protMeanSpl: Number(baseEval.protection.meanSpl.toFixed(4)),
            protSuccessRate: Number(baseEval.protection.successRate.toFixed(4)),
            protCollisions: baseEval.protection.collisions,
          }
        : null,
      negativeLessons,
      allowedPredicates: [
        'occluded_cue',
        'tight_clearance',
        'noisy_scan',
        'contact_loss_seen',
        'recent_blocks',
        'blackout_active',
        'recovery_mode',
        'open_corridor',
      ],
      allowedActions: [
        'route:guarded_arc',
        'route:guarded_pursuit',
        'stat_trav:0.40',
        'stat_trav:0.55',
        'arc_margin:0.38',
        'arc_margin:0.45',
        'cruise_speed:0.80',
        'cruise_speed:1.40',
        'bypass_replan:on',
        'extended_survey:on',
      ],
    };
  }

  public evaluateLlmProposal(input: LlmProposalInput): RsiGenerationRecord {
    const genNum = this.snapshot.rsiLedger.length;
    const { dev, protection } = this.terrain.tasks.splits;
    const effectiveMods = this.getEffectiveUnderlyingModules();
    const rsiEnabled = this.getRsiNavEnabled() && effectiveMods.controllerId !== 'baseline_astar';
    const moduleId = this.getRsiNavModuleId();

    const proposedRule: GuardRule | null =
      input.proposalType === 'symbolic_rule' && input.rule ? { ...input.rule } : null;
    const candMarginDelta = proposedRule ? 0 : clamp(input.marginDelta, -0.12, 0.12);
    const candCadenceDelta = proposedRule ? 0 : clamp(input.cadenceDelta, -0.15, 0.3);
    const candSpeedDelta = proposedRule ? 0 : clamp(input.speedDelta, -0.2, 0.25);

    const modelTag = input.meta?.model || 'llm';
    const candLabel = `[${modelTag}] ${input.label}`;

    const basePolicy = {
      marginBonusM: this.activeMarginBonusM,
      reviewCadence: this.activeReviewCadence,
      speedBonusMps: this.activeSpeedBonusMps,
      guardRules: this.activeGuardRules,
      policySource: this.policySource,
      policyHash: hashPolicySpec({
        marginBonusM: this.activeMarginBonusM,
        reviewCadence: this.activeReviewCadence,
        speedBonusMps: this.activeSpeedBonusMps,
        guardRules: this.activeGuardRules,
      }),
    };
    const baseKey = JSON.stringify({
      scene: this.terrain.sceneId,
      robot: this.config.robotId,
      slam: this.config.slamId,
      map: this.config.mappingId,
      rsiOn: rsiEnabled,
      rsiMod: moduleId,
      underlying: effectiveMods,
      lat: this.config.asyncLatencyNoise,
      dyn: this.config.dynamicObstacles,
      basePolicy,
    });

    if (!this.cachedBaseEval || this.cachedBaseEvalKey !== baseKey) {
      this.cachedBaseEval = {
        dev: this.evaluateSplitByRollout(dev, basePolicy),
        protection: this.evaluateSplitByRollout(protection, basePolicy),
      };
      this.cachedBaseEvalKey = baseKey;
    }
    const baseDev = this.cachedBaseEval.dev;
    const baseProt = this.cachedBaseEval.protection;

    const candMargin = this.activeMarginBonusM + candMarginDelta;
    const candCadence = clamp(this.activeReviewCadence + candCadenceDelta, 0.4, 2.5);
    const candSpeedBonus = clamp(this.activeSpeedBonusMps + candSpeedDelta, -0.25, 0.45);
    const candRules = proposedRule
      ? this.activeGuardRules.some(
          (r) => r.predicate === proposedRule.predicate && r.action === proposedRule.action
        )
        ? this.activeGuardRules
        : [...this.activeGuardRules, proposedRule]
      : this.activeGuardRules;

    const candHash = hashPolicySpec({
      marginBonusM: candMargin,
      reviewCadence: candCadence,
      speedBonusMps: candSpeedBonus,
      guardRules: candRules,
    });
    const candPolicy = {
      marginBonusM: candMargin,
      reviewCadence: candCadence,
      speedBonusMps: candSpeedBonus,
      guardRules: candRules,
      policySource: this.policySource,
      policyHash: candHash,
    };

    let candDev: typeof baseDev;
    let candProt: typeof baseProt;
    let actionDiffCount = 0;
    let firstActionDiff: RsiGenerationRecord['firstActionDiff'] = null;

    if (proposedRule) {
      const devPaired = this.comparePoliciesPairedRollout(dev, basePolicy, candPolicy);
      const protPaired = this.comparePoliciesPairedRollout(protection, basePolicy, candPolicy);
      candDev = devPaired.candEval;
      candProt = protPaired.candEval;
      actionDiffCount = devPaired.actionDiffCount + protPaired.actionDiffCount;
      firstActionDiff = devPaired.firstActionDiff ?? protPaired.firstActionDiff;
    } else {
      candDev = this.evaluateSplitByRollout(dev, candPolicy, false);
      candProt = this.evaluateSplitByRollout(protection, candPolicy, false);
    }

    const combinedFireCounts: Record<string, number> = { ...candDev.ruleFireCounts };
    for (const [k, v] of Object.entries(candProt.ruleFireCounts)) {
      combinedFireCounts[k] = (combinedFireCounts[k] ?? 0) + v;
    }
    const proposedRuleKey = proposedRule
      ? `${proposedRule.predicate} → ${proposedRule.action}`
      : '';
    const proposedFireCount = proposedRuleKey ? combinedFireCounts[proposedRuleKey] ?? 0 : 0;

    const devDelta = candDev.meanSpl - baseDev.meanSpl;
    const protDelta = candProt.meanSpl - baseProt.meanSpl;
    const devDeltaTimeSec = candDev.meanSimTimeSec - baseDev.meanSimTimeSec;
    const protDeltaTimeSec = candProt.meanSimTimeSec - baseProt.meanSimTimeSec;
    const totalRolloutRoutes = candDev.routesEvaluated + candProt.routesEvaluated;
    const totalRolloutSteps = candDev.totalSteps + candProt.totalSteps;

    const passesSafety =
      candProt.collisions === 0 &&
      candDev.collisions === 0 &&
      candProt.contactEvents <= baseProt.contactEvents &&
      candDev.contactEvents <= baseDev.contactEvents &&
      candProt.successRate >= baseProt.successRate - 1e-6 &&
      candDev.successRate >= baseDev.successRate - 1e-6;
    const passesZeroRegression =
      protDelta >= -0.0005 && (protDeltaTimeSec <= 0.25 || protDelta > 0.0005);
    const passesMechanismCheck =
      !proposedRule || (proposedFireCount > 0 && actionDiffCount > 0);
    const improvesDev =
      devDelta > 0.0005 ||
      candDev.successRate > baseDev.successRate + 1e-6 ||
      candDev.collisions < baseDev.collisions ||
      candDev.contactEvents < baseDev.contactEvents ||
      (devDelta >= -0.0005 && devDeltaTimeSec < -0.15);
    const promoted =
      passesSafety && passesZeroRegression && passesMechanismCheck && improvesDev;

    let reason = '';
    if (promoted) {
      this.activeMarginBonusM = candMargin;
      this.activeReviewCadence = candCadence;
      this.activeSpeedBonusMps = candSpeedBonus;
      this.policyHash = candHash;
      if (proposedRule) {
        this.activeGuardRules = candRules;
      }
      this.cachedBaseEval = { dev: candDev, protection: candProt };
      this.cachedBaseEvalKey = JSON.stringify({
        scene: this.terrain.sceneId,
        robot: this.config.robotId,
        slam: this.config.slamId,
        map: this.config.mappingId,
        rsiOn: rsiEnabled,
        rsiMod: moduleId,
        underlying: effectiveMods,
        lat: this.config.asyncLatencyNoise,
        dyn: this.config.dynamicObstacles,
        basePolicy: candPolicy,
      });
      this.snapshot.activePolicyVersion = `v${genNum} (${modelTag})`;
      this.policyVersions.set(genNum, {
        versionLabel: this.snapshot.activePolicyVersion,
        marginBonusM: this.activeMarginBonusM,
        reviewCadence: this.activeReviewCadence,
        speedBonusMps: this.activeSpeedBonusMps,
        guardRules: this.activeGuardRules.map((r) => ({ ...r })),
        policyHash: this.policyHash,
      });
      reason = proposedRule
        ? `顶层 LLM 规则通过双集闭环门 (${totalRolloutRoutes} 轨/${totalRolloutSteps} 步 · 命中 ${proposedFireCount} 次 · 动作变化 ${actionDiffCount} 步 · Δt ${devDeltaTimeSec.toFixed(2)}s)`
        : `顶层 LLM 提案通过双集零退化门 (${totalRolloutRoutes} 轨/${totalRolloutSteps} 步 · Dev ΔSPL ${devDelta >= 0 ? '+' : ''}${devDelta.toFixed(4)} · Δt ${devDeltaTimeSec.toFixed(2)}s)`;
    } else if (!passesSafety) {
      reason = `未通过零碰撞/安全门 (Dev 碰撞 ${candDev.collisions} · Prot 碰撞 ${candProt.collisions} vs 基线 ${baseProt.collisions})，已写入负向教训`;
    } else if (!passesMechanismCheck) {
      reason = `规则 ${proposedRuleKey} 命中 ${proposedFireCount} 次、动作变化 ${actionDiffCount} 步，未产生有效物理差异，已拒绝并记录教训`;
    } else if (!passesZeroRegression) {
      reason = `Protection 集退化 (ΔSPL ${protDelta >= 0 ? '+' : ''}${protDelta.toFixed(4)} · Δt ${protDeltaTimeSec >= 0 ? '+' : ''}${protDeltaTimeSec.toFixed(2)}s)，零退化门拦截`;
    } else {
      reason = `Dev 集无净收益 (ΔSPL ${devDelta >= 0 ? '+' : ''}${devDelta.toFixed(4)} · Δt ${devDeltaTimeSec >= 0 ? '+' : ''}${devDeltaTimeSec.toFixed(2)}s)，保留 ${this.snapshot.activePolicyVersion}`;
    }

    this.snapshot.rsiNavState = {
      ...this.snapshot.rsiNavState,
      activeGuardRules: effectiveMods.mechanisms.symbolicRules
        ? this.activeGuardRules.map((r) => ({ ...r }))
        : [],
      policySource: this.policySource,
      policyHash: this.policyHash || basePolicy.policyHash,
      exportedPolicyMeta: this.exportedPolicyMeta,
      ruleFireCounts: combinedFireCounts,
    };

    const policyDiff: PolicyDiffSummary = {
      marginBefore: Number(basePolicy.marginBonusM.toFixed(3)),
      marginAfter: Number(candMargin.toFixed(3)),
      cadenceBefore: Number(basePolicy.reviewCadence.toFixed(3)),
      cadenceAfter: Number(candCadence.toFixed(3)),
      speedBefore: Number(basePolicy.speedBonusMps.toFixed(3)),
      speedAfter: Number(candSpeedBonus.toFixed(3)),
      addedRule: proposedRuleKey || null,
    };

    const record: RsiGenerationRecord = {
      generation: genNum,
      timestamp: new Date().toLocaleTimeString('zh-CN', { hour12: false }),
      candidateLabel: candLabel,
      versionAfter: this.snapshot.activePolicyVersion,
      proposalType: input.proposalType,
      evalMode: 'closed_loop_rollout',
      rolloutRoutes: totalRolloutRoutes,
      rolloutSteps: totalRolloutSteps,
      devMeanSpl: Number(candDev.meanSpl.toFixed(4)),
      protectionMeanSpl: Number(candProt.meanSpl.toFixed(4)),
      baselineDevMeanSpl: Number(baseDev.meanSpl.toFixed(4)),
      baselineProtectionMeanSpl: Number(baseProt.meanSpl.toFixed(4)),
      devSuccessRate: Number(candDev.successRate.toFixed(4)),
      protectionSuccessRate: Number(candProt.successRate.toFixed(4)),
      baselineDevSuccessRate: Number(baseDev.successRate.toFixed(4)),
      baselineProtectionSuccessRate: Number(baseProt.successRate.toFixed(4)),
      devDeltaTimeSec: Number(devDeltaTimeSec.toFixed(2)),
      devDeltaSpl: Number(devDelta.toFixed(4)),
      protectionDeltaSpl: Number(protDelta.toFixed(4)),
      devCollisions: candDev.collisions,
      protectionCollisions: candProt.collisions,
      baselineDevCollisions: baseDev.collisions,
      baselineProtectionCollisions: baseProt.collisions,
      ruleFireCounts: combinedFireCounts,
      actionDiffCount,
      firstActionDiff,
      policyHash: candHash,
      parentHash: basePolicy.policyHash,
      llmProvider: input.meta?.provider,
      llmModel: input.meta?.model,
      llmThinkingLevel: input.meta?.thinkingLevel,
      llmDiagnosis: input.diagnosis,
      llmLatencyMs: input.meta?.latencyMs,
      policyDiff,
      status: promoted ? 'PROMOTED' : 'REJECTED',
      reason,
    };

    this.snapshot.rsiLedger = [...this.snapshot.rsiLedger, record];
    this.snapshot.statusMessage = promoted
      ? `LLM 演化 Gen ${genNum} 晋升 → ${this.snapshot.activePolicyVersion} (Dev ΔSPL ${devDelta >= 0 ? '+' : ''}${devDelta.toFixed(4)} · Δt ${devDeltaTimeSec.toFixed(2)}s)`
      : `LLM 演化 Gen ${genNum} 被双集门拦截，保持 ${this.snapshot.activePolicyVersion}`;

    return record;
  }
}
