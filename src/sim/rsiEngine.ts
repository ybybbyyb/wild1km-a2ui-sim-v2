import { GnssFusion, type GnssFix } from './gnssFusion';
import { EvidentialTraversabilityModel, terrainEvidence } from './evidentialTraversability';
import { OnlinePerception, onlineEnabled } from './onlinePerception';
import { HerculesLiveStreamClient, type HerculesSlamObservation } from './herculesLiveStream';
import type { BodyReturn } from './lidarScanner';
import {
  getRobotBodyHeightM,
  getRobotCollisionRadius,
  isObstacleCollidableAt,
  obstacleDistanceXY,
  sweptCollision,
} from './collision';
import { insideFence, stationHit, yardDistance } from './station';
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
  collectLocalObstacles,
  createInitialRsiNavState,
  DEFAULT_SYMBOLIC_GUARD_RULES,
  type EgoObservedLocalSet,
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
  sampleTerrainSlopeDeg,
} from './terrainLoader';
import type {
  DynamicObstacle,
  GuardRule,
  ObstacleInstance,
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
  private heldDetourSteps = 0;
  private consecutiveBlocks = 0;
  private blockedScanSec = 0;
  private activeGuardRules: GuardRule[] = [];
  private cegisCounterexampleCount = 0;
  private cegisRepairCount = 0;
  private lineageRollbackCount = 0;
  private pendingCegisRepair = false;
  private policySource: 'ts_demo_template' | 'python_export' = 'ts_demo_template';
  private policyHash = '';
  private perception?: OnlinePerception;
  private gnss = new GnssFusion();
  private stationaryAtEstimateSec = 0;
  private waitingForFix = false;
  private readonly evidenceModel = new EvidentialTraversabilityModel();
  private liveListener?: () => void;
  public readonly liveClient = new HerculesLiveStreamClient({
    onGnss: fix => this.ingestGnssFix(fix),
    onObservation: obs => this.processLiveFrame(obs),
    onError: () => this.publishLiveStatus(),
    onStatusChange: () => this.publishLiveStatus(),
  });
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
  }> = [];
  private readonly recordStepTrace: boolean;
  private readonly headlessRollout: boolean;
  private plantPose: [number, number, number, number] = [0, 0, 0, 0];
  private cachedBaseEvalKey = '';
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
    marginBonusM: number;
    reviewCadence: number;
    speedBonusMps: number;
    guardRules: GuardRule[];
    policySource?: 'ts_demo_template' | 'python_export';
    policyHash?: string;
  }): void {
    this.activeMarginBonusM = params.marginBonusM;
    this.activeReviewCadence = params.reviewCadence;
    this.activeSpeedBonusMps = params.speedBonusMps;
    this.activeGuardRules = params.guardRules.map((r) => ({ ...r }));
    this.policySource = params.policySource ?? 'ts_demo_template';
    this.policyHash = params.policyHash ?? hashPolicySpec(params);
    this.invalidateRolloutCache();
    this.resetSimulation();
  }

  public loadExportedPythonPolicy(pkg: {
    schema: string;
    policy_source: 'python_export';
    version: string;
    policy_hash: string;
    units: Record<string, string>;
    profile?: {
      uses_regime_router?: boolean;
      uses_symbolic_rules?: boolean;
    };
    params: { margin_bonus_m: number; review_cadence: number; speed_bonus_mps: number };
    guard_rules: Array<{ predicate: string; action: string }>;
  }): void {
    if (pkg.schema !== 'agl_symbolic_policy_v1') {
      throw new Error(`Unsupported Python policy schema: ${pkg.schema}`);
    }
    if (!pkg.policy_hash || pkg.policy_hash.length < 16) {
      throw new Error('Missing valid policy_hash on exported Python policy');
    }
    if (pkg.units.distance !== 'm' || pkg.units.speed !== 'm/s' || pkg.units.angle !== 'rad') {
      throw new Error(`Incompatible unit contract: ${JSON.stringify(pkg.units)}`);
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
    this.applyPolicyParams({
      marginBonusM: pkg.params.margin_bonus_m,
      reviewCadence: pkg.params.review_cadence,
      speedBonusMps: pkg.params.speed_bonus_mps,
      guardRules: pkg.guard_rules.map((r) => ({
        predicate: r.predicate as GuardRule['predicate'],
        action: r.action as GuardRule['action'],
      })),
      policySource: 'python_export',
      policyHash: pkg.policy_hash,
    });
    this.snapshot.activePolicyVersion = `${pkg.version} [${pkg.policy_hash.slice(0, 10)}]`;
    this.snapshot.statusMessage = `已加载 Python 导出策略 ${pkg.version} (${pkg.guard_rules.length} 条规则 · hash ${pkg.policy_hash.slice(0, 10)})`;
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
    });
    this.snapshot.activePolicyVersion = 'v0 (baseline)';
    this.snapshot.statusMessage = '已切换回 TS 内置模板策略 (v0 基线)';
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
    return this.finishRollout(this.evaluateSplitByRollout(routes, policy, collectTrace));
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
          ? RSI_NAV_PROFILES[moduleId].defaultBackend
          : effectiveMods.controllerId,
      activeGuardRules: activeRules,
      cegisCounterexampleCount: this.cegisCounterexampleCount,
      cegisRepairCount: this.cegisRepairCount,
      lineageRollbackCount: this.lineageRollbackCount,
      policySource: this.policySource,
      policyHash: currentHash,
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

  public switchTerrain(newTerrain: TerrainData): void {
    this.terrain = newTerrain;
    const firstRoute = newTerrain.tasks.splits.dev[0] || this.getAllRoutes()[0];
    this.config.sceneId = newTerrain.sceneId;
    this.config.customGoal = null;
    if (firstRoute) {
      this.config.routeId = firstRoute.route_id;
    }
    this.activeMarginBonusM = 0;
    this.activeReviewCadence = 1.0;
    this.activeSpeedBonusMps = 0;
    this.heldDetourSteps = 0;
    this.consecutiveBlocks = 0;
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

    if (routeChanged || customGoalChanged) {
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

    // Recompute planned path strictly from estimated SLAM pose (never leak poseGt into planner)
    if (patch.mappingId !== undefined || patch.robotId !== undefined || patch.slamId !== undefined ||
        patch.onlineLocalMapping !== undefined) {
      this.invalidateRolloutCache();
      if (this.snapshot.liveSource) {
        this.resetSimulation();
        return;
      }
      if (patch.slamId !== undefined) this.realSlamBackend = null;
      this.initPerception();
      this.syncRsiNavIdleState();
      const start: [number, number] = [this.snapshot.poseSlam[0], this.snapshot.poseSlam[1]];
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
    const [x, y] = this.snapshot.poseSlam;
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

    if (this.terrain.hercules && this.terrain.herculesIntegrity && !this.terrain.herculesIntegrity.physicsEnabled) {
      this.snapshot.plannedPath = [];
      this.snapshot.status = 'stopped_blocked';
      this.snapshot.outcome = 'stopped_blocked';
      this.snapshot.velocityMps = 0;
      this.snapshot.statusMessage =
        this.terrain.herculesIntegrity.warnings[0] || 'HERCULES 碰撞数据缺失或损坏，已禁用物理导航模式';
      return;
    }

    // Reject an infeasible spawn before sending any motion command.
    // Keep the controller, collision radius and original slope limit intact.
    if (this.terrain.hercules && this.snapshot.stepCount === 0) {
      const slope = sampleTerrainSlopeDeg(this.terrain, x, y);
      const limit = ROBOT_PROFILES[this.config.robotId].maxSlopeDeg;
      if (slope > limit) {
        this.snapshot.plannedPath = [];
        this.snapshot.status = 'stopped_blocked';
        this.snapshot.outcome = 'stopped_blocked';
        this.snapshot.velocityMps = 0;
        this.snapshot.statusMessage = `起点坡度 ${slope.toFixed(1)}° 超过机器人上限 ${limit}°，已停止`;
        return;
      }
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

    if (!this.terrain.station || this.snapshot.plannedPath.length) return;
    const hit =
      stationHit(this.terrain.station, gx, gy, gx, gy, radius) ??
      stationHit(this.terrain.station, x, y, x, y, radius);
    this.snapshot.status = 'stopped_blocked';
    this.snapshot.outcome = 'stopped_blocked';
    this.snapshot.velocityMps = 0;
    this.snapshot.statusMessage = hit
      ? `起点或目标与变电站${hit.part}重叠，请重新选点`
      : insideFence(x, y) !== insideFence(gx, gy)
        ? '变电站大门已关闭，请选择围栏同侧的目标'
        : '没有足够空间绕开变电站障碍，请重新选点';
  }

  public start(): void {
    this.waitingForFix = false;
    this.stationaryAtEstimateSec = 0;
    this.blockedScanSec = 0;
    if (this.snapshot.liveSource) this.resetSimulation();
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
    this.waitingForFix = false;
    if (this.snapshot.status === 'running') {
      this.snapshot.status = 'paused';
      this.snapshot.outcome = 'paused';
      this.snapshot.statusMessage = '仿真已暂停，可切换 SLAM / 建图方案后继续';
    }
  }

  public markTimeout(): void {
    if (this.snapshot.status === 'running') {
      this.snapshot.status = 'timeout';
      this.snapshot.rsiNavState.chosenV = this.snapshot.rsiNavState.chosenW = 0;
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

    const sx = route.start_xyz[0];
    const sy = route.start_xyz[1];
    const sz = sampleTerrainHeight(this.terrain, sx, sy);
    const goalXY = this.getGoalXY();
    const gx = goalXY[0];
    const gy = goalXY[1];

    const yaw = this.config.customGoal
      ? Math.atan2(gy - sy, gx - sx)
      : route.initial_yaw_rad;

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
    this.lastReplanStep = -10;
    this.lastChosenV = 0;
    this.lastChosenW = 0;
    this.plantPose = [sx, sy, sz, yaw];
    this.lastNavActionSig = '';
    this.stepActionTrace = [];
    this.realSlamBackend =
      this.config.slamId === 'ekf_odom_lidar_2d'
        ? new EkfOdomLidar2DBackend(this.terrain, [sx, sy, yaw], {
            seed: (this.terrain.buildMeta.seed || 20261216) + route.start_idx * 97,
          })
        : null;
    if (this.realSlamBackend && this.blackoutWindow) {
      this.realSlamBackend.setBlackoutWindow(this.blackoutWindow[0], this.blackoutWindow[1]);
    }

    this.liveClient.disconnect();
    this.evidenceModel.reset();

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
      plannedPath: [],
      liveSource: undefined,
      liveStream: { ...this.liveClient.getStats(), maxSensorSkewMs: 0 },
      rayHits: this.computeRayScan(sx, sy, yaw),
      anchors: [],
      dynamicObstacles: [],
      telemetryHistory: [{ step: 0, ateM: 0, rpeM: 0, clearanceM: robot.nominalClearanceM }],
      statusMessage: `就绪 · ${SCENE_PROFILES[this.terrain.sceneId]?.shortName ?? this.terrain.sceneId} · 任务 ${route.route_id} (${optDist.toFixed(1)} m) · 按 "开始 RSI 导航" 启动`,
    };

    this.initPerception();
    this.snapshot.plannedPath = this.planSlopeAwarePath([sx, sy], [gx, gy]);
    this.syncRsiNavIdleState();
    this.checkStationRoute();
    if (this.config.dynamicObstacles) {
      this.spawnDynamicObstacles();
    }
  }

  private spawnDynamicObstacles(): void {
    if (this.terrain.seasonalTraffic) {
      this.snapshot.dynamicObstacles = this.terrain.seasonalTraffic.map(body => ({ ...body }));
      return;
    }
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

  private forestSegmentOK(ax:number,ay:number,bx:number,by:number) {
    if (!this.terrain.hercules) return true;
    const n=Math.ceil(Math.hypot(bx-ax,by-ay)/.08);
    for(let i=1;i<=n;i++) {
      const x=ax+(bx-ax)*i/n,y=ay+(by-ay)*i/n;
      if(!isTerrainValidCell(this.terrain,x,y) || sampleTerrainSlopeDeg(this.terrain,x,y)>ROBOT_PROFILES[this.config.robotId].maxSlopeDeg)return false;
    }
    return true;
  }

  private planSlopeAwarePath(
    start: [number, number],
    goal: [number, number]
  ): Array<[number, number, number]> {
    const terrain = this.getNavigationTerrain();
    const online = terrain !== this.terrain;
    const riskAt = terrainEvidence(terrain, this.evidenceModel, ROBOT_PROFILES[this.config.robotId].maxSlopeDeg);
    const small = terrain.isSmall3dgs;
    // The closed substation perimeter is a mission constraint even beyond sensor range.
    const station = this.snapshot.liveSource ? undefined : this.terrain.station;
    const planningMap = station && online ? { ...terrain, station } : terrain;
    const radius = getRobotCollisionRadius(this.config.robotId, terrain);
    const bodyHeightM = getRobotBodyHeightM(this.config.robotId);
    if (!online && (terrain.drive || terrain.miami) && !this.config.customGoal) {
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
          sweptCollision(planningMap, [], sliced[i - 1][0], sliced[i - 1][1], pt[0], pt[1], radius, {
            ignoreDynamic: true,
            bodyHeightM,
          })
        );
        if (!blockedByStatic) {
          return sliced.map(([x, y]) => [x, y, sampleTerrainHeight(terrain, x, y)]);
        }
      }
    }
    const inYard = !!station && insideFence(...start);
    if (station && (inYard !== insideFence(...goal) ||
        stationHit(station,...start,...start,radius) || stationHit(station,...goal,...goal,radius))) {
      return [];
    }
    const crosses = stationHit(station,...start,...goal,radius);
    const scoped = online && !crosses && !inYard;
    // Keep distant goals in mission coordinates. Outside the local patch the map is unknown.
    const bounds = online ? { minX: -Infinity, maxX: Infinity, minY: -Infinity, maxY: Infinity } : terrain;
    // V5 source map only. Online planning must stay on the live patch.
    const forest = !online && !!terrain.hercules;
    const pad = forest ? 8 : scoped ? 5 : small ? 3.0 : inYard ? 18 : crosses ? 53 : 45;
    const minX = Math.max(bounds.minX + 0.08, Math.min(start[0], goal[0]) - pad);
    const maxX = Math.min(bounds.maxX - 0.08, Math.max(start[0], goal[0]) + pad);
    const minY = Math.max(bounds.minY + 0.08, Math.min(start[1], goal[1]) - pad);
    const maxY = Math.min(bounds.maxY - 0.08, Math.max(start[1], goal[1]) + pad);

    // Use finer cells inside the yard. Bound the grid for long cross-map detours.
    const cellM = forest ? terrain.stepX : scoped ? Math.max(terrain.stepX, (maxX - minX) / 84, (maxY - minY) / 84) : small ? Math.max(0.16, terrain.stepX * 2) :
      inYard ? .65 : crosses ? Math.max(2.5,(maxX-minX)/125,(maxY-minY)/125) : 2.5;
    const cols = Math.max(6, Math.ceil((maxX - minX) / cellM) + 1);
    const rows = Math.max(6, Math.ceil((maxY - minY) / cellM) + 1);
    const total = rows * cols;

    if (total > 18000 && !crosses && !forest) {
      // Direct geodesic-interpolated fallback for huge custom goals across 1km
      const pts: Array<[number, number, number]> = [];
      const segs = 40;
      for (let i = 0; i <= segs; i++) {
        const t = i / segs;
        const x = start[0] + (goal[0] - start[0]) * t;
        const y = start[1] + (goal[1] - start[1]) * t;
        pts.push([x, y, sampleTerrainHeight(terrain, x, y)]);
      }
      return pts;
    }

    const robot = ROBOT_PROFILES[this.config.robotId];
    const mapping = MAPPING_PROFILES[this.config.mappingId];
    const margin = (mapping.safetyMarginM + this.activeMarginBonusM) * (small ? 0.45 : 1.0);

    // Pre-filter nearby static obstacles
    const obsExpand = small ? 1.5 : 5;
    const nearObs = terrain.obstacles.filter(
      (o) =>
        isObstacleCollidableAt(terrain, o, o.x, o.y, bodyHeightM) &&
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
      const rowObs = (station || forest) && nearObs.length > 100
        ? nearObs.filter(o => Math.abs(o.y-y) <= o.radius + margin + 1.5)
        : nearObs;
      for (let c = 0; c < cols; c++) {
        const x = minX + c * cellM;
        const known = isTerrainValidCell(terrain, x, y);
        const slope = known ? sampleTerrainSlopeDeg(terrain, x, y) : 0;
        let penalty = 1 + (slope / Math.max(10, robot.maxSlopeDeg)) * 1.8;
        if (slope > robot.maxSlopeDeg) penalty += 35;
        if (online) {
          const risk = riskAt(x, y);
          penalty += risk.continuousRiskCost * (known ? 1 : 0.16);
          const distance = Math.hypot(x - start[0], y - start[1]);
          if (!known && distance < 2) penalty += 12;
          // With a partially observed road, favor a corridor with measured support
          // on both sides. Outside the sensor horizon no road shape is assumed.
          if (scoped && distance < 6) {
            if (!known) penalty += 32;
            else {
              const pad = radius + terrain.stepM;
              for (const [dx, dy] of [[pad, 0], [-pad, 0], [0, pad], [0, -pad]]) {
                if (!isTerrainValidCell(terrain, x + dx, y + dy)) penalty += 2;
              }
            }
          }
        } else if (!known) penalty += 200;

        for (const o of rowObs) {
          const d = obstacleDistanceXY(o, x, y);
          if (d < radius) {
            penalty += 500;
            break;
          } else if (d < (forest ? Math.max(radius+.28,margin) : margin)) {
            penalty += 120;
            break;
          } else if (d < margin + (small ? 0.35 : 1.5)) {
            penalty += 3.5;
          }
        }
        // Leave clearance for the turn at a fence corner and SLAM-drift buffer around interior station structures.
        if (station && !inYard && yardDistance(x,y) < 1.6) penalty += 16;
        if (station && stationHit(station, x, y, x, y, radius + 0.28)) penalty += 28;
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

    if ((online || station) && startCell === goalCell) {
      return crosses ? [] : [start,goal].map(([x,y]) => [x,y,sampleTerrainHeight(terrain,x,y)]);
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
        if (forest && !this.forestSegmentOK(ex0,ey0,ex1,ey1)) continue;
        if (
          sweptCollision(planningMap, [], ex0, ey0, ex1, ey1, radius, {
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
      if (station) return [];
      const activeRoute = this.getAllRoutes().find((r) => r.route_id === this.config.routeId);
      if (!online && small && !this.config.customGoal && activeRoute?.astar_path_xy_m?.length) {
        return activeRoute.astar_path_xy_m.map(([px, py]) => [
          px,
          py,
          sampleTerrainHeight(terrain, px, py),
        ]);
      }
      return [
        [start[0], start[1], sampleTerrainHeight(terrain, start[0], start[1])],
        [goal[0], goal[1], sampleTerrainHeight(terrain, goal[0], goal[1])],
      ];
    }

    const rawPts: Array<[number, number, number]> = [];
    let curr = goalCell;
    while (curr !== -1) {
      const r = Math.floor(curr / cols);
      const c = curr % cols;
      const x = curr === startCell ? start[0] : curr === goalCell ? goal[0] : minX + c * cellM;
      const y = curr === startCell ? start[1] : curr === goalCell ? goal[1] : minY + r * cellM;
      rawPts.push([x, y, sampleTerrainHeight(terrain, x, y)]);
      if (curr === startCell) break;
      curr = parent[curr];
    }
    rawPts.reverse();

    if(forest) return rawPts;
    // Light Chaikin smoothing on interior waypoints
    if (rawPts.length > 4) {
      const smoothed: Array<[number, number, number]> = [rawPts[0]];
      for (let i = 1; i < rawPts.length - 1; i++) {
        const x = 0.25 * rawPts[i - 1][0] + 0.5 * rawPts[i][0] + 0.25 * rawPts[i + 1][0];
        const y = 0.25 * rawPts[i - 1][1] + 0.5 * rawPts[i][1] + 0.25 * rawPts[i + 1][1];
        smoothed.push([x, y, sampleTerrainHeight(terrain, x, y)]);
      }
      smoothed.push(rawPts[rawPts.length - 1]);
      if (
        smoothed.some(([x, y], i) =>
          i > 0 &&
          sweptCollision(planningMap, [], smoothed[i - 1][0], smoothed[i - 1][1], x, y, radius, {
            staticObstacles: nearObs,
            ignoreDynamic: true,
            bodyHeightM,
          })
        )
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
    yaw: number,
    estPose?: [number, number, number, number]
  ): Array<[number, number, number, boolean]> {
    // 1.6 x 1.0 m body-frame RayCaster grid (5 x 4 = 20 rays): physical hit sensed in body frame, projected via SLAM pose
    const small = this.terrain.isSmall3dgs;
    const hits: Array<[number, number, number, boolean]> = [];
    const cosGt = Math.cos(yaw);
    const sinGt = Math.sin(yaw);
    const ex = estPose ? estPose[0] : rx;
    const ey = estPose ? estPose[1] : ry;
    const eyaw = estPose ? estPose[3] : yaw;
    const cosEst = Math.cos(eyaw);
    const sinEst = Math.sin(eyaw);
    const stepX = small ? 0.26 : 0.4;
    const stepY = small ? 0.22 : 0.33;
    for (let ix = -2; ix <= 2; ix++) {
      for (let iy = -1.5; iy <= 1.5; iy += 1.0) {
        const lx = ix * stepX;
        const ly = iy * stepY;
        const wxGt = clamp(rx + lx * cosGt - ly * sinGt, this.terrain.minX, this.terrain.maxX);
        const wyGt = clamp(ry + lx * sinGt + ly * cosGt, this.terrain.minY, this.terrain.maxY);
        const slope = sampleTerrainSlopeDeg(this.terrain, wxGt, wyGt);
        const traversable =
          isTerrainValidCell(this.terrain, wxGt, wyGt) &&
          !sweptCollision(this.terrain, this.snapshot.dynamicObstacles, rx, ry, wxGt, wyGt, 0.05, {
            bodyHeightM: getRobotBodyHeightM(this.config.robotId),
            allowEscapingOverlap: true,
          }) &&
          slope <= ROBOT_PROFILES[this.config.robotId].maxSlopeDeg;
        const wxEst = clamp(ex + lx * cosEst - ly * sinEst, this.terrain.minX, this.terrain.maxX);
        const wyEst = clamp(ey + lx * sinEst + ly * cosEst, this.terrain.minY, this.terrain.maxY);
        const wzEst = sampleTerrainHeight(this.terrain, wxEst, wyEst);
        hits.push([wxEst, wyEst, wzEst, traversable]);
      }
    }
    return hits;
  }

  /**
   * Synthesizes ego body-frame obstacle observations within onboard sensor range from physical world,
   * and projects them strictly through SLAM estimated pose `(estX, estY, estYaw)` so the controller
   * never reads `poseGt` or unobserved global ground-truth obstacle coordinates.
   */
  private observeEgoObstaclesInSlamFrame(
    sensorGtX: number,
    sensorGtY: number,
    sensorGtYaw: number,
    estX: number,
    estY: number,
    estYaw: number,
    searchRadiusM: number,
    bodyHeightM: number
  ): EgoObservedLocalSet {
    const robot = ROBOT_PROFILES[this.config.robotId];
    const effRange = Math.min(searchRadiusM, robot.sensorRangeM);
    const cosGt = Math.cos(sensorGtYaw);
    const sinGt = Math.sin(sensorGtYaw);
    const cosEst = Math.cos(estYaw);
    const sinEst = Math.sin(estYaw);
    const points: EgoObservedLocalSet['points'] = [];
    const nearbyStatic: ObstacleInstance[] = [];
    const nearbyDynamic: DynamicObstacle[] = [];
    let minClearance = effRange;

    for (const o of this.terrain.obstacles) {
      if (o.stationPart) continue;
      if (!isObstacleCollidableAt(this.terrain, o, o.x, o.y, bodyHeightM)) continue;
      const surfDist = obstacleDistanceXY(o, sensorGtX, sensorGtY);
      if (surfDist > effRange) continue;
      if (surfDist < minClearance) minClearance = surfDist;
      const cx = o.rectXY && !o.sizeXY ? 0.5 * (o.rectXY[0] + o.rectXY[2]) : o.x;
      const cy = o.rectXY && !o.sizeXY ? 0.5 * (o.rectXY[1] + o.rectXY[3]) : o.y;
      const dx = cx - sensorGtX;
      const dy = cy - sensorGtY;
      const lx = cosGt * dx + sinGt * dy;
      const ly = -sinGt * dx + cosGt * dy;
      const effRadius = Math.max(0.05, Math.hypot(dx, dy) - surfDist);
      points.push({ lx, ly, radius: effRadius });

      const wxEst = estX + lx * cosEst - ly * sinEst;
      const wyEst = estY + lx * sinEst + ly * cosEst;
      const yawEst = wrapAngle(estYaw + ((o.yaw || 0) - sensorGtYaw));
      const resolvedSizeXY: [number, number] | undefined =
        o.sizeXY ??
        (o.rectXY
          ? [Math.abs(o.rectXY[2] - o.rectXY[0]), Math.abs(o.rectXY[3] - o.rectXY[1])]
          : undefined);
      nearbyStatic.push({
        ...o,
        x: wxEst,
        y: wyEst,
        z: sampleTerrainHeight(this.terrain, wxEst, wyEst),
        yaw: yawEst,
        sizeXY: resolvedSizeXY,
        rectXY: undefined,
      });
    }

    for (const d of this.snapshot.dynamicObstacles) {
      if (!d.active) continue;
      const dx = d.x - sensorGtX;
      const dy = d.y - sensorGtY;
      const distCenter = Math.hypot(dx, dy);
      if (distCenter - d.radius > effRange) continue;
      const surfDist = Math.max(0, distCenter - d.radius);
      if (surfDist < minClearance) minClearance = surfDist;
      const lx = cosGt * dx + sinGt * dy;
      const ly = -sinGt * dx + cosGt * dy;
      points.push({ lx, ly, radius: d.radius });

      const lvx = cosGt * d.vx + sinGt * d.vy;
      const lvy = -sinGt * d.vx + cosGt * d.vy;
      nearbyDynamic.push({
        ...d,
        x: estX + lx * cosEst - ly * sinEst,
        y: estY + lx * sinEst + ly * cosEst,
        vx: lvx * cosEst - lvy * sinEst,
        vy: lvx * sinEst + lvy * cosEst,
      });
    }

    if (this.terrain.station && this.terrain.station.length > 0) {
      for (const sBox of this.terrain.station) {
        const surfDist = obstacleDistanceXY(sBox, sensorGtX, sensorGtY);
        if (surfDist > effRange) continue;
        if (surfDist < minClearance) minClearance = surfDist;
        const cx = sBox.rectXY ? 0.5 * (sBox.rectXY[0] + sBox.rectXY[2]) : sBox.x;
        const cy = sBox.rectXY ? 0.5 * (sBox.rectXY[1] + sBox.rectXY[3]) : sBox.y;
        const dx = cx - sensorGtX;
        const dy = cy - sensorGtY;
        const lx = cosGt * dx + sinGt * dy;
        const ly = -sinGt * dx + cosGt * dy;
        const wxEst = estX + lx * cosEst - ly * sinEst;
        const wyEst = estY + lx * sinEst + ly * cosEst;
        const yawEst = wrapAngle(estYaw + ((sBox.yaw || 0) - sensorGtYaw));
        const resolvedSizeXY: [number, number] | undefined =
          sBox.sizeXY ??
          (sBox.rectXY
            ? [Math.abs(sBox.rectXY[2] - sBox.rectXY[0]), Math.abs(sBox.rectXY[3] - sBox.rectXY[1])]
            : undefined);
        nearbyStatic.push({
          ...sBox,
          x: wxEst,
          y: wyEst,
          z: sampleTerrainHeight(this.terrain, wxEst, wyEst),
          yaw: yawEst,
          sizeXY: resolvedSizeXY,
          rectXY: undefined,
          collidable: true,
        });
      }
      const probeDist = Math.min(effRange, 6.0);
      const nRays = 16;
      for (let k = 0; k < nRays; k++) {
        const localAng = (k * 2 * Math.PI) / nRays;
        const worldAngGt = sensorGtYaw + localAng;
        const hit = stationHit(
          this.terrain.station,
          sensorGtX,
          sensorGtY,
          sensorGtX + Math.cos(worldAngGt) * probeDist,
          sensorGtY + Math.sin(worldAngGt) * probeDist,
          0.05
        );
        if (hit) {
          const hitDist = hit.fraction * probeDist;
          if (hitDist < minClearance) minClearance = hitDist;
          points.push({
            lx: Math.cos(localAng) * hitDist,
            ly: Math.sin(localAng) * hitDist,
            radius: 0.18,
          });
        }
      }
    }

    return { points, nearbyStatic, nearbyDynamic, freeRadiusM: minClearance };
  }

  private initPerception(): void {
    this.gnss = new GnssFusion();
    this.gnss.record(this.snapshot.simTimeSec, this.snapshot.poseSlam[0], this.snapshot.poseSlam[1]);
    this.stationaryAtEstimateSec = 0;
    this.blockedScanSec = 0;
    this.waitingForFix = false;
    this.perception = onlineEnabled(this.config) || this.config.slamId === 'glam_submap_1km' ||
      this.config.mappingId === 'coremem_dual' ? new OnlinePerception(this.config, this.terrain) : undefined;
    this.snapshot.perception = undefined;
    this.captureOnboardFrame();
  }

  /** Explicit plant initialization for physical experiments. Published GT is output-only.
   * An independent initial estimate must be supplied for the navigation frame. */
  public setInitialPoses(physical: SimSnapshot['poseGt'], estimate: SimSnapshot['poseSlam']): void {
    if (this.snapshot.stepCount || this.snapshot.liveSource) throw new Error('Reset before setting initial poses');
    this.plantPose = [...physical];
    this.snapshot.poseGt = [...physical];
    this.snapshot.poseSlam = [...estimate];
    this.snapshot.gtPath = [[physical[0], physical[1], physical[2]]];
    this.snapshot.slamPath = [[estimate[0], estimate[1], estimate[2]]];
    this.realSlamBackend = null;
    this.initPerception();
    this.waypointIdx = 1;
    this.snapshot.plannedPath = this.planSlopeAwarePath([estimate[0], estimate[1]], this.getGoalXY());
  }

  private captureOnboardFrame(): void {
    const sensor = this.perception;
    if (!sensor) return;
    const body = sensor.scanner.scanBody(this.terrain, this.plantPose,
      Math.min(sensor.range, this.terrain.isSmall3dgs ? 5 : 9), sensor.cell, sensor.bodyHeightM);
    const snap = this.snapshot;
    snap.perception = sensor.ingest(snap.poseSlam, body, snap.simTimeSec, this.config, this.terrain.isSmall3dgs);
    if (sensor.submap) snap.perception.gnss = this.gnss.getStats(snap.simTimeSec);
  }

  public getNavigationTerrain(): TerrainData {
    if (!this.snapshot.liveSource && !onlineEnabled(this.config)) return this.terrain;
    const patch = this.perception?.patch;
    if (!patch) throw new Error('机载局部地图未就绪，已阻止使用预载地图规划');
    return patch;
  }

  public getLocalObservations() {
    if (!this.snapshot.liveSource && !onlineEnabled(this.config)) return;
    const patch = this.perception?.patch;
    if (patch) return { patch, memory: this.perception?.memory };
  }

  public getLidarFrame() {
    return this.perception?.renderFrame();
  }

  public applyGnssAnchor(xy: [number, number], stdM = 0.25): boolean {
    return this.ingestGnssFix({ xy, stdM, timeSec: this.snapshot.simTimeSec });
  }

  public ingestGnssFix(fix: GnssFix): boolean {
    const snap = this.snapshot;
    const sensor = this.perception;
    const backend = sensor?.submap;
    if (!backend || !sensor || snap.liveSource ||
        !['ready', 'running', 'paused'].includes(snap.status)) return false;
    const pose = snap.poseSlam;
    const corrected = this.gnss.ingest(fix, snap.simTimeSec, pose, (xy, stdM) => {
      backend.setEstimatedPose([pose[0], pose[1], pose[3]]);
      return backend.applyGnssAnchor(xy, stdM).correctedPose;
    });
    const stats = this.gnss.getStats(snap.simTimeSec);
    if (snap.perception) snap.perception.gnss = stats;
    if (corrected === 'throttled') return true; // valid packet between fusion epochs
    if (!corrected) return false;
    const [x, y, yaw] = corrected;
    if (stats.correctionM >= sensor.cell) {
      backend.invalidateFootprint(pose[0], pose[1], Math.min(sensor.range, 9) + sensor.cell);
      sensor.patch = undefined;
    }
    snap.poseSlam = [x, y, pose[2], yaw];
    if (!this.headlessRollout) snap.slamPath.push([x, y, pose[2]]);
    this.captureOnboardFrame();
    const goal = this.getGoalXY();
    snap.plannedPath = this.planSlopeAwarePath([x, y], goal);
    this.waypointIdx = 1;
    this.lastReplanStep = snap.stepCount;
    this.heldDetourSteps = this.consecutiveBlocks = 0;
    this.stationaryAtEstimateSec = 0;
    this.blockedScanSec = 0;
    if (this.waitingForFix && Math.hypot(x - goal[0], y - goal[1]) > 0.2) this.start();
    return true;
  }

  private observedDynamics(limit: number): DynamicObstacle[] {
    const [ox, oy, , heading] = this.plantPose;
    const [x, y, , yaw] = this.snapshot.poseSlam;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const co = Math.cos(heading), so = Math.sin(heading);
    const range = Math.min(limit, ROBOT_PROFILES[this.config.robotId].sensorRangeM);
    return this.snapshot.dynamicObstacles.filter(d => d.active && Math.hypot(d.x - ox, d.y - oy) <= range + d.radius)
      .map(d => {
        const lx = co * (d.x - ox) + so * (d.y - oy), ly = -so * (d.x - ox) + co * (d.y - oy);
        const vx = co * d.vx + so * d.vy, vy = -so * d.vx + co * d.vy;
        return { ...d, x: x + c * lx - s * ly, y: y + s * lx + c * ly,
          vx: c * vx - s * vy, vy: s * vx + c * vy };
      });
  }

  public onLiveUpdate(listener: () => void): void {
    this.liveListener = listener;
  }

  private publishLiveStatus(): void {
    const stats = this.liveClient.getStats();
    this.snapshot.liveStream = { ...stats, maxSensorSkewMs: stats.lastSyncSkewMs };
    if (!stats.connected && this.snapshot.liveSource === 'websocket') {
      this.snapshot.statusMessage = '只读流已断开，已暂停导航建议';
      this.snapshot.rsiNavState.chosenV = this.snapshot.rsiNavState.chosenW = 0;
      this.snapshot.rsiNavState.arcPreview = [];
    }
    this.liveListener?.();
  }

  public injectSelfCheck(count = 1): void {
    this.liveClient.disconnect();
    const [x, y, z] = this.snapshot.poseSlam;
    const goal = this.getGoalXY();
    const yaw = Math.atan2(goal[1] - y, goal[0] - x);
    const firstId = this.liveClient.getStats().lastFrameId + 1;
    for (let i = 0; i < count; i++) {
      const id = firstId + i, ns = (id + 1) * 100_000_000;
      const points: number[] = [];
      for (let u = -8; u <= 16; u++) for (let v = -10; v <= 10; v++) {
        points.push(u / 4, v / 4, 0);
        if (u === 9 && v >= 4 && v <= 7) points.push(u / 4, v / 4, 0.38);
      }
      this.liveClient.ingestRawMessage({
        schema: 'hercules_cosysairsim_v1', hardware_output_enabled: false, frame_id: id,
        timestamp_ns: ns, sim_time_sec: ns / 1e9, coord_frame: 'ENU',
        slam_pose_enu: [x + i * 0.1 * Math.cos(yaw), y + i * 0.1 * Math.sin(yaw), z, yaw],
        sensors: {
          rgb: { width: 640, height: 480, encoding: 'jpeg', timestamp_ns: ns },
          lwir: { width: 640, height: 512, encoding: 'png16', timestamp_ns: ns,
            min_temp_c: 18, max_temp_c: 35 },
          lidar: { frame_id: 'base_link', timestamp_ns: ns + 2_000_000, point_count: points.length / 3, points_xyz: points },
        },
      });
    }
  }

  public disconnectLive(): void {
    this.liveClient.disconnect();
    if (this.snapshot.liveSource) this.resetSimulation();
    this.publishLiveStatus();
  }

  public dispose(): void {
    this.liveListener = undefined;
    this.liveClient.disconnect();
  }

  private processLiveFrame(obs: HerculesSlamObservation): void {
    const snap = this.snapshot;
    const source = this.liveClient.getStats().connected ? 'websocket' : 'replay';
    const first = snap.liveSource !== source || obs.simTimeSec < snap.simTimeSec;
    const dt = first ? 0.1 : clamp(obs.simTimeSec - snap.simTimeSec, 0.01, 0.25);
    if (first) {
      this.perception = new OnlinePerception(this.config, this.terrain, true);
      this.evidenceModel.reset();
      this.lastChosenV = this.lastChosenW = this.heldDetourSteps = this.consecutiveBlocks = 0;
      this.lastReplanStep = -10;
      snap.stepCount = 0;
      snap.slamPath = [];
      snap.rayHits = [];
      snap.anchors = [];
      snap.dynamicObstacles = [];
      this.syncRsiNavIdleState();
    }
    snap.liveSource = source;
    snap.status = snap.outcome = 'paused';
    snap.velocityMps = 0;
    snap.poseSlam = [...obs.poseSlam];
    const [x, y, z] = obs.poseSlam;
    snap.slamPath.push([x, y, z]);
    if (snap.slamPath.length > 4000) snap.slamPath.shift();
    snap.simTimeSec = obs.simTimeSec;
    snap.stepCount++;
    const body: BodyReturn[] = [];
    const xyz = obs.lidarPointsBody;
    for (let i = 0; i < xyz.length; i += 3) {
      if (Math.hypot(xyz[i], xyz[i + 1], xyz[i + 2]) > this.perception!.range) continue;
      body.push({ x: xyz[i], y: xyz[i + 1], z: xyz[i + 2], obstacle: xyz[i + 2] > 0.22 });
    }
    snap.perception = this.perception!.ingest(snap.poseSlam, body, obs.simTimeSec, this.config, this.terrain.isSmall3dgs);
    snap.validScanPct = body.length && !this.perception!.guard?.markLocalUnknown ? 100 : 0;
    snap.currentSlopeDeg = sampleTerrainSlopeDeg(this.getNavigationTerrain(), x, y);
    const goal = this.getGoalXY();
    snap.remainingDistM = Math.hypot(goal[0] - x, goal[1] - y);
    snap.plannedPath = this.planSlopeAwarePath([x, y], goal);
    this.waypointIdx = 1;
    this.decideMotion(dt);
    if (!snap.validScanPct || snap.remainingDistM < 0.1) {
      snap.rsiNavState.chosenV = this.lastChosenV = 0;
      snap.rsiNavState.chosenW = this.lastChosenW = 0;
      snap.rsiNavState.arcPreview = [];
    }
    snap.statusMessage = (source === 'websocket' ? 'WS 实流' : '本地自检回放') +
      ' · 帧 ' + obs.frameId + ' · 仅计算导航建议，硬件输出关闭';
    this.publishLiveStatus();
  }

  private sensorObservations(navMap: TerrainData, limit: number): EgoObservedLocalSet {
    const [x, y, , yaw] = this.snapshot.poseSlam;
    const height = getRobotBodyHeightM(this.config.robotId);
    if (navMap === this.terrain) {
      const [ox, oy, , heading] = this.plantPose;
      return this.observeEgoObstaclesInSlamFrame(ox, oy, heading, x, y, yaw, limit, height);
    }
    const nearbyDynamic = this.snapshot.liveSource ? [] : this.observedDynamics(limit);
    return { ...collectLocalObstacles(navMap, nearbyDynamic, x, y, yaw, limit, height), nearbyDynamic };
  }

  private decideMotion(dt: number) {
    const navMap = this.getNavigationTerrain();
    const small = navMap.isSmall3dgs;
    const robot = ROBOT_PROFILES[this.config.robotId];
    const mapping = MAPPING_PROFILES[this.config.mappingId];
    const goalXY = this.getGoalXY();
    const radius = getRobotCollisionRadius(robot.id, navMap);
    const bodyHeightM = getRobotBodyHeightM(robot.id);
    const station = !this.snapshot.liveSource && this.terrain.station;
    // Strictly use estimated SLAM pose across ALL SLAM schemes; poseGt is restricted to physical plant & eval
    const ctrlPose: [number, number, number, number] = this.snapshot.poseSlam;
    const [cxCtrl, cyCtrl, , cyawCtrl] = ctrlPose;
    const byStationEst = !!station && yardDistance(cxCtrl, cyCtrl) < 6;
    const searchRadiusBase = small ? 3.5 : 8.0;
    const rawDynDetect = robot.hasLidar30m ? 14 : robot.hasMonocularRgb10m ? 10 : 4.5;
    const detectRange = small ? Math.min(4.5, rawDynDetect) : rawDynDetect;
    const egoObsBase = this.sensorObservations(navMap, searchRadiusBase);
    const egoObsExt = this.sensorObservations(navMap, Math.max(searchRadiusBase * 1.45, detectRange));
    const highlandsOnlineTrail = navMap !== this.terrain && !this.snapshot.liveSource &&
      this.config.sceneId === 'highlands_1km' && this.config.slamId === 'glam_submap_1km' &&
      this.getRsiNavEnabled() && !this.config.dynamicObstacles;
    const route = this.snapshot.plannedPath;
    const nextWp = route[this.waypointIdx];
    const previousWp = route[this.waypointIdx - 1];
    const offCourse = nextWp && previousWp && Math.hypot(cxCtrl - previousWp[0], cyCtrl - previousWp[1]) > 4 &&
      Math.hypot(cxCtrl - nextWp[0], cyCtrl - nextWp[1]) > 4;
    const losesSupport = nextWp && !isTerrainValidCell(navMap, nextWp[0], nextWp[1]) &&
      Math.hypot(cxCtrl - nextWp[0], cyCtrl - nextWp[1]) < 4;
    if (!this.snapshot.liveSource && navMap !== this.terrain && this.snapshot.stepCount - this.lastReplanStep >= 3 &&
        (offCourse || (this.getRsiNavEnabled() && (losesSupport || this.consecutiveBlocks >= 2 ||
          this.snapshot.stepCount - this.lastReplanStep >= 20)))) {
      this.snapshot.plannedPath = this.planSlopeAwarePath([cxCtrl, cyCtrl], goalXY);
      this.waypointIdx = 1;
      this.lastReplanStep = this.snapshot.stepCount;
    }
    let path = this.snapshot.plannedPath;
    const forestPath=navMap===this.terrain&&!!navMap.hercules;
    const wpReach = forestPath ? 1.1 : small ? 0.32 : byStationEst ? 0.42 : navMap !== this.terrain ? 1.5 : 2.2;
    while (this.waypointIdx < path.length - 1) {
      const wp = path[this.waypointIdx];
      const next = path[this.waypointIdx + 1];
      if (Math.hypot(wp[0] - cxCtrl, wp[1] - cyCtrl) >= wpReach) break;
      if(forestPath && !this.forestSegmentOK(cxCtrl,cyCtrl,next[0],next[1]))break;
      const blockedEdge = sweptCollision(navMap, [], cxCtrl, cyCtrl, next[0], next[1], forestPath ? radius+.12 : radius, {
        staticObstacles: egoObsExt.nearbyStatic,
        ignoreStation: true,
        ignoreDynamic: true,
        bodyHeightM,
        allowEscapingOverlap: true,
      });
      // Keep the bend when the shortcut leaves less than half a measured cell
      // of turning room. This only affects skipping, never the physical sweep.
      if (!blockedEdge && highlandsOnlineTrail && sweptCollision(navMap, [], cxCtrl, cyCtrl, next[0], next[1], radius + navMap.stepM * .5, {
        staticObstacles: egoObsExt.nearbyStatic, ignoreStation: true,
        ignoreDynamic: true, bodyHeightM, allowEscapingOverlap: true,
      })) break;
      if (!blockedEdge) {
        this.waypointIdx++;
        continue;
      }
      // A newly observed object may invalidate an edge after planning. Replan
      // before reaching a dead waypoint, also for the baseline A* follower.
      if (navMap !== this.terrain && this.snapshot.stepCount - this.lastReplanStep >= 3) {
        const detour = this.planSlopeAwarePath([cxCtrl, cyCtrl], goalXY);
        this.lastReplanStep = this.snapshot.stepCount;
        if (detour.length >= 2) {
          this.snapshot.plannedPath = path = detour;
          this.waypointIdx = 1;
          continue;
        }
      }
      break;
    }
    const target = path[this.waypointIdx] || [goalXY[0], goalXY[1], 0];
    let desiredYaw = Math.atan2(target[1] - cyCtrl, target[0] - cxCtrl);

    // Local reactive avoidance + Harness Gate + CoReMem anchor handling (ego-sensed, SLAM-frame projected)
    let gateSlowdown = 1.0;
    let evadingDynamic = false;
    const margin = (mapping.safetyMarginM + this.activeMarginBonusM) * (small ? 0.45 : 1.0);

    for (const dEst of egoObsExt.nearbyDynamic) {
      if (!dEst.active) continue;
      const dist = Math.hypot(dEst.x - cxCtrl, dEst.y - cyCtrl);
      if (dist < detectRange) {
        const angToObs = wrapAngle(Math.atan2(dEst.y - cyCtrl, dEst.x - cxCtrl) - cyawCtrl);
        if (Math.abs(angToObs) < (robot.fovDeg * Math.PI) / 360) {
          // Write or protect CoReMem memory anchor in SLAM estimated map frame
          const existing = this.snapshot.anchors.find((a) => a.id === `anchor_${dEst.id}`);
          if (!existing && mapping.supportsMemoryRevoke) {
            const az = sampleTerrainHeight(navMap, dEst.x, dEst.y);
            this.snapshot.anchors.push({
              id: `anchor_${dEst.id}`,
              x: dEst.x,
              y: dEst.y,
              z: az,
              radius: dEst.radius,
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

          const evadeDist = (small ? 1.45 : 4.5) + dEst.radius + margin;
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

    // Revoke stale anchors in SLAM frame once robot passes & sensed obstacle moves away
    if (mapping.supportsMemoryRevoke) {
      for (const a of this.snapshot.anchors) {
        if (a.status === 'revoked') continue;
        const dynEst = egoObsExt.nearbyDynamic.find((d) => `anchor_${d.id}` === a.id);
        const distAnchorToRobotEst = Math.hypot(a.x - cxCtrl, a.y - cyCtrl);
        if (
          dynEst &&
          Math.hypot(dynEst.x - a.x, dynEst.y - a.y) > (small ? 1.0 : 2.8) &&
          distAnchorToRobotEst < (small ? 3.5 : 10)
        ) {
          a.status = 'revoked';
          this.snapshot.memoryRevokedCount++;
        }
      }
    }

    // Mild baseline reactive steering near ego-sensed SLAM-projected static colliders
    const repelRange = small ? 0.55 : radius + 1.0;
    for (const o of egoObsBase.nearbyStatic) {
      // Station structures have dedicated narrow-aisle steering and turning constraints.
      if (o.stationPart || o.sourceId?.startsWith('station:')) continue;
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

    const slopeCtrlDeg = sampleTerrainSlopeDeg(navMap, cxCtrl, cyCtrl);
    let turn: number;
    let travel: number;

    const effectiveMods = this.getEffectiveUnderlyingModules();
    const useUnderlyingNav =
      this.getRsiNavEnabled() && effectiveMods.controllerId !== 'baseline_astar';

    if (useUnderlyingNav) {
      const navRes = stepRsiUnderlyingNav({
        terrain: navMap,
        evidenceModel: this.evidenceModel,
        depthGuard: this.perception?.guard,
        robot,
        mapping,
        moduleId: this.getRsiNavModuleId(),
        poseEst: ctrlPose,
        targetXY: [target[0], target[1]],
        dt,
        slopeDeg: slopeCtrlDeg,
        validScanPct: this.snapshot.validScanPct,
        rayHits: this.snapshot.rayHits,
        dynamicObstacles: egoObsBase.nearbyDynamic,
        egoObservedBase: egoObsBase,
        egoObservedExtended: egoObsExt,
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
      // Keep the direction of a zero-speed recovery scan across bearing sign
      // changes outside the final waypoint (leave GNSS hold recovery alone).
      // Forward motion must still be selected by the normal arc guard.
      if (highlandsOnlineTrail && Math.hypot(cxCtrl - goalXY[0], cyCtrl - goalXY[1]) > wpReach &&
          navRes.activeBackend === 'guarded_arc' && (navRes.blocked || this.blockedScanSec > 0) &&
          navRes.chosenV === 0 && navRes.travelDist === 0 && navRes.chosenW !== 0) {
        if (this.blockedScanSec >= 1 && navRes.blocked && this.consecutiveBlocks && this.lastChosenW * navRes.chosenW < 0) {
          navRes.chosenW *= -1;
          navRes.deltaYaw *= -1;
          navRes.state.chosenW = navRes.chosenW;
        }
        this.blockedScanSec += dt;
        if (this.blockedScanSec >= 6 - 1e-8) {
          navRes.deltaYaw = navRes.chosenW = navRes.state.chosenW = 0;
          this.snapshot.status = this.snapshot.outcome = 'stopped_blocked';
          this.snapshot.velocityMps = 0;
          this.snapshot.statusMessage = '连续 6 秒未找到安全前进轨迹，已停止，请重新选点';
        }
      } else {
        this.blockedScanSec = 0;
      }
      turn = navRes.deltaYaw;
      travel = navRes.travelDist;
      this.lastChosenV = navRes.chosenV;
      this.lastChosenW = navRes.chosenW;
      this.heldDetourSteps = navRes.nextHeldDetourSteps;
      if (navRes.blocked) {
        this.consecutiveBlocks++;
        this.snapshot.gateBlockCount++;
      } else {
        this.consecutiveBlocks = 0;
      }
      let triggeredReplan = false;
      if (navRes.requestBypassReplan && this.snapshot.stepCount - this.lastReplanStep >= 3) {
        const replanned = this.planSlopeAwarePath([cxCtrl, cyCtrl], goalXY);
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
        });
      }
      this.snapshot.rsiNavState = {
        ...navRes.state,
        policySource: this.policySource,
        policyHash: currentHash,
        ruleFireCounts: nextCounts,
      };
    } else {
      const yawDiff = wrapAngle(desiredYaw - cyawCtrl);
      const maxTurn = robot.maxTurnRateRad * dt * (small ? 1.45 : 1.0);
      const deltaYaw = clamp(yawDiff, -maxTurn, maxTurn);
      turn = deltaYaw;

      const slopeFactor = clamp(1 - (slopeCtrlDeg / (robot.maxSlopeDeg * 1.3)) * 0.45, 0.35, 1.0);
      const latencyFactor = this.config.asyncLatencyNoise ? 0.86 : 1.0;
      const speed =
        robot.maxSpeedMps * (small ? 0.55 : 1.0) * slopeFactor * gateSlowdown * latencyFactor;

      // Turn in place before a sharp bend and never overshoot a tight waypoint (in SLAM frame).
      travel = byStationEst
        ? Math.abs(yawDiff) > 0.42
          ? 0
          : Math.min(speed * dt, Math.hypot(target[0] - cxCtrl, target[1] - cyCtrl))
        : speed * dt;
      this.lastChosenV = travel / Math.max(1e-4, dt);
      this.lastChosenW = deltaYaw / Math.max(1e-4, dt);
      this.lastNavActionSig = `baseline_astar|v=${this.lastChosenV.toFixed(3)}|w=${this.lastChosenW.toFixed(3)}|replan=0|blk=${travel <= 1e-6 ? 1 : 0}`;
      if (this.recordStepTrace) {
        this.stepActionTrace.push({
          step: this.snapshot.stepCount,
          activePredicates: [],
          firedRules: [],
          actionSig: this.lastNavActionSig,
        });
      }

      this.snapshot.rsiNavState = {
        ...this.snapshot.rsiNavState,
        enabled: false,
        activeBackend: 'baseline_astar',
        chosenV: this.lastChosenV, chosenW: this.lastChosenW,
        evidence: terrainEvidence(navMap, this.evidenceModel, robot.maxSlopeDeg)(cxCtrl, cyCtrl),
        controllerId: effectiveMods.controllerId,
        activeMechanisms: effectiveMods.mechanisms,
        arcPreview: [],
      };
    }

    return { turn, travel };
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

    // Prepare dynamic obstacle velocities before continuous relative sweep
    for (const d of this.snapshot.dynamicObstacles) {
      if (!d.active) continue;
      if (Math.hypot(d.x - this.plantPose[0], d.y - this.plantPose[1]) > (small ? 4.5 : 22)) {
        d.vx = -d.vx;
        d.vy = -d.vy;
      }
    }

    const [px, py, pz, pyaw] = this.plantPose;
    const goalXY = this.getGoalXY();
    const distToGoal = Math.hypot(goalXY[0] - px, goalXY[1] - py);

    const goalRadius = this.terrain.tasks.goal_success_radius_m || (small ? 0.45 : 2.5);
    const radius = getRobotCollisionRadius(robot.id, this.terrain);
    const bodyHeightM = getRobotBodyHeightM(robot.id);

    const goalBlocked = Boolean(
      sweptCollision(this.terrain, [], goalXY[0], goalXY[1], goalXY[0], goalXY[1], 0.02, {
        ignoreStation: true,
        ignoreDynamic: true,
        bodyHeightM,
      })
    );
    const arrivalBlocked =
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
      this.snapshot.rsiNavState.chosenV = this.snapshot.rsiNavState.chosenW = 0;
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

    this.captureOnboardFrame();
    const [cxCtrl, cyCtrl] = this.snapshot.poseSlam;
    const slopeDeg = sampleTerrainSlopeDeg(this.terrain, px, py);
    const { turn, travel: wheelTravel } = this.decideMotion(dt);
    if (this.snapshot.status !== 'running') return;
    // The synthetic wheel encoder reports commanded displacement. Ground motion
    // is reduced by traction on labeled surfaces, independently of the learned priors.
    const surfaceIndex = Math.round((py - this.terrain.minY) / this.terrain.stepY) * this.terrain.cols +
      Math.round((px - this.terrain.minX) / this.terrain.stepX);
    const material = this.terrain.surfaceClasses?.[surfaceIndex];
    const traction = material === 'wet_mud' ? 0.42 : material === 'ice_slick' ? 0.25 :
      material === 'tall_grass' ? 0.94 : 1;
    const travel = wheelTravel * traction;
    const newYaw = wrapAngle(pyaw + turn);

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

    const strictStopOnCollision = this.config.stopOnCollision !== false;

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

      const eps = contact.isStation ? 0.005 : 0.004;
      const safeFrac = contact.initialOverlap
        ? 0
        : Math.max(0, contact.fraction - eps / Math.max(travel, eps));
      nx = px + (nx - px) * safeFrac;
      ny = py + (ny - py) * safeFrac;

      if (contact.isStation || strictStopOnCollision) {
        this.snapshot.status = 'stopped_blocked';
        this.snapshot.outcome = 'stopped_blocked';
        this.snapshot.velocityMps = 0;
        this.lastChosenV = 0;
        this.lastChosenW = 0;
        this.snapshot.statusMessage = contact.isStation
          ? `变电站${contact.label}阻挡，机器人已刹停，请重新规划`
          : `与${contact.label}发生物理接触，机器人已碰撞刹停（接触 ${this.snapshot.contactEventCount} 次 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
      } else {
        // Explicit soft-contact recovery mode (`stopOnCollision: false`): never tangent-slide through obstacle; hold & replan from SLAM pose
        this.snapshot.statusMessage = `与${contact.label}发生物理接触（接触 ${this.snapshot.contactEventCount} 次 · 正在避让/重规划 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
        this.consecutiveBlocks++;
        if (this.consecutiveBlocks === 2) {
          const replanned = this.planSlopeAwarePath([cxCtrl, cyCtrl], goalXY);
          if (replanned.length >= 2) {
            this.snapshot.plannedPath = replanned;
            this.waypointIdx = 1;
          }
        }
        if (this.consecutiveBlocks >= 10) {
          this.snapshot.status = 'stopped_blocked';
          this.snapshot.outcome = 'stopped_blocked';
          this.snapshot.velocityMps = 0;
          this.snapshot.statusMessage = `${contact.label}阻挡，已停靠（接触 ${this.snapshot.contactEventCount} 次 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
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
        // Rigid contact stop/bounce for the dynamic obstacle so bodies never interpenetrate
        d.vx = -d.vx;
        d.vy = -d.vy;
        if (strictStopOnCollision) {
          this.snapshot.status = 'stopped_blocked';
          this.snapshot.outcome = 'stopped_blocked';
          this.snapshot.velocityMps = 0;
          this.lastChosenV = 0;
          this.lastChosenW = 0;
          this.snapshot.statusMessage = `与动态障碍(${d.id})发生物理接触，机器人已碰撞刹停（接触 ${this.snapshot.contactEventCount} 次 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
        } else if (this.snapshot.status === 'running') {
          this.snapshot.statusMessage = `与动态障碍发生物理接触（接触 ${this.snapshot.contactEventCount} 次 · 正在避让 · 最大穿透 ${this.snapshot.maxPenetrationM.toFixed(3)} m）`;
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
    const nz = sampleTerrainHeight(this.terrain, nx, ny);
    const stepDist = Math.hypot(nx - px, ny - py);

    // Update SLAM pose estimate: real 2D EKF+LiDAR backend vs synthetic drift telemetry
    let sx: number;
    let sy: number;
    let sz: number;
    let syaw: number;
    let ate: number;
    let rpe: number;
    const validScanPctNow = this.perception?.guard?.markLocalUnknown ? 0 :
      this.config.asyncLatencyNoise ? 98.4 + this.rand() * 1.6 : 100.0;

    const previous = this.snapshot.poseSlam;
    const navMap = this.getNavigationTerrain();
    const idx = Math.round((previous[1] - navMap.minY) / navMap.stepY) * navMap.cols +
      Math.round((previous[0] - navMap.minX) / navMap.stepX);
    const surface = navMap.surfaceClasses?.[idx] ?? 'gravel';
    if (wheelTravel > 0.001 && !contact) {
      this.evidenceModel.updateSlipFeedback(surface, clamp(1 - stepDist / wheelTravel, 0, 1));
    }
    if (this.config.slamId === 'glam_submap_1km') {
      // Integrate gyro white noise in simulation time. A fixed per-render-step
      // angle made heading variance grow in proportion to browser frame rate.
      const heading = previous[3] + turn + this.randSigned() * 0.001 * Math.sqrt(dt);
      const encoder = contact ? 0 : wheelTravel;
      const noise = encoder * this.randSigned() * slam.driftRatePerM;
      const submap = this.perception!.submap!;
      submap.setEstimatedPose([previous[0], previous[1], previous[3]]);
      const estimate = submap.stepOdometryAndMap({
        deltaX: encoder * Math.cos(heading), deltaY: encoder * Math.sin(heading),
        driftIncrementXY: [noise * Math.cos(heading), noise * Math.sin(heading)],
        deltaYaw: heading - previous[3], timeSec: this.snapshot.simTimeSec + dt,
      });
      [sx, sy, syaw] = estimate;
      syaw = wrapAngle(syaw);
      sz = previous[2] + (nz - pz);
      ate = Math.hypot(sx - nx, sy - ny);
      rpe = Math.hypot(sx - previous[0] - (nx - px), sy - previous[1] - (ny - py));
    } else if (this.config.slamId === 'ekf_odom_lidar_2d') {
      if (!this.realSlamBackend) {
        this.realSlamBackend = new EkfOdomLidar2DBackend(this.terrain, [px, py, pyaw], {
          initialEstimate: [previous[0], previous[1], previous[3]],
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
      sz = previous[2] + (nz - pz);
      syaw = ekfStep.poseEst[2];
      ate = ekfStep.ateM;
      rpe = ekfStep.rpeM;
    } else {
      const noiseFactor =
        slam.noiseMultiplier *
        (this.config.asyncLatencyNoise ? 1.55 : 1.0) *
        (1 + (slopeDeg / 35) * slam.degradationSensitivity);

      const driftInc = slam.driftRatePerM * stepDist * noiseFactor;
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
      sz = previous[2] + (nz - pz);
      syaw = wrapAngle(newYaw + this.slamDriftYaw);

      ate =
        Math.hypot(sx - nx, sy - ny) +
        slam.baselineAteM * (small ? 0.35 : 1.0) * (0.45 + 0.1 * this.rand());
      rpe = slam.rpeBaseM * noiseFactor * (0.8 + 0.4 * this.rand());
    }
    const clearance = clamp(
      robot.nominalClearanceM - (slopeDeg > 18 ? 0.018 : 0.006) * this.rand(),
      0.18,
      0.85
    );

    if (this.snapshot.status === 'stopped_blocked') {
      this.snapshot.rsiNavState.chosenV = this.snapshot.rsiNavState.chosenW = 0;
    }
    this.snapshot.stepCount++;
    this.snapshot.simTimeSec += dt;
    this.snapshot.poseGt = [nx, ny, nz, newYaw];
    this.plantPose = [nx, ny, nz, newYaw];
    this.snapshot.poseSlam = [sx, sy, sz, syaw];
    if (this.perception?.submap) {
      this.gnss.record(this.snapshot.simTimeSec, sx, sy);
      // A stationary estimate at the goal is not authority to declare arrival.
      // Keep the read-only receiver alive, and never steer from the evaluator's distance.
      this.stationaryAtEstimateSec = Math.hypot(sx - goalXY[0], sy - goalXY[1]) < 0.1 &&
        wheelTravel < 0.01 * dt ? this.stationaryAtEstimateSec + dt : 0;
      if (this.snapshot.status === 'running' && this.stationaryAtEstimateSec >= 2) {
        this.pause();
        this.waitingForFix = true;
        this.snapshot.rsiNavState.chosenV = this.snapshot.rsiNavState.chosenW = 0;
        this.snapshot.statusMessage = '估计已到目标，尚未确认抵达。等待 GNSS 纠偏后自动重规划。';
      }
    }
    this.snapshot.slamTelemetryMode = slam.mode;
    this.snapshot.velocityMps = contact || !dt ? 0 : stepDist / dt;
    this.snapshot.currentSlopeDeg = sampleTerrainSlopeDeg(this.terrain, nx, ny);
    this.snapshot.groundClearanceM = clearance;
    this.snapshot.ateM = ate;
    this.snapshot.rpeM = rpe;
    this.snapshot.pathLengthM += stepDist;
    this.snapshot.remainingDistM = Math.hypot(goalXY[0] - nx, goalXY[1] - ny);
    this.snapshot.validScanPct = validScanPctNow;

    if (!this.headlessRollout && (contact || this.snapshot.stepCount % 2 === 0)) {
      this.snapshot.gtPath.push([nx, ny, nz]);
      this.snapshot.slamPath.push([sx, sy, sz]);
      this.snapshot.rayHits = this.computeRayScan(nx, ny, newYaw, [sx, sy, sz, syaw]);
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

  public comparePoliciesPairedRollout(...args: Parameters<RsiSimulationEngine['pairedRollout']>) {
    return this.finishRollout(this.pairedRollout(...args));
  }

  private finishRollout<T>(steps: Generator<string,T>): T {
    let step = steps.next();
    while (!step.done) step = steps.next();
    return step.value;
  }

  private *pairedRollout(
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
  ): Generator<string, {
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
  }> {
    const baseEval = yield* this.evaluateSplitByRollout(routes, basePolicy, true);
    const candEval = yield* this.evaluateSplitByRollout(routes, candPolicy, true);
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
      const nSteps = Math.max(bTr.length, cTr.length);
      for (let si = 0; si < nSteps; si++) {
        const ba = bTr[si]?.actionSig ?? '<ended>';
        const ca = cTr[si]?.actionSig ?? '<ended>';
        if (ba !== ca) {
          actionDiffCount++;
          if (!firstActionDiff) {
            const preds = cTr[si]?.activePredicates ?? bTr[si]?.activePredicates ?? [];
            firstActionDiff = {
              routeId: routes[ri].route_id,
              step: si,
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

  private *evaluateSplitByRollout(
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
  ): Generator<string, {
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
      }>
    >;
  }> {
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
      sim.applyPolicyParams(policy);
      sim.start();
      const maxSteps = computeFairRouteBudget(r, robot, this.terrain, dtRollout);
      for (let i = 0; i < maxSteps && sim.getSnapshot().status === 'running'; i++) {
        sim.step(dtRollout);
        yield r.route_id;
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
  public triggerRsiGeneration(opts?: {proposalType?: 'symbolic_rule' | 'param_tuning'}) {
    return this.finishRollout(this.generatePolicy(opts));
  }

  // Browser and headless evaluation consume the very same rollout generator.
  public async generateInSlices(progress: (label: string) => void, cancelled: () => boolean) {
    const steps = this.generatePolicy();
    const initial = this.snapshot;
    const key = () => JSON.stringify([this.config, this.policyHash, this.snapshot.rsiLedger.length]);
    const version = key();
    let count = 0;
    while (true) {
      if (cancelled() || initial !== this.snapshot || this.snapshot.liveSource || key() !== version) return;
      const until = performance.now() + 9;
      let label: string;
      do {
        const step = steps.next();
        if (step.done) return step.value;
        label = step.value;
        count++;
      } while (performance.now() < until);
      progress(label + ' · ' + count + ' 步');
      await new Promise<void>(resolve => setTimeout(resolve, 0));
    }
  }

  private *generatePolicy(opts?: {
    proposalType?: 'symbolic_rule' | 'param_tuning';
  }): Generator<string,RsiGenerationRecord> {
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
      online: onlineEnabled(this.config),
      rsiOn: rsiEnabled,
      rsiMod: moduleId,
      underlying: effectiveMods,
      lat: this.config.asyncLatencyNoise,
      dyn: this.config.dynamicObstacles,
      basePolicy,
    });

    if (!this.cachedBaseEval || this.cachedBaseEvalKey !== baseKey) {
      this.cachedBaseEval = {
        dev: yield* this.evaluateSplitByRollout(dev, basePolicy),
        protection: yield* this.evaluateSplitByRollout(protection, basePolicy),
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

    const devPaired = yield* this.pairedRollout(dev, basePolicy, candPolicy);
    const protPaired = yield* this.pairedRollout(protection, basePolicy, candPolicy);
    candDev = devPaired.candEval;
    candProt = protPaired.candEval;
    actionDiffCount = devPaired.actionDiffCount + protPaired.actionDiffCount;
    firstActionDiff = devPaired.firstActionDiff ?? protPaired.firstActionDiff;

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
      online: onlineEnabled(this.config),
        rsiOn: rsiEnabled,
        rsiMod: moduleId,
        underlying: effectiveMods,
        lat: this.config.asyncLatencyNoise,
        dyn: this.config.dynamicObstacles,
        basePolicy: candPolicy,
      });
      this.snapshot.activePolicyVersion = `v${genNum} (${candLabel.split(':')[0]})`;
      reason = proposedRule
        ? `实测重放 ${totalRolloutRoutes} 条轨迹 (${totalRolloutSteps} 步) 同速规则通过双集门控，规则 ${proposedRuleKey} 命中 ${proposedFireCount} 次、动作差异 ${actionDiffCount} 步 (Δt ${devDeltaTimeSec.toFixed(2)}s)`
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
      reason = `untriggered: 同速规则 ${proposedRuleKey} 命中 ${proposedFireCount} 次、动作差异 ${actionDiffCount} 步，未触发真实机制作用，拒绝无效晋升`;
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
      ruleFireCounts: combinedFireCounts,
    };

    const record: RsiGenerationRecord = {
      generation: genNum,
      timestamp: new Date().toLocaleTimeString('zh-CN', { hour12: false }),
      candidateLabel: candLabel,
      proposalType,
      evalMode: 'closed_loop_rollout',
      rolloutRoutes: totalRolloutRoutes,
      rolloutSteps: totalRolloutSteps,
      devMeanSpl: Number(candDev.meanSpl.toFixed(4)),
      protectionMeanSpl: Number(candProt.meanSpl.toFixed(4)),
      devSuccessRate: Number(candDev.successRate.toFixed(4)),
      protectionSuccessRate: Number(candProt.successRate.toFixed(4)),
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
      status: promoted ? 'PROMOTED' : 'REJECTED',
      reason,
    };

    this.snapshot.rsiLedger = [...this.snapshot.rsiLedger, record];
    this.snapshot.statusMessage = promoted
      ? `RSI Gen ${genNum} 闭环重放晋升 (${totalRolloutRoutes} 轨/${totalRolloutSteps} 步 · ΔSPL ${devDelta >= 0 ? '+' : ''}${devDelta.toFixed(4)} · Δt ${devDeltaTimeSec.toFixed(2)}s)`
      : `RSI Gen ${genNum} 闭环重放被双集门拦截 (${totalRolloutRoutes} 轨/${totalRolloutSteps} 步)，保持 ${this.snapshot.activePolicyVersion}`;

    return record;
  }
}
