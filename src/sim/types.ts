export type HighlandsId = 'wild_A' | 'wild_B' | 'wild_C';
export type IndoorScanId =
  | 'indoor_floor1'
  | 'indoor_stairs'
  | 'indoor_meeting1'
  | 'indoor_meeting2'
  | 'indoor_office3'
  | 'indoor_kosmo1124';
export type SceneId =
  | IndoorScanId
  | 'ashara_miami'
  | 'ashara_drive'
  | HighlandsId
  | 'highlands_1km'
  | 'stump'
  | 'bicycle'
  | 'garden'
  | 'train'
  | 'truck'
  | 'pondicherry_nurec';

export type RobotId = 'go2' | 'go1_sss' | 'hunter_se' | 'g1';
export type SlamId =
  | 'fast_livo2'
  | 'fast_lio2'
  | 'r_voxelmap'
  | 'kiss_icp'
  | 'orb_slam3_vio'
  | 'ekf_odom_lidar_2d';
export type MappingId = '3dgs_physics' | 'elevation_slope' | 'voxel_raycaster' | 'coremem_dual';
export type RsiNavModuleId =
  | 'guarded_pursuit'
  | 'guarded_arc'
  | 'regime_cegis_54d'
  | 'symbolic_guard_56';
export type FieldHarnessBackend = 'guarded_pursuit' | 'guarded_arc';
export type RsiNavBackend =
  | 'baseline_astar'
  | FieldHarnessBackend
  | 'pure_pursuit'
  | 'dwa'
  | 'mppi';
export type LocalControllerId =
  | 'auto'
  | 'baseline_astar'
  | 'guarded_pursuit'
  | 'guarded_arc'
  | 'pure_pursuit'
  | 'dwa'
  | 'mppi';
export type PolicySourceId = 'ts_demo_template' | 'python_export';

export interface RsiMechanismFlags {
  regimeRouter: boolean;
  cegisRepair: boolean;
  statTravGate: boolean;
  symbolicRules: boolean;
  extendedSurvey: boolean;
  bypassReplan: boolean;
}

export interface UnderlyingModuleConfig {
  controllerId: LocalControllerId;
  policySource: PolicySourceId;
  mechanisms: RsiMechanismFlags;
  isaac45RefEnabled: boolean;
}

export interface LocalControllerProfile {
  id: LocalControllerId;
  name: string;
  shortName: string;
  family: 'auto' | 'fieldharness' | 'classical' | 'baseline';
  description: string;
  accentColor: string;
}
export type RsiRegime = 'regime:open' | 'regime:tight' | 'regime:detour' | 'regime:dropout';
export type GuardPredicate =
  | 'occluded_cue'
  | 'tight_clearance'
  | 'noisy_scan'
  | 'contact_loss_seen'
  | 'recent_blocks'
  | 'blackout_active'
  | 'recovery_mode'
  | 'open_corridor';
export type CameraMode = 'follow' | 'tactical' | 'overview' | 'fpv';

export interface SceneProfile {
  id: SceneId;
  name: string;
  shortName: string;
  isSmall3dgs: boolean;
  sourceFile: string;
  extentM: [number, number];
  validAreaM2: number;
  obstacleCount: number;
  taskCount: number;
  description: string;
}

export interface BuildMeta {
  seed: number;
  step_m: number;
  source: string;
  height_m: [number, number];
  slope_deg_p50_p90_p99_max: [number, number, number, number];
  vertices: number;
  triangles: number;
  counts: {
    rocks: number;
    trees: number;
    bushes: number;
    logs: number;
  };
  safe_candidates: number;
  usd_sha256: string;
  input_pitch_m?: number;
  design_m_per_code?: number;
}

export interface TaskRoute {
  start_idx: number;
  goal_idx: number;
  start_xyz: [number, number, number];
  goal_xyz: [number, number, number];
  goal_distance_m: number;
  initial_yaw_rad: number;
  elev_delta_m: number;
  slope_ratio: number;
  start_clearance_m: number;
  goal_clearance_m: number;
  corridor_obstacles: number;
  obstacle_types: Record<string, number>;
  route_id: string;
  split: 'dev' | 'protection' | 'confirm';
  max_nav_steps: number;
  astar_path_xy_m?: Array<[number, number]>;
  difficulty?: string;
}

export interface TasksPayload {
  schema: string;
  seed: number;
  usd: string;
  goal_success_radius_m: number;
  splits: {
    dev: TaskRoute[];
    protection: TaskRoute[];
    confirm: TaskRoute[];
  };
}

export type ObstacleKind =
  | 'rocks'
  | 'trees'
  | 'bushes'
  | 'logs'
  | 'tree_or_pole'
  | 'barrier_wall'
  | 'rigid_entity';

export interface ObstacleInstance {
  parkedVehicle?: string;
  kind: ObstacleKind;
  x: number;
  y: number;
  z: number;
  radius: number;
  scale: number;
  yaw: number;
  collidable: boolean;
  sizeXY?: [number, number];
  zRange?: [number, number];
  stationPart?: string;
  rectXY?: [number, number, number, number];
  colorRgb?: [number, number, number];
  heightM?: number;
  widthM?: number;
  shrubSpecies?: number;
  treeSpecies?: number;
}

export interface MiamiIntegrityStatus {
  ready: boolean;
  physicsEnabled: boolean;
  warnings: string[];
  assetHashes?: Record<string, string>;
}

export type SurfaceMaterialId =
  | 'grass'
  | 'bedrock'
  | 'gravel'
  | 'mud'
  | 'pebble'
  | 'pine_litter'
  | 'earth_slope';

export interface TerrainData {
  sceneId: SceneId;
  isSmall3dgs: boolean;
  rows: number;
  cols: number;
  gridSize: number; // cols (equals rows on square Highlands)
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
  stepX: number;
  stepY: number;
  stepM: number;
  minZ: number;
  maxZ: number;
  heights: Float32Array;
  slopesDeg: Float32Array;
  surfaceGrid?: Uint8Array;
  surfaceWeights?: Float32Array;
  earthWeights?: Float32Array;
  canopyDensity?: Float32Array;
  validCells?: Uint8Array;
  visualGlbUrl?: string;
  drive?: import('./drive').DriveData;
  miami?: import('./miami').MiamiData;
  miamiIntegrity?: MiamiIntegrityStatus;
  indoorScan?: import('./indoorScan').IndoorScanData;
  trenchSupport?: import('./trenchPhysics').TrenchSupportPatch;
  hasWater?: boolean;
  station?: import('./station').StationBox[];
  obstacles: ObstacleInstance[];
  tasks: TasksPayload;
  buildMeta: BuildMeta;
}

export interface RobotProfile {
  id: RobotId;
  name: string;
  shortName: string;
  locomotion: string;
  sensors: string;
  maxSpeedMps: number;
  maxSlopeDeg: number;
  maxTurnRateRad: number;
  nominalClearanceM: number;
  sensorRangeM: number;
  fovDeg: number;
  hasLidar30m: boolean;
  hasMonocularRgb10m: boolean;
  color: string;
}

export interface SlamProfile {
  id: SlamId;
  name: string;
  shortName: string;
  modality: string;
  mode: 'simulated_telemetry' | 'real_backend';
  baselineAteM: number;
  driftRatePerM: number;
  rpeBaseM: number;
  loopClosureGain: number;
  degradationSensitivity: number; // sensitivity to featureless/steep/noise
  noiseMultiplier: number;
  color: string;
}

export interface MappingProfile {
  id: MappingId;
  name: string;
  shortName: string;
  description: string;
  reviewCostFactor: number;
  safetyMarginM: number;
  supportsMemoryRevoke: boolean;
  accentColor: string;
}

export interface GuardRule {
  predicate: GuardPredicate;
  action: string;
}

export interface RsiArcCandidate {
  points: Array<[number, number, number]>;
  selected: boolean;
  safe: boolean;
}

export interface RsiNavProfile {
  id: RsiNavModuleId;
  name: string;
  shortName: string;
  tier: string;
  description: string;
  defaultBackend: FieldHarnessBackend;
  usesRegimeRouter: boolean;
  usesCegisRepair: boolean;
  usesSymbolicRules: boolean;
  maxCruiseSpeedMps: number;
  arcTurnThresholdRad: number;
  arcClearanceMarginM: number;
  routeOpenClearanceM: number;
  accentColor: string;
}

export interface ExportedPolicyMeta {
  artifactKind: 'evolved_policy' | 'synthetic_example';
  isSyntheticExample: boolean;
  version: string;
  arm: string;
  seed: number;
  parentHash: string | null;
  policyHash: string;
  signatureSha256: string;
  signatureVerified: boolean;
  effectiveDepth: number;
  promotions?: number;
  overallSr?: number;
  collisionsTotal?: number;
  simCalls?: number;
}

export interface RsiNavRuntimeState {
  enabled: boolean;
  moduleId: RsiNavModuleId;
  activeBackend: RsiNavBackend;
  regime: RsiRegime;
  grantVersion: number;
  freeRadiusM: number;
  travLowerBound: number;
  travThreshold: number;
  statTravEnabled: boolean;
  effectiveSpeedCapMps: number;
  effectiveArcMarginM: number;
  activePredicates: GuardPredicate[];
  firedRules: string[];
  activeGuardRules: GuardRule[];
  cegisCounterexampleCount: number;
  cegisRepairCount: number;
  lineageRollbackCount: number;
  arcPreview: RsiArcCandidate[];
  policySource?: PolicySourceId;
  policyHash?: string;
  exportedPolicyMeta?: ExportedPolicyMeta;
  ruleFireCounts?: Record<string, number>;
  controllerId?: LocalControllerId;
  activeMechanisms?: RsiMechanismFlags;
  extendedSurveyEnabled?: boolean;
  bypassReplanEnabled?: boolean;
}

export interface MemoryAnchor {
  id: string;
  x: number;
  y: number;
  z: number;
  radius: number;
  status: 'written' | 'protected' | 'revoked';
  createdStep: number;
  grazingAngleDeg: number;
}

export interface DynamicObstacle {
  id: string;
  x: number;
  y: number;
  vx: number;
  vy: number;
  radius: number;
  active: boolean;
}

export type LlmProviderId = 'gemini' | 'openai_compatible' | 'mock';
export type LlmThinkingLevel = 'low' | 'medium' | 'off';

export interface LlmProposerConfig {
  provider: LlmProviderId;
  endpoint: string;
  model: string;
  thinkingLevel: LlmThinkingLevel;
  temperature: number;
  apiKey: string;
}

export interface LlmProposalInput {
  diagnosis: string;
  proposalType: 'symbolic_rule' | 'param_tuning';
  label: string;
  marginDelta: number;
  cadenceDelta: number;
  speedDelta: number;
  rule: GuardRule | null;
  meta?: {
    provider: string;
    model: string;
    thinkingLevel?: string;
    latencyMs?: number;
    endpointUsed?: string;
  };
}

export type InMotionAnomalyKind =
  | 'gate_block'
  | 'contact_risk'
  | 'stall'
  | 'slam_drift'
  | 'scan_drop'
  | 'steep_slope'
  | 'episode_failure';

export interface InMotionAnomalyEvent {
  id: string;
  timestamp: string;
  simTimeSec: number;
  stepCount: number;
  severity: 'warn' | 'critical';
  kind: InMotionAnomalyKind;
  summary: string;
  pose: [number, number, number];
  triggeredLlm?: boolean;
  telemetry: {
    velocityMps: number;
    remainingDistM: number;
    ateM: number;
    validScanPct: number;
    groundClearanceM: number;
    currentSlopeDeg: number;
    gateBlockCount: number;
    contactEventCount: number;
    regime: string;
  };
}

export interface PolicyDiffSummary {
  marginBefore: number;
  marginAfter: number;
  cadenceBefore: number;
  cadenceAfter: number;
  speedBefore: number;
  speedAfter: number;
  addedRule?: string | null;
}

export interface RsiGenerationRecord {
  generation: number;
  timestamp: string;
  candidateLabel: string;
  versionAfter?: string;
  proposalType?: 'symbolic_rule' | 'param_tuning' | 'ts_demo_template';
  evalMode?: 'closed_loop_rollout';
  rolloutRoutes?: number;
  rolloutSteps?: number;
  devMeanSpl?: number;
  protectionMeanSpl?: number;
  baselineDevMeanSpl?: number;
  baselineProtectionMeanSpl?: number;
  devSuccessRate?: number;
  protectionSuccessRate?: number;
  baselineDevSuccessRate?: number;
  baselineProtectionSuccessRate?: number;
  devDeltaTimeSec?: number;
  devDeltaSpl: number;
  protectionDeltaSpl: number;
  devCollisions: number;
  protectionCollisions: number;
  baselineDevCollisions: number;
  baselineProtectionCollisions: number;
  ruleFireCounts?: Record<string, number>;
  actionDiffCount?: number;
  firstActionDiff?: {
    routeId: string;
    step: number;
    activePredicates: string[];
    baselineAction: string;
    candidateAction: string;
  } | null;
  policyHash?: string;
  parentHash?: string;
  llmProvider?: string;
  llmModel?: string;
  llmThinkingLevel?: string;
  llmDiagnosis?: string;
  llmLatencyMs?: number;
  policyDiff?: PolicyDiffSummary;
  status: 'BASELINE' | 'PROMOTED' | 'REJECTED';
  reason: string;
}

export interface TelemetryPoint {
  step: number;
  ateM: number;
  rpeM: number;
  clearanceM: number;
}

export interface SimConfig {
  sceneId: SceneId;
  robotId: RobotId;
  slamId: SlamId;
  mappingId: MappingId;
  rsiNavEnabled?: boolean;
  rsiNavModuleId?: RsiNavModuleId;
  underlyingModules?: UnderlyingModuleConfig;
  routeId: string;
  asyncLatencyNoise: boolean;
  dynamicObstacles: boolean;
  speedMultiplier: number;
  cameraMode: CameraMode;
  customGoal: [number, number] | null;
  trenchPhysicsEnabled?: boolean;
  goalSuccessRadiusM?: number;
  forcedDrive?: { vMps: number; wRadps: number; bypassEdgeGuard: boolean } | null;
}

export type SimOutcome =
  | 'ready'
  | 'running'
  | 'paused'
  | 'arrived_clean'
  | 'arrived_with_contact'
  | 'stopped_blocked'
  | 'timeout';

export interface SimSnapshot {
  status: 'loading' | 'ready' | 'running' | 'paused' | 'arrived' | 'stopped_blocked' | 'timeout';
  outcome: SimOutcome;
  stepCount: number;
  simTimeSec: number;
  poseGt: [number, number, number, number]; // x, y, z, yaw
  poseSlam: [number, number, number, number];
  velocityMps: number;
  currentSlopeDeg: number;
  groundClearanceM: number;
  surfaceMaterialId?: SurfaceMaterialId;
  surfaceLabel?: string;
  surfaceFriction?: number;
  surfaceSlipPct?: number;
  surfaceSinkageM?: number;
  canopyLightFactor?: number;
  ateM: number;
  rpeM: number;
  spl: number;
  pathLengthM: number;
  optimalDistanceM: number;
  remainingDistM: number;
  validScanPct: number;
  reviewCount: number;
  gateBlockCount: number;
  collisionCount: number;
  contactEventCount: number;
  contactDurationSec: number;
  maxPenetrationM: number;
  inContact: boolean;
  slamTelemetryMode: 'simulated_telemetry' | 'real_backend';
  memoryWrittenCount: number;
  memoryRevokedCount: number;
  memoryProtectedCount: number;
  activeRoute: TaskRoute | null;
  gtPath: Array<[number, number, number]>;
  slamPath: Array<[number, number, number]>;
  plannedPath: Array<[number, number, number]>;
  rayHits: Array<[number, number, number, boolean]>;
  anchors: MemoryAnchor[];
  dynamicObstacles: DynamicObstacle[];
  telemetryHistory: TelemetryPoint[];
  rsiLedger: RsiGenerationRecord[];
  activePolicyVersion: string;
  statusMessage: string;
  rsiNavState: RsiNavRuntimeState;
  physicsEngine?: string;
  poseAttitude?: [number, number];
  verticalVelMps?: number;
  trenchTelemetry?: import('./trenchPhysics').TrenchPhysicsTelemetry;
}
