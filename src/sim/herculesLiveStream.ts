import { parseGnssFix, type GnssFix } from './gnssFusion';
/**
 * Read-only WebSocket sensor frame protocol aligned with `hercules_cosysairsim`.
 *
 * Hard safety invariants:
 * 1. `hardware_output_enabled` is permanently locked to `false` (strictly read-only ingress;
 *    no actuation / control / teleop packet may ever be emitted).
 * 2. Strict SLAM pose isolation: `extractSlamSafeObservation()` strips any offline `gt_pose_enu`
 *    field and exposes ONLY `poseSlam` + ego-frame sensor payloads to navigation/planning modules.
 */

export const HERCULES_LIVESTREAM_SCHEMA = 'hercules_cosysairsim_v1' as const;
export const HERCULES_HARDWARE_OUTPUT_ENABLED = false as const;

export const LWIR_SCHEMA = 'lwir_frame_v1' as const;

export type HerculesSensorModality = 'rgb' | 'lwir' | 'nvg' | 'lidar';

export interface HerculesImageFrameMeta {
  width: number;
  height: number;
  encoding: 'jpeg' | 'png' | 'png16' | 'ktx2' | 'float32' | 'url';
  timestamp_ns: number;
  fov_deg?: number;
  uri?: string;
}

export interface HerculesLwirFrameMeta extends HerculesImageFrameMeta {
  min_temp_c: number;
  max_temp_c: number;
}

export interface LwirPacket {
  schema: typeof LWIR_SCHEMA;
  hardware_output_enabled: false;
  frame_id: number;
  lwir: HerculesLwirFrameMeta;
}

export type LwirFrame = Readonly<HerculesLwirFrameMeta & { frameId: number }>;

export interface HerculesNvgFrameMeta extends HerculesImageFrameMeta {
  gain_db?: number;
}

export interface HerculesLidarFramePacket {
  frame_id: 'base_link' | 'lidar_link';
  timestamp_ns: number;
  point_count: number;
  /** Flat [x, y, z, ...] in ego body/lidar frame (meters). */
  points_xyz?: Float32Array | number[];
}

export interface HerculesSensorPacket {
  schema: typeof HERCULES_LIVESTREAM_SCHEMA;
  hardware_output_enabled: false;
  frame_id: number;
  timestamp_ns: number;
  sim_time_sec: number;
  coord_frame: 'ENU';
  /** SLAM-estimated ego pose [x, y, z, yaw] in ENU meters / radians. */
  slam_pose_enu: [number, number, number, number];
  /** Optional offline GT pose for telemetry audit ONLY — NEVER forwarded to controllers. */
  gt_pose_enu?: [number, number, number, number];
  sensors: {
    rgb?: HerculesImageFrameMeta;
    lwir?: HerculesLwirFrameMeta;
    nvg?: HerculesNvgFrameMeta;
    lidar?: HerculesLidarFramePacket;
  };
}

export interface HerculesSlamObservation {
  readonly schema: typeof HERCULES_LIVESTREAM_SCHEMA;
  readonly hardwareOutputEnabled: false;
  readonly gtPoseStripped: true;
  readonly frameId: number;
  readonly timestampNs: number;
  readonly simTimeSec: number;
  readonly poseSlam: [number, number, number, number];
  readonly lidarPointsBody: Float32Array;
  readonly modalitiesPresent: HerculesSensorModality[];
  readonly maxSensorSkewMs: number;
  readonly rgb?: Readonly<HerculesImageFrameMeta>;
  readonly lwir?: Readonly<HerculesLwirFrameMeta>;
  readonly nvg?: Readonly<HerculesNvgFrameMeta>;
}

export interface HerculesLiveStreamStats {
  connected: boolean;
  readonly hardwareOutputEnabled: false;
  latestLwir?: Omit<LwirFrame, 'uri'>;
  receivedPackets: number;
  rejectedPackets: number;
  lastFrameId: number;
  lastSimTimeSec: number;
  lastSyncSkewMs: number;
  lastError: string | null;
}

export interface HerculesLiveStreamOptions {
  /** Maximum allowed timestamp skew across synchronized RGB/LWIR/NVG/LiDAR frames (ms). */
  maxSyncSkewMs?: number;
  onStatusChange?: () => void;
  /** Optional callback receiving ONLY SLAM-isolated observations (zero poseGt). */
  onGnss?: (fix: GnssFix) => boolean;
  onObservation?: (obs: HerculesSlamObservation) => void;
  /** Optional error callback for rejected/malformed/out-of-sync packets. */
  onError?: (err: Error) => void;
}

function isFinitePose4(v: unknown): v is [number, number, number, number] {
  return (
    Array.isArray(v) &&
    v.length === 4 &&
    v.every((n) => typeof n === 'number' && Number.isFinite(n))
  );
}

function validateSensorTimestamp(
  name: string,
  sensorTsNs: unknown,
  refTsNs: number,
  maxSkewNs: number
): number {
  if (typeof sensorTsNs !== 'number' || !Number.isFinite(sensorTsNs) || sensorTsNs < 0) {
    throw new Error(`Invalid timestamp_ns for sensor ${name}`);
  }
  const skewNs = Math.abs(sensorTsNs - refTsNs);
  if (skewNs > maxSkewNs) {
    throw new Error(
      `Sensor ${name} frame sync skew ${(skewNs / 1e6).toFixed(2)} ms exceeds limit ${(maxSkewNs / 1e6).toFixed(2)} ms`
    );
  }
  return skewNs;
}

// Whitelist the camera metadata. A URI is an opaque reference, never fetched by this bridge.
function readLwir(raw: unknown): Readonly<HerculesLwirFrameMeta> {
  if (!raw || typeof raw !== 'object') throw new Error('Missing LWIR frame');
  const { width, height, encoding, timestamp_ns, min_temp_c, max_temp_c, fov_deg, uri } =
    raw as HerculesLwirFrameMeta;
  if (!Number.isSafeInteger(width) || width <= 0 || !Number.isSafeInteger(height) || height <= 0 ||
      !['jpeg','png','png16','ktx2','float32','url'].includes(encoding)) {
    throw new Error('Invalid LWIR dimensions or encoding');
  }
  if (!Number.isFinite(timestamp_ns) || timestamp_ns < 0 ||
      !Number.isFinite(min_temp_c) || !Number.isFinite(max_temp_c) || min_temp_c > max_temp_c) {
    throw new Error('Invalid LWIR timestamp or temperature range');
  }
  if ((fov_deg !== undefined && !Number.isFinite(fov_deg)) ||
      (uri !== undefined && (typeof uri !== 'string' || !uri.trim())) || (encoding === 'url' && !uri)) {
    throw new Error('Invalid LWIR field of view or URI');
  }
  return Object.freeze({ width, height, encoding, timestamp_ns, min_temp_c, max_temp_c, fov_deg, uri });
}

function decodePacket(raw: string | ArrayBuffer | Record<string, unknown>): Record<string, unknown> {
  if (typeof raw === 'string') return JSON.parse(raw);
  if (raw instanceof ArrayBuffer) return JSON.parse(new TextDecoder().decode(raw));
  if (raw && typeof raw === 'object') return raw;
  throw new Error('Unsupported Hercules live stream payload type');
}

/**
 * Parses and validates a frame-synchronized HERCULES Cosys-AirSim sensor packet.
 * Rejects any packet that attempts to enable hardware output (`hardware_output_enabled !== false`).
 */
export function parseHerculesSensorPacket(
  raw: string | ArrayBuffer | Record<string, unknown>,
  maxSyncSkewMs = 50
): { packet: HerculesSensorPacket; maxSensorSkewMs: number } {
  const obj = decodePacket(raw);

  if (obj.schema !== HERCULES_LIVESTREAM_SCHEMA) {
    throw new Error(`Unsupported schema: expected ${HERCULES_LIVESTREAM_SCHEMA}, got ${String(obj.schema)}`);
  }
  if (obj.hardware_output_enabled !== false) {
    throw new Error('Safety violation: hardware_output_enabled must be strictly false (read-only stream)');
  }
  if (obj.coord_frame !== 'ENU') {
    throw new Error(`Unsupported coord_frame: expected ENU, got ${String(obj.coord_frame)}`);
  }
  if (typeof obj.frame_id !== 'number' || !Number.isInteger(obj.frame_id) || obj.frame_id < 0) {
    throw new Error('Invalid frame_id');
  }
  if (typeof obj.timestamp_ns !== 'number' || !Number.isFinite(obj.timestamp_ns) || obj.timestamp_ns < 0) {
    throw new Error('Invalid timestamp_ns');
  }
  if (typeof obj.sim_time_sec !== 'number' || !Number.isFinite(obj.sim_time_sec)) {
    throw new Error('Invalid sim_time_sec');
  }
  if (!isFinitePose4(obj.slam_pose_enu)) {
    throw new Error('Invalid slam_pose_enu: expected finite [x, y, z, yaw]');
  }
  if (obj.gt_pose_enu !== undefined && !isFinitePose4(obj.gt_pose_enu)) {
    throw new Error('Invalid gt_pose_enu');
  }
  if (!obj.sensors || typeof obj.sensors !== 'object') {
    throw new Error('Missing sensors payload');
  }

  const sensors = { ...obj.sensors } as HerculesSensorPacket['sensors'];
  const maxSkewNs = Math.max(0, maxSyncSkewMs) * 1e6;
  let worstSkewNs = 0;

  if (sensors.rgb) {
    worstSkewNs = Math.max(
      worstSkewNs,
      validateSensorTimestamp('rgb', sensors.rgb.timestamp_ns, obj.timestamp_ns, maxSkewNs)
    );
  }
  if (sensors.lwir !== undefined) {
    sensors.lwir = readLwir(sensors.lwir);
    worstSkewNs = Math.max(
      worstSkewNs,
      validateSensorTimestamp('lwir', sensors.lwir.timestamp_ns, obj.timestamp_ns, maxSkewNs)
    );
  }
  if (sensors.nvg) {
    worstSkewNs = Math.max(
      worstSkewNs,
      validateSensorTimestamp('nvg', sensors.nvg.timestamp_ns, obj.timestamp_ns, maxSkewNs)
    );
  }
  if (sensors.lidar) {
    worstSkewNs = Math.max(
      worstSkewNs,
      validateSensorTimestamp('lidar', sensors.lidar.timestamp_ns, obj.timestamp_ns, maxSkewNs)
    );
    if (sensors.lidar.frame_id !== 'base_link' && sensors.lidar.frame_id !== 'lidar_link') {
      throw new Error(`Invalid lidar frame_id: ${String(sensors.lidar.frame_id)}`);
    }
    if (sensors.lidar.points_xyz) {
      if (!Array.isArray(sensors.lidar.points_xyz) && !(sensors.lidar.points_xyz instanceof Float32Array)) {
        throw new Error('Invalid LiDAR points_xyz payload');
      }
      const len = sensors.lidar.points_xyz.length;
      if (len % 3 !== 0) {
        throw new Error(`LiDAR points_xyz length (${len}) must be divisible by 3`);
      }
      if (!Number.isInteger(sensors.lidar.point_count) || len !== sensors.lidar.point_count * 3) throw new Error('LiDAR point_count mismatch');
      for (let i = 0; i < len; i++) {
        if (!Number.isFinite(sensors.lidar.points_xyz[i])) {
          throw new Error('LiDAR points_xyz contains non-finite values');
        }
      }
    }
  }

  const packet: HerculesSensorPacket = {
    schema: HERCULES_LIVESTREAM_SCHEMA,
    hardware_output_enabled: HERCULES_HARDWARE_OUTPUT_ENABLED,
    frame_id: obj.frame_id,
    timestamp_ns: obj.timestamp_ns,
    sim_time_sec: obj.sim_time_sec,
    coord_frame: 'ENU',
    slam_pose_enu: [
      obj.slam_pose_enu[0],
      obj.slam_pose_enu[1],
      obj.slam_pose_enu[2],
      obj.slam_pose_enu[3],
    ],
    gt_pose_enu: obj.gt_pose_enu
      ? [obj.gt_pose_enu[0], obj.gt_pose_enu[1], obj.gt_pose_enu[2], obj.gt_pose_enu[3]]
      : undefined,
    sensors,
  };

  return { packet, maxSensorSkewMs: worstSkewNs / 1e6 };
}

/**
 * Projects a parsed HERCULES sensor packet into a controller-safe SLAM observation.
 * Explicitly strips `gt_pose_enu` so no downstream planner or controller can ever access GT pose.
 */
export function extractSlamSafeObservation(
  packet: HerculesSensorPacket,
  maxSensorSkewMs = 0
): HerculesSlamObservation {
  const modalitiesPresent: HerculesSensorModality[] = [];
  if (packet.sensors.rgb) modalitiesPresent.push('rgb');
  if (packet.sensors.lwir) modalitiesPresent.push('lwir');
  if (packet.sensors.nvg) modalitiesPresent.push('nvg');
  if (packet.sensors.lidar) modalitiesPresent.push('lidar');

  const rawPts = packet.sensors.lidar?.points_xyz;
  const lidarPointsBody =
    rawPts instanceof Float32Array
      ? new Float32Array(rawPts)
      : Array.isArray(rawPts)
        ? Float32Array.from(rawPts)
        : new Float32Array(0);

  return Object.freeze({
    schema: HERCULES_LIVESTREAM_SCHEMA,
    hardwareOutputEnabled: HERCULES_HARDWARE_OUTPUT_ENABLED,
    gtPoseStripped: true as const,
    frameId: packet.frame_id,
    timestampNs: packet.timestamp_ns,
    simTimeSec: packet.sim_time_sec,
    poseSlam: [
      packet.slam_pose_enu[0],
      packet.slam_pose_enu[1],
      packet.slam_pose_enu[2],
      packet.slam_pose_enu[3],
    ] as [number, number, number, number],
    lidarPointsBody,
    modalitiesPresent,
    maxSensorSkewMs,
    rgb: packet.sensors.rgb ? Object.freeze({ ...packet.sensors.rgb }) : undefined,
    lwir: packet.sensors.lwir ? readLwir(packet.sensors.lwir) : undefined,
    nvg: packet.sensors.nvg ? Object.freeze({ ...packet.sensors.nvg }) : undefined,
  });
}

/**
 * Read-only WebSocket client for HERCULES Cosys-AirSim synchronized multimodal frames.
 * Outbound actuation is permanently disabled (`hardware_output_enabled = false`).
 */
export class HerculesLiveStreamClient {
  public get hardware_output_enabled(): false { return HERCULES_HARDWARE_OUTPUT_ENABLED; }
  private socket: WebSocket | null = null;
  private readonly maxSyncSkewMs: number;
  private readonly onStatusChange?: () => void;
  private readonly onGnss?: HerculesLiveStreamOptions['onGnss'];
  private readonly onObservation?: (obs: HerculesSlamObservation) => void;
  private readonly onError?: (err: Error) => void;
  private latestLwir: LwirFrame | null = null;
  private latestObservation: HerculesSlamObservation | null = null;
  private stats: HerculesLiveStreamStats = {
    connected: false,
    hardwareOutputEnabled: HERCULES_HARDWARE_OUTPUT_ENABLED,
    receivedPackets: 0,
    rejectedPackets: 0,
    lastFrameId: -1,
    lastSimTimeSec: 0,
    lastSyncSkewMs: 0,
    lastError: null,
  };

  constructor(opts: HerculesLiveStreamOptions = {}) {
    this.maxSyncSkewMs = opts.maxSyncSkewMs ?? 50;
    this.onGnss = opts.onGnss;
    this.onObservation = opts.onObservation;
    this.onStatusChange = opts.onStatusChange;
    this.onError = opts.onError;
  }

  public connect(wsUrl: string): void {
    this.disconnect();
    if (typeof WebSocket === 'undefined') {
      const err = new Error('WebSocket API unavailable in current runtime');
      this.stats.lastError = err.message;
      this.onError?.(err);
      return;
    }
    let ws: WebSocket;
    try {
      if (!/^wss?:\/\//i.test(wsUrl)) throw new Error('请输入 ws:// 或 wss:// 地址');
      ws = new WebSocket(wsUrl);
    } catch (error) {
      this.stats.lastError = String(error);
      this.onStatusChange?.();
      return;
    }
    ws.binaryType = 'arraybuffer';
    ws.onopen = () => {
      this.stats.connected = true;
      this.stats.lastError = null;
      this.onStatusChange?.();
    };
    ws.onclose = () => {
      this.latestLwir = null;
      this.latestObservation = null;
      this.stats.connected = false;
      this.onStatusChange?.();
    };
    ws.onerror = () => {
      const err = new Error(`WebSocket connection error (${wsUrl})`);
      this.stats.lastError = err.message;
      this.onError?.(err);
    };
    ws.onmessage = (ev: MessageEvent) => {
      this.ingestRawMessage(ev.data as string | ArrayBuffer);
    };
    this.socket = ws;
  }

  public disconnect(): void {
    this.latestLwir = null;
    this.latestObservation = null;
    if (this.socket) {
      try {
        this.socket.onmessage = this.socket.onopen = this.socket.onclose = this.socket.onerror = null;
        this.socket.close();
      } catch {
        // Ignore close errors
      }
      this.socket = null;
    }
    this.stats.connected = false;
  }

  /**
   * Permanently disabled: hardware actuation is strictly forbidden in A2UI read-only live stream mode.
   */
  public sendActuationCommand(_command: unknown): never {
    throw new Error(
      'Actuation blocked: hardware_output_enabled is locked to false (read-only HERCULES live stream)'
    );
  }

  /**
   * Ingests a raw JSON/ArrayBuffer/object sensor packet (live WS or deterministic replay).
   * Returns a SLAM observation only for synchronized frames. Side channels and errors return null.
   */
  public ingestRawMessage(
    raw: string | ArrayBuffer | Record<string, unknown>
  ): HerculesSlamObservation | null {
    try {
      const payload = decodePacket(raw);
      // An independent camera is a side channel, not a localization source.
      if (payload.schema === LWIR_SCHEMA) {
        if (payload.hardware_output_enabled !== false) throw new Error('hardware_output_enabled must be false');
        const frameId = payload.frame_id;
        if (typeof frameId !== 'number' || !Number.isSafeInteger(frameId) || frameId < 0) {
          throw new Error('Invalid LWIR frame_id');
        }
        this.latestLwir = Object.freeze({ ...readLwir(payload.lwir), frameId });
        this.stats.receivedPackets++;
        this.stats.lastError = null;
        this.onStatusChange?.();
        return null;
      }
      // Independent fixes do not take over the engine as an external SLAM stream.
      if (payload.schema === 'gnss_enu_v1') {
        const fix = parseGnssFix(payload);
        if (!this.onGnss?.(fix)) throw new Error('GNSS 未融合，请检查 GLAM 模式、时间和精度');
        this.stats.receivedPackets++;
        this.stats.lastError = null;
        this.onStatusChange?.();
        return null;
      }
      const { packet, maxSensorSkewMs } = parseHerculesSensorPacket(payload, this.maxSyncSkewMs);
      const obs = extractSlamSafeObservation(packet, maxSensorSkewMs);
      if (obs.lwir) this.latestLwir = Object.freeze({ ...obs.lwir, frameId: obs.frameId });
      this.latestObservation = obs;
      this.stats.receivedPackets += 1;
      this.stats.lastFrameId = obs.frameId;
      this.stats.lastSimTimeSec = obs.simTimeSec;
      this.stats.lastSyncSkewMs = maxSensorSkewMs;
      this.stats.lastError = null;
      this.onObservation?.(obs);
      return obs;
    } catch (err) {
      const error = err instanceof Error ? err : new Error(String(err));
      this.stats.rejectedPackets += 1;
      this.stats.lastError = error.message;
      this.onError?.(error);
      return null;
    }
  }

  public getLatestObservation(): HerculesSlamObservation | null {
    return this.latestObservation;
  }

  public getLatestLwirFrame(): LwirFrame | null {
    return this.latestLwir;
  }

  public getStats(): HerculesLiveStreamStats {
    const stats = { ...this.stats, hardwareOutputEnabled: HERCULES_HARDWARE_OUTPUT_ENABLED };
    if (!this.latestLwir) return stats;
    const { uri: _uri, ...latestLwir } = this.latestLwir;
    return { ...stats, latestLwir };
  }
}
