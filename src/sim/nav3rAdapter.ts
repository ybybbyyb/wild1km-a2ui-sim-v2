import { computeSlopesFromHeightGrid } from './miami';
import type { ObstacleInstance, SceneId, TasksPayload, TerrainData } from './types';

export type CoordinateFrame = 'opengl_yup' | 'rsi_zup';

/**
 * Convert OpenGL / Three.js Y-up coordinates (x_gl, y_gl, z_gl) into RSI Z-up metric world coordinates.
 * Inverse of Three.js mapping (x_rsi, z_rsi, -y_rsi) used across miami.ts and lidarScanner.ts.
 */
export function openglYUpToRsiZUp(pt: readonly [number, number, number]): [number, number, number] {
  return [pt[0], -pt[2], pt[1]];
}

export function rsiZUpToOpenglYUp(pt: readonly [number, number, number]): [number, number, number] {
  return [pt[0], pt[2], -pt[1]];
}

export interface DepthGateConfig {
  minValidMatches?: number;
  maxE50M?: number;
  maxE90M?: number;
  minRangeM?: number;
  maxRangeM?: number;
  minScale?: number;
  maxScale?: number;
  maxBiasAbsM?: number;
  minTranslationM?: number;
}

export interface RsiGuardSignal {
  /** Whether unverified local cells should be marked validCells = 0 instead of freezing global map. */
  markLocalUnknown: boolean;
  /** Additive boost for RSI statistical traversability uncertainty (travSigma > 0.08 fires noisy_scan). */
  travSigmaBoost: number;
  /** Recommended RSI symbolic guard routing override when depth frame is degraded/rejected. */
  suggestedAction: 'none' | 'route:guarded_arc';
}

export interface DepthGateResult {
  admitted: boolean;
  reason:
    | 'admitted'
    | 'insufficient_matches'
    | 'insufficient_translation'
    | 'scale_out_of_bounds'
    | 'residual_exceeded';
  matchedCount: number;
  scale: number;
  bias: number;
  usedAffine: boolean;
  e50M: number;
  e90M: number;
  calibratedDepth: Float32Array | null;
  rsiGuardSignal: RsiGuardSignal;
}

function quantileSorted(sorted: ArrayLike<number>, q: number): number {
  const n = sorted.length;
  if (n === 0) return Infinity;
  if (n === 1) return sorted[0];
  const pos = Math.max(0, Math.min(n - 1, q * (n - 1)));
  const lo = Math.floor(pos);
  const hi = Math.min(n - 1, lo + 1);
  const frac = pos - lo;
  return sorted[lo] * (1 - frac) + sorted[hi] * frac;
}

/**
 * Transactional depth affine calibration & admission gate adapted from Nav3R (2611.39285).
 * Fits median scale + central-80% robust affine D = s * z + b, checks n_m >= 128, e50 <= 0.10m, e90 <= 0.20m.
 * Unlike Nav3R's session reset/freeze on rejection, returns an RSI guard signal (markLocalUnknown + travSigmaBoost)
 * so the global map never freezes and RSI symbolic rules smoothly engage guarded_arc.
 */
export function calibrateAndGateDepthFrame(
  predDepth: ArrayLike<number>,
  sensorDepth: ArrayLike<number>,
  opts: DepthGateConfig & { translationM?: number } = {}
): DepthGateResult {
  const minValidMatches = opts.minValidMatches ?? 128;
  const maxE50M = opts.maxE50M ?? 0.10;
  const maxE90M = opts.maxE90M ?? 0.20;
  const minRangeM = opts.minRangeM ?? 0.05;
  const maxRangeM = opts.maxRangeM ?? 5.0;
  const minScale = opts.minScale ?? 0.05;
  const maxScale = opts.maxScale ?? 20.0;
  const maxBiasAbsM = opts.maxBiasAbsM ?? 2.0;
  const minTranslationM = opts.minTranslationM ?? 0.05;

  const n = Math.min(predDepth.length, sensorDepth.length);
  const validPred: number[] = [];
  const validSens: number[] = [];
  const ratios: number[] = [];

  for (let i = 0; i < n; i++) {
    const p = predDepth[i];
    const s = sensorDepth[i];
    if (
      Number.isFinite(p) &&
      Number.isFinite(s) &&
      p > 1e-4 &&
      s >= minRangeM &&
      s <= maxRangeM
    ) {
      validPred.push(p);
      validSens.push(s);
      ratios.push(s / p);
    }
  }

  const matchedCount = validPred.length;
  if (matchedCount < minValidMatches) {
    return {
      admitted: false,
      reason: 'insufficient_matches',
      matchedCount,
      scale: 1,
      bias: 0,
      usedAffine: false,
      e50M: Infinity,
      e90M: Infinity,
      calibratedDepth: null,
      rsiGuardSignal: {
        markLocalUnknown: true,
        travSigmaBoost: 0.14,
        suggestedAction: 'route:guarded_arc',
      },
    };
  }

  if (opts.translationM !== undefined && opts.translationM < minTranslationM) {
    return {
      admitted: false,
      reason: 'insufficient_translation',
      matchedCount,
      scale: 1,
      bias: 0,
      usedAffine: false,
      e50M: 0,
      e90M: 0,
      calibratedDepth: null,
      rsiGuardSignal: {
        markLocalUnknown: false,
        travSigmaBoost: 0.0,
        suggestedAction: 'none',
      },
    };
  }

  const sortedRatios = Float64Array.from(ratios).sort();
  const sMedian = quantileSorted(sortedRatios, 0.5);
  if (!Number.isFinite(sMedian) || sMedian <= minScale || sMedian >= maxScale) {
    return {
      admitted: false,
      reason: 'scale_out_of_bounds',
      matchedCount,
      scale: sMedian,
      bias: 0,
      usedAffine: false,
      e50M: Infinity,
      e90M: Infinity,
      calibratedDepth: null,
      rsiGuardSignal: {
        markLocalUnknown: true,
        travSigmaBoost: 0.16,
        suggestedAction: 'route:guarded_arc',
      },
    };
  }

  // Median-scale residuals and central-80% inlier mask (10th..90th percentile of signed residuals)
  const signedRes = new Float64Array(matchedCount);
  const absResScale = new Float64Array(matchedCount);
  for (let i = 0; i < matchedCount; i++) {
    const r = sMedian * validPred[i] - validSens[i];
    signedRes[i] = r;
    absResScale[i] = Math.abs(r);
  }
  const sortedSigned = Float64Array.from(signedRes).sort();
  const q10 = quantileSorted(sortedSigned, 0.1);
  const q90 = quantileSorted(sortedSigned, 0.9);

  const sortedAbsScale = Float64Array.from(absResScale).sort();
  const scaleE50 = quantileSorted(sortedAbsScale, 0.5);
  const scaleE90 = quantileSorted(sortedAbsScale, 0.9);

  // Fit ordinary least-squares affine D = s * pred + b on central 80% inliers
  let sumX = 0;
  let sumY = 0;
  let sumXX = 0;
  let sumXY = 0;
  let inlierCount = 0;
  for (let i = 0; i < matchedCount; i++) {
    if (signedRes[i] >= q10 && signedRes[i] <= q90) {
      const x = validPred[i];
      const y = validSens[i];
      sumX += x;
      sumY += y;
      sumXX += x * x;
      sumXY += x * y;
      inlierCount++;
    }
  }

  let bestScale = sMedian;
  let bestBias = 0;
  let bestE50 = scaleE50;
  let bestE90 = scaleE90;
  let usedAffine = false;

  if (inlierCount >= 16) {
    const denom = inlierCount * sumXX - sumX * sumX;
    if (Math.abs(denom) > 1e-9) {
      const sAff = (inlierCount * sumXY - sumX * sumY) / denom;
      const bAff = (sumY - sAff * sumX) / inlierCount;
      if (
        Number.isFinite(sAff) &&
        Number.isFinite(bAff) &&
        sAff > minScale &&
        sAff < maxScale &&
        Math.abs(bAff) <= maxBiasAbsM
      ) {
        const absResAff = new Float64Array(matchedCount);
        for (let i = 0; i < matchedCount; i++) {
          absResAff[i] = Math.abs(sAff * validPred[i] + bAff - validSens[i]);
        }
        absResAff.sort();
        const affE50 = quantileSorted(absResAff, 0.5);
        const affE90 = quantileSorted(absResAff, 0.9);
        if (affE90 < scaleE90 - 1e-6) {
          bestScale = sAff;
          bestBias = bAff;
          bestE50 = affE50;
          bestE90 = affE90;
          usedAffine = true;
        }
      }
    }
  }

  const admitted = bestE50 <= maxE50M && bestE90 <= maxE90M;
  if (!admitted) {
    const severity = Math.min(0.25, 0.1 + 0.25 * Math.max(0, bestE90 - maxE90M));
    return {
      admitted: false,
      reason: 'residual_exceeded',
      matchedCount,
      scale: bestScale,
      bias: bestBias,
      usedAffine,
      e50M: bestE50,
      e90M: bestE90,
      calibratedDepth: null,
      rsiGuardSignal: {
        markLocalUnknown: true,
        travSigmaBoost: Number(severity.toFixed(4)),
        suggestedAction: 'route:guarded_arc',
      },
    };
  }

  const calibrated = new Float32Array(predDepth.length);
  for (let i = 0; i < predDepth.length; i++) {
    const p = predDepth[i];
    calibrated[i] = Number.isFinite(p) && p > 0 ? Math.max(0, bestScale * p + bestBias) : 0;
  }

  return {
    admitted: true,
    reason: 'admitted',
    matchedCount,
    scale: bestScale,
    bias: bestBias,
    usedAffine,
    e50M: bestE50,
    e90M: bestE90,
    calibratedDepth: calibrated,
    rsiGuardSignal: {
      markLocalUnknown: false,
      travSigmaBoost: bestE90 > 0.12 ? 0.04 : 0,
      suggestedAction: 'none',
    },
  };
}

export interface AdapterPointObservation {
  x: number;
  y: number;
  z: number;
  confidence?: number;
  /** Classified ground returns constrain elevation but do not constitute a vertical hit. */
  groundReturn?: boolean;
  /** Optional track ID for dynamic displacement filtering (disp > 1.8m). */
  trackId?: string;
}

export interface Nav3RAdapterConfig {
  windowRadiusM?: number;
  cellSizeM?: number;
  obstacleHeightThreshM?: number;
  stepClearanceM?: number;
  bodyHeightM?: number;
  dynamicDispThresholdM?: number;
  decayTauSec?: number;
  minConfidence?: number;
  maxZSamplesPerCell?: number;
}

interface CellAccumulator {
  ix: number;
  iy: number;
  sortedZ?: number[];
  zSamples: number[];
  groundFlags: boolean[];
  confidence: number;
  lastSeenSec: number;
  hitCount: number;
  markedUnknown: boolean;
}

interface TrackHistory {
  firstX: number;
  firstY: number;
  lastX: number;
  lastY: number;
  lastSeenSec: number;
  isDynamic: boolean;
}

export interface AdapterGuardTelemetry {
  admittedFrames: number;
  rejectedFrames: number;
  dynamicPointsFiltered: number;
  decayedCellsPruned: number;
  evictedOutOfWindowCells: number;
  activeCellCount: number;
  currentTravSigmaBoost: number;
  lastGateReason: DepthGateResult['reason'] | 'none';
}

/**
 * Rolling-window local patch adapter bridging Nav3R streaming 3D observations into RSI's TerrainData contract:
 * - 12m robot-following rolling window (O(1) bounded memory, zero global voxel overflow)
 * - OpenGL Y-up -> RSI Z-up coordinate normalization (no hardcoded cam_y - 1.31 floor)
 * - 10th-percentile lower-envelope ground extraction + valid-neighbor finite-difference slopesDeg
 * - Dynamic object displacement filtering (disp > 1.8m) + exponential confidence decay (anti-SLAM-drift ghosting)
 * - Static obstacle connected-component clustering into tight OBBs with zRange
 */
export class Nav3RToRsiPatchAdapter {
  private readonly windowRadiusM: number;
  private readonly cellSizeM: number;
  private readonly obstacleHeightThreshM: number;
  private readonly stepClearanceM: number;
  private readonly bodyHeightM: number;
  private readonly dynamicDispThresholdM: number;
  private readonly decayTauSec: number;
  private readonly minConfidence: number;
  private readonly maxZSamplesPerCell: number;

  private readonly cells = new Map<string, CellAccumulator>();
  private readonly tracks = new Map<string, TrackHistory>();
  private robotCenterX = 0;
  private robotCenterY = 0;
  private lastTimeSec = 0;

  private admittedFrames = 0;
  private rejectedFrames = 0;
  private dynamicPointsFiltered = 0;
  private decayedCellsPruned = 0;
  private evictedOutOfWindowCells = 0;
  private currentTravSigmaBoost = 0;
  private lastGateReason: DepthGateResult['reason'] | 'none' = 'none';

  constructor(config: Nav3RAdapterConfig = {}) {
    this.windowRadiusM = config.windowRadiusM ?? 12.0;
    this.cellSizeM = config.cellSizeM ?? 0.25;
    this.obstacleHeightThreshM = config.obstacleHeightThreshM ?? 0.22;
    this.stepClearanceM = config.stepClearanceM ?? 0.04;
    this.bodyHeightM = config.bodyHeightM ?? 0.60;
    this.dynamicDispThresholdM = config.dynamicDispThresholdM ?? 1.8;
    this.decayTauSec = config.decayTauSec ?? 4.0;
    this.minConfidence = config.minConfidence ?? 0.15;
    this.maxZSamplesPerCell = config.maxZSamplesPerCell ?? 24;
  }

  private cellKey(ix: number, iy: number): string {
    return `${ix},${iy}`;
  }

  public reset(): void {
    this.cells.clear();
    this.tracks.clear();
    this.robotCenterX = 0;
    this.robotCenterY = 0;
    this.lastTimeSec = 0;
    this.admittedFrames = 0;
    this.rejectedFrames = 0;
    this.dynamicPointsFiltered = 0;
    this.decayedCellsPruned = 0;
    this.evictedOutOfWindowCells = 0;
    this.currentTravSigmaBoost = 0;
    this.lastGateReason = 'none';
  }

  /**
   * Apply exponential confidence decay & prune cells outside the 12m rolling window.
   */
  public stepWindowAndDecay(robotX: number, robotY: number, timeSec: number): void {
    this.robotCenterX = robotX;
    this.robotCenterY = robotY;
    const dt = Math.max(0, timeSec - this.lastTimeSec);
    this.lastTimeSec = Math.max(this.lastTimeSec, timeSec);
    const decayFactor = dt > 0 ? Math.exp(-dt / Math.max(0.1, this.decayTauSec)) : 1.0;
    const maxR2 = (this.windowRadiusM + this.cellSizeM) * (this.windowRadiusM + this.cellSizeM);

    for (const [key, cell] of this.cells.entries()) {
      const { ix, iy } = cell;
      const cx = (ix + 0.5) * this.cellSizeM;
      const cy = (iy + 0.5) * this.cellSizeM;
      const dx = cx - robotX;
      const dy = cy - robotY;
      if (dx * dx + dy * dy > maxR2) {
        this.cells.delete(key);
        this.evictedOutOfWindowCells++;
        continue;
      }
      if (dt > 0) {
        cell.confidence *= decayFactor;
        if (cell.confidence < this.minConfidence) {
          this.cells.delete(key);
          this.decayedCellsPruned++;
        }
      }
    }

    // Prune stale track histories
    for (const [tid, tr] of this.tracks.entries()) {
      if (timeSec - tr.lastSeenSec > this.decayTauSec * 3) {
        this.tracks.delete(tid);
      }
    }
  }

  /**
   * Ingest a streaming frame of 3D points (OpenGL Y-up or RSI Z-up) with optional depth admission gate.
   * When gate rejects a corrupted frame, global/window map is NEVER frozen; affected footprint cells are marked unknown
   * and travSigmaBoost is elevated for RSI symbolic guard.
   */
  public ingestFrame(params: {
    robotPoseRsi: readonly [number, number, number]; // x, y, yaw in RSI Z-up
    timeSec: number;
    points: readonly AdapterPointObservation[];
    coordinateFrame?: CoordinateFrame;
    depthGate?: DepthGateResult;
    /** Optional footprint coordinates (RSI XY) to mark unknown when depthGate rejects. */
    rejectedFootprintXY?: readonly [number, number][];
  }): { admitted: boolean; insertedPoints: number; filteredDynamic: number; guardSignal: RsiGuardSignal } {
    const [rx, ry] = params.robotPoseRsi;
    const frame = params.coordinateFrame ?? 'opengl_yup';
    this.stepWindowAndDecay(rx, ry, params.timeSec);

    if (params.depthGate) {
      this.lastGateReason = params.depthGate.reason;
      if (!params.depthGate.admitted) {
        this.rejectedFrames++;
        this.currentTravSigmaBoost = params.depthGate.rsiGuardSignal.travSigmaBoost;
        if (params.depthGate.rsiGuardSignal.markLocalUnknown && params.rejectedFootprintXY) {
          for (const [ux, uy] of params.rejectedFootprintXY) {
            const ix = Math.floor(ux / this.cellSizeM);
            const iy = Math.floor(uy / this.cellSizeM);
            const key = this.cellKey(ix, iy);
            const existing = this.cells.get(key);
            if (existing) {
              existing.markedUnknown = true;
              existing.confidence = Math.min(existing.confidence, this.minConfidence);
            }
          }
        }
        return {
          admitted: false,
          insertedPoints: 0,
          filteredDynamic: 0,
          guardSignal: params.depthGate.rsiGuardSignal,
        };
      }
      this.currentTravSigmaBoost = params.depthGate.rsiGuardSignal.travSigmaBoost;
    } else {
      this.currentTravSigmaBoost = 0;
    }

    this.admittedFrames++;
    let inserted = 0;
    let filteredDyn = 0;
    const maxR2 = this.windowRadiusM * this.windowRadiusM;

    for (let i = 0; i < params.points.length; i++) {
      const p = params.points[i];
      if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || !Number.isFinite(p.z)) continue;
      const [wx, wy, wz] =
        frame === 'opengl_yup' ? openglYUpToRsiZUp([p.x, p.y, p.z]) : [p.x, p.y, p.z];

      // Rolling 12m window clip
      const dx = wx - rx;
      const dy = wy - ry;
      if (dx * dx + dy * dy > maxR2) continue;

      // Dynamic object displacement filter (disp > 1.8m)
      if (p.trackId) {
        const existingTrack = this.tracks.get(p.trackId);
        if (!existingTrack) {
          this.tracks.set(p.trackId, {
            firstX: wx,
            firstY: wy,
            lastX: wx,
            lastY: wy,
            lastSeenSec: params.timeSec,
            isDynamic: false,
          });
        } else {
          existingTrack.lastX = wx;
          existingTrack.lastY = wy;
          existingTrack.lastSeenSec = params.timeSec;
          const disp = Math.hypot(wx - existingTrack.firstX, wy - existingTrack.firstY);
          if (disp > this.dynamicDispThresholdM) {
            existingTrack.isDynamic = true;
          }
          if (existingTrack.isDynamic) {
            filteredDyn++;
            this.dynamicPointsFiltered++;
            continue;
          }
        }
      }

      const conf = Math.max(0.05, Math.min(1.0, p.confidence ?? 0.9));
      const ix = Math.floor(wx / this.cellSizeM);
      const iy = Math.floor(wy / this.cellSizeM);
      const key = this.cellKey(ix, iy);
      let cell = this.cells.get(key);
      if (!cell) {
        cell = {
          ix, iy, zSamples: [wz], groundFlags: [p.groundReturn === true],
          confidence: conf,
          lastSeenSec: params.timeSec,
          hitCount: 1,
          markedUnknown: false,
        };
        this.cells.set(key, cell);
      } else {
        if (cell.zSamples.length >= this.maxZSamplesPerCell) {
          cell.zSamples.shift();
          cell.groundFlags.shift();
        }
        cell.zSamples.push(wz);
        cell.groundFlags.push(p.groundReturn === true);
        cell.sortedZ = undefined;
        cell.confidence = Math.min(1.0, Math.max(cell.confidence, conf));
        cell.lastSeenSec = params.timeSec;
        cell.hitCount++;
        cell.markedUnknown = false;
      }
      inserted++;
    }

    return {
      admitted: true,
      insertedPoints: inserted,
      filteredDynamic: filteredDyn,
      guardSignal: params.depthGate?.rsiGuardSignal ?? {
        markLocalUnknown: false,
        travSigmaBoost: 0,
        suggestedAction: 'none',
      },
    };
  }

  public getGuardTelemetry(): AdapterGuardTelemetry {
    return {
      admittedFrames: this.admittedFrames,
      rejectedFrames: this.rejectedFrames,
      dynamicPointsFiltered: this.dynamicPointsFiltered,
      decayedCellsPruned: this.decayedCellsPruned,
      evictedOutOfWindowCells: this.evictedOutOfWindowCells,
      activeCellCount: this.cells.size,
      currentTravSigmaBoost: this.currentTravSigmaBoost,
      lastGateReason: this.lastGateReason,
    };
  }

  /**
   * Build a standard RSI TerrainData local patch from the current 12m rolling window.
   * Extracts 10th-percentile lower-envelope ground, validCells mask, finite-difference slopesDeg,
   * and connected-component tight OBB static obstacles with zRange.
   */
  public buildTerrainPatch(opts?: {
    sceneId?: SceneId;
    tasks?: TasksPayload;
  }): TerrainData {
    const stepM = this.cellSizeM;
    const minX = Math.floor((this.robotCenterX - this.windowRadiusM) / stepM) * stepM + stepM / 2;
    const maxX = Math.ceil((this.robotCenterX + this.windowRadiusM) / stepM) * stepM + stepM / 2;
    const minY = Math.floor((this.robotCenterY - this.windowRadiusM) / stepM) * stepM + stepM / 2;
    const maxY = Math.ceil((this.robotCenterY + this.windowRadiusM) / stepM) * stepM + stepM / 2;
    const cols = Math.max(2, Math.round((maxX - minX) / stepM) + 1);
    const rows = Math.max(2, Math.round((maxY - minY) / stepM) + 1);

    const heights = new Float32Array(rows * cols);
    const validCells = new Uint8Array(rows * cols);
    const obstacleMask = new Uint8Array(rows * cols);
    const obsZMin = new Float32Array(rows * cols).fill(Infinity);
    const obsZMax = new Float32Array(rows * cols).fill(-Infinity);

    let minZ = Infinity;
    let maxZ = -Infinity;

    for (const cell of this.cells.values()) {
      if (cell.markedUnknown || cell.confidence < this.minConfidence || cell.zSamples.length === 0) {
        continue;
      }
      const { ix, iy } = cell;
      const cx = (ix + 0.5) * stepM;
      const cy = (iy + 0.5) * stepM;
      const c = Math.round((cx - minX) / stepM);
      const r = Math.round((cy - minY) / stepM);
      if (r < 0 || r >= rows || c < 0 || c >= cols) continue;

      const sortedZ = cell.sortedZ ??= cell.zSamples.slice().sort((a, b) => a - b);
      const groundZ = quantileSorted(sortedZ, 0.1); // 10th-percentile lower-envelope ground
      const idx = r * cols + c;
      heights[idx] = groundZ;
      validCells[idx] = 1;
      if (groundZ < minZ) minZ = groundZ;
      if (groundZ > maxZ) maxZ = groundZ;

      // Identify static obstacle returns > 0.22m above ground AND intersecting robot vertical band
      const bandLo = groundZ + this.stepClearanceM;
      const bandHi = groundZ + this.bodyHeightM;
      let cellHasBodyObs = false;
      let zLo = Infinity;
      let zHi = -Infinity;
      for (let k = 0; k < cell.zSamples.length; k++) {
        if (cell.groundFlags[k]) continue;
        const z = cell.zSamples[k];
        if (z >= groundZ + this.obstacleHeightThreshM) {
          if (z < zLo) zLo = z;
          if (z > zHi) zHi = z;
          if (z >= bandLo && z <= bandHi) {
            cellHasBodyObs = true;
          }
        }
      }
      if (cellHasBodyObs) {
        obstacleMask[idx] = 1;
        obsZMin[idx] = zLo;
        obsZMax[idx] = zHi;
      }
    }

    if (!Number.isFinite(minZ) || !Number.isFinite(maxZ)) {
      minZ = 0;
      maxZ = 0;
    }

    const slopesDeg = computeSlopesFromHeightGrid(heights, validCells, rows, cols, stepM, stepM);

    const obstacles = clusterObstacleCells(rows, cols, minX, minY, stepM, obstacleMask, obsZMin, obsZMax);

    const defaultTasks: TasksPayload = opts?.tasks ?? {
      schema: 'nav3r_rsi_patch_v1',
      seed: 42,
      usd: '',
      goal_success_radius_m: 1.0,
      splits: { dev: [], protection: [], confirm: [] },
    };

    return {
      sceneId: opts?.sceneId ?? 'ashara_miami',
      isSmall3dgs: false,
      rows,
      cols,
      gridSize: cols,
      minX,
      maxX,
      minY,
      maxY,
      stepX: stepM,
      stepY: stepM,
      stepM,
      minZ,
      maxZ,
      heights,
      slopesDeg,
      validCells,
      obstacles,
      tasks: defaultTasks,
      buildMeta: {
        seed: 42,
        step_m: stepM,
        source: 'nav3r_rolling_patch_adapter',
        height_m: [minZ, maxZ],
        slope_deg_p50_p90_p99_max: [0, 0, 0, 0],
        vertices: rows * cols,
        triangles: (rows - 1) * (cols - 1) * 2,
        counts: { rocks: 0, trees: 0, bushes: 0, logs: 0 },
        safe_candidates: 0,
        usd_sha256: '',
      },
    };
  }
}

export interface SemanticDetectionInput {
  label: string;
  x: number;
  y: number;
  z: number;
  confidence: number;
  timestampSec: number;
}

export interface VerifiedSemanticProposal {
  label: string;
  targetXY: [number, number];
  z: number;
  confidence: number;
  persistenceCount: number;
  timestampSec: number;
}

interface TrackedProposal {
  label: string;
  x: number;
  y: number;
  z: number;
  confidence: number;
  persistenceCount: number;
  lastSeenSec: number;
}

/**
 * 1–2Hz asynchronous semantic goal proposer decoupled from the 10–50Hz control loop.
 * Implements Nav3R's protected target memory + 2-frame persistence gate (persist >= 2, drift <= 1.0m, conf >= 0.60)
 * in open-vocabulary RSI Z-up coordinates without indoor floor_y = cam_y - 1.31 hardcoding.
 */
export class PersistentSemanticProposer {
  private readonly minIntervalSec: number;
  private readonly minConfidence: number;
  private readonly requiredPersistence: number;
  private readonly maxDriftM: number;
  private readonly maxProtectedTargets: number;

  private lastRunSec = -Infinity;
  private readonly memory: TrackedProposal[] = [];

  constructor(opts?: {
    minIntervalSec?: number;
    minConfidence?: number;
    requiredPersistence?: number;
    maxDriftM?: number;
    maxProtectedTargets?: number;
  }) {
    this.minIntervalSec = opts?.minIntervalSec ?? 0.5; // <= 2 Hz
    this.minConfidence = opts?.minConfidence ?? 0.60;
    this.requiredPersistence = opts?.requiredPersistence ?? 2;
    this.maxDriftM = opts?.maxDriftM ?? 1.0;
    this.maxProtectedTargets = opts?.maxProtectedTargets ?? 16;
  }

  public reset(): void {
    this.lastRunSec = -Infinity;
    this.memory.length = 0;
  }

  public getProtectedMemory(): readonly VerifiedSemanticProposal[] {
    return this.memory
      .filter((m) => m.persistenceCount >= this.requiredPersistence)
      .map((m) => ({
        label: m.label,
        targetXY: [m.x, m.y] as [number, number],
        z: m.z,
        confidence: m.confidence,
        persistenceCount: m.persistenceCount,
        timestampSec: m.lastSeenSec,
      }));
  }

  /**
   * Rate-limited (1–2Hz) update returning the highest-confidence verified goal proposal (if any).
   */
  public submitDetections(
    timeSec: number,
    detections: readonly SemanticDetectionInput[]
  ): { ran: boolean; proposal: VerifiedSemanticProposal | null } {
    if (timeSec - this.lastRunSec < this.minIntervalSec - 1e-9) {
      return { ran: false, proposal: null };
    }
    this.lastRunSec = timeSec;

    for (const det of detections) {
      if (
        !Number.isFinite(det.x) ||
        !Number.isFinite(det.y) ||
        !Number.isFinite(det.z) ||
        !Number.isFinite(det.confidence) ||
        det.confidence < this.minConfidence
      ) {
        continue;
      }

      let matched: TrackedProposal | null = null;
      let bestDist = this.maxDriftM;
      for (const m of this.memory) {
        if (m.label !== det.label) continue;
        const d = Math.hypot(m.x - det.x, m.y - det.y);
        if (d <= bestDist) {
          bestDist = d;
          matched = m;
        }
      }

      if (matched) {
        matched.x = 0.5 * (matched.x + det.x);
        matched.y = 0.5 * (matched.y + det.y);
        matched.z = 0.5 * (matched.z + det.z);
        matched.confidence = Math.max(matched.confidence, det.confidence);
        matched.persistenceCount++;
        matched.lastSeenSec = timeSec;
      } else {
        this.memory.push({
          label: det.label,
          x: det.x,
          y: det.y,
          z: det.z,
          confidence: det.confidence,
          persistenceCount: 1,
          lastSeenSec: timeSec,
        });
      }
    }

    // Keep memory bounded while protecting high-confidence persistent targets
    if (this.memory.length > this.maxProtectedTargets) {
      this.memory.sort((a, b) => {
        const aProt = a.persistenceCount >= this.requiredPersistence ? 1 : 0;
        const bProt = b.persistenceCount >= this.requiredPersistence ? 1 : 0;
        if (aProt !== bProt) return bProt - aProt;
        return b.confidence - a.confidence || b.lastSeenSec - a.lastSeenSec;
      });
      this.memory.length = this.maxProtectedTargets;
    }

    let best: TrackedProposal | null = null;
    for (const m of this.memory) {
      if (m.persistenceCount < this.requiredPersistence) continue;
      if (!best || m.confidence > best.confidence) {
        best = m;
      }
    }

    return {
      ran: true,
      proposal: best
        ? {
            label: best.label,
            targetXY: [best.x, best.y],
            z: best.z,
            confidence: best.confidence,
            persistenceCount: best.persistenceCount,
            timestampSec: best.lastSeenSec,
          }
        : null,
    };
  }
}

export function clusterObstacleCells(
  rows: number, cols: number, minX: number, minY: number, stepM: number,
  obstacleMask: Uint8Array, obsZMin: Float32Array, obsZMax: Float32Array
): ObstacleInstance[] {
  // 8-connected component clustering of obstacle cells into tight OBBs
  const visited = new Uint8Array(rows * cols);
  const obstacles: ObstacleInstance[] = [];
  const queue: number[] = [];

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const startIdx = r * cols + c;
      if (!obstacleMask[startIdx] || visited[startIdx]) continue;

      visited[startIdx] = 1;
      queue.length = 0;
      queue.push(startIdx);
      const members: Array<{ x: number; y: number; z0: number; z1: number }> = [];

      let head = 0;
      while (head < queue.length) {
        const cur = queue[head++];
        const cr = Math.floor(cur / cols);
        const cc = cur % cols;
        members.push({
          x: minX + cc * stepM,
          y: minY + cr * stepM,
          z0: obsZMin[cur],
          z1: obsZMax[cur],
        });
        for (let dr = -1; dr <= 1; dr++) {
          for (let dc = -1; dc <= 1; dc++) {
            if (dr === 0 && dc === 0) continue;
            const nr = cr + dr;
            const nc = cc + dc;
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            const nIdx = nr * cols + nc;
            if (obstacleMask[nIdx] && !visited[nIdx]) {
              visited[nIdx] = 1;
              queue.push(nIdx);
            }
          }
        }
      }

      // Fit tight OBB via 2D PCA principal axis (falls back to axis-aligned for isotropic / single-cell clusters)
      let meanX = 0;
      let meanY = 0;
      let z0 = Infinity;
      let z1 = -Infinity;
      for (const m of members) {
        meanX += m.x;
        meanY += m.y;
        if (m.z0 < z0) z0 = m.z0;
        if (m.z1 > z1) z1 = m.z1;
      }
      meanX /= members.length;
      meanY /= members.length;

      let sxx = 0;
      let syy = 0;
      let sxy = 0;
      for (const m of members) {
        const dx = m.x - meanX;
        const dy = m.y - meanY;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
      }
      const yaw =
        members.length >= 2 && Math.hypot(sxx - syy, 2 * sxy) > 1e-6
          ? 0.5 * Math.atan2(2 * sxy, sxx - syy)
          : 0;
      const cosY = Math.cos(yaw);
      const sinY = Math.sin(yaw);

      let minU = Infinity;
      let maxU = -Infinity;
      let minV = Infinity;
      let maxV = -Infinity;
      for (const m of members) {
        const dx = m.x - meanX;
        const dy = m.y - meanY;
        const u = cosY * dx + sinY * dy;
        const v = -sinY * dx + cosY * dy;
        if (u < minU) minU = u;
        if (u > maxU) maxU = u;
        if (v < minV) minV = v;
        if (v > maxV) maxV = v;
      }

      const sizeU = Math.max(stepM, maxU - minU + stepM);
      const sizeV = Math.max(stepM, maxV - minV + stepM);
      const midU = 0.5 * (minU + maxU);
      const midV = 0.5 * (minV + maxV);
      const obbCx = meanX + cosY * midU - sinY * midV;
      const obbCy = meanY + sinY * midU + cosY * midV;
      const aspect = Math.max(sizeU, sizeV) / Math.max(1e-4, Math.min(sizeU, sizeV));

      obstacles.push({
        kind: aspect >= 2.2 ? 'barrier_wall' : 'rigid_entity',
        x: obbCx,
        y: obbCy,
        z: z0,
        radius: 0.5 * Math.hypot(sizeU, sizeV),
        scale: 1,
        yaw,
        collidable: true,
        sizeXY: [sizeU, sizeV],
        zRange: [z0, Math.max(z1, z0 + 0.15)],
      });
    }
  }
  return obstacles;
}
