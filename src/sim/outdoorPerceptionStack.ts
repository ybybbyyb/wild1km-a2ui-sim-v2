import {
  buildMiamiObstacleInstances,
  computeSlopesFromHeightGrid,
  type MiamiDynamicActor,
  type MiamiDynamicFrame,
  type RawMiamiObstacle,
} from './miami';
import {
  Nav3RToRsiPatchAdapter,
  clusterObstacleCells,
  PersistentSemanticProposer,
  type AdapterPointObservation,
  type SemanticDetectionInput,
  type VerifiedSemanticProposal,
} from './nav3rAdapter';
import { sampleTerrainHeight } from './terrainLoader';
import type { DynamicObstacle, SceneId, TasksPayload, TerrainData } from './types';

// ============================================================================
// P1: OmniRe / Street Gaussians Static-Dynamic Street Splitter
// ============================================================================

export interface StreetObservationActor {
  id: string;
  cls: 'VEHICLE' | 'PEDESTRIAN' | 'BICYCLIST' | 'STATIC_PROP';
  x: number;
  y: number;
  z: number;
  yaw: number;
  l: number;
  w: number;
  h: number;
}

export interface StreetSplitFrameInput {
  tSec: number;
  points: readonly AdapterPointObservation[];
  actors: readonly StreetObservationActor[];
}

export interface SplitDynamicTrack {
  id: string;
  cls: StreetObservationActor['cls'];
  isNonRigid: boolean;
  displacementM: number;
  samples: Array<{ tSec: number; x: number; y: number; z: number; yaw: number; vx: number; vy: number }>;
}

export interface StreetSplitResult {
  staticTerrain: TerrainData;
  staticRawObstacles: RawMiamiObstacle[];
  dynamicTracks: SplitDynamicTrack[];
  dynamicFrames: MiamiDynamicFrame[];
  replayDynamicObstacles: DynamicObstacle[];
  staticPointCount: number;
  removedDynamicPointCount: number;
}

/**
 * P1 OmniRe / Street Gaussians offline/batch Real2Sim splitter.
 * Separates multi-frame street observations into:
 * (a) Static background heightfield + finite-difference slopes + compact OBB wall proxies (miami.ts compatible)
 * (b) Rigid vehicle & non-rigid pedestrian/cyclist dynamic tracks for RsiSimulationEngine replay.
 */
export class DynamicStreetSplitter {
  private readonly motionDispThresholdM: number;
  private readonly boxPadM: number;
  private readonly cellSizeM: number;

  constructor(opts?: { motionDispThresholdM?: number; boxPadM?: number; cellSizeM?: number }) {
    this.motionDispThresholdM = opts?.motionDispThresholdM ?? 1.8;
    this.boxPadM = opts?.boxPadM ?? 0.25;
    this.cellSizeM = opts?.cellSizeM ?? 0.5;
  }

  public splitSequence(
    frames: readonly StreetSplitFrameInput[],
    opts?: { sceneId?: SceneId; windowRadiusM?: number }
  ): StreetSplitResult {
    // 1. Track every actor across frames and classify moving rigid vehicles + non-rigid pedestrians/cyclists
    const trackMap = new Map<
      string,
      { cls: StreetObservationActor['cls']; samples: Array<{ tSec: number; actor: StreetObservationActor }> }
    >();
    for (const f of frames) {
      for (const a of f.actors) {
        let entry = trackMap.get(a.id);
        if (!entry) {
          entry = { cls: a.cls, samples: [] };
          trackMap.set(a.id, entry);
        }
        entry.samples.push({ tSec: f.tSec, actor: a });
      }
    }

    const dynamicIds = new Set<string>();
    const dynamicTracks: SplitDynamicTrack[] = [];
    for (const [id, entry] of trackMap.entries()) {
      const first = entry.samples[0].actor;
      const last = entry.samples[entry.samples.length - 1].actor;
      const disp = Math.hypot(last.x - first.x, last.y - first.y);
      const isNonRigid = entry.cls === 'PEDESTRIAN' || entry.cls === 'BICYCLIST';
      if (isNonRigid || disp > this.motionDispThresholdM) {
        dynamicIds.add(id);
        const samples = entry.samples.map((s, idx) => {
          const prev = idx > 0 ? entry.samples[idx - 1] : s;
          const dt = Math.max(1e-3, s.tSec - prev.tSec);
          const vx = idx > 0 ? (s.actor.x - prev.actor.x) / dt : 0;
          const vy = idx > 0 ? (s.actor.y - prev.actor.y) / dt : 0;
          return {
            tSec: s.tSec,
            x: s.actor.x,
            y: s.actor.y,
            z: s.actor.z,
            yaw: s.actor.yaw,
            vx,
            vy,
          };
        });
        dynamicTracks.push({
          id,
          cls: entry.cls,
          isNonRigid,
          displacementM: Number(disp.toFixed(3)),
          samples,
        });
      }
    }

    // 2. Remove points inside dynamic actor OBBs; feed clean static points into lower-envelope + OBB builder
    const adapter = new Nav3RToRsiPatchAdapter({
      windowRadiusM: opts?.windowRadiusM ?? 60.0,
      cellSizeM: this.cellSizeM,
      decayTauSec: 1e6, // offline batch: no decay
    });

    let staticPointCount = 0;
    let removedDynamicPointCount = 0;
    const dynamicFrames: MiamiDynamicFrame[] = [];

    for (const f of frames) {
      const dynActors: MiamiDynamicActor[] = [];
      const activeDynBoxes: StreetObservationActor[] = [];
      for (const a of f.actors) {
        if (dynamicIds.has(a.id)) {
          activeDynBoxes.push(a);
          dynActors.push({
            id: a.id,
            cls: a.cls,
            x: a.x,
            y: a.y,
            z: a.z,
            yaw: a.yaw,
            l: a.l,
            w: a.w,
            h: a.h,
          });
        }
      }
      dynamicFrames.push({ t_sec: f.tSec, actors: dynActors });

      const cleanPts: AdapterPointObservation[] = [];
      for (const p of f.points) {
        let insideDynamic = false;
        for (const box of activeDynBoxes) {
          const cosY = Math.cos(box.yaw);
          const sinY = Math.sin(box.yaw);
          const dx = p.x - box.x;
          const dy = p.y - box.y;
          const lx = cosY * dx + sinY * dy;
          const ly = -sinY * dx + cosY * dy;
          if (
            Math.abs(lx) <= box.l * 0.5 + this.boxPadM &&
            Math.abs(ly) <= box.w * 0.5 + this.boxPadM &&
            p.z >= box.z - 0.2 &&
            p.z <= box.z + box.h + this.boxPadM
          ) {
            insideDynamic = true;
            break;
          }
        }
        if (insideDynamic) {
          removedDynamicPointCount++;
        } else {
          staticPointCount++;
          cleanPts.push(p);
        }
      }
      adapter.ingestFrame({
        robotPoseRsi: [0, 0, 0],
        timeSec: f.tSec,
        points: cleanPts,
        coordinateFrame: 'rsi_zup',
      });
    }

    const staticTerrain = adapter.buildTerrainPatch({ sceneId: opts?.sceneId ?? 'ashara_miami' });
    const staticRawObstacles: RawMiamiObstacle[] = staticTerrain.obstacles.map((o) => ({
      x: o.x,
      y: o.y,
      z: o.z,
      radius: o.radius,
      kind: o.kind === 'barrier_wall' || o.kind === 'tree_or_pole' ? o.kind : 'rigid_entity',
      size_xy_m: o.sizeXY,
      yaw: o.yaw,
      z_range_m: o.zRange,
      height_m: o.zRange ? o.zRange[1] - o.zRange[0] : 1.6,
    }));
    // Ensure round-trip through miami.ts OBB builder is clean
    staticTerrain.obstacles = buildMiamiObstacleInstances(staticRawObstacles);

    const replayDynamicObstacles: DynamicObstacle[] = dynamicTracks.map((tr) => {
      const s0 = tr.samples[0];
      const s1 = tr.samples[Math.min(1, tr.samples.length - 1)];
      return {
        id: tr.id,
        x: s0.x,
        y: s0.y,
        vx: s1.vx,
        vy: s1.vy,
        radius: tr.isNonRigid ? 0.45 : 1.1,
        active: true,
      };
    });

    return {
      staticTerrain,
      staticRawObstacles,
      dynamicTracks,
      dynamicFrames,
      replayDynamicObstacles,
      staticPointCount,
      removedDynamicPointCount,
    };
  }
}

// ============================================================================
// P1: WalkOCC / CUT3R / STream3R Online Local 3D Occupancy -> TerrainData Patch
// ============================================================================

export interface LocalOccupancyVoxelInput {
  x: number;
  y: number;
  z: number;
  occupancyProb: number; // [0, 1]
  confidence?: number;
}

/**
 * P1 WalkOCC / CUT3R online 10–20Hz local 3D occupancy adapter.
 * Converts metric-calibrated 3D occupancy voxels into a bounded local TerrainData patch
 * with lower-envelope ground, validCells, slopesDeg, and compact OBBs in [gz+0.04, gz+bodyHeightM].
 */
export class LocalOccupancyPatchAdapter {
  private readonly patchAdapter: Nav3RToRsiPatchAdapter;
  private readonly occThreshold: number;
  private readonly minConf: number;
  private metricScale = 1.0;

  constructor(opts?: {
    windowRadiusM?: number;
    cellSizeM?: number;
    bodyHeightM?: number;
    occThreshold?: number;
    minConfidence?: number;
    metricScale?: number;
  }) {
    this.occThreshold = opts?.occThreshold ?? 0.55;
    this.minConf = opts?.minConfidence ?? 0.35;
    this.metricScale = opts?.metricScale ?? 1.0;
    this.patchAdapter = new Nav3RToRsiPatchAdapter({
      windowRadiusM: opts?.windowRadiusM ?? 10.0,
      cellSizeM: opts?.cellSizeM ?? 0.25,
      bodyHeightM: opts?.bodyHeightM ?? 0.60,
      decayTauSec: 2.5,
      minConfidence: 0.2,
      maxZSamplesPerCell: 10,
    });
  }

  public ingestFrame(params: Parameters<Nav3RToRsiPatchAdapter['ingestFrame']>[0]) {
    return this.patchAdapter.ingestFrame(params);
  }

  public setMetricScale(scale: number): void {
    if (Number.isFinite(scale) && scale > 0.05 && scale < 20) {
      this.metricScale = scale;
    }
  }

  public updateOccupancy(params: {
    robotPoseRsi: readonly [number, number, number];
    timeSec: number;
    voxels: readonly LocalOccupancyVoxelInput[];
  }): { acceptedVoxels: number; rejectedLowConf: number } {
    const [rx, ry] = params.robotPoseRsi;
    const pts: AdapterPointObservation[] = [];
    let rejectedLowConf = 0;

    for (const v of params.voxels) {
      const conf = v.confidence ?? 0.85;
      if (v.occupancyProb < this.occThreshold || conf < this.minConf) {
        rejectedLowConf++;
        continue;
      }
      // Scale relative to robot ego origin
      const wx = rx + (v.x - rx) * this.metricScale;
      const wy = ry + (v.y - ry) * this.metricScale;
      const wz = v.z * this.metricScale;
      pts.push({ x: wx, y: wy, z: wz, confidence: conf * v.occupancyProb });
    }

    const res = this.patchAdapter.ingestFrame({
      robotPoseRsi: params.robotPoseRsi,
      timeSec: params.timeSec,
      points: pts,
      coordinateFrame: 'rsi_zup',
    });
    return { acceptedVoxels: res.insertedPoints, rejectedLowConf };
  }

  public buildLocalPatch(opts?: { sceneId?: SceneId; tasks?: TasksPayload }): TerrainData {
    return this.patchAdapter.buildTerrainPatch(opts);
  }
}

// ============================================================================
// P2: GLAM-SLAM / GS-GVINS / DynaMeshSLAM 1km+ Submap Outdoor SLAM Backend
// ============================================================================

interface SubmapCell {
  groundZ: number;
  obsMaxZ: number;
  hasObstacle: boolean;
  confidence: number;
}

interface SubmapRecord {
  id: string;
  tx: number;
  ty: number;
  lastAccessSec: number;
  cells: Map<string, SubmapCell>;
}

export interface SubmapBackendStats {
  activeSubmapCount: number;
  archivedSubmapCount: number;
  totalEvictionsToArchive: number;
  totalRevisitRestores: number;
  estimatedDriftM: number;
  gnssAnchorCount: number;
}

/**
 * P2 GLAM-SLAM / GS-GVINS / DynaMeshSLAM 1km+ submap-partitioned outdoor SLAM backend.
 * - Maintains bounded O(1) active submap cache (default 9 tiles of 25m x 25m) over 1km+ travel
 * - Archives evicted submaps for on-demand revisit restoration
 * - Supports GNSS/VI anchor fusion to bound long-range drift
 * - Exports standard RSI TerrainData (heights, slopesDeg, validCells, OBB obstacles).
 */
export class OutdoorSubmapSlamBackend {
  private readonly tileSizeM: number;
  private readonly cellSizeM: number;
  private readonly maxActiveSubmaps: number;
  private readonly bodyHeightM: number;

  private readonly activeSubmaps = new Map<string, SubmapRecord>();
  private readonly archivedSubmaps = new Map<string, SubmapRecord>();

  private estPose: [number, number, number] = [0, 0, 0];
  private driftX = 0;
  private driftY = 0;
  private gnssAnchorCount = 0;
  private totalEvictionsToArchive = 0;
  private totalRevisitRestores = 0;

  constructor(opts?: {
    tileSizeM?: number;
    cellSizeM?: number;
    maxActiveSubmaps?: number;
    bodyHeightM?: number;
  }) {
    this.tileSizeM = opts?.tileSizeM ?? 25.0;
    this.cellSizeM = opts?.cellSizeM ?? 0.5;
    this.maxActiveSubmaps = opts?.maxActiveSubmaps ?? 9;
    this.bodyHeightM = opts?.bodyHeightM ?? 0.60;
  }

  private tileCoords(x: number, y: number): [number, number] {
    return [Math.floor(x / this.tileSizeM), Math.floor(y / this.tileSizeM)];
  }

  private tileKey(tx: number, ty: number): string {
    return `${tx},${ty}`;
  }

  private getOrActivateSubmap(tx: number, ty: number, timeSec: number): SubmapRecord {
    const key = this.tileKey(tx, ty);
    let sub = this.activeSubmaps.get(key);
    if (sub) {
      sub.lastAccessSec = timeSec;
      return sub;
    }

    const archived = this.archivedSubmaps.get(key);
    if (archived) {
      this.archivedSubmaps.delete(key);
      archived.lastAccessSec = timeSec;
      sub = archived;
      this.totalRevisitRestores++;
    } else {
      sub = { id: key, tx, ty, lastAccessSec: timeSec, cells: new Map() };
    }

    this.activeSubmaps.set(key, sub);

    // LRU archive eviction to guarantee bounded O(1) active memory over 1km+ routes
    while (this.activeSubmaps.size > this.maxActiveSubmaps) {
      let oldestKey = '';
      let oldestTime = Infinity;
      for (const [k, s] of this.activeSubmaps.entries()) {
        if (k === key) continue;
        if (s.lastAccessSec < oldestTime) {
          oldestTime = s.lastAccessSec;
          oldestKey = k;
        }
      }
      if (!oldestKey) break;
      const evicted = this.activeSubmaps.get(oldestKey)!;
      this.activeSubmaps.delete(oldestKey);
      this.archivedSubmaps.set(oldestKey, evicted);
      this.totalEvictionsToArchive++;
    }

    return sub;
  }

  /** Remove locally misregistered cells after a jump, preserving distant tiles and LRU state. */
  public invalidateFootprint(x: number, y: number, radiusM: number): void {
    const [tx0, ty0] = this.tileCoords(x - radiusM, y - radiusM);
    const [tx1, ty1] = this.tileCoords(x + radiusM, y + radiusM);
    for (let tx = tx0; tx <= tx1; tx++) for (let ty = ty0; ty <= ty1; ty++) {
      const key = this.tileKey(tx, ty);
      const tile = this.activeSubmaps.get(key) ?? this.archivedSubmaps.get(key);
      if (!tile) continue;
      for (const cell of tile.cells.keys()) {
        const [i, j] = cell.split(',').map(Number);
        const cx = tx * this.tileSizeM + (i + 0.5) * this.cellSizeM;
        const cy = ty * this.tileSizeM + (j + 0.5) * this.cellSizeM;
        if (Math.hypot(cx - x, cy - y) <= radiusM) tile.cells.delete(cell);
      }
    }
  }

  /** Align the map to an externally supplied estimate, e.g. after a frame correction. */
  public setEstimatedPose(pose: readonly [number, number, number]): void {
    this.estPose = [...pose];
  }

  public stepOdometryAndMap(params: {
    deltaX: number;
    deltaY: number;
    deltaYaw: number;
    driftIncrementXY?: readonly [number, number];
    timeSec: number;
    staticObservations?: readonly AdapterPointObservation[];
  }): [number, number, number] {
    if (params.driftIncrementXY) {
      this.driftX += params.driftIncrementXY[0];
      this.driftY += params.driftIncrementXY[1];
    }
    this.estPose = [
      this.estPose[0] + params.deltaX + (params.driftIncrementXY?.[0] ?? 0),
      this.estPose[1] + params.deltaY + (params.driftIncrementXY?.[1] ?? 0),
      this.estPose[2] + params.deltaYaw,
    ];

    const [rtx, rty] = this.tileCoords(this.estPose[0], this.estPose[1]);
    this.getOrActivateSubmap(rtx, rty, params.timeSec);

    if (params.staticObservations) {
      for (const p of params.staticObservations) {
        const [tx, ty] = this.tileCoords(p.x, p.y);
        const sub = this.getOrActivateSubmap(tx, ty, params.timeSec);
        const ix = Math.floor((p.x - tx * this.tileSizeM) / this.cellSizeM);
        const iy = Math.floor((p.y - ty * this.tileSizeM) / this.cellSizeM);
        const cKey = `${ix},${iy}`;
        const existing = sub.cells.get(cKey);
        const conf = p.confidence ?? 0.9;
        if (!existing) {
          sub.cells.set(cKey, {
            groundZ: p.z,
            obsMaxZ: p.groundReturn ? -Infinity : p.z,
            hasObstacle: false,
            confidence: conf,
          });
        } else {
          const groundZ = Math.min(existing.groundZ, p.z);
          // Accumulate the lower surface and the highest potential vertical hit
          // separately. Ground can reveal the base of an earlier hit, but the
          // uphill edge of a cell cannot supply its top. Raw XYZ keeps the
          // original height-span test when no classification is available.
          const obsMaxZ = p.groundReturn ? existing.obsMaxZ : Math.max(existing.obsMaxZ, p.z);
          const heightAbove = obsMaxZ - groundZ;
          existing.groundZ = groundZ;
          existing.obsMaxZ = obsMaxZ;
          existing.hasObstacle = heightAbove > 0.22 && heightAbove <= this.bodyHeightM + 2.5;
          existing.confidence = Math.max(existing.confidence, conf);
        }
      }
    }

    return [...this.estPose];
  }

  /**
   * GS-GVINS GNSS/VI anchor correction: pulls accumulated pose drift toward GNSS measurement
   * weighted by measurement covariance.
   */
  public applyGnssAnchor(gnssXY: readonly [number, number], gnssStdM = 0.25): {
    correctedPose: [number, number, number];
    residualDriftM: number;
  } {
    const gain = 1.0 / (1.0 + gnssStdM * gnssStdM);
    const errX = gnssXY[0] - this.estPose[0];
    const errY = gnssXY[1] - this.estPose[1];
    this.estPose[0] += gain * errX;
    this.estPose[1] += gain * errY;
    this.driftX *= 1 - gain;
    this.driftY *= 1 - gain;
    this.gnssAnchorCount++;
    return {
      correctedPose: [...this.estPose],
      residualDriftM: Math.hypot(this.driftX, this.driftY),
    };
  }

  public getStats(): SubmapBackendStats {
    return {
      activeSubmapCount: this.activeSubmaps.size,
      archivedSubmapCount: this.archivedSubmaps.size,
      totalEvictionsToArchive: this.totalEvictionsToArchive,
      totalRevisitRestores: this.totalRevisitRestores,
      estimatedDriftM: Math.hypot(this.driftX, this.driftY),
      gnssAnchorCount: this.gnssAnchorCount,
    };
  }

  /**
   * Export a local TerrainData patch centered on the current pose from active submaps.
   */
  public exportActiveTerrainPatch(halfExtentM = 15.0): TerrainData {
    const stepM = this.cellSizeM;
    const cx = this.estPose[0];
    const cy = this.estPose[1];
    const minX = Math.floor((cx - halfExtentM) / stepM) * stepM + stepM / 2;
    const maxX = Math.ceil((cx + halfExtentM) / stepM) * stepM + stepM / 2;
    const minY = Math.floor((cy - halfExtentM) / stepM) * stepM + stepM / 2;
    const maxY = Math.ceil((cy + halfExtentM) / stepM) * stepM + stepM / 2;
    const cols = Math.max(2, Math.round((maxX - minX) / stepM) + 1);
    const rows = Math.max(2, Math.round((maxY - minY) / stepM) + 1);

    const heights = new Float32Array(rows * cols);
    const validCells = new Uint8Array(rows * cols);
    const obstacleMask = new Uint8Array(rows * cols);
    const zMin = new Float32Array(rows * cols);
    const zMax = new Float32Array(rows * cols);

    let minZ = Infinity;
    let maxZ = -Infinity;

    for (const sub of this.activeSubmaps.values()) {
      for (const [cKey, cell] of sub.cells.entries()) {
        const comma = cKey.indexOf(',');
        const ix = Number(cKey.slice(0, comma));
        const iy = Number(cKey.slice(comma + 1));
        const wx = sub.tx * this.tileSizeM + (ix + 0.5) * stepM;
        const wy = sub.ty * this.tileSizeM + (iy + 0.5) * stepM;
        if (wx < minX || wx > maxX || wy < minY || wy > maxY) continue;
        const c = Math.round((wx - minX) / stepM);
        const r = Math.round((wy - minY) / stepM);
        if (r < 0 || r >= rows || c < 0 || c >= cols) continue;
        const idx = r * cols + c;
        heights[idx] = cell.groundZ;
        validCells[idx] = 1;
        if (cell.groundZ < minZ) minZ = cell.groundZ;
        if (cell.groundZ > maxZ) maxZ = cell.groundZ;
        if (cell.hasObstacle) {
          obstacleMask[idx] = 1;
          zMin[idx] = cell.groundZ + 0.22;
          zMax[idx] = cell.obsMaxZ;
        }
      }
    }

    if (!Number.isFinite(minZ) || !Number.isFinite(maxZ)) {
      minZ = 0;
      maxZ = 0;
    }

    const slopesDeg = computeSlopesFromHeightGrid(heights, validCells, rows, cols, stepM, stepM);

    return {
      sceneId: 'wild_A',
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
      obstacles: clusterObstacleCells(rows, cols, minX, minY, stepM, obstacleMask, zMin, zMax),
      tasks: {
        schema: 'glam_submap_patch_v1',
        seed: 42,
        usd: '',
        goal_success_radius_m: 1.5,
        splits: { dev: [], protection: [], confirm: [] },
      },
      buildMeta: {
        seed: 42,
        step_m: stepM,
        source: 'outdoor_submap_slam_backend',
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

// ============================================================================
// P2: CoReMem Multi-Resolution Coverage + 1–2Hz Outdoor Semantic Goal Proposer
// ============================================================================

export type OutdoorSemanticLabel =
  | 'substation_gate'
  | 'transformer'
  | 'pathway'
  | 'bridge'
  | 'landmark'
  | 'charging_dock';

const OUTDOOR_VOCAB: ReadonlySet<string> = new Set<OutdoorSemanticLabel>([
  'substation_gate',
  'transformer',
  'pathway',
  'bridge',
  'landmark',
  'charging_dock',
]);

export interface OutdoorSemanticProposal extends VerifiedSemanticProposal {
  heightAboveGroundM: number;
  coarseCoverageRatio: number;
  fineCoverageRatio: number;
}

/**
 * P2 CoReMem coverage-aware multi-resolution outdoor semantic memory + 1–2Hz persistence proposer.
 * Tracks coarse (4m) & fine (1m) spatial coverage, queries terrain ground height (zero 1.31m hardcoding),
 * and filters proposals through Nav3R's 2-frame persistence gate (persist >= 2, drift <= 1.0m, conf >= 0.60).
 */
export class OutdoorCoReMemProposer {
  private readonly coarseResM: number;
  private readonly fineResM: number;
  private readonly coarseVisited = new Set<string>();
  private readonly fineVisited = new Set<string>();
  private readonly proposer: PersistentSemanticProposer;

  constructor(opts?: { coarseResM?: number; fineResM?: number; minIntervalSec?: number }) {
    this.coarseResM = opts?.coarseResM ?? 4.0;
    this.fineResM = opts?.fineResM ?? 1.0;
    this.proposer = new PersistentSemanticProposer({
      minIntervalSec: opts?.minIntervalSec ?? 0.5, // <= 2Hz
      minConfidence: 0.60,
      requiredPersistence: 2,
      maxDriftM: 1.0,
    });
  }

  public recordCoverage(robotX: number, robotY: number, sensorRadiusM = 6.0): void {
    const rCoarse = Math.ceil(sensorRadiusM / this.coarseResM);
    const c0 = Math.floor(robotX / this.coarseResM);
    const r0 = Math.floor(robotY / this.coarseResM);
    for (let dx = -rCoarse; dx <= rCoarse; dx++) {
      for (let dy = -rCoarse; dy <= rCoarse; dy++) {
        if (Math.hypot(dx * this.coarseResM, dy * this.coarseResM) <= sensorRadiusM) {
          this.coarseVisited.add(`${c0 + dx},${r0 + dy}`);
        }
      }
    }

    const rFine = Math.ceil(Math.min(sensorRadiusM, 4.0) / this.fineResM);
    const fc0 = Math.floor(robotX / this.fineResM);
    const fr0 = Math.floor(robotY / this.fineResM);
    for (let dx = -rFine; dx <= rFine; dx++) {
      for (let dy = -rFine; dy <= rFine; dy++) {
        if (Math.hypot(dx * this.fineResM, dy * this.fineResM) <= Math.min(sensorRadiusM, 4.0)) {
          this.fineVisited.add(`${fc0 + dx},${fr0 + dy}`);
        }
      }
    }
  }

  public getProtectedMemory() {
    return this.proposer.getProtectedMemory();
  }

  public hasFineCoverage(x: number, y: number) {
    return this.fineVisited.has([Math.floor(x/this.fineResM),Math.floor(y/this.fineResM)].join(','));
  }

  public getCoverageStats(): { coarseCells: number; fineCells: number } {
    return {
      coarseCells: this.coarseVisited.size,
      fineCells: this.fineVisited.size,
    };
  }

  public submitOutdoorDetections(params: {
    timeSec: number;
    robotXY: readonly [number, number];
    detections: readonly SemanticDetectionInput[];
    terrain?: TerrainData;
    expectedAreaM2?: number;
    sensorRadiusM?: number;
  }): { ran: boolean; proposal: OutdoorSemanticProposal | null } {
    this.recordCoverage(params.robotXY[0], params.robotXY[1], params.sensorRadiusM);
    const filtered = params.detections.filter((d) => OUTDOOR_VOCAB.has(d.label));
    const res = this.proposer.submitDetections(params.timeSec, filtered);
    if (!res.ran || !res.proposal) {
      return { ran: res.ran, proposal: null };
    }

    const [tx, ty] = res.proposal.targetXY;
    const groundZ = params.terrain ? sampleTerrainHeight(params.terrain, tx, ty) : 0;
    const areaRef = Math.max(16, params.expectedAreaM2 ?? 400);
    const coarseCov = Math.min(1, (this.coarseVisited.size * this.coarseResM * this.coarseResM) / areaRef);
    const fineCov = Math.min(1, (this.fineVisited.size * this.fineResM * this.fineResM) / areaRef);

    return {
      ran: true,
      proposal: {
        ...res.proposal,
        heightAboveGroundM: Number((res.proposal.z - groundZ).toFixed(3)),
        coarseCoverageRatio: Number(coarseCov.toFixed(4)),
        fineCoverageRatio: Number(fineCov.toFixed(4)),
      },
    };
  }
}
