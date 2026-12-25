import { getRobotBodyHeightM, obstacleDistanceXY } from './collision';
import { LivoxMid360Scanner, type BodyReturn } from './lidarScanner';
import { calibrateAndGateDepthFrame, type RsiGuardSignal } from './nav3rAdapter';
import { LocalOccupancyPatchAdapter, OutdoorCoReMemProposer, OutdoorSubmapSlamBackend } from './outdoorPerceptionStack';
import { ROBOT_PROFILES } from './profiles';
import { isTerrainValidCell, sampleTerrainHeight } from './terrainLoader';
import type { PerceptionStats, SimConfig, SimSnapshot, TerrainData } from './types';

type Pose = SimSnapshot['poseSlam'];

export function onlineEnabled(config: SimConfig) {
  return config.onlineLocalMapping ?? (config.slamId === 'glam_submap_1km' ||
    config.mappingId === 'voxel_raycaster' || config.mappingId === 'coremem_dual');
}

/** Stateful sensor fusion. This module accepts body returns and estimates only. */
export class OnlinePerception {
  readonly scanner = new LivoxMid360Scanner();
  readonly submap?: OutdoorSubmapSlamBackend;
  readonly memory?: OutdoorCoReMemProposer;
  readonly cell: number;
  readonly range: number;
  readonly bodyHeightM: number;
  private readonly external: boolean;
  private readonly local: LocalOccupancyPatchAdapter;
  private readonly window: number;
  private body: BodyReturn[] = [];
  private origin: Pose = [0, 0, 0, 0];
  private readonly area: number;
  patch?: TerrainData;
  guard?: RsiGuardSignal;

  constructor(config: SimConfig, scene: TerrainData, external = false) {
    this.external = external;
    // A 50 cm occupied voxel can overlap a neighbouring spawn in the V5
    // grove. Refine simulated returns and occupancy together. Raw streams
    // keep their original sampling. Physical radii and guard bands are fixed.
    this.cell = !external && scene.groveData ? 0.125 : scene.isSmall3dgs ? 0.25 : 0.5;
    this.range = ROBOT_PROFILES[config.robotId].sensorRangeM;
    this.window = Math.min(this.range, scene.isSmall3dgs ? 5 : 9);
    this.bodyHeightM = getRobotBodyHeightM(config.robotId);
    this.area = Math.max(1, (scene.maxX - scene.minX) * (scene.maxY - scene.minY));
    const opts = { cellSizeM: this.cell, bodyHeightM: this.bodyHeightM };
    this.local = new LocalOccupancyPatchAdapter({ ...opts, windowRadiusM: this.window });
    if (!external && config.slamId === 'glam_submap_1km') {
      this.submap = new OutdoorSubmapSlamBackend({ ...opts, tileSizeM: 25, maxActiveSubmaps: 9 });
    }
    if (config.mappingId === 'coremem_dual') this.memory = new OutdoorCoReMemProposer();
  }

  renderFrame() {
    return this.scanner.renderBody(this.body, this.origin, this.range);
  }

  ingest(pose: Pose, body: BodyReturn[], timeSec: number, config: SimConfig, small: boolean): PerceptionStats {
    const [x, y, z, yaw] = pose;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const points = body.map(p => ({
      x: x + c * p.x - s * p.y, y: y + s * p.x + c * p.y, z: z + p.z,
      groundReturn: this.external ? undefined : !p.obstacle,
    }));
    // Compare current range measurements with reprojected depth where we have prior
    // support. Bootstrap new rays with the simulated quantized depth channel.
    const depthGate = config.asyncLatencyNoise ? calibrateAndGateDepthFrame(
      points.map((p, i) => {
        const b = body[i];
        const h = this.patch && !b.obstacle && isTerrainValidCell(this.patch, p.x, p.y)
          ? sampleTerrainHeight(this.patch, p.x, p.y) - z : b.z;
        return Math.round(Math.hypot(b.x, b.y, h - 0.4) * 100) / 100;
      }),
      body.map(p => Math.hypot(p.x, p.y, p.z - 0.4)),
      { minValidMatches: 12, maxRangeM: this.range + 1 }
    ) : undefined;
    const admitted = depthGate?.admitted ?? true;
    this.guard = depthGate?.rsiGuardSignal;
    this.body = admitted ? body : [];
    this.origin = [...pose];
    const previousPatch = this.patch;
    if (this.submap) {
      this.submap.setEstimatedPose([x, y, yaw]);
      this.submap.stepOdometryAndMap({ deltaX: 0, deltaY: 0, deltaYaw: 0, timeSec,
        staticObservations: admitted ? points : [] });
      this.patch = this.submap.exportActiveTerrainPatch(this.window);
    } else {
      this.local.ingestFrame({ robotPoseRsi: [x, y, yaw], timeSec, points,
        coordinateFrame: 'rsi_zup', depthGate,
        rejectedFootprintXY: admitted ? undefined : points.map(p => [p.x, p.y]) });
      this.patch = this.local.buildLocalPatch({ sceneId: config.sceneId });
    }
    const patch = this.patch;
    patch.sceneId = config.sceneId;
    patch.isSmall3dgs = small;
    const mask = patch.validCells!;
    const detections = [];
    const surfaces: NonNullable<BodyReturn['surface']>[] = [];
    for (let i = 0; i < points.length; i++) {
      const p = points[i], b = body[i];
      const col = Math.round((p.x - patch.minX) / patch.stepX);
      const row = Math.round((p.y - patch.minY) / patch.stepY);
      if (row < 0 || col < 0 || row >= patch.rows || col >= patch.cols) continue;
      const idx = row * patch.cols + col;
      if (!admitted) { mask[idx] = 0; continue; }
      if (b.surface) surfaces[idx] = b.surface;
      if (b.roughness !== undefined && Number.isFinite(b.roughness)) (patch.roughnessGrid ??= new Float32Array(mask.length).fill(NaN))[idx] = b.roughness;
      if (b.stationPart) {
        const box = patch.obstacles.find(o => obstacleDistanceXY(o, p.x, p.y) <= this.cell * 0.5);
        if (box) box.sourceId = 'station:' + b.stationPart;
      }
      if (b.label) detections.push({ ...p, label: b.label, confidence: 0.85, timestampSec: timeSec });
    }
    if (surfaces.length) {
      // A rotating scan does not revisit every cell each frame. Reuse only
      // previously observed labels on the same registered local grid.
      const last = previousPatch;
      if (last?.surfaceClasses && last.stepM === patch.stepM) {
        const dc = Math.round((patch.minX-last.minX)/patch.stepX);
        const dr = Math.round((patch.minY-last.minY)/patch.stepY);
        for (let i=0;i<mask.length;i++) {
          if (!mask[i] || surfaces[i]) continue;
          const c=i%patch.cols+dc, r=Math.floor(i/patch.cols)+dr;
          if (c<0 || r<0 || c>=last.cols || r>=last.rows) continue;
          const j=r*last.cols+c;
          if (!last.validCells?.[j]) continue;
          surfaces[i]=last.surfaceClasses[j];
          if (last.roughnessGrid && patch.roughnessGrid) patch.roughnessGrid[i]=last.roughnessGrid[j];
        }
      }
      for (let i = 0; i < mask.length; i++) {
        if (!mask[i] || !surfaces[i]) surfaces[i] = 'unknown';
      }
      patch.surfaceClasses = surfaces;
      patch.surfaceEstimated = !this.external && (config.sceneId === 'hercules_outdoor' || config.sceneId.startsWith('wild_'));
    }
    // Preserve unknowns in the mask. Never blend zero datum into neighbouring elevations.
    let activeCells = 0;
    for (let i = 0; i < mask.length; i++) {
      if (mask[i]) activeCells++;
      else patch.heights[i] = z;
    }
    const stats: PerceptionStats = {
      activeCells, obstacleCount: patch.obstacles.length, bodyPointCount: this.body.length,
      nearestHitM: this.body.reduce((d, p) => p.obstacle ? Math.min(d, Math.hypot(p.x, p.y)) : d, this.range),
      submaps: this.submap?.getStats(), gate: depthGate?.reason ?? 'off',
    };
    if (this.memory) {
      if (admitted && body.length) this.memory.submitOutdoorDetections({
        timeSec, robotXY: [x, y], sensorRadiusM: this.range, detections, terrain: patch, expectedAreaM2: this.area,
      });
      const cells = this.memory.getCoverageStats();
      stats.coverage = { ...cells, coarseCoverageRatio: Math.min(1, cells.coarseCells * 16 / this.area),
        fineCoverageRatio: Math.min(1, cells.fineCells / this.area),
        semanticTargets: this.memory.getProtectedMemory().length };
    }
    return stats;
  }
}
