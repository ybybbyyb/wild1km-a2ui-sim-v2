import { obstacleContainsPoint3D } from './collision';
import { entryFraction } from './station';
import { isTerrainValidCell, sampleTerrainHeight } from './terrainLoader';
import type { ObstacleInstance, SimSnapshot, TerrainData } from './types';

export interface PolarLidarHit {
  angleRad: number; // robot-local azimuth (0 = forward, +CCW left)
  distM: number;
  isObstacle: boolean;
  heightRelM: number;
}

export interface LidarScanStats {
  pointCount: number;
  nearestObstacleM: number;
  frontClearanceM: number;
  leftClearanceM: number;
  rightClearanceM: number;
  scanHz: number;
  maxRangeM: number;
  sweepAngleRad: number;
}

export interface LidarFrameOutput {
  cloudPositions: Float32Array;
  cloudColors: Float32Array;
  cloudCount: number;
  beamPositions: Float32Array;
  beamColors: Float32Array;
  beamVertexCount: number;
  polarHits: PolarLidarHit[];
  stats: LidarScanStats;
}

const MAX_CLOUD_POINTS = 1536;
const MAX_POLAR_HITS = 220;
const ELEVATION_DEG = [-6, -1, 4, 12, 24, 40];
const AZIMUTH_SAMPLES = 24;
const MARCH_STEPS = 18;

function wrapAngle(a: number): number {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

function obstacleContainsPoint(o: ObstacleInstance, x: number, y: number, z: number): boolean {
  return obstacleContainsPoint3D(o, x, y, z);
}

/**
 * Lightweight 3D multi-ring Livox Mid-360 non-repetitive rosette scanner.
 * Produces rolling 3D point cloud, active laser fan lines, and ego-polar radar telemetry.
 */
export class LivoxMid360Scanner {
  private cloudPos = new Float32Array(MAX_CLOUD_POINTS * 3);
  private cloudCol = new Float32Array(MAX_CLOUD_POINTS * 3);
  private writeCursor = 0;
  private filledCount = 0;
  private polarRing: PolarLidarHit[] = [];
  private scanIndex = 0;

  public clear(): void {
    this.writeCursor = 0;
    this.filledCount = 0;
    this.polarRing = [];
    this.scanIndex = 0;
  }

  public scanTick(
    terrain: TerrainData,
    snap: SimSnapshot,
    sensorSimOrigin: [number, number, number],
    robotYawRad: number,
    animTimeSec: number
  ): LidarFrameOutput {
    const [ox, oy, oz] = sensorSimOrigin;
    const maxRangeM = terrain.isSmall3dgs ? 14.0 : 28.0;
    const minRangeM = 0.25;
    const sweepAngleRad = (animTimeSec * Math.PI * 2 * 1.4) % (Math.PI * 2);
    const rosettePhase = (this.scanIndex * 0.39) % (Math.PI * 2);
    this.scanIndex++;

    // Pre-filter obstacles inside LiDAR spherical reach
    const rangePad = maxRangeM + 2.5;
    const nearStatic = terrain.obstacles.filter(
      (o) => o.collidable && !o.stationPart && Math.abs(o.x - ox) <= rangePad && Math.abs(o.y - oy) <= rangePad
    );
    const nearStation = terrain.station?.filter(({rectXY:[l,s,r,n]}) =>
      ox+maxRangeM>=l && ox-maxRangeM<=r && oy+maxRangeM>=s && oy-maxRangeM<=n);
    const nearDynamic = snap.dynamicObstacles.filter((d) => d.active);

    const beamPositions = new Float32Array(AZIMUTH_SAMPLES * 2 * 3);
    const beamColors = new Float32Array(AZIMUTH_SAMPLES * 2 * 3);
    let beamVerts = 0;

    const framePolar: PolarLidarHit[] = [];
    const nearObsThresh = terrain.isSmall3dgs ? 1.4 : 3.2;

    for (let ai = 0; ai < AZIMUTH_SAMPLES; ai++) {
      const localAz = (ai / AZIMUTH_SAMPLES) * Math.PI * 2 + rosettePhase;
      const worldAz = robotYawRad + localAz;
      const cosAz = Math.cos(worldAz);
      const sinAz = Math.sin(worldAz);

      for (let ei = 0; ei < ELEVATION_DEG.length; ei++) {
        const elevRad = (ELEVATION_DEG[ei] * Math.PI) / 180;
        const cosEl = Math.cos(elevRad);
        const sinEl = Math.sin(elevRad);

        const dx = cosEl * cosAz;
        const dy = cosEl * sinAz;
        const dz = sinEl;

        let hitRange = -1;
        let hitObstacle = false;
        let hx = ox;
        let hy = oy;
        let hz = oz;

        // The march interval exceeds the fence thickness. Intersect it analytically.
        let stationRange = Infinity;
        if (nearStation) for (const box of nearStation) {
          const t = entryFraction(box,ox,oy,dx*maxRangeM,dy*maxRangeM,0,oz,dz*maxRangeM);
          stationRange = Math.min(stationRange,t*maxRangeM);
        }
        for (let step = 1; step <= MARCH_STEPS; step++) {
          const r = minRangeM + ((maxRangeM - minRangeM) * step) / MARCH_STEPS;
          if (stationRange <= r) {
            hitRange = stationRange;
            hitObstacle = true;
            hx = ox + dx * hitRange;
            hy = oy + dy * hitRange;
            hz = oz + dz * hitRange;
            break;
          }
          const px = ox + dx * r;
          const py = oy + dy * r;
          const pz = oz + dz * r;

          if (
            px < terrain.minX ||
            px > terrain.maxX ||
            py < terrain.minY ||
            py > terrain.maxY
          ) {
            break;
          }

          let collided = false;
          for (let i = 0; i < nearDynamic.length; i++) {
            const d = nearDynamic[i];
            const distSq = (px - d.x) * (px - d.x) + (py - d.y) * (py - d.y);
            if (distSq <= d.radius * d.radius) {
              const gzD = sampleTerrainHeight(terrain, d.x, d.y);
              if (pz >= gzD && pz <= gzD + 0.72) {
                collided = true;
                break;
              }
            }
          }

          if (!collided) {
            for (let i = 0; i < nearStatic.length; i++) {
              if (obstacleContainsPoint(nearStatic[i], px, py, pz)) {
                collided = true;
                break;
              }
            }
          }

          if (collided) {
            hitRange = r;
            hitObstacle = true;
            hx = px;
            hy = py;
            hz = pz;
            break;
          }

          if (isTerrainValidCell(terrain, px, py)) {
            const groundZ = sampleTerrainHeight(terrain, px, py);
            if (pz <= groundZ + 0.04) {
              hitRange = r;
              hitObstacle = false;
              hx = px;
              hy = py;
              hz = groundZ + 0.04;
              break;
            }
          }
        }

        if (hitRange > 0) {
          let rCol = 0.16;
          let gCol = 0.88;
          let bCol = 0.82;
          if (hitObstacle) {
            if (hitRange < nearObsThresh) {
              rCol = 1.0;
              gCol = 0.28;
              bCol = 0.24;
            } else {
              rCol = 1.0;
              gCol = 0.72;
              bCol = 0.16;
            }
          } else {
            const tNorm = Math.min(1, hitRange / maxRangeM);
            rCol = 0.12 + 0.12 * tNorm;
            gCol = 0.92 - 0.3 * tNorm;
            bCol = 0.78 + 0.22 * tNorm;
          }

          // Three.js Y-up coords: (hx, hz, -hy)
          const pOff = this.writeCursor * 3;
          this.cloudPos[pOff] = hx;
          this.cloudPos[pOff + 1] = hz;
          this.cloudPos[pOff + 2] = -hy;
          this.cloudCol[pOff] = rCol;
          this.cloudCol[pOff + 1] = gCol;
          this.cloudCol[pOff + 2] = bCol;
          this.writeCursor = (this.writeCursor + 1) % MAX_CLOUD_POINTS;
          if (this.filledCount < MAX_CLOUD_POINTS) this.filledCount++;

          if (ei <= 2) {
            framePolar.push({
              angleRad: wrapAngle(localAz),
              distM: hitRange,
              isObstacle: hitObstacle,
              heightRelM: hz - oz,
            });
          }

          // Active laser fan rays from the -1 deg horizontal ring
          if (ei === 1 && beamVerts / 2 < AZIMUTH_SAMPLES) {
            const bOff = beamVerts * 3;
            beamPositions[bOff] = ox;
            beamPositions[bOff + 1] = oz;
            beamPositions[bOff + 2] = -oy;
            beamPositions[bOff + 3] = hx;
            beamPositions[bOff + 4] = hz;
            beamPositions[bOff + 5] = -hy;

            beamColors[bOff] = 0.2;
            beamColors[bOff + 1] = 0.9;
            beamColors[bOff + 2] = 1.0;
            beamColors[bOff + 3] = rCol;
            beamColors[bOff + 4] = gCol;
            beamColors[bOff + 5] = bCol;
            beamVerts += 2;
          }
        }
      }
    }

    for (const ph of framePolar) {
      this.polarRing.push(ph);
      if (this.polarRing.length > MAX_POLAR_HITS) {
        this.polarRing.shift();
      }
    }

    let nearestObstacleM = maxRangeM;
    let frontClearanceM = maxRangeM;
    let leftClearanceM = maxRangeM;
    let rightClearanceM = maxRangeM;

    for (const h of this.polarRing) {
      if (!h.isObstacle) continue;
      if (h.distM < nearestObstacleM) nearestObstacleM = h.distM;
      const deg = (h.angleRad * 180) / Math.PI;
      if (Math.abs(deg) <= 35 && h.distM < frontClearanceM) {
        frontClearanceM = h.distM;
      } else if (deg > 35 && deg <= 125 && h.distM < leftClearanceM) {
        leftClearanceM = h.distM;
      } else if (deg < -35 && deg >= -125 && h.distM < rightClearanceM) {
        rightClearanceM = h.distM;
      }
    }

    return {
      cloudPositions: this.cloudPos.subarray(0, this.filledCount * 3),
      cloudColors: this.cloudCol.subarray(0, this.filledCount * 3),
      cloudCount: this.filledCount,
      beamPositions: beamPositions.subarray(0, beamVerts * 3),
      beamColors: beamColors.subarray(0, beamVerts * 3),
      beamVertexCount: beamVerts,
      polarHits: this.polarRing,
      stats: {
        pointCount: this.filledCount,
        nearestObstacleM,
        frontClearanceM,
        leftClearanceM,
        rightClearanceM,
        scanHz: 15,
        maxRangeM,
        sweepAngleRad,
      },
    };
  }
}
