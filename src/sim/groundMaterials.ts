import { yardDistance } from './station';
import type { ObstacleInstance, SceneId, SurfaceMaterialId, TerrainData } from './types';
import { sampleWaterInfo } from './water';

export interface SurfacePhysics {
  id: SurfaceMaterialId;
  index: number;
  label: string;
  /** Coulomb-equivalent traction coefficient. */
  friction: number;
  /** Multiplicative forward speed factor. */
  speedFactor: number;
  /** Multiplicative yaw turn authority factor. */
  turnDamping: number;
  /** Lateral/downhill slip tendency [0..0.4]. */
  slipFactor: number;
  /** Nominal soft-ground sinkage in meters. */
  sinkageM: number;
  /** SLAM / odometry drift multiplier from wheel/foot slip. */
  slamNoiseMul: number;
  /** Additional A* traversal cost per step so planner prefers firmer ground. */
  astarCostAdd: number;
  /** PBR surface roughness reference. */
  roughness: number;
}

export const SURFACE_ORDER: SurfaceMaterialId[] = [
  'grass',
  'bedrock',
  'gravel',
  'mud',
  'pebble',
  'pine_litter',
  'earth_slope',
];

export const SURFACE_PHYSICS: Record<SurfaceMaterialId, SurfacePhysics> = {
  grass: {
    id: 'grass',
    index: 0,
    label: '高山草甸',
    friction: 0.86,
    speedFactor: 1.0,
    turnDamping: 1.0,
    slipFactor: 0.03,
    sinkageM: 0.008,
    slamNoiseMul: 1.0,
    astarCostAdd: 0.0,
    roughness: 0.88,
  },
  bedrock: {
    id: 'bedrock',
    index: 1,
    label: '裸露花岗岩',
    friction: 0.96,
    speedFactor: 1.04,
    turnDamping: 1.04,
    slipFactor: 0.01,
    sinkageM: 0.0,
    slamNoiseMul: 0.88,
    astarCostAdd: -0.05,
    roughness: 0.78,
  },
  gravel: {
    id: 'gravel',
    index: 2,
    label: '松散碎石坡',
    friction: 0.68,
    speedFactor: 0.86,
    turnDamping: 0.88,
    slipFactor: 0.14,
    sinkageM: 0.024,
    slamNoiseMul: 1.12,
    astarCostAdd: 0.35,
    roughness: 0.92,
  },
  mud: {
    id: 'mud',
    index: 3,
    label: '湿润泥地',
    friction: 0.42,
    speedFactor: 0.62,
    turnDamping: 0.72,
    slipFactor: 0.34,
    sinkageM: 0.068,
    slamNoiseMul: 1.28,
    astarCostAdd: 1.6,
    roughness: 0.25,
  },
  pebble: {
    id: 'pebble',
    index: 4,
    label: '河滩鹅卵石',
    friction: 0.52,
    speedFactor: 0.68,
    turnDamping: 0.78,
    slipFactor: 0.26,
    sinkageM: 0.032,
    slamNoiseMul: 1.22,
    astarCostAdd: 1.2,
    roughness: 0.31,
  },
  pine_litter: {
    id: 'pine_litter',
    index: 5,
    label: '林下松针层',
    friction: 0.76,
    speedFactor: 0.92,
    turnDamping: 0.94,
    slipFactor: 0.09,
    sinkageM: 0.02,
    slamNoiseMul: 1.05,
    astarCostAdd: 0.1,
    roughness: 0.94,
  },
  earth_slope: {
    id: 'earth_slope',
    index: 6,
    label: '裸露大土坡',
    friction: 0.56,
    speedFactor: 0.76,
    turnDamping: 0.82,
    slipFactor: 0.24,
    sinkageM: 0.036,
    slamNoiseMul: 1.18,
    astarCostAdd: 0.75,
    roughness: 0.87,
  },
};

const SURFACE_BY_INDEX: SurfacePhysics[] = SURFACE_ORDER.map((id) => SURFACE_PHYSICS[id]);

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

/** Smooth deterministic spatial patch noise in [0..1] for organic soil transitions. */
function patchNoise(x: number, y: number, freq: number, seed: number): number {
  const s =
    Math.sin(x * freq + Math.cos(y * freq * 1.13 + seed) * 1.45) *
    Math.cos(y * freq * 0.91 - Math.sin(x * freq * 0.87 - seed * 0.7) * 1.25);
  return 0.5 + 0.5 * s;
}

/**
 * Splat radial conifer crown density onto a 401x401 grid [0..1] for forest-floor pine litter,
 * ambient occlusion, dappled sunlight filtering, and shaded river stretches.
 */
export function buildCanopyDensityGrid(
  gridSize: number,
  stepM: number,
  obstacles: ReadonlyArray<ObstacleInstance>
): Float32Array {
  const grid = new Float32Array(gridSize * gridSize);
  for (let i = 0; i < obstacles.length; i++) {
    const o = obstacles[i];
    if (o.kind !== 'trees') continue;
    const h = o.heightM ?? 8.0 * (o.scale || 1);
    const crownR = (o.widthM ?? h * 0.42) * 0.68;
    if (crownR < 0.8) continue;
    const weight = 0.48 + 0.52 * clamp(h / 15.0, 0, 1);

    const minC = Math.max(0, Math.floor((o.x - crownR + 500) / stepM));
    const maxC = Math.min(gridSize - 1, Math.ceil((o.x + crownR + 500) / stepM));
    const minR = Math.max(0, Math.floor((o.y - crownR + 500) / stepM));
    const maxR = Math.min(gridSize - 1, Math.ceil((o.y + crownR + 500) / stepM));

    for (let r = minR; r <= maxR; r++) {
      const wy = -500 + r * stepM;
      const dy = wy - o.y;
      const rowOff = r * gridSize;
      for (let c = minC; c <= maxC; c++) {
        const wx = -500 + c * stepM;
        const dx = wx - o.x;
        const d = Math.hypot(dx, dy);
        if (d >= crownR) continue;
        const t = 1 - d / crownR;
        const contrib = t * t * (3 - 2 * t) * weight;
        const idx = rowOff + c;
        const next = grid[idx] + contrib;
        grid[idx] = next > 1.0 ? 1.0 : next;
      }
    }
  }
  return grid;
}

/**
 * Classify dominant ground material (surfaceGrid: Uint8Array) and smooth texture splat weights
 * (surfaceWeights: [bedrock, gravel, mudPebble, pineLitter], earthWeights: [earth_slope];
 * grass = 1 - sum).
 */
export function buildGroundSurfaceGrids(
  gridSize: number,
  stepM: number,
  heights: Float32Array,
  slopesDeg: Float32Array,
  canopyDensity: Float32Array,
  sceneId: SceneId,
  cliffMask?: Float32Array,
  earthenSlopeMask?: Float32Array
): { surfaceGrid: Uint8Array; surfaceWeights: Float32Array; earthWeights: Float32Array } {
  const n = gridSize * gridSize;
  const surfaceGrid = new Uint8Array(n);
  const surfaceWeights = new Float32Array(n * 4);
  const earthWeights = new Float32Array(n);
  const hasStation = sceneId !== 'highlands_1km';

  for (let r = 0; r < gridSize; r++) {
    const y = -500 + r * stepM;
    const rowOff = r * gridSize;
    for (let c = 0; c < gridSize; c++) {
      const x = -500 + c * stepM;
      const idx = rowOff + c;
      const z = heights[idx];
      const slope = slopesDeg[idx];
      const canopy = canopyDensity[idx];

      // Substation gravel pad: high-traction compacted base for deterministic station tests
      if (hasStation && yardDistance(x, y) < 2.0) {
        surfaceGrid[idx] = SURFACE_PHYSICS.bedrock.index;
        const wOff = idx * 4;
        surfaceWeights[wOff] = 0.35;
        surfaceWeights[wOff + 1] = 0.65;
        surfaceWeights[wOff + 2] = 0.0;
        surfaceWeights[wOff + 3] = 0.0;
        continue;
      }

      const wInfo = sampleWaterInfo(x, y, z);
      const pMud = patchNoise(x, y, 0.031, 1.7);
      const pGravel = patchNoise(x, y, 0.026, 4.3);
      const pRock = patchNoise(x, y, 0.022, 8.1);

      let wRock = 0;
      let wGravel = 0;
      let wMudPebble = 0;
      let wLitter = 0;
      let wEarth = 0;
      let domId: SurfaceMaterialId = 'grass';

      const cMask = cliffMask ? cliffMask[idx] : 0;
      const eMask = earthenSlopeMask ? earthenSlopeMask[idx] : 0;

      // 1) Wet riverbanks, pebble beaches & damp hollows
      const isPebble = wInfo.depth > -0.05 || wInfo.bankDistM < 2.2;
      const isBankMud = wInfo.bankDistM < 6.2 && z - wInfo.waterZ < 1.35;
      const isHollowMud = z < 1.2 && slope < 7.5 && pMud > 0.64;

      if (isPebble) {
        wMudPebble = 1.0;
        domId = 'pebble';
      } else if (isBankMud) {
        wMudPebble = clamp(1.0 - (wInfo.bankDistM - 2.2) / 4.2, 0.32, 0.96);
        domId = 'mud';
      } else if (isHollowMud) {
        wMudPebble = clamp((pMud - 0.60) * 2.4, 0.25, 0.92);
        if (wMudPebble > 0.45) domId = 'mud';
      }

      // 2) Exposed alpine granite bedrock on steep ridges / sheer cliff walls / high peaks
      const rockBySlope = clamp((slope - 13.5) / 8.0, 0, 1);
      const rockByCliff = Math.max(cMask > 0.28 ? cMask : 0, slope >= 34 ? clamp((slope - 26) / 14, 0, 1) : 0);
      const rockByElev = z > 20 ? clamp((z - 20) / 28, 0, 0.85) * clamp((slope - 8) / 10, 0, 1) : 0;
      const rockByPatch = pRock > 0.72 && slope > 9.0 ? clamp((pRock - 0.72) * 3.0, 0, 0.65) : 0;
      wRock = Math.max(rockBySlope * (1 - eMask * 0.75), rockByCliff, rockByElev * (1 - eMask * 0.6), rockByPatch * (1 - eMask * 0.7));

      // 3) Big bare earthen / clay embankments (大土坡)
      if (!isPebble && slope < 44) {
        const byLandform = eMask > 0.14 ? clamp(eMask * 1.15 * (1 - clamp((slope - 38) / 8, 0, 1)), 0, 0.96) : 0;
        const byNaturalPatch =
          slope >= 16 && slope <= 28 && pGravel > 0.62 && pRock < 0.45
            ? clamp((pGravel - 0.62) * 2.1, 0, 0.62)
            : 0;
        wEarth = Math.max(byLandform, byNaturalPatch * (1 - cMask));
        if (wEarth > 0.35 && cMask < 0.35) {
          wRock *= 1.0 - wEarth * 0.72;
        }
      }

      // 4) Loose scree / gravel on moderate slopes and mineral patches
      const gravBySlope = slope >= 9.0 && slope <= 21.0
        ? Math.sin(clamp((slope - 9.0) / 12.0, 0, 1) * Math.PI) * 0.88
        : 0;
      const gravByPatch = pGravel > 0.56 ? clamp((pGravel - 0.56) * 1.9, 0, 0.76) : 0;
      wGravel = Math.max(gravBySlope, gravByPatch * (1 - wMudPebble * 0.7)) * (1 - wEarth * 0.75);

      // 5) Soft reddish-brown pine needle litter under dense conifers
      if (!isPebble && canopy > 0.16) {
        wLitter =
          clamp((canopy - 0.14) / 0.52, 0, 0.94) *
          (1 - wMudPebble * 0.6) *
          (1 - wRock * 0.7) *
          (1 - wEarth * 0.75);
      }

      // Normalize splat weights so total <= 1.0 (remainder is base mossy grass)
      const sum = wRock + wGravel + wMudPebble + wLitter + wEarth;
      if (sum > 1.0) {
        const inv = 1.0 / sum;
        wRock *= inv;
        wGravel *= inv;
        wMudPebble *= inv;
        wLitter *= inv;
        wEarth *= inv;
      }

      const wOff = idx * 4;
      surfaceWeights[wOff] = wRock;
      surfaceWeights[wOff + 1] = wGravel;
      surfaceWeights[wOff + 2] = wMudPebble;
      surfaceWeights[wOff + 3] = wLitter;
      earthWeights[idx] = wEarth;

      // Determine dominant physical material id
      if (isPebble) {
        domId = 'pebble';
      } else if (wRock >= 0.52 && (cMask > 0.25 || slope >= 34)) {
        domId = 'bedrock';
      } else if (wEarth >= 0.34 && wEarth >= wRock && wEarth >= wGravel && wEarth >= wMudPebble && wEarth >= wLitter) {
        domId = 'earth_slope';
      } else if (wMudPebble >= 0.34 && wMudPebble >= wRock && wMudPebble >= wGravel && wMudPebble >= wLitter) {
        domId = 'mud';
      } else if (wRock >= 0.36 && wRock >= wGravel && wRock >= wLitter) {
        domId = 'bedrock';
      } else if (wGravel >= 0.36 && wGravel >= wLitter) {
        domId = 'gravel';
      } else if (wLitter >= 0.30) {
        domId = 'pine_litter';
      } else {
        domId = 'grass';
      }

      surfaceGrid[idx] = SURFACE_PHYSICS[domId].index;
    }
  }

  return { surfaceGrid, surfaceWeights, earthWeights };
}

export interface GroundSurfaceSample extends SurfacePhysics {
  waterDepthM: number;
}

/** O(1) lookup of ground material physics properties at world (x, y). */
export function sampleGroundSurface(
  terrain: TerrainData,
  x: number,
  y: number
): GroundSurfaceSample {
  if (!terrain.surfaceGrid) {
    return { ...SURFACE_PHYSICS.grass, waterDepthM: 0 };
  }
  const c = clamp(Math.round((x - terrain.minX) / terrain.stepX), 0, terrain.cols - 1);
  const r = clamp(Math.round((y - terrain.minY) / terrain.stepY), 0, terrain.rows - 1);
  const idIdx = terrain.surfaceGrid[r * terrain.cols + c];
  const base = SURFACE_BY_INDEX[idIdx] ?? SURFACE_PHYSICS.grass;

  let waterDepthM = 0;
  if (terrain.hasWater) {
    const z = terrain.heights[r * terrain.cols + c];
    const w = sampleWaterInfo(x, y, z);
    if (w.depth > 0) waterDepthM = w.depth;
  }
  return { ...base, waterDepthM };
}

/** Sample canopy shade factor [0.28..1.0] combining overhead & sun-offset tree crown density. */
export function sampleCanopyLightFactor(
  terrain: TerrainData,
  x: number,
  y: number,
  sunDirXY: [number, number] = [0.65, 0.35]
): number {
  if (!terrain.canopyDensity) return 1.0;
  const sampleAt = (px: number, py: number): number => {
    const c = clamp(Math.round((px - terrain.minX) / terrain.stepX), 0, terrain.cols - 1);
    const r = clamp(Math.round((py - terrain.minY) / terrain.stepY), 0, terrain.rows - 1);
    return terrain.canopyDensity![r * terrain.cols + c];
  };
  const direct = sampleAt(x, y);
  const sunShift = sampleAt(x + sunDirXY[0] * 5.0, y + sunDirXY[1] * 5.0);
  const occl = clamp(direct * 0.58 + sunShift * 0.42, 0, 1);
  return clamp(1.0 - occl * 0.64, 0.28, 1.0);
}
