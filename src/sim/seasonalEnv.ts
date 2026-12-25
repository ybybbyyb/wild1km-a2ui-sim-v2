import { computeSlopesFromHeightGrid } from './miami';
import type { OutdoorSurfaceClass } from './evidentialTraversability';
import type { DynamicObstacle, ObstacleInstance, TaskRoute, TasksPayload, TerrainData } from './types';

export type SeasonId =
  | 'spring_wet_mud_grass'
  | 'summer_dense_canopy'
  | 'autumn_slippery_leaves'
  | 'winter_snow_ice';

export const ALL_SEASONS: readonly SeasonId[] = [
  'spring_wet_mud_grass',
  'summer_dense_canopy',
  'autumn_slippery_leaves',
  'winter_snow_ice',
] as const;

export interface SeasonalPhysicsProfile {
  seasonId: SeasonId;
  label: string;
  frictionMu: number;
  baseSlipRatio: number;
  canopyHeightM: number;
  depthNoiseSigmaM: number;
  badFrameRate: number;
  maxSafeSlopeDeg: number;
  defaultSurfaceClass: OutdoorSurfaceClass;
  dynamicCount: number;
}

export interface CircularZone {
  x: number;
  y: number;
  radius: number;
}

export interface SeasonalHazardZone extends CircularZone {
  kind: 'wet_mud' | 'ice_slick' | 'steep_slope' | 'unknown_pit';
}

export interface SeasonalScenario {
  scenarioId: string;
  season: SeasonalPhysicsProfile;
  seed: number;
  split: 'train' | 'test';
  terrain: TerrainData;
  surfaceClasses: OutdoorSurfaceClass[];
  roughnessGrid: Float32Array;
  tallGrassZones: CircularZone[];
  hazardZones: SeasonalHazardZone[];
  dynamicObstacles: DynamicObstacle[];
  route: TaskRoute;
  /** Straight-line or minimum safe reference distance (m) used for SPL & path efficiency. */
  referenceOptimalDistM: number;
}

export const SEASONAL_PROFILES: Record<SeasonId, SeasonalPhysicsProfile> = {
  spring_wet_mud_grass: {
    seasonId: 'spring_wet_mud_grass',
    label: '春季湿泥高草',
    frictionMu: 0.72,
    baseSlipRatio: 0.14,
    canopyHeightM: 2.8,
    depthNoiseSigmaM: 0.03,
    badFrameRate: 0.02,
    maxSafeSlopeDeg: 28,
    defaultSurfaceClass: 'gravel',
    dynamicCount: 1,
  },
  summer_dense_canopy: {
    seasonId: 'summer_dense_canopy',
    label: '夏季密林树冠',
    frictionMu: 0.85,
    baseSlipRatio: 0.06,
    canopyHeightM: 2.35,
    depthNoiseSigmaM: 0.04,
    badFrameRate: 0.03,
    maxSafeSlopeDeg: 30,
    defaultSurfaceClass: 'paved_road',
    dynamicCount: 2,
  },
  autumn_slippery_leaves: {
    seasonId: 'autumn_slippery_leaves',
    label: '秋季落叶湿坡',
    frictionMu: 0.56,
    baseSlipRatio: 0.24,
    canopyHeightM: 2.6,
    depthNoiseSigmaM: 0.075,
    badFrameRate: 0.06,
    maxSafeSlopeDeg: 25,
    defaultSurfaceClass: 'gravel',
    dynamicCount: 1,
  },
  winter_snow_ice: {
    seasonId: 'winter_snow_ice',
    label: '冬季冰雪深坑',
    frictionMu: 0.38,
    baseSlipRatio: 0.42,
    canopyHeightM: 3.0,
    depthNoiseSigmaM: 0.14,
    badFrameRate: 0.14,
    maxSafeSlopeDeg: 22,
    defaultSurfaceClass: 'gravel',
    dynamicCount: 1,
  },
};

function createSeededRng(seed: number): () => number {
  let state = (seed >>> 0) || 1;
  return () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return state / 4294967296;
  };
}

/**
 * Build a deterministic seasonal outdoor simulation scenario compatible with RsiSimulationEngine
 * and the P0-P2 perception-navigation stack.
 */
export function buildSeasonalScenario(
  seasonId: SeasonId,
  seed: number,
  split: 'train' | 'test'
): SeasonalScenario {
  const season = SEASONAL_PROFILES[seasonId];
  const rng = createSeededRng(seed * 7919 + ALL_SEASONS.indexOf(seasonId) * 104729 + (split === 'test' ? 997 : 13));

  const minX = 0;
  const maxX = 28;
  const minY = 0;
  const maxY = 16;
  const stepM = 0.5;
  const cols = Math.round((maxX - minX) / stepM) + 1; // 57
  const rows = Math.round((maxY - minY) / stepM) + 1; // 33
  const total = rows * cols;

  const heights = new Float32Array(total);
  const validCells = new Uint8Array(total).fill(1);
  const roughnessGrid = new Float32Array(total).fill(0.03);
  const surfaceClasses: OutdoorSurfaceClass[] = new Array(total).fill(season.defaultSurfaceClass);

  const obstacles: ObstacleInstance[] = [];
  const tallGrassZones: CircularZone[] = [];
  const hazardZones: SeasonalHazardZone[] = [];
  const dynamicObstacles: DynamicObstacle[] = [];

  const jitter = (amp: number) => (rng() - 0.5) * 2 * amp;

  // Base terrain relief per season
  for (let r = 0; r < rows; r++) {
    const y = minY + r * stepM;
    for (let c = 0; c < cols; c++) {
      const x = minX + c * stepM;
      const idx = r * cols + c;
      let z = 0.12 * Math.sin(x * 0.25) * Math.cos((y - 8) * 0.3);
      if (seasonId === 'autumn_slippery_leaves') {
        // Gentle navigable ridge in the middle + steep 36 deg bank on the north side (y > 12.2)
        z += 0.14 * Math.sin((x - 4) * 0.35) + (y > 12.0 ? (y - 12.0) * 0.78 : 0);
      } else if (seasonId === 'winter_snow_ice') {
        z += 0.18 * Math.sin(x * 0.22);
      }
      heights[idx] = z;
    }
  }

  // Season-specific static obstacles, tall grass false obstacles, hazards & dynamic traffic
  if (seasonId === 'spring_wet_mud_grass') {
    // 2 tall-grass false obstacle patches directly on the main corridor (y ~ 8)
    tallGrassZones.push(
      { x: 9.5 + jitter(0.8), y: 8.0 + jitter(0.5), radius: 2.1 },
      { x: 18.5 + jitter(0.8), y: 7.9 + jitter(0.5), radius: 2.0 }
    );
    // Localized wet mud pockets off-center (true physical slip hazard)
    hazardZones.push(
      { kind: 'wet_mud', x: 14.0 + jitter(0.6), y: 5.2 + jitter(0.4), radius: 1.8 },
      { kind: 'wet_mud', x: 14.5 + jitter(0.6), y: 11.0 + jitter(0.4), radius: 1.7 }
    );
    // Rigid boulders framing the corridor
    obstacles.push(
      { kind: 'rocks', x: 14.0, y: 8.4 + jitter(0.3), z: 0, radius: 0.75, scale: 1, yaw: 0, collidable: true, zRange: [0, 1.1] },
      { kind: 'trees', x: 6.5, y: 5.0, z: 0, radius: 0.55, scale: 1, yaw: 0, collidable: true, zRange: [0, 3.5] },
      { kind: 'trees', x: 21.5, y: 11.2, z: 0, radius: 0.55, scale: 1, yaw: 0, collidable: true, zRange: [0, 3.5] }
    );
  } else if (seasonId === 'summer_dense_canopy') {
    // Narrow forest corridor walls (compact OBBs) + overhead canopy (zRange above Go2 0.60m -> passable underneath!)
    obstacles.push(
      { kind: 'barrier_wall', x: 11.0, y: 4.8, z: 0, radius: 2.0, scale: 1, yaw: 0, collidable: true, sizeXY: [0.35, 4.2], zRange: [0, 2.4] },
      { kind: 'barrier_wall', x: 11.0, y: 11.4, z: 0, radius: 2.0, scale: 1, yaw: 0, collidable: true, sizeXY: [0.35, 4.2], zRange: [0, 2.4] },
      { kind: 'trees', x: 17.5 + jitter(0.5), y: 8.2 + jitter(0.4), z: 0, radius: 0.7, scale: 1, yaw: 0, collidable: true, zRange: [0, 4.0] },
      // Overhead dense canopy arch (zRange [2.2, 3.8], must NOT block 0.60m Go2)
      { kind: 'rigid_entity', x: 14.5, y: 8.0, z: 2.2, radius: 2.5, scale: 1, yaw: 0, collidable: true, sizeXY: [4.0, 5.0], zRange: [2.2, 3.8] }
    );
    tallGrassZones.push({ x: 21.0 + jitter(0.6), y: 8.0 + jitter(0.4), radius: 1.6 });
  } else if (seasonId === 'autumn_slippery_leaves') {
    // Slippery leaf-covered mud/slope pockets + fallen logs (rotated OBBs)
    hazardZones.push(
      { kind: 'wet_mud', x: 11.5 + jitter(0.5), y: 8.3 + jitter(0.4), radius: 1.5 },
      { kind: 'steep_slope', x: 15.0, y: 13.8, radius: 2.2 }
    );
    tallGrassZones.push({ x: 17.5 + jitter(0.6), y: 7.2 + jitter(0.4), radius: 1.7 });
    obstacles.push(
      { kind: 'logs', x: 15.0, y: 9.6 + jitter(0.3), z: 0, radius: 1.2, scale: 0.85, yaw: 0.35, collidable: true, sizeXY: [2.2, 0.45], zRange: [0, 0.55] },
      { kind: 'rocks', x: 20.5, y: 8.6 + jitter(0.4), z: 0, radius: 0.75, scale: 1, yaw: 0, collidable: true, zRange: [0, 1.0] }
    );
  } else if (seasonId === 'winter_snow_ice') {
    // Ice slick patch + unobserved snow-covered pit (validCells = 0)
    const pitX = 13.5 + jitter(0.6);
    const pitY = 8.0 + jitter(0.4);
    hazardZones.push(
      { kind: 'unknown_pit', x: pitX, y: pitY, radius: 1.45 },
      { kind: 'ice_slick', x: 20.0 + jitter(0.5), y: 7.8 + jitter(0.4), radius: 1.6 }
    );
    obstacles.push(
      { kind: 'rocks', x: 8.5, y: 9.4 + jitter(0.3), z: 0, radius: 0.7, scale: 1, yaw: 0, collidable: true, zRange: [0, 1.0] },
      { kind: 'barrier_wall', x: 18.0, y: 11.2, z: 0, radius: 1.5, scale: 1, yaw: 0.1, collidable: true, sizeXY: [0.3, 3.0], zRange: [0, 1.6] }
    );
  }

  // Paint tall grass & hazard cells onto surfaceClasses, roughnessGrid, and validCells
  for (let r = 0; r < rows; r++) {
    const y = minY + r * stepM;
    for (let c = 0; c < cols; c++) {
      const x = minX + c * stepM;
      const idx = r * cols + c;
      for (const g of tallGrassZones) {
        if (Math.hypot(x - g.x, y - g.y) <= g.radius) {
          surfaceClasses[idx] = 'tall_grass';
          roughnessGrid[idx] = 0.36;
        }
      }
      for (const h of hazardZones) {
        if (Math.hypot(x - h.x, y - h.y) <= h.radius) {
          if (h.kind === 'unknown_pit') {
            validCells[idx] = 0;
            surfaceClasses[idx] = 'unknown';
          } else if (h.kind === 'wet_mud') {
            surfaceClasses[idx] = 'wet_mud';
            roughnessGrid[idx] = 0.04;
          } else if (h.kind === 'ice_slick') {
            surfaceClasses[idx] = 'ice_slick';
            roughnessGrid[idx] = 0.02;
          }
        }
      }
    }
  }

  // Dynamic obstacles crossing laterally outside immediate spawn/goal zones
  for (let d = 0; d < season.dynamicCount; d++) {
    dynamicObstacles.push({
      id: `${seasonId}_dyn_${d}`,
      x: 10.0 + d * 7.0 + jitter(0.5),
      y: d % 2 === 0 ? 4.2 : 11.8,
      vx: 0,
      vy: d % 2 === 0 ? 0.55 : -0.55,
      radius: 0.45,
      active: true,
    });
  }

  const slopesDeg = computeSlopesFromHeightGrid(heights, validCells, rows, cols, stepM, stepM);

  const startXY: [number, number] = [2.5, 8.0 + jitter(0.3)];
  const goalXY: [number, number] = [25.5, 8.0 + jitter(0.3)];
  const straightDist = Math.hypot(goalXY[0] - startXY[0], goalXY[1] - startXY[1]);

  const route: TaskRoute = {
    start_idx: 0,
    goal_idx: 1,
    start_xyz: [startXY[0], startXY[1], 0],
    goal_xyz: [goalXY[0], goalXY[1], 0],
    goal_distance_m: straightDist,
    initial_yaw_rad: Math.atan2(goalXY[1] - startXY[1], goalXY[0] - startXY[0]),
    elev_delta_m: 0,
    slope_ratio: 0,
    start_clearance_m: 2.5,
    goal_clearance_m: 2.5,
    corridor_obstacles: obstacles.length,
    obstacle_types: {},
    route_id: `${seasonId}_${split}_s${seed}`,
    split: split === 'train' ? 'dev' : 'confirm',
    max_nav_steps: 380,
  };

  const tasks: TasksPayload = {
    schema: 'seasonal_outdoor_v1',
    seed,
    usd: '',
    goal_success_radius_m: 0.85,
    splits: {
      dev: split === 'train' ? [route] : [],
      protection: [],
      confirm: split === 'test' ? [route] : [],
    },
  };

  const terrain: TerrainData = {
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
    minZ: -1,
    maxZ: 5,
    heights,
    slopesDeg,
    surfaceClasses,
    roughnessGrid,
    validCells,
    obstacles,
    tasks,
    buildMeta: {
      seed,
      step_m: stepM,
      source: `seasonal_${seasonId}`,
      height_m: [-1, 5],
      slope_deg_p50_p90_p99_max: [2, 8, 18, 36],
      vertices: total,
      triangles: (rows - 1) * (cols - 1) * 2,
      counts: { rocks: 1, trees: 2, bushes: tallGrassZones.length, logs: 0 },
      safe_candidates: 1,
      usd_sha256: '',
    },
  };

  return {
    scenarioId: route.route_id,
    season,
    seed,
    split,
    terrain,
    surfaceClasses,
    roughnessGrid,
    tallGrassZones,
    hazardZones,
    dynamicObstacles,
    route,
    referenceOptimalDistM: straightDist,
  };
}

export function buildSeasonalDataset(opts?: {
  trainSeeds?: readonly number[];
  testSeeds?: readonly number[];
}): { trainScenarios: SeasonalScenario[]; testScenarios: SeasonalScenario[] } {
  const trainSeeds = opts?.trainSeeds ?? [101, 102, 103];
  const testSeeds = opts?.testSeeds ?? [201, 202, 203, 204];

  const trainScenarios: SeasonalScenario[] = [];
  const testScenarios: SeasonalScenario[] = [];

  for (const seasonId of ALL_SEASONS) {
    for (const s of trainSeeds) {
      trainScenarios.push(buildSeasonalScenario(seasonId, s, 'train'));
    }
    for (const s of testSeeds) {
      testScenarios.push(buildSeasonalScenario(seasonId, s, 'test'));
    }
  }

  return { trainScenarios, testScenarios };
}
