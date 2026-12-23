import { bodyRadius, entryFraction, stationX, stationY } from './station';
import { sampleTerrainHeight } from './terrainLoader';
import type {
  DynamicObstacle,
  ObstacleInstance,
  RobotId,
  TerrainData,
} from './types';

export interface SweptHit {
  fraction: number;
  normalX: number;
  normalY: number;
  penetrationM: number;
  kind: string;
  label: string;
  isStation: boolean;
  isDynamic: boolean;
  initialOverlap: boolean;
  escaping: boolean;
}

export interface SweptQueryOptions {
  /** Dynamic obstacle step duration (s) for relative continuous sweep. */
  dtSec?: number;
  /** Optional pre-filtered static obstacle subset for fast A* grid queries. */
  staticObstacles?: readonly ObstacleInstance[];
  /** Skip checking station boxes (e.g., when already handled). */
  ignoreStation?: boolean;
  /** Skip dynamic obstacles (e.g., static-only planning checks). */
  ignoreDynamic?: boolean;
  /** Allow escaping motion when starting inside an obstacle and moving strictly outward. */
  allowEscapingOverlap?: boolean;
  /** Robot vertical body span above ground (m) for explicit zRange obstacles. */
  bodyHeightM?: number;
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

/**
 * Effective horizontal collision radius for a robot in the current terrain scale.
 * Small metric 3DGS scenes operate at ~0.5x nominal clearance/footprint scale.
 */
export function getRobotCollisionRadius(robotId: RobotId, terrain: TerrainData): number {
  const base = bodyRadius[robotId] ?? 0.5;
  return terrain.isSmall3dgs ? base * 0.5 : base;
}

/**
 * Vertical body height envelope above local ground (m), matching FieldHarness BODY_HEIGHT = 0.60m for Go2.
 */
export function getRobotBodyHeightM(robotId: RobotId): number {
  if (robotId === 'g1') return 1.45;
  if (robotId === 'hunter_se') return 0.65;
  return 0.60;
}

const PART_LABELS: Record<string, string> = {
  rocks: '岩石',
  trees: '树干',
  logs: '倒木',
  tree_or_pole: '树杆/立柱',
  barrier_wall: '路障/墙体',
  rigid_entity: '刚体障碍',
};

function obstacleLabel(o: ObstacleInstance): string {
  if (o.parkedVehicle) return o.parkedVehicle;
  if (o.stationPart) return o.stationPart;
  return PART_LABELS[o.kind] || o.kind;
}

/**
 * Check whether an obstacle is collidable and overlaps the robot's vertical body band at (x, y).
 * Soft vegetation (`bushes`) and `collidable === false` never block motion.
 */
export function isObstacleCollidableAt(
  terrain: TerrainData,
  o: ObstacleInstance,
  x: number,
  y: number,
  bodyHeightM = 0.60
): boolean {
  if (!o.collidable || o.kind === 'bushes') return false;
  if (o.stationPart) return true;
  if (o.zRange) {
    const gz = sampleTerrainHeight(terrain, x, y);
    const stepClearance = 0.04;
    if (o.zRange[1] < gz + stepClearance || o.zRange[0] > gz + bodyHeightM) {
      return false;
    }
  }
  return true;
}

interface ResolvedOBB {
  cx: number;
  cy: number;
  hx: number;
  hy: number;
  yaw: number;
}

function resolveOBB(o: ObstacleInstance): ResolvedOBB | null {
  if (o.sizeXY) {
    return {
      cx: o.x,
      cy: o.y,
      hx: Math.max(0.01, o.sizeXY[0] * 0.5),
      hy: Math.max(0.01, o.sizeXY[1] * 0.5),
      yaw: o.yaw || 0,
    };
  }
  if (o.rectXY) {
    const [x0, y0, x1, y1] = o.rectXY;
    return {
      cx: 0.5 * (x0 + x1),
      cy: 0.5 * (y0 + y1),
      hx: Math.max(0.01, 0.5 * (x1 - x0)),
      hy: Math.max(0.01, 0.5 * (y1 - y0)),
      yaw: o.yaw || 0,
    };
  }
  if (o.kind === 'logs') {
    const s = o.scale > 0 ? o.scale : Math.max(0.25, o.radius / 1.55);
    return {
      cx: o.x,
      cy: o.y,
      hx: Math.max(0.2, 1.9 * s),
      hy: Math.max(0.1, 0.27 * s),
      yaw: o.yaw || 0,
    };
  }
  return null;
}

/**
 * Signed distance (>=0) from XY point to obstacle surface (handles OBB, AABB, fallen logs, and circles).
 */
export function obstacleDistanceXY(o: ObstacleInstance, x: number, y: number): number {
  const obb = resolveOBB(o);
  if (obb) {
    const cosY = Math.cos(obb.yaw);
    const sinY = Math.sin(obb.yaw);
    const dx = x - obb.cx;
    const dy = y - obb.cy;
    const lx = cosY * dx + sinY * dy;
    const ly = -sinY * dx + cosY * dy;
    const ex = Math.max(0, Math.abs(lx) - obb.hx);
    const ey = Math.max(0, Math.abs(ly) - obb.hy);
    return Math.hypot(ex, ey);
  }
  return Math.max(0, Math.hypot(x - o.x, y - o.y) - o.radius);
}

/**
 * 3D point containment check shared with LivoxMid360Scanner.
 */
export function obstacleContainsPoint3D(o: ObstacleInstance, x: number, y: number, z: number): boolean {
  if (!o.collidable || o.kind === 'bushes') return false;
  const obb = resolveOBB(o);
  if (obb) {
    if (obstacleDistanceXY(o, x, y) > 1e-6) return false;
    const z0 = o.zRange?.[0] ?? o.z - 0.15;
    const z1 = o.zRange?.[1] ?? o.z + (o.kind === 'logs' ? 0.55 * (o.scale || 1) : 1.4);
    return z >= z0 && z <= z1;
  }
  const dx = x - o.x;
  const dy = y - o.y;
  const rEff = o.kind === 'trees' ? Math.max(o.radius, 0.22 * (o.scale || 1)) : o.radius;
  if (dx * dx + dy * dy > rEff * rEff) return false;
  const z0 = o.zRange?.[0] ?? o.z - 0.15;
  const z1 = o.zRange?.[1] ?? o.z + (o.heightM ?? (o.kind === 'trees' ? 6.5 * (o.scale || 1) : 1.3 * (o.scale || 1)));
  return z >= z0 && z <= z1;
}

interface RawSweepRes {
  fraction: number;
  normalX: number;
  normalY: number;
  penetrationM: number;
  initialOverlap: boolean;
  escaping: boolean;
}

export function sweepSegmentCircle(
  x0: number,
  y0: number,
  dx: number,
  dy: number,
  cx: number,
  cy: number,
  combinedRadius: number
): RawSweepRes | null {
  const fx = x0 - cx;
  const fy = y0 - cy;
  const rSq = combinedRadius * combinedRadius;
  const c = fx * fx + fy * fy - rSq;

  if (c <= 1e-12) {
    const dist0 = Math.hypot(fx, fy);
    const pen = Math.max(0, combinedRadius - dist0);
    let nx = 1;
    let ny = 0;
    if (dist0 > 1e-9) {
      nx = fx / dist0;
      ny = fy / dist0;
    } else {
      const segLen = Math.hypot(dx, dy);
      if (segLen > 1e-9) {
        nx = -dx / segLen;
        ny = -dy / segLen;
      }
    }
    const escaping = dx * nx + dy * ny > 1e-6;
    return { fraction: 0, normalX: nx, normalY: ny, penetrationM: pen, initialOverlap: true, escaping };
  }

  const a = dx * dx + dy * dy;
  if (a <= 1e-18) return null;
  const b = 2 * (fx * dx + fy * dy);
  if (b >= 0) return null; // Moving strictly away from center
  const disc = b * b - 4 * a * c;
  if (disc < 0) return null;
  const t = (-b - Math.sqrt(disc)) / (2 * a);
  if (t < 0 || t > 1) return null;
  const hx = fx + t * dx;
  const hy = fy + t * dy;
  const hLen = Math.hypot(hx, hy) || 1;
  return {
    fraction: t,
    normalX: hx / hLen,
    normalY: hy / hLen,
    penetrationM: 0,
    initialOverlap: false,
    escaping: false,
  };
}

function sweepAxisSlab(
  x0: number,
  y0: number,
  dx: number,
  dy: number,
  minX: number,
  maxX: number,
  minY: number,
  maxY: number
): { t: number; nx: number; ny: number } | null {
  let tMin = 0;
  let tMax = 1;
  let nx = 0;
  let ny = 0;

  if (Math.abs(dx) < 1e-12) {
    if (x0 < minX || x0 > maxX) return null;
  } else {
    const inv = 1 / dx;
    let t1 = (minX - x0) * inv;
    let t2 = (maxX - x0) * inv;
    let s = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      s = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      nx = s;
      ny = 0;
    }
    tMax = Math.min(tMax, t2);
    if (tMin > tMax) return null;
  }

  if (Math.abs(dy) < 1e-12) {
    if (y0 < minY || y0 > maxY) return null;
  } else {
    const inv = 1 / dy;
    let t1 = (minY - y0) * inv;
    let t2 = (maxY - y0) * inv;
    let s = -1;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
      s = 1;
    }
    if (t1 > tMin) {
      tMin = t1;
      nx = 0;
      ny = s;
    }
    tMax = Math.min(tMax, t2);
    if (tMin > tMax) return null;
  }

  if (tMin < 0 || tMin > 1) return null;
  return { t: tMin, nx, ny };
}

/**
 * Exact continuous Minkowski-rounded OBB sweep for a circle of radius `pad` along segment (x0,y0)->(x0+dx,y0+dy).
 */
export function sweepSegmentOBB(
  x0: number,
  y0: number,
  dx: number,
  dy: number,
  cx: number,
  cy: number,
  hx: number,
  hy: number,
  yaw: number,
  pad: number
): RawSweepRes | null {
  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);
  const rx = x0 - cx;
  const ry = y0 - cy;
  const lx0 = cosY * rx + sinY * ry;
  const ly0 = -sinY * rx + cosY * ry;
  const ldx = cosY * dx + sinY * dy;
  const ldy = -sinY * dx + cosY * dy;

  // Check initial overlap against Minkowski rounded rectangle [-hx, hx] x [-hy, hy] + pad
  const qx = clamp(lx0, -hx, hx);
  const qy = clamp(ly0, -hy, hy);
  const vx = lx0 - qx;
  const vy = ly0 - qy;
  const distSq = vx * vx + vy * vy;
  if (distSq <= pad * pad + 1e-12) {
    let lnx = 0;
    let lny = 0;
    let pen = 0;
    if (distSq > 1e-12) {
      const d = Math.sqrt(distSq);
      lnx = vx / d;
      lny = vy / d;
      pen = Math.max(0, pad - d);
    } else {
      const dl = lx0 + hx;
      const dr = hx - lx0;
      const db = ly0 + hy;
      const dt = hy - ly0;
      const m = Math.min(dl, dr, db, dt);
      if (m === dl) lnx = -1;
      else if (m === dr) lnx = 1;
      else if (m === db) lny = -1;
      else lny = 1;
      pen = pad + m;
    }
    const nx = cosY * lnx - sinY * lny;
    const ny = sinY * lnx + cosY * lny;
    const escaping = dx * nx + dy * ny > 1e-6;
    return { fraction: 0, normalX: nx, normalY: ny, penetrationM: pen, initialOverlap: true, escaping };
  }

  let bestT = Infinity;
  let bestLnx = 0;
  let bestLny = 0;

  // Two axis-aligned slabs covering the flat faces of the Minkowski sum
  const slabX = sweepAxisSlab(lx0, ly0, ldx, ldy, -hx - pad, hx + pad, -hy, hy);
  if (slabX && slabX.t < bestT) {
    bestT = slabX.t;
    bestLnx = slabX.nx;
    bestLny = slabX.ny;
  }
  const slabY = sweepAxisSlab(lx0, ly0, ldx, ldy, -hx, hx, -hy - pad, hy + pad);
  if (slabY && slabY.t < bestT) {
    bestT = slabY.t;
    bestLnx = slabY.nx;
    bestLny = slabY.ny;
  }

  // Four corner caps of radius `pad`
  if (pad > 1e-6) {
    for (const sx of [-hx, hx]) {
      for (const sy of [-hy, hy]) {
        const cap = sweepSegmentCircle(lx0, ly0, ldx, ldy, sx, sy, pad);
        if (cap && cap.fraction < bestT) {
          bestT = cap.fraction;
          bestLnx = cap.normalX;
          bestLny = cap.normalY;
        }
      }
    }
  }

  if (bestT <= 1) {
    const nx = cosY * bestLnx - sinY * bestLny;
    const ny = sinY * bestLnx + cosY * bestLny;
    return {
      fraction: bestT,
      normalX: nx,
      normalY: ny,
      penetrationM: 0,
      initialOverlap: false,
      escaping: false,
    };
  }
  return null;
}

const GRID_CELL_SIZE = 16;

interface ObstacleSpatialGrid {
  sourceLength: number;
  cellSize: number;
  buckets: Map<number, number[]>;
  stamps: Uint32Array;
  stampTick: number;
}

const spatialGridCache = new WeakMap<readonly ObstacleInstance[], ObstacleSpatialGrid>();

function cellKey(cx: number, cy: number): number {
  return ((cx + 512) << 11) | (cy + 512);
}

function getObstacleSpatialGrid(obsList: readonly ObstacleInstance[]): ObstacleSpatialGrid {
  let grid = spatialGridCache.get(obsList);
  if (grid && grid.sourceLength === obsList.length) {
    return grid;
  }
  const buckets = new Map<number, number[]>();
  for (let i = 0; i < obsList.length; i++) {
    const o = obsList[i];
    if (o.stationPart || !o.collidable || o.kind === 'bushes') continue;
    const obb = resolveOBB(o);
    const broadR = obb ? Math.hypot(obb.hx, obb.hy) : o.radius;
    const minCx = Math.floor((o.x - broadR) / GRID_CELL_SIZE);
    const maxCx = Math.floor((o.x + broadR) / GRID_CELL_SIZE);
    const minCy = Math.floor((o.y - broadR) / GRID_CELL_SIZE);
    const maxCy = Math.floor((o.y + broadR) / GRID_CELL_SIZE);
    for (let cy = minCy; cy <= maxCy; cy++) {
      for (let cx = minCx; cx <= maxCx; cx++) {
        const key = cellKey(cx, cy);
        let arr = buckets.get(key);
        if (!arr) {
          arr = [];
          buckets.set(key, arr);
        }
        arr.push(i);
      }
    }
  }
  grid = {
    sourceLength: obsList.length,
    cellSize: GRID_CELL_SIZE,
    buckets,
    stamps: new Uint32Array(obsList.length),
    stampTick: 0,
  };
  spatialGridCache.set(obsList, grid);
  return grid;
}

/**
 * Unified continuous swept collision query across substation AABBs, static obstacles
 * (rocks, trees, rotated logs, thin/Miami walls, 3DGS boxes), and moving dynamic obstacles.
 */
export function sweptCollision(
  terrain: TerrainData,
  dynamicObstacles: readonly DynamicObstacle[],
  x0: number,
  y0: number,
  x1: number,
  y1: number,
  robotRadius: number,
  opts: SweptQueryOptions = {}
): SweptHit | null {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const dt = opts.dtSec ?? 0;
  const bodyHeightM = opts.bodyHeightM ?? 0.60;
  const allowEscaping = Boolean(opts.allowEscapingOverlap);

  let earliest: SweptHit | null = null;

  const consider = (res: RawSweepRes | null, meta: { kind: string; label: string; isStation: boolean; isDynamic: boolean }) => {
    if (!res) return;
    if (res.initialOverlap && res.escaping && allowEscaping) {
      return;
    }
    if (!earliest || res.fraction < earliest.fraction) {
      earliest = {
        fraction: res.fraction,
        normalX: res.normalX,
        normalY: res.normalY,
        penetrationM: res.penetrationM,
        kind: meta.kind,
        label: meta.label,
        isStation: meta.isStation,
        isDynamic: meta.isDynamic,
        initialOverlap: res.initialOverlap,
        escaping: res.escaping,
      };
    }
  };

  // 1. Station boxes (exact match with station.ts entryFraction semantics)
  if (!opts.ignoreStation && terrain.station && terrain.station.length > 0) {
    if (
      Math.min(x0, x1) <= stationX + 45 + robotRadius &&
      Math.max(x0, x1) >= stationX - 45 - robotRadius &&
      Math.min(y0, y1) <= stationY + 32 + robotRadius &&
      Math.max(y0, y1) >= stationY - 32 - robotRadius
    ) {
      for (const b of terrain.station) {
        const t = entryFraction(b, x0, y0, dx, dy, robotRadius);
        if (t <= 1) {
          const [l, s, r, n] = b.rectXY;
          const el = l - robotRadius;
          const es = s - robotRadius;
          const er = r + robotRadius;
          const en = n + robotRadius;
          let nx = 0;
          let ny = 0;
          let pen = 0;
          const initialOverlap = t === 0 && x0 >= el && x0 <= er && y0 >= es && y0 <= en;
          if (initialOverlap) {
            const dl = x0 - el;
            const dr = er - x0;
            const db = y0 - es;
            const dtEdge = en - y0;
            pen = Math.min(dl, dr, db, dtEdge);
            if (pen === dl) nx = -1;
            else if (pen === dr) nx = 1;
            else if (pen === db) ny = -1;
            else ny = 1;
          } else {
            const hx = x0 + t * dx;
            const hy = y0 + t * dy;
            const dl = Math.abs(hx - el);
            const dr = Math.abs(er - hx);
            const db = Math.abs(hy - es);
            const dtEdge = Math.abs(en - hy);
            const m = Math.min(dl, dr, db, dtEdge);
            if (m === dl) nx = -1;
            else if (m === dr) nx = 1;
            else if (m === db) ny = -1;
            else ny = 1;
          }
          const escaping = initialOverlap && dx * nx + dy * ny > 1e-6;
          consider(
            { fraction: t, normalX: nx, normalY: ny, penetrationM: pen, initialOverlap, escaping },
            { kind: 'station', label: b.stationPart, isStation: true, isDynamic: false }
          );
        }
      }
    }
  }

  // 2. Static terrain & scene obstacles (spatial hash broadphase + exact primitive sweep)
  const obsList = opts.staticObstacles ?? terrain.obstacles;
  const segMinX = Math.min(x0, x1) - robotRadius;
  const segMaxX = Math.max(x0, x1) + robotRadius;
  const segMinY = Math.min(y0, y1) - robotRadius;
  const segMaxY = Math.max(y0, y1) + robotRadius;

  if (obsList.length > 128) {
    const grid = getObstacleSpatialGrid(obsList);
    grid.stampTick = (grid.stampTick + 1) >>> 0;
    if (grid.stampTick === 0) {
      grid.stamps.fill(0);
      grid.stampTick = 1;
    }
    const tick = grid.stampTick;
    const minCx = Math.floor(segMinX / grid.cellSize);
    const maxCx = Math.floor(segMaxX / grid.cellSize);
    const minCy = Math.floor(segMinY / grid.cellSize);
    const maxCy = Math.floor(segMaxY / grid.cellSize);
    for (let cy = minCy; cy <= maxCy; cy++) {
      for (let cx = minCx; cx <= maxCx; cx++) {
        const bucket = grid.buckets.get(cellKey(cx, cy));
        if (!bucket) continue;
        for (let b = 0; b < bucket.length; b++) {
          const i = bucket[b];
          if (grid.stamps[i] === tick) continue;
          grid.stamps[i] = tick;
          const o = obsList[i];
          if (!isObstacleCollidableAt(terrain, o, o.x, o.y, bodyHeightM)) continue;

          const obb = resolveOBB(o);
          const broadR = obb ? Math.hypot(obb.hx, obb.hy) : o.radius;
          if (
            o.x + broadR < segMinX ||
            o.x - broadR > segMaxX ||
            o.y + broadR < segMinY ||
            o.y - broadR > segMaxY
          ) {
            continue;
          }

          const res = obb
            ? sweepSegmentOBB(x0, y0, dx, dy, obb.cx, obb.cy, obb.hx, obb.hy, obb.yaw, robotRadius)
            : sweepSegmentCircle(x0, y0, dx, dy, o.x, o.y, o.radius + robotRadius);
          if (res) {
            consider(res, { kind: o.parkedVehicle ? 'parked_vehicle' : o.kind, label: obstacleLabel(o), isStation: false, isDynamic: false });
          }
        }
      }
    }
  } else {
    for (let i = 0; i < obsList.length; i++) {
      const o = obsList[i];
      if (o.stationPart) continue;
      if (!isObstacleCollidableAt(terrain, o, o.x, o.y, bodyHeightM)) continue;

      const obb = resolveOBB(o);
      const broadR = obb ? Math.hypot(obb.hx, obb.hy) : o.radius;
      if (
        o.x + broadR < segMinX ||
        o.x - broadR > segMaxX ||
        o.y + broadR < segMinY ||
        o.y - broadR > segMaxY
      ) {
        continue;
      }

      const res = obb
        ? sweepSegmentOBB(x0, y0, dx, dy, obb.cx, obb.cy, obb.hx, obb.hy, obb.yaw, robotRadius)
        : sweepSegmentCircle(x0, y0, dx, dy, o.x, o.y, o.radius + robotRadius);
      if (res) {
        consider(res, { kind: o.parkedVehicle ? 'parked_vehicle' : o.kind, label: obstacleLabel(o), isStation: false, isDynamic: false });
      }
    }
  }

  // 3. Dynamic obstacles (exact continuous relative sweep over [0, dt])
  if (!opts.ignoreDynamic && dynamicObstacles.length > 0) {
    for (let i = 0; i < dynamicObstacles.length; i++) {
      const d = dynamicObstacles[i];
      if (!d.active) continue;
      const relDx = dx - d.vx * dt;
      const relDy = dy - d.vy * dt;
      const res = sweepSegmentCircle(x0, y0, relDx, relDy, d.x, d.y, d.radius + robotRadius);
      if (res) {
        consider(res, { kind: 'dynamic', label: `动态障碍(${d.id})`, isStation: false, isDynamic: true });
      }
    }
  }

  return earliest;
}
