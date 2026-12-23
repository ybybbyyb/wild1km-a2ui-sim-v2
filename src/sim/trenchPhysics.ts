import { groundIndex, groundZ, type KosmoGround } from './kosmoGround';
import { sampleTerrainHeight, sampleTerrainNormal } from './terrainLoader';
import type { RobotId, TerrainData } from './types';

export const TRENCH_PHYSICS_ENGINE_ID = 'simplified_rigid_body_3d' as const;
export const TRENCH_PHYSICS_IS_PHYSX = false as const;
export const TRENCH_PHYSICS_MODEL_NOTE =
  '200 Hz semi-implicit Euler multi-foot rigid-body gravity, tipping & 3D wall/floor contact solver (simplified dynamics, NOT NVIDIA PhysX / Isaac Sim)';

export const TrenchSurfaceClass = {
  UNKNOWN: 0,
  SOLID_GROUND: 1,
  COVER_PLATE: 2,
  OPEN_TRENCH: 3,
  TRENCH_WALL: 4,
  OBSTACLE_HIGH: 5,
} as const;

export type TrenchSurfaceClassCode =
  (typeof TrenchSurfaceClass)[keyof typeof TrenchSurfaceClass];

export function formatTrenchSurfaceClass(code: number): string {
  switch (code) {
    case TrenchSurfaceClass.SOLID_GROUND:
      return 'SOLID_GROUND';
    case TrenchSurfaceClass.COVER_PLATE:
      return 'COVER_PLATE';
    case TrenchSurfaceClass.OPEN_TRENCH:
      return 'OPEN_TRENCH';
    case TrenchSurfaceClass.TRENCH_WALL:
      return 'TRENCH_WALL';
    case TrenchSurfaceClass.OBSTACLE_HIGH:
      return 'OBSTACLE_HIGH';
    default:
      return 'UNKNOWN';
  }
}

export interface TrenchWallSegment {
  x0: number;
  y0: number;
  x1: number;
  y1: number;
  nx: number;
  ny: number;
  zBottom: number;
  zTop: number;
}

export interface TrenchOpenWindow {
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
  cellCount: number;
}

export interface TrenchScenarioSpec {
  id:
    | 'forced_open_trench'
    | 'normal_planner_edge_avoid'
    | 'cover_plate_support'
    | 'normal_ground_baseline';
  label: string;
  startPose: [number, number, number, number]; // x, y, z, yaw
  goalXY: [number, number];
  forcedDrive: { vMps: number; wRadps: number; bypassEdgeGuard: boolean } | null;
  trenchPhysicsEnabled: boolean;
}

export interface TrenchSupportManifest {
  schema: string;
  generatedAt: string;
  verificationPassed: boolean;
  candidateVisualFile: string;
  windowingApplied: boolean;
  grid: {
    rows: number;
    cols: number;
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
    stepM: number;
  };
  groundRefZ: number;
  wallCopingMedianZ: number | null;
  coverTopMedianZ: number | null;
  trenchBottomMedianZ: number | null;
  trenchDepthM: number;
  trenchBounds: {
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
    minZ: number;
    maxZ: number;
  };
  coverPlateBounds: {
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
  } | null;
  openWindows: TrenchOpenWindow[];
  wallSegments: TrenchWallSegment[];
  classCounts: Record<string, number>;
  scenarios: Record<string, TrenchScenarioSpec | null>;
}

export interface TrenchSupportPatch extends TrenchSupportManifest {
  siteGround?: KosmoGround;
  topSupportZ: Float32Array;
  bottomZ: Float32Array;
  upperDeckZ: Float32Array;
  wallTopZ: Float32Array;
  normalX: Float32Array;
  normalY: Float32Array;
  normalZ: Float32Array;
  surfaceClass: Uint8Array;
}

export interface TrenchCellQuery {
  row: number;
  col: number;
  surfaceClass: TrenchSurfaceClassCode;
  topSupportZ: number;
  bottomZ: number;
  upperDeckZ: number;
  wallTopZ: number;
  normal: [number, number, number];
}

export interface TrenchFootContact {
  name: string;
  lx: number;
  ly: number;
  wx: number;
  wy: number;
  footZ: number;
  supportZ: number;
  gapM: number;
  inContact: boolean;
  surfaceClass: TrenchSurfaceClassCode;
  inPatch: boolean;
}

export interface MultiFootEvalResult {
  feet: TrenchFootContact[];
  supportedFeetCount: number;
  staticallySupported: boolean;
  comInsideSupportHull: boolean;
  effectiveSupportZ: number;
  coverPlateFootContacts: number;
  openTrenchFootContacts: number;
  unknownFootQueries: number;
}

export interface TrenchRigidBodyState {
  x: number;
  y: number;
  z: number;
  vx: number;
  vy: number;
  vz: number;
  yaw: number;
  roll: number;
  pitch: number;
  wx: number;
  wy: number;
  simTimeSec: number;
  startZ: number;
  peakZ: number;
  minZ: number;
  minVzMps: number;
  maxPitchDeg: number;
  maxRollDeg: number;
  fellIntoTrench: boolean;
  zeroSupportDurationSec: number;
  settledInTrenchSec: number;
  firstSupportLossTimeSec: number | null;
  firstBottomContactTimeSec: number | null;
  firstWallContactTimeSec: number | null;
  bottomContactCount: number;
  wallContactCount: number;
  coverPlateFootContacts: number;
  inBottomContact: boolean;
  inWallContact: boolean;
  blockedByCurbSec: number;
  stopReason: 'none' | 'trench_fall_bottom_arrest' | 'trench_wall_blocked' | 'curb_step_blocked';
}

export interface TrenchPhysicsTelemetry {
  physicsEngine: typeof TRENCH_PHYSICS_ENGINE_ID;
  isPhysX: typeof TRENCH_PHYSICS_IS_PHYSX;
  verticalVelMps: number;
  minZ: number;
  dropDepthM: number;
  peakDropDepthM: number;
  minVzMps: number;
  rollDeg: number;
  pitchDeg: number;
  maxRollDeg: number;
  maxPitchDeg: number;
  supportedFeetCount: number;
  totalFeetCount: number;
  staticallySupported: boolean;
  fellIntoTrench: boolean;
  zeroSupportDurationSec: number;
  firstSupportLossTimeSec: number | null;
  firstBottomContactTimeSec: number | null;
  firstWallContactTimeSec: number | null;
  bottomContactCount: number;
  wallContactCount: number;
  coverPlateFootContacts: number;
  stopReason: TrenchRigidBodyState['stopReason'];
  feet: TrenchFootContact[];
}

const GRAVITY_MPS2 = 9.81;
const SUBSTEP_SEC = 0.005; // 200 Hz rigid-body solver
export const TRENCH_STEP_CLIMB_LIMIT_M = 0.20;
const FOOT_CONTACT_TOL_M = 0.035;
const SUPPORT_POLYGON_MARGIN_M = 0.03;
const BODY_MASS_KG = 15.0;
const K_FOOT_NPM = 3200.0;
const C_FOOT_NPSM = 220.0;
const ANG_AIR_DAMP = 1.6;
const STATIC_SAG_M = (BODY_MASS_KG * GRAVITY_MPS2) / (4 * K_FOOT_NPM);

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function wrapAngle(a: number): number {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

export function getRobotFootLayout(robotId: RobotId): Array<{ name: string; lx: number; ly: number }> {
  if (robotId === 'hunter_se') {
    return [
      { name: 'FL', lx: 0.28, ly: 0.22 },
      { name: 'FR', lx: 0.28, ly: -0.22 },
      { name: 'RL', lx: -0.28, ly: 0.22 },
      { name: 'RR', lx: -0.28, ly: -0.22 },
    ];
  }
  if (robotId === 'g1') {
    return [
      { name: 'LT', lx: 0.08, ly: 0.11 },
      { name: 'LH', lx: -0.08, ly: 0.11 },
      { name: 'RT', lx: 0.08, ly: -0.11 },
      { name: 'RH', lx: -0.08, ly: -0.11 },
    ];
  }
  // Exact Unitree Go2 / Go1 MJCF leg coordinates from src/sim/detailedModels.ts
  return [
    { name: 'FL', lx: 0.1934, ly: 0.142 },
    { name: 'FR', lx: 0.1934, ly: -0.142 },
    { name: 'RL', lx: -0.1934, ly: 0.142 },
    { name: 'RR', lx: -0.1934, ly: -0.142 },
  ];
}

export function getRobotRadiusForTrench(robotId: RobotId): number {
  if (robotId === 'hunter_se') return 0.34;
  if (robotId === 'g1') return 0.21;
  return 0.25;
}

export function getRobotBodyHeightForTrench(robotId: RobotId): number {
  if (robotId === 'g1') return 1.45;
  if (robotId === 'hunter_se') return 0.65;
  return 0.6;
}

export function parseTrenchSupportPatch(
  manifest: TrenchSupportManifest,
  binBuffer: ArrayBuffer
): TrenchSupportPatch {
  const { rows, cols } = manifest.grid;
  const cellCount = rows * cols;
  const expectedBytes = cellCount * 29;
  if (binBuffer.byteLength !== expectedBytes) {
    throw new Error(
      `trench support_patch.bin size mismatch: got ${binBuffer.byteLength}, expected ${expectedBytes}`
    );
  }
  return {
    ...manifest,
    topSupportZ: new Float32Array(binBuffer, 0, cellCount),
    bottomZ: new Float32Array(binBuffer, cellCount * 4, cellCount),
    upperDeckZ: new Float32Array(binBuffer, cellCount * 8, cellCount),
    wallTopZ: new Float32Array(binBuffer, cellCount * 12, cellCount),
    normalX: new Float32Array(binBuffer, cellCount * 16, cellCount),
    normalY: new Float32Array(binBuffer, cellCount * 20, cellCount),
    normalZ: new Float32Array(binBuffer, cellCount * 24, cellCount),
    surfaceClass: new Uint8Array(binBuffer, cellCount * 28, cellCount),
  };
}

export async function loadTrenchSupportPatch(
  baseUrl: string,
  opts?: { allowGeometryHold?: boolean }
): Promise<TrenchSupportPatch> {
  const [jsonRes, binRes] = await Promise.all([
    fetch(`${baseUrl}trench_candidate/support_patch.json`),
    fetch(`${baseUrl}trench_candidate/support_patch.bin`),
  ]);
  if (!jsonRes.ok || !binRes.ok) {
    throw new Error(
      `缺少 Kosmo1124 电缆沟高分辨率支撑层资产 (${baseUrl}trench_candidate/)，请先运行 node scripts/extractTrenchSupport.mjs`
    );
  }
  const [manifest, binBuf] = await Promise.all([
    jsonRes.json() as Promise<TrenchSupportManifest>,
    binRes.arrayBuffer(),
  ]);
  if (!manifest.verificationPassed && !opts?.allowGeometryHold) {
    throw new Error('电缆沟高分辨率支撑层校验未通过 (verificationPassed=false)');
  }
  return parseTrenchSupportPatch(manifest, binBuf);
}

export function queryTrenchCell(
  patch: TrenchSupportPatch,
  x: number,
  y: number
): TrenchCellQuery | null {
  const { rows, cols, minX, maxX, minY, maxY, stepM } = patch.grid;
  const half = stepM * 0.5;
  if (x < minX - half || x > maxX + half || y < minY - half || y > maxY + half) {
    return null;
  }
  const col = clamp(Math.round((x - minX) / stepM), 0, cols - 1);
  const row = clamp(Math.round((y - minY) / stepM), 0, rows - 1);
  const idx = row * cols + col;
  return {
    row,
    col,
    surfaceClass: patch.surfaceClass[idx] as TrenchSurfaceClassCode,
    topSupportZ: patch.topSupportZ[idx],
    bottomZ: patch.bottomZ[idx],
    upperDeckZ: patch.upperDeckZ[idx],
    wallTopZ: patch.wallTopZ[idx],
    normal: [patch.normalX[idx], patch.normalY[idx], patch.normalZ[idx]],
  };
}

export function sampleSupportForElevation(
  patch: TrenchSupportPatch,
  terrain: TerrainData,
  x: number,
  y: number,
  footZ: number
): {
  surfaceClass: TrenchSurfaceClassCode;
  supportZ: number;
  normal: [number, number, number];
  inPatch: boolean;
} {
  const cell = queryTrenchCell(patch, x, y);
  if (!cell) {
    if (patch.siteGround && !Number.isFinite(groundZ(patch.siteGround,x,y))) {
      return {surfaceClass: TrenchSurfaceClass.UNKNOWN, supportZ: NaN, normal:[0,0,1], inPatch:false};
    }
    return {
      surfaceClass: TrenchSurfaceClass.SOLID_GROUND,
      supportZ: sampleTerrainHeight(terrain, x, y),
      normal: sampleTerrainNormal(terrain, x, y),
      inPatch: false,
    };
  }

  const cls = cell.surfaceClass;
  if (cls === TrenchSurfaceClass.UNKNOWN) {
    return {
      surfaceClass: TrenchSurfaceClass.UNKNOWN,
      supportZ: Number.NaN,
      normal: [0, 0, 1],
      inPatch: true,
    };
  }

  if (cls === TrenchSurfaceClass.COVER_PLATE) {
    const deck = Number.isFinite(cell.upperDeckZ) ? cell.upperDeckZ : cell.topSupportZ;
    if (Number.isFinite(deck) && footZ < deck - 0.24 && Number.isFinite(cell.bottomZ)) {
      return {
        surfaceClass: TrenchSurfaceClass.OPEN_TRENCH,
        supportZ: cell.bottomZ,
        normal: [0, 0, 1],
        inPatch: true,
      };
    }
    return {
      surfaceClass: TrenchSurfaceClass.COVER_PLATE,
      supportZ: deck,
      normal: cell.normal,
      inPatch: true,
    };
  }

  if (cls === TrenchSurfaceClass.OPEN_TRENCH) {
    const floor = Number.isFinite(cell.bottomZ) ? cell.bottomZ : cell.topSupportZ;
    return {
      surfaceClass: TrenchSurfaceClass.OPEN_TRENCH,
      supportZ: floor,
      normal: cell.normal,
      inPatch: true,
    };
  }

  // SOLID_GROUND, TRENCH_WALL, OBSTACLE_HIGH: only supports vertically when foot is above or near rim
  if (Number.isFinite(cell.topSupportZ) && footZ < cell.topSupportZ - 0.24) {
    return {
      surfaceClass: cls,
      supportZ: Number.isFinite(cell.bottomZ) ? cell.bottomZ : Number.NaN,
      normal: [0, 0, 1],
      inPatch: true,
    };
  }

  return {
    surfaceClass: cls,
    supportZ: cls === TrenchSurfaceClass.SOLID_GROUND && patch.siteGround
      ? sampleTerrainHeight(terrain,x,y) : cell.topSupportZ,
    normal: cell.normal,
    inPatch: true,
  };
}

function distPointToSegXY(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number
): number {
  const dx = bx - ax;
  const dy = by - ay;
  const l2 = dx * dx + dy * dy;
  if (l2 <= 1e-12) return Math.hypot(px - ax, py - ay);
  const t = clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0, 1);
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

function isOriginInsideSupportPolygon(pts: Array<{ lx: number; ly: number }>): boolean {
  if (pts.length <= 1) return false;
  if (pts.length === 2) {
    return (
      distPointToSegXY(0, 0, pts[0].lx, pts[0].ly, pts[1].lx, pts[1].ly) <=
      SUPPORT_POLYGON_MARGIN_M
    );
  }
  // Check bounding margin + edge-halfspace tests for convex hull of 3-4 feet
  let minDistToEdge = Infinity;
  let posCount = 0;
  let negCount = 0;
  if (pts.length === 3) {
    for (let i = 0; i < 3; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % 3];
      const cross = (b.lx - a.lx) * (0 - a.ly) - (b.ly - a.ly) * (0 - a.lx);
      if (cross >= 0) posCount++;
      if (cross <= 0) negCount++;
      minDistToEdge = Math.min(minDistToEdge, distPointToSegXY(0, 0, a.lx, a.ly, b.lx, b.ly));
    }
    return posCount === 3 || negCount === 3 || minDistToEdge <= SUPPORT_POLYGON_MARGIN_M;
  }
  // 4 feet (all quadrants): check AABB contains origin within margin
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const p of pts) {
    if (p.lx < minX) minX = p.lx;
    if (p.lx > maxX) maxX = p.lx;
    if (p.ly < minY) minY = p.ly;
    if (p.ly > maxY) maxY = p.ly;
  }
  return (
    minX <= SUPPORT_POLYGON_MARGIN_M &&
    maxX >= -SUPPORT_POLYGON_MARGIN_M &&
    minY <= SUPPORT_POLYGON_MARGIN_M &&
    maxY >= -SUPPORT_POLYGON_MARGIN_M
  );
}

export function evaluateMultiFootSupport(
  patch: TrenchSupportPatch,
  terrain: TerrainData,
  robotId: RobotId,
  x: number,
  y: number,
  z: number,
  yaw: number,
  roll: number,
  pitch: number
): MultiFootEvalResult {
  const layout = getRobotFootLayout(robotId);
  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);
  const sinP = Math.sin(pitch);
  const sinR = Math.sin(roll);

  const feet: TrenchFootContact[] = [];
  const supportingPts: Array<{ lx: number; ly: number; supportZ: number }> = [];
  let coverPlateFootContacts = 0;
  let openTrenchFootContacts = 0;
  let unknownFootQueries = 0;

  for (const f of layout) {
    const wx = x + f.lx * cosY - f.ly * sinY;
    const wy = y + f.lx * sinY + f.ly * cosY;
    const footZ = z - f.lx * sinP + f.ly * sinR;
    const q = sampleSupportForElevation(patch, terrain, wx, wy, footZ);
    if (q.surfaceClass === TrenchSurfaceClass.UNKNOWN) {
      unknownFootQueries++;
    }
    const validSup = Number.isFinite(q.supportZ);
    const gapM = validSup ? footZ - q.supportZ : Number.POSITIVE_INFINITY;
    const inContact = validSup && Math.abs(gapM) <= FOOT_CONTACT_TOL_M;
    const isSupporting = validSup && gapM <= FOOT_CONTACT_TOL_M && footZ >= q.supportZ - 0.25;

    if (isSupporting) {
      supportingPts.push({ lx: f.lx, ly: f.ly, supportZ: q.supportZ });
      if (q.surfaceClass === TrenchSurfaceClass.COVER_PLATE) coverPlateFootContacts++;
      if (q.surfaceClass === TrenchSurfaceClass.OPEN_TRENCH) openTrenchFootContacts++;
    }

    feet.push({
      name: f.name,
      lx: f.lx,
      ly: f.ly,
      wx,
      wy,
      footZ,
      supportZ: q.supportZ,
      gapM,
      inContact,
      surfaceClass: q.surfaceClass,
      inPatch: q.inPatch,
    });
  }

  const supportedFeetCount = supportingPts.length;
  const comInsideSupportHull = isOriginInsideSupportPolygon(supportingPts);
  const staticallySupported = supportedFeetCount >= 2 && comInsideSupportHull;

  let effectiveSupportZ = Number.NaN;
  if (supportingPts.length > 0) {
    let sum = 0;
    for (const p of supportingPts) sum += p.supportZ;
    effectiveSupportZ = sum / supportingPts.length;
  }

  return {
    feet,
    supportedFeetCount,
    staticallySupported,
    comInsideSupportHull,
    effectiveSupportZ,
    coverPlateFootContacts,
    openTrenchFootContacts,
    unknownFootQueries,
  };
}

/**
 * High-resolution 0.05m planning hazard query used by A* and local arc controllers.
 * Explicitly distinguishes OPEN_TRENCH, UNKNOWN, OBSTACLE_HIGH, and >0.20m step discontinuities
 * from COVER_PLATE / SOLID_GROUND.
 */
export function queryTrenchPlanHazard(
  patch: TrenchSupportPatch,
  x: number,
  y: number,
  robotRadius: number,
  edgeMarginM = 0.16,
  refZ?: number
): {
  safe: boolean;
  nearEdge: boolean;
  reason: 'ok' | 'open_trench' | 'unknown_void' | 'obstacle_high' | 'step_height' | 'edge_margin';
} {
  const outerPad = robotRadius + edgeMarginM + 0.3;
  const g = patch.grid;
  if (
    x < g.minX - outerPad ||
    x > g.maxX + outerPad ||
    y < g.minY - outerPad ||
    y > g.maxY + outerPad
  ) {
    return { safe: true, nearEdge: false, reason: 'ok' };
  }

  const center = queryTrenchCell(patch, x, y);
  const baseZ =
    refZ !== undefined && Number.isFinite(refZ)
      ? refZ
      : center && Number.isFinite(center.topSupportZ)
        ? center.topSupportZ
        : Number.NaN;

  if (
    center &&
    refZ !== undefined &&
    Number.isFinite(refZ) &&
    Number.isFinite(center.topSupportZ) &&
    Math.abs(center.topSupportZ - refZ) > TRENCH_STEP_CLIMB_LIMIT_M
  ) {
    return { safe: false, nearEdge: true, reason: 'step_height' };
  }

  const checkCell = (
    c: TrenchCellQuery
  ): 'ok' | 'open_trench' | 'unknown_void' | 'obstacle_high' | 'step_height' => {
    if (c.surfaceClass === TrenchSurfaceClass.OPEN_TRENCH) return 'open_trench';
    if (c.surfaceClass === TrenchSurfaceClass.UNKNOWN) return 'unknown_void';
    if (c.surfaceClass === TrenchSurfaceClass.OBSTACLE_HIGH) return 'obstacle_high';
    if (
      Number.isFinite(baseZ) &&
      Number.isFinite(c.topSupportZ) &&
      Math.abs(c.topSupportZ - baseZ) > TRENCH_STEP_CLIMB_LIMIT_M
    ) {
      return 'step_height';
    }
    return 'ok';
  };

  const checkDisk = (
    rad: number
  ): 'ok' | 'open_trench' | 'unknown_void' | 'obstacle_high' | 'step_height' => {
    if (center) {
      const ch = checkCell(center);
      if (ch !== 'ok') return ch;
    }
    const rings = rad > 0.2 ? [rad * 0.5, rad] : [rad];
    for (const r of rings) {
      for (let k = 0; k < 8; k++) {
        const ang = (k * Math.PI) / 4;
        const c = queryTrenchCell(patch, x + Math.cos(ang) * r, y + Math.sin(ang) * r);
        if (!c) continue;
        const res = checkCell(c);
        if (res !== 'ok') return res;
      }
    }
    return 'ok';
  };

  const hardHit = checkDisk(robotRadius + edgeMarginM);
  if (hardHit !== 'ok') {
    return { safe: false, nearEdge: true, reason: hardHit };
  }

  const warnHit = checkDisk(outerPad);
  if (warnHit !== 'ok') {
    return { safe: true, nearEdge: true, reason: 'edge_margin' };
  }

  return { safe: true, nearEdge: false, reason: 'ok' };
}

export function queryTrenchStepSegmentSafe(
  patch: TrenchSupportPatch,
  x0: number,
  y0: number,
  x1: number,
  y1: number,
  robotRadius: number,
  edgeMarginM = 0.08,
  startRefZ?: number
): {
  safe: boolean;
  reason: 'ok' | 'open_trench' | 'unknown_void' | 'obstacle_high' | 'step_height';
} {
  const dist = Math.hypot(x1 - x0, y1 - y0);
  const steps = Math.max(2, Math.ceil(dist / 0.05));
  let prevZ =
    startRefZ !== undefined && Number.isFinite(startRefZ) ? startRefZ : Number.NaN;
  if (!Number.isFinite(prevZ)) {
    const sc = queryTrenchCell(patch, x0, y0);
    if (sc && Number.isFinite(sc.topSupportZ)) prevZ = sc.topSupportZ;
  }

  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const x = x0 + (x1 - x0) * t;
    const y = y0 + (y1 - y0) * t;
    const cell = queryTrenchCell(patch, x, y);
    if (!cell) {
      const field = patch.siteGround;
      if (field && !(field.clearance[groundIndex(field,x,y)] > (robotRadius+edgeMarginM)*100)) {
        return {safe:false, reason:'step_height'};
      }
      prevZ = field ? groundZ(field,x,y) : NaN;
      continue;
    }
    const hz = queryTrenchPlanHazard(patch, x, y, robotRadius, edgeMarginM, prevZ);
    if (!hz.safe) {
      return {
        safe: false,
        reason: hz.reason === 'edge_margin' ? 'step_height' : hz.reason,
      };
    }
    if (Number.isFinite(cell.topSupportZ)) {
      prevZ = cell.topSupportZ;
    }
  }
  return { safe: true, reason: 'ok' };
}

export function createTrenchRigidBodyState(
  patch: TrenchSupportPatch,
  terrain: TerrainData,
  robotId: RobotId,
  x: number,
  y: number,
  yaw: number
): TrenchRigidBodyState {
  const q = sampleSupportForElevation(patch, terrain, x, y, patch.groundRefZ + 0.5);
  const guessZ = Number.isFinite(q.supportZ) ? q.supportZ : sampleTerrainHeight(terrain, x, y);

  const layout = getRobotFootLayout(robotId);
  const cosY = Math.cos(yaw);
  const sinY = Math.sin(yaw);
  let sumZ = 0;
  let cntZ = 0;
  let fzSum = 0, fCnt = 0, rzSum = 0, rCnt = 0;
  let lzSum = 0, lCnt = 0, rtSum = 0, rtCnt = 0;

  for (const f of layout) {
    const wx = x + f.lx * cosY - f.ly * sinY;
    const wy = y + f.lx * sinY + f.ly * cosY;
    const fq = sampleSupportForElevation(patch, terrain, wx, wy, guessZ + 0.2);
    const sup = fq.supportZ;
    if (!Number.isFinite(sup) || Math.abs(sup - guessZ) > 0.22) continue;
    sumZ += sup;
    cntZ++;
    if (f.lx > 0) { fzSum += sup; fCnt++; } else { rzSum += sup; rCnt++; }
    if (f.ly > 0) { lzSum += sup; lCnt++; } else { rtSum += sup; rtCnt++; }
  }

  let initPitch = 0;
  let initRoll = 0;
  if (fCnt > 0 && rCnt > 0) {
    const lxSpan = Math.max(0.12, 2 * Math.abs(layout[0].lx));
    initPitch = clamp(Math.atan2(-(fzSum / fCnt - rzSum / rCnt), lxSpan), -0.35, 0.35);
  }
  if (lCnt > 0 && rtCnt > 0) {
    const lySpan = Math.max(0.12, 2 * Math.abs(layout[0].ly));
    initRoll = clamp(Math.atan2(lzSum / lCnt - rtSum / rtCnt, lySpan), -0.35, 0.35);
  }

  const startZ = (cntZ > 0 ? sumZ / cntZ : guessZ) - STATIC_SAG_M;
  const footEval = evaluateMultiFootSupport(
    patch,
    terrain,
    robotId,
    x,
    y,
    startZ,
    yaw,
    initRoll,
    initPitch
  );

  return {
    x,
    y,
    z: startZ,
    vx: 0,
    vy: 0,
    vz: 0,
    yaw,
    roll: initRoll,
    pitch: initPitch,
    wx: 0,
    wy: 0,
    simTimeSec: 0,
    startZ,
    peakZ: startZ,
    minZ: startZ,
    minVzMps: 0,
    maxPitchDeg: Math.abs((initPitch * 180) / Math.PI),
    maxRollDeg: Math.abs((initRoll * 180) / Math.PI),
    fellIntoTrench: false,
    zeroSupportDurationSec: 0,
    settledInTrenchSec: 0,
    firstSupportLossTimeSec: null,
    firstBottomContactTimeSec: null,
    firstWallContactTimeSec: null,
    bottomContactCount: 0,
    wallContactCount: 0,
    coverPlateFootContacts: footEval.coverPlateFootContacts,
    inBottomContact: false,
    inWallContact: false,
    blockedByCurbSec: 0,
    stopReason: 'none',
  };
}

function resolveWallSegmentsCollision(
  patch: TrenchSupportPatch,
  state: TrenchRigidBodyState,
  radius: number,
  bodyHeightM: number
): boolean {
  let hitWall = false;
  for (const seg of patch.wallSegments) {
    const insideCavity =
      state.fellIntoTrench || state.z < Math.min(patch.groundRefZ, seg.zTop) - 0.12;
    if (!insideCavity || state.z + bodyHeightM <= seg.zBottom) continue;

    const abx = seg.x1 - seg.x0;
    const aby = seg.y1 - seg.y0;
    const ab2 = abx * abx + aby * aby;
    if (ab2 <= 1e-10) continue;
    const t = clamp(((state.x - seg.x0) * abx + (state.y - seg.y0) * aby) / ab2, 0, 1);
    const cx = seg.x0 + t * abx;
    const cy = seg.y0 + t * aby;
    const dx = state.x - cx;
    const dy = state.y - cy;
    const dist = Math.hypot(dx, dy);
    if (dist >= radius) continue;

    // Only engage when robot center is on the cavity side of this wall face
    const sideDot = (state.x - cx) * seg.nx + (state.y - cy) * seg.ny;
    if (sideDot < -0.02) continue;

    hitWall = true;
    const nx = dist > 1e-5 ? dx / dist : seg.nx;
    const ny = dist > 1e-5 ? dy / dist : seg.ny;
    // Ensure push points into the cavity (aligned with seg.nx, seg.ny)
    const dirSign = nx * seg.nx + ny * seg.ny >= 0 ? 1 : -1;
    const pnx = nx * dirSign;
    const pny = ny * dirSign;
    const pen = radius - (sideDot >= 0 ? dist : -dist);
    if (pen > 0) {
      state.x += pnx * (pen + 0.002);
      state.y += pny * (pen + 0.002);
    }

    const vn = state.vx * pnx + state.vy * pny;
    if (vn < 0) {
      const vtX = state.vx - vn * pnx;
      const vtY = state.vy - vn * pny;
      const newVn = -0.15 * vn;
      const vtDamp = 0.55;
      state.vx = newVn * pnx + vtDamp * vtX;
      state.vy = newVn * pny + vtDamp * vtY;

      // Wall impact induces realistic attitude kick around body axes
      const impact = Math.min(3.5, -vn * 2.4);
      const fwdX = Math.cos(state.yaw);
      const fwdY = Math.sin(state.yaw);
      const leftX = -fwdY;
      const leftY = fwdX;
      state.wy += (fwdX * pnx + fwdY * pny) * impact;
      state.wx += (leftX * pnx + leftY * pny) * impact;
    }
  }
  return hitWall;
}

function resolveGridStepHeightCollision(
  patch: TrenchSupportPatch,
  prevX: number, prevY: number,
  state: TrenchRigidBodyState,
  radius: number
): boolean {
  const p = patch.grid;
  const outside = state.x < p.minX || state.x > p.maxX || state.y < p.minY || state.y > p.maxY;
  const site = outside ? patch.siteGround : undefined;
  if (outside && !site) return false;
  const g = site ? { ...site, stepM: 0.05 } : p;
  let hit = false;
  const rCells = Math.ceil((radius + g.stepM) / g.stepM);
  const c0 = clamp(Math.round((state.x - g.minX) / g.stepM), 0, g.cols - 1);
  const r0 = clamp(Math.round((state.y - g.minY) / g.stepM), 0, g.rows - 1);

  for (let dr = -rCells; dr <= rCells; dr++) {
    const r = r0 + dr;
    if (r < 0 || r >= g.rows) continue;
    const cy = g.minY + r * g.stepM;
    for (let dc = -rCells; dc <= rCells; dc++) {
      const c = c0 + dc;
      if (c < 0 || c >= g.cols) continue;
      const idx = r * g.cols + c;
      const cls = site ? TrenchSurfaceClass.SOLID_GROUND : patch.surfaceClass[idx];
      if (
        cls !== TrenchSurfaceClass.SOLID_GROUND &&
        cls !== TrenchSurfaceClass.COVER_PLATE &&
        cls !== TrenchSurfaceClass.TRENCH_WALL &&
        cls !== TrenchSurfaceClass.OBSTACLE_HIGH
      ) {
        continue;
      }
      const cellTopZ = site ? site.mm[idx] / 1000 : patch.topSupportZ[idx];
      const blocksAtHeight =
        (site && site.mm[idx] === -32768) || cls === TrenchSurfaceClass.OBSTACLE_HIGH ||
        (Number.isFinite(cellTopZ) && cellTopZ > state.z + TRENCH_STEP_CLIMB_LIMIT_M);
      if (!blocksAtHeight) continue;

      const cx = g.minX + c * g.stepM;
      const half = g.stepM * 0.5;
      const qx = clamp(state.x, cx - half, cx + half);
      const qy = clamp(state.y, cy - half, cy + half);
      const dx = state.x - qx;
      const dy = state.y - qy;
      const dist = Math.hypot(dx, dy);
      if (dist >= radius) continue;

      // A surface behind the feet can become higher than the body as it
      // tips off a ledge. Only resolve new horizontal intrusion, never push
      // out the entire footprint once for every previously overlapped cell.
      const oldDist = Math.hypot(
        prevX - clamp(prevX, cx - half, cx + half),
        prevY - clamp(prevY, cy - half, cy + half)
      );
      const push = Math.min(radius, oldDist) - dist;
      if (push <= 1e-10) continue;
      hit = true;
      const nx = dist > 1e-6 ? dx / dist : 0;
      const ny = dist > 1e-6 ? dy / dist : 0;
      if (dist > 1e-6) {
        state.x += nx * push;
        state.y += ny * push;
        const vn = state.vx * nx + state.vy * ny;
        if (vn < 0) {
          state.vx -= vn * nx;
          state.vy -= vn * ny;
        }
      }
    }
  }
  return hit;
}

export function stepTrenchRigidBody(
  patch: TrenchSupportPatch,
  terrain: TerrainData,
  robotId: RobotId,
  state: TrenchRigidBodyState,
  cmdV: number,
  cmdW: number,
  dtSec: number
): MultiFootEvalResult {
  const totalDt = Math.max(0, dtSec);
  const nSub = Math.max(1, Math.ceil(totalDt / SUBSTEP_SEC));
  const h = totalDt / nSub;
  const radius = getRobotRadiusForTrench(robotId);
  const bodyHeightM = getRobotBodyHeightForTrench(robotId);
  const inertiaPitch = robotId === 'hunter_se' ? 1.2 : 0.65;
  const inertiaRoll = robotId === 'hunter_se' ? 0.85 : 0.45;
  const maxTiltRad = (62 * Math.PI) / 180;

  let lastEval = evaluateMultiFootSupport(
    patch,
    terrain,
    robotId,
    state.x,
    state.y,
    state.z,
    state.yaw,
    state.roll,
    state.pitch
  );

  for (let s = 0; s < nSub; s++) {
    state.simTimeSec += h;
    lastEval = evaluateMultiFootSupport(
      patch,
      terrain,
      robotId,
      state.x,
      state.y,
      state.z,
      state.yaw,
      state.roll,
      state.pitch
    );

    const nFeet = Math.max(1, lastEval.feet.length);
    const supRatio = lastEval.supportedFeetCount / nFeet;
    if (lastEval.coverPlateFootContacts > 0) {
      state.coverPlateFootContacts += lastEval.coverPlateFootContacts;
    }

    // 1. Yaw authority and horizontal traction proportional to real ground-contacting feet
    const yawAuth = lastEval.supportedFeetCount > 0 ? 0.35 + 0.65 * supRatio : 0.1;
    state.yaw = wrapAngle(state.yaw + cmdW * yawAuth * h);

    const cmdVx = Math.cos(state.yaw) * cmdV;
    const cmdVy = Math.sin(state.yaw) * cmdV;
    if (lastEval.supportedFeetCount > 0 && !state.fellIntoTrench) {
      const tractionScale = lastEval.supportedFeetCount >= 2 ? 7.5 * supRatio : 1.8;
      const dvx = cmdVx - state.vx;
      const dvy = cmdVy - state.vy;
      const dv = Math.hypot(dvx, dvy);
      const maxDv = tractionScale * h;
      if (dv > maxDv && dv > 1e-6) {
        state.vx += (dvx / dv) * maxDv;
        state.vy += (dvy / dv) * maxDv;
      } else {
        state.vx = cmdVx;
        state.vy = cmdVy;
      }
    } else if (state.fellIntoTrench && lastEval.supportedFeetCount > 0) {
      const drag = Math.exp(-5.8 * h);
      state.vx *= drag;
      state.vy *= drag;
    } else {
      const airDrag = Math.exp(-0.25 * h);
      state.vx *= airDrag;
      state.vy *= airDrag;
      state.zeroSupportDurationSec += h;
    }

    // Detect real support loss past initial 0.04s settling window
    if (
      state.simTimeSec >= 0.04 &&
      (!lastEval.staticallySupported ||
        (Number.isFinite(lastEval.effectiveSupportZ) &&
          state.z > lastEval.effectiveSupportZ + 0.035))
    ) {
      if (state.firstSupportLossTimeSec === null) {
        state.firstSupportLossTimeSec = state.simTimeSec;
      }
    }

    // 2. Horizontal integration + 3D wallSegments & strict 0.20m step-height collision
    const prevX = state.x;
    const prevY = state.y;
    state.x += state.vx * h;
    state.y += state.vy * h;

    const wallSegHit = resolveWallSegmentsCollision(patch, state, radius, bodyHeightM);
    const gridWallHit = resolveGridStepHeightCollision(patch, prevX, prevY, state, radius);
    const wallHitNow = wallSegHit || gridWallHit;
    if (wallHitNow && (state.fellIntoTrench || state.z < patch.groundRefZ - 0.35)) {
      if (!state.inWallContact) {
        state.wallContactCount++;
        state.inWallContact = true;
      }
      if (state.firstWallContactTimeSec === null) {
        state.firstWallContactTimeSec = state.simTimeSec;
      }
    } else {
      state.inWallContact = false;
    }

    // Track un-climbable >0.20m concrete curb collision using real post-collision stall evidence
    const realSpeedXY = Math.hypot(state.x - prevX, state.y - prevY) / Math.max(1e-6, h);
    const curbHitNow = gridWallHit && !state.fellIntoTrench && state.z >= patch.groundRefZ - 0.35;
    const cmdForward = Math.abs(cmdV) > 0.05;
    if (curbHitNow && cmdForward && realSpeedXY < 0.12) {
      state.blockedByCurbSec += h;
    } else if (
      !state.fellIntoTrench &&
      state.blockedByCurbSec > 0 &&
      cmdForward &&
      realSpeedXY < 0.12 &&
      Math.hypot(state.vx, state.vy) < 0.15
    ) {
      state.blockedByCurbSec = Math.max(0, state.blockedByCurbSec - 0.25 * h);
    } else {
      state.blockedByCurbSec = 0;
    }

    // 3. Multi-foot unilateral contact forces & tipping moments (replaces ad-hoc center-snap)
    const footEvalNow = evaluateMultiFootSupport(
      patch,
      terrain,
      robotId,
      state.x,
      state.y,
      state.z,
      state.yaw,
      state.roll,
      state.pitch
    );

    let fz = -BODY_MASS_KG * GRAVITY_MPS2;
    let tauPitch = -ANG_AIR_DAMP * state.wy;
    let tauRoll = -ANG_AIR_DAMP * state.wx;
    let maxPen = 0;
    let anyBottomPen = false;
    let anyFootValidFloor = false;
    let minFootFloorZ = Number.POSITIVE_INFINITY;

    for (const f of footEvalNow.feet) {
      if (!Number.isFinite(f.supportZ)) continue;
      if (f.footZ < f.supportZ - 0.24) continue;
      anyFootValidFloor = true;
      const pen = f.supportZ - f.footZ;
      if (pen > 0) {
        const vFootZ =
          state.vz -
          f.lx * Math.cos(state.pitch) * state.wy +
          f.ly * Math.cos(state.roll) * state.wx;
        const penEff = Math.min(pen, 0.08);
        const fn = Math.max(0, K_FOOT_NPM * penEff - C_FOOT_NPSM * vFootZ);
        fz += fn;
        tauPitch += -f.lx * fn;
        tauRoll += f.ly * fn;
        if (pen > maxPen) maxPen = pen;
        if (f.supportZ < minFootFloorZ) minFootFloorZ = f.supportZ;
        if (
          f.surfaceClass === TrenchSurfaceClass.OPEN_TRENCH ||
          state.z <= patch.groundRefZ - 0.55
        ) {
          anyBottomPen = true;
        }
      }
    }

    // Fallback chassis/center floor contact ONLY when all feet lack valid floor data (e.g. UNKNOWN void cells)
    if (!anyFootValidFloor) {
      const centerNow = sampleSupportForElevation(patch, terrain, state.x, state.y, state.z);
      if (
        Number.isFinite(centerNow.supportZ) &&
        state.z >= centerNow.supportZ - 0.24 &&
        (centerNow.surfaceClass === TrenchSurfaceClass.OPEN_TRENCH ||
          state.z <= patch.groundRefZ - 0.55)
      ) {
        const penC = centerNow.supportZ - state.z;
        if (penC > 0) {
          const fnC = Math.max(
            0,
            4 * K_FOOT_NPM * Math.min(penC, 0.08) - 4 * C_FOOT_NPSM * state.vz
          );
          fz += fnC;
          if (penC > maxPen) maxPen = penC;
          minFootFloorZ = centerNow.supportZ;
          anyBottomPen = true;
        }
      }
    }

    // Semi-implicit Euler integration for vertical & attitude dynamics
    state.vz += (fz / BODY_MASS_KG) * h;
    state.wy += (tauPitch / inertiaPitch) * h;
    state.wx += (tauRoll / inertiaRoll) * h;
    state.z += state.vz * h;
    const rawPitch = state.pitch + state.wy * h;
    const rawRoll = state.roll + state.wx * h;
    state.pitch = clamp(rawPitch, -maxTiltRad, maxTiltRad);
    state.roll = clamp(rawRoll, -maxTiltRad, maxTiltRad);
    if ((rawPitch >= maxTiltRad && state.wy > 0) || (rawPitch <= -maxTiltRad && state.wy < 0)) {
      state.wy = 0;
    }
    if ((rawRoll >= maxTiltRad && state.wx > 0) || (rawRoll <= -maxTiltRad && state.wx < 0)) {
      state.wx = 0;
    }

    // Soft anti-tunneling floor projection strictly on high-speed downward impacts (>5.5cm)
    if (maxPen > 0.055 && state.vz < -0.2) {
      state.z += Math.min(0.04, maxPen - 0.045);
      state.vz *= 0.35;
      state.vx *= 0.72;
      state.vy *= 0.72;
    }

    // Detect bottom floor contact after falling into trench cavity
    const centerAfter = sampleSupportForElevation(patch, terrain, state.x, state.y, state.z);
    const centerBottomTouch =
      Number.isFinite(centerAfter.supportZ) &&
      state.z >= centerAfter.supportZ - 0.24 &&
      state.z <= centerAfter.supportZ + 0.015 &&
      (centerAfter.surfaceClass === TrenchSurfaceClass.OPEN_TRENCH ||
        state.z <= patch.groundRefZ - 0.55);

    let bottomTouchNow = false;
    if (anyBottomPen || centerBottomTouch) {
      // Anti-tunneling floor clamp anchored to the actual supporting foot floor (never teleports feet above their floor onto a higher center rib)
      const floorGuardZ = Number.isFinite(minFootFloorZ) ? minFootFloorZ : centerAfter.supportZ;
      if (
        anyBottomPen &&
        Number.isFinite(floorGuardZ) &&
        state.z < floorGuardZ - 0.04 &&
        state.vz < 0
      ) {
        state.z = floorGuardZ - 0.03;
        state.vz *= 0.2;
      }
      bottomTouchNow = true;
      state.fellIntoTrench = true;
      if (!state.inBottomContact) {
        state.bottomContactCount++;
        state.inBottomContact = true;
      }
      if (state.firstBottomContactTimeSec === null) {
        state.firstBottomContactTimeSec = state.simTimeSec;
      }
    } else if (state.z <= patch.groundRefZ - 0.55) {
      state.fellIntoTrench = true;
      state.inBottomContact = false;
    } else {
      state.inBottomContact = false;
    }

    if (state.z > state.peakZ) state.peakZ = state.z;
    if (state.z < state.minZ) state.minZ = state.z;
    if (state.vz < state.minVzMps) state.minVzMps = state.vz;
    const pDeg = Math.abs((state.pitch * 180) / Math.PI);
    const rDeg = Math.abs((state.roll * 180) / Math.PI);
    if (pDeg > state.maxPitchDeg) state.maxPitchDeg = pDeg;
    if (rDeg > state.maxRollDeg) state.maxRollDeg = rDeg;

    // 4. Explicit deterministic arrest detection (real contact + sustained low velocity evidence)
    if (
      state.fellIntoTrench &&
      (bottomTouchNow || state.inBottomContact || wallHitNow) &&
      Math.hypot(state.vx, state.vy) < 0.08 &&
      Math.abs(state.vz) < 0.12
    ) {
      state.settledInTrenchSec += h;
      if (state.settledInTrenchSec >= 0.35 && state.stopReason === 'none') {
        state.stopReason =
          state.wallContactCount > 0 && state.bottomContactCount === 0
            ? 'trench_wall_blocked'
            : 'trench_fall_bottom_arrest';
      }
    } else if (state.fellIntoTrench) {
      state.settledInTrenchSec = Math.max(0, state.settledInTrenchSec - 0.5 * h);
    } else {
      state.settledInTrenchSec = 0;
      if (state.blockedByCurbSec >= 0.50 && state.stopReason === 'none') {
        state.stopReason = 'curb_step_blocked';
      }
    }
  }

  // Final fresh foot snapshot
  return evaluateMultiFootSupport(
    patch,
    terrain,
    robotId,
    state.x,
    state.y,
    state.z,
    state.yaw,
    state.roll,
    state.pitch
  );
}

export function buildTrenchTelemetry(
  state: TrenchRigidBodyState,
  footEval: MultiFootEvalResult
): TrenchPhysicsTelemetry {
  return {
    physicsEngine: TRENCH_PHYSICS_ENGINE_ID,
    isPhysX: TRENCH_PHYSICS_IS_PHYSX,
    verticalVelMps: Number(state.vz.toFixed(3)),
    minZ: Number(state.minZ.toFixed(4)),
    dropDepthM: Number(Math.max(0, state.startZ - state.minZ).toFixed(4)),
    peakDropDepthM: Number(Math.max(0, state.peakZ - state.minZ).toFixed(4)),
    minVzMps: Number(state.minVzMps.toFixed(3)),
    rollDeg: Number(((state.roll * 180) / Math.PI).toFixed(2)),
    pitchDeg: Number(((state.pitch * 180) / Math.PI).toFixed(2)),
    maxRollDeg: Number(state.maxRollDeg.toFixed(2)),
    maxPitchDeg: Number(state.maxPitchDeg.toFixed(2)),
    supportedFeetCount: footEval.supportedFeetCount,
    totalFeetCount: footEval.feet.length,
    staticallySupported: footEval.staticallySupported,
    fellIntoTrench: state.fellIntoTrench,
    zeroSupportDurationSec: Number(state.zeroSupportDurationSec.toFixed(3)),
    firstSupportLossTimeSec:
      state.firstSupportLossTimeSec !== null
        ? Number(state.firstSupportLossTimeSec.toFixed(3))
        : null,
    firstBottomContactTimeSec:
      state.firstBottomContactTimeSec !== null
        ? Number(state.firstBottomContactTimeSec.toFixed(3))
        : null,
    firstWallContactTimeSec:
      state.firstWallContactTimeSec !== null
        ? Number(state.firstWallContactTimeSec.toFixed(3))
        : null,
    bottomContactCount: state.bottomContactCount,
    wallContactCount: state.wallContactCount,
    coverPlateFootContacts: state.coverPlateFootContacts,
    stopReason: state.stopReason,
    feet: footEval.feet,
  };
}
