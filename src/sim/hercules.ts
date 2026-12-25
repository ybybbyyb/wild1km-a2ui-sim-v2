import {estimateSurface} from './estimatedSurface';
import {buildForest} from './herculesV5';

import {indirectSurfels,refineGrid,terrainTiles} from './herculesV4';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { KTX2Loader } from 'three/examples/jsm/loaders/KTX2Loader.js';
import { RGBELoader } from 'three/examples/jsm/loaders/RGBELoader.js';
import { obstacleDistanceXY } from './collision';
import { computeSlopesFromHeightGrid } from './miami';
import type {
  HerculesIntegrityStatus,
  ObstacleInstance,
  ObstacleKind,
  TaskRoute,
  TasksPayload,
  TerrainData,
} from './types';

export const HERCULES_SCENE_ID = 'hercules_outdoor' as const;
export const HERCULES_ASSET_BASE = '/assets/hercules-outdoor/';
export const HERCULES_DETAIL_TILE_M = 2.5;
export const HERCULES_GRASS_LOD_RADIUS_M = 25.0;
export const HERCULES_SURFEL_V2_FLOATS = 16;
export const HERCULES_SURFEL_V2_BYTES = HERCULES_SURFEL_V2_FLOATS * 4; // 64 bytes/splat
export const HERCULES_SURFEL_V1_FLOATS = 8;
export const HERCULES_SURFEL_V1_BYTES = HERCULES_SURFEL_V1_FLOATS * 4; // 32 bytes/splat

export type HerculesGaussiansFormat = 'surfel_2d_aniso_v2' | 'isotropic_v1';

export interface HerculesBounds {
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
  minZ?: number;
  maxZ?: number;
}

export interface HerculesTextureMap {
  albedo?: string;
  normal?: string;
  orm?: string;
  detailAlbedo?: string;
  detailNormal?: string;
  grassCard?: string;
  envSky?: string;
  lwirPreview?: string;
}

export interface HerculesMeta {
  scene_id: string;
  capture_source: string;
  sequence_id?: string;
  duration_s?: number;
  path_length_m?: number;
  gaussians_count: number;
  gaussians_format?: HerculesGaussiansFormat;
  gaussians_stride_bytes?: number;
  collision_triangles?: number;
  collision_obstacle_count?: number;
  dynamic_tracks?: number;
  step_m?: number;
  grid_rows?: number;
  grid_cols?: number;
  bounds_m: HerculesBounds;
  textures?: HerculesTextureMap;
  lwir_available_in_hf_dataset?: boolean;
  lwir?: {
    min_temp_c?: number;
    max_temp_c?: number;
    palette?: string;
  };
}

export interface HerculesTrajSample {
  sweep_idx: number;
  t_sec: number;
  x: number;
  y: number;
  z: number;
  yaw: number;
  speed_mps: number;
  s_m: number;
  split?: 'train' | 'holdout' | 'guard' | 'test';
}

export interface HerculesDynamicActor {
  id: string;
  cls: string;
  x: number;
  y: number;
  z: number;
  yaw: number;
  l: number;
  w: number;
  h: number;
}

export interface HerculesDynamicFrame {
  t_sec: number;
  actors: HerculesDynamicActor[];
}

export interface RawHerculesObstacle {
  source_id: string;
  x: number;
  y: number;
  z: number;
  radius: number;
  height_m?: number;
  kind?: ObstacleKind;
  size_xy_m?: [number, number];
  yaw?: number;
  rect_xy_m?: [number, number, number, number];
  z_range_m?: [number, number];
}

export interface HerculesPhysicsGateReport {
  frozen_origin_enu?: [number, number, number];
  bounds_m?: HerculesBounds;
  step_m?: number;
  grid_rows?: number;
  grid_cols?: number;
  mismatch_25cm_pct?: number;
  mismatch_12_5cm_pct?: number;
  resolutions?: Record<
    string,
    { mismatch_pct?: number; mismatch_rate?: number; occupied_iou?: number }
  >;
  passed?: boolean;
}

export interface HerculesLwirKeyframe {
  t_sec: number;
  image: string;
  min_temp_c?: number;
  max_temp_c?: number;
}

export interface HerculesData {
  baseUrl: string;
  meta: HerculesMeta;
  trajectory: HerculesTrajSample[];
  dynamicFrames: HerculesDynamicFrame[];
  gaussians: Float32Array;
  gaussiansFormat: HerculesGaussiansFormat;
  gaussiansCount: number;
  physicsGate?: HerculesPhysicsGateReport;
  manifest?: Record<string, unknown>;
  lwirKeyframes: HerculesLwirKeyframe[];
}

export interface HerculesLayerOpts {
  /** [真实视觉层 (2DGS+PBR)] */
  showVisual: boolean;
  /** [TSDF 物理碰撞层] */
  showCollision: boolean;
  /** [动态智能体轨迹层] */
  showDynamic: boolean;
  /** [LWIR 热成像预览层] */
  showLwir: boolean;
}

export interface ParsedNpyBuffer {
  shape: number[];
  descr: string;
  data: Float64Array | Float32Array | Uint16Array | Uint8Array;
}

export function parseNpyBuffer(buffer: ArrayBuffer): ParsedNpyBuffer {
  const bytes = new Uint8Array(buffer);
  if (
    bytes.byteLength < 10 ||
    bytes[0] !== 0x93 ||
    bytes[1] !== 0x4e ||
    bytes[2] !== 0x55 ||
    bytes[3] !== 0x4d ||
    bytes[4] !== 0x50 ||
    bytes[5] !== 0x59
  ) {
    throw new Error('Invalid NPY header');
  }
  const major = bytes[6];
  const view = new DataView(buffer);
  const headerLen = major === 1 ? view.getUint16(8, true) : view.getUint32(8, true);
  const offset = (major === 1 ? 10 : 12) + headerLen;
  const headerText = new TextDecoder().decode(bytes.slice(major === 1 ? 10 : 12, offset));
  const descrMatch = headerText.match(/'descr':\s*'([^']+)'/);
  const shapeMatch = headerText.match(/'shape':\s*\(([^)]+)\)/);
  if (!descrMatch || !shapeMatch) {
    throw new Error(`Unable to parse NPY header: ${headerText}`);
  }
  const descr = descrMatch[1];
  const shape = shapeMatch[1]
    .split(',')
    .map((s) => s.trim())
    .filter(Boolean)
    .map((s) => Number(s));
  const total = shape.reduce((a, b) => a * b, 1);

  if (descr === '<f8') {
    const slice = offset % 8 === 0 ? buffer : buffer.slice(offset, offset + total * 8);
    return {
      shape,
      descr,
      data: offset % 8 === 0 ? new Float64Array(slice, offset, total) : new Float64Array(slice),
    };
  }
  if (descr === '<f4') {
    const slice = offset % 4 === 0 ? buffer : buffer.slice(offset, offset + total * 4);
    return {
      shape,
      descr,
      data: offset % 4 === 0 ? new Float32Array(slice, offset, total) : new Float32Array(slice),
    };
  }
  if (descr === '<u2') {
    const slice = offset % 2 === 0 ? buffer : buffer.slice(offset, offset + total * 2);
    return {
      shape,
      descr,
      data: offset % 2 === 0 ? new Uint16Array(slice, offset, total) : new Uint16Array(slice),
    };
  }
  if (descr === '|b1' || descr === '|u1') {
    return {
      shape,
      descr,
      data: new Uint8Array(buffer, offset, total),
    };
  }
  throw new Error(`Unsupported NPY dtype: ${descr}`);
}

export function sampleHerculesPose(traj: HerculesTrajSample[], timeSec: number): HerculesTrajSample {
  if (traj.length === 0) {
    return { sweep_idx: 0, t_sec: 0, x: 0, y: 0, z: 0, yaw: 0, speed_mps: 0, s_m: 0 };
  }
  const t = Math.min(traj[traj.length - 1].t_sec, Math.max(traj[0].t_sec, timeSec));
  let lo = 0;
  let hi = traj.length - 1;
  while (lo + 1 < hi) {
    const mid = (lo + hi) >> 1;
    if (traj[mid].t_sec <= t) lo = mid;
    else hi = mid;
  }
  const a = traj[lo];
  const b = traj[Math.min(traj.length - 1, lo + 1)];
  const dt = Math.max(1e-4, b.t_sec - a.t_sec);
  const w = Math.min(1, Math.max(0, (t - a.t_sec) / dt));
  let dyaw = b.yaw - a.yaw;
  while (dyaw > Math.PI) dyaw -= Math.PI * 2;
  while (dyaw < -Math.PI) dyaw += Math.PI * 2;
  return {
    sweep_idx: w < 0.5 ? a.sweep_idx : b.sweep_idx,
    t_sec: t,
    x: a.x + (b.x - a.x) * w,
    y: a.y + (b.y - a.y) * w,
    z: a.z + (b.z - a.z) * w,
    yaw: a.yaw + dyaw * w,
    speed_mps: a.speed_mps + (b.speed_mps - a.speed_mps) * w,
    s_m: a.s_m + (b.s_m - a.s_m) * w,
    split: a.split,
  };
}

const VALID_OBSTACLE_KINDS = new Set<ObstacleKind>([
  'rocks',
  'trees',
  'bushes',
  'logs',
  'tree_or_pole',
  'barrier_wall',
  'rigid_entity',
]);

/**
 * Convert HERCULES static TSDF obstacle records into ObstacleInstance proxies.
 * Preserves reversible `sourceId` and supports both cylinders and rotated OBBs (`size_xy_m + yaw`).
 */
export function buildHerculesObstacleInstances(
  rawObstacles: readonly RawHerculesObstacle[]
): ObstacleInstance[] {
  return rawObstacles.map((o) => {
    const kind: ObstacleKind =
      o.kind && VALID_OBSTACLE_KINDS.has(o.kind) ? o.kind : 'rigid_entity';
    const hasSizeXY =
      Array.isArray(o.size_xy_m) &&
      o.size_xy_m.length === 2 &&
      Number.isFinite(o.size_xy_m[0]) &&
      Number.isFinite(o.size_xy_m[1]) &&
      o.size_xy_m[0] > 0 &&
      o.size_xy_m[1] > 0;
    const hasRectXY =
      Array.isArray(o.rect_xy_m) &&
      o.rect_xy_m.length === 4 &&
      o.rect_xy_m.every((v) => Number.isFinite(v)) &&
      o.rect_xy_m[2] > o.rect_xy_m[0] &&
      o.rect_xy_m[3] > o.rect_xy_m[1];
    const hasZRange =
      Array.isArray(o.z_range_m) &&
      o.z_range_m.length === 2 &&
      Number.isFinite(o.z_range_m[0]) &&
      Number.isFinite(o.z_range_m[1]) &&
      o.z_range_m[1] > o.z_range_m[0];

    const sizeXY: [number, number] | undefined = hasSizeXY
      ? [o.size_xy_m![0], o.size_xy_m![1]]
      : undefined;
    const rectXY: [number, number, number, number] | undefined = hasRectXY
      ? [o.rect_xy_m![0], o.rect_xy_m![1], o.rect_xy_m![2], o.rect_xy_m![3]]
      : undefined;
    const effectiveRadius = sizeXY
      ? 0.5 * Math.hypot(sizeXY[0], sizeXY[1])
      : rectXY
        ? 0.5 * Math.hypot(rectXY[2] - rectXY[0], rectXY[3] - rectXY[1])
        : Math.max(0.18, o.radius);

    return {
      kind,
      x: o.x,
      y: o.y,
      z: o.z,
      radius: effectiveRadius,
      scale: 1,
      yaw: Number.isFinite(o.yaw) ? (o.yaw as number) : 0,
      collidable: kind !== 'bushes',
      sizeXY,
      rectXY,
      zRange: hasZRange
        ? [o.z_range_m![0], o.z_range_m![1]]
        : [o.z, o.z + Math.max(0.35, o.height_m ?? 1.6)],
      sourceId: o.source_id,
    };
  });
}

async function fetchOptional(url: string): Promise<Response | null> {
  try {
    const res = await fetch(url);
    return res.ok ? res : null;
  } catch {
    return null;
  }
}

function extractMismatchPct(
  gate: HerculesPhysicsGateReport | undefined,
  key: '25cm' | '12.5cm'
): number | undefined {
  if (!gate) return undefined;
  if (key === '25cm' && Number.isFinite(gate.mismatch_25cm_pct)) return gate.mismatch_25cm_pct;
  if (key === '12.5cm' && Number.isFinite(gate.mismatch_12_5cm_pct)) return gate.mismatch_12_5cm_pct;
  const entry = gate.resolutions?.[key] ?? gate.resolutions?.[key.replace('.', '_')];
  if (!entry) return undefined;
  if (Number.isFinite(entry.mismatch_pct)) return entry.mismatch_pct;
  if (Number.isFinite(entry.mismatch_rate)) return (entry.mismatch_rate as number) * 100;
  return undefined;
}

export function detectHerculesGaussiansFormat(
  byteLength: number,
  meta: Partial<HerculesMeta>
): { format: HerculesGaussiansFormat; strideBytes: number; count: number } {
  const explicitV2 =
    meta.gaussians_format === 'surfel_2d_aniso_v2' ||
    meta.gaussians_stride_bytes === HERCULES_SURFEL_V2_BYTES;
  const explicitV1 =
    meta.gaussians_format === 'isotropic_v1' ||
    meta.gaussians_stride_bytes === HERCULES_SURFEL_V1_BYTES;

  if (explicitV2) {
    if (byteLength === 0 || byteLength % HERCULES_SURFEL_V2_BYTES !== 0) {
      throw new Error(
        `HERCULES gaussians.bin (surfel_2d_aniso_v2) 字节长度非法 (${byteLength} B，必须为 64 的正整数倍)`
      );
    }
    const count = byteLength / HERCULES_SURFEL_V2_BYTES;
    if (meta.gaussians_count && meta.gaussians_count !== count) {
      throw new Error(
        `HERCULES gaussians.bin v2 数量不匹配 (实际 ${count} vs 元数据 ${meta.gaussians_count})`
      );
    }
    return { format: 'surfel_2d_aniso_v2', strideBytes: HERCULES_SURFEL_V2_BYTES, count };
  }

  if (
    !explicitV1 &&
    meta.gaussians_count &&
    byteLength === meta.gaussians_count * HERCULES_SURFEL_V2_BYTES
  ) {
    return {
      format: 'surfel_2d_aniso_v2',
      strideBytes: HERCULES_SURFEL_V2_BYTES,
      count: meta.gaussians_count,
    };
  }

  if (byteLength === 0 || byteLength % HERCULES_SURFEL_V1_BYTES !== 0) {
    throw new Error(
      `HERCULES gaussians.bin 字节长度非法 (${byteLength} B，必须为 32 或 64 的正整数倍)`
    );
  }
  const count = byteLength / HERCULES_SURFEL_V1_BYTES;
  if (meta.gaussians_count && meta.gaussians_count !== count) {
    throw new Error(
      `HERCULES gaussians.bin 数量不匹配 (实际 ${count} vs 元数据 ${meta.gaussians_count})`
    );
  }
  return { format: 'isotropic_v1', strideBytes: HERCULES_SURFEL_V1_BYTES, count };
}

export async function loadHercules(baseUrl = HERCULES_ASSET_BASE): Promise<TerrainData> {
  const base = baseUrl.endsWith('/') ? baseUrl : `${baseUrl}/`;

  // Prefer manifest.json first to avoid 404 noise in browser console; fall back to meta.json if absent.
  const manifestRes = await fetchOptional(`${base}manifest.json`);
  const manifest = manifestRes ? ((await manifestRes.json()) as Record<string, unknown>) : undefined;
  const metaRes = manifest ? null : await fetchOptional(`${base}meta.json`);
  const rawMeta = metaRes
    ? ((await metaRes.json()) as Partial<HerculesMeta>)
    : (manifest as Partial<HerculesMeta> | undefined);

  if (!rawMeta) {
    throw new Error('缺少 HERCULES 场景元数据 (manifest.json / meta.json)');
  }

  const shouldFetchLwirKf = rawMeta.lwir_available_in_hf_dataset === true;

  const [
    gaussRes,
    heightsRes,
    slopeRes,
    validRes,
    obsRes,
    glbRes,
    tasksRes,
    gateRes,
    trajRes,
    dynRes,
    lwirKfRes,
  ] = await Promise.all([
    fetch(`${base}gaussians.bin`),
    fetchOptional(`${base}heights.npy`),
    fetchOptional(`${base}slope_deg.npy`),
    fetchOptional(`${base}valid_cells.npy`),
    fetchOptional(`${base}collision_obstacles.json`),
    fetchOptional(`${base}collision_tsdf.glb`),
    fetchOptional(`${base}tasks_hercules.json`),
    fetchOptional(`${base}physics_gate_report.json`),
    fetchOptional(`${base}trajectory.json`),
    fetchOptional(`${base}dynamic_objects.json`),
    shouldFetchLwirKf ? fetchOptional(`${base}lwir_keyframes.json`) : Promise.resolve(null),
  ]);

  if (!gaussRes.ok) {
    throw new Error('缺少 HERCULES 视觉高斯资产 (gaussians.bin)');
  }

  const physicsGate = gateRes ? ((await gateRes.json()) as HerculesPhysicsGateReport) : undefined;
  const gaussBuf = await gaussRes.arrayBuffer();
  const {
    format: gaussiansFormat,
    strideBytes: gaussiansStrideBytes,
    count: actualSplatCount,
  } = detectHerculesGaussiansFormat(gaussBuf.byteLength, rawMeta);

  const gaussFloats = new Float32Array(gaussBuf);
  const checkStride = Math.max(1, Math.floor(gaussFloats.length / 8192));
  for (let i = 0; i < gaussFloats.length; i += checkStride) {
    if (!Number.isFinite(gaussFloats[i])) {
      throw new Error('HERCULES gaussians.bin 包含非有限浮点数值');
    }
  }

  const warnings: string[] = [];

  // 1. Validate collision_obstacles.json (including reversible source_id)
  let rawObstacles: RawHerculesObstacle[] = [];
  if (!obsRes) {
    warnings.push('缺少 collision_obstacles.json');
  } else {
    try {
      const parsed = (await obsRes.json()) as { obstacles?: RawHerculesObstacle[] };
      if (!Array.isArray(parsed.obstacles) || parsed.obstacles.length === 0) {
        warnings.push('collision_obstacles.json 为空或格式无效');
      } else {
        const validObs = parsed.obstacles.filter(
          (o) =>
            typeof o.source_id === 'string' &&
            o.source_id.trim().length > 0 &&
            Number.isFinite(o.x) &&
            Number.isFinite(o.y) &&
            Number.isFinite(o.z) &&
            Number.isFinite(o.radius) &&
            o.radius > 0
        );
        if (validObs.length !== parsed.obstacles.length) {
          warnings.push('collision_obstacles.json 存在缺失 source_id 或非有限障碍记录');
        } else {
          rawObstacles = validObs;
        }
      }
    } catch {
      warnings.push('collision_obstacles.json 解析失败');
    }
  }

  // 2. Validate collision_tsdf.glb magic header ('glTF' = 0x46546c67)
  if (!glbRes) {
    warnings.push('缺少 collision_tsdf.glb');
  } else {
    const glbBuf = await glbRes.arrayBuffer();
    if (glbBuf.byteLength < 12) {
      warnings.push('collision_tsdf.glb 文件为空或截断');
    } else if (new DataView(glbBuf).getUint32(0, true) !== 0x46546c67) {
      warnings.push('collision_tsdf.glb 魔数校验失败 (非合法 glTF 二进制)');
    }
  }

  // 3. Parse height / slope / valid grids
  let rows = 0;
  let cols = 0;
  let heights: Float32Array;
  let validCells: Uint8Array;
  let slopesDeg: Float32Array;

  const resolvedBounds: HerculesBounds =
    rawMeta.bounds_m ??
    physicsGate?.bounds_m ?? {
      minX: -53,
      maxX: 53,
      minY: -52,
      maxY: 52,
    };

  const minX = resolvedBounds.minX;
  const maxX = resolvedBounds.maxX;
  const minY = resolvedBounds.minY;
  const maxY = resolvedBounds.maxY;

  if (!heightsRes) {
    warnings.push('缺少 heights.npy');
    rows = 33;
    cols = 33;
    heights = new Float32Array(rows * cols);
    validCells = new Uint8Array(rows * cols).fill(1);
    slopesDeg = new Float32Array(rows * cols);
  } else {
    const hNpy = parseNpyBuffer(await heightsRes.arrayBuffer());
    if (hNpy.shape.length < 2) {
      throw new Error(`HERCULES heights.npy 维度非法: (${hNpy.shape.join('x')})`);
    }
    rows = hNpy.shape[0];
    cols = hNpy.shape[1];
    const total = rows * cols;
    heights = new Float32Array(total);
    validCells = new Uint8Array(total);

    const vNpy = validRes ? parseNpyBuffer(await validRes.arrayBuffer()) : null;
    const finiteZs: number[] = [];
    for (let i = 0; i < total; i++) {
      const z = Number(hNpy.data[i]);
      if (Number.isFinite(z)) finiteZs.push(z);
    }
    finiteZs.sort((a, b) => a - b);
    const medianZ = finiteZs.length > 0 ? finiteZs[Math.floor(finiteZs.length / 2)] : 0;

    for (let i = 0; i < total; i++) {
      const rawZ = Number(hNpy.data[i]);
      const finite = Number.isFinite(rawZ);
      heights[i] = finite ? rawZ : medianZ;
      if (vNpy && i < vNpy.data.length) {
        validCells[i] = vNpy.data[i] && finite ? 1 : 0;
      } else {
        validCells[i] = finite ? 1 : 0;
      }
    }

    const stepX = (maxX - minX) / Math.max(1, cols - 1);
    const stepY = (maxY - minY) / Math.max(1, rows - 1);

    if (slopeRes) {
      const sNpy = parseNpyBuffer(await slopeRes.arrayBuffer());
      slopesDeg = new Float32Array(total);
      for (let i = 0; i < total; i++) {
        const s = i < sNpy.data.length ? Number(sNpy.data[i]) : 0;
        slopesDeg[i] = Number.isFinite(s) ? s : 0;
      }
    } else {
      slopesDeg = computeSlopesFromHeightGrid(heights, validCells, rows, cols, stepX, stepY);
    }
  }

  const stepX = (maxX - minX) / Math.max(1, cols - 1);
  const stepY = (maxY - minY) / Math.max(1, rows - 1);
  const stepM = 0.5 * (stepX + stepY);

  let minZ = Infinity;
  let maxZ = -Infinity;
  for (let i = 0; i < heights.length; i++) {
    if (validCells[i] === 1 && Number.isFinite(heights[i])) {
      if (heights[i] < minZ) minZ = heights[i];
      if (heights[i] > maxZ) maxZ = heights[i];
    }
  }
  if (!Number.isFinite(minZ) || !Number.isFinite(maxZ)) {
    minZ = resolvedBounds.minZ ?? -2;
    maxZ = resolvedBounds.maxZ ?? 20;
  }

  // 4. Optional trajectory, dynamic actors, LWIR keyframes
  const trajectory: HerculesTrajSample[] = trajRes
    ? (((await trajRes.json()) as { trajectory?: HerculesTrajSample[] }).trajectory ?? [])
    : [];
  const dynamicFrames: HerculesDynamicFrame[] = dynRes
    ? (((await dynRes.json()) as { frames?: HerculesDynamicFrame[] }).frames ?? [])
    : [];
  const lwirKeyframes: HerculesLwirKeyframe[] = lwirKfRes
    ? (((await lwirKfRes.json()) as { keyframes?: HerculesLwirKeyframe[] }).keyframes ?? [])
    : [];

  // 5. Integrity status
  const mismatch25 = extractMismatchPct(physicsGate, '25cm');
  const mismatch125 = extractMismatchPct(physicsGate, '12.5cm');
  const herculesIntegrity: HerculesIntegrityStatus = {
    ready: warnings.length === 0,
    physicsEnabled: warnings.length === 0,
    warnings:
      warnings.length > 0
        ? [`HERCULES 碰撞/地形数据缺失或损坏（${warnings.join('；')}），已禁用物理导航模式`]
        : [],
    captureSource: rawMeta.capture_source ?? String(manifest?.capture_source ?? 'unknown'),
    mismatch25cmPct: mismatch25,
    mismatch12_5cmPct: mismatch125,
    assetHashes: (manifest?.sha256 as Record<string, string> | undefined) ?? undefined,
  };

  const obstacles: ObstacleInstance[] = herculesIntegrity.physicsEnabled
    ? buildHerculesObstacleInstances(rawObstacles)
    : [];

  let groveData: TerrainData['groveData'];
  if (rows===209 && cols===213 && gaussiansFormat==='surfel_2d_aniso_v2' && herculesIntegrity.physicsEnabled) {
    const {forest} = await import('./forestData').catch(() => {
      throw new Error('HERCULES V5 树木实例加载失败，已中止场景加载');
    });
    if (forest.trees.length !== 230 || Object.keys(forest.bindings).length !== 229 ||
        new Set(forest.trees.map(t => t.id)).size !== forest.trees.length || !forest.meadow)
      throw new Error('HERCULES V5 树木或草地数据不完整');
    groveData = forest;
    const sources=new Map(Object.entries(forest.bindings));
    for(const o of obstacles) {
      const match=sources.get(o.sourceId??'');
      if(match)o.forestId=match.resolved;
    }
    for(const t of forest.trees) {
      if(t.x<minX || t.x>maxX || t.y<minY || t.y>maxY)continue;
      obstacles.push({kind:'trees',x:t.x,y:t.y,z:t.z,radius:t.guard,scale:1,yaw:0,
        collidable:true,zRange:[t.z-.35,t.z+t.height],sourceId:t.label+'_mesh',forestId:t.id});
    }
  }
  // 6. Tasks payload (24 routes across dev / protection / confirm)
  let tasks: TasksPayload;
  if (tasksRes) {
    tasks = (await tasksRes.json()) as TasksPayload;
  } else {
    const cx = 0.5 * (minX + maxX);
    const cy = 0.5 * (minY + maxY);
    const cz = 0.5 * (minZ + maxZ);
    const fallbackRoute: TaskRoute = {
      start_idx: 0,
      goal_idx: 1,
      start_xyz: [cx - 8, cy, cz],
      goal_xyz: [cx + 8, cy, cz],
      goal_distance_m: 16,
      initial_yaw_rad: 0,
      elev_delta_m: 0,
      slope_ratio: 0,
      start_clearance_m: 2.5,
      goal_clearance_m: 2.5,
      corridor_obstacles: 0,
      obstacle_types: {},
      route_id: 'hercules_dev_00',
      split: 'dev',
      max_nav_steps: 360,
    };
    tasks = {
      schema: 'hercules-tasks/v1',
      seed: 20261222,
      usd: 'hercules_outdoor/collision_tsdf.glb',
      goal_success_radius_m: 1.5,
      splits: { dev: [fallbackRoute], protection: [], confirm: [] },
    };
  }

  const meta: HerculesMeta = {
    scene_id: rawMeta.scene_id ?? HERCULES_SCENE_ID,
    capture_source:
      rawMeta.capture_source ?? String(manifest?.capture_source ?? 'hercules_official_hf_dataset'),
    sequence_id: rawMeta.sequence_id,
    duration_s: rawMeta.duration_s,
    path_length_m: rawMeta.path_length_m,
    gaussians_count: actualSplatCount,
    gaussians_format: gaussiansFormat,
    gaussians_stride_bytes: gaussiansStrideBytes,
    collision_triangles: rawMeta.collision_triangles ?? 0,
    collision_obstacle_count: obstacles.length,
    dynamic_tracks: rawMeta.dynamic_tracks ?? dynamicFrames.length,
    step_m: rawMeta.step_m ?? stepM,
    grid_rows: rows,
    grid_cols: cols,
    bounds_m: { minX, maxX, minY, maxY, minZ, maxZ },
    textures: rawMeta.textures,
    lwir_available_in_hf_dataset: rawMeta.lwir_available_in_hf_dataset,
    lwir: rawMeta.lwir,
  };

  const hercules: HerculesData = {
    baseUrl: base,
    meta,
    trajectory,
    dynamicFrames,
    gaussians: gaussFloats,
    gaussiansFormat,
    gaussiansCount: actualSplatCount,
    physicsGate,
    manifest,
    lwirKeyframes,
  };

  const totalTasks =
    (tasks.splits.dev?.length ?? 0) +
    (tasks.splits.protection?.length ?? 0) +
    (tasks.splits.confirm?.length ?? 0);

  return {
    sceneId: HERCULES_SCENE_ID,
    isSmall3dgs: false,
    hercules,
    groveData,
    ...(groveData ? estimateSurface(heights, cols, validCells, groveData.meadow) : {}),
    herculesIntegrity,
    rows,
    cols,
    gridSize: cols,
    minX,
    maxX,
    minY,
    maxY,
    minZ,
    maxZ,
    stepX,
    stepY,
    stepM,
    heights,
    slopesDeg,
    validCells,
    obstacles,
    tasks,
    buildMeta: {
      seed: tasks.seed || 20261222,
      step_m: stepM,
      source: meta.capture_source,
      height_m: [minZ, maxZ],
      slope_deg_p50_p90_p99_max: [4, 12, 22, 34],
      vertices: actualSplatCount,
      triangles: meta.collision_triangles ?? (rows - 1) * (cols - 1) * 2,
      counts: {
        rocks: obstacles.filter((o) => o.kind === 'rocks').length,
        trees: obstacles.filter((o) => o.kind === 'trees' || o.kind === 'tree_or_pole').length,
        bushes: obstacles.filter((o) => o.kind === 'bushes').length,
        logs: obstacles.filter((o) => o.kind === 'logs').length,
      },
      safe_candidates: totalTasks,
      usd_sha256: String(
        (manifest?.sha256 as Record<string, string> | undefined)?.['collision_tsdf.glb'] ?? ''
      ),
    },
  };
}

/**
 * Loads a texture trying KTX2 first (via local `/basis/` BasisU transcoder),
 * falling back seamlessly to `.png` and `.jpg` if unavailable or unsupported.
 */
function loadPbrTextureWithFallback(
  baseUrl: string,
  preferredName: string | undefined,
  stem: string,
  isColor: boolean,
  ktx2Loader: KTX2Loader | null,
  texLoader: THREE.TextureLoader,
  maxAniso: number,
  repeatXY: [number, number],
  wrapMode: THREE.Wrapping,
  onLoaded: (tex: THREE.Texture) => void,
  allowImplicitProbe = true
): void {
  const candidates: string[] = [];
  if (preferredName) candidates.push(preferredName);
  if (allowImplicitProbe) {
    for (const ext of ['.ktx2', '.png', '.jpg']) {
      const fn = `${stem}${ext}`;
      if (!candidates.includes(fn)) candidates.push(fn);
    }
  }
  if (candidates.length === 0) return;

  const configure = (tex: THREE.Texture) => {
    tex.wrapS = wrapMode;
    tex.wrapT = wrapMode;
    if (!tex.flipY && wrapMode === THREE.ClampToEdgeWrapping) {
      // KTX2Loader uploads top-left origin textures with flipY=false; invert V so uv.y=0 maps to image bottom
      tex.repeat.set(repeatXY[0], -repeatXY[1]);
      tex.offset.set(0, 1);
    } else {
      tex.repeat.set(repeatXY[0], repeatXY[1]);
      tex.offset.set(0, 0);
    }
    tex.anisotropy = maxAniso;
    tex.colorSpace = isColor ? THREE.SRGBColorSpace : THREE.NoColorSpace;
    tex.needsUpdate = true;
    onLoaded(tex);
  };

  const tryIndex = (idx: number) => {
    if (idx >= candidates.length) return;
    const url = `${baseUrl}${candidates[idx]}`;
    if (url.toLowerCase().endsWith('.ktx2') && ktx2Loader) {
      ktx2Loader.load(
        url,
        (tex) => configure(tex),
        undefined,
        () => tryIndex(idx + 1)
      );
    } else {
      texLoader.load(
        url,
        (tex) => configure(tex),
        undefined,
        () => tryIndex(idx + 1)
      );
    }
  };

  tryIndex(0);
}

/**
 * Builds a 3-plane crossed grass tuft geometry (6 triangles total, bottom-anchored at y=0,
 * upward-biased soft normals for natural sunlight + sky bounce without quad crease artifacts).
 */
function buildCrossedGrassTuftGeometry(): THREE.BufferGeometry {
  const angles = [0, Math.PI / 3, (2 * Math.PI) / 3];
  const positions: number[] = [];
  const normals: number[] = [];
  const uvs: number[] = [];
  const indices: number[] = [];

  for (let p = 0; p < angles.length; p++) {
    const a = angles[p];
    const cx = Math.cos(a) * 0.5;
    const cz = Math.sin(a) * 0.5;
    const baseIdx = p * 4;
    // Slight curved lean at top for organic silhouette
    const leanX = -Math.sin(a) * 0.08;
    const leanZ = Math.cos(a) * 0.08;

    positions.push(
      -cx, 0, -cz,
      cx, 0, cz,
      cx + leanX, 1, cz + leanZ,
      -cx + leanX, 1, -cz + leanZ
    );
    // Soft upward-biased normals prevent harsh dark seams between crossed cards
    normals.push(
      -cx * 0.25, 0.96, -cz * 0.25,
      cx * 0.25, 0.96, cz * 0.25,
      cx * 0.2, 0.98, cz * 0.2,
      -cx * 0.2, 0.98, -cz * 0.2
    );
    uvs.push(0, 0, 1, 0, 1, 1, 0, 1);
    indices.push(baseIdx, baseIdx + 1, baseIdx + 2, baseIdx, baseIdx + 2, baseIdx + 3);
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  return geo;
}

/**
 * Procedural crisp multi-blade RGBA forest grass tuft fallback used until `grass_blade_card.{ktx2,png}` loads.
 */
function createProceduralGrassCardTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  ctx.clearRect(0, 0, size, size);
  let seed = 20261222;
  const rand = () => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    return seed / 4294967296;
  };

  // Draw 26 crisp tapered grass blades anchored along bottom edge
  for (let i = 0; i < 26; i++) {
    const x0 = size * (0.14 + 0.72 * rand());
    const bladeH = size * (0.48 + 0.46 * rand());
    const baseW = 5.5 + rand() * 5.0;
    const bend = (rand() - 0.5) * size * 0.34;
    const tipX = x0 + bend;
    const tipY = size - bladeH;
    const ctrlX = x0 + bend * 0.42;
    const ctrlY = size - bladeH * 0.58;

    const grad = ctx.createLinearGradient(x0, size, tipX, tipY);
    const gBase = Math.round(68 + rand() * 32);
    const gTip = Math.round(135 + rand() * 48);
    grad.addColorStop(0, `rgb(${Math.round(gBase * 0.58)}, ${gBase}, ${Math.round(gBase * 0.34)})`);
    grad.addColorStop(0.55, `rgb(${Math.round(gTip * 0.55)}, ${Math.round(gTip * 0.88)}, ${Math.round(gTip * 0.3)})`);
    grad.addColorStop(1, `rgb(${Math.round(gTip * 0.76)}, ${gTip}, ${Math.round(gTip * 0.42)})`);

    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.moveTo(x0 - baseW * 0.5, size);
    ctx.quadraticCurveTo(ctrlX - baseW * 0.24, ctrlY, tipX, tipY);
    ctx.quadraticCurveTo(ctrlX + baseW * 0.24, ctrlY, x0 + baseW * 0.5, size);
    ctx.closePath();
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.ClampToEdgeWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.needsUpdate = true;
  return tex;
}

interface GrassTuftRecord {
  x: number; // Three.js X (= ENU X)
  y: number; // Three.js Y (= ENU Z)
  z: number; // Three.js Z (= -ENU Y)
  yaw: number;
  width: number;
  height: number;
  tintR: number;
  tintG: number;
  tintB: number;
}

/**
 * Spatial-hashed near-field grass tuft placements over walkable valid terrain
 * (`slope_deg < 35°`, strictly outside rigid collision obstacle footprints).
 */
function buildGrassSpatialIndex(terrain: TerrainData): {
  cellSize: number;
  cells: Map<string, GrassTuftRecord[]>;
} {
  const cellSize = 4.0;
  const cells = new Map<string, GrassTuftRecord[]>();
  const collidableObs = terrain.obstacles.filter((o) => o.collidable && o.kind !== 'bushes');

  let seed = 0x517cc1b7;
  const rand = () => {
    seed = (Math.imul(seed ^ (seed >>> 15), 0x85ebca6b) + 0x9e3779b9) >>> 0;
    return seed / 4294967296;
  };

  const sampleH = (simX: number, simY: number): number => {
    const fc = Math.max(0, Math.min(terrain.cols - 1.0001, (simX - terrain.minX) / terrain.stepX));
    const fr = Math.max(0, Math.min(terrain.rows - 1.0001, (simY - terrain.minY) / terrain.stepY));
    const c0 = Math.floor(fc);
    const r0 = Math.floor(fr);
    const tx = fc - c0;
    const ty = fr - r0;
    const i00 = r0 * terrain.cols + c0;
    const h00 = terrain.heights[i00];
    const h10 = terrain.heights[i00 + 1];
    const h01 = terrain.heights[i00 + terrain.cols];
    const h11 = terrain.heights[i00 + terrain.cols + 1];
    return (h00 * (1 - tx) + h10 * tx) * (1 - ty) + (h01 * (1 - tx) + h11 * tx) * ty;
  };

  // ~0.78 m jittered spacing -> ~3,200 tufts inside a 25 m radius ring (60 FPS locked)
  const strideM = 0.78;
  for (let simY = terrain.minY + 0.5; simY <= terrain.maxY - 0.5; simY += strideM) {
    for (let simX = terrain.minX + 0.5; simX <= terrain.maxX - 0.5; simX += strideM) {
      const x = simX + (rand() - 0.5) * strideM * 0.85;
      const y = simY + (rand() - 0.5) * strideM * 0.85;
      if (x <= terrain.minX + 0.2 || x >= terrain.maxX - 0.2 || y <= terrain.minY + 0.2 || y >= terrain.maxY - 0.2) {
        continue;
      }

      const c = Math.max(0, Math.min(terrain.cols - 1, Math.round((x - terrain.minX) / terrain.stepX)));
      const r = Math.max(0, Math.min(terrain.rows - 1, Math.round((y - terrain.minY) / terrain.stepY)));
      const idx = r * terrain.cols + c;
      if (terrain.validCells && terrain.validCells[idx] !== 1) continue;
      if (terrain.slopesDeg[idx] >= 35.0) continue;

      // Natural meadow patchiness so soil/path clearings breathe naturally
      const patch = Math.sin(x * 0.24 + y * 0.17) + Math.cos(y * 0.31 - x * 0.22);
      if (patch + (rand() - 0.35) * 1.4 < -0.55) continue;

      // Exclude rigid rock & tree-trunk obstacle footprints
      let blocked = false;
      for (let oi = 0; oi < collidableObs.length; oi++) {
        const o = collidableObs[oi];
        if (Math.abs(o.x - x) > o.radius + 1.5 || Math.abs(o.y - y) > o.radius + 1.5) continue;
        if (obstacleDistanceXY(o, x, y) < 0.28) {
          blocked = true;
          break;
        }
      }
      if (blocked) continue;

      const z = sampleH(x, y);
      const threeX = x;
      const threeZ = -y;
      const gx = Math.floor(threeX / cellSize);
      const gz = Math.floor(threeZ / cellSize);
      const key = `${gx},${gz}`;
      let list = cells.get(key);
      if (!list) {
        list = [];
        cells.set(key, list);
      }

      const dryMix = rand() * 0.28;
      list.push({
        x: threeX,
        y: z - 0.03,
        z: threeZ,
        yaw: rand() * Math.PI * 2,
        width: 0.36 + rand() * 0.28,
        height: 0.22 + rand() * 0.24,
        tintR: 0.88 + dryMix * 0.35,
        tintG: 0.94 + (rand() - 0.5) * 0.14,
        tintB: 0.82 - dryMix * 0.18,
      });
    }
  }

  return { cellSize, cells };
}

/**
 * Builds an InstancedBufferGeometry oriented 3D elliptical 2D surfel mesh.
 * Supports both `surfel_2d_aniso_v2` (64 B/splat = 16 float32) and backward-compatible
 * `isotropic_v1` (32 B/splat = 8 float32).
 */
function buildAnisotropicSurfelGeometry(data: HerculesData): {
  geo: THREE.InstancedBufferGeometry;
  isAnisoV2: boolean;
} {
  const count = data.gaussiansCount;
  const isAnisoV2 = data.gaussiansFormat === 'surfel_2d_aniso_v2';

  const baseQuad = new THREE.PlaneGeometry(2, 2); // corners in [-1, 1] x [-1, 1]
  const geo = new THREE.InstancedBufferGeometry();
  geo.index = baseQuad.index;
  geo.attributes.position = baseQuad.attributes.position;
  geo.instanceCount = count;

  const centers = new Float32Array(count * 3);
  const axisUs = new Float32Array(count * 3);
  const axisVs = new Float32Array(count * 3);
  const colorOpacities = new Float32Array(count * 4);
  const semantics = new Float32Array(count);

  const g = data.gaussians;
  if (isAnisoV2) {
    // 16 floats per splat in ENU Z-up:
    // [px,py,pz, opacity, ux,uy,uz, sx, vx,vy,vz, sy, r,g,b, semantic_class]
    // ENU (x, y, z) -> Three.js Y-up (x, z, -y) (det = +1)
    for (let i = 0; i < count; i++) {
      const o = i * HERCULES_SURFEL_V2_FLOATS;
      const i3 = i * 3;
      const i4 = i * 4;
      centers[i3] = g[o];
      centers[i3 + 1] = g[o + 2];
      centers[i3 + 2] = -g[o + 1];

      axisUs[i3] = g[o + 4];
      axisUs[i3 + 1] = g[o + 6];
      axisUs[i3 + 2] = -g[o + 5];

      axisVs[i3] = g[o + 8];
      axisVs[i3 + 1] = g[o + 10];
      axisVs[i3 + 2] = -g[o + 9];

      colorOpacities[i4] = g[o + 12];
      colorOpacities[i4 + 1] = g[o + 13];
      colorOpacities[i4 + 2] = g[o + 14];
      colorOpacities[i4 + 3] = g[o + 3];

      semantics[i] = g[o + 15];
    }
  } else {
    // Backward-compatible isotropic v1 (8 floats: x, y, z, scale, r, g, b, opacity)
    for (let i = 0; i < count; i++) {
      const o = i * HERCULES_SURFEL_V1_FLOATS;
      const i3 = i * 3;
      const i4 = i * 4;
      const s = Math.max(0.02, g[o + 3]);
      centers[i3] = g[o];
      centers[i3 + 1] = g[o + 2];
      centers[i3 + 2] = -g[o + 1];

      axisUs[i3] = s;
      axisUs[i3 + 1] = 0;
      axisUs[i3 + 2] = 0;

      axisVs[i3] = 0;
      axisVs[i3 + 1] = s;
      axisVs[i3 + 2] = 0;

      colorOpacities[i4] = g[o + 4];
      colorOpacities[i4 + 1] = g[o + 5];
      colorOpacities[i4 + 2] = g[o + 6];
      colorOpacities[i4 + 3] = g[o + 7];

      semantics[i] = 0;
    }
  }

  geo.setAttribute('aCenter', new THREE.InstancedBufferAttribute(centers, 3));
  geo.setAttribute('aAxisU', new THREE.InstancedBufferAttribute(axisUs, 3));
  geo.setAttribute('aAxisV', new THREE.InstancedBufferAttribute(axisVs, 3));
  geo.setAttribute('aColorOpacity', new THREE.InstancedBufferAttribute(colorOpacities, 4));
  geo.setAttribute('aSemantic', new THREE.InstancedBufferAttribute(semantics, 1));
  // Large bounding sphere covering scene ROI (mesh uses frustumCulled=false)
  geo.boundingSphere = new THREE.Sphere(new THREE.Vector3(0, 4, 0), 220);

  return { geo, isAnisoV2 };
}

/**
 * Three.js photorealistic outdoor rendering layer strictly scoped to `hercules_outdoor`:
 * - ACESFilmicToneMapping + PMREMGenerator loading `env_sky_2k.hdr` for outdoor sky IBL
 * - Macro 1:1 PBR terrain (`terrain_albedo`, `terrain_normal`, `terrain_orm`) blended with truly
 *   seamless 2.5m × 2.5m micro detail (`terrain_detail_albedo`, `terrain_detail_normal`) +
 *   view-space normal perturbation `(viewMatrix * vec4(worldPerturb, 0.0)).xyz` + Contact AO + FogExp2
 * - Near-field 25m LOD ring `InstancedMesh` crossed wind-swaying grass cards (`grass_blade_card`)
 * - Anisotropic 2D surfel instanced-quad renderer (`surfel_2d_aniso_v2`, fallback `isotropic_v1`)
 * - Static TSDF collision mesh (`collision_tsdf.glb`) + Go2 body-band proxy overlay
 * - Dynamic agent trajectory & bounding-box layer + LWIR thermal preview shader
 */
export function herculesLayer(
  root: THREE.Group,
  terrain: TerrainData,
  data: HerculesData,
  renderer: THREE.WebGLRenderer,
  scene: THREE.Scene,
  sun: THREE.DirectionalLight,
  hemi: THREE.HemisphereLight,
  camera?: THREE.Camera
) {
  const group = new THREE.Group();
  root.add(group);
  let disposed = false;

  // Save caller scene/renderer settings so legacy scenes remain 100% untouched on dispose()
  const prevEnvironment = scene.environment;
  const prevBackground = scene.background;
  const prevBgBlur = scene.backgroundBlurriness;
  const prevFog = scene.fog;
  const prevToneMapping = renderer.toneMapping;
  const prevExposure = renderer.toneMappingExposure;
  const prevSunIntensity = sun.intensity;
  const prevHemiIntensity = hemi.intensity;

  const disposableGeos: THREE.BufferGeometry[] = [];
  const disposableMats: THREE.Material[] = [];
  const disposableTexs: THREE.Texture[] = [];
  let skyEnvRT: THREE.WebGLRenderTarget | null = null;

  // Photorealistic outdoor ACESFilmic + PMREM sky IBL setup
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.08;

  const pmrem = new THREE.PMREMGenerator(renderer);
  pmrem.compileEquirectangularShader();

  const daylightFogColor = new THREE.Color(0xc5d8e8);
  const lwirFogColor = new THREE.Color(0x090b18);
  const daylightBgColor = new THREE.Color(0xb8d0e4);
  const lwirBgColor = new THREE.Color(0x070814);

  let lastLwirState = false;

  const applyAtmosphere = (lwirActive: boolean) => {
    if (disposed) return;
    if (lwirActive) {
      scene.background = lwirBgColor;
      scene.backgroundBlurriness = 0;
      scene.fog = new THREE.FogExp2(lwirFogColor.getHex(), 0.0055);
      sun.intensity = 1.15;
      hemi.intensity = 0.45;
      renderer.toneMappingExposure = 1.0;
    } else {
      scene.background = skyEnvRT ? skyEnvRT.texture : daylightBgColor;
      scene.backgroundBlurriness = skyEnvRT ? 0.04 : 0;
      scene.environment = skyEnvRT ? skyEnvRT.texture : prevEnvironment;
      scene.fog = new THREE.FogExp2(daylightFogColor.getHex(), 0.0038);
      sun.intensity = 2.45;
      hemi.intensity = 0.85;
      renderer.toneMappingExposure = 1.08;
    }
  };
  applyAtmosphere(false);

  // Async load env_sky_2k.hdr via RGBELoader + PMREMGenerator
  const envSkyFile = data.meta.textures?.envSky ?? 'env_sky_2k.hdr';
  new RGBELoader().load(
    `${data.baseUrl}${envSkyFile}`,
    (hdrTex) => {
      if (disposed) {
        hdrTex.dispose();
        return;
      }
      hdrTex.mapping = THREE.EquirectangularReflectionMapping;
      skyEnvRT = pmrem.fromEquirectangular(hdrTex);
      hdrTex.dispose();
      applyAtmosphere(lastLwirState);
    },
    undefined,
    () => {
      // Fallback smoothly to default PMREM environment if HDR is absent
    }
  );

  // KTX2Loader (BasisU transcoder in /basis/) + TextureLoader fallback
  let ktx2Loader: KTX2Loader | null = null;
  try {
    ktx2Loader = new KTX2Loader();
    ktx2Loader.setTranscoderPath('/basis/');
    ktx2Loader.detectSupport(renderer);
  } catch {
    ktx2Loader = null;
  }
  const texLoader = new THREE.TextureLoader();
  const maxAniso = Math.min(8, renderer.capabilities.getMaxAnisotropy());

  // =========================================================================
  // LAYER 1: [真实视觉层 (2DGS+PBR)]
  // =========================================================================
  const visualGroup = new THREE.Group();
  group.add(visualGroup);

  const widthX = Math.max(1, terrain.maxX - terrain.minX);
  const depthY = Math.max(1, terrain.maxY - terrain.minY);
  const centerX = 0.5 * (terrain.minX + terrain.maxX);
  const centerY = 0.5 * (terrain.minY + terrain.maxY);

  // 1a. PBR Terrain Mesh with 2.5m × 2.5m Seamless Micro Albedo + View-Space Normal Fix + Contact AO
  // Smoothly diffuse invalid-cell heights for the visual mesh ONLY (never mutating physics terrain.heights/validCells)
  // so small LiDAR-occluded pockets never create artificial cliff/backface holes in low close-up views.
  const v4 = data.gaussiansFormat === 'surfel_2d_aniso_v2' && !!camera;
  const visualHeights = new Float32Array(terrain.heights);
  if (!v4 && terrain.validCells) {
    const filled = new Uint8Array(terrain.validCells);
    const nextHeights = new Float32Array(visualHeights);
    const nextFilled = new Uint8Array(filled);
    for (let pass = 0; pass < 16; pass++) {
      let anyUpdated = false;
      for (let r = 0; r < terrain.rows; r++) {
        for (let c = 0; c < terrain.cols; c++) {
          const idx = r * terrain.cols + c;
          if (filled[idx] === 1) continue;
          let sum = 0;
          let cnt = 0;
          if (c > 0 && filled[idx - 1] === 1) { sum += visualHeights[idx - 1]; cnt++; }
          if (c + 1 < terrain.cols && filled[idx + 1] === 1) { sum += visualHeights[idx + 1]; cnt++; }
          if (r > 0 && filled[idx - terrain.cols] === 1) { sum += visualHeights[idx - terrain.cols]; cnt++; }
          if (r + 1 < terrain.rows && filled[idx + terrain.cols] === 1) { sum += visualHeights[idx + terrain.cols]; cnt++; }
          if (cnt > 0) {
            nextHeights[idx] = sum / cnt;
            nextFilled[idx] = 1;
            anyUpdated = true;
          }
        }
      }
      if (!anyUpdated) break;
      visualHeights.set(nextHeights);
      filled.set(nextFilled);
    }
  }

  let pbrTerrainGeo: THREE.BufferGeometry = new THREE.PlaneGeometry(widthX, depthY, terrain.cols - 1, terrain.rows - 1);
  pbrTerrainGeo.rotateX(-Math.PI / 2);
  const pPos = pbrTerrainGeo.attributes.position;
  const contactAoArr = new Float32Array(pPos.count);
  const slopeArr = new Float32Array(pPos.count);

  for (let r = 0; r < terrain.rows; r++) {
    const simR = terrain.rows - 1 - r;
    for (let c = 0; c < terrain.cols; c++) {
      const vIdx = r * terrain.cols + c;
      const srcIdx = simR * terrain.cols + c;
      const z = visualHeights[srcIdx];
      pPos.setY(vIdx, z);
      const slope = terrain.slopesDeg[srcIdx] ?? 0;
      slopeArr[vIdx] = slope;

      const zL = visualHeights[simR * terrain.cols + Math.max(0, c - 1)];
      const zR = visualHeights[simR * terrain.cols + Math.min(terrain.cols - 1, c + 1)];
      const zD = visualHeights[Math.max(0, simR - 1) * terrain.cols + c];
      const zU = visualHeights[Math.min(terrain.rows - 1, simR + 1) * terrain.cols + c];
      const avgNeighbor = 0.25 * (zL + zR + zD + zU);
      const concavity = Math.max(0, avgNeighbor - z);
      const slopeDark = Math.min(0.28, (slope / 45) * 0.22);
      contactAoArr[vIdx] = Math.max(0.45, Math.min(1.0, 1.0 - concavity * 1.1 - slopeDark));
    }
  }
  pPos.needsUpdate = true;
  pbrTerrainGeo.setAttribute('aContactAo', new THREE.BufferAttribute(contactAoArr, 1));
  pbrTerrainGeo.setAttribute('aSlopeDeg', new THREE.BufferAttribute(slopeArr, 1));
  if(v4) pbrTerrainGeo=refineGrid(terrain,pbrTerrainGeo as THREE.PlaneGeometry);
  pbrTerrainGeo.computeVertexNormals();
  if (pbrTerrainGeo.attributes.uv) {
    pbrTerrainGeo.setAttribute('uv2', pbrTerrainGeo.attributes.uv.clone());
  }
  disposableGeos.push(pbrTerrainGeo);

  const pbrUniforms = {
    uLwirMix: { value: 0.0 },
    uDetailStrength: { value: 0.65 },
    uDetailTileScale: { value: 1.0 / HERCULES_DETAIL_TILE_M }, // exact 2.5m x 2.5m world tiling
    uContactAoStrength: { value: 0.68 },
    uMinZ: { value: terrain.minZ },
    uSpanZ: { value: Math.max(0.5, terrain.maxZ - terrain.minZ) },
    uDetailAlbedoMap: { value: null as THREE.Texture | null },
    uHasDetailAlbedoMap: { value: 0.0 },
    uDetailAlbedoFlipY: { value: 0.0 },
    uDetailNormalMap: { value: null as THREE.Texture | null },
    uHasDetailNormalMap: { value: 0.0 },
    uDetailNormalFlipY: { value: 0.0 },
  };

  const pbrTerrainMat = new THREE.MeshStandardMaterial({
    color: 0xd8dfd5,
    roughness: 0.92,
    metalness: 0.0,
    normalScale: new THREE.Vector2(0.95, 0.95),
    aoMapIntensity: 0.85,
    envMapIntensity: 0.42,
    side: THREE.DoubleSide,
  });

  pbrTerrainMat.onBeforeCompile = (shader) => {
    shader.uniforms.uLwirMix = pbrUniforms.uLwirMix;
    shader.uniforms.uDetailStrength = pbrUniforms.uDetailStrength;
    shader.uniforms.uDetailTileScale = pbrUniforms.uDetailTileScale;
    shader.uniforms.uContactAoStrength = pbrUniforms.uContactAoStrength;
    shader.uniforms.uMinZ = pbrUniforms.uMinZ;
    shader.uniforms.uSpanZ = pbrUniforms.uSpanZ;
    shader.uniforms.uDetailAlbedoMap = pbrUniforms.uDetailAlbedoMap;
    shader.uniforms.uHasDetailAlbedoMap = pbrUniforms.uHasDetailAlbedoMap;
    shader.uniforms.uDetailAlbedoFlipY = pbrUniforms.uDetailAlbedoFlipY;
    shader.uniforms.uDetailNormalMap = pbrUniforms.uDetailNormalMap;
    shader.uniforms.uHasDetailNormalMap = pbrUniforms.uHasDetailNormalMap;
    shader.uniforms.uDetailNormalFlipY = pbrUniforms.uDetailNormalFlipY;

    shader.vertexShader = shader.vertexShader
      .replace(
        '#include <common>',
        `#include <common>
        attribute float aContactAo;
        attribute float aSlopeDeg;
        varying vec3 vWorldPosHerc;
        varying vec3 vWorldNormHerc;
        varying float vContactAoHerc;
        varying float vSlopeDegHerc;`
      )
      .replace(
        '#include <worldpos_vertex>',
        `#include <worldpos_vertex>
        vec4 wpHerc = modelMatrix * vec4(transformed, 1.0);
        vWorldPosHerc = wpHerc.xyz;
        vWorldNormHerc = normalize(mat3(modelMatrix) * objectNormal);
        vContactAoHerc = aContactAo;
        vSlopeDegHerc = aSlopeDeg;`
      );

    shader.fragmentShader = shader.fragmentShader
      .replace(
        '#include <common>',
        `#include <common>
        uniform float uLwirMix;
        uniform float uDetailStrength;
        uniform float uDetailTileScale;
        uniform float uContactAoStrength;
        uniform float uMinZ;
        uniform float uSpanZ;
        uniform sampler2D uDetailAlbedoMap;
        uniform float uHasDetailAlbedoMap;
        uniform float uDetailAlbedoFlipY;
        uniform sampler2D uDetailNormalMap;
        uniform float uHasDetailNormalMap;
        uniform float uDetailNormalFlipY;
        varying vec3 vWorldPosHerc;
        varying vec3 vWorldNormHerc;
        varying float vContactAoHerc;
        varying float vSlopeDegHerc;

        vec3 herculesIronbow(float t) {
          t = clamp(t, 0.0, 1.0);
          vec3 c0 = vec3(0.03, 0.02, 0.14);
          vec3 c1 = vec3(0.36, 0.04, 0.48);
          vec3 c2 = vec3(0.84, 0.24, 0.18);
          vec3 c3 = vec3(0.99, 0.72, 0.14);
          vec3 c4 = vec3(1.00, 0.99, 0.92);
          if (t < 0.25) return mix(c0, c1, t / 0.25);
          if (t < 0.55) return mix(c1, c2, (t - 0.25) / 0.30);
          if (t < 0.82) return mix(c2, c3, (t - 0.55) / 0.27);
          return mix(c3, c4, (t - 0.82) / 0.18);
        }

        float hercHash(vec2 p) {
          return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
        }

        float hercNoise(vec2 p) {
          vec2 i = floor(p);
          vec2 f = fract(p);
          f = f * f * (3.0 - 2.0 * f);
          float a = hercHash(i);
          float b = hercHash(i + vec2(1.0, 0.0));
          float c = hercHash(i + vec2(0.0, 1.0));
          float d = hercHash(i + vec2(1.0, 1.0));
          return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
        }

        vec3 hercTriplanarBlend(vec3 wn) {
          vec3 b = pow(abs(wn), vec3(4.0));
          return b / max(0.0001, b.x + b.y + b.z);
        }

        // Seamless 2.5m x 2.5m triplanar micro albedo
        vec3 hercSampleDetailAlbedo(vec3 wp, vec3 wn, float tileScale) {
          vec3 blend = hercTriplanarBlend(wn);
          float ySign = uDetailAlbedoFlipY > 0.5 ? -1.0 : 1.0;
          vec3 cX = texture2D(uDetailAlbedoMap, vec2(wp.z, wp.y * ySign) * tileScale).rgb;
          vec3 cY = texture2D(uDetailAlbedoMap, vec2(wp.x, -wp.z * ySign) * tileScale).rgb;
          vec3 cZ = texture2D(uDetailAlbedoMap, vec2(wp.x, wp.y * ySign) * tileScale).rgb;
          return cX * blend.x + cY * blend.y + cZ * blend.z;
        }

        // World-space micro-detail normal perturbation at exact 2.5m x 2.5m tile period
        vec3 hercTriplanarWorldPerturb(vec3 wp, vec3 wn, float tileScale) {
          vec3 blend = hercTriplanarBlend(wn);
          float ySign = uDetailNormalFlipY > 0.5 ? -1.0 : 1.0;
          vec2 uvX = vec2(wp.z, wp.y * ySign) * tileScale;
          vec2 uvY = vec2(wp.x, -wp.z * ySign) * tileScale;
          vec2 uvZ = vec2(wp.x, wp.y * ySign) * tileScale;
          vec3 worldPerturb;
          if (uHasDetailNormalMap > 0.5) {
            vec2 tX = texture2D(uDetailNormalMap, uvX).xy * 2.0 - 1.0;
            vec2 tY = texture2D(uDetailNormalMap, uvY).xy * 2.0 - 1.0;
            vec2 tZ = texture2D(uDetailNormalMap, uvZ).xy * 2.0 - 1.0;
            vec3 pX = vec3(0.0, tX.y, tX.x);
            vec3 pY = vec3(tY.x, 0.0, -tY.y);
            vec3 pZ = vec3(tZ.x, tZ.y, 0.0);
            worldPerturb = pX * blend.x + pY * blend.y + pZ * blend.z;
          } else {
            float eps = 0.04;
            vec2 gY = vec2(
              hercNoise(uvY * 6.0 + vec2(eps, 0.0)) - hercNoise(uvY * 6.0 - vec2(eps, 0.0)),
              hercNoise(uvY * 6.0 + vec2(0.0, eps)) - hercNoise(uvY * 6.0 - vec2(0.0, eps))
            );
            worldPerturb = vec3(gY.x, 0.0, -gY.y);
          }
          // Project perturbation tangent to geometric world normal
          return worldPerturb - wn * dot(worldPerturb, wn);
        }`
      )
      .replace(
        '#include <map_fragment>',
        `#include <map_fragment>
        if (uHasDetailAlbedoMap > 0.5) {
          float camDistAlb = length(cameraPosition - vWorldPosHerc);
          float detailFade = smoothstep(55.0, 5.0, camDistAlb);
          vec3 detailCol = hercSampleDetailAlbedo(vWorldPosHerc, normalize(vWorldNormHerc), uDetailTileScale);
          // Energy-preserving blend: keeps macro soil/meadow shadow variation while injecting crisp 2.5m micro texture
          vec3 detailMod = clamp(detailCol / 0.19, 0.42, 1.75);
          vec3 blendedCol = mix(diffuseColor.rgb * detailMod, mix(diffuseColor.rgb, detailCol, 0.45), 0.32);
          diffuseColor.rgb = mix(diffuseColor.rgb, blendedCol, 0.86 * detailFade);
        }`
      )
      .replace(
        '#include <normal_fragment_maps>',
        `#include <normal_fragment_maps>
        {
          float camDistHerc = length(cameraPosition - vWorldPosHerc);
          float detailStrength = smoothstep(38.0, 3.0, camDistHerc) * uDetailStrength;
          vec3 worldPerturb = hercTriplanarWorldPerturb(vWorldPosHerc, normalize(vWorldNormHerc), uDetailTileScale);
          // View-space normal correction: rotate world-space perturbation into camera view space
          normal = normalize(normal + (viewMatrix * vec4(worldPerturb, 0.0)).xyz * detailStrength);
        }`
      )
      .replace(
        '#include <aomap_fragment>',
        `#include <aomap_fragment>
        {
          float contactFactor = mix(1.0, vContactAoHerc, uContactAoStrength);
          reflectedLight.indirectDiffuse *= contactFactor;
          reflectedLight.indirectSpecular *= mix(1.0, contactFactor, 0.65);
        }`
      )
      .replace(
        '#include <dithering_fragment>',
        `if (uLwirMix > 0.001) {
          float hNorm = clamp((vWorldPosHerc.y - uMinZ) / uSpanZ, 0.0, 1.0);
          float insolation = clamp(dot(normalize(vWorldNormHerc), normalize(vec3(0.45, 0.82, 0.35))), 0.0, 1.0);
          float thermal = clamp(0.18 + 0.42 * insolation + 0.16 * (1.0 - hNorm) + 0.14 * (vSlopeDegHerc / 35.0) - 0.12 * (1.0 - vContactAoHerc), 0.04, 0.92);
          vec3 lwirCol = herculesIronbow(thermal);
          gl_FragColor.rgb = mix(gl_FragColor.rgb, lwirCol, uLwirMix);
        }
        #include <dithering_fragment>`
      );
  };
  disposableMats.push(pbrTerrainMat);

  for(const surface of v4 ? terrainTiles(pbrTerrainGeo) : [pbrTerrainGeo]) {
    if(v4) disposableGeos.push(surface);
    const pbrTerrainMesh = new THREE.Mesh(surface, pbrTerrainMat);
    pbrTerrainMesh.position.set(centerX, v4 ? 0 : -0.02, -centerY);
    pbrTerrainMesh.receiveShadow = true;
    visualGroup.add(pbrTerrainMesh);
  }

  // =========================================================================
  // 1b. Near-Field 25m LOD Ring InstancedMesh Crossed Wind-Swaying Grass Cards
  // =========================================================================
  const grassSpatial = buildGrassSpatialIndex(terrain);
  const grassTuftGeo = buildCrossedGrassTuftGeometry();
  disposableGeos.push(grassTuftGeo);

  const fallbackGrassTex = createProceduralGrassCardTexture();
  if (fallbackGrassTex) disposableTexs.push(fallbackGrassTex);

  const grassUniforms = {
    uTime: { value: 0.0 },
    uFocusXZ: { value: new THREE.Vector2(centerX, -centerY) },
    uLodInnerM: { value: HERCULES_GRASS_LOD_RADIUS_M - 4.0 },
    uLodOuterM: { value: HERCULES_GRASS_LOD_RADIUS_M },
    uMacroAlbedoMap: { value: null as THREE.Texture | null },
    uHasMacroAlbedo: { value: 0.0 },
    uMacroAlbedoFlipY: { value: 0.0 },
    uTerrainBounds: { value: new THREE.Vector4(terrain.minX, terrain.minY, widthX, depthY) },
    uLwirMix: { value: 0.0 },
  };

  const grassMat = new THREE.MeshStandardMaterial({
    map: fallbackGrassTex ?? undefined,
    color: 0xffffff,
    alphaTest: 0.45,
    roughness: 0.82,
    metalness: 0.0,
    side: THREE.DoubleSide,
    envMapIntensity: 0.45,
  });
  if (renderer.capabilities.isWebGL2) {
    grassMat.alphaToCoverage = true;
  }

  grassMat.onBeforeCompile = (shader) => {
    shader.uniforms.uTime = grassUniforms.uTime;
    shader.uniforms.uFocusXZ = grassUniforms.uFocusXZ;
    shader.uniforms.uLodInnerM = grassUniforms.uLodInnerM;
    shader.uniforms.uLodOuterM = grassUniforms.uLodOuterM;
    shader.uniforms.uMacroAlbedoMap = grassUniforms.uMacroAlbedoMap;
    shader.uniforms.uHasMacroAlbedo = grassUniforms.uHasMacroAlbedo;
    shader.uniforms.uMacroAlbedoFlipY = grassUniforms.uMacroAlbedoFlipY;
    shader.uniforms.uTerrainBounds = grassUniforms.uTerrainBounds;
    shader.uniforms.uLwirMix = grassUniforms.uLwirMix;

    shader.vertexShader = shader.vertexShader
      .replace(
        '#include <common>',
        `#include <common>
        uniform float uTime;
        uniform vec2 uFocusXZ;
        uniform float uLodInnerM;
        uniform float uLodOuterM;
        varying vec2 vGrassWorldXZ;
        varying float vGrassHeightFrac;`
      )
      .replace(
        '#include <begin_vertex>',
        `#include <begin_vertex>
        vGrassHeightFrac = clamp(uv.y, 0.0, 1.0);
        vec3 instRootWorld = (modelMatrix * instanceMatrix * vec4(0.0, 0.0, 0.0, 1.0)).xyz;
        vGrassWorldXZ = instRootWorld.xz;
        float distToFocus = length(instRootWorld.xz - uFocusXZ);
        float lodScale = 1.0 - smoothstep(uLodInnerM, uLodOuterM, distToFocus);
        transformed *= lodScale;
        float swayAmp = vGrassHeightFrac * vGrassHeightFrac * 0.16 * lodScale;
        float phase = uTime * 1.9 + instRootWorld.x * 0.62 + instRootWorld.z * 0.47;
        float gust = 0.65 + 0.35 * sin(uTime * 0.55 + instRootWorld.x * 0.14);
        transformed.x += sin(phase) * swayAmp * gust;
        transformed.z += cos(phase * 0.83) * swayAmp * 0.72 * gust;`
      );

    shader.fragmentShader = shader.fragmentShader
      .replace(
        '#include <common>',
        `#include <common>
        uniform sampler2D uMacroAlbedoMap;
        uniform float uHasMacroAlbedo;
        uniform float uMacroAlbedoFlipY;
        uniform vec4 uTerrainBounds;
        uniform float uLwirMix;
        varying vec2 vGrassWorldXZ;
        varying float vGrassHeightFrac;`
      )
      .replace(
        '#include <map_fragment>',
        `#include <map_fragment>
        // Tint blades with macro terrain albedo + subtle root Contact AO so tufts seat cleanly
        float rootAo = mix(0.62, 1.08, smoothstep(0.0, 0.78, vGrassHeightFrac));
        if (uHasMacroAlbedo > 0.5) {
          float simX = vGrassWorldXZ.x;
          float simY = -vGrassWorldXZ.y;
          vec2 macroUv = clamp(
            vec2((simX - uTerrainBounds.x) / max(1.0, uTerrainBounds.z),
                 (simY - uTerrainBounds.y) / max(1.0, uTerrainBounds.w)),
            0.0, 1.0
          );
          if (uMacroAlbedoFlipY > 0.5) macroUv.y = 1.0 - macroUv.y;
          vec3 macroCol = texture2D(uMacroAlbedoMap, macroUv).rgb;
          diffuseColor.rgb = mix(diffuseColor.rgb, diffuseColor.rgb * clamp(macroCol / 0.18, 0.55, 1.45), 0.55);
        }
        diffuseColor.rgb *= rootAo;`
      )
      .replace(
        '#include <dithering_fragment>',
        `if (uLwirMix > 0.001) {
          vec3 coolBio = mix(vec3(0.08, 0.04, 0.24), vec3(0.28, 0.06, 0.42), vGrassHeightFrac);
          gl_FragColor.rgb = mix(gl_FragColor.rgb, coolBio, uLwirMix);
        }
        #include <dithering_fragment>`
      );
  };
  disposableMats.push(grassMat);

  const MAX_GRASS_INSTANCES = 5500;
  const grassInstMesh = new THREE.InstancedMesh(grassTuftGeo, grassMat, MAX_GRASS_INSTANCES);
  grassInstMesh.count = 0;
  grassInstMesh.frustumCulled = false;
  grassInstMesh.receiveShadow = true;
  grassInstMesh.castShadow = false;
  visualGroup.add(grassInstMesh);

  // Reusable zero-GC scratch objects for 25m grass LOD ring updates
  const grassDummy = new THREE.Object3D();
  const grassColorScratch = new THREE.Color();
  let lastGrassFocusX = Infinity;
  let lastGrassFocusZ = Infinity;

  const refreshGrassRing = (focusX: number, focusZ: number) => {
    const dx = focusX - lastGrassFocusX;
    const dz = focusZ - lastGrassFocusZ;
    if (dx * dx + dz * dz < 6.25 && grassInstMesh.count > 0) return; // rebuild only on >2.5m shift
    lastGrassFocusX = focusX;
    lastGrassFocusZ = focusZ;

    const rMax = HERCULES_GRASS_LOD_RADIUS_M + 1.5;
    const rMaxSq = rMax * rMax;
    const cs = grassSpatial.cellSize;
    const cMin = Math.floor((focusX - rMax) / cs);
    const cMax = Math.floor((focusX + rMax) / cs);
    const rMin = Math.floor((focusZ - rMax) / cs);
    const rMaxIdx = Math.floor((focusZ + rMax) / cs);

    let count = 0;
    for (let gz = rMin; gz <= rMaxIdx && count < MAX_GRASS_INSTANCES; gz++) {
      for (let gx = cMin; gx <= cMax && count < MAX_GRASS_INSTANCES; gx++) {
        const bucket = grassSpatial.cells.get(`${gx},${gz}`);
        if (!bucket) continue;
        for (let i = 0; i < bucket.length && count < MAX_GRASS_INSTANCES; i++) {
          const item = bucket[i];
          const ox = item.x - focusX;
          const oz = item.z - focusZ;
          if (ox * ox + oz * oz > rMaxSq) continue;
          grassDummy.position.set(item.x, item.y, item.z);
          grassDummy.rotation.set(0, item.yaw, 0);
          grassDummy.scale.set(item.width, item.height, item.width);
          grassDummy.updateMatrix();
          grassInstMesh.setMatrixAt(count, grassDummy.matrix);
          grassColorScratch.setRGB(item.tintR, item.tintG, item.tintB);
          grassInstMesh.setColorAt(count, grassColorScratch);
          count++;
        }
      }
    }
    grassInstMesh.count = count;
    grassInstMesh.instanceMatrix.needsUpdate = true;
    if (grassInstMesh.instanceColor) {
      grassInstMesh.instanceColor.needsUpdate = true;
    }
  };
  refreshGrassRing(centerX, -centerY);

  // Load KTX2 / PNG / JPG PBR + Micro Detail + Grass Card textures asynchronously
  loadPbrTextureWithFallback(
    data.baseUrl,
    data.meta.textures?.albedo,
    'terrain_albedo',
    true,
    ktx2Loader,
    texLoader,
    maxAniso,
    [1, 1],
    THREE.ClampToEdgeWrapping,
    (tex) => {
      if (disposed) {
        tex.dispose();
        return;
      }
      disposableTexs.push(tex);
      pbrTerrainMat.map = tex;
      pbrTerrainMat.color.setHex(0xffffff);
      pbrTerrainMat.needsUpdate = true;
      grassUniforms.uMacroAlbedoMap.value = tex;
      grassUniforms.uHasMacroAlbedo.value = 1.0;
      grassUniforms.uMacroAlbedoFlipY.value = tex.flipY ? 0.0 : 1.0;
    }
  );
  loadPbrTextureWithFallback(
    data.baseUrl,
    data.meta.textures?.normal,
    'terrain_normal',
    false,
    ktx2Loader,
    texLoader,
    maxAniso,
    [1, 1],
    THREE.ClampToEdgeWrapping,
    (tex) => {
      if (disposed) {
        tex.dispose();
        return;
      }
      disposableTexs.push(tex);
      pbrTerrainMat.normalMap = tex;
      // When KTX2 flipY=false + repeat.y=-1, dFdy(vNormalMapUv) flips bitangent sign -> negate normalScale.y
      pbrTerrainMat.normalScale.set(0.95, tex.flipY ? 0.95 : -0.95);
      pbrTerrainMat.needsUpdate = true;
    }
  );
  loadPbrTextureWithFallback(
    data.baseUrl,
    data.meta.textures?.orm,
    'terrain_orm',
    false,
    ktx2Loader,
    texLoader,
    maxAniso,
    [1, 1],
    THREE.ClampToEdgeWrapping,
    (tex) => {
      if (disposed) {
        tex.dispose();
        return;
      }
      disposableTexs.push(tex);
      pbrTerrainMat.aoMap = tex;
      pbrTerrainMat.roughnessMap = tex;
      pbrTerrainMat.roughness = 1.0;
      pbrTerrainMat.metalnessMap = tex;
      pbrTerrainMat.needsUpdate = true;
    }
  );
  // Seamless 2.5m x 2.5m micro detail albedo (only fetch if declared in manifest or fallback probe allowed)
  const hasExplicitTexManifest = Boolean(data.meta.textures);
  loadPbrTextureWithFallback(
    data.baseUrl,
    data.meta.textures?.detailAlbedo,
    'terrain_detail_albedo',
    true,
    ktx2Loader,
    texLoader,
    maxAniso,
    [1, 1],
    THREE.RepeatWrapping,
    (tex) => {
      if (disposed) {
        tex.dispose();
        return;
      }
      disposableTexs.push(tex);
      pbrUniforms.uDetailAlbedoMap.value = tex;
      pbrUniforms.uHasDetailAlbedoMap.value = 1.0;
      pbrUniforms.uDetailAlbedoFlipY.value = tex.flipY ? 0.0 : 1.0;
    },
    !hasExplicitTexManifest || Boolean(data.meta.textures?.detailAlbedo)
  );
  loadPbrTextureWithFallback(
    data.baseUrl,
    data.meta.textures?.detailNormal,
    'terrain_detail_normal',
    false,
    ktx2Loader,
    texLoader,
    maxAniso,
    [1, 1],
    THREE.RepeatWrapping,
    (tex) => {
      if (disposed) {
        tex.dispose();
        return;
      }
      disposableTexs.push(tex);
      pbrUniforms.uDetailNormalMap.value = tex;
      pbrUniforms.uHasDetailNormalMap.value = 1.0;
      pbrUniforms.uDetailNormalFlipY.value = tex.flipY ? 0.0 : 1.0;
    }
  );
  loadPbrTextureWithFallback(
    data.baseUrl,
    data.meta.textures?.grassCard,
    'grass_blade_card',
    true,
    ktx2Loader,
    texLoader,
    maxAniso,
    [1, 1],
    THREE.ClampToEdgeWrapping,
    (tex) => {
      if (disposed) {
        tex.dispose();
        return;
      }
      disposableTexs.push(tex);
      grassMat.map = tex;
      grassMat.needsUpdate = true;
    },
    !hasExplicitTexManifest || Boolean(data.meta.textures?.grassCard)
  );

  // =========================================================================
  // 1c. Anisotropic 2D Surfel Instanced-Quad Renderer (surfel_2d_aniso_v2 + v1 fallback)
  // =========================================================================
  const { geo: surfelGeo, isAnisoV2 } = buildAnisotropicSurfelGeometry(data);
  disposableGeos.push(surfelGeo);

  const stream=v4?indirectSurfels(surfelGeo):undefined;
  if(stream) disposableTexs.push(stream.texture);
  const surfelUniforms = {
    uRecords: { value: stream?.texture ?? null },
    uFogColor: { value: daylightFogColor.clone() },
    uFogDensity: { value: 0.0038 },
    uLwirMix: { value: 0.0 },
    uIsAnisoV2: { value: isAnisoV2 ? 1.0 : 0.0 },
    uSunDir: { value: new THREE.Vector3(0.45, 0.82, 0.35).normalize() },
    uMinZ: { value: terrain.minZ },
    uSpanZ: { value: Math.max(0.5, terrain.maxZ - terrain.minZ) },
  };

  const surfelMat = new THREE.ShaderMaterial({
    uniforms: surfelUniforms,
    defines: stream ? { HERCULES_INDEXED: 1 } : {},
    vertexShader: `
      #ifdef HERCULES_INDEXED
      attribute float aRecord;
      uniform highp sampler2D uRecords;
      #else
      attribute vec3 aCenter;
      attribute vec3 aAxisU;
      attribute vec3 aAxisV;
      attribute vec4 aColorOpacity;
      attribute float aSemantic;
      #endif
      uniform float uIsAnisoV2;
      varying vec2 vQuadUv;
      varying vec3 vColor;
      varying float vOpacity;
      varying float vFogDepth;
      varying float vWorldY;
      varying vec3 vSurfelNormal;
      varying float vSemantic;

      void main() {
        #ifdef HERCULES_INDEXED
        int id = int(aRecord);
        ivec2 addr = ivec2((id % 512) * 4, id / 512);
        vec4 rec = texelFetch(uRecords,addr,0);
        vec3 aCenter = rec.xyz;
        float aSemantic = rec.w;
        vec3 aAxisU = texelFetch(uRecords,addr+ivec2(1,0),0).xyz;
        vec3 aAxisV = texelFetch(uRecords,addr+ivec2(2,0),0).xyz;
        vec4 aColorOpacity = texelFetch(uRecords,addr+ivec2(3,0),0);
        #endif
        vec2 corner = position.xy;
        vQuadUv = corner * 2.5;
        vColor = aColorOpacity.rgb;
        vOpacity = aColorOpacity.a;
        vSemantic = aSemantic;

        vec3 worldPos;
        if (uIsAnisoV2 > 0.5) {
          // True oriented 3D elliptical 2D surfel quad
          worldPos = aCenter + corner.x * aAxisU * 2.5 + corner.y * aAxisV * 2.5;
          vec3 n = cross(aAxisU, aAxisV);
          float nLen = length(n);
          n = nLen > 1e-6 ? (n / nLen) : vec3(0.0, 1.0, 0.0);
          vec3 viewDir = normalize(cameraPosition - aCenter);
          if (dot(n, viewDir) < 0.0) n = -n;
          #ifdef HERCULES_INDEXED
          // Thin volumetric covariance for trees. Project onto two camera tangents
          // and regress depth along them. At grazing angles a sheet retains finite area.
          if (aSemantic > 1.5 && nLen > 1e-6) {
            vec3 normalAxis = n * min(length(aAxisU),length(aAxisV)) * 0.12;
            vec3 right = normalize(cross(viewDir,abs(viewDir.y)<0.99?vec3(0.,1.,0.):vec3(1.,0.,0.)));
            vec3 up = cross(right,viewDir);
            mat3 basis = mat3(aAxisU,aAxisV,normalAxis);
            vec3 a = normalize(right*basis);
            vec3 b = up*basis;
            b = normalize(b-dot(a,b)*a);
            worldPos = aCenter + basis * (a*corner.x+b*corner.y)*2.5;
          }
          #endif
          vSurfelNormal = n;
        } else {
          // Backward-compatible isotropic v1 camera-facing quad
          vec3 camRight = vec3(viewMatrix[0][0], viewMatrix[1][0], viewMatrix[2][0]);
          vec3 camUp = vec3(viewMatrix[0][1], viewMatrix[1][1], viewMatrix[2][1]);
          float r = max(0.02, length(aAxisU));
          worldPos = aCenter + (corner.x * camRight + corner.y * camUp) * (r * 2.2);
          vSurfelNormal = normalize(cameraPosition - aCenter);
        }

        vec4 mvPos = viewMatrix * modelMatrix * vec4(worldPos, 1.0);
        vWorldY = worldPos.y;
        vFogDepth = -mvPos.z;
        gl_Position = projectionMatrix * mvPos;
      }
    `,
    fragmentShader: `
      uniform vec3 uFogColor;
      uniform float uFogDensity;
      uniform float uLwirMix;
      uniform vec3 uSunDir;
      uniform float uMinZ;
      uniform float uSpanZ;
      varying vec2 vQuadUv;
      varying vec3 vColor;
      varying float vOpacity;
      varying float vFogDepth;
      varying float vWorldY;
      varying vec3 vSurfelNormal;
      varying float vSemantic;

      vec3 ironbow(float t) {
        t = clamp(t, 0.0, 1.0);
        vec3 c0 = vec3(0.03, 0.02, 0.14);
        vec3 c1 = vec3(0.36, 0.04, 0.48);
        vec3 c2 = vec3(0.84, 0.24, 0.18);
        vec3 c3 = vec3(0.99, 0.72, 0.14);
        vec3 c4 = vec3(1.00, 0.99, 0.92);
        if (t < 0.25) return mix(c0, c1, t / 0.25);
        if (t < 0.55) return mix(c1, c2, (t - 0.25) / 0.30);
        if (t < 0.82) return mix(c2, c3, (t - 0.55) / 0.27);
        return mix(c3, c4, (t - 0.82) / 0.18);
      }

      void main() {
        float r2 = dot(vQuadUv, vQuadUv);
        if (r2 > 6.25) discard;
        float alpha = exp(-0.5 * r2) * vOpacity;
        if (vSemantic < 0.5) alpha *= smoothstep(20.0, 34.0, vFogDepth);
        if (alpha < 0.16) discard;

        // Subtle directional sun + sky hemisphere relief from exact 2D surfel normal
        vec3 n = normalize(vSurfelNormal);
        float ndl = clamp(dot(n, uSunDir), 0.0, 1.0);
        float sky = clamp(n.y * 0.5 + 0.5, 0.0, 1.0);
        float shade = mix(0.86, 1.08, 0.58 * ndl + 0.42 * sky);
        vec3 col = vColor * shade;

        if (uLwirMix > 0.001) {
          float luma = dot(vColor, vec3(0.299, 0.587, 0.114));
          float hRel = clamp((vWorldY - uMinZ) / uSpanZ, 0.0, 1.0);
          // Rocks (1) and sunlit trunks (2) hold more solar warmth than shaded canopy (3)
          float semBoost = (vSemantic > 0.5 && vSemantic < 2.5) ? 0.16 : 0.0;
          float warmth = clamp(0.16 + 0.52 * luma + 0.18 * ndl + semBoost - 0.08 * hRel, 0.05, 0.95);
          col = mix(col, ironbow(warmth), uLwirMix);
        }

        float fogFactor = 1.0 - exp(-uFogDensity * uFogDensity * vFogDepth * vFogDepth);
        col = mix(col, uFogColor, clamp(fogFactor, 0.0, 0.88));
        gl_FragColor = vec4(col, alpha);
      }
    `,
    transparent: true,
    depthWrite: true,
    depthTest: true,
    side: THREE.DoubleSide,
  });
  disposableMats.push(surfelMat);

  const surfelMesh = new THREE.Mesh(surfelGeo, surfelMat);
  surfelMesh.frustumCulled = false;
  visualGroup.add(surfelMesh);
  const grove=v4 && terrain.rows===209 && terrain.cols===213 ? buildForest(terrain,visualGroup) : undefined;

  // =========================================================================
  // LAYER 2: [TSDF 物理碰撞层]
  // =========================================================================
  const collisionGroup = new THREE.Group();
  collisionGroup.visible = false;
  group.add(collisionGroup);

  new GLTFLoader().load(
    `${data.baseUrl}collision_tsdf.glb`,
    (gltf) => {
      if (disposed) {
        gltf.scene.traverse((obj) => {
          if (obj instanceof THREE.Mesh) {
            obj.geometry.dispose();
            for (const m of [obj.material].flat()) m.dispose();
          }
        });
        return;
      }
      const glbRoot = gltf.scene;
      glbRoot.rotation.x = -Math.PI / 2;
      glbRoot.traverse((obj) => {
        if (obj instanceof THREE.Mesh) {
          if (!obj.geometry.attributes.normal) {
            obj.geometry.computeVertexNormals();
          }
          const solidMat = new THREE.MeshStandardMaterial({
            vertexColors: Boolean(obj.geometry.attributes.color),
            color: obj.geometry.attributes.color ? 0xffffff : 0x22d3ee,
            roughness: 0.82,
            metalness: 0.06,
            transparent: true,
            opacity: 0.72,
            side: THREE.DoubleSide,
          });
          const wireMat = new THREE.MeshBasicMaterial({
            color: 0x38bdf8,
            wireframe: true,
            transparent: true,
            opacity: 0.28,
          });
          disposableGeos.push(obj.geometry);
          disposableMats.push(solidMat, wireMat);
          obj.material = solidMat;
          obj.receiveShadow = true;

          const wireOverlay = new THREE.Mesh(obj.geometry, wireMat);
          wireOverlay.position.copy(obj.position);
          wireOverlay.rotation.copy(obj.rotation);
          wireOverlay.scale.copy(obj.scale);
          obj.parent?.add(wireOverlay);
        }
      });
      collisionGroup.add(glbRoot);
    },
    undefined,
    (err) => console.warn('HERCULES collision_tsdf.glb load skipped/failed:', err)
  );

  // Go2 body-band (0.15-0.45m) static obstacle proxy overlays (cylinders & rotated OBBs)
  const obsProxyGroup = new THREE.Group();
  collisionGroup.add(obsProxyGroup);
  const proxyFillMat = new THREE.MeshBasicMaterial({
    color: 0xf97316,
    transparent: true,
    opacity: 0.28,
    depthWrite: false,
  });
  const proxyEdgeMat = new THREE.LineBasicMaterial({
    color: 0xfdba74,
    transparent: true,
    opacity: 0.85,
  });
  disposableMats.push(proxyFillMat, proxyEdgeMat);

  for (const o of terrain.obstacles) {
    if (!o.collidable) continue;
    const z0 = o.zRange?.[0] ?? o.z;
    const z1 = o.zRange?.[1] ?? z0 + 1.4;
    const h = Math.max(0.35, z1 - z0);
    let geo: THREE.BufferGeometry;
    if (o.sizeXY) {
      geo = new THREE.BoxGeometry(o.sizeXY[0], h, o.sizeXY[1]);
    } else if (o.rectXY) {
      geo = new THREE.BoxGeometry(o.rectXY[2] - o.rectXY[0], h, o.rectXY[3] - o.rectXY[1]);
    } else {
      geo = new THREE.CylinderGeometry(o.radius, o.radius, h, 14);
    }
    const edgeGeo = new THREE.EdgesGeometry(geo);
    disposableGeos.push(geo, edgeGeo);

    const mesh = new THREE.Mesh(geo, proxyFillMat);
    const wire = new THREE.LineSegments(edgeGeo, proxyEdgeMat);
    mesh.position.set(o.x, z0 + h * 0.5, -o.y);
    wire.position.copy(mesh.position);
    mesh.rotation.y = o.yaw || 0;
    wire.rotation.y = o.yaw || 0;
    obsProxyGroup.add(mesh, wire);
  }

  // =========================================================================
  // LAYER 3: [动态智能体轨迹层]
  // =========================================================================
  const dynamicGroup = new THREE.Group();
  group.add(dynamicGroup);

  if (data.trajectory.length >= 2) {
    const trajPts = data.trajectory.map((p) => new THREE.Vector3(p.x, p.z + 0.14, -p.y));
    const trajGeo = new THREE.BufferGeometry().setFromPoints(trajPts);
    const trajMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, toneMapped: false });
    disposableGeos.push(trajGeo);
    disposableMats.push(trajMat);
    dynamicGroup.add(new THREE.Line(trajGeo, trajMat));
  }

  const actorTrails = new Map<string, { cls: string; pts: THREE.Vector3[] }>();
  for (const frame of data.dynamicFrames) {
    for (const a of frame.actors) {
      let rec = actorTrails.get(a.id);
      if (!rec) {
        rec = { cls: a.cls, pts: [] };
        actorTrails.set(a.id, rec);
      }
      rec.pts.push(new THREE.Vector3(a.x, a.z + 0.22, -a.y));
    }
  }
  const trailMatAnimal = new THREE.LineBasicMaterial({ color: 0xf43f5e, transparent: true, opacity: 0.78 });
  const trailMatVehicle = new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.78 });
  disposableMats.push(trailMatAnimal, trailMatVehicle);
  for (const rec of actorTrails.values()) {
    if (rec.pts.length < 2) continue;
    const g = new THREE.BufferGeometry().setFromPoints(rec.pts);
    disposableGeos.push(g);
    const isBio = /ANIMAL|PEDESTRIAN|DEER|DOG|HUMAN/i.test(rec.cls);
    dynamicGroup.add(new THREE.Line(g, isBio ? trailMatAnimal : trailMatVehicle));
  }

  const boxUnitGeo = new THREE.BoxGeometry(1, 1, 1);
  const edgeUnitGeo = new THREE.EdgesGeometry(boxUnitGeo);
  disposableGeos.push(boxUnitGeo, edgeUnitGeo);
  const matVehicle = new THREE.MeshBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.42 });
  const matAnimal = new THREE.MeshBasicMaterial({ color: 0xf43f5e, transparent: true, opacity: 0.52 });
  const matHotLwir = new THREE.MeshBasicMaterial({ color: 0xfff8b0, transparent: true, opacity: 0.85, toneMapped: false });
  const lineVehicle = new THREE.LineBasicMaterial({ color: 0xfbbf24 });
  const lineAnimal = new THREE.LineBasicMaterial({ color: 0xfb7185 });
  const lineHotLwir = new THREE.LineBasicMaterial({ color: 0xffffff, toneMapped: false });
  disposableMats.push(matVehicle, matAnimal, matHotLwir, lineVehicle, lineAnimal, lineHotLwir);

  const actorPool: Array<{ box: THREE.Mesh; wire: THREE.LineSegments }> = [];
  const ensurePool = (count: number) => {
    while (actorPool.length < count) {
      const box = new THREE.Mesh(boxUnitGeo, matVehicle);
      const wire = new THREE.LineSegments(edgeUnitGeo, lineVehicle);
      dynamicGroup.add(box, wire);
      actorPool.push({ box, wire });
    }
  };

  let lastFrameIdx = -1;

  return {
    applyAtmosphere,
    update(
      timeSec: number,
      opts: HerculesLayerOpts,
      _viewportHeightPx = 720,
      focusWorldX?: number,
      focusWorldZ?: number
    ) {
      if (disposed) return;

      if (opts.showLwir !== lastLwirState) {
        lastLwirState = opts.showLwir;
        applyAtmosphere(opts.showLwir);
        lastFrameIdx = -1;
      }

      const lwirVal = opts.showLwir ? 1.0 : 0.0;
      pbrUniforms.uLwirMix.value = lwirVal;
      grassUniforms.uLwirMix.value = lwirVal;
      grassUniforms.uTime.value = timeSec;
      surfelUniforms.uLwirMix.value = lwirVal;
      surfelUniforms.uFogColor.value.copy(opts.showLwir ? lwirFogColor : daylightFogColor);
      surfelUniforms.uFogDensity.value = opts.showLwir ? 0.0055 : 0.0038;

      if (focusWorldX !== undefined && focusWorldZ !== undefined) {
        grassUniforms.uFocusXZ.value.set(focusWorldX, focusWorldZ);
        if(!grove)refreshGrassRing(focusWorldX, focusWorldZ);
      }

      visualGroup.visible = opts.showVisual || opts.showLwir;
      if(camera && grove)grove.update(camera,timeSec,focusWorldX,focusWorldZ,opts.showLwir);
      surfelMesh.visible=!grove||opts.showLwir;
      if(camera && visualGroup.visible && surfelMesh.visible) stream?.sort(camera);
      grassInstMesh.visible = !grove && opts.showVisual && !opts.showLwir;
      collisionGroup.visible = opts.showCollision;
      dynamicGroup.visible = opts.showDynamic;

      if (opts.showDynamic && data.dynamicFrames.length > 0) {
        const tMax = data.dynamicFrames[data.dynamicFrames.length - 1].t_sec;
        const tMin = data.dynamicFrames[0].t_sec;
        const spanT = Math.max(0.1, tMax - tMin);
        const tWrapped = tMin + (timeSec % spanT);

        let lo = 0;
        let hi = data.dynamicFrames.length - 1;
        while (lo + 1 < hi) {
          const mid = (lo + hi) >> 1;
          if (data.dynamicFrames[mid].t_sec <= tWrapped) lo = mid;
          else hi = mid;
        }
        const fIdx =
          Math.abs(data.dynamicFrames[lo].t_sec - tWrapped) <=
          Math.abs(data.dynamicFrames[hi].t_sec - tWrapped)
            ? lo
            : hi;

        if (fIdx !== lastFrameIdx) {
          lastFrameIdx = fIdx;
          const actors = data.dynamicFrames[fIdx].actors;
          ensurePool(actors.length);
          for (let i = 0; i < actorPool.length; i++) {
            const slot = actorPool[i];
            if (i >= actors.length) {
              slot.box.visible = false;
              slot.wire.visible = false;
              continue;
            }
            const a = actors[i];
            const isBio = /ANIMAL|PEDESTRIAN|DEER|DOG|HUMAN/i.test(a.cls);
            slot.box.material = opts.showLwir ? matHotLwir : isBio ? matAnimal : matVehicle;
            slot.wire.material = opts.showLwir ? lineHotLwir : isBio ? lineAnimal : lineVehicle;
            slot.box.visible = true;
            slot.wire.visible = true;
            slot.box.position.set(a.x, a.z + a.h * 0.5, -a.y);
            slot.wire.position.set(a.x, a.z + a.h * 0.5, -a.y);
            slot.box.rotation.set(0, a.yaw, 0);
            slot.wire.rotation.set(0, a.yaw, 0);
            slot.box.scale.set(a.l, a.h, a.w);
            slot.wire.scale.set(a.l, a.h, a.w);
          }
        }
      }
    },
    dispose() {
      disposed = true;
      group.removeFromParent();
      for (const g of disposableGeos) g.dispose();
      for (const m of disposableMats) m.dispose();
      for (const t of disposableTexs) t.dispose();
      grove?.dispose();
      skyEnvRT?.dispose();
      pmrem.dispose();
      ktx2Loader?.dispose();

      // Restore caller scene/renderer settings so legacy scenes are 100% unaffected
      scene.environment = prevEnvironment;
      scene.background = prevBackground;
      scene.backgroundBlurriness = prevBgBlur;
      scene.fog = prevFog;
      renderer.toneMapping = prevToneMapping;
      renderer.toneMappingExposure = prevExposure;
      sun.intensity = prevSunIntensity;
      hemi.intensity = prevHemiIntensity;
    },
  };
}
