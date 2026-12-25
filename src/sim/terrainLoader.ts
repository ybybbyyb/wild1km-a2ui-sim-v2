import {estimateSurface} from './estimatedSurface';
import { ALL_SEASONS, buildSeasonalScenario, type SeasonId } from './seasonalEnv';
import {loadDrive} from './drive';
import {loadHercules} from './hercules';
import {loadMiami} from './miami';
import {stationX,stationY,yardDistance,stationBoxes} from './station';
import { SCENE_PROFILES } from './profiles';
import type {
  HighlandsId, BuildMeta,
  ObstacleInstance,
  ObstacleKind,
  SceneId,
  TaskRoute,
  TasksPayload,
  TerrainData,
} from './types';

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function fade5(t: number): number {
  const c = clamp(t, 0, 1);
  return c * c * c * (c * (c * 6 - 15) + 10);
}

// Deterministic Mulberry32 PRNG for reproducible obstacle scatter & multi-scale terrain relief
function createRng(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function makePerlinSampler(period: number, rng: () => number): (x: number, y: number) => number {
  const offX = rng();
  const offY = rng();
  const nCells = Math.ceil(1000 / period) + 4;
  const gx = new Float32Array(nCells * nCells);
  const gy = new Float32Array(nCells * nCells);
  for (let i = 0; i < nCells * nCells; i++) {
    const theta = rng() * Math.PI * 2;
    gx[i] = Math.cos(theta);
    gy[i] = Math.sin(theta);
  }
  return (x: number, y: number) => {
    const tx = (x + 500) / period + offX;
    const ty = (y + 500) / period + offY;
    const ix = clamp(Math.floor(tx), 0, nCells - 2);
    const iy = clamp(Math.floor(ty), 0, nCells - 2);
    const fx = tx - ix;
    const fy = ty - iy;
    const wx = fade5(fx);
    const wy = fade5(fy);

    const i00 = iy * nCells + ix;
    const i10 = iy * nCells + (ix + 1);
    const i01 = (iy + 1) * nCells + ix;
    const i11 = (iy + 1) * nCells + (ix + 1);

    const d00 = gx[i00] * fx + gy[i00] * fy;
    const d10 = gx[i10] * (fx - 1) + gy[i10] * fy;
    const d01 = gx[i01] * fx + gy[i01] * (fy - 1);
    const d11 = gx[i11] * (fx - 1) + gy[i11] * (fy - 1);

    const nx0 = d00 * (1 - wx) + d10 * wx;
    const nx1 = d01 * (1 - wx) + d11 * wx;
    return nx0 * (1 - wy) + nx1 * wy;
  };
}

interface ParsedNpy {
  shape: number[];
  descr: string;
  data: Float64Array | Float32Array | Uint16Array | Uint8Array;
}

function parseNpyArray(buffer: ArrayBuffer): ParsedNpy {
  const bytes = new Uint8Array(buffer);
  if (
    bytes[0] !== 0x93 ||
    bytes[1] !== 0x4e ||
    bytes[2] !== 0x55 ||
    bytes[3] !== 0x4d ||
    bytes[4] !== 0x50 ||
    bytes[5] !== 0x59
  ) {
    throw new Error('Invalid NPY file header');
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

  const alignedSlice = (elemBytes: number): ArrayBuffer => {
    const byteLength = total * elemBytes;
    if (offset % elemBytes === 0) {
      return buffer.slice(offset, offset + byteLength);
    }
    return buffer.slice(offset, offset + byteLength);
  };

  if (descr === '<f8') {
    const buf = offset % 8 === 0 ? buffer : alignedSlice(8);
    return {
      shape,
      descr,
      data: offset % 8 === 0 ? new Float64Array(buf, offset, total) : new Float64Array(buf),
    };
  }
  if (descr === '<f4') {
    const buf = offset % 4 === 0 ? buffer : alignedSlice(4);
    return {
      shape,
      descr,
      data: offset % 4 === 0 ? new Float32Array(buf, offset, total) : new Float32Array(buf),
    };
  }
  if (descr === '<u2') {
    const buf = offset % 2 === 0 ? buffer : alignedSlice(2);
    return {
      shape,
      descr,
      data: offset % 2 === 0 ? new Uint16Array(buf, offset, total) : new Uint16Array(buf),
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

function parseNpyUint16(buffer: ArrayBuffer): { shape: [number, number]; data: Uint16Array } {
  const parsed = parseNpyArray(buffer);
  if (!(parsed.data instanceof Uint16Array) || parsed.shape.length < 2) {
    throw new Error(`Expected 2D uint16 NPY, got ${parsed.descr} (${parsed.shape.join('x')})`);
  }
  return { shape: [parsed.shape[0], parsed.shape[1]], data: parsed.data };
}

function cubicHermite(p0: number, p1: number, p2: number, p3: number, t: number): number {
  const a = -0.5 * p0 + 1.5 * p1 - 1.5 * p2 + 0.5 * p3;
  const b = p0 - 2.5 * p1 + 2.0 * p2 - 0.5 * p3;
  const c = -0.5 * p0 + 0.5 * p2;
  const d = p1;
  return ((a * t + b) * t + c) * t + d;
}

function sampleTileBicubic(tile: Uint16Array, rows: number, cols: number, rt: number, ct: number): number {
  const r1 = clamp(Math.floor(rt), 0, rows - 1);
  const c1 = clamp(Math.floor(ct), 0, cols - 1);
  const dr = rt - r1;
  const dc = ct - c1;

  const rowVals = [0, 0, 0, 0];
  for (let m = -1; m <= 2; m++) {
    const rr = clamp(r1 + m, 0, rows - 1);
    const p0 = tile[rr * cols + clamp(c1 - 1, 0, cols - 1)];
    const p1 = tile[rr * cols + c1];
    const p2 = tile[rr * cols + clamp(c1 + 1, 0, cols - 1)];
    const p3 = tile[rr * cols + clamp(c1 + 2, 0, cols - 1)];
    rowVals[m + 1] = cubicHermite(p0, p1, p2, p3, dc);
  }
  return cubicHermite(rowVals[0], rowVals[1], rowVals[2], rowVals[3], dr);
}

export async function loadWild1kmTerrain(sceneId: HighlandsId | 'highlands_1km' = 'highlands_1km'): Promise<TerrainData> {
  const packed = sceneId !== 'highlands_1km' ? await Promise.all(['height','scatter'].map(async (name,i)=>{
    const res=await fetch('/assets/highlands/'+name+'.bin');
    if(!res.ok) throw Error('Highlands '+name+' unavailable');
    const values=new Float32Array(await res.arrayBuffer());
    if(values.length!==(i?60000:401*401))throw Error('Invalid '+name+' grid');
    return values;
  })) : null;
  const [npyRes, tasksRes, buildRes, forestRes] = await Promise.all([
    fetch('/assets/highlands_tile.npy'),
    fetch('/assets/tasks_wild1km.json'),
    fetch('/assets/build.json'),
    packed ? null : fetch('/assets/highlands/scatter.bin'),
  ]);

  if (!npyRes.ok || !tasksRes.ok || !buildRes.ok) {
    throw new Error('Failed to load 1x1km Highlands terrain assets from /assets/');
  }

  const [npyBuf, tasks, buildMeta] = await Promise.all([
    npyRes.arrayBuffer(),
    tasksRes.json() as Promise<TasksPayload>,
    buildRes.json() as Promise<BuildMeta>,
  ]);

  const { shape, data: tile } = parseNpyUint16(npyBuf);
  const [tileRows, tileCols] = shape;

  // Build 401x401 grid (2.5m mesh spacing across [-500, 500]) for crisp 60 FPS WebGL rendering
  const gridSize = 401;
  const stepM = 1000 / (gridSize - 1);
  const heights = new Float32Array(gridSize * gridSize);
  const slopesDeg = new Float32Array(gridSize * gridSize);

  const rng = createRng(buildMeta.seed || 20261212);
  const perlin25 = makePerlinSampler(25, rng);
  const perlin5 = makePerlinSampler(5, rng);

  const pitch = buildMeta.input_pitch_m || 3.5;
  const verticalScale = buildMeta.design_m_per_code || 0.014;

  // Compute center reference elevation for origin leveling (x=0, y=0)
  const centerT = 500 / pitch + 2;
  const centerRaw =
    sampleTileBicubic(tile, tileRows, tileCols, centerT, centerT) * verticalScale +
    1.45 * perlin25(0, 0) +
    0.21 * perlin5(0, 0) -
    4.1 * Math.exp(-Math.pow(145 / 5.5, 2)) +
    3.2 * Math.tanh((-220 - 32) / 4.2);

  let minZ = Infinity;
  let maxZ = -Infinity;

  for (let r = 0; r < gridSize; r++) {
    const y = -500 + r * stepM;
    const rt = (y + 500) / pitch + 2;
    for (let c = 0; c < gridSize; c++) {
      const x = -500 + c * stepM;
      const ct = (x + 500) / pitch + 2;

      let z = sampleTileBicubic(tile, tileRows, tileCols, rt, ct) * verticalScale;
      z += 1.45 * perlin25(x, y) + 0.21 * perlin5(x, y);
      // Signature gully & ridge from convert_and_build_terrain.py
      z -= 4.1 * Math.exp(-Math.pow((x + 145 + 23 * Math.sin(y / 55)) / 5.5, 2));
      z += 3.2 * Math.tanh((x - 220 - 32 * Math.cos(y / 80)) / 4.2);
      z -= centerRaw;
      z *= fade5((Math.max(Math.abs(x), Math.abs(y)) - 5) / 11);

      if (packed) {
        const level=packed[0][((stationY+500)/stepM)*gridSize+(stationX+500)/stepM];
        const blend=fade5(clamp((yardDistance(x,y)-3)/13,0,1));
        z=level+(packed[0][r*gridSize+c]-level)*blend;
      }
      heights[r * gridSize + c] = z;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }
  }

  for (let r = 0; r < gridSize; r++) {
    const r0 = Math.max(0, r - 1);
    const r1 = Math.min(gridSize - 1, r + 1);
    for (let c = 0; c < gridSize; c++) {
      const c0 = Math.max(0, c - 1);
      const c1 = Math.min(gridSize - 1, c + 1);
      const dzdx = (heights[r * gridSize + c1] - heights[r * gridSize + c0]) / ((c1 - c0) * stepM);
      const dzdy = (heights[r1 * gridSize + c] - heights[r0 * gridSize + c]) / ((r1 - r0) * stepM);
      const grad = Math.hypot(dzdx, dzdy);
      slopesDeg[r * gridSize + c] = (Math.atan(grad) * 180) / Math.PI;
    }
  }

  // Generate obstacle instances honoring build.json category ratios & route clearances
  const allRoutes = [...tasks.splits.dev, ...tasks.splits.protection, ...tasks.splits.confirm];
  const obsRng = createRng((buildMeta.seed || 20261212) + 99);
  const obstacles: ObstacleInstance[] = [];
  const totalVisualInstances = packed ? 0 : 3200; // Keep the legacy sequence for rocks, logs and shrubs.

  const sampleHeightLocal = (x: number, y: number): number => {
    const fc = clamp((x + 500) / stepM, 0, gridSize - 1.001);
    const fr = clamp((y + 500) / stepM, 0, gridSize - 1.001);
    const c0 = Math.floor(fc);
    const r0 = Math.floor(fr);
    const tx = fc - c0;
    const ty = fr - r0;
    const h00 = heights[r0 * gridSize + c0];
    const h10 = heights[r0 * gridSize + c0 + 1];
    const h01 = heights[(r0 + 1) * gridSize + c0];
    const h11 = heights[(r0 + 1) * gridSize + c0 + 1];
    return (h00 * (1 - tx) + h10 * tx) * (1 - ty) + (h01 * (1 - tx) + h11 * tx) * ty;
  };

  const sampleSlopeLocal = (x: number, y: number): number => {
    const fc = clamp(Math.round((x + 500) / stepM), 0, gridSize - 1);
    const fr = clamp(Math.round((y + 500) / stepM), 0, gridSize - 1);
    return slopesDeg[fr * gridSize + fc];
  };

  if(packed) for(let n=0;n<packed[1].length;n+=5){
    const [x,y,id,scale,yaw]=packed[1].subarray(n,n+5);
    if(yardDistance(x,y)<5)continue;
    const kind=id<3?'rocks':id<6?'trees':id<9?'bushes':'logs';
    obstacles.push({x,y,z:sampleHeightLocal(x,y),kind,scale,yaw,collidable:kind!=='bushes',
      radius:scale*(kind==='trees'?.22:kind==='logs'?1.55:kind==='rocks'?.83:.6)});
  }
  let attempts = 0;
  while (obstacles.length < totalVisualInstances && attempts < totalVisualInstances * 20) {
    attempts++;
    const x = -492 + obsRng() * 984;
    const y = -492 + obsRng() * 984;
    if (Math.max(Math.abs(x), Math.abs(y)) <= 8.5) continue;

    // Respect route start & goal clearances
    let nearRouteTerminal = false;
    for (const rt of allRoutes) {
      const dStart = Math.hypot(x - rt.start_xyz[0], y - rt.start_xyz[1]);
      const dGoal = Math.hypot(x - rt.goal_xyz[0], y - rt.goal_xyz[1]);
      if (dStart < 3.6 || dGoal < 3.6) {
        nearRouteTerminal = true;
        break;
      }
    }
    if (nearRouteTerminal) continue;

    const slopeDeg = sampleSlopeLocal(x, y);
    const steep = Math.min(1, Math.tan((slopeDeg * Math.PI) / 180) / 0.55);
    const u = obsRng();
    let kind: ObstacleKind =
      u < 0.32 + 0.52 * steep
        ? 'rocks'
        : u < 0.66 + 0.25 * steep
          ? 'trees'
          : u < 0.91
            ? 'bushes'
            : 'logs';
    if (steep > 0.75 && kind !== 'rocks') kind = 'rocks';

    const scale = 0.65 + obsRng() * 0.6;
    const baseRadius = kind === 'trees' ? 1.35 : kind === 'logs' ? 1.55 : kind === 'rocks' ? 1.05 : 0.85;
    const radius = baseRadius * scale;
    const z = sampleHeightLocal(x, y);

    obstacles.push({
      kind,
      x,
      y,
      z,
      radius,
      scale,
      yaw: obsRng() * Math.PI * 2,
      collidable: kind !== 'bushes',
    });
  }

  if (!packed) {
    // Only replace the synthetic trees. Keep the terrain and the other RNG draws unchanged.
    if (!forestRes?.ok) throw Error('Highlands tree scatter unavailable');
    const scatter = new Float32Array(await forestRes.arrayBuffer());
    if (scatter.length !== 12000 * 5) throw Error('Invalid Highlands scatter length');
    const fixed = obstacles.filter(o => o.kind !== 'trees');
    obstacles.length = 0;
    obstacles.push(...fixed);
    for (let n = 0; n < scatter.length; n += 5) {
      const [x, y, prototype, scale, yaw] = scatter.subarray(n, n + 5);
      if (prototype !== 3 && prototype !== 4 && prototype !== 5) continue;
      if (!(Math.abs(x) <= 500 && Math.abs(y) <= 500 && scale > 0 && Number.isFinite(scale + yaw)))
        throw Error('Invalid Highlands tree at row ' + n / 5);
      // Source row is stable across scene edits. Use the same trunk radius as packed Highlands.
      const forestId = n / 5 + 1;
      const z = sampleHeightLocal(x, y);
      obstacles.push({ kind: 'trees', x, y, z, yaw, scale, forestId, treePrototype: prototype,
        sourceId: 'highlands/scatter.bin#' + (forestId - 1), collidable: true, radius: .22 * scale,
        zRange: [z - .3, z + (prototype === 4 ? 8.6 : 7.6) * scale] });
    }
    if (obstacles.length - fixed.length !== buildMeta.counts.trees)
      throw Error('Highlands scatter and build tree counts disagree');
  }

  const station = sceneId !== 'highlands_1km'
    ? stationBoxes(sceneId, sampleHeightLocal(stationX,stationY)) : undefined;
  if (station) obstacles.push(...station);
  return {
    station,
    ...(packed ? estimateSurface(heights, gridSize) : {}),
    sceneId,
    isSmall3dgs: false,
    rows: gridSize,
    cols: gridSize,
    gridSize,
    minX: -500,
    maxX: 500,
    minY: -500,
    maxY: 500,
    stepX: stepM,
    stepY: stepM,
    stepM,
    minZ,
    maxZ,
    heights,
    slopesDeg,
    obstacles,
    tasks,
    buildMeta,
  };
}

interface Raw3dgsObstacle {
  kind: 'tree_or_pole' | 'barrier_wall' | 'rigid_entity';
  center_xy_m: [number, number];
  size_xy_m: [number, number];
  z_range_m: [number, number];
  excluded_rect_xy_m: [number, number, number, number];
  color_rgb?: [number, number, number];
}

interface RawTaskBankItem {
  task_id: string;
  scene_id: string;
  split: 'dev' | 'protection' | 'confirm';
  difficulty?: string;
  start_xy_m: [number, number];
  goal_xy_m: [number, number];
  astar_length_m?: number;
  euclidean_m?: number;
  min_obstacle_distance_m?: number;
  obstacle_near_corridor?: boolean;
  astar_path_xy_m?: Array<[number, number]>;
}

let sharedBankPromise: Promise<{
  tasks: RawTaskBankItem[];
  catalog: { scenes: Record<string, { terrain?: { slope_limit_deg?: number }; source_file?: string }> };
}> | null = null;

async function loadShared3dgsMetadata() {
  if (!sharedBankPromise) {
    sharedBankPromise = Promise.all([
      fetch('/assets/scenes/task_bank_120.json').then((r) => {
        if (!r.ok) throw new Error('Failed to load task_bank_120.json');
        return r.json();
      }),
      fetch('/assets/scenes/physics_scenes_catalog.json').then((r) => {
        if (!r.ok) throw new Error('Failed to load physics_scenes_catalog.json');
        return r.json();
      }),
    ]).then(([tb, cat]) => ({
      tasks: tb.tasks as RawTaskBankItem[],
      catalog: cat,
    }));
  }
  return sharedBankPromise;
}

export async function loadSmall3dgsScene(
  sceneId: Exclude<SceneId, 'highlands_1km' | HighlandsId | 'hercules_outdoor' | SeasonId>
): Promise<TerrainData> {
  const base = `/assets/scenes/${sceneId}`;
  const [xBuf, yBuf, zBuf, validBuf, slopeBuf, obsRes, sharedMeta] = await Promise.all([
    fetch(`${base}/x.npy`).then((r) => {
      if (!r.ok) throw new Error(`Failed to fetch ${sceneId}/x.npy`);
      return r.arrayBuffer();
    }),
    fetch(`${base}/y.npy`).then((r) => {
      if (!r.ok) throw new Error(`Failed to fetch ${sceneId}/y.npy`);
      return r.arrayBuffer();
    }),
    fetch(`${base}/z.npy`).then((r) => {
      if (!r.ok) throw new Error(`Failed to fetch ${sceneId}/z.npy`);
      return r.arrayBuffer();
    }),
    fetch(`${base}/valid_cells.npy`).then((r) => {
      if (!r.ok) throw new Error(`Failed to fetch ${sceneId}/valid_cells.npy`);
      return r.arrayBuffer();
    }),
    fetch(`${base}/slope_deg.npy`).then((r) => {
      if (!r.ok) throw new Error(`Failed to fetch ${sceneId}/slope_deg.npy`);
      return r.arrayBuffer();
    }),
    fetch(`${base}/obstacles.json`).then((r) => {
      if (!r.ok) throw new Error(`Failed to fetch ${sceneId}/obstacles.json`);
      return r.json() as Promise<{ obstacles: Raw3dgsObstacle[] }>;
    }),
    loadShared3dgsMetadata(),
  ]);

  const xArr = parseNpyArray(xBuf).data;
  const yArr = parseNpyArray(yBuf).data;
  const zNpy = parseNpyArray(zBuf);
  const validNpy = parseNpyArray(validBuf);
  const slopeNpy = parseNpyArray(slopeBuf);

  const cols = xArr.length;
  const rows = yArr.length;
  const minX = Number(xArr[0]);
  const maxX = Number(xArr[cols - 1]);
  const minY = Number(yArr[0]);
  const maxY = Number(yArr[rows - 1]);
  const stepX = (maxX - minX) / Math.max(1, cols - 1);
  const stepY = (maxY - minY) / Math.max(1, rows - 1);

  const finiteZs: number[] = [];
  for (let i = 0; i < zNpy.data.length; i++) {
    const v = zNpy.data[i];
    if (Number.isFinite(v)) finiteZs.push(v);
  }
  finiteZs.sort((a, b) => a - b);
  const fallbackZ = finiteZs.length > 0 ? finiteZs[Math.floor(finiteZs.length / 2)] : 0;

  const heights = new Float32Array(rows * cols);
  const slopesDeg = new Float32Array(rows * cols);
  const validCells = new Uint8Array(rows * cols);

  const vRows = validNpy.shape[0] || rows - 1;
  const vCols = validNpy.shape[1] || cols - 1;
  const sRows = slopeNpy.shape[0] || rows - 1;
  const sCols = slopeNpy.shape[1] || cols - 1;

  let minZ = Infinity;
  let maxZ = -Infinity;

  for (let r = 0; r < rows; r++) {
    const vr = Math.min(vRows - 1, r);
    const sr = Math.min(sRows - 1, r);
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      const vc = Math.min(vCols - 1, c);
      const sc = Math.min(sCols - 1, c);
      const isValid = validNpy.data[vr * vCols + vc] ? 1 : 0;
      validCells[idx] = isValid;

      const rawZ = zNpy.data[idx];
      const z = Number.isFinite(rawZ) ? rawZ : fallbackZ;
      heights[idx] = z;
      if (isValid || finiteZs.length === 0) {
        if (z < minZ) minZ = z;
        if (z > maxZ) maxZ = z;
      }

      const rawSlope = slopeNpy.data[sr * sCols + sc];
      slopesDeg[idx] = Number.isFinite(rawSlope) ? rawSlope : 0;
    }
  }
  if (!Number.isFinite(minZ) || !Number.isFinite(maxZ)) {
    minZ = fallbackZ - 0.5;
    maxZ = fallbackZ + 0.5;
  }

  const obstacles: ObstacleInstance[] = (obsRes.obstacles || []).map((o) => {
    const [sx, sy] = o.size_xy_m;
    const [z0, z1] = o.z_range_m;
    return {
      kind: o.kind,
      x: o.center_xy_m[0],
      y: o.center_xy_m[1],
      z: z0,
      radius: 0.5 * Math.hypot(sx, sy),
      scale: 1,
      yaw: 0,
      collidable: true,
      sizeXY: [sx, sy],
      zRange: [z0, z1],
      rectXY: o.excluded_rect_xy_m,
      colorRgb: o.color_rgb,
    };
  });

  const baseTerrainStub: TerrainData = {
    sceneId,
    isSmall3dgs: true,
    rows,
    cols,
    gridSize: cols,
    minX,
    maxX,
    minY,
    maxY,
    stepX,
    stepY,
    stepM: 0.5 * (stepX + stepY),
    minZ,
    maxZ,
    heights,
    slopesDeg,
    validCells,
    visualGlbUrl: `${base}/visual.glb`,
    obstacles,
    tasks: {
      schema: '3dgs_task_bank_v1',
      seed: 20261209,
      usd: `${sceneId}/scene_physics.usdc`,
      goal_success_radius_m: 0.45,
      splits: { dev: [], protection: [], confirm: [] },
    },
    buildMeta: {
      seed: 20261209,
      step_m: 0.5 * (stepX + stepY),
      source: SCENE_PROFILES[sceneId].sourceFile,
      height_m: [minZ, maxZ],
      slope_deg_p50_p90_p99_max: [4, 12, 22, 35],
      vertices: rows * cols,
      triangles: (rows - 1) * (cols - 1) * 2,
      counts: { rocks: obstacles.length, trees: 0, bushes: 0, logs: 0 },
      safe_candidates: 20,
      usd_sha256: '',
    },
  };

  const sceneTasks = sharedMeta.tasks.filter((t) => t.scene_id === sceneId);
  sceneTasks.forEach((t, idx) => {
    const [sx, sy] = t.start_xy_m;
    const [gx, gy] = t.goal_xy_m;
    const sz = sampleTerrainHeight(baseTerrainStub, sx, sy);
    const gz = sampleTerrainHeight(baseTerrainStub, gx, gy);
    const dist = t.astar_length_m ?? t.euclidean_m ?? Math.hypot(gx - sx, gy - sy);
    let initYaw = Math.atan2(gy - sy, gx - sx);
    if (t.astar_path_xy_m && t.astar_path_xy_m.length >= 2) {
      const p0 = t.astar_path_xy_m[0];
      const p1 = t.astar_path_xy_m[1];
      if (Math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 1e-4) {
        initYaw = Math.atan2(p1[1] - p0[1], p1[0] - p0[0]);
      }
    }
    const route: TaskRoute = {
      start_idx: idx,
      goal_idx: idx,
      start_xyz: [sx, sy, sz],
      goal_xyz: [gx, gy, gz],
      goal_distance_m: dist,
      initial_yaw_rad: initYaw,
      elev_delta_m: gz - sz,
      slope_ratio: Math.abs(gz - sz) / Math.max(0.5, dist),
      start_clearance_m: t.min_obstacle_distance_m ?? 0.5,
      goal_clearance_m: t.min_obstacle_distance_m ?? 0.5,
      corridor_obstacles: t.obstacle_near_corridor ? 2 : 0,
      obstacle_types: {},
      route_id: t.task_id,
      split: t.split,
      max_nav_steps: 160,
      astar_path_xy_m: t.astar_path_xy_m,
      difficulty: t.difficulty,
    };
    baseTerrainStub.tasks.splits[t.split].push(route);
  });

  return baseTerrainStub;
}

const terrainCache = new Map<SceneId, Promise<TerrainData>>();

export function isSeasonScene(id: SceneId): id is SeasonId {
  return ALL_SEASONS.some(season => season === id);
}

export function loadSeasonScene(id: SeasonId, seed = 201): TerrainData {
  const s = buildSeasonalScenario(id, seed, seed >= 200 ? 'test' : 'train');
  // The UI requires a selectable route in its first tab. Keep the scenario seed
  // and split in the id, and do not alter the training or evaluation dataset.
  return { ...s.terrain, sceneId:id, seasonalTraffic:s.dynamicObstacles,
    tasks:{...s.terrain.tasks, splits:{dev:[{...s.route,split:'dev'}],protection:[],confirm:[]}} };
}

export function loadSceneTerrain(sceneId: SceneId): Promise<TerrainData> {
  let cached = terrainCache.get(sceneId);
  if (!cached) {
    cached = isSeasonScene(sceneId) ? Promise.resolve(loadSeasonScene(sceneId)) :
      sceneId==='hercules_outdoor'? loadHercules() :
      sceneId==='ashara_miami'? loadMiami() :
      sceneId==='ashara_drive'? loadDrive() :
      sceneId === 'highlands_1km' || sceneId==='wild_A' || sceneId==='wild_B' || sceneId==='wild_C' ? loadWild1kmTerrain(sceneId) : loadSmall3dgsScene(sceneId);
    terrainCache.set(sceneId, cached);
    cached.catch(()=>terrainCache.delete(sceneId));
  }
  return cached;
}

export function isTerrainValidCell(terrain: TerrainData, x: number, y: number): boolean {
  if (!terrain.validCells) return true;
  if (x < terrain.minX || x > terrain.maxX || y < terrain.minY || y > terrain.maxY) {
    return false;
  }
  const c = clamp(Math.round((x - terrain.minX) / terrain.stepX), 0, terrain.cols - 1);
  const r = clamp(Math.round((y - terrain.minY) / terrain.stepY), 0, terrain.rows - 1);
  return terrain.validCells[r * terrain.cols + c] === 1;
}

export function sampleTerrainHeight(terrain: TerrainData, x: number, y: number): number {
  const { rows, cols, minX, minY, stepX, stepY, heights } = terrain;
  const fc = clamp((x - minX) / stepX, 0, cols - 1.0001);
  const fr = clamp((y - minY) / stepY, 0, rows - 1.0001);
  const c0 = Math.floor(fc);
  const r0 = Math.floor(fr);
  const tx = fc - c0;
  const ty = fr - r0;
  const h00 = heights[r0 * cols + c0];
  const h10 = heights[r0 * cols + c0 + 1];
  const h01 = heights[(r0 + 1) * cols + c0];
  const h11 = heights[(r0 + 1) * cols + c0 + 1];
  return (h00 * (1 - tx) + h10 * tx) * (1 - ty) + (h01 * (1 - tx) + h11 * tx) * ty;
}

export function sampleTerrainSlopeDeg(terrain: TerrainData, x: number, y: number): number {
  const { rows, cols, minX, minY, stepX, stepY, slopesDeg } = terrain;
  const fc = clamp((x - minX) / stepX, 0, cols - 1.0001);
  const fr = clamp((y - minY) / stepY, 0, rows - 1.0001);
  const c0 = Math.floor(fc);
  const r0 = Math.floor(fr);
  const tx = fc - c0;
  const ty = fr - r0;
  const s00 = slopesDeg[r0 * cols + c0];
  const s10 = slopesDeg[r0 * cols + c0 + 1];
  const s01 = slopesDeg[(r0 + 1) * cols + c0];
  const s11 = slopesDeg[(r0 + 1) * cols + c0 + 1];
  return (s00 * (1 - tx) + s10 * tx) * (1 - ty) + (s01 * (1 - tx) + s11 * tx) * ty;
}

export function sampleTerrainNormal(
  terrain: TerrainData,
  x: number,
  y: number
): [number, number, number] {
  const eps = terrain.isSmall3dgs ? Math.max(0.12, terrain.stepX * 1.5) : 1.0;
  const hx0 = sampleTerrainHeight(terrain, x - eps, y);
  const hx1 = sampleTerrainHeight(terrain, x + eps, y);
  const hy0 = sampleTerrainHeight(terrain, x, y - eps);
  const hy1 = sampleTerrainHeight(terrain, x, y + eps);
  const nx = -(hx1 - hx0) / (2 * eps);
  const ny = -(hy1 - hy0) / (2 * eps);
  const nz = 1;
  const len = Math.hypot(nx, ny, nz) || 1;
  return [nx / len, ny / len, nz / len];
}
