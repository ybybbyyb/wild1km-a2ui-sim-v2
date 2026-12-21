#!/usr/bin/env node
/**
 * Import Kosmo 1124 outdoor substation assets into WildIsaac A2UI indoorScan layout.
 * Uses Node.js built-in modules ONLY (no npm / Python dependencies).
 *
 * Expected files in --src (default: E:/workplace/博士工作_harness与具身智能/03_专题研究/20261221_Kosmo1124_A2UI/kosmo1124):
 *   - mesh.glb      (Z-up, linear vertex colors + normals)
 *   - splats.bin    (8 float32 / splat: x, y, z, size, r, g, b, alpha)
 *   - poses.csv     (header: t,x,y,z in seconds & meters, horizontally leveled sensor position)
 *   - model.json    (bounds_m, splat_count, sensor_height_m, voxel_size_m, ...)
 *   - preview.jpg
 *
 * Outputs to public/assets/indoor-scans/indoor_kosmo1124/ and updates catalog.json:
 *   - mesh.glb, splats.bin, preview.jpg (copied & validated)
 *   - meta.json, grid.bin, obstacles.json, trajectory.json
 *   - ../catalog.json (upserts indoor_kosmo1124 while preserving all existing scenes)
 */

import { copyFileSync, existsSync, mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const PROJECT_ROOT = path.resolve(__dirname, '..');
const DEFAULT_SRC_DIR = 'E:/workplace/博士工作_harness与具身智能/03_专题研究/20261221_Kosmo1124_A2UI/kosmo1124';
const DEFAULT_OUT_ROOT = path.join(PROJECT_ROOT, 'public', 'assets', 'indoor-scans');
const DEFAULT_SCENE_ID = 'indoor_kosmo1124';

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function roundN(v, digits = 4) {
  const f = 10 ** digits;
  return Math.round(v * f) / f;
}

function parseArgs(argv) {
  const opts = {
    srcDir: DEFAULT_SRC_DIR,
    outRoot: DEFAULT_OUT_ROOT,
    sceneId: DEFAULT_SCENE_ID,
    stepOverride: null,
    dryRun: false,
  };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a === '--src' && argv[i + 1]) {
      opts.srcDir = argv[++i];
    } else if (a === '--out-root' && argv[i + 1]) {
      opts.outRoot = argv[++i];
    } else if (a === '--scene-id' && argv[i + 1]) {
      opts.sceneId = argv[++i];
    } else if (a === '--step' && argv[i + 1]) {
      opts.stepOverride = Number(argv[++i]);
    } else if (a === '--dry-run') {
      opts.dryRun = true;
    } else if (a === '--help' || a === '-h') {
      console.log(`Usage: node scripts/importKosmo1124.mjs [options]
  --src <dir>       Source kosmo1124 handover directory
                    (default: ${DEFAULT_SRC_DIR})
  --out-root <dir>  Target indoor-scans directory
                    (default: ${DEFAULT_OUT_ROOT})
  --scene-id <id>   Target scene id (default: ${DEFAULT_SCENE_ID})
  --step <meters>   Optional grid cell size override (default: auto 0.35~0.50m)
  --dry-run         Validate and compute assets without writing files`);
      process.exit(0);
    }
  }
  return opts;
}

/**
 * Parse glTF 2.0 binary (.glb) JSON chunk using pure Node Buffer to extract vertex/triangle counts.
 */
function inspectGlbStats(glbPath) {
  const buf = readFileSync(glbPath);
  if (buf.byteLength < 20) {
    throw new Error(`mesh.glb too small (${buf.byteLength} bytes)`);
  }
  const magic = buf.readUInt32LE(0);
  const version = buf.readUInt32LE(4);
  if (magic !== 0x46546c67 || version !== 2) {
    throw new Error(`mesh.glb invalid glTF 2.0 header (magic=0x${magic.toString(16)}, version=${version})`);
  }
  const chunkLen = buf.readUInt32LE(12);
  const chunkType = buf.readUInt32LE(16);
  if (chunkType !== 0x4e4f534a || 20 + chunkLen > buf.byteLength) {
    throw new Error('mesh.glb missing valid JSON chunk');
  }
  const gltf = JSON.parse(buf.subarray(20, 20 + chunkLen).toString('utf8'));
  const accessors = Array.isArray(gltf.accessors) ? gltf.accessors : [];
  let vertices = 0;
  let triangles = 0;
  let hasColor = false;
  let hasNormal = false;

  for (const mesh of gltf.meshes || []) {
    for (const prim of mesh.primitives || []) {
      const attrs = prim.attributes || {};
      if (typeof attrs.POSITION === 'number' && accessors[attrs.POSITION]) {
        vertices += Number(accessors[attrs.POSITION].count || 0);
      }
      if (typeof attrs.COLOR_0 === 'number') hasColor = true;
      if (typeof attrs.NORMAL === 'number') hasNormal = true;
      const mode = prim.mode ?? 4; // 4 = TRIANGLES
      if (mode === 4) {
        if (typeof prim.indices === 'number' && accessors[prim.indices]) {
          triangles += Math.floor(Number(accessors[prim.indices].count || 0) / 3);
        } else if (typeof attrs.POSITION === 'number' && accessors[attrs.POSITION]) {
          triangles += Math.floor(Number(accessors[attrs.POSITION].count || 0) / 3);
        }
      }
    }
  }
  return { byteLength: buf.byteLength, vertices, triangles, hasColor, hasNormal };
}

/**
 * Parse poses.csv with header t,x,y,z (seconds, meters, horizontally leveled sensor position).
 */
function parsePosesCsv(csvPath) {
  const raw = readFileSync(csvPath, 'utf8').replace(/^\uFEFF/, '');
  const lines = raw.split(/\r?\n/);
  let colT = 0;
  let colX = 1;
  let colY = 2;
  let colZ = 3;
  let startRow = 0;

  for (let i = 0; i < lines.length; i++) {
    const line = lines[i].trim();
    if (!line || line.startsWith('#')) continue;
    const cols = line.split(',').map((s) => s.trim().toLowerCase());
    if (cols.includes('x') && cols.includes('y') && cols.includes('z')) {
      colT = cols.findIndex((c) => c === 't' || c === 't_sec' || c === 'time' || c === 'timestamp');
      if (colT < 0) colT = 0;
      colX = cols.indexOf('x');
      colY = cols.indexOf('y');
      colZ = cols.indexOf('z');
      startRow = i + 1;
    } else {
      startRow = i;
    }
    break;
  }

  const rows = [];
  for (let i = startRow; i < lines.length; i++) {
    const line = lines[i].trim();
    if (!line || line.startsWith('#')) continue;
    const parts = line.split(',');
    if (parts.length < 4) continue;
    const t = Number(parts[colT]);
    const x = Number(parts[colX]);
    const y = Number(parts[colY]);
    const z = Number(parts[colZ]);
    if (!Number.isFinite(t) || !Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      continue;
    }
    rows.push({ t, x, y, z });
  }
  if (rows.length < 2) {
    throw new Error(`poses.csv has too few valid pose rows (${rows.length})`);
  }
  rows.sort((a, b) => a.t - b.t);
  const t0 = rows[0].t;
  return rows.map((p) => ({
    t_sec: Math.max(0, p.t - t0),
    x: p.x,
    y: p.y,
    z: p.z,
  }));
}

function median(values) {
  if (!values.length) return 0;
  const sorted = [...values].sort((a, b) => a - b);
  const mid = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 1 ? sorted[mid] : 0.5 * (sorted[mid - 1] + sorted[mid]);
}

function percentileSorted(sorted, q) {
  if (!sorted.length) return 0;
  const idx = clamp(Math.floor((sorted.length - 1) * q), 0, sorted.length - 1);
  return sorted[idx];
}

function formatDuration(sec) {
  const total = Math.max(0, Math.round(sec));
  const h = Math.floor(total / 3600);
  const m = Math.floor((total % 3600) / 60);
  const s = total % 60;
  return `${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
}

function distPointToSegmentXY(px, py, ax, ay, bx, by) {
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;
  if (lenSq <= 1e-12) return Math.hypot(px - ax, py - ay);
  const t = clamp(((px - ax) * dx + (py - ay) * dy) / lenSq, 0, 1);
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

function chooseGridSpec(bounds, stepOverride) {
  const extX = Math.max(1, bounds.maxX - bounds.minX);
  const extY = Math.max(1, bounds.maxY - bounds.minY);
  const maxSpan = Math.max(extX, extY);
  let step =
    Number.isFinite(stepOverride) && stepOverride > 0.1
      ? stepOverride
      : maxSpan > 55
        ? 0.5
        : maxSpan > 30
          ? 0.45
          : maxSpan > 16
            ? 0.35
            : 0.25;

  let cols = 0;
  let rows = 0;
  let minX = 0;
  let maxX = 0;
  let minY = 0;
  let maxY = 0;

  while (true) {
    const pad = 2 * step;
    minX = Math.floor((bounds.minX - pad) / step) * step;
    maxX = Math.ceil((bounds.maxX + pad) / step) * step;
    minY = Math.floor((bounds.minY - pad) / step) * step;
    maxY = Math.ceil((bounds.maxY + pad) / step) * step;
    cols = Math.max(5, Math.round((maxX - minX) / step) + 1);
    rows = Math.max(5, Math.round((maxY - minY) / step) + 1);
    maxX = minX + (cols - 1) * step;
    maxY = minY + (rows - 1) * step;
    if (rows * cols <= 65000 || step >= 1.5) break;
    step = roundN(step + 0.05, 2);
  }

  return {
    rows,
    cols,
    minX: roundN(minX, 3),
    maxX: roundN(maxX, 3),
    minY: roundN(minY, 3),
    maxY: roundN(maxY, 3),
    stepX: roundN(step, 3),
    stepY: roundN(step, 3),
  };
}

function sampleBilinear(grid, heights, x, y) {
  const { rows, cols, minX, minY, stepX, stepY } = grid;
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

/**
 * Resample raw poses into a clean trajectory array (~300..550 samples) with kinematics.
 */
function buildTrajectorySamples(rawPoses, sensorHeightM, grid, heights) {
  const cumS = new Float64Array(rawPoses.length);
  for (let i = 1; i < rawPoses.length; i++) {
    const a = rawPoses[i - 1];
    const b = rawPoses[i];
    cumS[i] = cumS[i - 1] + Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z);
  }
  const totalLength = cumS[rawPoses.length - 1];
  const totalDuration = rawPoses[rawPoses.length - 1].t_sec;

  // Target ~380-520 samples so trajectory.json stays compact and smooth
  const targetSamples = Math.min(520, Math.max(120, Math.round(totalLength / 0.45)));
  const minArcStep = Math.max(0.25, totalLength / Math.max(1, targetSamples));
  const minTimeStep = Math.max(0.35, totalDuration / Math.max(1, targetSamples));

  const picked = [0];
  let lastPicked = 0;
  for (let i = 1; i < rawPoses.length - 1; i++) {
    const ds = cumS[i] - cumS[lastPicked];
    const dt = rawPoses[i].t_sec - rawPoses[lastPicked].t_sec;
    if (ds >= minArcStep || dt >= minTimeStep) {
      picked.push(i);
      lastPicked = i;
    }
  }
  if (picked[picked.length - 1] !== rawPoses.length - 1) {
    picked.push(rawPoses.length - 1);
  }

  // If raw poses were sparse and picked < 55, densify linearly to guarantee >= 60 samples
  const dense = [];
  if (picked.length < 60 && rawPoses.length >= 2) {
    const N = 80;
    for (let k = 0; k < N; k++) {
      const targetS = (totalLength * k) / (N - 1);
      let lo = 0;
      let hi = rawPoses.length - 1;
      while (lo + 1 < hi) {
        const mid = (lo + hi) >> 1;
        if (cumS[mid] <= targetS) lo = mid;
        else hi = mid;
      }
      const a = rawPoses[lo];
      const b = rawPoses[hi];
      const seg = Math.max(1e-6, cumS[hi] - cumS[lo]);
      const w = clamp((targetS - cumS[lo]) / seg, 0, 1);
      dense.push({
        t_sec: a.t_sec + (b.t_sec - a.t_sec) * w,
        x: a.x + (b.x - a.x) * w,
        y: a.y + (b.y - a.y) * w,
        z: a.z + (b.z - a.z) * w,
        s_m: targetS,
      });
    }
  } else {
    for (const idx of picked) {
      const p = rawPoses[idx];
      dense.push({ t_sec: p.t_sec, x: p.x, y: p.y, z: p.z, s_m: cumS[idx] });
    }
  }

  // Compute yaw (forward-looking over >= 0.35m tangent) and speed
  let lastYaw = 0;
  const samples = dense.map((p, i) => {
    let yaw = lastYaw;
    for (let j = i + 1; j < dense.length; j++) {
      const dx = dense[j].x - p.x;
      const dy = dense[j].y - p.y;
      if (Math.hypot(dx, dy) >= 0.35) {
        yaw = Math.atan2(dy, dx);
        break;
      }
    }
    if (i === dense.length - 1 && dense.length >= 2) {
      const prev = dense[dense.length - 2];
      const dx = p.x - prev.x;
      const dy = p.y - prev.y;
      if (Math.hypot(dx, dy) > 1e-4) yaw = Math.atan2(dy, dx);
    }
    lastYaw = yaw;

    let speed = 0;
    if (i > 0) {
      const prev = dense[i - 1];
      const dt = Math.max(0.05, p.t_sec - prev.t_sec);
      speed = (p.s_m - prev.s_m) / dt;
    }

    const floorZ = grid && heights ? sampleBilinear(grid, heights, p.x, p.y) : p.z - sensorHeightM;

    return {
      idx: i,
      t_sec: roundN(p.t_sec, 3),
      x: roundN(p.x, 4),
      y: roundN(p.y, 4),
      z: roundN(p.z, 4),
      floor_z: roundN(floorZ, 4),
      yaw: roundN(yaw, 4),
      speed_mps: roundN(clamp(speed, 0, 8), 3),
      s_m: roundN(p.s_m, 3),
    };
  });

  return { samples, totalLength, totalDuration };
}

/**
 * Build 12 corridor routes strictly following measured walked trajectory segments.
 * Splits: 6 dev, 3 protection, 3 confirm (matching indoorScan contract).
 */
function buildCorridorRoutes(samples) {
  const ROUTE_COUNT = 12;
  const splits = [
    'dev', 'dev', 'dev', 'dev', 'dev', 'dev',
    'protection', 'protection', 'protection',
    'confirm', 'confirm', 'confirm',
  ];

  const n = samples.length;
  const totalS = samples[n - 1].s_m;
  const targetArc = clamp(totalS / 6.5, 14, 36);
  const minArc = Math.min(targetArc * 0.65, Math.max(6, totalS * 0.12));

  const routes = [];
  for (let k = 0; k < ROUTE_COUNT; k++) {
    // Spread route starts across [0, max(0, totalS - minArc)]
    const maxStartS = Math.max(0, totalS - minArc);
    const desiredStartS = (maxStartS * k) / Math.max(1, ROUTE_COUNT - 1);

    let startIdx = 0;
    while (startIdx < n - 2 && samples[startIdx].s_m < desiredStartS) {
      startIdx++;
    }

    // Walk forward until reaching targetArc, preferring non-degenerate Euclidean separation >= 4.5m
    let goalIdx = Math.min(n - 1, startIdx + 1);
    let bestGoalIdx = goalIdx;
    let bestScore = -Infinity;

    for (let j = startIdx + 1; j < n; j++) {
      const arc = samples[j].s_m - samples[startIdx].s_m;
      const euclid = Math.hypot(
        samples[j].x - samples[startIdx].x,
        samples[j].y - samples[startIdx].y
      );
      if (arc >= minArc * 0.6) {
        const arcPenalty = Math.abs(arc - targetArc);
        const sepBonus = Math.min(euclid, 12) * 0.9;
        const score = sepBonus - arcPenalty;
        if (score > bestScore) {
          bestScore = score;
          bestGoalIdx = j;
        }
      }
      if (arc >= targetArc * 1.45 && euclid >= 4.5) break;
    }

    goalIdx = Math.max(startIdx + 1, bestGoalIdx);
    if (goalIdx <= startIdx) {
      startIdx = Math.max(0, n - 2);
      goalIdx = n - 1;
    }

    // Deduplicate stationary micro-jitter while preserving exact corridor centerline
    const pathXY = [];
    for (let j = startIdx; j <= goalIdx; j++) {
      const pt = [samples[j].x, samples[j].y];
      if (pathXY.length === 0 || j === goalIdx) {
        pathXY.push(pt);
      } else {
        const prev = pathXY[pathXY.length - 1];
        if (Math.hypot(pt[0] - prev[0], pt[1] - prev[1]) >= 0.3) {
          pathXY.push(pt);
        }
      }
    }
    if (pathXY.length < 2) {
      pathXY.push([samples[goalIdx].x, samples[goalIdx].y]);
    }

    let polyLen = 0;
    for (let j = 1; j < pathXY.length; j++) {
      polyLen += Math.hypot(pathXY[j][0] - pathXY[j - 1][0], pathXY[j][1] - pathXY[j - 1][1]);
    }
    const goalDist = Math.max(polyLen, samples[goalIdx].s_m - samples[startIdx].s_m, 0.5);

    let initYaw = samples[startIdx].yaw;
    for (let j = 1; j < pathXY.length; j++) {
      const dx = pathXY[j][0] - pathXY[0][0];
      const dy = pathXY[j][1] - pathXY[0][1];
      if (Math.hypot(dx, dy) >= 0.25) {
        initYaw = Math.atan2(dy, dx);
        break;
      }
    }

    const st = samples[startIdx];
    const gl = samples[goalIdx];
    const elevDelta = gl.floor_z - st.floor_z;
    const slopeRatio = Math.abs(elevDelta) / Math.max(0.5, goalDist);

    routes.push({
      route_id: `K1124-${String(k + 1).padStart(2, '0')}`,
      split: splits[k],
      start_idx: startIdx,
      goal_idx: goalIdx,
      start_xyz: [st.x, st.y, st.floor_z],
      goal_xyz: [gl.x, gl.y, gl.floor_z],
      goal_distance_m: roundN(goalDist, 3),
      initial_yaw_rad: roundN(initYaw, 4),
      elev_delta_m: roundN(elevDelta, 3),
      slope_ratio: roundN(slopeRatio, 4),
      path_xy_m: pathXY,
    });
  }

  return routes;
}

export function importKosmo1124(opts) {
  const { srcDir, outRoot, sceneId, stepOverride, dryRun } = opts;

  const requiredFiles = ['mesh.glb', 'splats.bin', 'poses.csv', 'model.json', 'preview.jpg'];
  for (const f of requiredFiles) {
    const full = path.join(srcDir, f);
    if (!existsSync(full)) {
      throw new Error(`Missing required source file: ${full}`);
    }
    if (statSync(full).size <= 0) {
      throw new Error(`Required source file is empty: ${full}`);
    }
  }

  const meshPath = path.join(srcDir, 'mesh.glb');
  const splatsPath = path.join(srcDir, 'splats.bin');
  const posesPath = path.join(srcDir, 'poses.csv');
  const modelJsonPath = path.join(srcDir, 'model.json');
  const previewPath = path.join(srcDir, 'preview.jpg');

  // 1. Inspect model.json, mesh.glb, splats.bin, poses.csv
  const modelJson = JSON.parse(readFileSync(modelJsonPath, 'utf8'));
  const meshStats = inspectGlbStats(meshPath);

  const splatBuf = readFileSync(splatsPath);
  if (splatBuf.byteLength % 32 !== 0) {
    throw new Error(`splats.bin byteLength (${splatBuf.byteLength}) is not a multiple of 32`);
  }
  const actualSplatCount = splatBuf.byteLength / 32;
  if (modelJson.splat_count && Number(modelJson.splat_count) !== actualSplatCount) {
    throw new Error(
      `splat_count mismatch: model.json=${modelJson.splat_count} vs splats.bin=${actualSplatCount}`
    );
  }
  const alignedSplatBuf =
    splatBuf.byteOffset % 4 === 0 ? splatBuf : Buffer.from(splatBuf);
  const splats = new Float32Array(
    alignedSplatBuf.buffer,
    alignedSplatBuf.byteOffset,
    actualSplatCount * 8
  );

  // Spot-check finiteness and compute actual bounds fallback
  let sMinX = Infinity, sMaxX = -Infinity;
  let sMinY = Infinity, sMaxY = -Infinity;
  let sMinZ = Infinity, sMaxZ = -Infinity;
  for (let i = 0; i < actualSplatCount; i++) {
    const o = i * 8;
    const x = splats[o];
    const y = splats[o + 1];
    const z = splats[o + 2];
    if (
      !Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z) ||
      !Number.isFinite(splats[o + 3]) || !Number.isFinite(splats[o + 4]) ||
      !Number.isFinite(splats[o + 5]) || !Number.isFinite(splats[o + 6]) ||
      !Number.isFinite(splats[o + 7])
    ) {
      throw new Error(`splats.bin contains non-finite value at splat index ${i}`);
    }
    if (x < sMinX) sMinX = x;
    if (x > sMaxX) sMaxX = x;
    if (y < sMinY) sMinY = y;
    if (y > sMaxY) sMaxY = y;
    if (z < sMinZ) sMinZ = z;
    if (z > sMaxZ) sMaxZ = z;
  }

  const bounds = modelJson.bounds_m || {
    minX: roundN(sMinX, 3),
    maxX: roundN(sMaxX, 3),
    minY: roundN(sMinY, 3),
    maxY: roundN(sMaxY, 3),
    minZ: roundN(sMinZ, 3),
    maxZ: roundN(sMaxZ, 3),
  };
  for (const k of ['minX', 'maxX', 'minY', 'maxY', 'minZ', 'maxZ']) {
    if (!Number.isFinite(bounds[k])) {
      throw new Error(`model.json bounds_m.${k} is missing or non-finite`);
    }
  }

  const sensorHeightM = Number.isFinite(modelJson.sensor_height_m)
    ? Number(modelJson.sensor_height_m)
    : 1.25;
  const voxelSizeM = Number.isFinite(modelJson.voxel_size_m)
    ? Number(modelJson.voxel_size_m)
    : 0.1;

  const rawPoses = parsePosesCsv(posesPath);
  const zBase = median(rawPoses.map((p) => p.z - sensorHeightM));

  // 2. Build metric navigation grid (heights, slopesDeg, validCells)
  const grid = chooseGridSpec(bounds, stepOverride);
  const { rows, cols, minX, minY, stepX, stepY } = grid;
  const cellCount = rows * cols;

  // Build spatial hash of densely sampled trajectory points for fast exact corridor distance
  const trajDensePts = [];
  for (let i = 0; i < rawPoses.length; i++) {
    const a = rawPoses[i];
    if (i === 0) {
      trajDensePts.push({ x: a.x, y: a.y, floorZ: a.z - sensorHeightM });
      continue;
    }
    const prev = rawPoses[i - 1];
    const segLen = Math.hypot(a.x - prev.x, a.y - prev.y);
    const steps = Math.max(1, Math.ceil(segLen / (stepX * 0.45)));
    for (let s = 1; s <= steps; s++) {
      const w = s / steps;
      trajDensePts.push({
        x: prev.x + (a.x - prev.x) * w,
        y: prev.y + (a.y - prev.y) * w,
        floorZ: prev.z + (a.z - prev.z) * w - sensorHeightM,
      });
    }
  }

  const bucketSize = 2.0;
  const trajBuckets = new Map();
  for (let i = 0; i < trajDensePts.length; i++) {
    const p = trajDensePts[i];
    const bx = Math.floor(p.x / bucketSize);
    const by = Math.floor(p.y / bucketSize);
    const key = `${bx},${by}`;
    let list = trajBuckets.get(key);
    if (!list) {
      list = [];
      trajBuckets.set(key, list);
    }
    list.push(p);
  }

  const trajDist = new Float32Array(cellCount).fill(999);
  const trajFloorSum = new Float32Array(cellCount);
  const trajFloorCnt = new Uint32Array(cellCount);

  // Rasterize trajectory floor & exact distance in a 14m neighborhood around trajectory
  const searchBuckets = Math.ceil(14.0 / bucketSize);
  for (let r = 0; r < rows; r++) {
    const cy = minY + r * stepY;
    const by0 = Math.floor(cy / bucketSize);
    for (let c = 0; c < cols; c++) {
      const cx = minX + c * stepX;
      const bx0 = Math.floor(cx / bucketSize);
      const idx = r * cols + c;
      let bestSq = 999 * 999;

      // Expand rings from 0..searchBuckets; stop early once we found points inside inner ring
      for (let ring = 0; ring <= searchBuckets; ring++) {
        if (ring > 1 && bestSq <= ((ring - 1) * bucketSize) ** 2) break;
        for (let dy = -ring; dy <= ring; dy++) {
          for (let dx = -ring; dx <= ring; dx++) {
            if (ring > 0 && Math.abs(dx) < ring && Math.abs(dy) < ring) continue;
            const list = trajBuckets.get(`${bx0 + dx},${by0 + dy}`);
            if (!list) continue;
            for (let k = 0; k < list.length; k++) {
              const p = list[k];
              const ddx = cx - p.x;
              const ddy = cy - p.y;
              const d2 = ddx * ddx + ddy * ddy;
              if (d2 < bestSq) bestSq = d2;
              if (d2 <= 1.25 * 1.25) {
                trajFloorSum[idx] += p.floorZ;
                trajFloorCnt[idx]++;
              }
            }
          }
        }
      }
      trajDist[idx] = Math.sqrt(bestSq);
    }
  }

  // Bin splats into ground-band samples and robot-body obstacle-band hits (0.28m..2.65m above ground)
  // Overhead substation busbars/gantries (>2.65m) are intentionally excluded from obstacle-band hits!
  const MAX_GROUND_SAMPLES = 16;
  const groundSamples = new Array(cellCount);
  const groundCnt = new Uint32Array(cellCount);
  const obsCount = new Uint32Array(cellCount);
  const obsMaxZ = new Float32Array(cellCount).fill(-1e9);
  const obsRSum = new Float32Array(cellCount);
  const obsGSum = new Float32Array(cellCount);
  const obsBSum = new Float32Array(cellCount);

  for (let i = 0; i < actualSplatCount; i++) {
    const o = i * 8;
    const x = splats[o];
    const y = splats[o + 1];
    const z = splats[o + 2];
    const c = Math.round((x - minX) / stepX);
    const r = Math.round((y - minY) / stepY);
    if (c < 0 || c >= cols || r < 0 || r >= rows) continue;
    const idx = r * cols + c;
    const zRef = trajFloorCnt[idx] > 0 ? trajFloorSum[idx] / trajFloorCnt[idx] : zBase;

    if (z >= zRef - 1.25 && z <= zRef + 0.35) {
      groundCnt[idx]++;
      let arr = groundSamples[idx];
      if (!arr) {
        arr = [z];
        groundSamples[idx] = arr;
      } else if (arr.length < MAX_GROUND_SAMPLES) {
        arr.push(z);
      } else if (groundCnt[idx] % 3 === 0) {
        arr[groundCnt[idx] % MAX_GROUND_SAMPLES] = z;
      }
    } else if (z >= zRef + 0.28 && z <= zRef + 2.65) {
      obsCount[idx]++;
      if (z > obsMaxZ[idx]) obsMaxZ[idx] = z;
      obsRSum[idx] += splats[o + 4];
      obsGSum[idx] += splats[o + 5];
      obsBSum[idx] += splats[o + 6];
    }
  }

  // Construct heights array with trajectory + ground splat fusion and diffusion fill
  const heights = new Float32Array(cellCount);
  const knownHeight = new Uint8Array(cellCount);
  for (let i = 0; i < cellCount; i++) {
    const hasTraj = trajFloorCnt[i] > 0;
    const trajZ = hasTraj ? trajFloorSum[i] / trajFloorCnt[i] : zBase;
    const gArr = groundSamples[i];
    if (gArr && gArr.length > 0) {
      gArr.sort((a, b) => a - b);
      const lowZ = percentileSorted(gArr, 0.2);
      heights[i] = hasTraj ? clamp(lowZ, trajZ - 0.3, trajZ + 0.25) : lowZ;
      knownHeight[i] = 1;
    } else if (hasTraj) {
      heights[i] = trajZ;
      knownHeight[i] = 1;
    } else {
      heights[i] = zBase;
    }
  }

  // Multi-pass neighbor diffusion for cells with no direct ground observation
  for (let iter = 0; iter < 14; iter++) {
    let filledAny = false;
    const nextH = new Float32Array(heights);
    const nextK = new Uint8Array(knownHeight);
    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        const idx = r * cols + c;
        if (knownHeight[idx]) continue;
        let sum = 0;
        let cnt = 0;
        if (r > 0 && knownHeight[idx - cols]) { sum += heights[idx - cols]; cnt++; }
        if (r < rows - 1 && knownHeight[idx + cols]) { sum += heights[idx + cols]; cnt++; }
        if (c > 0 && knownHeight[idx - 1]) { sum += heights[idx - 1]; cnt++; }
        if (c < cols - 1 && knownHeight[idx + 1]) { sum += heights[idx + 1]; cnt++; }
        if (cnt > 0) {
          nextH[idx] = sum / cnt;
          nextK[idx] = 1;
          filledAny = true;
        }
      }
    }
    heights.set(nextH);
    knownHeight.set(nextK);
    if (!filledAny) break;
  }

  // Compute slopesDeg via central finite differences
  const slopesDeg = new Float32Array(cellCount);
  for (let r = 0; r < rows; r++) {
    const r0 = Math.max(0, r - 1);
    const r1 = Math.min(rows - 1, r + 1);
    for (let c = 0; c < cols; c++) {
      const c0 = Math.max(0, c - 1);
      const c1 = Math.min(cols - 1, c + 1);
      const dzdx = (heights[r * cols + c1] - heights[r * cols + c0]) / Math.max(1e-4, (c1 - c0) * stepX);
      const dzdy = (heights[r1 * cols + c] - heights[r0 * cols + c]) / Math.max(1e-4, (r1 - r0) * stepY);
      slopesDeg[r * cols + c] = (Math.atan(Math.hypot(dzdx, dzdy)) * 180) / Math.PI;
    }
  }

  // Adaptive obstacle-band hit threshold
  let obsOccupiedCells = 0;
  let obsTotalHits = 0;
  for (let i = 0; i < cellCount; i++) {
    if (obsCount[i] > 0) {
      obsOccupiedCells++;
      obsTotalHits += obsCount[i];
    }
  }
  const avgObsHits = obsOccupiedCells > 0 ? obsTotalHits / obsOccupiedCells : 4;
  const obsThresh = Math.max(3, Math.min(12, Math.round(avgObsHits * 0.45)));

  // Walkable mask: core walked corridor + connected obstacle-free adjacent aisles
  const validCells = new Uint8Array(cellCount);
  const corridorRadiusM = Math.max(0.95, stepX * 1.9);
  const bfsQueue = [];
  for (let i = 0; i < cellCount; i++) {
    if (trajDist[i] <= corridorRadiusM) {
      validCells[i] = 1;
      bfsQueue.push(i);
    }
  }

  let qHead = 0;
  while (qHead < bfsQueue.length) {
    const idx = bfsQueue[qHead++];
    const r = Math.floor(idx / cols);
    const c = idx % cols;
    const neighbors = [
      r > 0 ? idx - cols : -1,
      r < rows - 1 ? idx + cols : -1,
      c > 0 ? idx - 1 : -1,
      c < cols - 1 ? idx + 1 : -1,
    ];
    for (const ni of neighbors) {
      if (ni < 0 || validCells[ni]) continue;
      if (
        trajDist[ni] <= 3.2 &&
        groundCnt[ni] >= 1 &&
        slopesDeg[ni] <= 20 &&
        obsCount[ni] < Math.max(2, Math.floor(obsThresh * 0.5))
      ) {
        validCells[ni] = 1;
        bfsQueue.push(ni);
      }
    }
  }

  // 3. Build resampled trajectory & 12 measured-corridor routes
  const { samples, totalLength, totalDuration } = buildTrajectorySamples(
    rawPoses,
    sensorHeightM,
    grid,
    heights
  );
  const routes = buildCorridorRoutes(samples);

  // Ensure every waypoint cell along all routes is marked walkable
  for (const rt of routes) {
    for (const [px, py] of rt.path_xy_m) {
      const c = clamp(Math.round((px - minX) / stepX), 0, cols - 1);
      const r = clamp(Math.round((py - minY) / stepY), 0, rows - 1);
      validCells[r * cols + c] = 1;
    }
  }

  // 4. Extract physical equipment obstacles flanking corridors (strictly clear of trajectory & routes)
  const obsRadius = roundN(clamp(stepX * 0.62, 0.28, 0.52), 3);
  const minTrajClearanceM = Math.max(1.25, obsRadius * 1.25 + 0.72);
  const minRouteClearanceM = obsRadius * 1.25 + 0.58; // > OBB corner + Hunter/Go2 radius + margin

  const obsCandidates = [];
  for (let r = 0; r < rows; r++) {
    const cy = minY + r * stepY;
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      if (validCells[idx] === 1) continue;
      if (obsCount[idx] < obsThresh) continue;
      const td = trajDist[idx];
      if (td < minTrajClearanceM || td > 14.0) continue;

      const cx = minX + c * stepX;
      const hRel = clamp(obsMaxZ[idx] - heights[idx], 0.65, 2.4);
      // Prioritize equipment flanking the corridor (1.3m..6.5m) with strong point density
      const proximityWeight = td <= 6.5 ? 2.2 : 1.0;
      const score = obsCount[idx] * proximityWeight / (1 + 0.12 * td);
      obsCandidates.push({ idx, x: cx, y: cy, z: heights[idx], hRel, score });
    }
  }
  obsCandidates.sort((a, b) => b.score - a.score);

  const MAX_OBSTACLES = 160;
  const minSpacingSq = Math.max(1.05, stepX * 2.05) ** 2;
  const obstacles = [];

  for (const cand of obsCandidates) {
    if (obstacles.length >= MAX_OBSTACLES) break;

    let tooCloseObs = false;
    for (let i = 0; i < obstacles.length; i++) {
      const dx = cand.x - obstacles[i].x;
      const dy = cand.y - obstacles[i].y;
      if (dx * dx + dy * dy < minSpacingSq) {
        tooCloseObs = true;
        break;
      }
    }
    if (tooCloseObs) continue;

    // Exact clearance check against EVERY route polyline segment (guarantees zero equipment penetration)
    let blocksRoute = false;
    for (let rIdx = 0; rIdx < routes.length && !blocksRoute; rIdx++) {
      const poly = routes[rIdx].path_xy_m;
      for (let j = 1; j < poly.length; j++) {
        const d = distPointToSegmentXY(
          cand.x,
          cand.y,
          poly[j - 1][0],
          poly[j - 1][1],
          poly[j][0],
          poly[j][1]
        );
        if (d < minRouteClearanceM) {
          blocksRoute = true;
          break;
        }
      }
    }
    if (blocksRoute) continue;

    const cnt = obsCount[cand.idx];
    const rCol = Math.round(clamp(obsRSum[cand.idx] / cnt, 0, 1) * 255);
    const gCol = Math.round(clamp(obsGSum[cand.idx] / cnt, 0, 1) * 255);
    const bCol = Math.round(clamp(obsBSum[cand.idx] / cnt, 0, 1) * 255);

    obstacles.push({
      x: roundN(cand.x, 3),
      y: roundN(cand.y, 3),
      z: roundN(cand.z, 3),
      radius: obsRadius,
      height_m: roundN(cand.hRel, 3),
      kind: cand.hRel >= 1.35 ? 'barrier_wall' : 'rigid_entity',
      color_rgb: [rCol, gCol, bCol],
    });
  }

  let validCellCount = 0;
  for (let i = 0; i < cellCount; i++) {
    if (validCells[i] === 1) validCellCount++;
  }
  const validAreaM2 = roundN(validCellCount * stepX * stepY, 2);

  // 5. Assemble meta.json with outdoor defaults (mesh default, ceiling clip off, adapted overview camera)
  const extentX = roundN(bounds.maxX - bounds.minX, 2);
  const extentY = roundN(bounds.maxY - bounds.minY, 2);
  const extentZ = roundN(bounds.maxZ - bounds.minZ, 2);
  const centerX = 0.5 * (bounds.minX + bounds.maxX);
  const centerY = 0.5 * (bounds.minY + bounds.maxY);
  const maxSpan = Math.max(extentX, extentY);

  const defaultCamera = {
    eye: [
      roundN(centerX - maxSpan * 0.46, 2),
      roundN(centerY - maxSpan * 0.54, 2),
      roundN(zBase + clamp(maxSpan * 0.36, 16, 46), 2),
    ],
    target: [
      roundN(centerX, 2),
      roundN(centerY, 2),
      roundN(zBase + clamp(extentZ * 0.14, 1.5, 4.5), 2),
    ],
  };

  const meshTriangles = Number.isFinite(modelJson.mesh_triangles)
    ? Number(modelJson.mesh_triangles)
    : meshStats.triangles;

  const meta = {
    scene_id: sceneId,
    label: modelJson.label || '变电站实测 1124',
    short_name: modelJson.short_name || '变电站实测 1124',
    source_dir: modelJson.source_dir || 'kosmo1124',
    source_kind: modelJson.source_kind || 'GLB',
    device_model: modelJson.device_model || 'Kosmo-LiDAR',
    scan_start: modelJson.scan_start || '2026-11-24T14:22:22+08:00',
    scan_end: modelJson.scan_end || '2026-11-24T14:30:00+08:00',
    duration: modelJson.duration || formatDuration(totalDuration),
    image_num: Number.isFinite(modelJson.image_num) ? Number(modelJson.image_num) : 0,
    raw_points: Number.isFinite(modelJson.raw_points) ? Number(modelJson.raw_points) : actualSplatCount,
    splat_count: actualSplatCount,
    voxel_size_m: roundN(voxelSizeM, 4),
    visual_mode: 'mesh',
    default_visual_mode: 'mesh',
    visual_file: 'splats.bin',
    upgrade_3dgs_file: 'gaussians_3dgs.bin',
    has_3dgs: false,
    has_mesh: true,
    mesh_file: 'mesh.glb',
    mesh_triangles: meshTriangles,
    is_outdoor: true,
    floor_z: roundN(zBase, 3),
    default_camera: defaultCamera,
    bounds_m: {
      minX: roundN(bounds.minX, 3),
      maxX: roundN(bounds.maxX, 3),
      minY: roundN(bounds.minY, 3),
      maxY: roundN(bounds.maxY, 3),
      minZ: roundN(bounds.minZ, 3),
      maxZ: roundN(bounds.maxZ, 3),
    },
    extent_m: [extentX, extentY, extentZ],
    valid_area_m2: validAreaM2,
    ceiling_clip_z: roundN(bounds.maxZ, 2),
    default_ceiling_clip: false,
    sensor_height_m: roundN(sensorHeightM, 3),
    grid,
    obstacle_count: obstacles.length,
    route_count: routes.length,
    trajectory_length_m: roundN(totalLength, 2),
    trajectory_duration_s: roundN(totalDuration, 1),
    ...(modelJson.origin_shift ? { origin_shift: modelJson.origin_shift } : {}),
  };

  // Pack grid.bin: [heights Float32][slopesDeg Float32][validCells Uint8]
  const gridBuf = Buffer.allocUnsafe(cellCount * 9);
  Buffer.from(heights.buffer, heights.byteOffset, cellCount * 4).copy(gridBuf, 0);
  Buffer.from(slopesDeg.buffer, slopesDeg.byteOffset, cellCount * 4).copy(gridBuf, cellCount * 4);
  Buffer.from(validCells.buffer, validCells.byteOffset, cellCount).copy(gridBuf, cellCount * 8);

  const trajectoryDoc = {
    scene_id: sceneId,
    total_length_m: roundN(totalLength, 2),
    sensor_height_m: roundN(sensorHeightM, 3),
    trajectory: samples,
    routes,
  };

  const obstaclesDoc = {
    scene_id: sceneId,
    obstacles,
  };

  const outSceneDir = path.join(outRoot, sceneId);
  const catalogPath = path.join(outRoot, 'catalog.json');

  if (!dryRun) {
    mkdirSync(outSceneDir, { recursive: true });
    copyFileSync(meshPath, path.join(outSceneDir, 'mesh.glb'));
    copyFileSync(splatsPath, path.join(outSceneDir, 'splats.bin'));
    copyFileSync(previewPath, path.join(outSceneDir, 'preview.jpg'));

    writeFileSync(path.join(outSceneDir, 'meta.json'), JSON.stringify(meta, null, 2) + '\n', 'utf8');
    writeFileSync(path.join(outSceneDir, 'grid.bin'), gridBuf);
    writeFileSync(path.join(outSceneDir, 'obstacles.json'), JSON.stringify(obstaclesDoc) + '\n', 'utf8');
    writeFileSync(path.join(outSceneDir, 'trajectory.json'), JSON.stringify(trajectoryDoc) + '\n', 'utf8');

    // Update catalog.json (preserve existing scenes, upsert indoor_kosmo1124)
    let catalog = { version: 'v1', device: 'SWLS-H70', scenes: [] };
    if (existsSync(catalogPath)) {
      catalog = JSON.parse(readFileSync(catalogPath, 'utf8'));
      if (!Array.isArray(catalog.scenes)) catalog.scenes = [];
    }
    const existingIdx = catalog.scenes.findIndex((s) => s.scene_id === sceneId);
    if (existingIdx >= 0) {
      catalog.scenes[existingIdx] = meta;
    } else {
      catalog.scenes.push(meta);
    }
    writeFileSync(catalogPath, JSON.stringify(catalog, null, 2) + '\n', 'utf8');
  }

  return {
    meta,
    meshStats,
    validCellCount,
    obstacleCount: obstacles.length,
    routeCount: routes.length,
    sampleCount: samples.length,
    gridBytes: gridBuf.byteLength,
    outSceneDir,
    catalogPath,
  };
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const opts = parseArgs(process.argv.slice(2));
  const res = importKosmo1124(opts);
  console.log(
    [
      `[importKosmo1124] ${opts.dryRun ? 'DRY-RUN OK' : 'IMPORTED'} -> ${res.outSceneDir}`,
      `  mesh.glb: ${(res.meshStats.byteLength / 1024 / 1024).toFixed(2)} MB, ${res.meshStats.vertices.toLocaleString()} verts, ${res.meta.mesh_triangles.toLocaleString()} tris (color=${res.meshStats.hasColor}, normal=${res.meshStats.hasNormal})`,
      `  splats.bin: ${res.meta.splat_count.toLocaleString()} splats`,
      `  grid.bin: ${res.meta.grid.rows}x${res.meta.grid.cols} (step=${res.meta.grid.stepX}m, ${res.validCellCount} walkable cells = ${res.meta.valid_area_m2} m^2, ${(res.gridBytes / 1024).toFixed(1)} KB)`,
      `  obstacles.json: ${res.obstacleCount} corridor-flanking obstacles`,
      `  trajectory.json: ${res.sampleCount} poses (${res.meta.trajectory_length_m}m, ${res.meta.trajectory_duration_s}s), ${res.routeCount} routes (dev/protection/confirm)`,
      `  defaults: visual_mode=${res.meta.default_visual_mode}, ceiling_clip=${res.meta.default_ceiling_clip}, is_outdoor=${res.meta.is_outdoor}`,
    ].join('\n')
  );
}
