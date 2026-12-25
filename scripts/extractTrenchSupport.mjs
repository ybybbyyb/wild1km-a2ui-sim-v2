#!/usr/bin/env node
/**
 * Real-geometry extraction, alignment audit, optional precise polygon-difference
 * windowing, 0.05m multi-layer support-field generation, and controlled scenario
 * anchoring for Kosmo1124 Duct v7 trench physics candidate.
 *
 * Strictly zero hardcoded trench dimensions or coordinates:
 * - Reads registered Z-up trench GLB and registration_record.json from reports/
 * - Audits visual=solid (solid.glb) independently from mesh.glb
 * - Extracts OPEN_TRENCH, COVER_PLATE, TRENCH_WALL, SOLID_GROUND, OBSTACLE_HIGH, UNKNOWN
 * - Performs precise triangle clipping ONLY if solid.glb spans over OPEN_TRENCH
 * - Fails closed (verificationPassed=false, exit 1) on any ambiguity or missing asset
 */
import {
  existsSync,
  mkdirSync,
  readdirSync,
  readFileSync,
  statSync,
  writeFileSync,
} from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import { MeshoptDecoder } from 'three/examples/jsm/libs/meshopt_decoder.module.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const REPORTS_DIR = path.join(ROOT, 'reports');
const OUT_REPORT_DIR = path.join(REPORTS_DIR, 'kosmo1124_trench_physics');
const SCAN_DIR = path.join(ROOT, 'public', 'assets', 'indoor-scans', 'indoor_kosmo1124');
const PATCH_DIR = path.join(SCAN_DIR, 'trench_candidate');

const SURFACE_CLASS = {
  UNKNOWN: 0,
  SOLID_GROUND: 1,
  COVER_PLATE: 2,
  OPEN_TRENCH: 3,
  TRENCH_WALL: 4,
  OBSTACLE_HIGH: 5,
};

const STEP_M = 0.05;
const HASH_CELL_M = 0.25;
const ROI_PAD_M = 3.0;
const GO2_COLLISION_RADIUS_M = 0.25; // Go2 0.50m * 0.5 small3dgs scale

function roundN(v, digits = 4) {
  if (!Number.isFinite(v)) return null;
  const f = 10 ** digits;
  return Math.round(v * f) / f;
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function walkFiles(dir, result = []) {
  if (!existsSync(dir)) return result;
  for (const entry of readdirSync(dir, { withFileTypes: true })) {
    if (entry.name === 'rollback' || entry.name === 'node_modules' || entry.name === '.git') {
      continue;
    }
    const full = path.join(dir, entry.name);
    if (entry.isDirectory()) {
      walkFiles(full, result);
    } else if (entry.isFile()) {
      result.push(full);
    }
  }
  return result;
}

function findRequiredAssets() {
  const reportFiles = walkFiles(REPORTS_DIR);
  const regCandidates = [
    path.join(REPORTS_DIR, 'registration_record.json'),
    path.join(OUT_REPORT_DIR, 'registration_record.json'),
    ...reportFiles.filter((f) => path.basename(f) === 'registration_record.json'),
  ];
  const regPath = regCandidates.find((p) => existsSync(p) && statSync(p).size > 0);
  if (!regPath) {
    throw new Error('Missing registration_record.json under reports/');
  }

  const glbFiles = reportFiles.filter((f) => f.toLowerCase().endsWith('.glb'));
  const zupGlb =
    glbFiles.find((f) => /registered_zup/i.test(path.basename(f))) ||
    glbFiles.find(
      (f) => /trench/i.test(path.basename(f)) && !/standalone_yup/i.test(path.basename(f))
    );
  if (!zupGlb || !existsSync(zupGlb) || statSync(zupGlb).size <= 0) {
    throw new Error(
      `Missing registered Z-up trench GLB under reports/ (found: ${glbFiles.map((f) => path.relative(ROOT, f)).join(', ') || 'none'})`
    );
  }

  const requiredScan = [
    'solid.glb',
    'mesh.glb',
    'grid.bin',
    'walk.bin',
    'meta.json',
    'trajectory.json',
    'obstacles.json',
  ];
  for (const name of requiredScan) {
    const full = path.join(SCAN_DIR, name);
    if (!existsSync(full) || statSync(full).size <= 0) {
      throw new Error(`Missing or empty baseline asset: ${path.relative(ROOT, full)}`);
    }
  }

  return { regPath, trenchGlbPath: zupGlb };
}

async function parseGlbScene(glbPath) {
  if (MeshoptDecoder.ready) {
    await MeshoptDecoder.ready;
  }
  const buf = readFileSync(glbPath);
  const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
  const gltf = await new GLTFLoader().setMeshoptDecoder(MeshoptDecoder).parseAsync(ab, '');
  gltf.scene.updateMatrixWorld(true);
  return gltf;
}

function classifyTrenchNodeRole(nodePath) {
  const s = nodePath.toLowerCase();
  if (/chequers/.test(s)) return 'cover_chequers';
  if (/webs/.test(s)) return 'cover_webs';
  if (/guards/.test(s)) return 'cover_guards';
  if (/plate/.test(s) || /crossover/.test(s)) return 'cover_plate';
  if (/side\s*pit.*base/.test(s)) return 'side_pit_base';
  if (/side\s*pit.*head/.test(s)) return 'side_pit_head';
  if (/bottom/.test(s)) return 'bottom';
  if (/walls/.test(s)) return 'walls';
  if (/cable\s*supports/.test(s)) return 'cable_supports';
  return 'other';
}

function getNodeAncestorPath(obj) {
  const names = [];
  let cur = obj;
  while (cur) {
    if (cur.name) names.push(cur.name);
    cur = cur.parent;
  }
  return names.reverse().join(' > ');
}

function extractTrianglesFromScene(scene, opts = {}) {
  const filterBBox = opts.filterBBox || null;
  const classifyRole = Boolean(opts.classifyRole);
  const tris = [];
  const roleStats = {};
  const meshRecords = [];

  const va = new THREE.Vector3();
  const vb = new THREE.Vector3();
  const vc = new THREE.Vector3();
  const e1 = new THREE.Vector3();
  const e2 = new THREE.Vector3();
  const fn = new THREE.Vector3();

  scene.traverse((obj) => {
    if (!obj.isMesh || !obj.geometry?.attributes?.position) return;
    const geo = obj.geometry;
    const pos = geo.attributes.position;
    const idxAttr = geo.index;
    const triCount = idxAttr ? Math.floor(idxAttr.count / 3) : Math.floor(pos.count / 3);
    const nodePath = getNodeAncestorPath(obj);
    const role = classifyRole ? classifyTrenchNodeRole(nodePath) : 'scene';
    const mw = obj.matrixWorld;

    let meshIndex = meshRecords.length;
    meshRecords.push({
      meshIndex,
      meshObj: obj,
      name: obj.name || nodePath,
      triCount,
    });

    if (classifyRole && !roleStats[role]) {
      roleStats[role] = {
        triangles: 0,
        minX: Infinity,
        maxX: -Infinity,
        minY: Infinity,
        maxY: -Infinity,
        minZ: Infinity,
        maxZ: -Infinity,
        nodePaths: new Set(),
      };
    }
    if (classifyRole) {
      roleStats[role].nodePaths.add(nodePath || obj.name || 'unnamed');
    }

    for (let t = 0; t < triCount; t++) {
      const i0 = idxAttr ? idxAttr.getX(t * 3) : t * 3;
      const i1 = idxAttr ? idxAttr.getX(t * 3 + 1) : t * 3 + 1;
      const i2 = idxAttr ? idxAttr.getX(t * 3 + 2) : t * 3 + 2;

      va.fromBufferAttribute(pos, i0).applyMatrix4(mw);
      vb.fromBufferAttribute(pos, i1).applyMatrix4(mw);
      vc.fromBufferAttribute(pos, i2).applyMatrix4(mw);

      const minX = Math.min(va.x, vb.x, vc.x);
      const maxX = Math.max(va.x, vb.x, vc.x);
      const minY = Math.min(va.y, vb.y, vc.y);
      const maxY = Math.max(va.y, vb.y, vc.y);
      const minZ = Math.min(va.z, vb.z, vc.z);
      const maxZ = Math.max(va.z, vb.z, vc.z);

      if (classifyRole) {
        const rs = roleStats[role];
        rs.triangles++;
        if (minX < rs.minX) rs.minX = minX;
        if (maxX > rs.maxX) rs.maxX = maxX;
        if (minY < rs.minY) rs.minY = minY;
        if (maxY > rs.maxY) rs.maxY = maxY;
        if (minZ < rs.minZ) rs.minZ = minZ;
        if (maxZ > rs.maxZ) rs.maxZ = maxZ;
      }

      if (filterBBox) {
        if (
          maxX < filterBBox.minX ||
          minX > filterBBox.maxX ||
          maxY < filterBBox.minY ||
          minY > filterBBox.maxY
        ) {
          continue;
        }
      }

      e1.subVectors(vb, va);
      e2.subVectors(vc, va);
      fn.crossVectors(e1, e2);
      const len = fn.length();
      if (len > 1e-10) fn.divideScalar(len);
      else fn.set(0, 0, 1);

      tris.push({
        ax: va.x,
        ay: va.y,
        az: va.z,
        bx: vb.x,
        by: vb.y,
        bz: vb.z,
        cx: vc.x,
        cy: vc.y,
        cz: vc.z,
        minX,
        maxX,
        minY,
        maxY,
        minZ,
        maxZ,
        nx: fn.x,
        ny: fn.y,
        nz: fn.z,
        role,
        meshIndex,
        triIndex: t,
        i0,
        i1,
        i2,
      });
    }
  });

  const formattedStats = {};
  for (const [k, s] of Object.entries(roleStats)) {
    formattedStats[k] = {
      triangles: s.triangles,
      bounds: {
        minX: roundN(s.minX),
        maxX: roundN(s.maxX),
        minY: roundN(s.minY),
        maxY: roundN(s.maxY),
        minZ: roundN(s.minZ),
        maxZ: roundN(s.maxZ),
      },
      nodePaths: Array.from(s.nodePaths),
    };
  }

  return { tris, roleStats: formattedStats, meshRecords };
}

function buildSpatialHash(tris, cellSize = HASH_CELL_M) {
  const buckets = new Map();
  for (let i = 0; i < tris.length; i++) {
    const t = tris[i];
    const c0 = Math.floor(t.minX / cellSize);
    const c1 = Math.floor(t.maxX / cellSize);
    const r0 = Math.floor(t.minY / cellSize);
    const r1 = Math.floor(t.maxY / cellSize);
    for (let r = r0; r <= r1; r++) {
      for (let c = c0; c <= c1; c++) {
        const key = `${c},${r}`;
        let list = buckets.get(key);
        if (!list) {
          list = [];
          buckets.set(key, list);
        }
        list.push(i);
      }
    }
  }
  return { tris, buckets, cellSize };
}

function queryVerticalHits(index, px, py) {
  const c = Math.floor(px / index.cellSize);
  const r = Math.floor(py / index.cellSize);
  const list = index.buckets.get(`${c},${r}`);
  if (!list) return [];
  const hits = [];
  for (let k = 0; k < list.length; k++) {
    const tri = index.tris[list[k]];
    if (
      px < tri.minX - 1e-4 ||
      px > tri.maxX + 1e-4 ||
      py < tri.minY - 1e-4 ||
      py > tri.maxY + 1e-4
    ) {
      continue;
    }
    const det = (tri.by - tri.cy) * (tri.ax - tri.cx) + (tri.cx - tri.bx) * (tri.ay - tri.cy);
    if (Math.abs(det) < 1e-10) continue;
    const u = ((tri.by - tri.cy) * (px - tri.cx) + (tri.cx - tri.bx) * (py - tri.cy)) / det;
    const v = ((tri.cy - tri.ay) * (px - tri.cx) + (tri.ax - tri.cx) * (py - tri.cy)) / det;
    const w = 1 - u - v;
    if (u >= -1e-4 && v >= -1e-4 && w >= -1e-4) {
      const z = u * tri.az + v * tri.bz + w * tri.cz;
      hits.push({ z, tri });
    }
  }
  return hits;
}

function distPointToSeg2D(px, py, ax, ay, bx, by) {
  const dx = bx - ax;
  const dy = by - ay;
  const l2 = dx * dx + dy * dy;
  if (l2 <= 1e-12) return Math.hypot(px - ax, py - ay);
  const t = clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0, 1);
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

function queryNearVerticalWallOrObstacle(index, px, py, radiusM, zLo, zHi) {
  const c0 = Math.floor((px - radiusM) / index.cellSize);
  const c1 = Math.floor((px + radiusM) / index.cellSize);
  const r0 = Math.floor((py - radiusM) / index.cellSize);
  const r1 = Math.floor((py + radiusM) / index.cellSize);
  const seen = new Set();
  for (let r = r0; r <= r1; r++) {
    for (let c = c0; c <= c1; c++) {
      const list = index.buckets.get(`${c},${r}`);
      if (!list) continue;
      for (let k = 0; k < list.length; k++) {
        const idx = list[k];
        if (seen.has(idx)) continue;
        seen.add(idx);
        const tri = index.tris[idx];
        if (tri.maxZ < zLo || tri.minZ > zHi) continue;
        if (Math.abs(tri.nz) >= 0.45) continue;
        const d = Math.min(
          distPointToSeg2D(px, py, tri.ax, tri.ay, tri.bx, tri.by),
          distPointToSeg2D(px, py, tri.bx, tri.by, tri.cx, tri.cy),
          distPointToSeg2D(px, py, tri.cx, tri.cy, tri.ax, tri.ay)
        );
        if (d <= radiusM) return tri;
      }
    }
  }
  return null;
}

function median(values) {
  if (!values.length) return NaN;
  const s = [...values].sort((a, b) => a - b);
  const m = Math.floor(s.length / 2);
  return s.length % 2 === 1 ? s[m] : 0.5 * (s[m - 1] + s[m]);
}

function percentile(values, q) {
  if (!values.length) return NaN;
  const s = [...values].sort((a, b) => a - b);
  return s[clamp(Math.floor((s.length - 1) * q), 0, s.length - 1)];
}

function orientNormalUp(tri) {
  if (tri.nz < 0) return [-tri.nx, -tri.ny, -tri.nz];
  return [tri.nx, tri.ny, tri.nz];
}

function pickBestHorizontalHit(hits, minNzAbs = 0.55) {
  const horiz = hits.filter((h) => Math.abs(h.tri.nz) >= minNzAbs);
  if (!horiz.length) return null;
  const upward = horiz.filter((h) => h.tri.nz >= minNzAbs);
  const pool = upward.length ? upward : horiz;
  let best = pool[0];
  for (let i = 1; i < pool.length; i++) {
    if (pool[i].z > best.z) best = pool[i];
  }
  return best;
}

/**
 * Exact maximal-rectangle decomposition of OPEN_TRENCH cells for precise windowing.
 */
function buildOpenWindowRectangles(rows, cols, minX, minY, stepM, surfaceClass) {
  const runsByRow = [];
  for (let r = 0; r < rows; r++) {
    const rowRuns = [];
    let c = 0;
    while (c < cols) {
      if (surfaceClass[r * cols + c] === SURFACE_CLASS.OPEN_TRENCH) {
        const c0 = c;
        while (c < cols && surfaceClass[r * cols + c] === SURFACE_CLASS.OPEN_TRENCH) c++;
        rowRuns.push({ r0: r, r1: r, c0, c1: c - 1 });
      } else {
        c++;
      }
    }
    runsByRow.push(rowRuns);
  }

  const active = new Map();
  const merged = [];
  for (let r = 0; r < rows; r++) {
    const nextActive = new Map();
    for (const run of runsByRow[r]) {
      const key = `${run.c0}:${run.c1}`;
      const prev = active.get(key);
      if (prev) {
        prev.r1 = r;
        nextActive.set(key, prev);
      } else {
        nextActive.set(key, run);
      }
    }
    for (const [k, rect] of active.entries()) {
      if (!nextActive.has(k)) merged.push(rect);
    }
    active.clear();
    for (const [k, v] of nextActive.entries()) active.set(k, v);
  }
  for (const rect of active.values()) merged.push(rect);

  // Trim 0.005m inward so windowing never clips trench walls or cover plates
  const trim = 0.005;
  return merged
    .map((b) => ({
      minX: roundN(minX + (b.c0 - 0.5) * stepM + trim, 4),
      maxX: roundN(minX + (b.c1 + 0.5) * stepM - trim, 4),
      minY: roundN(minY + (b.r0 - 0.5) * stepM + trim, 4),
      maxY: roundN(minY + (b.r1 + 0.5) * stepM - trim, 4),
      cellCount: (b.r1 - b.r0 + 1) * (b.c1 - b.c0 + 1),
    }))
    .filter((w) => w.maxX > w.minX + 0.02 && w.maxY > w.minY + 0.02);
}

/**
 * 2D Sutherland-Hodgman half-plane clip of a vertex polygon (attributes interpolated linearly).
 * keeps vertices with fn(v) >= -1e-6.
 */
function clipPolyHalfPlane(poly, fn) {
  if (poly.length < 3) return [];
  const out = [];
  const EPS = 1e-6;
  for (let i = 0; i < poly.length; i++) {
    const cur = poly[i];
    const nxt = poly[(i + 1) % poly.length];
    const dc = fn(cur);
    const dn = fn(nxt);
    const inCur = dc >= -EPS;
    const inNxt = dn >= -EPS;

    const interp = (a, b, da, db) => {
      const denom = da - db;
      const t = Math.abs(denom) < 1e-12 ? 0.5 : clamp(da / denom, 0, 1);
      return {
        x: a.x + (b.x - a.x) * t,
        y: a.y + (b.y - a.y) * t,
        z: a.z + (b.z - a.z) * t,
        nx: a.nx + (b.nx - a.nx) * t,
        ny: a.ny + (b.ny - a.ny) * t,
        nz: a.nz + (b.nz - a.nz) * t,
        r: a.r + (b.r - a.r) * t,
        g: a.g + (b.g - a.g) * t,
        b: a.b + (b.b - a.b) * t,
      };
    };

    if (inCur && inNxt) {
      out.push(nxt);
    } else if (inCur && !inNxt) {
      out.push(interp(cur, nxt, dc, dn));
    } else if (!inCur && inNxt) {
      out.push(interp(cur, nxt, dc, dn));
      out.push(nxt);
    }
  }
  return out;
}

function fanTriangulate(poly) {
  const tris = [];
  if (poly.length < 3) return tris;
  const p0 = poly[0];
  for (let i = 1; i < poly.length - 1; i++) {
    const p1 = poly[i];
    const p2 = poly[i + 1];
    const area2 = Math.abs((p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y));
    if (area2 > 1e-9) tris.push([p0, p1, p2]);
  }
  return tris;
}

/**
 * Subtract a 2D rectangle [wx0, wx1] x [wy0, wy1] from triangle [v0, v1, v2],
 * returning all exterior sub-triangles with interpolated position, normal, color.
 */
function subtractRectFromTriangle(triVerts, rect) {
  const xs = [triVerts[0].x, triVerts[1].x, triVerts[2].x];
  const ys = [triVerts[0].y, triVerts[1].y, triVerts[2].y];
  if (
    Math.max(...xs) <= rect.minX + 1e-6 ||
    Math.min(...xs) >= rect.maxX - 1e-6 ||
    Math.max(...ys) <= rect.minY + 1e-6 ||
    Math.min(...ys) >= rect.maxY - 1e-6
  ) {
    return [triVerts];
  }

  const keptTris = [];
  let rem = [triVerts];

  const splitKeepOutside = (halfKeepOutsideFn, halfKeepInsideFn) => {
    const nextRem = [];
    for (const t of rem) {
      const outPoly = clipPolyHalfPlane(t, halfKeepOutsideFn);
      keptTris.push(...fanTriangulate(outPoly));
      const inPoly = clipPolyHalfPlane(t, halfKeepInsideFn);
      nextRem.push(...fanTriangulate(inPoly));
    }
    rem = nextRem;
  };

  splitKeepOutside((v) => rect.minX - v.x, (v) => v.x - rect.minX);
  splitKeepOutside((v) => v.x - rect.maxX, (v) => rect.maxX - v.x);
  splitKeepOutside((v) => rect.minY - v.y, (v) => v.y - rect.minY);
  splitKeepOutside((v) => v.y - rect.maxY, (v) => rect.maxY - v.y);

  // Anything remaining in `rem` is strictly inside `rect`, so discard it.
  return keptTris;
}

/**
 * Write a standard uncompressed glTF 2.0 binary (.glb) from decoded Three.js scene
 * with clipped triangles applied only to meshes containing occluding triangles.
 */
function writeWindowedGlb(solidGltf, occludingByMesh, openWindows, outGlbPath) {
  const nodes = [];
  const meshes = [];
  const bufferViews = [];
  const accessors = [];
  const binChunks = [];
  let binOffset = 0;

  const appendTypedArray = (typedArr, target) => {
    const rawBytes = new Uint8Array(
      typedArr.buffer,
      typedArr.byteOffset,
      typedArr.byteLength
    );
    const pad = (4 - (rawBytes.byteLength % 4)) % 4;
    const bvIdx = bufferViews.length;
    bufferViews.push({
      buffer: 0,
      byteOffset: binOffset,
      byteLength: rawBytes.byteLength,
      ...(target ? { target } : {}),
    });
    binChunks.push(rawBytes);
    if (pad > 0) binChunks.push(new Uint8Array(pad));
    binOffset += rawBytes.byteLength + pad;
    return bvIdx;
  };

  const material = {
    pbrMetallicRoughness: {
      baseColorFactor: [1, 1, 1, 1],
      metallicFactor: 0.08,
      roughnessFactor: 0.78,
    },
    doubleSided: true,
  };

  let meshIdxCounter = 0;
  let totalVertsWritten = 0;
  let totalTrisWritten = 0;
  const va = new THREE.Vector3();
  const vb = new THREE.Vector3();
  const vc = new THREE.Vector3();

  solidGltf.scene.traverse((obj) => {
    if (!obj.isMesh || !obj.geometry?.attributes?.position) return;
    const geo = obj.geometry;
    const pos = geo.attributes.position;
    const norm = geo.attributes.normal;
    const col = geo.attributes.color;
    const idxAttr = geo.index;
    const triCount = idxAttr ? Math.floor(idxAttr.count / 3) : Math.floor(pos.count / 3);
    const occSet = occludingByMesh.get(meshIdxCounter);
    const mw = obj.matrixWorld;
    const invMw = mw.clone().invert();
    const nMat = new THREE.Matrix3().getNormalMatrix(mw);
    const invNMat = new THREE.Matrix3().getNormalMatrix(invMw);

    let outPos;
    let outNorm;
    let outCol;
    let outIdx;

    if (!occSet || occSet.size === 0) {
      // Preserve untouched geometry verbatim in local space
      const nVerts = pos.count;
      outPos = new Float32Array(nVerts * 3);
      outNorm = new Float32Array(nVerts * 3);
      outCol = new Float32Array(nVerts * 3);
      for (let i = 0; i < nVerts; i++) {
        outPos[i * 3] = pos.getX(i);
        outPos[i * 3 + 1] = pos.getY(i);
        outPos[i * 3 + 2] = pos.getZ(i);
        if (norm) {
          outNorm[i * 3] = norm.getX(i);
          outNorm[i * 3 + 1] = norm.getY(i);
          outNorm[i * 3 + 2] = norm.getZ(i);
        } else {
          outNorm[i * 3 + 2] = 1;
        }
        if (col) {
          outCol[i * 3] = col.getX(i);
          outCol[i * 3 + 1] = col.getY(i);
          outCol[i * 3 + 2] = col.getZ(i);
        } else {
          outCol[i * 3] = 0.8;
          outCol[i * 3 + 1] = 0.8;
          outCol[i * 3 + 2] = 0.8;
        }
      }
      if (idxAttr) {
        outIdx =
          nVerts > 65535 ? new Uint32Array(idxAttr.count) : new Uint16Array(idxAttr.count);
        for (let k = 0; k < idxAttr.count; k++) outIdx[k] = idxAttr.getX(k);
      } else {
        outIdx =
          nVerts > 65535 ? new Uint32Array(nVerts) : new Uint16Array(nVerts);
        for (let k = 0; k < nVerts; k++) outIdx[k] = k;
      }
    } else {
      const readVertWorld = (vi) => {
        va.fromBufferAttribute(pos, vi).applyMatrix4(mw);
        const n = norm
          ? new THREE.Vector3(norm.getX(vi), norm.getY(vi), norm.getZ(vi))
              .applyMatrix3(nMat)
              .normalize()
          : new THREE.Vector3(0, 0, 1);
        return {
          x: va.x,
          y: va.y,
          z: va.z,
          nx: n.x,
          ny: n.y,
          nz: n.z,
          r: col ? col.getX(vi) : 0.8,
          g: col ? col.getY(vi) : 0.8,
          b: col ? col.getZ(vi) : 0.8,
        };
      };

      const posList = [];
      const normList = [];
      const colList = [];
      const idxList = [];

      const nOrig = pos.count;
      for (let i = 0; i < nOrig; i++) {
        posList.push(pos.getX(i), pos.getY(i), pos.getZ(i));
        if (norm) normList.push(norm.getX(i), norm.getY(i), norm.getZ(i));
        else normList.push(0, 0, 1);
        if (col) colList.push(col.getX(i), col.getY(i), col.getZ(i));
        else colList.push(0.8, 0.8, 0.8);
      }

      for (let t = 0; t < triCount; t++) {
        const i0 = idxAttr ? idxAttr.getX(t * 3) : t * 3;
        const i1 = idxAttr ? idxAttr.getX(t * 3 + 1) : t * 3 + 1;
        const i2 = idxAttr ? idxAttr.getX(t * 3 + 2) : t * 3 + 2;

        if (!occSet.has(t)) {
          idxList.push(i0, i1, i2);
          continue;
        }

        let pieces = [[readVertWorld(i0), readVertWorld(i1), readVertWorld(i2)]];
        for (const win of openWindows) {
          const nextPieces = [];
          for (const p of pieces) {
            nextPieces.push(...subtractRectFromTriangle(p, win));
          }
          pieces = nextPieces;
          if (pieces.length === 0) break;
        }

        for (const p of pieces) {
          const baseIdx = posList.length / 3;
          for (const v of p) {
            vb.set(v.x, v.y, v.z).applyMatrix4(invMw);
            vc.set(v.nx, v.ny, v.nz).applyMatrix3(invNMat).normalize();
            posList.push(vb.x, vb.y, vb.z);
            normList.push(vc.x, vc.y, vc.z);
            colList.push(v.r, v.g, v.b);
          }
          idxList.push(baseIdx, baseIdx + 1, baseIdx + 2);
        }
      }

      const nVerts = posList.length / 3;
      outPos = new Float32Array(posList);
      outNorm = new Float32Array(normList);
      outCol = new Float32Array(colList);
      outIdx = nVerts > 65535 ? new Uint32Array(idxList) : new Uint16Array(idxList);
    }

    meshIdxCounter++;
    const nVerts = outPos.length / 3;
    const nTris = outIdx.length / 3;
    totalVertsWritten += nVerts;
    totalTrisWritten += nTris;
    if (nTris === 0) return;

    const minP = [Infinity, Infinity, Infinity];
    const maxP = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < nVerts; i++) {
      for (let d = 0; d < 3; d++) {
        const val = outPos[i * 3 + d];
        if (val < minP[d]) minP[d] = val;
        if (val > maxP[d]) maxP[d] = val;
      }
    }

    const posBv = appendTypedArray(outPos, 34962);
    const normBv = appendTypedArray(outNorm, 34962);
    const colBv = appendTypedArray(outCol, 34962);
    const idxBv = appendTypedArray(outIdx, 34963);

    const posAcc = accessors.length;
    accessors.push({
      bufferView: posBv,
      componentType: 5126,
      count: nVerts,
      type: 'VEC3',
      min: minP,
      max: maxP,
    });
    const normAcc = accessors.length;
    accessors.push({
      bufferView: normBv,
      componentType: 5126,
      count: nVerts,
      type: 'VEC3',
    });
    const colAcc = accessors.length;
    accessors.push({
      bufferView: colBv,
      componentType: 5126,
      count: nVerts,
      type: 'VEC3',
    });
    const idxAcc = accessors.length;
    accessors.push({
      bufferView: idxBv,
      componentType: outIdx instanceof Uint32Array ? 5125 : 5123,
      count: outIdx.length,
      type: 'SCALAR',
    });

    const mIdx = meshes.length;
    meshes.push({
      name: obj.name || `mesh_${mIdx}`,
      primitives: [
        {
          attributes: {
            POSITION: posAcc,
            NORMAL: normAcc,
            COLOR_0: colAcc,
          },
          indices: idxAcc,
          material: 0,
        },
      ],
    });
    nodes.push({
      name: obj.name || `node_${mIdx}`,
      mesh: mIdx,
      matrix: Array.from(mw.elements),
    });
  });

  const gltfJson = {
    asset: { version: '2.0', generator: 'extractTrenchSupport.mjs' },
    scene: 0,
    scenes: [{ nodes: nodes.map((_, i) => i) }],
    nodes,
    meshes,
    materials: [material],
    buffers: [{ byteLength: binOffset }],
    bufferViews,
    accessors,
  };

  const jsonRaw = Buffer.from(JSON.stringify(gltfJson), 'utf8');
  const jsonPad = (4 - (jsonRaw.byteLength % 4)) % 4;
  const jsonChunkLen = jsonRaw.byteLength + jsonPad;
  const totalLen = 12 + 8 + jsonChunkLen + 8 + binOffset;

  const outBuf = Buffer.allocUnsafe(totalLen);
  let off = 0;
  outBuf.writeUInt32LE(0x46546c67, off); off += 4;
  outBuf.writeUInt32LE(2, off); off += 4;
  outBuf.writeUInt32LE(totalLen, off); off += 4;

  outBuf.writeUInt32LE(jsonChunkLen, off); off += 4;
  outBuf.writeUInt32LE(0x4e4f534a, off); off += 4;
  jsonRaw.copy(outBuf, off); off += jsonRaw.byteLength;
  for (let i = 0; i < jsonPad; i++) outBuf[off++] = 0x20;

  outBuf.writeUInt32LE(binOffset, off); off += 4;
  outBuf.writeUInt32LE(0x004e4942, off); off += 4;
  for (const c of binChunks) {
    Buffer.from(c.buffer, c.byteOffset, c.byteLength).copy(outBuf, off);
    off += c.byteLength;
  }

  writeFileSync(outGlbPath, outBuf);
  return { totalVertsWritten, totalTrisWritten, byteLength: outBuf.byteLength };
}

/**
 * Extract 3D inner wall segments at boundaries between OPEN_TRENCH and solid wall/ground.
 * Segments exclude open-to-cover edges so the cavity continues beneath Crossover | Recessed.
 */
function extractWallSegments(rows, cols, minX, minY, stepM, surfaceClass, bottomZ, wallTopZ, topSupportZ, groundRefZ) {
  const rawHoriz = []; // Horizontal edges along constant Y (normal along +/-Y)
  const rawVert = [];  // Vertical edges along constant X (normal along +/-X)

  const isWallNeighbor = (cls) =>
    cls === SURFACE_CLASS.TRENCH_WALL ||
    cls === SURFACE_CLASS.SOLID_GROUND ||
    cls === SURFACE_CLASS.OBSTACLE_HIGH;

  for (let r = 0; r < rows; r++) {
    const cy = minY + r * stepM;
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      if (surfaceClass[idx] !== SURFACE_CLASS.OPEN_TRENCH) continue;
      const cx = minX + c * stepM;
      const zb = Number.isFinite(bottomZ[idx]) ? bottomZ[idx] : groundRefZ - 1.15;

      const checkNb = (nr, nc, dirX, dirY) => {
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) return;
        const nIdx = nr * cols + nc;
        const nCls = surfaceClass[nIdx];
        if (!isWallNeighbor(nCls)) return;
        const zt = Number.isFinite(wallTopZ[nIdx])
          ? wallTopZ[nIdx]
          : Number.isFinite(topSupportZ[nIdx])
            ? topSupportZ[nIdx]
            : groundRefZ;
        if (zt < zb + 0.35) return;

        if (dirX !== 0) {
          // Edge parallel to Y at x = cx + dirX * stepM * 0.5, normal pointing into OPEN_TRENCH (-dirX, 0)
          rawVert.push({
            x: roundN(cx + dirX * stepM * 0.5, 4),
            y0: roundN(cy - stepM * 0.5, 4),
            y1: roundN(cy + stepM * 0.5, 4),
            nx: -dirX,
            ny: 0,
            zBottom: zb,
            zTop: zt,
          });
        } else {
          // Edge parallel to X at y = cy + dirY * stepM * 0.5, normal pointing into OPEN_TRENCH (0, -dirY)
          rawHoriz.push({
            y: roundN(cy + dirY * stepM * 0.5, 4),
            x0: roundN(cx - stepM * 0.5, 4),
            x1: roundN(cx + stepM * 0.5, 4),
            nx: 0,
            ny: -dirY,
            zBottom: zb,
            zTop: zt,
          });
        }
      };

      checkNb(r, c - 1, -1, 0);
      checkNb(r, c + 1, 1, 0);
      checkNb(r - 1, c, 0, -1);
      checkNb(r + 1, c, 0, 1);
    }
  }

  // Merge colinear adjacent segments
  const merged = [];

  rawVert.sort((a, b) => a.nx - b.nx || a.x - b.x || a.y0 - b.y0);
  for (const seg of rawVert) {
    const prev = merged[merged.length - 1];
    if (
      prev &&
      prev.nx === seg.nx &&
      prev.ny === 0 &&
      Math.abs(prev.x0 - seg.x) < 1e-4 &&
      Math.abs(prev.y1 - seg.y0) < 1e-4
    ) {
      prev.y1 = seg.y1;
      prev.zBottom = Math.min(prev.zBottom, seg.zBottom);
      prev.zTop = Math.max(prev.zTop, seg.zTop);
    } else {
      merged.push({
        x0: seg.x,
        y0: seg.y0,
        x1: seg.x,
        y1: seg.y1,
        nx: seg.nx,
        ny: 0,
        zBottom: seg.zBottom,
        zTop: seg.zTop,
      });
    }
  }

  const hMerged = [];
  rawHoriz.sort((a, b) => a.ny - b.ny || a.y - b.y || a.x0 - b.x0);
  for (const seg of rawHoriz) {
    const prev = hMerged[hMerged.length - 1];
    if (
      prev &&
      prev.ny === seg.ny &&
      prev.nx === 0 &&
      Math.abs(prev.y0 - seg.y) < 1e-4 &&
      Math.abs(prev.x1 - seg.x0) < 1e-4
    ) {
      prev.x1 = seg.x1;
      prev.zBottom = Math.min(prev.zBottom, seg.zBottom);
      prev.zTop = Math.max(prev.zTop, seg.zTop);
    } else {
      hMerged.push({
        x0: seg.x0,
        y0: seg.y,
        x1: seg.x1,
        y1: seg.y,
        nx: 0,
        ny: seg.ny,
        zBottom: seg.zBottom,
        zTop: seg.zTop,
      });
    }
  }

  return [...merged, ...hMerged].map((s) => ({
    x0: roundN(s.x0, 4),
    y0: roundN(s.y0, 4),
    x1: roundN(s.x1, 4),
    y1: roundN(s.y1, 4),
    nx: s.nx,
    ny: s.ny,
    zBottom: roundN(s.zBottom, 4),
    zTop: roundN(s.zTop, 4),
  }));
}

function deriveControlledScenarios(gridMeta, arrays, roiObstacles) {
  const { rows, cols, minX, minY, stepM } = gridMeta;
  const { surfaceClass, topSupportZ } = arrays;

  const sampleClass = (x, y) => {
    const c = Math.round((x - minX) / stepM);
    const r = Math.round((y - minY) / stepM);
    if (c < 0 || c >= cols || r < 0 || r >= rows) return SURFACE_CLASS.UNKNOWN;
    return surfaceClass[r * cols + c];
  };

  const sampleTopZ = (x, y) => {
    const c = Math.round((x - minX) / stepM);
    const r = Math.round((y - minY) / stepM);
    if (c < 0 || c >= cols || r < 0 || r >= rows) return NaN;
    return topSupportZ[r * cols + c];
  };

  const isObsClear = (x, y, extraPad = 0.25) => {
    for (const o of roiObstacles) {
      if (Math.hypot(x - o.x, y - o.y) < o.radius + GO2_COLLISION_RADIUS_M + extraPad) {
        return false;
      }
    }
    return true;
  };

  const isDiskAllowed = (x, y, rad, allowedClasses) => {
    if (!isObsClear(x, y, 0.18)) return false;
    const steps = Math.max(1, Math.ceil(rad / stepM));
    for (let dr = -steps; dr <= steps; dr++) {
      for (let dc = -steps; dc <= steps; dc++) {
        const px = x + dc * stepM;
        const py = y + dr * stepM;
        if (Math.hypot(px - x, py - y) > rad) continue;
        if (!allowedClasses.has(sampleClass(px, py))) return false;
      }
    }
    return true;
  };

  // BFS reachability on 0.10m subgrid over safe classes to confirm Case 2 has a safe detour!
  const isReachableSafe = (sx, sy, gx, gy, marginRad = 0.36) => {
    const stepC = 2; // 0.10m
    const cCols = Math.floor(cols / stepC);
    const cRows = Math.floor(rows / stepC);
    const safeCell = new Uint8Array(cRows * cCols);
    const allowed = new Set([SURFACE_CLASS.SOLID_GROUND, SURFACE_CLASS.COVER_PLATE]);
    for (let r = 1; r < cRows - 1; r++) {
      const y = minY + r * stepC * stepM;
      for (let c = 1; c < cCols - 1; c++) {
        const x = minX + c * stepC * stepM;
        if (isDiskAllowed(x, y, marginRad, allowed)) {
          safeCell[r * cCols + c] = 1;
        }
      }
    }
    const sc = clamp(Math.round((sx - minX) / (stepC * stepM)), 1, cCols - 2);
    const sr = clamp(Math.round((sy - minY) / (stepC * stepM)), 1, cRows - 2);
    const gc = clamp(Math.round((gx - minX) / (stepC * stepM)), 1, cCols - 2);
    const gr = clamp(Math.round((gy - minY) / (stepC * stepM)), 1, cRows - 2);
    if (!safeCell[sr * cCols + sc] || !safeCell[gr * cCols + gc]) return false;

    const visited = new Uint8Array(cRows * cCols);
    const queue = [sr * cCols + sc];
    visited[sr * cCols + sc] = 1;
    let head = 0;
    while (head < queue.length) {
      const cur = queue[head++];
      if (cur === gr * cCols + gc) return true;
      const cr = Math.floor(cur / cCols);
      const cc = cur % cCols;
      for (const [dc, dr] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        const nc = cc + dc;
        const nr = cr + dr;
        if (nc < 0 || nc >= cCols || nr < 0 || nr >= cRows) continue;
        const ni = nr * cCols + nc;
        if (!visited[ni] && safeCell[ni]) {
          visited[ni] = 1;
          queue.push(ni);
        }
      }
    }
    return false;
  };

  // 1. Find Case 1 (forced_open_trench) & Case 2 (normal_planner_edge_avoid) sharing identical startPose
  const solidOnly = new Set([SURFACE_CLASS.SOLID_GROUND]);
  let bestOpenPair = null;

  for (let r = 12; r < rows - 12; r += 2) {
    const cy = minY + r * stepM;
    // Find widest contiguous OPEN_TRENCH run in this row
    let runStart = -1;
    let runEnd = -1;
    let curStart = -1;
    for (let c = 0; c <= cols; c++) {
      const isOpen = c < cols && surfaceClass[r * cols + c] === SURFACE_CLASS.OPEN_TRENCH;
      if (isOpen) {
        if (curStart < 0) curStart = c;
      } else if (curStart >= 0) {
        if (c - 1 - curStart > runEnd - runStart) {
          runStart = curStart;
          runEnd = c - 1;
        }
        curStart = -1;
      }
    }
    if (runStart < 0) continue;
    const xOpenMin = minX + runStart * stepM;
    const xOpenMax = minX + runEnd * stepM;
    const openWidth = xOpenMax - xOpenMin;
    if (openWidth < 0.7) continue;

    // Ensure at least +/-0.45m along Y around cy is also OPEN_TRENCH (not immediately hitting cover plate or end wall)
    const xOpenMid = 0.5 * (xOpenMin + xOpenMax);
    let ySpanOk = true;
    for (let dy = -0.45; dy <= 0.45; dy += stepM) {
      if (sampleClass(xOpenMid, cy + dy) !== SURFACE_CLASS.OPEN_TRENCH) {
        ySpanOk = false;
        break;
      }
    }
    if (!ySpanOk) continue;

    // Test west->east (-1) and east->west (+1) approaches with adaptive clearances
    for (const side of [-1, 1]) {
      for (const sOff of [0.88, 1.15]) {
        for (const gOff of [1.05, 1.4]) {
          const startX = side === -1 ? xOpenMin - sOff : xOpenMax + sOff;
          const goalX = side === -1 ? xOpenMax + gOff : xOpenMin - gOff;
          const yaw = side === -1 ? 0 : Math.PI;
          if (!isDiskAllowed(startX, cy, 0.5, solidOnly)) continue;
          if (!isDiskAllowed(goalX, cy, 0.42, solidOnly)) continue;

          // Verify straight centerline crosses OPEN_TRENCH without touching COVER_PLATE or OBSTACLE_HIGH
          let crossesCoverOrObs = false;
          let openHits = 0;
          const nSamples = 60;
          for (let s = 0; s <= nSamples; s++) {
            const px = startX + ((goalX - startX) * s) / nSamples;
            const cls = sampleClass(px, cy);
            if (
              cls === SURFACE_CLASS.COVER_PLATE ||
              cls === SURFACE_CLASS.OBSTACLE_HIGH ||
              cls === SURFACE_CLASS.UNKNOWN
            ) {
              crossesCoverOrObs = true;
              break;
            }
            if (cls === SURFACE_CLASS.OPEN_TRENCH) openHits++;
          }
          if (crossesCoverOrObs || openHits < 8) continue;

          const reachable = isReachableSafe(startX, cy, goalX, cy, 0.34);
          const score =
            (reachable ? 100 : 0) +
            openWidth * 10 +
            (side === -1 ? 2 : 0) -
            (sOff - 0.88) * 1.5;
          if (!bestOpenPair || score > bestOpenPair.score) {
            const sz = sampleTopZ(startX, cy);
            const gz = sampleTopZ(goalX, cy);
            bestOpenPair = {
              score,
              reachable,
              startPose: [roundN(startX, 3), roundN(cy, 3), roundN(sz, 4), roundN(yaw, 4)],
              goalXY: [roundN(goalX, 3), roundN(cy, 3)],
              goalZ: roundN(gz, 4),
              openSpanX: [roundN(xOpenMin, 3), roundN(xOpenMax, 3)],
              openWidthM: roundN(openWidth, 3),
            };
          }
        }
      }
    }
  }

  // 2. Find Case 3 (cover_plate_support) across verified COVER_PLATE
  const coverPts = [];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      if (surfaceClass[r * cols + c] === SURFACE_CLASS.COVER_PLATE) {
        coverPts.push([minX + c * stepM, minY + r * stepM]);
      }
    }
  }
  let bestCover = null;
  if (coverPts.length > 0) {
    let covMinX = Infinity, covMaxX = -Infinity, covMinY = Infinity, covMaxY = -Infinity;
    for (const [x, y] of coverPts) {
      if (x < covMinX) covMinX = x;
      if (x > covMaxX) covMaxX = x;
      if (y < covMinY) covMinY = y;
      if (y > covMaxY) covMaxY = y;
    }
    const cx = 0.5 * (covMinX + covMaxX);
    const cy = 0.5 * (covMinY + covMaxY);
    const coverAllowed = new Set([
      SURFACE_CLASS.SOLID_GROUND,
      SURFACE_CLASS.TRENCH_WALL,
      SURFACE_CLASS.COVER_PLATE,
    ]);

    // Try crossing along X across the duct bridge with small Y & offset search
    const candidates = [];
    for (const dy of [0, -0.2, 0.2]) {
      const sy = cy + dy;
      if (sy < covMinY + 0.2 || sy > covMaxY - 0.2) continue;
      for (const sOff of [0.85, 1.15]) {
        candidates.push({ sx: covMinX - sOff, sy, gx: covMaxX + sOff, gy: sy, yaw: 0 });
        candidates.push({ sx: covMaxX + sOff, sy, gx: covMinX - sOff, gy: sy, yaw: Math.PI });
      }
    }
    for (const cand of candidates) {
      if (!isDiskAllowed(cand.sx, cand.sy, 0.45, solidOnly)) continue;
      if (!isDiskAllowed(cand.gx, cand.gy, 0.45, solidOnly)) continue;
      let pathSafe = true;
      let coverSamples = 0;
      const nS = 80;
      for (let i = 0; i <= nS; i++) {
        const px = cand.sx + ((cand.gx - cand.sx) * i) / nS;
        const py = cand.sy + ((cand.gy - cand.sy) * i) / nS;
        // Check Go2 foot half-width +/-0.15m along corridor
        for (const lat of [-0.15, 0, 0.15]) {
          const cls = sampleClass(px, py + lat);
          if (!coverAllowed.has(cls)) {
            pathSafe = false;
            break;
          }
          if (cls === SURFACE_CLASS.COVER_PLATE) coverSamples++;
        }
        if (!pathSafe) break;
      }
      if (pathSafe && coverSamples >= 15) {
        bestCover = {
          startPose: [
            roundN(cand.sx, 3),
            roundN(cand.sy, 3),
            roundN(sampleTopZ(cand.sx, cand.sy), 4),
            roundN(cand.yaw, 4),
          ],
          goalXY: [roundN(cand.gx, 3), roundN(cand.gy, 3)],
          goalZ: roundN(sampleTopZ(cand.gx, cand.gy), 4),
          coverCenter: [roundN(cx, 3), roundN(cy, 3)],
          coverBounds: {
            minX: roundN(covMinX, 3),
            maxX: roundN(covMaxX, 3),
            minY: roundN(covMinY, 3),
            maxY: roundN(covMaxY, 3),
          },
        };
        break;
      }
    }
  }

  // 3. Find Case 4 (normal_ground_baseline): 3.0m straight line on verified SOLID_GROUND >= 1.5m from trench
  let bestGround = null;
  for (let c = 14; c < cols - 14; c += 3) {
    const gx = minX + c * stepM;
    for (let r = 14; r < rows - 74; r += 3) {
      const sy = minY + r * stepM;
      const gy = sy + 3.0;
      let ok = true;
      for (let d = -0.3; d <= 3.3; d += 0.25) {
        if (!isDiskAllowed(gx, sy + d, 0.65, solidOnly)) {
          ok = false;
          break;
        }
      }
      if (!ok) continue;
      // Compute min distance to any OPEN_TRENCH cell
      let minTrenchDist = Infinity;
      for (let rr = 0; rr < rows; rr += 2) {
        for (let cc = 0; cc < cols; cc += 2) {
          if (surfaceClass[rr * cols + cc] === SURFACE_CLASS.OPEN_TRENCH) {
            const d = Math.hypot(minX + cc * stepM - gx, minY + rr * stepM - (sy + 1.5));
            if (d < minTrenchDist) minTrenchDist = d;
          }
        }
      }
      if (minTrenchDist < 1.35) continue;
      if (!bestGround || minTrenchDist > bestGround.minTrenchDist) {
        bestGround = {
          minTrenchDist: roundN(minTrenchDist, 3),
          startPose: [
            roundN(gx, 3),
            roundN(sy, 3),
            roundN(sampleTopZ(gx, sy), 4),
            roundN(Math.PI / 2, 4),
          ],
          goalXY: [roundN(gx, 3), roundN(gy, 3)],
          goalZ: roundN(sampleTopZ(gx, gy), 4),
        };
      }
    }
  }

  return { bestOpenPair, bestCover, bestGround };
}

async function main() {
  mkdirSync(OUT_REPORT_DIR, { recursive: true });
  mkdirSync(PATCH_DIR, { recursive: true });

  const { regPath, trenchGlbPath } = findRequiredAssets();
  const regDoc = JSON.parse(readFileSync(regPath, 'utf8'));
  const trajDoc = JSON.parse(readFileSync(path.join(SCAN_DIR, 'trajectory.json'), 'utf8'));
  const obsDoc = JSON.parse(readFileSync(path.join(SCAN_DIR, 'obstacles.json'), 'utf8'));

  // 1. Parse registered Z-up trench GLB
  const trenchGltf = await parseGlbScene(trenchGlbPath);
  const trenchExtract = extractTrianglesFromScene(trenchGltf.scene, { classifyRole: true });

  let tMinX = Infinity, tMaxX = -Infinity, tMinY = Infinity, tMaxY = -Infinity, tMinZ = Infinity, tMaxZ = -Infinity;
  for (const t of trenchExtract.tris) {
    if (t.minX < tMinX) tMinX = t.minX;
    if (t.maxX > tMaxX) tMaxX = t.maxX;
    if (t.minY < tMinY) tMinY = t.minY;
    if (t.maxY > tMaxY) tMaxY = t.maxY;
    if (t.minZ < tMinZ) tMinZ = t.minZ;
    if (t.maxZ > tMaxZ) tMaxZ = t.maxZ;
  }

  if (tMaxZ - tMinZ > 4.0 || tMaxY - tMinY < 4.0) {
    throw new Error(
      `Trench GLB coordinate orientation check failed: extent [${(tMaxX - tMinX).toFixed(2)}, ${(tMaxY - tMinY).toFixed(2)}, ${(tMaxZ - tMinZ).toFixed(2)}] is not Z-up Duct v7`
    );
  }

  const bottomTris = trenchExtract.tris.filter(
    (t) => t.role === 'bottom' || t.role === 'side_pit_base'
  );
  const wallTris = trenchExtract.tris.filter(
    (t) => t.role === 'walls' || t.role === 'side_pit_head'
  );
  const coverDeckTris = trenchExtract.tris.filter(
    (t) => t.role === 'cover_plate' || t.role === 'cover_chequers'
  );
  const coverAllTris = trenchExtract.tris.filter((t) => t.role.startsWith('cover_'));

  if (!bottomTris.length || !wallTris.length || !coverDeckTris.length) {
    throw new Error(
      `Missing expected named trench parts in ${path.relative(ROOT, trenchGlbPath)}: bottom=${bottomTris.length}, walls=${wallTris.length}, cover=${coverDeckTris.length}`
    );
  }

  const roiBounds = {
    minX: Math.floor((tMinX - ROI_PAD_M) / STEP_M) * STEP_M,
    maxX: Math.ceil((tMaxX + ROI_PAD_M) / STEP_M) * STEP_M,
    minY: Math.floor((tMinY - ROI_PAD_M) / STEP_M) * STEP_M,
    maxY: Math.ceil((tMaxY + ROI_PAD_M) / STEP_M) * STEP_M,
  };
  const cols = Math.round((roiBounds.maxX - roiBounds.minX) / STEP_M) + 1;
  const rows = Math.round((roiBounds.maxY - roiBounds.minY) / STEP_M) + 1;
  const cellCount = rows * cols;
  roiBounds.maxX = roundN(roiBounds.minX + (cols - 1) * STEP_M, 4);
  roiBounds.maxY = roundN(roiBounds.minY + (rows - 1) * STEP_M, 4);

  // 2. Parse solid.glb (visual=solid) and mesh.glb (diagnostic audit only)
  const solidGlbPath = path.join(SCAN_DIR, 'solid.glb');
  const solidGltf = await parseGlbScene(solidGlbPath);
  const solidExtract = extractTrianglesFromScene(solidGltf.scene, { filterBBox: roiBounds });

  let meshDiagExtract = null;
  try {
    const meshGltf = await parseGlbScene(path.join(SCAN_DIR, 'mesh.glb'));
    meshDiagExtract = extractTrianglesFromScene(meshGltf.scene, { filterBBox: roiBounds });
  } catch (err) {
    meshDiagExtract = { error: err instanceof Error ? err.message : String(err), tris: [] };
  }

  const bottomIdx = buildSpatialHash(bottomTris);
  const wallIdx = buildSpatialHash(wallTris);
  const coverDeckIdx = buildSpatialHash(coverDeckTris);
  const coverAllIdx = buildSpatialHash(coverAllTris);
  const solidIdx = buildSpatialHash(solidExtract.tris);
  const meshDiagIdx = meshDiagExtract.tris?.length ? buildSpatialHash(meshDiagExtract.tris) : null;

  // 3. Measure groundRefZ strictly from outer solid.glb ring around trench
  const outerGroundSamples = [];
  for (let y = roiBounds.minY + 0.25; y <= roiBounds.maxY - 0.25; y += 0.2) {
    for (let x = roiBounds.minX + 0.25; x <= roiBounds.maxX - 0.25; x += 0.2) {
      if (
        x >= tMinX - 0.5 &&
        x <= tMaxX + 0.5 &&
        y >= tMinY - 0.5 &&
        y <= tMaxY + 0.5
      ) {
        continue;
      }
      const hits = queryVerticalHits(solidIdx, x, y).filter(
        (h) => Math.abs(h.tri.nz) >= 0.7 && h.z >= -0.6 && h.z <= 0.6
      );
      const best = pickBestHorizontalHit(hits, 0.7);
      if (best) outerGroundSamples.push(best.z);
    }
  }
  const groundRefZ = median(outerGroundSamples);
  if (!Number.isFinite(groundRefZ)) {
    throw new Error('Failed to measure outer ground reference elevation from solid.glb');
  }

  // 4. Sample 0.05m high-res support grid
  const topSupportZ = new Float32Array(cellCount).fill(NaN);
  const bottomZ = new Float32Array(cellCount).fill(NaN);
  const upperDeckZ = new Float32Array(cellCount).fill(NaN);
  const wallTopZ = new Float32Array(cellCount).fill(NaN);
  const normalX = new Float32Array(cellCount).fill(0);
  const normalY = new Float32Array(cellCount).fill(0);
  const normalZ = new Float32Array(cellCount).fill(1);
  const surfaceClass = new Uint8Array(cellCount);

  const occludingByMesh = new Map();
  const solidWallDzList = [];
  const solidCoverDzList = [];
  const solidBottomDzList = [];
  const trenchBottomHeights = [];
  const wallCopingHeights = [];
  const coverTopHeights = [];
  let meshGlbOccludedOpenCells = 0;
  let solidGlbOccludedOpenCells = 0;

  const classCounts = {
    UNKNOWN: 0,
    SOLID_GROUND: 0,
    COVER_PLATE: 0,
    OPEN_TRENCH: 0,
    TRENCH_WALL: 0,
    OBSTACLE_HIGH: 0,
  };

  for (let r = 0; r < rows; r++) {
    const cy = roiBounds.minY + r * STEP_M;
    for (let c = 0; c < cols; c++) {
      const cx = roiBounds.minX + c * STEP_M;
      const idx = r * cols + c;

      const coverHits = queryVerticalHits(coverDeckIdx, cx, cy).filter(
        (h) => h.z >= groundRefZ - 0.35
      );
      const coverTopHit = pickBestHorizontalHit(coverHits, 0.45);

      const wallHitsAll = queryVerticalHits(wallIdx, cx, cy);
      const wallTopHit = pickBestHorizontalHit(
        wallHitsAll.filter((h) => h.z >= groundRefZ - 0.25),
        0.45
      );

      const bottomHits = queryVerticalHits(bottomIdx, cx, cy).filter(
        (h) => h.z <= groundRefZ - 0.45
      );
      const bottomFloorHit = pickBestHorizontalHit(bottomHits, 0.45);

      const solidHits = queryVerticalHits(solidIdx, cx, cy);
      const solidGroundHits = solidHits.filter(
        (h) => Math.abs(h.tri.nz) >= 0.55 && h.z >= groundRefZ - 0.35 && h.z <= groundRefZ + 0.35
      );
      const solidGroundHit = pickBestHorizontalHit(solidGroundHits, 0.55);

      const solidCavityHit = pickBestHorizontalHit(
        solidHits.filter(
          (h) => Math.abs(h.tri.nz) >= 0.55 && h.z >= groundRefZ - 1.65 && h.z < groundRefZ - 0.45
        ),
        0.55
      );

      const solidHighHit = pickBestHorizontalHit(
        solidHits.filter((h) => h.z > groundRefZ + 0.35 && h.z <= groundRefZ + 1.6),
        0.0
      );
      const solidVertObs =
        !coverTopHit &&
        !wallTopHit &&
        !bottomFloorHit &&
        queryNearVerticalWallOrObstacle(
          solidIdx,
          cx,
          cy,
          0.032,
          groundRefZ + 0.38,
          groundRefZ + 1.45
        );

      const inTrenchFootprint =
        cx >= tMinX - 0.12 && cx <= tMaxX + 0.12 && cy >= tMinY - 0.12 && cy <= tMaxY + 0.12;
      const inCoverAll = queryVerticalHits(coverAllIdx, cx, cy).length > 0;

      if (bottomFloorHit) {
        bottomZ[idx] = bottomFloorHit.z;
        trenchBottomHeights.push(bottomFloorHit.z);
        if (solidCavityHit) {
          solidBottomDzList.push(solidCavityHit.z - bottomFloorHit.z);
        }
      } else if (solidCavityHit && inTrenchFootprint) {
        bottomZ[idx] = solidCavityHit.z;
      }

      if (coverTopHit) {
        upperDeckZ[idx] = coverTopHit.z;
        coverTopHeights.push(coverTopHit.z);
        if (solidGroundHit) {
          solidCoverDzList.push(solidGroundHit.z - coverTopHit.z);
        }
      }

      if (wallTopHit) {
        wallTopZ[idx] = wallTopHit.z;
        wallCopingHeights.push(wallTopHit.z);
        if (solidGroundHit) {
          solidWallDzList.push(solidGroundHit.z - wallTopHit.z);
        }
      }

      if (coverTopHit) {
        surfaceClass[idx] = SURFACE_CLASS.COVER_PLATE;
        topSupportZ[idx] = coverTopHit.z;
        const [nx, ny, nz] = orientNormalUp(coverTopHit.tri);
        normalX[idx] = nx;
        normalY[idx] = ny;
        normalZ[idx] = nz;
        classCounts.COVER_PLATE++;
      } else if ((solidHighHit || solidVertObs) && !inCoverAll && !bottomFloorHit) {
        surfaceClass[idx] = SURFACE_CLASS.OBSTACLE_HIGH;
        topSupportZ[idx] = solidHighHit ? solidHighHit.z : groundRefZ + 0.8;
        classCounts.OBSTACLE_HIGH++;
      } else if (wallTopHit) {
        surfaceClass[idx] = SURFACE_CLASS.TRENCH_WALL;
        topSupportZ[idx] = wallTopHit.z;
        const [nx, ny, nz] = orientNormalUp(wallTopHit.tri);
        normalX[idx] = nx;
        normalY[idx] = ny;
        normalZ[idx] = nz;
        classCounts.TRENCH_WALL++;
      } else if (bottomFloorHit) {
        surfaceClass[idx] = SURFACE_CLASS.OPEN_TRENCH;
        topSupportZ[idx] = bottomFloorHit.z;
        const [nx, ny, nz] = orientNormalUp(bottomFloorHit.tri);
        normalX[idx] = nx;
        normalY[idx] = ny;
        normalZ[idx] = nz;
        classCounts.OPEN_TRENCH++;

        // Audit whether solid.glb or mesh.glb spans over this OPEN_TRENCH cell
        const occHits = solidHits.filter(
          (h) =>
            Math.abs(h.tri.nz) >= 0.65 &&
            h.z >= groundRefZ - 0.25 &&
            h.z <= groundRefZ + 0.35
        );
        if (occHits.length > 0) {
          solidGlbOccludedOpenCells++;
          for (const h of occHits) {
            let set = occludingByMesh.get(h.tri.meshIndex);
            if (!set) {
              set = new Set();
              occludingByMesh.set(h.tri.meshIndex, set);
            }
            set.add(h.tri.triIndex);
          }
        }
        if (meshDiagIdx) {
          const mOcc = queryVerticalHits(meshDiagIdx, cx, cy).filter(
            (h) => Math.abs(h.tri.nz) >= 0.65 && h.z >= groundRefZ - 0.25 && h.z <= groundRefZ + 0.35
          );
          if (mOcc.length > 0) meshGlbOccludedOpenCells++;
        }
      } else if (solidGroundHit) {
        surfaceClass[idx] = SURFACE_CLASS.SOLID_GROUND;
        topSupportZ[idx] = solidGroundHit.z;
        const [nx, ny, nz] = orientNormalUp(solidGroundHit.tri);
        normalX[idx] = nx;
        normalY[idx] = ny;
        normalZ[idx] = nz;
        classCounts.SOLID_GROUND++;
      } else {
        surfaceClass[idx] = SURFACE_CLASS.UNKNOWN;
        topSupportZ[idx] = NaN;
        classCounts.UNKNOWN++;
      }
    }
  }

  // Filter out 1-cell shared wall-boundary grazing hits so windowing only runs if solid.glb spans interior OPEN_TRENCH
  let interiorSolidOccludedOpenCells = 0;
  const interiorOccludingByMesh = new Map();
  if (solidGlbOccludedOpenCells > 0) {
    for (let r = 1; r < rows - 1; r++) {
      const cy = roiBounds.minY + r * STEP_M;
      for (let c = 1; c < cols - 1; c++) {
        const idx = r * cols + c;
        if (surfaceClass[idx] !== SURFACE_CLASS.OPEN_TRENCH) continue;
        const n4 = [
          surfaceClass[idx - 1],
          surfaceClass[idx + 1],
          surfaceClass[idx - cols],
          surfaceClass[idx + cols],
        ];
        const isInterior = n4.every(
          (k) => k === SURFACE_CLASS.OPEN_TRENCH || k === SURFACE_CLASS.COVER_PLATE
        );
        if (!isInterior) continue;
        const cx = roiBounds.minX + c * STEP_M;
        const occHits = queryVerticalHits(solidIdx, cx, cy).filter(
          (h) =>
            Math.abs(h.tri.nz) >= 0.65 &&
            h.z >= groundRefZ - 0.25 &&
            h.z <= groundRefZ + 0.35
        );
        if (occHits.length > 0) {
          interiorSolidOccludedOpenCells++;
          for (const h of occHits) {
            let set = interiorOccludingByMesh.get(h.tri.meshIndex);
            if (!set) {
              set = new Set();
              interiorOccludingByMesh.set(h.tri.meshIndex, set);
            }
            set.add(h.tri.triIndex);
          }
        }
      }
    }
  }

  // 5. Build open window polygons & apply precise polygon-difference windowing ONLY if solid.glb occludes interior
  const openWindows = buildOpenWindowRectangles(
    rows,
    cols,
    roiBounds.minX,
    roiBounds.minY,
    STEP_M,
    surfaceClass
  );
  let occludingTriCount = 0;
  for (const s of interiorOccludingByMesh.values()) occludingTriCount += s.size;

  let windowingApplied = false;
  let candidateVisualFile = 'solid.glb';
  let windowedStats = null;
  let postWindowOccludedCells = interiorSolidOccludedOpenCells;

  if (occludingTriCount > 0) {
    const candidateGlbPath = path.join(SCAN_DIR, 'solid_trench_candidate.glb');
    windowedStats = writeWindowedGlb(
      solidGltf,
      interiorOccludingByMesh,
      openWindows,
      candidateGlbPath
    );
    windowingApplied = true;
    candidateVisualFile = 'solid_trench_candidate.glb';

    // Re-verify post-windowing solid_trench_candidate.glb has 0 occluding faces over interior OPEN_TRENCH
    const candGltf = await parseGlbScene(candidateGlbPath);
    const candExtract = extractTrianglesFromScene(candGltf.scene, { filterBBox: roiBounds });
    const candIdx = buildSpatialHash(candExtract.tris);
    postWindowOccludedCells = 0;
    for (let r = 1; r < rows - 1; r++) {
      const cy = roiBounds.minY + r * STEP_M;
      for (let c = 1; c < cols - 1; c++) {
        const idx = r * cols + c;
        if (surfaceClass[idx] !== SURFACE_CLASS.OPEN_TRENCH) continue;
        const n4 = [
          surfaceClass[idx - 1],
          surfaceClass[idx + 1],
          surfaceClass[idx - cols],
          surfaceClass[idx + cols],
        ];
        if (!n4.every((k) => k === SURFACE_CLASS.OPEN_TRENCH || k === SURFACE_CLASS.COVER_PLATE)) {
          continue;
        }
        const cx = roiBounds.minX + c * STEP_M;
        const occ = queryVerticalHits(candIdx, cx, cy).filter(
          (h) => Math.abs(h.tri.nz) >= 0.65 && h.z >= groundRefZ - 0.25 && h.z <= groundRefZ + 0.35
        );
        if (occ.length > 0) postWindowOccludedCells++;
      }
    }
  }

  // 6. Extract 3D inner trench wall segments
  const wallSegments = extractWallSegments(
    rows,
    cols,
    roiBounds.minX,
    roiBounds.minY,
    STEP_M,
    surfaceClass,
    bottomZ,
    wallTopZ,
    topSupportZ,
    groundRefZ
  );

  // 7. Verify 12 original routes have zero overlap with OPEN_TRENCH
  const routes = trajDoc.routes || [];
  let minRouteDistToOpenM = Infinity;
  let nearestRouteId = null;
  const openPtsSampled = [];
  for (let r = 0; r < rows; r += 2) {
    for (let c = 0; c < cols; c += 2) {
      if (surfaceClass[r * cols + c] === SURFACE_CLASS.OPEN_TRENCH) {
        openPtsSampled.push([roiBounds.minX + c * STEP_M, roiBounds.minY + r * STEP_M]);
      }
    }
  }
  for (const rt of routes) {
    const poly = rt.path_xy_m || [];
    for (let i = 1; i < poly.length; i++) {
      for (const [ox, oy] of openPtsSampled) {
        const d = distPointToSeg2D(ox, oy, poly[i - 1][0], poly[i - 1][1], poly[i][0], poly[i][1]);
        if (d < minRouteDistToOpenM) {
          minRouteDistToOpenM = d;
          nearestRouteId = rt.route_id;
        }
      }
    }
  }

  // 8. Derive the 4 controlled comparison scenarios strictly from verified geometry
  const roiObstacles = (obsDoc.obstacles || []).filter(
    (o) =>
      o.x + o.radius >= roiBounds.minX - 1 &&
      o.x - o.radius <= roiBounds.maxX + 1 &&
      o.y + o.radius >= roiBounds.minY - 1 &&
      o.y - o.radius <= roiBounds.maxY + 1
  );
  const derived = deriveControlledScenarios(
    { rows, cols, minX: roiBounds.minX, minY: roiBounds.minY, stepM: STEP_M },
    { surfaceClass, topSupportZ },
    roiObstacles
  );

  const trenchBottomMedianZ = median(trenchBottomHeights);
  const wallCopingMedianZ = median(wallCopingHeights);
  const coverTopMedianZ = median(coverTopHeights);
  const trenchDepthM = Number.isFinite(wallCopingMedianZ) && Number.isFinite(trenchBottomMedianZ)
    ? wallCopingMedianZ - trenchBottomMedianZ
    : groundRefZ - trenchBottomMedianZ;

  // 9. Alignment audit & fail-closed verification gate
  const regWallTopZ = regDoc.duct_v7_z_check?.a2ui_wall_top_z ?? null;
  const regPlateTopZ = regDoc.duct_v7_z_check?.a2ui_plate_top_z ?? null;
  const wallRegDeltaZ =
    regWallTopZ !== null && Number.isFinite(wallCopingMedianZ)
      ? wallCopingMedianZ - regWallTopZ
      : null;
  const coverRegDeltaZ =
    regPlateTopZ !== null && Number.isFinite(coverTopMedianZ)
      ? coverTopMedianZ - regPlateTopZ
      : null;

  const solidBottomMedianAbsDz = solidBottomDzList.length
    ? median(solidBottomDzList.map(Math.abs))
    : null;
  const solidWallMedianAbsDz = solidWallDzList.length
    ? median(solidWallDzList.map(Math.abs))
    : null;

  const checks = {
    hasOpenTrenchCells: classCounts.OPEN_TRENCH >= 80,
    hasCoverPlateCells: classCounts.COVER_PLATE >= 80,
    hasSolidGroundCells: classCounts.SOLID_GROUND >= 400,
    hasWallSegments: wallSegments.length >= 4,
    trenchDepthValid: Number.isFinite(trenchDepthM) && trenchDepthM >= 0.85 && trenchDepthM <= 1.55,
    regWallZAligned: wallRegDeltaZ === null || Math.abs(wallRegDeltaZ) <= 0.15,
    regCoverZAligned: coverRegDeltaZ === null || Math.abs(coverRegDeltaZ) <= 0.15,
    postWindowOpenUnoccluded: postWindowOccludedCells <= 2,
    routes12ClearOfOpenTrench: minRouteDistToOpenM >= 0.25,
    openPairDerived: Boolean(derived.bestOpenPair && derived.bestOpenPair.reachable),
    coverScenarioDerived: Boolean(derived.bestCover),
    groundScenarioDerived: Boolean(derived.bestGround),
  };
  const verificationPassed = Object.values(checks).every(Boolean);

  // 10. Write binary support_patch.bin (7 Float32 + 1 Uint8 = 29 bytes/cell)
  const binBuf = Buffer.allocUnsafe(cellCount * 29);
  Buffer.from(topSupportZ.buffer, topSupportZ.byteOffset, topSupportZ.byteLength).copy(
    binBuf,
    0
  );
  Buffer.from(bottomZ.buffer, bottomZ.byteOffset, bottomZ.byteLength).copy(
    binBuf,
    cellCount * 4
  );
  Buffer.from(upperDeckZ.buffer, upperDeckZ.byteOffset, upperDeckZ.byteLength).copy(
    binBuf,
    cellCount * 8
  );
  Buffer.from(wallTopZ.buffer, wallTopZ.byteOffset, wallTopZ.byteLength).copy(
    binBuf,
    cellCount * 12
  );
  Buffer.from(normalX.buffer, normalX.byteOffset, normalX.byteLength).copy(
    binBuf,
    cellCount * 16
  );
  Buffer.from(normalY.buffer, normalY.byteOffset, normalY.byteLength).copy(
    binBuf,
    cellCount * 20
  );
  Buffer.from(normalZ.buffer, normalZ.byteOffset, normalZ.byteLength).copy(
    binBuf,
    cellCount * 24
  );
  Buffer.from(surfaceClass.buffer, surfaceClass.byteOffset, surfaceClass.byteLength).copy(
    binBuf,
    cellCount * 28
  );
  writeFileSync(path.join(PATCH_DIR, 'support_patch.bin'), binBuf);

  const scenarios = {
    forced_open_trench: derived.bestOpenPair
      ? {
          id: 'forced_open_trench',
          label: '1. 强制越过无盖开放沟口',
          startPose: derived.bestOpenPair.startPose,
          goalXY: derived.bestOpenPair.goalXY,
          forcedDrive: { vMps: 0.85, wRadps: 0, bypassEdgeGuard: true },
          trenchPhysicsEnabled: true,
        }
      : null,
    normal_planner_edge_avoid: derived.bestOpenPair
      ? {
          id: 'normal_planner_edge_avoid',
          label: '2. 同初态正常规划 (沟沿避险)',
          startPose: derived.bestOpenPair.startPose,
          goalXY: derived.bestOpenPair.goalXY,
          forcedDrive: null,
          trenchPhysicsEnabled: true,
        }
      : null,
    cover_plate_support: derived.bestCover
      ? {
          id: 'cover_plate_support',
          label: '3. 跨真实现场盖板支撑通过',
          startPose: derived.bestCover.startPose,
          goalXY: derived.bestCover.goalXY,
          forcedDrive: null,
          trenchPhysicsEnabled: true,
        }
      : null,
    normal_ground_baseline: derived.bestGround
      ? {
          id: 'normal_ground_baseline',
          label: '4. 正常实地基准巡检',
          startPose: derived.bestGround.startPose,
          goalXY: derived.bestGround.goalXY,
          forcedDrive: null,
          trenchPhysicsEnabled: true,
        }
      : null,
  };

  const supportPatchManifest = {
    schema: 'kosmo1124_trench_support_patch_v1',
    generatedAt: new Date().toISOString(),
    verificationPassed,
    candidateVisualFile,
    windowingApplied,
    grid: {
      rows,
      cols,
      minX: roundN(roiBounds.minX, 4),
      maxX: roundN(roiBounds.maxX, 4),
      minY: roundN(roiBounds.minY, 4),
      maxY: roundN(roiBounds.maxY, 4),
      stepM: STEP_M,
    },
    groundRefZ: roundN(groundRefZ, 4),
    wallCopingMedianZ: roundN(wallCopingMedianZ, 4),
    coverTopMedianZ: roundN(coverTopMedianZ, 4),
    trenchBottomMedianZ: roundN(trenchBottomMedianZ, 4),
    trenchDepthM: roundN(trenchDepthM, 4),
    trenchBounds: {
      minX: roundN(tMinX, 4),
      maxX: roundN(tMaxX, 4),
      minY: roundN(tMinY, 4),
      maxY: roundN(tMaxY, 4),
      minZ: roundN(tMinZ, 4),
      maxZ: roundN(tMaxZ, 4),
    },
    coverPlateBounds: derived.bestCover?.coverBounds ?? null,
    openWindows,
    wallSegments,
    classCounts,
    scenarios,
  };

  writeFileSync(
    path.join(PATCH_DIR, 'support_patch.json'),
    JSON.stringify(supportPatchManifest, null, 2)
  );

  const auditReport = {
    schema: 'kosmo1124_trench_geometry_extract_v1',
    generatedAt: supportPatchManifest.generatedAt,
    verificationPassed,
    checks,
    sources: {
      registrationRecord: path.relative(ROOT, regPath),
      registeredTrenchGlb: path.relative(ROOT, trenchGlbPath),
      solidGlb: path.relative(ROOT, solidGlbPath),
      meshGlbDiagnosticOnly: path.relative(ROOT, path.join(SCAN_DIR, 'mesh.glb')),
      candidateVisualFile,
      windowingApplied,
      windowedGlbStats: windowedStats,
    },
    trenchGlbStats: {
      totalTriangles: trenchExtract.tris.length,
      boundsZup: supportPatchManifest.trenchBounds,
      roleStats: trenchExtract.roleStats,
    },
    elevationAndAlignmentAudit: {
      groundRefZ: roundN(groundRefZ, 4),
      wallCopingMedianZ: roundN(wallCopingMedianZ, 4),
      coverTopMedianZ: roundN(coverTopMedianZ, 4),
      trenchBottomMedianZ: roundN(trenchBottomMedianZ, 4),
      trenchDepthM: roundN(trenchDepthM, 4),
      registrationDuctV7Check: regDoc.duct_v7_z_check ?? null,
      wallRegDeltaZ: roundN(wallRegDeltaZ, 4),
      coverRegDeltaZ: roundN(coverRegDeltaZ, 4),
      solidVsTrenchBottomMedianAbsDz: roundN(solidBottomMedianAbsDz, 4),
      solidVsTrenchBottomP90AbsDz: solidBottomDzList.length
        ? roundN(percentile(solidBottomDzList.map(Math.abs), 0.9), 4)
        : null,
      solidVsTrenchWallMedianAbsDz: roundN(solidWallMedianAbsDz, 4),
      solidVsTrenchCoverMedianAbsDz: solidCoverDzList.length
        ? roundN(percentile(solidCoverDzList.map(Math.abs), 0.5), 4)
        : null,
      solidGlbRoiTriangles: solidExtract.tris.length,
      solidGlbOccludingTrianglesCount: occludingTriCount,
      solidGlbOccludedOpenCellsBeforeWindowing: solidGlbOccludedOpenCells,
      solidGlbInteriorOccludedOpenCellsBeforeWindowing: interiorSolidOccludedOpenCells,
      solidGlbOccludedOpenCellsAfterWindowing: postWindowOccludedCells,
      meshGlbRoiTriangles: meshDiagExtract.tris?.length ?? 0,
      meshGlbOccludedOpenCellsDiagnostic: meshGlbOccludedOpenCells,
    },
    gridSummary: {
      ...supportPatchManifest.grid,
      cellCount,
      binByteLength: binBuf.byteLength,
      classCounts,
      openWindowsCount: openWindows.length,
      wallSegmentsCount: wallSegments.length,
    },
    route12ClearanceAudit: {
      routeCount: routes.length,
      nearestRouteId,
      minRouteDistToOpenTrenchM: roundN(minRouteDistToOpenM, 4),
    },
    derivedScenarios: scenarios,
  };

  writeFileSync(
    path.join(OUT_REPORT_DIR, 'trench_geometry_extract.json'),
    JSON.stringify(auditReport, null, 2)
  );

  console.log(
    JSON.stringify(
      {
        verificationPassed,
        checks,
        trenchDepthM: supportPatchManifest.trenchDepthM,
        classCounts,
        wallSegmentsCount: wallSegments.length,
        openWindowsCount: openWindows.length,
        solidGlbOccludedOpenCellsBeforeWindowing: solidGlbOccludedOpenCells,
        solidGlbOccludedOpenCellsAfterWindowing: postWindowOccludedCells,
        meshGlbOccludedOpenCellsDiagnostic: meshGlbOccludedOpenCells,
        windowingApplied,
        candidateVisualFile,
        minRouteDistToOpenTrenchM: roundN(minRouteDistToOpenM, 4),
        scenariosReady: Object.fromEntries(
          Object.entries(scenarios).map(([k, v]) => [k, Boolean(v)])
        ),
      },
      null,
      2
    )
  );

  if (!verificationPassed) {
    process.exitCode = 1;
  }
}

main().catch((err) => {
  console.error('extractTrenchSupport FAILED:', err);
  mkdirSync(OUT_REPORT_DIR, { recursive: true });
  writeFileSync(
    path.join(OUT_REPORT_DIR, 'trench_geometry_extract.json'),
    JSON.stringify(
      {
        schema: 'kosmo1124_trench_geometry_extract_v1',
        generatedAt: new Date().toISOString(),
        verificationPassed: false,
        error: err instanceof Error ? err.message : String(err),
      },
      null,
      2
    )
  );
  process.exit(1);
});
