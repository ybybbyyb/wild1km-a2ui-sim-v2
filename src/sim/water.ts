import * as T from 'three';
import { stationX, stationY, yardDistance } from './station';
import { sampleTerrainHeight } from './terrainLoader';
import type { TerrainData } from './types';

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function fade5(t: number): number {
  const c = clamp(t, 0, 1);
  return c * c * c * (c * (c * 6 - 15) + 10);
}

/** Main canyon river X centerline (matches convert_and_build_terrain.py gully). */
export function mainRiverCenterX(y: number): number {
  return -145 - 23 * Math.sin(y / 55);
}

/** Main valley water surface elevation (gently sloping south downstream). */
export function mainRiverValleyZ(y: number): number {
  return clamp(-0.28 + 0.00033 * y, -0.45, -0.16);
}

/** Shortest distance from point (x, y) to polyline and interpolation parameter t in [0, 1]. */
function distToPolyline(
  x: number,
  y: number,
  pts: ReadonlyArray<[number, number]>
): { dist: number; t: number } {
  let bestD = Infinity;
  let bestT = 0;
  let totalLen = 0;
  const cumLen = [0];
  for (let i = 1; i < pts.length; i++) {
    totalLen += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
    cumLen.push(totalLen);
  }
  const denom = Math.max(1e-6, totalLen);
  for (let i = 1; i < pts.length; i++) {
    const ax = pts[i - 1][0];
    const ay = pts[i - 1][1];
    const bx = pts[i][0];
    const by = pts[i][1];
    const abx = bx - ax;
    const aby = by - ay;
    const ab2 = abx * abx + aby * aby;
    const u = ab2 > 1e-8 ? clamp(((x - ax) * abx + (y - ay) * aby) / ab2, 0, 1) : 0;
    const px = ax + u * abx;
    const py = ay + u * aby;
    const d = Math.hypot(x - px, y - py);
    if (d < bestD) {
      bestD = d;
      bestT = (cumLen[i - 1] + u * Math.sqrt(ab2)) / denom;
    }
  }
  return { dist: bestD, t: bestT };
}

/** Organic pond radius helper. */
function pondRadiusAt(dx: number, dy: number, baseR: number, phase = 0): number {
  const th = Math.atan2(dy, dx);
  return baseR * (1 + 0.16 * Math.sin(3 * th + phase) + 0.10 * Math.cos(5 * th - phase * 0.7));
}

// Eastern Highland Tarn & Tributary Creek (well clear of all 24 routes & substation at 160,-30)
const TARN_CENTER: [number, number] = [62, 138];
const TARN_BASE_R = 25.5;
const TARN_WATER_Z = -0.14;

const TRIBUTARY_PTS: Array<[number, number]> = [
  [62, 138],
  [44, 120],
  [18, 96],
  [-12, 74],
  [-48, 52],
  [-82, 36],
  [-116, 25],
  [-153, 18],
];
const TRIBUTARY_HALF_W = 5.8;

// Southern Woodland Pond & Outlet Brook (well clear of dev_00, dev_06, dev_07, confirm_05, protection_07)
const POND_CENTER: [number, number] = [-16, -285];
const POND_BASE_R = 20.5;
const POND_WATER_Z = -0.30;

const BROOK_PTS: Array<[number, number]> = [
  [-18, -287],
  [-42, -295],
  [-68, -304],
  [-96, -312],
  [-126, -320],
  [-154, -326],
];
const BROOK_HALF_W = 4.4;

// Protected route start/goal terminals so water carving never submerges a route endpoint
const PROTECTED_POINTS: Array<[number, number]> = [
  [stationX, stationY],
];

/**
 * Evaluate water target elevation & carve depth factor (purely analytical, used for both
 * heightfield carving and fast runtime water queries).
 */
function sampleFeatureRaw(x: number, y: number): {
  waterZ: number;
  bankDistM: number;
  flowSpeed: number;
  isMountainCascade: boolean;
  carveAmount: number;
} | null {
  let bestWaterZ = -Infinity;
  let bestBankDist = Infinity;
  let bestFlow = 0;
  let bestCascade = false;
  let bestCarve = 0;
  let hit = false;

  // 1. Main Highland River (follows existing canyon along y in [-500, 500])
  const rx = mainRiverCenterX(y);
  const dxMain = Math.abs(x - rx);
  const halfWMain = y > 345 ? 5.6 : 9.4 + 2.4 * Math.sin(y * 0.032 + 0.5);
  const bankMain = Math.max(0, dxMain - halfWMain);
  if (dxMain < halfWMain + 18) {
    hit = true;
    const zVal = mainRiverValleyZ(y);
    const isCasc = y > 345;
    if (bankMain < bestBankDist) {
      bestBankDist = bankMain;
      bestWaterZ = zVal;
      bestFlow = isCasc ? 1.45 : 0.78;
      bestCascade = isCasc;
    }
    if (y > 330) {
      // Softly carve upper mountain headwaters gorge so stream feeds smoothly into valley
      const gorgeFade = fade5((y - 330) / 30);
      const profile = 1 - fade5((dxMain - 2.2) / 9.5);
      bestCarve = Math.max(bestCarve, profile * gorgeFade * 2.1);
    }
  }

  // 2. Eastern Highland Tarn
  const tdX = x - TARN_CENTER[0];
  const tdY = y - TARN_CENTER[1];
  const tDist = Math.hypot(tdX, tdY);
  if (tDist < TARN_BASE_R + 22) {
    const tRad = pondRadiusAt(tdX, tdY, TARN_BASE_R, 0.4);
    const bankT = Math.max(0, tDist - tRad);
    if (bankT < bestBankDist) {
      hit = true;
      bestBankDist = bankT;
      bestWaterZ = TARN_WATER_Z;
      bestFlow = 0.14;
      bestCascade = false;
    }
    if (tDist < tRad + 8.5) {
      const p = 1 - fade5((tDist - tRad * 0.42) / (tRad * 0.58 + 7.5));
      bestCarve = Math.max(bestCarve, p * 2.45);
    }
  }

  // 3. Eastern Tributary Creek
  if (x > -175 && x < 85 && y > -2 && y < 160) {
    const { dist, t } = distToPolyline(x, y, TRIBUTARY_PTS);
    const hw = TRIBUTARY_HALF_W + 1.0 * Math.sin(t * Math.PI);
    const bankC = Math.max(0, dist - hw);
    if (dist < hw + 15) {
      const wZ = TARN_WATER_Z * (1 - t) + mainRiverValleyZ(18) * t;
      if (bankC < bestBankDist) {
        hit = true;
        bestBankDist = bankC;
        bestWaterZ = wZ;
        bestFlow = 0.58;
        bestCascade = false;
      }
      if (dist < hw + 6.5) {
        const p = 1 - fade5((dist - hw * 0.45) / (hw * 0.55 + 6.0));
        bestCarve = Math.max(bestCarve, p * 2.0);
      }
    }
  }

  // 4. Southern Woodland Pond
  const pdX = x - POND_CENTER[0];
  const pdY = y - POND_CENTER[1];
  const pDist = Math.hypot(pdX, pdY);
  if (pDist < POND_BASE_R + 20) {
    const pRad = pondRadiusAt(pdX, pdY, POND_BASE_R, 1.9);
    const bankP = Math.max(0, pDist - pRad);
    if (bankP < bestBankDist) {
      hit = true;
      bestBankDist = bankP;
      bestWaterZ = POND_WATER_Z;
      bestFlow = 0.12;
      bestCascade = false;
    }
    if (pDist < pRad + 7.5) {
      const p = 1 - fade5((pDist - pRad * 0.40) / (pRad * 0.60 + 6.5));
      bestCarve = Math.max(bestCarve, p * 2.35);
    }
  }

  // 5. Southern Outlet Brook
  if (x > -175 && x < 2 && y > -348 && y < -268) {
    const { dist, t } = distToPolyline(x, y, BROOK_PTS);
    const hw = BROOK_HALF_W;
    const bankB = Math.max(0, dist - hw);
    if (dist < hw + 14) {
      const wZ = POND_WATER_Z * (1 - t) + mainRiverValleyZ(-326) * t;
      if (bankB < bestBankDist) {
        hit = true;
        bestBankDist = bankB;
        bestWaterZ = wZ;
        bestFlow = 0.46;
        bestCascade = false;
      }
      if (dist < hw + 5.5) {
        const p = 1 - fade5((dist - hw * 0.42) / (hw * 0.58 + 5.2));
        bestCarve = Math.max(bestCarve, p * 1.85);
      }
    }
  }

  if (!hit) return null;
  return {
    waterZ: bestWaterZ,
    bankDistM: bestBankDist,
    flowSpeed: bestFlow,
    isMountainCascade: bestCascade,
    carveAmount: bestCarve,
  };
}

/**
 * Carve the Highland Tarn, Tributary Creek, Woodland Pond, Outlet Brook, and upper mountain
 * headwaters gorge into `heights`, preserving the substation yard & all route terminals.
 */
export function applyWaterCarving(
  heights: Float32Array,
  gridSize: number,
  stepM: number,
  routeTerminals: ReadonlyArray<[number, number]> = []
): void {
  const safePts = [...PROTECTED_POINTS, ...routeTerminals];
  for (let r = 0; r < gridSize; r++) {
    const y = -500 + r * stepM;
    for (let c = 0; c < gridSize; c++) {
      const x = -500 + c * stepM;
      if (yardDistance(x, y) < 12) continue;

      const f = sampleFeatureRaw(x, y);
      if (!f || f.carveAmount <= 1e-4) continue;

      // Never lower terrain near route start/goal terminals
      let terminalGuard = 1;
      for (let i = 0; i < safePts.length; i++) {
        const d = Math.hypot(x - safePts[i][0], y - safePts[i][1]);
        if (d < 10) {
          terminalGuard = 0;
          break;
        }
        if (d < 18) {
          terminalGuard = Math.min(terminalGuard, fade5((d - 10) / 8));
        }
      }
      if (terminalGuard <= 1e-4) continue;

      const idx = r * gridSize + c;
      const curZ = heights[idx];
      let targetZ = curZ - f.carveAmount * terminalGuard;

      // For ponds and tributary creeks, carve smoothly down to a gentle riverbed below waterZ
      if (!f.isMountainCascade) {
        const bedTarget = f.waterZ - 1.35 * clamp(f.carveAmount / 1.85, 0, 1.15);
        const blend = clamp(f.carveAmount / 1.85, 0, 1) * terminalGuard;
        targetZ = Math.min(targetZ, curZ * (1 - blend) + Math.min(curZ, bedTarget) * blend);
      }

      heights[idx] = targetZ;
    }
  }
}

export interface WaterSample {
  hasWater: boolean;
  waterZ: number;
  depth: number;
  bankDistM: number;
  flowSpeed: number;
}

/**
 * Sample analytical water presence, surface elevation, depth, and bank distance at (x, y).
 */
export function sampleWaterInfo(x: number, y: number, groundZ: number): WaterSample {
  const f = sampleFeatureRaw(x, y);
  if (!f) {
    return { hasWater: false, waterZ: -999, depth: -999, bankDistM: 999, flowSpeed: 0 };
  }
  const waterZ = f.isMountainCascade ? Math.max(f.waterZ, groundZ + 0.55) : f.waterZ;
  const inChannel = f.bankDistM <= 0.1;
  const depth = inChannel ? waterZ - groundZ : Math.min(0, waterZ - groundZ);
  const hasWater = f.isMountainCascade ? inChannel : inChannel && depth > 0.0;
  // Estimate bank distance cleanly from depth when inside/near main canyon
  let bankDistM = f.bankDistM;
  if (!f.isMountainCascade && hasWater) {
    bankDistM = 0;
  } else if (!f.isMountainCascade && f.bankDistM === 0 && depth <= 0) {
    bankDistM = Math.max(0.15, -depth * 2.2);
  }
  return {
    hasWater,
    waterZ,
    depth,
    bankDistM,
    flowSpeed: f.flowSpeed,
  };
}

function sampleCanopyAt(t: TerrainData, x: number, y: number): number {
  if (!t.canopyDensity) return 0;
  const c = Math.max(0, Math.min(t.cols - 1, Math.round((x - t.minX) / t.stepX)));
  const r = Math.max(0, Math.min(t.rows - 1, Math.round((y - t.minY) / t.stepY)));
  return t.canopyDensity[r * t.cols + c];
}

/** Build a smooth Catmull-Rom ribbon geometry following a 2D polyline. */
function buildRibbonGeometry(
  terrain: TerrainData,
  pts: Array<[number, number]>,
  halfWidthFn: (y: number, t: number) => number,
  waterZFn: (x: number, y: number, t: number) => number,
  flowFn: (y: number, t: number) => number,
  segAlong: number,
  segAcross: number
): T.BufferGeometry {
  const curve = new T.CatmullRomCurve3(pts.map(([x, y]) => new T.Vector3(x, y, 0)));
  const positions: number[] = [];
  const uvs: number[] = [];
  const depths: number[] = [];
  const flows: number[] = [];
  const canopies: number[] = [];
  const indices: number[] = [];

  let arcLen = 0;
  let prevP = curve.getPoint(0);

  for (let i = 0; i <= segAlong; i++) {
    const t = i / segAlong;
    const p = curve.getPoint(t);
    const tang = curve.getTangent(t);
    arcLen += p.distanceTo(prevP);
    prevP = p;

    // Perpendicular normal in XY
    const nx = -tang.y;
    const ny = tang.x;
    const nLen = Math.hypot(nx, ny) || 1;
    const px = nx / nLen;
    const py = ny / nLen;

    const hw = halfWidthFn(p.y, t);
    const flow = flowFn(p.y, t);

    for (let j = 0; j <= segAcross; j++) {
      const u = j / segAcross;
      const offset = (u * 2 - 1) * hw;
      const wx = clamp(p.x + px * offset, -499.5, 499.5);
      const wy = clamp(p.y + py * offset, -499.5, 499.5);
      const bedZ = sampleTerrainHeight(terrain, wx, wy);
      const wZ = waterZFn(wx, wy, t);
      const d = Math.max(-0.25, wZ - bedZ);

      // Three.js Y-up coords: (x, z, -y)
      positions.push(wx, wZ, -wy);
      uvs.push(offset * 0.08, arcLen * 0.08);
      depths.push(d);
      flows.push(flow);
      canopies.push(sampleCanopyAt(terrain, wx, wy));
    }
  }

  const rowStride = segAcross + 1;
  for (let i = 0; i < segAlong; i++) {
    for (let j = 0; j < segAcross; j++) {
      const a = i * rowStride + j;
      const b = a + 1;
      const c = a + rowStride;
      const d = c + 1;
      indices.push(a, c, b, b, c, d);
    }
  }

  const geo = new T.BufferGeometry();
  geo.setAttribute('position', new T.Float32BufferAttribute(positions, 3));
  geo.setAttribute('uv', new T.Float32BufferAttribute(uvs, 2));
  geo.setAttribute('aDepth', new T.Float32BufferAttribute(depths, 1));
  geo.setAttribute('aFlow', new T.Float32BufferAttribute(flows, 1));
  geo.setAttribute('aCanopy', new T.Float32BufferAttribute(canopies, 1));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  return geo;
}

/** Build an organic pond disc geometry slightly wider than the shoreline so depth fades cleanly. */
function buildPondGeometry(
  terrain: TerrainData,
  center: [number, number],
  baseR: number,
  waterZ: number,
  phase: number,
  rings = 14,
  sectors = 56
): T.BufferGeometry {
  const positions: number[] = [];
  const uvs: number[] = [];
  const depths: number[] = [];
  const flows: number[] = [];
  const canopies: number[] = [];
  const indices: number[] = [];

  const [cx, cy] = center;
  const centerDepth = Math.max(0.1, waterZ - sampleTerrainHeight(terrain, cx, cy));
  positions.push(cx, waterZ, -cy);
  uvs.push(0, 0);
  depths.push(centerDepth);
  flows.push(0.14);
  canopies.push(sampleCanopyAt(terrain, cx, cy));

  for (let ri = 1; ri <= rings; ri++) {
    const rf = ri / rings;
    for (let si = 0; si <= sectors; si++) {
      const th = (si / sectors) * Math.PI * 2;
      const maxR = baseR * 1.18 * (1 + 0.16 * Math.sin(3 * th + phase) + 0.10 * Math.cos(5 * th - phase * 0.7));
      const r = maxR * rf;
      const wx = cx + Math.cos(th) * r;
      const wy = cy + Math.sin(th) * r;
      const bedZ = sampleTerrainHeight(terrain, wx, wy);
      positions.push(wx, waterZ, -wy);
      uvs.push((wx - cx) * 0.08, (wy - cy) * 0.08);
      depths.push(Math.max(-0.25, waterZ - bedZ));
      flows.push(0.14);
      canopies.push(sampleCanopyAt(terrain, wx, wy));
    }
  }

  const ringStride = sectors + 1;
  // Center fan
  for (let si = 0; si < sectors; si++) {
    indices.push(0, 1 + si, 1 + si + 1);
  }
  for (let ri = 1; ri < rings; ri++) {
    const startA = 1 + (ri - 1) * ringStride;
    const startB = 1 + ri * ringStride;
    for (let si = 0; si < sectors; si++) {
      indices.push(startA + si, startB + si, startA + si + 1);
      indices.push(startA + si + 1, startB + si, startB + si + 1);
    }
  }

  const geo = new T.BufferGeometry();
  geo.setAttribute('position', new T.Float32BufferAttribute(positions, 3));
  geo.setAttribute('uv', new T.Float32BufferAttribute(uvs, 2));
  geo.setAttribute('aDepth', new T.Float32BufferAttribute(depths, 1));
  geo.setAttribute('aFlow', new T.Float32BufferAttribute(flows, 1));
  geo.setAttribute('aCanopy', new T.Float32BufferAttribute(canopies, 1));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  return geo;
}

const WATER_VERTEX = /* glsl */ `
  attribute float aDepth;
  attribute float aFlow;
  attribute float aCanopy;
  varying vec2 vUv;
  varying float vDepth;
  varying float vFlow;
  varying float vCanopy;
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;
  varying float vFogDepth;
  uniform float uTime;

  void main() {
    vUv = uv;
    vDepth = aDepth;
    vFlow = aFlow;
    vCanopy = aCanopy;
    vec3 p = position;
    float waveAmp = smoothstep(0.0, 0.35, aDepth) * (0.018 + 0.015 * aFlow);
    p.y += sin(p.x * 0.45 + uTime * (1.2 + aFlow)) * cos(p.z * 0.38 - uTime * (0.9 + aFlow * 0.8)) * waveAmp;
    vec4 worldPos = modelMatrix * vec4(p, 1.0);
    vWorldPos = worldPos.xyz;
    vWorldNormal = normalize(mat3(modelMatrix) * normal);
    vec4 mvPos = viewMatrix * worldPos;
    vFogDepth = -mvPos.z;
    gl_Position = projectionMatrix * mvPos;
  }
`;

const WATER_FRAGMENT = /* glsl */ `
  uniform sampler2D uNormalMap;
  uniform float uTime;
  uniform vec3 uSunDir;
  uniform vec3 uSunColor;
  uniform vec3 uSkyColor;
  uniform vec3 uFogColor;
  uniform float uFogDensity;
  uniform float uIsDark;

  varying vec2 vUv;
  varying float vDepth;
  varying float vFlow;
  varying float vCanopy;
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;
  varying float vFogDepth;

  void main() {
    if (vDepth <= -0.02) discard;

    // Dual-octave scrolling tangent-space ripple normals
    vec2 uv1 = vUv * 1.15 + vec2(uTime * 0.02 * vFlow, -uTime * 0.22 * vFlow);
    vec2 uv2 = vUv * 2.35 + vec2(-uTime * 0.04 * vFlow, -uTime * 0.34 * vFlow) + vec2(0.37, 0.61);
    vec3 n1 = texture2D(uNormalMap, uv1).rgb * 2.0 - 1.0;
    vec3 n2 = texture2D(uNormalMap, uv2).rgb * 2.0 - 1.0;
    vec3 ripple = normalize(vec3((n1.x + n2.x) * (0.55 + 0.35 * vFlow), 1.0, (n1.y + n2.y) * (0.55 + 0.35 * vFlow)));

    // Blend surface slope normal with animated ripple
    vec3 N = normalize(mix(vWorldNormal, ripple, 0.52));
    vec3 V = normalize(cameraPosition - vWorldPos);
    float NoV = max(dot(N, V), 0.0);

    // Depth-based alpine water absorption
    float depthT = clamp(vDepth / 2.2, 0.0, 1.0);
    vec3 shallowCol = mix(vec3(0.24, 0.54, 0.48), vec3(0.08, 0.22, 0.26), uIsDark);
    vec3 midCol     = mix(vec3(0.09, 0.36, 0.43), vec3(0.04, 0.14, 0.20), uIsDark);
    vec3 deepCol    = mix(vec3(0.04, 0.18, 0.25), vec3(0.02, 0.08, 0.14), uIsDark);
    vec3 waterBody = mix(shallowCol, midCol, smoothstep(0.0, 0.48, depthT));
    waterBody = mix(waterBody, deepCol, smoothstep(0.35, 1.0, depthT));

    // Schlick Fresnel sky reflection (tinted emerald-shaded under overhanging riverside canopies)
    float fresnel = 0.04 + 0.96 * pow(1.0 - NoV, 4.0);
    vec3 skyRefl = mix(uSkyColor, vec3(0.11, 0.18, 0.28), uIsDark);
    skyRefl = mix(skyRefl, vec3(0.08, 0.20, 0.14), clamp(vCanopy, 0.0, 1.0) * 0.55);
    waterBody *= (1.0 - 0.34 * clamp(vCanopy, 0.0, 1.0));
    vec3 col = mix(waterBody, skyRefl, clamp(fresnel * 0.78, 0.0, 0.85));

    // Sun specular glints matching active lighting preset color (attenuated by overhead foliage)
    vec3 L = normalize(uSunDir);
    vec3 H = normalize(L + V);
    float spec = pow(max(dot(N, H), 0.0), 96.0) * (1.0 - 0.72 * clamp(vCanopy, 0.0, 1.0));
    col += mix(uSunColor, vec3(0.45, 0.65, 0.85), uIsDark) * spec * 1.15;

    // Animated shoreline & mountain rapid white foam
    float foamNoise = (n1.x * 0.5 + n2.y * 0.5) * 0.5 + 0.5;
    float shoreFoam = smoothstep(0.34, 0.02, vDepth) * smoothstep(0.36, 0.72, foamNoise + 0.18);
    float rapidFoam = smoothstep(0.95, 1.45, vFlow) * smoothstep(0.38, 0.80, foamNoise + 0.1);
    float foam = clamp(shoreFoam * 0.72 + rapidFoam * 0.58, 0.0, 0.88);
    col = mix(col, mix(vec3(0.92, 0.96, 0.98), vec3(0.48, 0.62, 0.72), uIsDark), foam);

    // Match scene exponential fog
    float fogFactor = 1.0 - exp(-uFogDensity * uFogDensity * vFogDepth * vFogDepth);
    col = mix(col, uFogColor, clamp(fogFactor, 0.0, 1.0));

    // Soft shoreline alpha fade so pebbles peek smoothly beneath shallow edges
    float alpha = smoothstep(0.0, 0.16, vDepth) * mix(0.62, 0.92, depthT);
    alpha = max(alpha, foam * 0.62 * smoothstep(0.0, 0.08, vDepth));

    gl_FragColor = vec4(col, clamp(alpha, 0.0, 0.95));
  }
`;

export function waterLayer(t: TerrainData, root: T.Group, failed?: () => void) {
  const normalTex = new T.TextureLoader().load(
    '/assets/highlands/water_normal.png',
    undefined,
    undefined,
    failed
  );
  normalTex.wrapS = normalTex.wrapT = T.RepeatWrapping;
  normalTex.anisotropy = 4;

  const mat = new T.ShaderMaterial({
    vertexShader: WATER_VERTEX,
    fragmentShader: WATER_FRAGMENT,
    uniforms: {
      uNormalMap: { value: normalTex },
      uTime: { value: 0 },
      uSunDir: { value: new T.Vector3(0.55, 0.72, 0.42).normalize() },
      uSunColor: { value: new T.Color(0xfff5e0) },
      uSkyColor: { value: new T.Color(0xc9dff0) },
      uFogColor: { value: new T.Color(0xcfdde9) },
      uFogDensity: { value: 0.0011 },
      uIsDark: { value: 0 },
    },
    transparent: true,
    depthWrite: false,
    side: T.DoubleSide,
  });

  const group = new T.Group();
  group.name = 'highlands_water_layer';
  const geos: T.BufferGeometry[] = [];

  // 1. Main Highland River (south to north along canyon + upper headwaters cascade)
  const mainPts: Array<[number, number]> = [];
  for (let i = 0; i <= 40; i++) {
    const y = -499 + (i / 40) * 998;
    mainPts.push([mainRiverCenterX(y), y]);
  }
  const mainGeo = buildRibbonGeometry(
    t,
    mainPts,
    (y) => (y > 345 ? 7.0 : 12.2 + 2.4 * Math.sin(y * 0.032 + 0.5)),
    (wx, wy) => {
      const base = mainRiverValleyZ(wy);
      if (wy > 340) {
        const bedCenter = sampleTerrainHeight(t, mainRiverCenterX(wy), wy);
        return Math.max(base, bedCenter + 0.62);
      }
      void wx;
      return base;
    },
    (y) => (y > 345 ? 1.45 : 0.78),
    360,
    12
  );
  geos.push(mainGeo);

  // 2. Eastern Tributary Creek (Highland Tarn -> Main River)
  const tribGeo = buildRibbonGeometry(
    t,
    TRIBUTARY_PTS,
    (_y, s) => TRIBUTARY_HALF_W * 1.28 + 1.0 * Math.sin(s * Math.PI),
    (_x, _y, s) => TARN_WATER_Z * (1 - s) + mainRiverValleyZ(18) * s,
    () => 0.58,
    90,
    8
  );
  geos.push(tribGeo);

  // 3. Southern Outlet Brook (Woodland Pond -> Main River)
  const brookGeo = buildRibbonGeometry(
    t,
    BROOK_PTS,
    () => BROOK_HALF_W * 1.32,
    (_x, _y, s) => POND_WATER_Z * (1 - s) + mainRiverValleyZ(-326) * s,
    () => 0.46,
    60,
    6
  );
  geos.push(brookGeo);

  // 4. Highland Tarn (eastern pond)
  const tarnGeo = buildPondGeometry(t, TARN_CENTER, TARN_BASE_R, TARN_WATER_Z, 0.4, 14, 56);
  geos.push(tarnGeo);

  // 5. Southern Woodland Pond
  const pondGeo = buildPondGeometry(t, POND_CENTER, POND_BASE_R, POND_WATER_Z, 1.9, 12, 48);
  geos.push(pondGeo);

  for (const g of geos) {
    const mesh = new T.Mesh(g, mat);
    mesh.renderOrder = 2;
    mesh.receiveShadow = false;
    group.add(mesh);
  }
  root.add(group);

  return {
    update(
      timeSec: number,
      sunDir?: T.Vector3,
      isDark = false,
      atmosphere?: {
        skyColorHex: number;
        fogColorHex: number;
        fogDensity: number;
        sunColorHex: number;
      }
    ) {
      mat.uniforms.uTime.value = timeSec;
      if (sunDir) mat.uniforms.uSunDir.value.copy(sunDir).normalize();
      mat.uniforms.uIsDark.value = isDark ? 1.0 : 0.0;
      if (isDark) {
        mat.uniforms.uSunColor.value.setHex(0x88b2e8);
        mat.uniforms.uSkyColor.value.setHex(0x1f3045);
        mat.uniforms.uFogColor.value.setHex(0x070c16);
        mat.uniforms.uFogDensity.value = 0.0014;
      } else if (atmosphere) {
        mat.uniforms.uSunColor.value.setHex(atmosphere.sunColorHex);
        mat.uniforms.uSkyColor.value.setHex(atmosphere.skyColorHex);
        mat.uniforms.uFogColor.value.setHex(atmosphere.fogColorHex);
        mat.uniforms.uFogDensity.value = atmosphere.fogDensity;
      } else {
        mat.uniforms.uSunColor.value.setHex(0xfff5e0);
        mat.uniforms.uSkyColor.value.setHex(0xc9dff0);
        mat.uniforms.uFogColor.value.setHex(0xcfdde9);
        mat.uniforms.uFogDensity.value = 0.0011;
      }
    },
    dispose() {
      group.removeFromParent();
      for (const g of geos) g.dispose();
      mat.dispose();
      normalTex.dispose();
    },
  };
}
