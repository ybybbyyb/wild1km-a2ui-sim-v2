import { stationX, stationY, yardDistance } from './station';
import type { TaskRoute } from './types';
import { mainRiverCenterX, sampleWaterInfo } from './water';

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function fade5(t: number): number {
  const c = clamp(t, 0, 1);
  return c * c * c * (c * (c * 6 - 15) + 10);
}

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

function makePerlinNoise(period: number, rng: () => number): (x: number, y: number) => number {
  const offX = rng();
  const offY = rng();
  const nCells = Math.ceil(1100 / period) + 6;
  const gx = new Float32Array(nCells * nCells);
  const gy = new Float32Array(nCells * nCells);
  for (let i = 0; i < nCells * nCells; i++) {
    const theta = rng() * Math.PI * 2;
    gx[i] = Math.cos(theta);
    gy[i] = Math.sin(theta);
  }
  return (x: number, y: number) => {
    const tx = (x + 550) / period + offX;
    const ty = (y + 550) / period + offY;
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

function distToSegmentXY(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number
): number {
  const abx = bx - ax;
  const aby = by - ay;
  const ab2 = abx * abx + aby * aby;
  if (ab2 <= 1e-8) return Math.hypot(px - ax, py - ay);
  const t = clamp(((px - ax) * abx + (py - ay) * aby) / ab2, 0, 1);
  return Math.hypot(px - (ax + t * abx), py - (ay + t * aby));
}

/** Separable box blur for fast high-pass DEM detail extraction. */
function boxBlurSeparable(
  src: Float32Array,
  gridSize: number,
  radius: number
): Float32Array {
  const temp = new Float32Array(src.length);
  const dst = new Float32Array(src.length);

  // Horizontal pass
  for (let r = 0; r < gridSize; r++) {
    const rowOff = r * gridSize;
    let sum = 0;
    let count = 0;
    for (let c = 0; c <= Math.min(gridSize - 1, radius); c++) {
      sum += src[rowOff + c];
      count++;
    }
    for (let c = 0; c < gridSize; c++) {
      temp[rowOff + c] = sum / count;
      const addC = c + radius + 1;
      const remC = c - radius;
      if (addC < gridSize) {
        sum += src[rowOff + addC];
        count++;
      }
      if (remC >= 0) {
        sum -= src[rowOff + remC];
        count--;
      }
    }
  }

  // Vertical pass
  for (let c = 0; c < gridSize; c++) {
    let sum = 0;
    let count = 0;
    for (let r = 0; r <= Math.min(gridSize - 1, radius); r++) {
      sum += temp[r * gridSize + c];
      count++;
    }
    for (let r = 0; r < gridSize; r++) {
      dst[r * gridSize + c] = sum / count;
      const addR = r + radius + 1;
      const remR = r - radius;
      if (addR < gridSize) {
        sum += temp[addR * gridSize + c];
        count++;
      }
      if (remR >= 0) {
        sum -= temp[remR * gridSize + c];
        count--;
      }
    }
  }

  return dst;
}

/**
 * Amplify local topographic relief inspired by real DEM geomorphology:
 * - High-pass boosts real DEM ridges, gullies, and spurs
 * - Adds deterministic multi-scale ridged alpine spurs, meso hillocks/terraces, and micro mounds
 * - Preserves substation flat yard and incised river/pond basins while lifting steep canyon banks
 * - Attenuates steep micro bumps along the 24 route corridors so navigation stays traversable
 */
export function applyTopographicRelief(
  heights: Float32Array,
  gridSize: number,
  stepM: number,
  seed: number,
  routes: ReadonlyArray<TaskRoute>
): void {
  const stC = clamp(Math.round((stationX + 500) / stepM), 0, gridSize - 1);
  const stR = clamp(Math.round((stationY + 500) / stepM), 0, gridSize - 1);
  const stationLevel = heights[stR * gridSize + stC];

  // Fast separable 30m box-blur for real DEM high-pass detail amplification
  const smooth = boxBlurSeparable(heights, gridSize, 12);

  const rng = createRng((seed ^ 0x51a7c3d9) >>> 0);
  const warpX = makePerlinNoise(95, rng);
  const warpY = makePerlinNoise(95, rng);
  const macroA = makePerlinNoise(110, rng);
  const macroB = makePerlinNoise(78, rng);
  const meso = makePerlinNoise(42, rng);
  const micro = makePerlinNoise(17, rng);

  // Pre-cache route bounding boxes for fast corridor checks
  const routeSegs = routes.map((rt) => {
    const ax = rt.start_xyz[0];
    const ay = rt.start_xyz[1];
    const bx = rt.goal_xyz[0];
    const by = rt.goal_xyz[1];
    return {
      ax,
      ay,
      bx,
      by,
      minX: Math.min(ax, bx) - 18,
      maxX: Math.max(ax, bx) + 18,
      minY: Math.min(ay, by) - 18,
      maxY: Math.max(ay, by) + 18,
    };
  });

  for (let r = 0; r < gridSize; r++) {
    const y = -500 + r * stepM;
    const rxMain = mainRiverCenterX(y);
    for (let c = 0; c < gridSize; c++) {
      const x = -500 + c * stepM;
      const yardD = yardDistance(x, y);
      if (yardD <= 4.0) continue;

      const idx = r * gridSize + c;
      const baseZ = heights[idx];
      const stationMask = fade5(clamp((yardD - 4.0) / 16.0, 0, 1));

      // Keep riverbeds & pond basins deeply incised while raising canyon banks
      const wInfo = sampleWaterInfo(x, y, baseZ);
      const riverDx = Math.abs(x - rxMain);
      const bankDist = Math.min(wInfo.bankDistM, Math.max(0, riverDx - 8.5));
      const riverMask = fade5(clamp((bankDist - 1.0) / 16.0, 0, 1));

      // Step A: Real DEM high-pass & highland ridge boost
      const highPass = baseZ - smooth[idx];
      const highlandBoost = baseZ > 6.0 ? (baseZ - 6.0) * 0.22 : 0;

      // Step B: Domain-warped multi-scale ridged alpine relief
      const wx = x + warpX(x, y) * 26.0;
      const wy = y + warpY(x, y) * 26.0;

      // Macro alpine spurs & moraines (±6.2 m)
      const rA = 1.0 - Math.abs(macroA(wx, wy) * 1.9);
      const rB = 1.0 - Math.abs(macroB(wx + 31, wy - 47) * 1.9);
      const ridged = (rA * 0.65 + rB * 0.35 - 0.52) * 12.4;

      // Meso hillocks & soft contour terraces (±4.0 m)
      const mRaw = meso(wx * 1.04 - 18, wy * 1.04 + 24) * 1.85;
      const terrace = mRaw + Math.sin(mRaw * Math.PI * 1.25) * 0.12;
      const mesoDelta = clamp(terrace, -1.25, 1.25) * 3.8;

      // Micro undulations & rocky hummocks (±1.55 m)
      const microDelta = micro(x + 9, y - 13) * 2.55;

      // Attenuate steepest short-wavelength bumps on route corridors while keeping rolling hills
      let corrFactor = 1.0;
      for (let i = 0; i < routeSegs.length; i++) {
        const s = routeSegs[i];
        if (x < s.minX || x > s.maxX || y < s.minY || y > s.maxY) continue;
        const d = distToSegmentXY(x, y, s.ax, s.ay, s.bx, s.by);
        if (d < 16.0) {
          const f = fade5(clamp((d - 7.0) / 9.0, 0, 1));
          if (f < corrFactor) corrFactor = f;
        }
      }
      const macroScale = 0.75 + 0.25 * corrFactor;
      const mesoScale = 0.62 + 0.38 * corrFactor;
      const microScale = 0.30 + 0.70 * corrFactor;

      const synthDelta =
        (ridged * macroScale + mesoDelta * mesoScale + microDelta * microScale) * riverMask;

      // Only lift positive relief away from the water channel so valleys stay sculpted
      const detailDelta = highPass * 0.85 * (highPass > 0 ? riverMask : 1.0) + highlandBoost;
      const enhancedZ = baseZ + detailDelta + synthDelta;

      heights[idx] = stationLevel + (enhancedZ - stationLevel) * stationMask;
    }
  }
}
