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

interface CliffFeature {
  cx: number;
  cy: number;
  dirX: number;
  dirY: number;
  halfLen: number;
  backLen: number;
  heightM: number;
  sharpness: number;
  boundR: number;
}

interface EarthenSlopeFeature {
  cx: number;
  cy: number;
  dirX: number;
  dirY: number;
  halfLen: number;
  slopeRun: number;
  backLen: number;
  heightM: number;
  boundR: number;
}

function makeCliff(
  cx: number,
  cy: number,
  dx: number,
  dy: number,
  halfLen: number,
  backLen: number,
  heightM: number,
  sharpness: number
): CliffFeature {
  const len = Math.hypot(dx, dy) || 1;
  return {
    cx,
    cy,
    dirX: dx / len,
    dirY: dy / len,
    halfLen,
    backLen,
    heightM,
    sharpness,
    boundR: Math.hypot(halfLen + 14, Math.max(backLen, 26) + 14),
  };
}

function makeEarthenSlope(
  cx: number,
  cy: number,
  dx: number,
  dy: number,
  halfLen: number,
  slopeRun: number,
  backLen: number,
  heightM: number
): EarthenSlopeFeature {
  const len = Math.hypot(dx, dy) || 1;
  return {
    cx,
    cy,
    dirX: dx / len,
    dirY: dy / len,
    halfLen,
    slopeRun,
    backLen,
    heightM,
    boundR: Math.hypot(halfLen + 12, Math.max(slopeRun, backLen + 12) + 12),
  };
}

// 8 dramatic sheer rock cliffs / terraced escarpments placed cleanly outside yard & routes
const CLIFF_FEATURES: CliffFeature[] = [
  makeCliff(-116, -282, -0.92, -0.39, 58, 48, 22, 2.3), // East Canyon Bluff (facing dev_00)
  makeCliff(-188, -48, 0.96, 0.28, 66, 54, 25, 2.4),    // North Canyon Gorge Wall
  makeCliff(96, 180, -0.75, -0.66, 64, 58, 24, 2.3),    // Highland Tarn Escarpment
  makeCliff(-24, 48, 0.15, -0.99, 60, 50, 21, 2.4),     // Central Ridge Crag
  makeCliff(-348, -282, 0.94, -0.34, 65, 55, 26, 2.5),  // Southwest Rim Bluff
  makeCliff(196, 118, -0.25, -0.97, 72, 58, 23, 2.4),   // Substation North Backdrop Cliff
  makeCliff(248, -242, -0.86, 0.51, 66, 54, 22, 2.4),   // Southeast Valley Bluff
  makeCliff(-175, 292, 0.68, -0.73, 76, 62, 28, 2.5),   // Northern Alpine Headwall
];

// 8 broad sweeping bare-earth slopes / clay embankments (大土坡)
const EARTHEN_SLOPE_FEATURES: EarthenSlopeFeature[] = [
  makeEarthenSlope(-248, -312, 0.78, -0.62, 52, 34, 48, 17.0),   // Dev00 Front-Left Big Earthen Slope
  makeEarthenSlope(-178, -326, -0.76, -0.65, 34, 24, 26, 12.5),  // Dev00 Front-Right Canyon Earth Bank
  makeEarthenSlope(-10, -78, -0.95, 0.31, 66, 40, 54, 18.0),     // Central Valley Clay Embankment
  makeEarthenSlope(38, 72, 0.22, 0.97, 60, 38, 52, 16.5),        // East Tarn Southern Earth Slope
  makeEarthenSlope(-288, 95, 0.94, -0.34, 70, 44, 58, 20.0),     // West Highlands Landslide Slope
  makeEarthenSlope(282, -105, -0.82, 0.57, 68, 42, 56, 19.0),    // Substation South-East Earthen Berm
  makeEarthenSlope(135, 295, -0.65, -0.76, 64, 40, 52, 18.0),    // North-Central Loam Slope
  makeEarthenSlope(-4, -210, -0.18, -0.98, 58, 36, 48, 16.0),    // South-Central Earthen Ridge
];

export interface TopographicReliefResult {
  cliffMask: Float32Array;
  earthenSlopeMask: Float32Array;
}

/**
 * Amplify local topographic relief inspired by real DEM geomorphology:
 * - High-pass boosts real DEM ridges, gullies, and spurs
 * - Adds deterministic multi-scale ridged alpine spurs, meso hillocks/terraces, and micro mounds
 * - Sculpts 8 sheer terraced rock cliffs (峭壁) with rocky talus aprons
 * - Sculpts 8 broad sweeping bare-earth slopes / clay embankments (大土坡) with rain-erosion rills
 * - Preserves substation flat yard, river incisions, and all 24 task route corridors
 */
export function applyTopographicRelief(
  heights: Float32Array,
  gridSize: number,
  stepM: number,
  seed: number,
  routes: ReadonlyArray<TaskRoute>
): TopographicReliefResult {
  const stC = clamp(Math.round((stationX + 500) / stepM), 0, gridSize - 1);
  const stR = clamp(Math.round((stationY + 500) / stepM), 0, gridSize - 1);
  const stationLevel = heights[stR * gridSize + stC];

  const cliffMask = new Float32Array(gridSize * gridSize);
  const earthenSlopeMask = new Float32Array(gridSize * gridSize);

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
      minX: Math.min(ax, bx) - 30,
      maxX: Math.max(ax, bx) + 30,
      minY: Math.min(ay, by) - 30,
      maxY: Math.max(ay, by) + 30,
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
      const landmarkStationMask = fade5(clamp((yardD - 6.0) / 18.0, 0, 1));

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

      // Compute nearest distance to any frozen task route segment
      let minRouteDist = 9999;
      for (let i = 0; i < routeSegs.length; i++) {
        const s = routeSegs[i];
        if (x < s.minX || x > s.maxX || y < s.minY || y > s.maxY) continue;
        const d = distToSegmentXY(x, y, s.ax, s.ay, s.bx, s.by);
        if (d < minRouteDist) minRouteDist = d;
      }

      const corrFactor = minRouteDist < 16.0 ? fade5(clamp((minRouteDist - 7.0) / 9.0, 0, 1)) : 1.0;
      const landmarkCorrMask =
        minRouteDist < 28.0 ? fade5(clamp((minRouteDist - 14.0) / 14.0, 0, 1)) : 1.0;

      const macroScale = 0.75 + 0.25 * corrFactor;
      const mesoScale = 0.62 + 0.38 * corrFactor;
      const microScale = 0.30 + 0.70 * corrFactor;

      const synthDelta =
        (ridged * macroScale + mesoDelta * mesoScale + microDelta * microScale) * riverMask;

      // Step C: Sheer terraced rock cliffs (峭壁)
      let cliffRise = 0;
      let cellCliffMask = 0;
      const landmarkSafety = landmarkStationMask * riverMask * landmarkCorrMask;
      if (landmarkSafety > 0.001) {
        for (let i = 0; i < CLIFF_FEATURES.length; i++) {
          const cf = CLIFF_FEATURES[i];
          const dx = x - cf.cx;
          const dy = y - cf.cy;
          if (dx * dx + dy * dy > cf.boundR * cf.boundR) continue;

          const along = dx * -cf.dirY + dy * cf.dirX;
          if (Math.abs(along) >= cf.halfLen) continue;
          const across = -(dx * cf.dirX + dy * cf.dirY);
          const wobble =
            Math.sin(along * 0.055 + i * 1.7) * 5.2 +
            Math.cos(along * 0.13 - i) * 2.1;
          const d = across + wobble;

          const envAlong =
            1.0 - fade5(clamp((Math.abs(along) - cf.halfLen * 0.62) / (cf.halfLen * 0.38), 0, 1));
          const envBack =
            d > 0
              ? 1.0 - fade5(clamp((d - cf.backLen * 0.55) / (cf.backLen * 0.45), 0, 1))
              : 1.0;

          // Steep tanh cliff face with subtle horizontal geological rock ledge
          const step = 0.5 * (1.0 + Math.tanh(d / cf.sharpness));
          const ledge = Math.sin(step * Math.PI * 2.0) * 0.075;
          const rise = cf.heightM * clamp(step + ledge, 0, 1.04) * envAlong * envBack;

          // Rocky talus apron pooling at the cliff base (d in [-18, 0])
          const talus =
            d <= 2 && d >= -20
              ? Math.exp(-Math.pow((d + 6.5) / 6.8, 2)) * (cf.heightM * 0.14) * envAlong
              : 0;

          cliffRise += rise + talus;
          const faceWeight =
            clamp(1.0 - Math.abs(d) / (cf.sharpness * 3.1), 0, 1) * envAlong;
          if (faceWeight > cellCliffMask) cellCliffMask = faceWeight;
        }
      }

      // Step D: Broad sweeping big earthen slopes / clay embankments (大土坡)
      let earthRise = 0;
      let cellEarthMask = 0;
      if (landmarkSafety > 0.001) {
        for (let i = 0; i < EARTHEN_SLOPE_FEATURES.length; i++) {
          const ef = EARTHEN_SLOPE_FEATURES[i];
          const dx = x - ef.cx;
          const dy = y - ef.cy;
          if (dx * dx + dy * dy > ef.boundR * ef.boundR) continue;

          const along = dx * -ef.dirY + dy * ef.dirX;
          if (Math.abs(along) >= ef.halfLen) continue;
          const across = -(dx * ef.dirX + dy * ef.dirY);
          const d = across + Math.sin(along * 0.042 + i * 2.1) * 4.5;
          if (d < -ef.slopeRun || d > ef.backLen + 10) continue;

          const envAlong =
            1.0 - fade5(clamp((Math.abs(along) - ef.halfLen * 0.58) / (ef.halfLen * 0.42), 0, 1));

          let profile = 0;
          let rills = 0;
          if (d <= 0) {
            const u = clamp((d + ef.slopeRun) / ef.slopeRun, 0, 1);
            profile = fade5(u);
            if (u > 0.12 && u < 0.88) {
              const rillEnv = Math.sin(u * Math.PI);
              rills =
                -0.52 *
                (0.5 + 0.5 * Math.sin(along * 0.32 + Math.sin(d * 0.12) * 1.4)) *
                rillEnv *
                envAlong;
            }
          } else {
            profile = 1.0 - fade5(clamp((d - 10.0) / ef.backLen, 0, 1));
          }

          earthRise += ef.heightM * profile * envAlong + rills;

          const earthFaceWeight =
            d >= -ef.slopeRun * 0.95 && d <= 12.0
              ? clamp(
                  Math.sin(clamp((d + ef.slopeRun) / (ef.slopeRun + 12.0), 0, 1) * Math.PI) * 1.35,
                  0,
                  1
                ) * envAlong
              : 0;
          if (earthFaceWeight > cellEarthMask) cellEarthMask = earthFaceWeight;
        }
      }

      const safeCliffRise = cliffRise * landmarkSafety;
      const safeEarthRise = earthRise * landmarkSafety;
      cliffMask[idx] = clamp(cellCliffMask * landmarkSafety, 0, 1);
      earthenSlopeMask[idx] = clamp(cellEarthMask * landmarkSafety, 0, 1);

      // Only lift positive relief away from the water channel so valleys stay sculpted
      const detailDelta = highPass * 0.85 * (highPass > 0 ? riverMask : 1.0) + highlandBoost;
      const enhancedZ = baseZ + detailDelta + synthDelta + safeCliffRise + safeEarthRise;

      heights[idx] = stationLevel + (enhancedZ - stationLevel) * stationMask;
    }
  }

  return { cliffMask, earthenSlopeMask };
}
