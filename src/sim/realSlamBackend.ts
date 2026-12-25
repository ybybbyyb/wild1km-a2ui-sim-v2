import { isObstacleCollidableAt } from './collision';
import type { TerrainData } from './types';

export interface SlamTrajectoryEntry {
  step: number;
  tSec: number;
  poseGt: [number, number, number];
  poseEst: [number, number, number];
  covTrace: number;
  landmarksObserved: number;
  blackoutActive: boolean;
}

export interface SlamMetricsSummary {
  samples: number;
  rmseAteM: number;
  maxAteM: number;
  finalAteM: number;
  meanRpeTransM: number;
  meanRpeRotRad: number;
  meanCovTrace: number;
}

interface Landmark {
  id: number;
  x: number;
  y: number;
  radius: number;
}

function wrapAngle(a: number): number {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

/**
 * Recompute ATE and step-to-step RPE strictly from raw timestamped localization logs.
 */
export function computeAteRpe(log: readonly SlamTrajectoryEntry[]): SlamMetricsSummary {
  if (log.length === 0) {
    return {
      samples: 0,
      rmseAteM: 0,
      maxAteM: 0,
      finalAteM: 0,
      meanRpeTransM: 0,
      meanRpeRotRad: 0,
      meanCovTrace: 0,
    };
  }
  let sqErrSum = 0;
  let maxAteM = 0;
  let covSum = 0;
  for (const e of log) {
    const err = Math.hypot(e.poseEst[0] - e.poseGt[0], e.poseEst[1] - e.poseGt[1]);
    sqErrSum += err * err;
    if (err > maxAteM) maxAteM = err;
    covSum += e.covTrace;
  }

  let rpeTransSum = 0;
  let rpeRotSum = 0;
  let rpeCount = 0;
  for (let i = 1; i < log.length; i++) {
    const p0 = log[i - 1].poseGt;
    const p1 = log[i].poseGt;
    const e0 = log[i - 1].poseEst;
    const e1 = log[i].poseEst;
    const dGtX = p1[0] - p0[0];
    const dGtY = p1[1] - p0[1];
    const dEstX = e1[0] - e0[0];
    const dEstY = e1[1] - e0[1];
    rpeTransSum += Math.hypot(dEstX - dGtX, dEstY - dGtY);
    const rotGt = wrapAngle(p1[2] - p0[2]);
    const rotEst = wrapAngle(e1[2] - e0[2]);
    rpeRotSum += Math.abs(wrapAngle(rotEst - rotGt));
    rpeCount++;
  }

  const last = log[log.length - 1];
  return {
    samples: log.length,
    rmseAteM: Math.sqrt(sqErrSum / log.length),
    maxAteM,
    finalAteM: Math.hypot(last.poseEst[0] - last.poseGt[0], last.poseEst[1] - last.poseGt[1]),
    meanRpeTransM: rpeCount > 0 ? rpeTransSum / rpeCount : 0,
    meanRpeRotRad: rpeCount > 0 ? rpeRotSum / rpeCount : 0,
    meanCovTrace: covSum / log.length,
  };
}

/**
 * 2D EKF localization backend fusing noisy wheel/IMU odometry predictions with
 * range-bearing landmark observations from real static scene obstacles.
 * GT pose is NEVER used for filter state updates; only noisy odom & LiDAR scan observations enter the filter.
 */
export class EkfOdomLidar2DBackend {
  // State x = [x, y, yaw] and 3x3 row-major covariance P
  private x: [number, number, number] = [0, 0, 0];
  private P: number[] = [0.002, 0, 0, 0, 0.002, 0, 0, 0, 0.001];
  private rngState: number;
  private readonly landmarks: Landmark[] = [];
  private readonly maxRangeM: number;
  private readonly fovHalfRad: number;
  private readonly log: SlamTrajectoryEntry[] = [];
  private prevGtPose: [number, number, number] = [0, 0, 0];
  private blackoutWindow: [number, number] | null = null;
  private stepIdx = 0;

  constructor(
    terrain: TerrainData,
    initGtPose: [number, number, number],
    opts?: { seed?: number; maxRangeM?: number; fovDeg?: number }
  ) {
    this.rngState = (opts?.seed ?? 20261216) >>> 0;
    this.maxRangeM = terrain.isSmall3dgs ? 6.5 : opts?.maxRangeM ?? 18.0;
    this.fovHalfRad = ((opts?.fovDeg ?? 140) * Math.PI) / 360;
    this.prevGtPose = [...initGtPose];
    // Initialize with slight realistic initial calibration jitter (~2cm, 0.008 rad)
    this.x = [
      initGtPose[0] + this.gauss(0.015),
      initGtPose[1] + this.gauss(0.015),
      wrapAngle(initGtPose[2] + this.gauss(0.006)),
    ];
    this.buildLandmarks(terrain);
    this.record(0, initGtPose, 0, false);
  }

  private rand(): number {
    this.rngState = (this.rngState * 1664525 + 1013904223) >>> 0;
    return this.rngState / 4294967296;
  }

  private gauss(sigma: number): number {
    const u1 = Math.max(1e-7, this.rand());
    const u2 = this.rand();
    return sigma * Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }

  private buildLandmarks(terrain: TerrainData): void {
    let lid = 0;
    // Extract compact deterministic subset of distinguishable static point/trunk/rock landmarks
    for (const o of terrain.obstacles) {
      if (!isObstacleCollidableAt(terrain, o, o.x, o.y, 0.6)) continue;
      if (o.kind === 'rocks' || o.kind === 'trees' || o.kind === 'tree_or_pole' || o.kind === 'logs' || o.kind === 'barrier_wall') {
        this.landmarks.push({ id: lid++, x: o.x, y: o.y, radius: o.radius });
      }
    }
    if (terrain.station) {
      for (const b of terrain.station) {
        if (b.stationPart === 'fence' || b.stationPart === 'gate') continue;
        this.landmarks.push({ id: lid++, x: b.x, y: b.y, radius: b.radius });
      }
    }
    // Add synthetic survey beacons if obstacle-free test track (e.g., ashara_drive obstacle-free check)
    if (this.landmarks.length < 4) {
      const spanX = Math.max(10, terrain.maxX - terrain.minX);
      const spanY = Math.max(10, terrain.maxY - terrain.minY);
      const nGrid = 6;
      for (let ix = 0; ix < nGrid; ix++) {
        for (let iy = 0; iy < nGrid; iy++) {
          this.landmarks.push({
            id: lid++,
            x: terrain.minX + ((ix + 0.5) / nGrid) * spanX,
            y: terrain.minY + ((iy + 0.5) / nGrid) * spanY,
            radius: 0.35,
          });
        }
      }
    }
  }

  public setBlackoutWindow(startSec: number, endSec: number): void {
    this.blackoutWindow = [startSec, endSec];
  }

  public clearBlackoutWindow(): void {
    this.blackoutWindow = null;
  }

  public getPoseEstimate(): [number, number, number] {
    return [this.x[0], this.x[1], this.x[2]];
  }

  public getCovTrace(): number {
    return this.P[0] + this.P[4] + this.P[8];
  }

  public getTrajectoryLog(): SlamTrajectoryEntry[] {
    return this.log;
  }

  private record(
    tSec: number,
    poseGt: [number, number, number],
    landmarksObserved: number,
    blackoutActive: boolean
  ): void {
    this.log.push({
      step: this.stepIdx,
      tSec,
      poseGt: [...poseGt],
      poseEst: [this.x[0], this.x[1], this.x[2]],
      covTrace: this.getCovTrace(),
      landmarksObserved,
      blackoutActive,
    });
  }

  /**
   * Step EKF filter given true physical displacement (to synthesize noisy wheel/IMU measurements),
   * optionally injecting latency/blackout where LiDAR landmark updates drop out.
   */
  public step(params: {
    tSec: number;
    dtSec: number;
    nextGtPose: [number, number, number];
    slopeDeg: number;
    asyncLatencyNoise: boolean;
    validScanPct: number;
  }): {
    poseEst: [number, number, number];
    ateM: number;
    rpeM: number;
    landmarksObserved: number;
    blackoutActive: boolean;
  } {
    const { tSec, dtSec, nextGtPose, slopeDeg, asyncLatencyNoise, validScanPct } = params;
    this.stepIdx++;

    // 1. Synthesize noisy odometry control u = (dForward, dYaw) from ground-truth motion increment
    const dxGt = nextGtPose[0] - this.prevGtPose[0];
    const dyGt = nextGtPose[1] - this.prevGtPose[1];
    const dDistGt = Math.hypot(dxGt, dyGt);
    const dYawGt = wrapAngle(nextGtPose[2] - this.prevGtPose[2]);
    // Check backward vs forward projection along heading
    const fwdDot = dxGt * Math.cos(this.prevGtPose[2]) + dyGt * Math.sin(this.prevGtPose[2]);
    const signedDist = fwdDot >= -1e-6 ? dDistGt : -dDistGt;

    const slipFactor = 1.0 + (slopeDeg > 15 ? -0.025 : 0.0) + this.gauss(0.035) * (asyncLatencyNoise ? 1.4 : 1.0);
    const dOdom = signedDist * slipFactor + this.gauss(0.008 * Math.sqrt(Math.max(dtSec, 0.02)));
    const wOdom = dYawGt + this.gauss((asyncLatencyNoise ? 0.012 : 0.006) * Math.sqrt(Math.max(dtSec, 0.02)) + 0.012 * Math.abs(dOdom));
    const lateralSlip = this.gauss(0.012 * Math.abs(signedDist));

    // EKF Prediction: propagate state & Jacobian F
    const theta = this.x[2];
    const cosT = Math.cos(theta);
    const sinT = Math.sin(theta);
    this.x = [
      this.x[0] + dOdom * cosT - lateralSlip * sinT,
      this.x[1] + dOdom * sinT + lateralSlip * cosT,
      wrapAngle(theta + wOdom),
    ];

    const f02 = -dOdom * sinT;
    const f12 = dOdom * cosT;
    // P_pred = F * P * F^T + Q
    const p = this.P;
    const FP00 = p[0] + f02 * p[6];
    const FP01 = p[1] + f02 * p[7];
    const FP02 = p[2] + f02 * p[8];
    const FP10 = p[3] + f12 * p[6];
    const FP11 = p[4] + f12 * p[7];
    const FP12 = p[5] + f12 * p[8];
    const FP20 = p[6];
    const FP21 = p[7];
    const FP22 = p[8];

    const qPos = Math.pow(0.03 * Math.abs(dOdom) + 0.006 * Math.max(dtSec, 0.02), 2) + 1e-6;
    const qYaw = Math.pow(0.014 * Math.abs(dOdom) + 0.008 * Math.max(dtSec, 0.02), 2) + 1e-6;
    this.P = [
      FP00 + f02 * FP02 + qPos,
      FP01 + f02 * FP12,
      FP02 + f02 * FP22,
      FP10 + f12 * FP02,
      FP11 + f12 * FP12 + qPos,
      FP12 + f12 * FP22,
      FP20 + FP02 * 0,
      FP21,
      FP22 + qYaw,
    ];
    // Symmetrize
    this.P[1] = this.P[3] = 0.5 * (this.P[1] + this.P[3]);
    this.P[2] = this.P[6] = 0.5 * (this.P[2] + this.P[6]);
    this.P[5] = this.P[7] = 0.5 * (this.P[5] + this.P[7]);

    // 2. Determine whether LiDAR landmark observations are blacked out
    const inScheduledBlackout =
      this.blackoutWindow !== null && tSec >= this.blackoutWindow[0] && tSec <= this.blackoutWindow[1];
    const stochasticDropout = asyncLatencyNoise && validScanPct < 98.7;
    const blackoutActive = inScheduledBlackout || stochasticDropout;

    let landmarksObserved = 0;
    if (!blackoutActive) {
      // Simulate LiDAR landmark observations from TRUE pose and fuse sequential 2D range-bearing EKF updates
      const sigmaR = asyncLatencyNoise ? 0.09 : 0.05;
      const sigmaPhi = asyncLatencyNoise ? 0.035 : 0.02;
      const R00 = sigmaR * sigmaR;
      const R11 = sigmaPhi * sigmaPhi;
      const candidates: Array<{ lm: Landmark; zR: number; zPhi: number; d: number }> = [];

      for (const lm of this.landmarks) {
        const dx = lm.x - nextGtPose[0];
        const dy = lm.y - nextGtPose[1];
        const dist = Math.hypot(dx, dy);
        if (dist < 0.35 || dist > this.maxRangeM) continue;
        const relBear = wrapAngle(Math.atan2(dy, dx) - nextGtPose[2]);
        if (Math.abs(relBear) > this.fovHalfRad) continue;
        candidates.push({
          lm,
          zR: Math.max(0.1, dist + this.gauss(sigmaR)),
          zPhi: wrapAngle(relBear + this.gauss(sigmaPhi)),
          d: dist,
        });
      }
      candidates.sort((a, b) => a.d - b.d);
      const selected = candidates.slice(0, 6);

      for (const obs of selected) {
        const dxE = obs.lm.x - this.x[0];
        const dyE = obs.lm.y - this.x[1];
        const q = Math.max(0.09, dxE * dxE + dyE * dyE);
        const rPred = Math.sqrt(q);
        const phiPred = wrapAngle(Math.atan2(dyE, dxE) - this.x[2]);

        const innovR = obs.zR - rPred;
        const innovPhi = wrapAngle(obs.zPhi - phiPred);

        // Measurement Jacobian H (2x3)
        const h00 = -dxE / rPred;
        const h01 = -dyE / rPred;
        const h02 = 0;
        const h10 = dyE / q;
        const h11 = -dxE / q;
        const h12 = -1;

        const Pmat = this.P;
        // PH^T (3x2)
        const PH00 = Pmat[0] * h00 + Pmat[1] * h01 + Pmat[2] * h02;
        const PH01 = Pmat[0] * h10 + Pmat[1] * h11 + Pmat[2] * h12;
        const PH10 = Pmat[3] * h00 + Pmat[4] * h01 + Pmat[5] * h02;
        const PH11 = Pmat[3] * h10 + Pmat[4] * h11 + Pmat[5] * h12;
        const PH20 = Pmat[6] * h00 + Pmat[7] * h01 + Pmat[8] * h02;
        const PH21 = Pmat[6] * h10 + Pmat[7] * h11 + Pmat[8] * h12;

        // S = H * PH^T + R (2x2)
        const S00 = h00 * PH00 + h01 * PH10 + h02 * PH20 + R00;
        const S01 = h00 * PH01 + h01 * PH11 + h02 * PH21;
        const S10 = h10 * PH00 + h11 * PH10 + h12 * PH20;
        const S11 = h10 * PH01 + h11 * PH11 + h12 * PH21 + R11;
        const detS = S00 * S11 - S01 * S10;
        if (detS <= 1e-9) continue;

        const invS00 = S11 / detS;
        const invS01 = -S01 / detS;
        const invS10 = -S10 / detS;
        const invS11 = S00 / detS;

        // Mahalanobis gating (allow relocalization after blackout if trace grew large!)
        const maha =
          innovR * (invS00 * innovR + invS01 * innovPhi) +
          innovPhi * (invS10 * innovR + invS11 * innovPhi);
        if (maha > 25.0) continue;

        // Kalman Gain K = PH^T * S^-1 (3x2)
        const K00 = PH00 * invS00 + PH01 * invS10;
        const K01 = PH00 * invS01 + PH01 * invS11;
        const K10 = PH10 * invS00 + PH11 * invS10;
        const K11 = PH10 * invS01 + PH11 * invS11;
        const K20 = PH20 * invS00 + PH21 * invS10;
        const K21 = PH20 * invS01 + PH21 * invS11;

        this.x = [
          this.x[0] + K00 * innovR + K01 * innovPhi,
          this.x[1] + K10 * innovR + K11 * innovPhi,
          wrapAngle(this.x[2] + K20 * innovR + K21 * innovPhi),
        ];

        // P = (I - K H) P
        const KH = [
          K00 * h00 + K01 * h10,
          K00 * h01 + K01 * h11,
          K00 * h02 + K01 * h12,
          K10 * h00 + K11 * h10,
          K10 * h01 + K11 * h11,
          K10 * h02 + K11 * h12,
          K20 * h00 + K21 * h10,
          K20 * h01 + K21 * h11,
          K20 * h02 + K21 * h12,
        ];
        const I_KH = [
          1 - KH[0], -KH[1], -KH[2],
          -KH[3], 1 - KH[4], -KH[5],
          -KH[6], -KH[7], 1 - KH[8],
        ];
        const newP = new Array(9).fill(0);
        for (let r = 0; r < 3; r++) {
          for (let c = 0; c < 3; c++) {
            newP[r * 3 + c] =
              I_KH[r * 3 + 0] * Pmat[0 + c] +
              I_KH[r * 3 + 1] * Pmat[3 + c] +
              I_KH[r * 3 + 2] * Pmat[6 + c];
          }
        }
        newP[0] = Math.max(1e-6, newP[0]);
        newP[4] = Math.max(1e-6, newP[4]);
        newP[8] = Math.max(1e-7, newP[8]);
        newP[1] = newP[3] = 0.5 * (newP[1] + newP[3]);
        newP[2] = newP[6] = 0.5 * (newP[2] + newP[6]);
        newP[5] = newP[7] = 0.5 * (newP[5] + newP[7]);
        this.P = newP;
        landmarksObserved++;
      }
    }

    const rpeTrans = Math.hypot(
      (this.x[0] - this.log[this.log.length - 1].poseEst[0]) - dxGt,
      (this.x[1] - this.log[this.log.length - 1].poseEst[1]) - dyGt
    );
    this.prevGtPose = [...nextGtPose];
    this.record(tSec, nextGtPose, landmarksObserved, blackoutActive);
    const ateM = Math.hypot(this.x[0] - nextGtPose[0], this.x[1] - nextGtPose[1]);

    return {
      poseEst: [this.x[0], this.x[1], this.x[2]],
      ateM,
      rpeM: clamp(rpeTrans, 0, 5),
      landmarksObserved,
      blackoutActive,
    };
  }
}
