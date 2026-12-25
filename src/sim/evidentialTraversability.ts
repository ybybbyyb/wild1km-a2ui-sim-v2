import type { TerrainData } from './types';
import type { RsiGuardSignal } from './nav3rAdapter';

export type OutdoorSurfaceClass =
  | 'paved_road'
  | 'gravel'
  | 'tall_grass'
  | 'wet_mud'
  | 'ice_slick'
  | 'rock'
  | 'unknown';

export interface EvidentialCellInput {
  slopeDeg: number;
  roughnessM: number;
  unknownRatio: number; // [0, 1] fraction of unobserved rays/voxels in cell
  surfaceClass: OutdoorSurfaceClass;
  semanticConfidence: number; // [0, 1]
  maxSlopeDeg?: number;
}

export interface EvidentialCellOutput {
  /** Dirichlet epistemic uncertainty K / sum(alpha) in (0, 1]. */
  epistemicUncertainty: number;
  /** Expected physical traversability probability in [0, 1]. */
  expectedTraversableProb: number;
  /** Aleatoric physical slip/tipping risk in [0, 1]. */
  aleatoricRisk: number;
  /** Continuous traversal risk cost (>= 0) for A* / local arc scoring. */
  continuousRiskCost: number;
  /** Additive boost for RSI symbolic guard travSigma (> 0.08 fires noisy_scan). */
  travSigmaBoost: number;
  /** Effective validity after fusing geometry unknownness and evidential risk. */
  effectiveValid: boolean;
  /** True when visually tall/rough vegetation is proprioceptively confirmed traversable (WVN). */
  isFalseObstacle: boolean;
  /** Recommended RSI guard signal compatible with nav3rAdapter.ts & rsiNavModules.ts. */
  guardSignal: RsiGuardSignal;
}

interface SurfacePrior {
  /** Prior Dirichlet pseudo-counts [alpha_traversable, alpha_hazardous]. */
  alphaTrav: number;
  alphaHazard: number;
  /** Expected nominal slip ratio in [0, 1]. */
  meanSlip: number;
  /** Whether visually elevated vegetation can be pushed through safely. */
  softVegetation: boolean;
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

const DEFAULT_SURFACE_PRIORS: Record<OutdoorSurfaceClass, SurfacePrior> = {
  paved_road: { alphaTrav: 14.0, alphaHazard: 1.0, meanSlip: 0.03, softVegetation: false },
  gravel: { alphaTrav: 10.0, alphaHazard: 2.5, meanSlip: 0.14, softVegetation: false },
  tall_grass: { alphaTrav: 9.5, alphaHazard: 2.0, meanSlip: 0.12, softVegetation: true },
  wet_mud: { alphaTrav: 2.0, alphaHazard: 11.0, meanSlip: 0.62, softVegetation: false },
  ice_slick: { alphaTrav: 1.2, alphaHazard: 14.0, meanSlip: 0.78, softVegetation: false },
  rock: { alphaTrav: 2.5, alphaHazard: 10.5, meanSlip: 0.45, softVegetation: false },
  unknown: { alphaTrav: 1.0, alphaHazard: 1.0, meanSlip: 0.35, softVegetation: false },
};

/**
 * P0 EVORA (Dirichlet evidential uncertainty) + WVN (self-supervised proprioceptive slip calibration)
 * + CSG-Nav (confidence-aware semantic-geometric fusion gate).
 *
 * Cleanly distinguishes:
 * - Tall grass false obstacles (rough/tall visual geometry, low proprioceptive slip -> traversable)
 * - Wet/icy flat ground (flat geometry, high proprioceptive slip -> high risk + travSigmaBoost)
 * - Low semantic confidence -> down-weights semantic prior and falls back to conservative geometry guard.
 */
export class EvidentialTraversabilityModel {
  private readonly priors = new Map<OutdoorSurfaceClass, SurfacePrior>();
  private readonly defaultMaxSlopeDeg: number;
  private readonly slipRiskWeight: number;

  constructor(opts?: { defaultMaxSlopeDeg?: number; slipRiskWeight?: number }) {
    this.defaultMaxSlopeDeg = opts?.defaultMaxSlopeDeg ?? 30.0;
    this.slipRiskWeight = opts?.slipRiskWeight ?? 1.25;
    this.reset();
  }

  public reset(): void {
    this.priors.clear();
    for (const [k, v] of Object.entries(DEFAULT_SURFACE_PRIORS)) {
      this.priors.set(k as OutdoorSurfaceClass, { ...v });
    }
  }

  /**
   * WVN online self-supervised proprioceptive calibration:
   * Updates per-surface Dirichlet evidence & slip mean from real wheel/foot slip feedback.
   */
  public updateSlipFeedback(
    surfaceClass: OutdoorSurfaceClass,
    observedSlipRatio: number,
    weight = 2.0
  ): void {
    const prior = this.priors.get(surfaceClass) ?? { ...DEFAULT_SURFACE_PRIORS.unknown };
    const slip = clamp(observedSlipRatio, 0, 1);
    const w = Math.max(0.1, weight);

    // Low slip (< 0.25) adds traversable evidence; high slip (> 0.35) adds hazard evidence
    const travEvidence = slip <= 0.25 ? w * (1 - slip) : 0;
    const hazardEvidence = slip >= 0.30 ? w * slip : w * 0.1 * slip;

    prior.alphaTrav = Math.min(80, prior.alphaTrav + travEvidence);
    prior.alphaHazard = Math.min(80, prior.alphaHazard + hazardEvidence);
    prior.meanSlip = clamp(0.8 * prior.meanSlip + 0.2 * slip, 0, 1);
    this.priors.set(surfaceClass, prior);
  }

  public getSurfacePrior(surfaceClass: OutdoorSurfaceClass): SurfacePrior {
    return { ...(this.priors.get(surfaceClass) ?? DEFAULT_SURFACE_PRIORS.unknown) };
  }

  /**
   * Fuse geometry + visual semantics + WVN proprioceptive prior with CSG-Nav confidence gating.
   */
  public evaluateCell(input: EvidentialCellInput): EvidentialCellOutput {
    const maxSlope = Math.max(5, input.maxSlopeDeg ?? this.defaultMaxSlopeDeg);
    const slopeNorm = clamp(input.slopeDeg / maxSlope, 0, 2.0);
    const unknownRatio = clamp(input.unknownRatio, 0, 1);
    const semConf = clamp(input.semanticConfidence, 0, 1);
    const prior = this.priors.get(input.surfaceClass) ?? DEFAULT_SURFACE_PRIORS.unknown;

    // 1. CSG-Nav confidence-aware semantic weight: low confidence collapses toward uninformative Dirichlet(1, 1)
    const semGate = semConf >= 0.35 ? semConf : semConf * 0.35;
    const semAlphaTrav = 1.0 + (prior.alphaTrav - 1.0) * semGate;
    const semAlphaHazard = 1.0 + (prior.alphaHazard - 1.0) * semGate;

    // 2. Geometric evidence (tall grass with high confidence discounts roughness false-obstacle penalty)
    const isFalseObstacle =
      prior.softVegetation &&
      semConf >= 0.55 &&
      prior.meanSlip < 0.28 &&
      slopeNorm < 0.75 &&
      input.roughnessM >= 0.12 &&
      input.roughnessM <= 0.65;

    const effectiveRoughness = isFalseObstacle ? input.roughnessM * 0.18 : input.roughnessM;
    const geomHazardScore = clamp(
      Math.max(0, slopeNorm - 0.55) * 1.4 + Math.max(0, effectiveRoughness - 0.12) * 1.8,
      0,
      1
    );
    const obsStrength = (1 - unknownRatio) * 8.0;
    const geomAlphaTrav = obsStrength * (1 - geomHazardScore);
    const geomAlphaHazard = obsStrength * geomHazardScore;

    // 3. Combined Dirichlet parameters (K = 2 classes: traversable vs hazardous)
    const alphaTrav = semAlphaTrav + geomAlphaTrav;
    const alphaHazard = semAlphaHazard + geomAlphaHazard;
    const S = alphaTrav + alphaHazard;
    const epistemicUncertainty = clamp(2.0 / Math.max(2.0, S) + 0.45 * unknownRatio, 0, 1);
    const expectedTraversableProb = clamp(alphaTrav / Math.max(1e-6, S), 0, 1);

    // 4. Aleatoric physical risk combines slip prior (even on flat ground!) and slope excess
    const slipRisk = prior.meanSlip * semGate + 0.35 * (1 - semGate);
    const aleatoricRisk = clamp(
      Math.max(
        1 - expectedTraversableProb,
        slipRisk * this.slipRiskWeight * (isFalseObstacle ? 0.4 : 1.0),
        slopeNorm > 1.0 ? 0.95 : 0
      ),
      0,
      1
    );

    // 5. Continuous traversal risk cost & RSI guard travSigmaBoost
    const continuousRiskCost = Number(
      (
        1.5 * aleatoricRisk +
        2.0 * epistemicUncertainty +
        (slopeNorm > 1.0 ? 25.0 : 0) +
        (unknownRatio > 0.6 ? 15.0 : 0)
      ).toFixed(4)
    );

    const lowConfFallback = semConf < 0.35 && input.surfaceClass !== 'paved_road';
    const highSlipOrSlope = aleatoricRisk >= 0.52 || slopeNorm >= 0.9;
    const travSigmaBoost = Number(
      clamp(
        (highSlipOrSlope ? 0.11 + 0.12 * (aleatoricRisk - 0.5) : 0) +
          (epistemicUncertainty > 0.35 ? 0.09 + 0.1 * (epistemicUncertainty - 0.35) : 0) +
          (lowConfFallback ? 0.06 : 0),
        0,
        0.28
      ).toFixed(4)
    );

    const effectiveValid = unknownRatio < 0.65 && slopeNorm <= 1.08 && (isFalseObstacle || aleatoricRisk < 0.88);
    const markLocalUnknown = unknownRatio >= 0.65 || epistemicUncertainty >= 0.72;
    const suggestedAction: RsiGuardSignal['suggestedAction'] =
      travSigmaBoost > 0.08 || markLocalUnknown ? 'route:guarded_arc' : 'none';

    return {
      epistemicUncertainty: Number(epistemicUncertainty.toFixed(4)),
      expectedTraversableProb: Number(expectedTraversableProb.toFixed(4)),
      aleatoricRisk: Number(aleatoricRisk.toFixed(4)),
      continuousRiskCost,
      travSigmaBoost,
      effectiveValid,
      isFalseObstacle,
      guardSignal: {
        markLocalUnknown,
        travSigmaBoost,
        suggestedAction,
      },
    };
  }

  /**
   * Batch evaluate a 2D terrain grid to produce risk & effective valid masks compatible with TerrainData.
   */
  public evaluateGrid(params: {
    rows: number;
    cols: number;
    slopesDeg: Float32Array;
    validCells?: Uint8Array;
    roughnessGrid?: Float32Array;
    surfaceClasses?: readonly OutdoorSurfaceClass[];
    semanticConfidences?: Float32Array;
    maxSlopeDeg?: number;
  }): {
    epistemicUncertainty: Float32Array;
    aleatoricRisk: Float32Array;
    continuousRiskCost: Float32Array;
    travSigmaBoostGrid: Float32Array;
    effectiveValidMask: Uint8Array;
  } {
    const n = params.rows * params.cols;
    const epistemicUncertainty = new Float32Array(n);
    const aleatoricRisk = new Float32Array(n);
    const continuousRiskCost = new Float32Array(n);
    const travSigmaBoostGrid = new Float32Array(n);
    const effectiveValidMask = new Uint8Array(n);

    for (let i = 0; i < n; i++) {
      const baseValid = !params.validCells || params.validCells[i] === 1;
      const out = this.evaluateCell({
        slopeDeg: params.slopesDeg[i] ?? 0,
        roughnessM: params.roughnessGrid ? params.roughnessGrid[i] : 0.04,
        unknownRatio: baseValid ? 0.0 : 1.0,
        surfaceClass: params.surfaceClasses ? params.surfaceClasses[i] : 'paved_road',
        semanticConfidence: params.semanticConfidences ? params.semanticConfidences[i] : 0.9,
        maxSlopeDeg: params.maxSlopeDeg,
      });
      epistemicUncertainty[i] = out.epistemicUncertainty;
      aleatoricRisk[i] = out.aleatoricRisk;
      continuousRiskCost[i] = out.continuousRiskCost;
      travSigmaBoostGrid[i] = out.travSigmaBoost;
      effectiveValidMask[i] = baseValid && out.effectiveValid ? 1 : 0;
    }

    return {
      epistemicUncertainty,
      aleatoricRisk,
      continuousRiskCost,
      travSigmaBoostGrid,
      effectiveValidMask,
    };
  }
}


/** Per-decision cache shared by all candidate arcs, or all edges of one A* search. */
export function terrainEvidence(
  terrain: TerrainData,
  model: EvidentialTraversabilityModel,
  maxSlopeDeg: number
) {
  const cache = new Map<number, EvidentialCellOutput>();
  const { rows, cols, heights, validCells, stepX, stepY, minX, minY } = terrain;
  return (x: number, y: number): EvidentialCellOutput => {
    const c = Math.round((x - minX) / stepX);
    const r = Math.round((y - minY) / stepY);
    const i = c < 0 || r < 0 || c >= cols || r >= rows ? -1 : r * cols + c;
    const known = i >= 0 && (!validCells || validCells[i] === 1);
    const key = known ? i : -1;
    const cached = cache.get(key);
    if (cached) return cached;
    let missing = 0;
    let roughness = 0;
    if (known) {
      for (const stride of [1, cols]) {
        if ((stride === 1 && (!c || c === cols - 1)) ||
            (stride === cols && (!r || r === rows - 1)) ||
            (validCells && (!validCells[i - stride] || !validCells[i + stride]))) {
          missing++;
        } else {
          // Local curvature rejects a constant incline, which slope already accounts for.
          roughness = Math.max(roughness, Math.abs(heights[i - stride] + heights[i + stride] - 2 * heights[i]) / 2);
        }
      }
    }
    const surfaceClass = known ? terrain.surfaceClasses?.[i] ?? 'gravel' : 'unknown';
    const result = model.evaluateCell({
      slopeDeg: known ? terrain.slopesDeg[i] : 0, maxSlopeDeg,
      roughnessM: Number.isFinite(terrain.roughnessGrid?.[i]) ? terrain.roughnessGrid![i] : roughness,
      unknownRatio: known ? missing / 5 : 1,
      surfaceClass, semanticConfidence: surfaceClass === 'unknown' ? 0 : terrain.surfaceClasses?.[i] && !terrain.surfaceEstimated ? 0.95 : 0.6,
    });
    cache.set(key, result);
    return result;
  };
}
