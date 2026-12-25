import type { OutdoorSurfaceClass } from './evidentialTraversability';

// Terrain-derived simulation priors, not surveyed material or moisture labels.
// Remove constant grade using the centre residual along both grid axes.
// A missing neighbour cannot support a curvature or material estimate.
export function estimateSurface(heights: Float32Array, cols: number, valid?: Uint8Array, field?: string) {
  const surfaceClasses = new Array<OutdoorSurfaceClass>(heights.length).fill('unknown');
  const roughnessGrid = new Float32Array(heights.length).fill(NaN);
  const meadow = field ? atob(field) : undefined;
  if (meadow && meadow.length !== heights.length * 4) throw Error('草地索引与地形尺寸不符');
  for (let i = cols; i < heights.length - cols; i++) {
    if (!((i % cols) && (i + 1) % cols)) continue;
    if (valid && !(valid[i] && valid[i-1] && valid[i+1] && valid[i-cols] && valid[i+cols])) continue;
    const h = heights[i];
    const r = Math.max(Math.abs((heights[i-1]+heights[i+1])/2-h),
                       Math.abs((heights[i-cols]+heights[i+cols])/2-h));
    if (!Number.isFinite(r)) continue;
    roughnessGrid[i] = r;
    // Match the V5 grass generator's first channel. No wetness inferred from albedo.
    surfaceClasses[i] = r >= .12 ? 'rock' :
      meadow && meadow.charCodeAt(4*i)/255 >= .4 ? 'tall_grass' : 'gravel';
  }
  return {surfaceClasses, roughnessGrid, surfaceEstimated: true};
}
