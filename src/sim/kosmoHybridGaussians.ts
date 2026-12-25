import * as THREE from 'three';

/**
 * Isolated anisotropic 3D Gaussian Splatting renderer for `indoor_kosmo1124` hybrid fusion.
 *
 * Asset contract (local Z-up, metric):
 *   public/assets/indoor-scans/indoor_kosmo1124/hybrid/gaussians.bin
 *   Raw little-endian float32[N, 14] (56 bytes/splat, headerless):
 *     [0..2]  x, y, z          (meters, scene local Z-up)
 *     [3..5]  sx, sy, sz       (positive std-dev in meters, NOT log)
 *     [6..9]  qx, qy, qz, qw   (unit quaternion: local principal axes -> scene Z-up)
 *     [10..12] r, g, b         (sRGB in [0, 1])
 *     [13]    opacity          (in [0, 1])
 *
 * Note: Gaussians are fitted from measured LiDAR/RGB points (not neural 3DGS training)
 * and fused with the co-registered GLB mesh for solid silhouettes and depth occlusion.
 */

export const KOSMO_HYBRID_BASE_URL = '/assets/indoor-scans/indoor_kosmo1124/hybrid/';
export const KOSMO_HYBRID_GAUSSIANS_URL = `${KOSMO_HYBRID_BASE_URL}gaussians.bin`;
export const KOSMO_HYBRID_MANIFEST_URL = `${KOSMO_HYBRID_BASE_URL}manifest.json`;

const FLOATS_PER_GAUSSIAN = 14;
const BYTES_PER_GAUSSIAN = FLOATS_PER_GAUSSIAN * 4;
const TEX_WIDTH = 2048;
const SORT_BUCKETS = 65536;

interface CachedHybridPayload {
  buffer: ArrayBuffer;
  manifestCount: number | null;
  usesRawRgbImageTraining: boolean | null;
}

// Cache raw binary buffers per scene base URL across scene switches within the same session
const hybridCache = new Map<string, CachedHybridPayload>();

export type KosmoHybridLoadStatus = 'idle' | 'loading' | 'ready' | 'missing' | 'error';

export interface HybridLayerStyleOpts {
  name?: string;
  depthBiasBase?: number;
  colorGain?: number;
  opacityScale?: number;
}

export interface KosmoHybridStats {
  status: KosmoHybridLoadStatus;
  loadedCount: number;
  visibleCount: number;
  manifestCount: number | null;
  usesRawRgbImageTraining: boolean | null;
  sortCount: number;
  lastSortMs: number;
  error: string | null;
}

export interface KosmoHybridUpdateOpts {
  visible: boolean;
  ceilingCutY: number;
  splatScale: number;
  camera: THREE.Camera;
  viewportWidthPx: number;
  viewportHeightPx: number;
}

interface ParsedGaussianTextures {
  count: number;
  texWidth: number;
  texHeight: number;
  posX: Float32Array;
  posY: Float32Array;
  posZ: Float32Array;
  texPos: THREE.DataTexture;
  texCovA: THREE.DataTexture;
  texCovB: THREE.DataTexture;
  texColor: THREE.DataTexture;
}

function srgbToLinear(c: number): number {
  const v = c < 0 ? 0 : c > 1 ? 1 : c;
  return v <= 0.04045 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4);
}

function makeFloatDataTexture(
  data: Float32Array<ArrayBuffer>,
  width: number,
  height: number
): THREE.DataTexture {
  const tex = new THREE.DataTexture(data, width, height, THREE.RGBAFormat, THREE.FloatType);
  tex.magFilter = THREE.NearestFilter;
  tex.minFilter = THREE.NearestFilter;
  tex.wrapS = THREE.ClampToEdgeWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.generateMipmaps = false;
  tex.flipY = false;
  tex.needsUpdate = true;
  return tex;
}

/**
 * Parse raw float32[N, 14] Z-up Gaussians into Three.js Y-up world centers,
 * pre-rotated symmetric 3x3 covariance matrices (Sigma_yup = R_yup * S^2 * R_yup^T),
 * and linear RGB + opacity textures.
 */
function parseGaussiansToTextures(buffer: ArrayBuffer): ParsedGaussianTextures {
  if (buffer.byteLength < BYTES_PER_GAUSSIAN || buffer.byteLength % BYTES_PER_GAUSSIAN !== 0) {
    throw new Error(
      `gaussians.bin 字节长度无效 (${buffer.byteLength} B，需为 ${BYTES_PER_GAUSSIAN} 的正整数倍)`
    );
  }
  const raw = new Float32Array(buffer);
  const rawCount = Math.floor(raw.length / FLOATS_PER_GAUSSIAN);

  // First pass: count finite, visible Gaussians
  let validCount = 0;
  for (let i = 0; i < rawCount; i++) {
    const o = i * FLOATS_PER_GAUSSIAN;
    const x = raw[o];
    const y = raw[o + 1];
    const z = raw[o + 2];
    const sx = raw[o + 3];
    const sy = raw[o + 4];
    const sz = raw[o + 5];
    const op = raw[o + 13];
    if (
      Number.isFinite(x) &&
      Number.isFinite(y) &&
      Number.isFinite(z) &&
      Number.isFinite(sx) &&
      Number.isFinite(sy) &&
      Number.isFinite(sz) &&
      Number.isFinite(op) &&
      sx > 0 &&
      sy > 0 &&
      sz > 0 &&
      op > 0.002
    ) {
      validCount++;
    }
  }
  if (validCount === 0) {
    throw new Error('gaussians.bin 中未解析出有效高斯');
  }

  const texWidth = TEX_WIDTH;
  const texHeight = Math.max(1, Math.ceil(validCount / texWidth));
  const texelCount = texWidth * texHeight;

  const posX = new Float32Array(validCount);
  const posY = new Float32Array(validCount);
  const posZ = new Float32Array(validCount);

  const posTexArr = new Float32Array(texelCount * 4);
  const covATexArr = new Float32Array(texelCount * 4);
  const covBTexArr = new Float32Array(texelCount * 4);
  const colTexArr = new Float32Array(texelCount * 4);

  let dst = 0;
  for (let i = 0; i < rawCount; i++) {
    const o = i * FLOATS_PER_GAUSSIAN;
    const x = raw[o];
    const y = raw[o + 1];
    const z = raw[o + 2];
    const sxRaw = raw[o + 3];
    const syRaw = raw[o + 4];
    const szRaw = raw[o + 5];
    const opRaw = raw[o + 13];

    if (
      !Number.isFinite(x) ||
      !Number.isFinite(y) ||
      !Number.isFinite(z) ||
      !Number.isFinite(sxRaw) ||
      !Number.isFinite(syRaw) ||
      !Number.isFinite(szRaw) ||
      !Number.isFinite(opRaw) ||
      sxRaw <= 0 ||
      syRaw <= 0 ||
      szRaw <= 0 ||
      opRaw <= 0.002
    ) {
      continue;
    }

    // Clamp extreme outlier standard deviations to preserve aisle readability
    const sx = Math.min(2.2, Math.max(0.002, sxRaw));
    const sy = Math.min(2.2, Math.max(0.002, syRaw));
    const sz = Math.min(2.2, Math.max(0.002, szRaw));

    let qx = raw[o + 6];
    let qy = raw[o + 7];
    let qz = raw[o + 8];
    let qw = raw[o + 9];
    const qNorm = Math.hypot(qx, qy, qz, qw);
    if (!Number.isFinite(qNorm) || qNorm < 1e-8) {
      qx = 0;
      qy = 0;
      qz = 0;
      qw = 1;
    } else {
      const invQ = 1 / qNorm;
      qx *= invQ;
      qy *= invQ;
      qz *= invQ;
      qw *= invQ;
    }

    // Convert Z-up scene coordinates (x, y, z) to Three.js Y-up (x, z, -y)
    // via T = Rx(-pi/2): row0 = +row0_zup, row1 = +row2_zup, row2 = -row1_zup
    const px = x;
    const py = z;
    const pz = -y;
    posX[dst] = px;
    posY[dst] = py;
    posZ[dst] = pz;

    const xx = qx * qx;
    const yy = qy * qy;
    const zz = qz * qz;
    const xy = qx * qy;
    const xz = qx * qz;
    const yz = qy * qz;
    const wx = qw * qx;
    const wy = qw * qy;
    const wz = qw * qz;

    // R_yup = T * R_zup
    const r00 = 1 - 2 * (yy + zz);
    const r01 = 2 * (xy - wz);
    const r02 = 2 * (xz + wy);

    const r10 = 2 * (xz - wy);
    const r11 = 2 * (yz + wx);
    const r12 = 1 - 2 * (xx + yy);

    const r20 = -2 * (xy + wz);
    const r21 = -(1 - 2 * (xx + zz));
    const r22 = -2 * (yz - wx);

    const vx = sx * sx;
    const vy = sy * sy;
    const vz = sz * sz;

    // Symmetric 3x3 covariance Sigma_yup = R_yup * diag(vx, vy, vz) * R_yup^T
    const c00 = r00 * r00 * vx + r01 * r01 * vy + r02 * r02 * vz;
    const c01 = r00 * r10 * vx + r01 * r11 * vy + r02 * r12 * vz;
    const c02 = r00 * r20 * vx + r01 * r21 * vy + r02 * r22 * vz;
    const c11 = r10 * r10 * vx + r11 * r11 * vy + r12 * r12 * vz;
    const c12 = r10 * r20 * vx + r11 * r21 * vy + r12 * r22 * vz;
    const c22 = r20 * r20 * vx + r21 * r21 * vy + r22 * r22 * vz;

    const rLin = srgbToLinear(Number.isFinite(raw[o + 10]) ? raw[o + 10] : 0.5);
    const gLin = srgbToLinear(Number.isFinite(raw[o + 11]) ? raw[o + 11] : 0.5);
    const bLin = srgbToLinear(Number.isFinite(raw[o + 12]) ? raw[o + 12] : 0.5);
    const opacity = Math.min(1, Math.max(0, opRaw));

    const t4 = dst * 4;
    posTexArr[t4] = px;
    posTexArr[t4 + 1] = py;
    posTexArr[t4 + 2] = pz;
    posTexArr[t4 + 3] = Math.max(sx, sy, sz);

    covATexArr[t4] = c00;
    covATexArr[t4 + 1] = c01;
    covATexArr[t4 + 2] = c02;
    covATexArr[t4 + 3] = c11;

    covBTexArr[t4] = c12;
    covBTexArr[t4 + 1] = c22;
    covBTexArr[t4 + 2] = Math.min(sx, sy, sz);
    covBTexArr[t4 + 3] = 0;

    colTexArr[t4] = rLin;
    colTexArr[t4 + 1] = gLin;
    colTexArr[t4 + 2] = bLin;
    colTexArr[t4 + 3] = opacity;

    dst++;
  }

  return {
    count: validCount,
    texWidth,
    texHeight,
    posX,
    posY,
    posZ,
    texPos: makeFloatDataTexture(posTexArr, texWidth, texHeight),
    texCovA: makeFloatDataTexture(covATexArr, texWidth, texHeight),
    texCovB: makeFloatDataTexture(covBTexArr, texWidth, texHeight),
    texColor: makeFloatDataTexture(colTexArr, texWidth, texHeight),
  };
}

const VERTEX_SHADER = /* glsl */ `
  attribute float aSplatIndex;

  uniform sampler2D uTexPos;
  uniform sampler2D uTexCovA;
  uniform sampler2D uTexCovB;
  uniform sampler2D uTexColor;
  uniform vec2 uTexSize;
  uniform vec2 uViewport;
  uniform float uSplatScale;
  uniform float uCeilingCutY;
  uniform float uDepthBiasBase;
  uniform float uColorGain;
  uniform float uOpacityScale;

  varying vec3 vColor;
  varying float vAlpha;
  varying vec2 vLocalPos;

  vec2 indexToUv(float idx) {
    float iy = floor((idx + 0.5) / uTexSize.x);
    float ix = idx - iy * uTexSize.x;
    return (vec2(ix, iy) + 0.5) / uTexSize;
  }

  void discardVertex() {
    vColor = vec3(0.0);
    vAlpha = 0.0;
    vLocalPos = vec2(10.0);
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
  }

  void main() {
    vec2 uv = indexToUv(aSplatIndex);
    vec4 posData = texture2D(uTexPos, uv);
    if (posData.y > uCeilingCutY) {
      discardVertex();
      return;
    }

    vec4 mvCenter = modelViewMatrix * vec4(posData.xyz, 1.0);
    float tz = -mvCenter.z;
    if (tz < 0.14) {
      discardVertex();
      return;
    }

    vec4 clipCenter = projectionMatrix * mvCenter;
    if (clipCenter.w <= 1e-4) {
      discardVertex();
      return;
    }
    vec3 ndcCenter = clipCenter.xyz / clipCenter.w;
    if (abs(ndcCenter.x) > 1.38 || abs(ndcCenter.y) > 1.38) {
      discardVertex();
      return;
    }

    vec4 covA = texture2D(uTexCovA, uv);
    vec4 covB = texture2D(uTexCovB, uv);
    vec4 colData = texture2D(uTexColor, uv);

    float s2 = uSplatScale * uSplatScale;
    mat3 cov3D = mat3(
      covA.x, covA.y, covA.z,
      covA.y, covA.w, covB.x,
      covA.z, covB.x, covB.y
    ) * s2;

    // Perspective EWA Jacobian J = d(u, v) / d(tx, ty, tz) in pixel coordinates
    float tanFovX = 1.0 / max(1e-4, projectionMatrix[0][0]);
    float tanFovY = 1.0 / max(1e-4, projectionMatrix[1][1]);
    float limX = 1.3 * tanFovX;
    float limY = 1.3 * tanFovY;
    float txClamped = clamp(mvCenter.x / tz, -limX, limX) * tz;
    float tyClamped = clamp(mvCenter.y / tz, -limY, limY) * tz;

    float fx = 0.5 * uViewport.x * projectionMatrix[0][0];
    float fy = 0.5 * uViewport.y * projectionMatrix[1][1];
    float invTz = 1.0 / tz;
    float invTz2 = invTz * invTz;

    vec3 j0 = vec3(fx * invTz, 0.0, fx * txClamped * invTz2);
    vec3 j1 = vec3(0.0, fy * invTz, fy * tyClamped * invTz2);

    // M = J * W => rows are m0 = W^T * j0, m1 = W^T * j1
    mat3 W = mat3(modelViewMatrix);
    vec3 m0 = j0 * W;
    vec3 m1 = j1 * W;

    vec3 cm0 = cov3D * m0;
    vec3 cm1 = cov3D * m1;

    float a0 = dot(m0, cm0);
    float b0 = dot(m0, cm1);
    float c0 = dot(m1, cm1);

    // Low-pass EWA filter (+0.3 px^2) for anti-aliasing and positive definiteness
    float detRaw = max(0.0, a0 * c0 - b0 * b0);
    float a = a0 + 0.3;
    float b = b0;
    float c = c0 + 0.3;
    float det = a * c - b * b;
    if (det <= 1e-6) {
      discardVertex();
      return;
    }

    // Gentle Mip-Splatting style energy attenuation for distant sub-pixel splats
    float aaFactor = mix(1.0, sqrt(clamp(detRaw / det, 0.0, 1.0)), 0.42);

    // Numerically stable 2x2 symmetric eigendecomposition
    float mid = 0.5 * (a + c);
    float halfDiff = 0.5 * (a - c);
    float disc = sqrt(halfDiff * halfDiff + b * b);
    float lambda1 = max(0.1, mid + disc);
    float lambda2 = max(0.1, mid - disc);

    vec2 majorAxis = (a >= c) ? vec2(lambda1 - c, b) : vec2(b, lambda1 - a);
    float axisLen = length(majorAxis);
    majorAxis = (axisLen > 1e-6) ? (majorAxis / axisLen) : vec2(1.0, 0.0);
    vec2 minorAxis = vec2(-majorAxis.y, majorAxis.x);

    float std1 = sqrt(lambda1);
    float std2 = sqrt(lambda2);
    float kSigma = 2.65;
    float maxRadiusPx = min(min(uViewport.x, uViewport.y) * 0.34, 240.0);
    float r1 = min(maxRadiusPx, kSigma * std1);
    float r2 = min(maxRadiusPx, kSigma * std2);
    if (r1 < 0.45 && r2 < 0.45) {
      discardVertex();
      return;
    }

    vec2 pixelOffset = (position.x * r1) * majorAxis + (position.y * r2) * minorAxis;
    vec2 ndcOffset = (2.0 * pixelOffset) / uViewport;

    // Soft view-ray depth bias: prevents z-fighting on co-registered GLB surfaces
    // while preserving solid occlusion behind thick equipment/buildings.
    vec3 viewRayCam = normalize(mvCenter.xyz);
    vec3 viewRayWorld = viewRayCam * W;
    float sigmaView = sqrt(max(0.0, dot(viewRayWorld, cov3D * viewRayWorld)));
    float depthBiasM = clamp(uDepthBiasBase + 0.55 * sigmaView + 0.0012 * tz, 0.025, 0.24);
    float dBiased = max(0.11, tz - depthBiasM);
    float ndcZBiased = (-projectionMatrix[2][2] * dBiased + projectionMatrix[3][2]) / dBiased;
    ndcZBiased = clamp(ndcZBiased, -0.9999, 0.9999);

    gl_Position = vec4(ndcCenter.xy + ndcOffset, ndcZBiased, 1.0);
    vLocalPos = vec2(
      position.x * (r1 / max(std1, 1e-4)),
      position.y * (r2 / max(std2, 1e-4))
    );
    vColor = colData.rgb * uColorGain;
    vAlpha = clamp(colData.a * aaFactor * uOpacityScale, 0.0, 0.98);
  }
`;

const FRAGMENT_SHADER = /* glsl */ `
  varying vec3 vColor;
  varying float vAlpha;
  varying vec2 vLocalPos;

  void main() {
    float r2 = dot(vLocalPos, vLocalPos);
    if (r2 > 7.0225) discard;
    float weight = exp(-0.5 * r2);
    float alpha = clamp(weight * vAlpha, 0.0, 0.96);
    if (alpha < 0.01) discard;
    gl_FragColor = vec4(vColor, alpha);
    #include <tonemapping_fragment>
    #include <colorspace_fragment>
  }
`;

export class KosmoHybridGaussianLayer {
  private parent: THREE.Group;
  private baseUrl: string;
  private styleOpts: Required<HybridLayerStyleOpts>;
  private disposed = false;
  private loadStarted = false;

  private mesh: THREE.Mesh | null = null;
  private geo: THREE.InstancedBufferGeometry | null = null;
  private mat: THREE.ShaderMaterial | null = null;
  private indexAttr: THREE.InstancedBufferAttribute | null = null;
  private parsed: ParsedGaussianTextures | null = null;

  // Reusable typed arrays for O(N) 16-bit counting sort
  private sortedIndices: Float32Array | null = null;
  private scratchDepths: Float32Array | null = null;
  private scratchVisIdx: Int32Array | null = null;
  private bucketCounts = new Int32Array(SORT_BUCKETS);

  private camFwd = new THREE.Vector3();
  private camPos = new THREE.Vector3();
  private lastSortFwd = new THREE.Vector3(0, 0, 0);
  private lastSortPos = new THREE.Vector3(NaN, NaN, NaN);
  private lastSortCutY = NaN;
  private lastSortMsStamp = 0;
  private pendingFinalSort = false;
  private forceNextSort = true;

  private stats: KosmoHybridStats = {
    status: 'idle',
    loadedCount: 0,
    visibleCount: 0,
    manifestCount: null,
    usesRawRgbImageTraining: null,
    sortCount: 0,
    lastSortMs: 0,
    error: null,
  };

  constructor(
    parent: THREE.Group,
    baseUrl = KOSMO_HYBRID_BASE_URL,
    styleOpts?: HybridLayerStyleOpts
  ) {
    this.parent = parent;
    this.baseUrl = baseUrl.endsWith('/') ? baseUrl : `${baseUrl}/`;
    this.styleOpts = {
      name: styleOpts?.name ?? 'hybrid_gaussians',
      depthBiasBase: styleOpts?.depthBiasBase ?? 0.045,
      colorGain: styleOpts?.colorGain ?? 1.08,
      opacityScale: styleOpts?.opacityScale ?? 0.88,
    };
  }

  public getStats(): KosmoHybridStats {
    return this.stats;
  }

  public retryIfMissing(): void {
    if (this.disposed) return;
    if (this.stats.status === 'missing' || this.stats.status === 'error') {
      this.loadStarted = false;
      this.ensureLoaded();
    }
  }

  public ensureLoaded(): void {
    if (this.loadStarted || this.disposed) return;
    this.loadStarted = true;
    this.stats.status = 'loading';
    this.stats.error = null;

    const cached = hybridCache.get(this.baseUrl);
    if (cached) {
      if (cached.manifestCount !== null) {
        this.stats.manifestCount = cached.manifestCount;
      }
      if (cached.usesRawRgbImageTraining !== null) {
        this.stats.usesRawRgbImageTraining = cached.usesRawRgbImageTraining;
      }
      try {
        const parsed = parseGaussiansToTextures(cached.buffer);
        this.attachGpuResources(parsed);
        return;
      } catch {
        hybridCache.delete(this.baseUrl);
      }
    }

    const manifestUrl = `${this.baseUrl}manifest.json`;
    const gaussiansUrl = `${this.baseUrl}gaussians.bin`;
    let pendingManifestCount: number | null = null;
    let pendingRawRgb: boolean | null = null;

    // Fetch optional manifest.json in parallel (informational only; N is inferred from bin bytes)
    fetch(manifestUrl)
      .then((res) => (res.ok ? res.json() : null))
      .then((json: { count?: unknown; usesRawRgbImageTraining?: unknown } | null) => {
        if (!json) return;
        if (typeof json.count === 'number' && Number.isFinite(json.count)) {
          pendingManifestCount = json.count;
          const entry = hybridCache.get(this.baseUrl);
          if (entry) entry.manifestCount = json.count;
          if (!this.disposed) {
            this.stats.manifestCount = json.count;
          }
        }
        if (typeof json.usesRawRgbImageTraining === 'boolean') {
          pendingRawRgb = json.usesRawRgbImageTraining;
          const entry = hybridCache.get(this.baseUrl);
          if (entry) entry.usesRawRgbImageTraining = json.usesRawRgbImageTraining;
          if (!this.disposed) {
            this.stats.usesRawRgbImageTraining = json.usesRawRgbImageTraining;
          }
        }
      })
      .catch(() => {
        // Optional manifest; ignore network or parse absence
      });

    fetch(gaussiansUrl)
      .then(async (res) => {
        if (res.status === 404) {
          if (!this.disposed) {
            this.stats.status = 'missing';
            this.stats.error = '等待 hybrid/gaussians.bin 资产就绪';
          }
          return;
        }
        if (!res.ok) {
          throw new Error(`HTTP ${res.status} 加载 gaussians.bin 失败`);
        }
        const buf = await res.arrayBuffer();
        if (this.disposed) return;
        if (buf.byteLength === 0) {
          this.stats.status = 'missing';
          this.stats.error = 'hybrid/gaussians.bin 尚未写入完成';
          return;
        }
        const parsed = parseGaussiansToTextures(buf);
        hybridCache.set(this.baseUrl, {
          buffer: buf,
          manifestCount: pendingManifestCount ?? this.stats.manifestCount,
          usesRawRgbImageTraining: pendingRawRgb ?? this.stats.usesRawRgbImageTraining,
        });
        if (this.disposed) {
          parsed.texPos.dispose();
          parsed.texCovA.dispose();
          parsed.texCovB.dispose();
          parsed.texColor.dispose();
          return;
        }
        this.attachGpuResources(parsed);
      })
      .catch((err) => {
        if (this.disposed) return;
        this.stats.status = 'error';
        this.stats.error = err instanceof Error ? err.message : String(err);
      });
  }

  private attachGpuResources(parsed: ParsedGaussianTextures): void {
    this.parsed = parsed;
    const n = parsed.count;
    this.sortedIndices = new Float32Array(n);
    this.scratchDepths = new Float32Array(n);
    this.scratchVisIdx = new Int32Array(n);
    for (let i = 0; i < n; i++) {
      this.sortedIndices[i] = i;
    }

    const geo = new THREE.InstancedBufferGeometry();
    const quadVerts = new Float32Array([
      -1, -1, 0,
       1, -1, 0,
       1,  1, 0,
      -1,  1, 0,
    ]);
    geo.setAttribute('position', new THREE.BufferAttribute(quadVerts, 3));
    geo.setIndex([0, 1, 2, 0, 2, 3]);

    const indexAttr = new THREE.InstancedBufferAttribute(this.sortedIndices, 1);
    indexAttr.setUsage(THREE.DynamicDrawUsage);
    geo.setAttribute('aSplatIndex', indexAttr);
    geo.instanceCount = n;

    const mat = new THREE.ShaderMaterial({
      uniforms: {
        uTexPos: { value: parsed.texPos },
        uTexCovA: { value: parsed.texCovA },
        uTexCovB: { value: parsed.texCovB },
        uTexColor: { value: parsed.texColor },
        uTexSize: { value: new THREE.Vector2(parsed.texWidth, parsed.texHeight) },
        uViewport: { value: new THREE.Vector2(1280, 720) },
        uSplatScale: { value: 1.0 },
        uCeilingCutY: { value: 9999.0 },
        uDepthBiasBase: { value: this.styleOpts.depthBiasBase },
        uColorGain: { value: this.styleOpts.colorGain },
        uOpacityScale: { value: this.styleOpts.opacityScale },
      },
      vertexShader: VERTEX_SHADER,
      fragmentShader: FRAGMENT_SHADER,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      blending: THREE.NormalBlending,
      premultipliedAlpha: false,
      side: THREE.DoubleSide,
    });

    const mesh = new THREE.Mesh(geo, mat);
    mesh.name = this.styleOpts.name;
    mesh.frustumCulled = false;
    mesh.renderOrder = 2;
    mesh.visible = false;

    this.geo = geo;
    this.mat = mat;
    this.indexAttr = indexAttr;
    this.mesh = mesh;
    this.parent.add(mesh);

    this.stats.status = 'ready';
    this.stats.loadedCount = n;
    this.stats.visibleCount = n;
    this.stats.error = null;
    this.forceNextSort = true;
  }

  private sortBackToFront(camera: THREE.Camera, ceilingCutY: number): void {
    const parsed = this.parsed;
    const sorted = this.sortedIndices;
    const depths = this.scratchDepths;
    const visIdx = this.scratchVisIdx;
    const geo = this.geo;
    const indexAttr = this.indexAttr;
    if (!parsed || !sorted || !depths || !visIdx || !geo || !indexAttr) return;

    const t0 = performance.now();
    camera.getWorldDirection(this.camFwd);
    camera.getWorldPosition(this.camPos);

    const fx = this.camFwd.x;
    const fy = this.camFwd.y;
    const fz = this.camFwd.z;
    const camDot = this.camPos.x * fx + this.camPos.y * fy + this.camPos.z * fz;

    const posX = parsed.posX;
    const posY = parsed.posY;
    const posZ = parsed.posZ;
    const n = parsed.count;

    let visCount = 0;
    let minD = Infinity;
    let maxD = -Infinity;

    for (let i = 0; i < n; i++) {
      if (posY[i] > ceilingCutY) continue;
      const d = posX[i] * fx + posY[i] * fy + posZ[i] * fz - camDot;
      if (d < -0.35) continue;
      depths[visCount] = d;
      visIdx[visCount] = i;
      if (d < minD) minD = d;
      if (d > maxD) maxD = d;
      visCount++;
    }

    if (visCount === 0) {
      geo.instanceCount = 0;
      this.stats.visibleCount = 0;
      this.stats.sortCount++;
      this.stats.lastSortMs = performance.now() - t0;
      return;
    }

    const counts = this.bucketCounts;
    counts.fill(0);
    const invSpan = (SORT_BUCKETS - 1) / Math.max(1e-4, maxD - minD);
    const maxBucket = SORT_BUCKETS - 1;

    // Farther splats map to smaller buckets so draw order is strictly back-to-front
    for (let k = 0; k < visCount; k++) {
      let b = maxBucket - (((depths[k] - minD) * invSpan) | 0);
      if (b < 0) b = 0;
      else if (b > maxBucket) b = maxBucket;
      counts[b]++;
    }

    // Exclusive prefix sum in-place
    let running = 0;
    for (let b = 0; b < SORT_BUCKETS; b++) {
      const c = counts[b];
      counts[b] = running;
      running += c;
    }

    for (let k = 0; k < visCount; k++) {
      let b = maxBucket - (((depths[k] - minD) * invSpan) | 0);
      if (b < 0) b = 0;
      else if (b > maxBucket) b = maxBucket;
      sorted[counts[b]++] = visIdx[k];
    }

    geo.instanceCount = visCount;
    indexAttr.needsUpdate = true;

    this.lastSortFwd.copy(this.camFwd);
    this.lastSortPos.copy(this.camPos);
    this.lastSortCutY = ceilingCutY;
    this.lastSortMsStamp = performance.now();
    this.pendingFinalSort = false;
    this.forceNextSort = false;

    this.stats.visibleCount = visCount;
    this.stats.sortCount++;
    this.stats.lastSortMs = this.lastSortMsStamp - t0;
  }

  public update(opts: KosmoHybridUpdateOpts): KosmoHybridStats {
    if (opts.visible) {
      this.ensureLoaded();
    }
    if (!this.mesh || !this.mat) {
      return this.stats;
    }

    this.mesh.visible = opts.visible && this.stats.status === 'ready';
    if (!this.mesh.visible) {
      return this.stats;
    }

    const uniforms = this.mat.uniforms;
    uniforms.uViewport.value.set(
      Math.max(1, opts.viewportWidthPx),
      Math.max(1, opts.viewportHeightPx)
    );
    uniforms.uSplatScale.value = opts.splatScale;
    uniforms.uCeilingCutY.value = opts.ceilingCutY;

    opts.camera.getWorldDirection(this.camFwd);
    opts.camera.getWorldPosition(this.camPos);

    const moved =
      this.forceNextSort ||
      this.lastSortCutY !== opts.ceilingCutY ||
      this.camFwd.dot(this.lastSortFwd) < 0.9994 ||
      this.camPos.distanceToSquared(this.lastSortPos) > 0.0225;

    const nowMs = performance.now();
    if (moved) {
      if (this.forceNextSort || nowMs - this.lastSortMsStamp >= 55) {
        this.sortBackToFront(opts.camera, opts.ceilingCutY);
      } else {
        this.pendingFinalSort = true;
      }
    } else if (this.pendingFinalSort && nowMs - this.lastSortMsStamp >= 40) {
      this.sortBackToFront(opts.camera, opts.ceilingCutY);
    }

    return this.stats;
  }

  public dispose(): void {
    this.disposed = true;
    if (this.mesh) {
      this.mesh.removeFromParent();
      this.mesh = null;
    }
    this.geo?.dispose();
    this.geo = null;
    this.mat?.dispose();
    this.mat = null;
    this.indexAttr = null;
    if (this.parsed) {
      this.parsed.texPos.dispose();
      this.parsed.texCovA.dispose();
      this.parsed.texCovB.dispose();
      this.parsed.texColor.dispose();
      this.parsed = null;
    }
    this.sortedIndices = null;
    this.scratchDepths = null;
    this.scratchVisIdx = null;
  }
}
