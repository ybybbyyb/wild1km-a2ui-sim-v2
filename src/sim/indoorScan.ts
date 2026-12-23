import { locked } from './lockedPaths';
import { siteRoutes } from './kosmoRoutes';
import { loadKosmoGround, surfaceZ } from './kosmoGround';
import { kosmoVehicleObstacles, markVehicleCells } from './kosmoVehicles';
import {lod} from '../kosmo/tiles'
import { MeshoptDecoder } from 'three/examples/jsm/libs/meshopt_decoder.module.js';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import {
  KosmoHybridGaussianLayer,
  type KosmoHybridStats,
} from './kosmoHybridGaussians';
import { SCENE_PROFILES } from './profiles';
import { TRENCH_STEP_CLIMB_LIMIT_M, loadTrenchSupportPatch, type TrenchSupportPatch } from './trenchPhysics';
import type {
  IndoorScanId,
  ObstacleInstance,
  SceneId,
  TaskRoute,
  TasksPayload,
  TerrainData,
} from './types';

export const INDOOR_SCAN_IDS: readonly IndoorScanId[] = [
  'indoor_floor1',
  'indoor_stairs',
  'indoor_meeting1',
  'indoor_meeting2',
  'indoor_office3',
  'indoor_kosmo1124',
] as const;

export const INDOOR_SCAN_LABELS: Record<IndoorScanId, string> = {
  indoor_floor1: '一楼',
  indoor_stairs: '楼梯',
  indoor_meeting1: '会议室1',
  indoor_meeting2: '会议室2',
  indoor_office3: '办公室3',
  indoor_kosmo1124: '变电站1124',
};

export type IndoorVisualMode = '3dgs' | 'pointcloud' | 'mesh' | 'hybrid';

export function isIndoorScanSceneId(id: SceneId): id is IndoorScanId {
  return (INDOOR_SCAN_IDS as readonly string[]).includes(id);
}

export function resolveDefaultIndoorVisualMode(data: IndoorScanData): IndoorVisualMode {
  const pref = data.meta.default_visual_mode;
  if (pref === 'mesh' && data.meshUrl) return 'mesh';
  if (pref === 'pointcloud') return 'pointcloud';
  if (pref === '3dgs' && data.gsSplats) return '3dgs';
  if (data.meta.scene_id === 'indoor_kosmo1124' && data.meshUrl) return 'mesh';
  if (data.gsSplats) return '3dgs';
  if (data.meta.visual_mode === 'mesh' && data.meshUrl) return 'mesh';
  return 'pointcloud';
}

export function resolveInitialIndoorVisualMode(
  data: IndoorScanData,
  search = ''
): IndoorVisualMode {
  if (data.meta.scene_id === 'indoor_kosmo1124' && search) {
    const visual = new URLSearchParams(search).get('visual');
    if (visual === 'hybrid') return 'hybrid';
    if (visual === 'mesh' && data.meshUrl) return 'mesh';
    if (visual === 'pointcloud') return 'pointcloud';
  }
  return resolveDefaultIndoorVisualMode(data);
}

export interface IndoorTrajSample {
  idx: number;
  t_sec: number;
  x: number;
  y: number;
  z: number;
  floor_z: number;
  yaw: number;
  speed_mps: number;
  s_m: number;
}

export interface IndoorRouteJson {
  route_id: string;
  split: 'dev' | 'protection' | 'confirm';
  start_idx: number;
  goal_idx: number;
  start_xyz: [number, number, number];
  goal_xyz: [number, number, number];
  goal_distance_m: number;
  initial_yaw_rad: number;
  elev_delta_m: number;
  slope_ratio: number;
  path_xy_m: Array<[number, number]>;
}

export interface IndoorRawObstacle {
  x: number;
  y: number;
  z: number;
  radius: number;
  height_m?: number;
  kind?: 'barrier_wall' | 'rigid_entity';
  color_rgb?: [number, number, number];
}

export interface IndoorScanMeta {
  scene_id: IndoorScanId;
  label: string;
  short_name: string;
  source_dir: string;
  source_kind: 'LAS' | 'PCD' | 'GLB' | 'PLY' | string;
  device_model: string;
  scan_start: string;
  scan_end: string;
  duration: string;
  image_num: number;
  raw_points: number;
  splat_count: number;
  voxel_size_m: number;
  visual_mode: 'lidar_pointcloud' | '3dgs_gaussians' | 'mesh';
  default_visual_mode?: IndoorVisualMode;
  visual_file: string;
  upgrade_3dgs_file: string;
  has_3dgs: boolean;
  gs_splat_count?: number;
  gs_psnr_db?: number;
  has_mesh?: boolean;
  mesh_file?: string;
  mesh_triangles?: number;
  has_rgb_texture?: boolean;
  texture_res?: number;
  texture_coverage_pct?: number;
  is_outdoor?: boolean;
  floor_z?: number;
  default_camera?: {
    eye: [number, number, number];
    target: [number, number, number];
  };
  bounds_m: {
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
    minZ: number;
    maxZ: number;
  };
  extent_m: [number, number, number];
  valid_area_m2: number;
  ceiling_clip_z: number;
  default_ceiling_clip: boolean;
  sensor_height_m: number;
  grid: {
    rows: number;
    cols: number;
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
    stepX: number;
    stepY: number;
  };
  obstacle_count: number;
  route_count: number;
  trajectory_length_m: number;
  trajectory_duration_s: number;
}

export interface IndoorScanData {
  meta: IndoorScanMeta;
  splats: Float32Array; // Primary LiDAR colorized point cloud (8 floats/point)
  gsSplats: Float32Array | null; // Optional Ashara 2DGS gaussians (8 floats/splat)
  meshUrl: string | null; // Optional local Open3D Poisson colored mesh.glb
  visualSource: 'pointcloud' | '3dgs';
  trajectory: IndoorTrajSample[];
  rawObstacles: IndoorRawObstacle[];
  previewUrl: string;
}

export interface IndoorLayerOpts {
  visualMode: IndoorVisualMode;
  showTrajectory: boolean;
  showObstacles: boolean;
  ceilingClip: boolean;
  ceilingCutZ: number;
  pointScale: number;
}

export function sampleIndoorPose(traj: IndoorTrajSample[], timeSec: number): IndoorTrajSample {
  if (traj.length === 0) {
    return {
      idx: 0,
      t_sec: 0,
      x: 0,
      y: 0,
      z: 1.1,
      floor_z: 0,
      yaw: 0,
      speed_mps: 0,
      s_m: 0,
    };
  }
  const t = Math.min(traj[traj.length - 1].t_sec, Math.max(traj[0].t_sec, timeSec));
  let lo = 0;
  let hi = traj.length - 1;
  while (lo + 1 < hi) {
    const mid = (lo + hi) >> 1;
    if (traj[mid].t_sec <= t) lo = mid;
    else hi = mid;
  }
  const a = traj[lo];
  const b = traj[Math.min(traj.length - 1, lo + 1)];
  const dt = Math.max(1e-4, b.t_sec - a.t_sec);
  const w = Math.min(1, Math.max(0, (t - a.t_sec) / dt));
  let dyaw = b.yaw - a.yaw;
  while (dyaw > Math.PI) dyaw -= Math.PI * 2;
  while (dyaw < -Math.PI) dyaw += Math.PI * 2;
  return {
    idx: w < 0.5 ? a.idx : b.idx,
    t_sec: t,
    x: a.x + (b.x - a.x) * w,
    y: a.y + (b.y - a.y) * w,
    z: a.z + (b.z - a.z) * w,
    floor_z: a.floor_z + (b.floor_z - a.floor_z) * w,
    yaw: a.yaw + dyaw * w,
    speed_mps: a.speed_mps + (b.speed_mps - a.speed_mps) * w,
    s_m: a.s_m + (b.s_m - a.s_m) * w,
  };
}

function validateSplatBuffer(buf: ArrayBuffer, label: string): Float32Array {
  if (buf.byteLength % 32 !== 0) {
    throw new Error(`${label} 二进制长度异常 (${buf.byteLength} B)`);
  }
  return new Float32Array(buf);
}

function isSolidMeshAsset(url: string | null | undefined): boolean {
  return Boolean(
    url && (url.endsWith('solid.glb') || url.endsWith('solid_trench_candidate.glb'))
  );
}

export async function loadIndoorScanScene(
  sceneId: IndoorScanId,
  opts?: { loadTrenchCandidate?: boolean }
): Promise<TerrainData> {
  const base = `/assets/indoor-scans/${sceneId}/`;
  const wantTrenchCandidate =
    sceneId === 'indoor_kosmo1124' &&
    (opts?.loadTrenchCandidate === true ||
      (typeof location !== 'undefined' &&
        new URLSearchParams(location.search).get('trench_candidate') !== '0' &&
        (new URLSearchParams(location.search).get('trench_candidate') === '1' ||
          new URLSearchParams(location.search).get('visual') === 'solid')));
  const [metaRes, gridRes, trajRes, obsRes] = await Promise.all([
    fetch(`${base}meta.json`),
    fetch(`${base}grid.bin`),
    fetch(`${base}trajectory.json`),
    fetch(`${base}obstacles.json`),
  ]);
  if (!metaRes.ok || !gridRes.ok || !trajRes.ok || !obsRes.ok) {
    if (sceneId === 'indoor_kosmo1124') {
      throw new Error(
        `缺少变电站实测 1124 场景资产 (${sceneId})，请先运行 node scripts/importKosmo1124.mjs 导入模型目录`
      );
    }
    throw new Error(`缺少室内扫描场景资产: ${sceneId}`);
  }

  const [meta, gridBuf, trajJson, obsJson] = await Promise.all([
    metaRes.json() as Promise<IndoorScanMeta>,
    gridRes.arrayBuffer(),
    trajRes.json() as Promise<{ trajectory: IndoorTrajSample[]; routes: IndoorRouteJson[] }>,
    obsRes.json() as Promise<{ obstacles: IndoorRawObstacle[] }>,
  ]);

  const splatFile = meta.visual_file || 'splats.bin';
  const fetchPromises: [Promise<Response>, Promise<Response | null>] = [
    fetch(`${base}${splatFile}`),
    meta.has_3dgs && meta.upgrade_3dgs_file
      ? fetch(`${base}${meta.upgrade_3dgs_file}`)
      : Promise.resolve(null),
  ];
  const [splatRes, gsRes] = await Promise.all(fetchPromises);
  if (!splatRes.ok) {
    throw new Error(`缺少室内场景点云层 ${sceneId}/${splatFile}`);
  }
  const splats = validateSplatBuffer(await splatRes.arrayBuffer(), `${sceneId}/${splatFile}`);
  if (meta.splat_count > 0 && splats.length / 8 !== meta.splat_count) {
    throw new Error(`室内场景 ${sceneId} 点云数量不匹配`);
  }

  let gsSplats: Float32Array | null = null;
  if (gsRes && gsRes.ok) {
    gsSplats = validateSplatBuffer(await gsRes.arrayBuffer(), `${sceneId}/${meta.upgrade_3dgs_file}`);
  }
  const visualSource: 'pointcloud' | '3dgs' = gsSplats ? '3dgs' : 'pointcloud';
  let trenchSupport: TrenchSupportPatch | undefined = undefined;
  if (wantTrenchCandidate) {
    trenchSupport = await loadTrenchSupportPatch(base, { allowGeometryHold: true });
  }
  const useSolid =
    sceneId === 'indoor_kosmo1124' &&
    (opts?.loadTrenchCandidate === true ||
      (typeof location !== 'undefined' &&
        new URLSearchParams(location.search).get('visual') === 'solid'));
  const solidMeshFile = trenchSupport ? trenchSupport.candidateVisualFile : 'solid.glb';
  const meshUrl = useSolid
    ? `${base}${solidMeshFile}`
    : meta.has_mesh && meta.mesh_file
      ? `${base}${meta.mesh_file}`
      : null;

  const { rows, cols, minX, maxX, minY, maxY, stepX, stepY } = meta.grid;
  const cellCount = rows * cols;
  const expectedGridBytes = cellCount * 9;
  if (gridBuf.byteLength !== expectedGridBytes) {
    throw new Error(
      `室内场景 ${sceneId} grid.bin 长度不匹配 (实际 ${gridBuf.byteLength} vs 期望 ${expectedGridBytes})`
    );
  }
  const heights = new Float32Array(gridBuf, 0, cellCount);
  const slopesDeg = new Float32Array(gridBuf, cellCount * 4, cellCount);
  const validCells = new Uint8Array(gridBuf, cellCount * 8, cellCount);

  if (trenchSupport) {
    trenchSupport.siteGround = await loadKosmoGround(base, meta.grid, trenchSupport,
      heights, slopesDeg, validCells, TRENCH_STEP_CLIMB_LIMIT_M);
  }

  const rawObstacles = Array.isArray(obsJson.obstacles) ? obsJson.obstacles : [];
  const obstacles: ObstacleInstance[] = rawObstacles.map((o) => {
    const r = Math.max(0.18, o.radius);
    const h = Math.max(0.5, o.height_m ?? 1.4);
    return {
      kind: o.kind === 'barrier_wall' ? 'barrier_wall' : 'rigid_entity',
      x: o.x,
      y: o.y,
      z: o.z,
      radius: r,
      scale: 1,
      yaw: 0,
      collidable: true,
      sizeXY: [r * 1.75, r * 1.75],
      zRange: [o.z, o.z + h],
      colorRgb: o.color_rgb,
    };
  });

  if (sceneId === 'indoor_kosmo1124') {
    const vehicles = kosmoVehicleObstacles();
    obstacles.push(...vehicles);
    markVehicleCells(validCells, meta.grid, vehicles);
  }

  const field = trenchSupport?.siteGround;
  if (field) {
    const res = await fetch(base+'trench_candidate/route-cells.bin');
    if (!res.ok) throw Error('Missing V4 route support');
    field.routeCells = new Uint8Array(await res.arrayBuffer());
    if (field.routeCells.length !== Math.ceil(field.mm.length/8)) throw Error('Invalid V4 route support');
  }
  const splits: TasksPayload['splits'] = { dev: [], protection: [], confirm: [] };
  for (const rt of trajJson.routes || []) {
    const route: TaskRoute = {
      route_id: rt.route_id,
      split: rt.split,
      start_idx: rt.start_idx,
      goal_idx: rt.goal_idx,
      start_xyz: rt.start_xyz,
      goal_xyz: rt.goal_xyz,
      goal_distance_m: rt.goal_distance_m,
      initial_yaw_rad: rt.initial_yaw_rad,
      elev_delta_m: rt.elev_delta_m,
      slope_ratio: rt.slope_ratio,
      start_clearance_m: 0.9,
      goal_clearance_m: 0.9,
      corridor_obstacles: 0,
      obstacle_types: {},
      max_nav_steps: Math.max(240, Math.ceil(rt.goal_distance_m * 16)),
      astar_path_xy_m: rt.path_xy_m,
    };
    const path = field && siteRoutes[route.route_id];
    const plan = field && locked[route.route_id];
    if (plan) {
      if (route.route_id==='K1124-06') {
        // Keep the start from R12. Preserve the survey target and use the approach heading.
        if (!path || !path[0]) throw Error('Missing R12 start');
        const [x,y]=path[0];
        route.start_xyz=[x,y,surfaceZ(field,x,y)];
        route.initial_yaw_rad=Math.PI/6;
        route.goal_distance_m=Math.hypot(route.goal_xyz[0]-x,route.goal_xyz[1]-y);
        route.elev_delta_m=route.goal_xyz[2]-route.start_xyz[2];
        route.slope_ratio=route.elev_delta_m/route.goal_distance_m;
      }
      const matches=(p:number[],q:number[])=>p[0]===q[0] && p[1]===q[1];
      if(!matches(route.start_xyz,plan.start)||!matches(route.goal_xyz,plan.goal)||
        (plan.status==='connected' && (!plan.path.length||!matches(plan.path[0],plan.start)||
          !matches(plan.path[plan.path.length-1],plan.goal)))) throw Error('Survey changed. Rebuild the locked routes.');
      route.astar_path_xy_m=plan.path;
    } else if (field && path) {
      const [sx,sy] = path[0];
      // On 02 the original equipment landmark stays the scoring target.
      const [gx,gy] = route.route_id==='K1124-02' ? rt.goal_xyz : path[path.length-1];
      route.start_xyz = [sx,sy,surfaceZ(field,sx,sy)];
      route.goal_xyz = [gx,gy,surfaceZ(field,gx,gy)];
      route.goal_distance_m = Math.hypot(gx-sx,gy-sy);
      route.elev_delta_m = route.goal_xyz[2]-route.start_xyz[2];
      route.slope_ratio = route.elev_delta_m/route.goal_distance_m;
      const heading = path[Math.min(path.length-1,4)];
      route.initial_yaw_rad = Math.atan2(heading[1]-sy, heading[0]-sx);
      route.astar_path_xy_m = path.filter((_,i)=>i%3===0 || i===path.length-1);
      // Runtime budgets use the full polyline length via computeFairRouteBudget.
    }
    splits[rt.split].push(route);
  }

  const profile = SCENE_PROFILES[sceneId];
  if (profile) {
    profile.extentM = [meta.extent_m[0], meta.extent_m[1]];
    profile.validAreaM2 = meta.valid_area_m2;
    profile.obstacleCount = obstacles.length;
    profile.taskCount = (trajJson.routes || []).length;
  }

  const indoorScan: IndoorScanData = {
    meta,
    splats,
    gsSplats,
    meshUrl,
    visualSource,
    trajectory: trajJson.trajectory || [],
    rawObstacles,
    previewUrl: `${base}preview.jpg`,
  };

  return {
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
    minZ: meta.bounds_m.minZ,
    maxZ: meta.bounds_m.maxZ,
    heights,
    slopesDeg,
    validCells,
    indoorScan,
    trenchSupport,
    obstacles,
    tasks: {
      schema: meta.is_outdoor ? 'kosmo1124-outdoor-v1' : 'swls-h70-indoor-v1',
      seed: 20261221,
      usd: '',
      goal_success_radius_m: meta.is_outdoor ? 0.65 : 0.55,
      splits,
    },
    buildMeta: {
      seed: 20261221,
      step_m: 0.5 * (stepX + stepY),
      source: `${meta.device_model}/${meta.source_dir}`,
      height_m: [meta.bounds_m.minZ, meta.bounds_m.maxZ],
      slope_deg_p50_p90_p99_max: [2, 8, 16, 30],
      vertices: (gsSplats ?? splats).length / 8,
      triangles: meta.mesh_triangles ?? 0,
      counts: { rocks: obstacles.length, trees: 0, bushes: 0, logs: 0 },
      safe_candidates: (trajJson.routes || []).length,
      usd_sha256: '',
    },
  };
}

function createSplatPoints(
  data: Float32Array,
  softness: number,
  alphaCutoff: number,
  disposableGeos: THREE.BufferGeometry[],
  disposableMats: THREE.Material[]
) {
  const count = data.length / 8;
  const posArr = new Float32Array(count * 3);
  const colArr = new Float32Array(count * 3);
  const sizeArr = new Float32Array(count);
  const alphaArr = new Float32Array(count);
  for (let i = 0; i < count; i++) {
    const o = i * 8;
    posArr[i * 3] = data[o];
    posArr[i * 3 + 1] = data[o + 2];
    posArr[i * 3 + 2] = -data[o + 1];
    sizeArr[i] = data[o + 3];
    colArr[i * 3] = data[o + 4];
    colArr[i * 3 + 1] = data[o + 5];
    colArr[i * 3 + 2] = data[o + 6];
    alphaArr[i] = data[o + 7];
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(posArr, 3));
  geo.setAttribute('aColor', new THREE.BufferAttribute(colArr, 3));
  geo.setAttribute('aSize', new THREE.BufferAttribute(sizeArr, 1));
  geo.setAttribute('aAlpha', new THREE.BufferAttribute(alphaArr, 1));
  disposableGeos.push(geo);

  const uniforms = {
    uProjScale: { value: 780.0 },
    uPointScale: { value: 1.0 },
    uCeilingCutY: { value: 9999.0 },
  };
  const mat = new THREE.ShaderMaterial({
    uniforms,
    vertexShader: `
      attribute vec3 aColor;
      attribute float aSize;
      attribute float aAlpha;
      uniform float uProjScale;
      uniform float uPointScale;
      varying vec3 vColor;
      varying float vAlpha;
      varying float vWorldY;
      void main() {
        vColor = aColor;
        vAlpha = aAlpha;
        vWorldY = position.y;
        vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
        gl_Position = projectionMatrix * mvPos;
        float dist = max(0.35, -mvPos.z);
        gl_PointSize = clamp(aSize * uProjScale * uPointScale / dist, 1.6, 32.0);
      }
    `,
    fragmentShader: `
      uniform float uCeilingCutY;
      varying vec3 vColor;
      varying float vAlpha;
      varying float vWorldY;
      void main() {
        if (vWorldY > uCeilingCutY) discard;
        vec2 c = gl_PointCoord - vec2(0.5);
        float r2 = dot(c, c) * 4.0;
        if (r2 > 1.0) discard;
        float soft = exp(-${softness.toFixed(2)} * r2);
        float alpha = soft * vAlpha;
        if (alpha < ${alphaCutoff.toFixed(3)}) discard;
        gl_FragColor = vec4(vColor, alpha);
      }
    `,
    transparent: true,
    depthWrite: true,
    depthTest: true,
  });
  disposableMats.push(mat);

  const points = new THREE.Points(geo, mat);
  points.frustumCulled = false;
  return { points, uniforms };
}

export function indoorScanLayer(root: THREE.Group, data: IndoorScanData) {
  const group = new THREE.Group();
  root.add(group);
  let disposed = false;

  const disposableGeos: THREE.BufferGeometry[] = [];
  const disposableMats: THREE.Material[] = [];
  const disposableTexs: THREE.Texture[] = [];

  // 1a. LiDAR Colorized Point Cloud Layer
  const pcLayer = createSplatPoints(data.splats, 2.2, 0.08, disposableGeos, disposableMats);
  group.add(pcLayer.points);

  // 1b. Ashara 2DGS Gaussian Splatting Layer (when trained & present)
  const gsLayer = data.gsSplats
    ? createSplatPoints(data.gsSplats, 3.1, 0.04, disposableGeos, disposableMats)
    : null;
  if (gsLayer) {
    group.add(gsLayer.points);
  }

  // 1c. Local Open3D Poisson Colored 3D Surface Mesh (loaded lazily from mesh.glb)
  const isKosmo1124 = data.meta.scene_id === 'indoor_kosmo1124';
  const meshGroup = new THREE.Group();
  meshGroup.visible = false;
  group.add(meshGroup);
  const meshClipPlane = new THREE.Plane(new THREE.Vector3(0, -1, 0), 9999.0);
  let meshFailed = false;
  const kosmoMeshMats: THREE.MeshStandardMaterial[] = [];
  let kosmoMeshHybridStyled = false;
  let meshLoading = false;
  let meshLoaded = false;

  // 1d. Isolated anisotropic 3D Gaussian fusion layer (indoor_kosmo1124 ONLY)
  const kosmoHybridLayer = isKosmo1124 ? new KosmoHybridGaussianLayer(group) : null;

  const applyKosmoMeshFusionStyle = (hybridStyle: boolean) => {
    if (!isKosmo1124 || kosmoMeshHybridStyled === hybridStyle) return;
    kosmoMeshHybridStyled = hybridStyle;
    for (const mat of kosmoMeshMats) {
      if (hybridStyle) {
        mat.polygonOffset = true;
        mat.polygonOffsetFactor = 1.5;
        mat.polygonOffsetUnits = 2.0;
        mat.roughness = 0.86;
        mat.metalness = 0.04;
        mat.envMapIntensity = 0.14;
      } else {
        mat.polygonOffset = false;
        mat.polygonOffsetFactor = 0;
        mat.polygonOffsetUnits = 0;
        mat.roughness = 0.78;
        mat.metalness = 0.08;
        mat.envMapIntensity = 0.16;
      }
      mat.needsUpdate = true;
    }
  };

  let tile:ReturnType<typeof lod>|undefined
  const ensureMeshLoaded = () => {
    if (meshFailed || !data.meshUrl || meshLoading || meshLoaded || disposed) return;
    meshLoading = true;
    new GLTFLoader().setMeshoptDecoder(MeshoptDecoder).load(
      location.protocol==='kosmo:' && new URLSearchParams(location.search).get('render')==='cpu'
        ? data.meshUrl.replace('solid_trench_candidate.glb','solid_trench_cpu.glb'):data.meshUrl,
      (gltf) => {
        if (disposed) {
          gltf.scene.traverse((obj) => {
            if (obj instanceof THREE.Mesh) {
              obj.geometry.dispose();
              for (const m of [obj.material].flat()) m.dispose();
            }
          });
          return;
        }
        const mRoot = gltf.scene;
        mRoot.rotation.x = -Math.PI / 2;
        mRoot.traverse((obj) => {
          if (obj instanceof THREE.Mesh) {
            if (!obj.geometry.attributes.normal) {
              obj.geometry.computeVertexNormals();
            }
            const origMat = Array.isArray(obj.material) ? obj.material[0] : obj.material;
            disposableGeos.push(obj.geometry);
            if (origMat instanceof THREE.MeshBasicMaterial) {
              // Corridor KHR_materials_unlit photo-atlas or fallback vertex-color primitive
              const texMap = origMat.map ?? null;
              if (texMap) {
                texMap.colorSpace = THREE.SRGBColorSpace;
                texMap.anisotropy = 8;
                texMap.needsUpdate = true;
                disposableTexs.push(texMap);
              }
              const mat = new THREE.MeshBasicMaterial({
                map: texMap,
                vertexColors: !texMap && Boolean(obj.geometry.attributes.color),
                color: 0xffffff,
                side: THREE.DoubleSide,
                clippingPlanes: [meshClipPlane],
                toneMapped: false,
              });
              disposableMats.push(mat);
              obj.material = mat;
              obj.castShadow = false;
              obj.receiveShadow = false;
            } else {
              const texMap =
                origMat instanceof THREE.MeshStandardMaterial ? origMat.map : null;
              if (texMap) {
                texMap.colorSpace = THREE.SRGBColorSpace;
                texMap.anisotropy = 8;
                texMap.needsUpdate = true;
                disposableTexs.push(texMap);
              }
              const mat = new THREE.MeshStandardMaterial({
                map: texMap,
                emissiveMap: texMap,
                emissive: texMap ? new THREE.Color(0xffffff) : new THREE.Color(0x000000),
                emissiveIntensity: texMap ? 0.56 : 0,
                vertexColors: !texMap && Boolean(obj.geometry.attributes.color),
                color: texMap ? 0xffffff : obj.geometry.attributes.color ? 0xffffff : 0xcbd5e1,
                roughness: isKosmo1124 ? 0.78 : 0.92,
                metalness: isKosmo1124 ? 0.08 : 0.02,
                ...(isKosmo1124 ? { envMapIntensity: 0.16 } : {}),
                side: THREE.DoubleSide,
                clippingPlanes: [meshClipPlane],
              });
              if (isKosmo1124) {
                kosmoMeshMats.push(mat);
              }
              disposableMats.push(mat);
              obj.material = mat;
              obj.castShadow = true;
              obj.receiveShadow = true;
            }
          }
        });
        if (isKosmo1124 && kosmoMeshHybridStyled) {
          kosmoMeshHybridStyled = false;
          applyKosmoMeshFusionStyle(true);
        }
        meshGroup.add(mRoot);
        if(data.meshUrl?.endsWith('solid_trench_candidate.glb'))tile=lod(mRoot)
        meshLoaded = true;
      },
      undefined,
      (err) => {
        console.error('Failed to load indoor mesh.glb:', err);
        if (isSolidMeshAsset(data.meshUrl)) {
          meshFailed = true;
          window.dispatchEvent(new Event('kosmo-load-error'));
        }
        meshLoading = false;
      }
    );
  };

  if (resolveDefaultIndoorVisualMode(data) === 'mesh') {
    ensureMeshLoaded();
  }

  // 2. Subtle floor reference grid aligned to leveled ground
  const span = Math.ceil(Math.max(data.meta.extent_m[0], data.meta.extent_m[1]) + 4);
  const grid = new THREE.GridHelper(span, Math.min(80, Math.max(12, span)), 0x264b63, 0x132234);
  const gridCx = 0.5 * (data.meta.bounds_m.minX + data.meta.bounds_m.maxX);
  const gridCy = 0.5 * (data.meta.bounds_m.minY + data.meta.bounds_m.maxY);
  grid.position.set(
    gridCx,
    isKosmo1124 ? data.meta.bounds_m.minZ - 0.15 : (data.meta.floor_z ?? 0) - 0.02,
    -gridCy
  );
  if (isKosmo1124 && resolveDefaultIndoorVisualMode(data) === 'mesh') {
    grid.visible = false;
  }
  group.add(grid);

  // 3. Real SWLS-H70 handheld scan trajectory & moving scanner marker
  const trajGroup = new THREE.Group();
  const trajPts = data.trajectory.map((p) => new THREE.Vector3(p.x, p.z + 0.02, -p.y));
  if (trajPts.length >= 2) {
    const lineGeo = new THREE.BufferGeometry().setFromPoints(trajPts);
    const lineMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.9 });
    disposableGeos.push(lineGeo);
    disposableMats.push(lineMat);
    trajGroup.add(new THREE.Line(lineGeo, lineMat));
  }
  const egoCone = new THREE.Mesh(
    new THREE.ConeGeometry(0.18, 0.56, 4).rotateZ(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ color: 0xffb454, toneMapped: false })
  );
  disposableGeos.push(egoCone.geometry);
  disposableMats.push(egoCone.material);
  trajGroup.add(egoCone);
  group.add(trajGroup);

  // 4. Optional translucent static obstacle boxes
  const obstaclesGroup = new THREE.Group();
  obstaclesGroup.visible = false;
  if (data.rawObstacles.length > 0) {
    const unitBox = new THREE.BoxGeometry(1, 1, 1);
    const unitEdge = new THREE.EdgesGeometry(unitBox);
    const obsMat = new THREE.MeshBasicMaterial({
      color: 0xf59e0b,
      transparent: true,
      opacity: 0.22,
      depthWrite: false,
    });
    const edgeMat = new THREE.LineBasicMaterial({
      color: 0xfbbf24,
      transparent: true,
      opacity: 0.55,
    });
    disposableGeos.push(unitBox, unitEdge);
    disposableMats.push(obsMat, edgeMat);

    for (const o of data.rawObstacles) {
      const h = Math.max(0.5, o.height_m ?? 1.4);
      const sx = Math.max(0.24, o.radius * 1.75);
      const mesh = new THREE.Mesh(unitBox, obsMat);
      mesh.position.set(o.x, o.z + h * 0.5, -o.y);
      mesh.scale.set(sx, h, sx);
      const wire = new THREE.LineSegments(unitEdge, edgeMat);
      wire.position.copy(mesh.position);
      wire.scale.copy(mesh.scale);
      obstaclesGroup.add(mesh, wire);
    }
  }
  group.add(obstaclesGroup);

  return {
    update(
      timeSec: number,
      opts: IndoorLayerOpts,
      viewportHeightPx = 720,
      camera?: THREE.Camera,
      viewportWidthPx = 1280
    ): IndoorTrajSample {
      const pose = sampleIndoorPose(data.trajectory, timeSec);
      egoCone.position.set(pose.x, pose.z, -pose.y);
      egoCone.rotation.y = pose.yaw;

      const projScale = Math.max(460, viewportHeightPx * 1.15);
      const cutY = opts.ceilingClip ? opts.ceilingCutZ : 9999.0;

      pcLayer.uniforms.uProjScale.value = projScale;
      pcLayer.uniforms.uPointScale.value = opts.pointScale * (isSolidMeshAsset(data.meshUrl) ? 0.12 : 1);
      pcLayer.uniforms.uCeilingCutY.value = cutY;

      if (gsLayer) {
        gsLayer.uniforms.uProjScale.value = projScale;
        gsLayer.uniforms.uPointScale.value = opts.pointScale;
        gsLayer.uniforms.uCeilingCutY.value = cutY;
      }

      if(camera)tile?.update(camera)
      meshClipPlane.constant = cutY;

      const effectiveMode: IndoorVisualMode =
        opts.visualMode === 'hybrid' && !kosmoHybridLayer
          ? data.meshUrl
            ? 'mesh'
            : 'pointcloud'
          : opts.visualMode === '3dgs' && !gsLayer
            ? 'pointcloud'
            : opts.visualMode === 'mesh' && !data.meshUrl
              ? 'pointcloud'
              : opts.visualMode;

      const wantsMesh = effectiveMode === 'mesh' || effectiveMode === 'hybrid';
      if (wantsMesh) {
        ensureMeshLoaded();
      }

      let hybridReady = false;
      if (kosmoHybridLayer) {
        applyKosmoMeshFusionStyle(effectiveMode === 'hybrid');
        if (camera) {
          const st = kosmoHybridLayer.update({
            visible: effectiveMode === 'hybrid',
            ceilingCutY: cutY,
            splatScale: opts.pointScale,
            camera,
            viewportWidthPx,
            viewportHeightPx,
          });
          hybridReady = st.status === 'ready';
        } else if (effectiveMode === 'hybrid') {
          kosmoHybridLayer.ensureLoaded();
        }
      }

      if (gsLayer) gsLayer.points.visible = effectiveMode === '3dgs';
      meshGroup.visible = wantsMesh && meshLoaded;
      pcLayer.points.visible =
        effectiveMode === 'pointcloud' ||
        (effectiveMode === 'mesh' && !meshLoaded) ||
        (effectiveMode === 'hybrid' && !meshLoaded && !hybridReady);
      if (isKosmo1124) {
        grid.visible = effectiveMode === 'pointcloud';
      }
      trajGroup.visible = opts.showTrajectory;
      obstaclesGroup.visible = opts.showObstacles;
      return pose;
    },
    getHybridStats(): KosmoHybridStats | null {
      return kosmoHybridLayer ? kosmoHybridLayer.getStats() : null;
    },
    retryHybridLoad(): void {
      kosmoHybridLayer?.retryIfMissing();
    },
    isMeshLoaded(): boolean {
      return meshLoaded;
    },
    dispose() {
      disposed = true;
      tile?.dispose()
      kosmoHybridLayer?.dispose();
      group.removeFromParent();
      for (const g of disposableGeos) g.dispose();
      for (const m of disposableMats) m.dispose();
      for (const tex of disposableTexs) tex.dispose();
    },
  };
}
