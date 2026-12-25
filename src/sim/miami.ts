import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import type { MiamiIntegrityStatus, ObstacleInstance, ObstacleKind, TaskRoute, TasksPayload, TerrainData } from './types';

const BASE = '/assets/ashara-miami/';
export const MIAMI_SCENE_ID = 'ashara_miami' as const;

export interface MiamiTrajSample {
  sweep_idx: number;
  t_sec: number;
  x: number;
  y: number;
  z: number;
  yaw: number;
  speed_mps: number;
  s_m: number;
  split: 'train' | 'guard' | 'test';
}

export interface MiamiDynamicActor {
  id: string;
  cls: string;
  x: number;
  y: number;
  z: number;
  yaw: number;
  l: number;
  w: number;
  h: number;
}

export interface MiamiDynamicFrame {
  t_sec: number;
  actors: MiamiDynamicActor[];
}

export interface MiamiMeta {
  scene_id: string;
  sequence_id: string;
  city: string;
  duration_s: number;
  path_length_m: number;
  sweeps: number;
  gaussians_count: number;
  collision_triangles: number;
  dynamic_tracks: number;
  bounds_m: { minX: number; maxX: number; minY: number; maxY: number };
}

export interface MiamiData {
  meta: MiamiMeta;
  trajectory: MiamiTrajSample[];
  dynamicFrames: MiamiDynamicFrame[];
  gaussians: Float32Array; // 8 floats per splat: x, y, z, scale, r, g, b, opacity
}

export function sampleMiamiPose(traj: MiamiTrajSample[], timeSec: number): MiamiTrajSample {
  if (traj.length === 0) {
    return { sweep_idx: 0, t_sec: 0, x: 0, y: 0, z: 0, yaw: 0, speed_mps: 0, s_m: 0, split: 'train' };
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
    sweep_idx: w < 0.5 ? a.sweep_idx : b.sweep_idx,
    t_sec: t,
    x: a.x + (b.x - a.x) * w,
    y: a.y + (b.y - a.y) * w,
    z: a.z + (b.z - a.z) * w,
    yaw: a.yaw + dyaw * w,
    speed_mps: a.speed_mps + (b.speed_mps - a.speed_mps) * w,
    s_m: a.s_m + (b.s_m - a.s_m) * w,
    split: a.split,
  };
}

export interface RawMiamiObstacle {
  x: number;
  y: number;
  z: number;
  radius: number;
  height_m?: number;
  kind?: Extract<ObstacleKind, 'barrier_wall' | 'tree_or_pole' | 'rigid_entity'>;
  size_xy_m?: [number, number];
  yaw?: number;
  rect_xy_m?: [number, number, number, number];
  z_range_m?: [number, number];
}

/**
 * Compute terrain slope (deg) via valid-neighbor finite differences on a 2.5D height grid.
 * Avoids artificial cliff artifacts at valid/invalid cell boundaries.
 */
export function computeSlopesFromHeightGrid(
  heights: Float32Array,
  validCells: Uint8Array | undefined,
  rows: number,
  cols: number,
  stepX: number,
  stepY: number
): Float32Array {
  const slopesDeg = new Float32Array(rows * cols);
  const safeStepX = Math.max(1e-4, stepX);
  const safeStepY = Math.max(1e-4, stepY);
  const isValid = (r: number, c: number): boolean => {
    if (r < 0 || r >= rows || c < 0 || c >= cols) return false;
    return !validCells || validCells[r * cols + c] === 1;
  };

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      if (validCells && validCells[idx] !== 1) {
        slopesDeg[idx] = 0;
        continue;
      }
      const hC = heights[idx];
      let dzdx = 0;
      const hasL = isValid(r, c - 1);
      const hasR = isValid(r, c + 1);
      if (hasL && hasR) {
        dzdx = (heights[r * cols + (c + 1)] - heights[r * cols + (c - 1)]) / (2 * safeStepX);
      } else if (hasR) {
        dzdx = (heights[r * cols + (c + 1)] - hC) / safeStepX;
      } else if (hasL) {
        dzdx = (hC - heights[r * cols + (c - 1)]) / safeStepX;
      }

      let dzdy = 0;
      const hasD = isValid(r - 1, c);
      const hasU = isValid(r + 1, c);
      if (hasD && hasU) {
        dzdy = (heights[(r + 1) * cols + c] - heights[(r - 1) * cols + c]) / (2 * safeStepY);
      } else if (hasU) {
        dzdy = (heights[(r + 1) * cols + c] - hC) / safeStepY;
      } else if (hasD) {
        dzdy = (hC - heights[(r - 1) * cols + c]) / safeStepY;
      }

      slopesDeg[idx] = (Math.atan(Math.hypot(dzdx, dzdy)) * 180) / Math.PI;
    }
  }
  return slopesDeg;
}

/**
 * Convert raw Miami static obstacle records into ObstacleInstance proxies.
 * Supports both legacy cylinder records and compact OBB/AABB wall proxies (size_xy_m + yaw / rect_xy_m).
 */
export function buildMiamiObstacleInstances(rawObstacles: readonly RawMiamiObstacle[]): ObstacleInstance[] {
  return rawObstacles.map((o) => {
    const hasSizeXY =
      Array.isArray(o.size_xy_m) &&
      o.size_xy_m.length === 2 &&
      Number.isFinite(o.size_xy_m[0]) &&
      Number.isFinite(o.size_xy_m[1]) &&
      o.size_xy_m[0] > 0 &&
      o.size_xy_m[1] > 0;
    const hasRectXY =
      Array.isArray(o.rect_xy_m) &&
      o.rect_xy_m.length === 4 &&
      o.rect_xy_m.every((v) => Number.isFinite(v)) &&
      o.rect_xy_m[2] > o.rect_xy_m[0] &&
      o.rect_xy_m[3] > o.rect_xy_m[1];
    const hasZRange =
      Array.isArray(o.z_range_m) &&
      o.z_range_m.length === 2 &&
      Number.isFinite(o.z_range_m[0]) &&
      Number.isFinite(o.z_range_m[1]) &&
      o.z_range_m[1] > o.z_range_m[0];

    const sizeXY: [number, number] | undefined = hasSizeXY
      ? [o.size_xy_m![0], o.size_xy_m![1]]
      : undefined;
    const rectXY: [number, number, number, number] | undefined = hasRectXY
      ? [o.rect_xy_m![0], o.rect_xy_m![1], o.rect_xy_m![2], o.rect_xy_m![3]]
      : undefined;
    const effectiveRadius = sizeXY
      ? 0.5 * Math.hypot(sizeXY[0], sizeXY[1])
      : rectXY
        ? 0.5 * Math.hypot(rectXY[2] - rectXY[0], rectXY[3] - rectXY[1])
        : Math.max(0.25, o.radius);

    return {
      kind: o.kind ?? ('barrier_wall' as const),
      x: o.x,
      y: o.y,
      z: o.z,
      radius: effectiveRadius,
      scale: 1,
      yaw: Number.isFinite(o.yaw) ? (o.yaw as number) : 0,
      collidable: true,
      sizeXY,
      rectXY,
      zRange: hasZRange ? [o.z_range_m![0], o.z_range_m![1]] : [o.z, o.z + (o.height_m ?? 1.6)],
    };
  });
}

export async function loadMiami(): Promise<TerrainData> {
  const [metaRes, trajRes, dynRes, gaussRes, obsRes, glbRes] = await Promise.all([
    fetch(`${BASE}meta.json`),
    fetch(`${BASE}trajectory.json`),
    fetch(`${BASE}dynamic_objects.json`),
    fetch(`${BASE}gaussians.bin`),
    fetch(`${BASE}collision_obstacles.json`),
    fetch(`${BASE}collision_tsdf.glb`),
  ]);
  if (!metaRes.ok || !trajRes.ok || !dynRes.ok || !gaussRes.ok) {
    throw new Error('缺少 Ashara Miami 三路融合重建资产');
  }
  const [meta, trajJson, dynJson, gaussBuf] = await Promise.all([
    metaRes.json() as Promise<MiamiMeta>,
    trajRes.json() as Promise<{ trajectory: MiamiTrajSample[] }>,
    dynRes.json() as Promise<{ frames: MiamiDynamicFrame[] }>,
    gaussRes.arrayBuffer(),
  ]);

  if (gaussBuf.byteLength % 32 !== 0 || (meta.gaussians_count && gaussBuf.byteLength !== meta.gaussians_count * 32)) {
    throw new Error(
      `Miami 高斯视觉层数据损坏或长度不匹配 (实际 ${gaussBuf.byteLength} B vs 期望 ${(meta.gaussians_count || 0) * 32} B)`
    );
  }
  const gaussFloats = new Float32Array(gaussBuf);
  for (let i = 0; i < Math.min(gaussFloats.length, 8000); i++) {
    if (!Number.isFinite(gaussFloats[i])) {
      throw new Error('Miami 高斯视觉层包含非有限数值');
    }
  }

  const warnings: string[] = [];
  let rawObstacles: RawMiamiObstacle[] = [];
  if (!obsRes.ok) {
    warnings.push('缺少 collision_obstacles.json');
  } else {
    try {
      const parsed = (await obsRes.json()) as {
        obstacles?: RawMiamiObstacle[];
      };
      if (!Array.isArray(parsed.obstacles) || parsed.obstacles.length === 0) {
        warnings.push('collision_obstacles.json 为空或格式无效');
      } else {
        const validObs = parsed.obstacles.filter(
          (o) =>
            Number.isFinite(o.x) &&
            Number.isFinite(o.y) &&
            Number.isFinite(o.z) &&
            Number.isFinite(o.radius) &&
            o.radius > 0
        );
        if (validObs.length !== parsed.obstacles.length) {
          warnings.push('collision_obstacles.json 存在非有限或无效障碍记录');
        } else {
          rawObstacles = validObs;
        }
      }
    } catch {
      warnings.push('collision_obstacles.json 解析失败');
    }
  }

  if (!glbRes.ok) {
    warnings.push('缺少 collision_tsdf.glb');
  } else {
    const glbBuf = await glbRes.arrayBuffer();
    if (glbBuf.byteLength < 12) {
      warnings.push('collision_tsdf.glb 文件为空或截断');
    } else {
      const magic = new DataView(glbBuf).getUint32(0, true);
      if (magic !== 0x46546c67) {
        warnings.push('collision_tsdf.glb 魔数校验失败 (非合法 glTF 二进制)');
      }
    }
  }

  const miamiIntegrity: MiamiIntegrityStatus = {
    ready: warnings.length === 0,
    physicsEnabled: warnings.length === 0,
    warnings:
      warnings.length > 0
        ? [`Miami 碰撞数据缺失或损坏（${warnings.join('；')}），已禁用物理导航模式`]
        : [],
  };

  const miami: MiamiData = {
    meta,
    trajectory: trajJson.trajectory,
    dynamicFrames: dynJson.frames,
    gaussians: gaussFloats,
  };

  const minX = Math.floor(meta.bounds_m.minX);
  const maxX = Math.ceil(meta.bounds_m.maxX);
  const minY = Math.floor(meta.bounds_m.minY);
  const maxY = Math.ceil(meta.bounds_m.maxY);
  const stepM = 2;
  const cols = Math.max(10, Math.round((maxX - minX) / stepM) + 1);
  const rows = Math.max(10, Math.round((maxY - minY) / stepM) + 1);
  const validCells = new Uint8Array(cols * rows);
  const heights = new Float32Array(cols * rows);
  const bestDistSq = new Float32Array(cols * rows).fill(Infinity);

  for (const p of miami.trajectory) {
    const c0 = Math.round((p.x - minX) / stepM);
    const r0 = Math.round((p.y - minY) / stepM);
    for (let r = Math.max(0, r0 - 3); r <= Math.min(rows - 1, r0 + 3); r++) {
      for (let c = Math.max(0, c0 - 3); c <= Math.min(cols - 1, c0 + 3); c++) {
        const dx = minX + c * stepM - p.x;
        const dy = minY + r * stepM - p.y;
        const distSq = dx * dx + dy * dy;
        if (distSq <= 5.5 * 5.5) {
          const idx = r * cols + c;
          validCells[idx] = 1;
          if (distSq < bestDistSq[idx]) {
            bestDistSq[idx] = distSq;
            heights[idx] = p.z - 0.3;
          }
        }
      }
    }
  }

  const slopesDeg = computeSlopesFromHeightGrid(heights, validCells, rows, cols, stepM, stepM);

  const obstacles: ObstacleInstance[] = miamiIntegrity.physicsEnabled
    ? buildMiamiObstacleInstances(rawObstacles)
    : [];

  const splits: TasksPayload['splits'] = { dev: [], protection: [], confirm: [] };
  const routeCount = 12;
  const nTraj = miami.trajectory.length;
  for (let i = 0; i < routeCount; i++) {
    const split: 'dev' | 'protection' | 'confirm' = i < 6 ? 'dev' : i < 9 ? 'protection' : 'confirm';
    const a = Math.min(nTraj - 6, Math.floor((i / routeCount) * (nTraj - 12)));
    const start = miami.trajectory[a];
    let b = a + 1;
    while (b < nTraj - 1 && miami.trajectory[b].s_m < start.s_m + 24) b++;
    const end = miami.trajectory[b];
    const path: TaskRoute['astar_path_xy_m'] = [];
    for (let j = a; j <= b; j++) {
      path.push([miami.trajectory[j].x, miami.trajectory[j].y]);
    }
    let corridorObs = 0;
    for (const o of obstacles) {
      if (path.some(([px, py]) => Math.hypot(o.x - px, o.y - py) < o.radius + 3.2)) {
        corridorObs++;
      }
    }
    splits[split].push({
      split,
      start_idx: a,
      goal_idx: b,
      start_xyz: [start.x, start.y, start.z],
      goal_xyz: [end.x, end.y, end.z],
      goal_distance_m: Math.hypot(end.x - start.x, end.y - start.y),
      initial_yaw_rad: start.yaw,
      elev_delta_m: end.z - start.z,
      slope_ratio: Math.abs(end.z - start.z) / Math.max(1, end.s_m - start.s_m),
      start_clearance_m: 3.5,
      goal_clearance_m: 3.5,
      corridor_obstacles: corridorObs,
      obstacle_types: corridorObs > 0 ? { tsdf_static: corridorObs } : {},
      route_id: `MIA-${String(Math.round(start.t_sec)).padStart(2, '0')}s`,
      max_nav_steps: 420,
      astar_path_xy_m: path,
    });
  }

  return {
    sceneId: MIAMI_SCENE_ID,
    isSmall3dgs: false,
    miami,
    miamiIntegrity,
    cols,
    rows,
    gridSize: cols,
    minX,
    maxX,
    minY,
    maxY,
    minZ: -2,
    maxZ: 24,
    stepX: stepM,
    stepY: stepM,
    stepM,
    heights,
    slopesDeg,
    validCells,
    obstacles,
    tasks: {
      schema: 'miami-triple-v1',
      seed: 42,
      usd: '',
      goal_success_radius_m: 1.8,
      splits,
    },
    buildMeta: {
      seed: 42,
      step_m: stepM,
      source: '64724064-6472-6472-6472-764725145600',
      height_m: [-2, 24],
      slope_deg_p50_p90_p99_max: [1, 3, 6, 12],
      vertices: miami.gaussians.length / 8,
      triangles: meta.collision_triangles,
      counts: { rocks: 0, trees: 0, bushes: 0, logs: 0 },
      safe_candidates: routeCount,
      usd_sha256: '',
    },
  };
}

export interface MiamiLayerOpts {
  showVisual: boolean;
  showCollision: boolean;
  showDynamic: boolean;
}

export function miamiLayer(root: THREE.Group, data: MiamiData) {
  const group = new THREE.Group();
  root.add(group);
  let disposed = false;

  const disposableGeos: THREE.BufferGeometry[] = [];
  const disposableMats: THREE.Material[] = [];

  // 1. Gaussian Visual Layer (2DGS enhanced splats in Three.js Y-up: x, z, -y)
  const splatCount = data.gaussians.length / 8;
  const posArr = new Float32Array(splatCount * 3);
  const colArr = new Float32Array(splatCount * 3);
  const sizeArr = new Float32Array(splatCount);
  const alphaArr = new Float32Array(splatCount);
  for (let i = 0; i < splatCount; i++) {
    const o = i * 8;
    posArr[i * 3] = data.gaussians[o];
    posArr[i * 3 + 1] = data.gaussians[o + 2];
    posArr[i * 3 + 2] = -data.gaussians[o + 1];
    sizeArr[i] = data.gaussians[o + 3];
    colArr[i * 3] = data.gaussians[o + 4];
    colArr[i * 3 + 1] = data.gaussians[o + 5];
    colArr[i * 3 + 2] = data.gaussians[o + 6];
    alphaArr[i] = data.gaussians[o + 7];
  }
  const gaussGeo = new THREE.BufferGeometry();
  gaussGeo.setAttribute('position', new THREE.BufferAttribute(posArr, 3));
  gaussGeo.setAttribute('aColor', new THREE.BufferAttribute(colArr, 3));
  gaussGeo.setAttribute('aSize', new THREE.BufferAttribute(sizeArr, 1));
  gaussGeo.setAttribute('aAlpha', new THREE.BufferAttribute(alphaArr, 1));
  disposableGeos.push(gaussGeo);

  const gaussUniforms = {
    uProjScale: { value: 680.0 },
  };
  const gaussMat = new THREE.ShaderMaterial({
    uniforms: gaussUniforms,
    vertexShader: `
      attribute vec3 aColor;
      attribute float aSize;
      attribute float aAlpha;
      uniform float uProjScale;
      varying vec3 vColor;
      varying float vAlpha;
      void main() {
        vColor = aColor;
        vAlpha = aAlpha;
        vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
        gl_Position = projectionMatrix * mvPos;
        float dist = max(0.8, -mvPos.z);
        gl_PointSize = clamp(aSize * uProjScale / dist, 1.5, 36.0);
      }
    `,
    fragmentShader: `
      varying vec3 vColor;
      varying float vAlpha;
      void main() {
        vec2 c = gl_PointCoord - vec2(0.5);
        float r2 = dot(c, c) * 4.0;
        if (r2 > 1.0) discard;
        float w = exp(-3.4 * r2) * vAlpha;
        if (w < 0.04) discard;
        gl_FragColor = vec4(vColor, w);
      }
    `,
    transparent: true,
    depthWrite: true,
    depthTest: true,
  });
  disposableMats.push(gaussMat);
  const gaussianPoints = new THREE.Points(gaussGeo, gaussMat);
  gaussianPoints.frustumCulled = false;
  group.add(gaussianPoints);

  // 2. TSDF Physical Collision Layer (loaded async from collision_tsdf.glb; excludes SHARP-only gap fills)
  const collisionGroup = new THREE.Group();
  collisionGroup.visible = false;
  group.add(collisionGroup);

  new GLTFLoader().load(
    `${BASE}collision_tsdf.glb`,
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
      const glbRoot = gltf.scene;
      glbRoot.rotation.x = -Math.PI / 2;
      glbRoot.traverse((obj) => {
        if (obj instanceof THREE.Mesh) {
          if (!obj.geometry.attributes.normal) {
            obj.geometry.computeVertexNormals();
          }
          const solidMat = new THREE.MeshStandardMaterial({
            vertexColors: Boolean(obj.geometry.attributes.color),
            color: obj.geometry.attributes.color ? 0xffffff : 0x67e8f9,
            roughness: 0.88,
            metalness: 0.05,
            transparent: true,
            opacity: 0.86,
            side: THREE.DoubleSide,
          });
          const wireMat = new THREE.MeshBasicMaterial({
            color: 0x38bdf8,
            wireframe: true,
            transparent: true,
            opacity: 0.24,
          });
          disposableGeos.push(obj.geometry);
          disposableMats.push(solidMat, wireMat);
          obj.material = solidMat;
          obj.receiveShadow = true;

          const wireOverlay = new THREE.Mesh(obj.geometry, wireMat);
          wireOverlay.position.copy(obj.position);
          wireOverlay.rotation.copy(obj.rotation);
          wireOverlay.scale.copy(obj.scale);
          obj.parent?.add(wireOverlay);
        }
      });
      collisionGroup.add(glbRoot);
    },
    undefined,
    (err) => console.error('Failed to load Miami collision_tsdf.glb:', err)
  );

  // 3. Trajectory trace + reference ground grid + ego vehicle marker
  const linePts = data.trajectory.map((p) => new THREE.Vector3(p.x, p.z + 0.08, -p.y));
  const traceGeo = new THREE.BufferGeometry().setFromPoints(linePts);
  const traceMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, toneMapped: false });
  disposableGeos.push(traceGeo);
  disposableMats.push(traceMat);
  group.add(new THREE.Line(traceGeo, traceMat));

  const grid = new THREE.GridHelper(240, 48, 0x285365, 0x132636);
  grid.position.y = -0.45;
  group.add(grid);

  const egoMesh = new THREE.Mesh(
    new THREE.ConeGeometry(0.95, 3.2, 4).rotateZ(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ color: 0xffb454, toneMapped: false })
  );
  disposableGeos.push(egoMesh.geometry);
  disposableMats.push(egoMesh.material);
  group.add(egoMesh);

  // 4. Dynamic Traffic Actors Group (Vehicles, Pedestrians, Cyclists separated from static scene)
  const dynamicGroup = new THREE.Group();
  group.add(dynamicGroup);
  const boxUnitGeo = new THREE.BoxGeometry(1, 1, 1);
  const edgeUnitGeo = new THREE.EdgesGeometry(boxUnitGeo);
  disposableGeos.push(boxUnitGeo, edgeUnitGeo);
  const matVehicle = new THREE.MeshBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.36 });
  const matPed = new THREE.MeshBasicMaterial({ color: 0xf43f5e, transparent: true, opacity: 0.48 });
  const matCycle = new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.44 });
  const lineVehicle = new THREE.LineBasicMaterial({ color: 0xfbbf24 });
  const linePed = new THREE.LineBasicMaterial({ color: 0xfb7185 });
  const lineCycle = new THREE.LineBasicMaterial({ color: 0x67e8f9 });
  disposableMats.push(matVehicle, matPed, matCycle, lineVehicle, linePed, lineCycle);

  const actorPool: Array<{ box: THREE.Mesh; wire: THREE.LineSegments }> = [];
  const ensurePool = (count: number) => {
    while (actorPool.length < count) {
      const box = new THREE.Mesh(boxUnitGeo, matVehicle);
      const wire = new THREE.LineSegments(edgeUnitGeo, lineVehicle);
      dynamicGroup.add(box, wire);
      actorPool.push({ box, wire });
    }
  };

  let lastFrameIdx = -1;

  return {
    update(timeSec: number, opts: MiamiLayerOpts, viewportHeightPx = 720) {
      const p = sampleMiamiPose(data.trajectory, timeSec);
      egoMesh.position.set(p.x, p.z + 0.85, -p.y);
      egoMesh.rotation.y = p.yaw;

      gaussUniforms.uProjScale.value = Math.max(400, viewportHeightPx * 1.12);
      gaussianPoints.visible = opts.showVisual;
      collisionGroup.visible = opts.showCollision;
      dynamicGroup.visible = opts.showDynamic;

      if (opts.showDynamic && data.dynamicFrames.length > 0) {
        let lo = 0;
        let hi = data.dynamicFrames.length - 1;
        while (lo + 1 < hi) {
          const mid = (lo + hi) >> 1;
          if (data.dynamicFrames[mid].t_sec <= p.t_sec) lo = mid;
          else hi = mid;
        }
        const fIdx =
          Math.abs(data.dynamicFrames[lo].t_sec - p.t_sec) <=
          Math.abs(data.dynamicFrames[hi].t_sec - p.t_sec)
            ? lo
            : hi;
        if (fIdx !== lastFrameIdx) {
          lastFrameIdx = fIdx;
          const actors = data.dynamicFrames[fIdx].actors;
          ensurePool(actors.length);
          for (let i = 0; i < actorPool.length; i++) {
            const slot = actorPool[i];
            if (i >= actors.length) {
              slot.box.visible = false;
              slot.wire.visible = false;
              continue;
            }
            const a = actors[i];
            const isPed = a.cls === 'PEDESTRIAN' || a.cls === 'ANIMAL';
            const isCycle = a.cls === 'BICYCLIST' || a.cls === 'MOTORCYCLIST' || a.cls === 'MOPED';
            slot.box.material = isPed ? matPed : isCycle ? matCycle : matVehicle;
            slot.wire.material = isPed ? linePed : isCycle ? lineCycle : lineVehicle;
            slot.box.visible = true;
            slot.wire.visible = true;
            slot.box.position.set(a.x, a.z, -a.y);
            slot.wire.position.set(a.x, a.z, -a.y);
            slot.box.rotation.set(0, a.yaw, 0);
            slot.wire.rotation.set(0, a.yaw, 0);
            slot.box.scale.set(a.l, a.h, a.w);
            slot.wire.scale.set(a.l, a.h, a.w);
          }
        }
      }
      return p;
    },
    dispose() {
      disposed = true;
      group.removeFromParent();
      for (const g of disposableGeos) g.dispose();
      for (const m of disposableMats) m.dispose();
    },
  };
}
