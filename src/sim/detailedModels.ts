import * as THREE from 'three';
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import type { RobotId } from './types';

export interface AnimatedRobotRig {
  group: THREE.Group;
  lidarMountLocal: [number, number, number];
  updateGait: (speedMps: number, steerRad: number, timeSec: number) => void;
}

function hash3(x: number, y: number, z: number, seed: number): number {
  const s = Math.sin(x * 12.9898 + y * 78.233 + z * 37.719 + seed * 1.37) * 43758.5453;
  return s - Math.floor(s);
}

function setVertexColors(
  geo: THREE.BufferGeometry,
  colorFn: (x: number, y: number, z: number) => [number, number, number]
): void {
  const pos = geo.attributes.position;
  const colors = new Float32Array(pos.count * 3);
  for (let i = 0; i < pos.count; i++) {
    const [r, g, b] = colorFn(pos.getX(i), pos.getY(i), pos.getZ(i));
    colors[i * 3] = r;
    colors[i * 3 + 1] = g;
    colors[i * 3 + 2] = b;
  }
  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
}

function prepareMergedPart(geo: THREE.BufferGeometry): THREE.BufferGeometry {
  const g = geo.index ? geo.toNonIndexed() : geo.clone();
  g.deleteAttribute('uv');
  if (!g.attributes.normal) g.computeVertexNormals();
  return g;
}

/**
 * High-detail faceted organic boulder matching convert_and_build_terrain.py (model("rocks")).
 */
export function createOrganicRockGeometry(seed = 17): THREE.BufferGeometry {
  const base = new THREE.IcosahedronGeometry(1, 2);
  const pos = base.attributes.position;
  for (let i = 0; i < pos.count; i++) {
    let vx = pos.getX(i);
    let vy = pos.getY(i);
    let vz = pos.getZ(i);
    const n = hash3(Math.round(vx * 100), Math.round(vy * 100), Math.round(vz * 100), seed);
    const disp = 0.86 + n * 0.24;
    vx *= disp;
    vy *= disp;
    vz *= disp;
    // Flat-bottom rock profile in Y-up coordinates
    vy = Math.max(-0.62, vy) + 0.36;
    vx += 0.12 * vy;
    pos.setXYZ(i, vx * 0.88, vy * 0.72, vz * 0.76);
  }
  base.computeVertexNormals();
  setVertexColors(base, (x, y, z) => {
    const tone = 0.42 + hash3(Math.round(x * 20), Math.round(y * 20), Math.round(z * 20), seed + 5) * 0.22;
    return [tone * 1.02, tone * 0.99, tone * 0.95];
  });
  return base;
}

/**
 * Multi-frond golden-angle phyllotaxis pine tree matching convert_and_build_terrain.py & close.png.
 */
export function createWhorledPineGeometries(): {
  trunkGeo: THREE.BufferGeometry;
  foliageGeo: THREE.BufferGeometry;
} {
  const height = 7.6;
  const trunkGeo = new THREE.CylinderGeometry(0.11, 0.25, height * 0.92, 10, 1);
  trunkGeo.translate(0, height * 0.44, 0);
  setVertexColors(trunkGeo, (_x, y) => {
    const shade = 0.78 + 0.22 * Math.sin(y * 2.4);
    return [0.36 * shade, 0.19 * shade, 0.09 * shade];
  });

  const fronds: THREE.BufferGeometry[] = [];
  const totalFronds = 56;
  for (let i = 0; i < totalFronds; i++) {
    const u = i / (totalFronds - 1);
    const length = 0.2 + 1.38 * Math.pow(1 - u, 0.72);
    const frond = prepareMergedPart(new THREE.IcosahedronGeometry(0.5, 1));
    const pos = frond.attributes.position;
    for (let k = 0; k < pos.count; k++) {
      let lx = pos.getX(k) * length * 0.9;
      let ly = pos.getY(k) * (0.3 + 0.18 * (1 - u));
      let lz = pos.getZ(k) * length * 0.44;
      const jitter = 0.9 + 0.2 * hash3(i, k, 1, 41);
      lx *= jitter;
      ly *= jitter;
      lz *= jitter;
      // Drooping bough tip
      ly -= 0.28 * lx;
      lx += length * 0.56;
      pos.setXYZ(k, lx, ly, lz);
    }
    frond.rotateY(2.39996 * i);
    frond.translate(0, height * (0.24 + 0.74 * u), 0);
    frond.computeVertexNormals();

    const tone = 0.72 + 0.48 * hash3(i, 3, 7, 19);
    setVertexColors(frond, () => [
      Math.min(1, 0.09 * tone),
      Math.min(1, 0.28 * tone),
      Math.min(1, 0.11 * tone),
    ]);
    fronds.push(frond);
  }

  const foliageGeo = mergeGeometries(fronds, false);
  for (const f of fronds) f.dispose();
  return { trunkGeo, foliageGeo };
}

/**
 * 14-clump organic forest bush matching convert_and_build_terrain.py.
 */
export function createLeafyBushGeometry(): THREE.BufferGeometry {
  const clumps: THREE.BufferGeometry[] = [];
  for (let i = 0; i < 14; i++) {
    const clump = prepareMergedPart(new THREE.IcosahedronGeometry(0.42, 1));
    const scaleX = 0.7 + 0.35 * hash3(i, 1, 2, 11);
    const scaleY = 0.65 + 0.3 * hash3(i, 3, 4, 11);
    clump.scale(scaleX, scaleY, 0.78);
    clump.translate(0.18 + 0.28 * hash3(i, 5, 6, 11), 0.25 + 0.3 * hash3(i, 7, 8, 11), 0);
    clump.rotateY(2.39996 * i);
    clump.computeVertexNormals();
    const tone = 0.75 + 0.4 * hash3(i, 9, 1, 23);
    setVertexColors(clump, () => [
      Math.min(1, 0.22 * tone),
      Math.min(1, 0.38 * tone),
      Math.min(1, 0.11 * tone),
    ]);
    clumps.push(clump);
  }
  const merged = mergeGeometries(clumps, false);
  for (const c of clumps) c.dispose();
  return merged;
}

/**
 * Tapered fallen cedar log matching convert_and_build_terrain.py (trunk(0.245, 3.8)).
 */
export function createFallenLogGeometry(): THREE.BufferGeometry {
  const geo = new THREE.CylinderGeometry(0.14, 0.27, 3.8, 14, 1);
  geo.rotateZ(Math.PI / 2);
  geo.translate(0, 0.18, 0);
  setVertexColors(geo, (x) => {
    const bark = 0.82 + 0.18 * Math.cos(x * 5.0);
    return [0.44 * bark, 0.24 * bark, 0.12 * bark];
  });
  return geo;
}

// ---------- Shared Asset Caches ----------

const objLoader = new OBJLoader();
const stlLoader = new STLLoader();

const go2GeometryCache = new Map<string, Promise<THREE.BufferGeometry>>();
const g1GeometryCache = new Map<string, Promise<THREE.BufferGeometry>>();
let mid360TemplatePromise: Promise<THREE.Group> | null = null;

function loadLivoxMid360Template(): Promise<THREE.Group> {
  if (!mid360TemplatePromise) {
    mid360TemplatePromise = objLoader.loadAsync('/assets/models/lidar/livox_mid360.obj');
  }
  return mid360TemplatePromise;
}

/**
 * Loads the real Livox Mid-360 CAD mesh (65x65x60mm) converted to Y-up meters,
 * complete with CNC housing, smoked polycarbonate optical dome, emitter ring & spinning rotor.
 */
export async function createLivoxMid360Head(): Promise<{
  group: THREE.Group;
  updateSpin: (timeSec: number) => void;
}> {
  const template = await loadLivoxMid360Template();
  const root = new THREE.Group();

  const matPlate = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.48,
    metalness: 0.65,
  });
  const matBody = new THREE.MeshStandardMaterial({
    color: 0x8a95a5,
    roughness: 0.32,
    metalness: 0.78,
  });
  const matDome = new THREE.MeshStandardMaterial({
    color: 0x07131f,
    emissive: 0x0ea5e9,
    emissiveIntensity: 0.35,
    roughness: 0.08,
    metalness: 0.88,
    transparent: true,
    opacity: 0.92,
  });
  const matLaserRing = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.75,
  });

  // Machined aluminum mount base plate
  const plate = new THREE.Mesh(new THREE.BoxGeometry(0.072, 0.008, 0.072), matPlate);
  plate.position.set(0, -0.004, 0);
  root.add(plate);

  // Convert Z-up OBJ (-0.03..+0.03 Z) to Y-up (0..0.060 Y)
  const cadWrap = new THREE.Group();
  cadWrap.rotation.x = -Math.PI / 2;
  cadWrap.position.set(0, 0.03, 0);

  const cloned = template.clone(true);
  cloned.traverse((obj) => {
    if (obj instanceof THREE.Mesh && obj.geometry) {
      obj.geometry = obj.geometry.clone();
      obj.geometry.computeVertexNormals();
      const nameLower = `${obj.name} ${Array.isArray(obj.material) ? '' : obj.material?.name || ''}`.toLowerCase();
      obj.material = nameLower.includes('dome') ? matDome : matBody;
      obj.castShadow = true;
      obj.receiveShadow = true;
    }
  });
  cadWrap.add(cloned);
  root.add(cadWrap);

  // Optical scan plane ring + spinning internal laser emitter rotor
  const scanRing = new THREE.Mesh(new THREE.TorusGeometry(0.029, 0.0022, 8, 28), matLaserRing);
  scanRing.rotation.x = Math.PI / 2;
  scanRing.position.set(0, 0.044, 0);
  root.add(scanRing);

  const rotorGroup = new THREE.Group();
  rotorGroup.position.set(0, 0.042, 0);
  const rotorBar = new THREE.Mesh(
    new THREE.BoxGeometry(0.044, 0.007, 0.011),
    new THREE.MeshBasicMaterial({ color: 0x22d3ee })
  );
  rotorGroup.add(rotorBar);
  root.add(rotorGroup);

  enableShadows(root);

  return {
    group: root,
    updateSpin: (timeSec: number) => {
      rotorGroup.rotation.y = timeSec * 12;
    },
  };
}

function loadGo2Obj(fileName: string): Promise<THREE.BufferGeometry> {
  let cached = go2GeometryCache.get(fileName);
  if (!cached) {
    cached = objLoader.loadAsync(`/assets/models/go2/${fileName}`).then((grp) => {
      let found: THREE.BufferGeometry | null = null;
      grp.traverse((child) => {
        if (!found && child instanceof THREE.Mesh && child.geometry) {
          const g = child.geometry.clone();
          g.computeVertexNormals();
          found = g;
        }
      });
      if (!found) {
        throw new Error(`No mesh found in Go2 OBJ: ${fileName}`);
      }
      return found;
    });
    go2GeometryCache.set(fileName, cached);
  }
  return cached;
}

function loadG1Stl(fileName: string): Promise<THREE.BufferGeometry> {
  let cached = g1GeometryCache.get(fileName);
  if (!cached) {
    cached = stlLoader.loadAsync(`/assets/models/g1/${fileName}`).then((geo) => {
      geo.computeVertexNormals();
      return geo;
    });
    g1GeometryCache.set(fileName, cached);
  }
  return cached;
}

function enableShadows(root: THREE.Object3D): void {
  root.traverse((obj) => {
    if (obj instanceof THREE.Mesh) {
      obj.castShadow = true;
      obj.receiveShadow = true;
    }
  });
}

/**
 * Loads the official 16-mesh Unitree Go2 MJCF CAD model (from go2.tar -> go2.xml).
 * Supports 'go2' (pearl white + 3D LiDAR puck) and 'go1_sss' (titanium slate + front SSS sensor array).
 */
export async function loadUnitreeQuadruped(variant: 'go2' | 'go1_sss'): Promise<AnimatedRobotRig> {
  const fileNames = [
    'base_0.obj',
    'base_1.obj',
    'base_2.obj',
    'base_3.obj',
    'base_4.obj',
    'hip_0.obj',
    'hip_1.obj',
    'thigh_0.obj',
    'thigh_1.obj',
    'thigh_mirror_0.obj',
    'thigh_mirror_1.obj',
    'calf_0.obj',
    'calf_1.obj',
    'calf_mirror_0.obj',
    'calf_mirror_1.obj',
    'foot.obj',
  ];

  const geos = await Promise.all(fileNames.map((f) => loadGo2Obj(f)));
  const geoMap = Object.fromEntries(fileNames.map((f, i) => [f, geos[i]])) as Record<
    string,
    THREE.BufferGeometry
  >;

  const matBlack = new THREE.MeshStandardMaterial({
    color: 0x161a22,
    roughness: 0.52,
    metalness: 0.28,
  });
  const matShell = new THREE.MeshStandardMaterial({
    color: variant === 'go2' ? 0xf3f6fa : 0x64748b,
    roughness: 0.3,
    metalness: variant === 'go2' ? 0.12 : 0.45,
  });
  const matGray = new THREE.MeshStandardMaterial({
    color: variant === 'go2' ? 0x9aa6b8 : 0x475569,
    roughness: 0.4,
    metalness: 0.42,
  });
  const matMetal = new THREE.MeshStandardMaterial({
    color: variant === 'go2' ? 0xdbe3ec : 0x94a3b8,
    roughness: 0.28,
    metalness: 0.72,
  });

  const root = new THREE.Group();
  // Convert MJCF Z-up (+X fwd, +Y left, +Z up) to Three.js Y-up (+X fwd, +Y up, -Z left)
  const mjcf = new THREE.Group();
  mjcf.rotation.x = -Math.PI / 2;
  root.add(mjcf);

  const baseBody = new THREE.Group();
  // Standing height at thigh=0.9, calf=-1.8
  baseBody.position.set(0, 0, 0.288);
  mjcf.add(baseBody);

  baseBody.add(
    new THREE.Mesh(geoMap['base_0.obj'], matBlack),
    new THREE.Mesh(geoMap['base_1.obj'], matBlack),
    new THREE.Mesh(geoMap['base_2.obj'], matBlack),
    new THREE.Mesh(geoMap['base_3.obj'], matShell),
    new THREE.Mesh(geoMap['base_4.obj'], matGray)
  );

  // Add distinct sensor payload matching robot profile
  const lensMat = new THREE.MeshStandardMaterial({
    color: 0x0ea5e9,
    emissive: 0x0284c7,
    emissiveIntensity: 0.65,
    roughness: 0.15,
    metalness: 0.8,
  });

  if (variant === 'go1_sss') {
    // Go1 SSS: stereo + monocular RGB + ultrasonic nose array
    const sssBar = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.16, 0.042), matBlack);
    sssBar.position.set(0.31, 0, -0.008);
    const camCenter = new THREE.Mesh(new THREE.SphereGeometry(0.016, 12, 12), lensMat);
    camCenter.position.set(0.33, 0, -0.008);
    const camLeft = new THREE.Mesh(new THREE.SphereGeometry(0.012, 10, 10), lensMat);
    camLeft.position.set(0.328, 0.048, -0.008);
    const camRight = new THREE.Mesh(new THREE.SphereGeometry(0.012, 10, 10), lensMat);
    camRight.position.set(0.328, -0.048, -0.008);
    baseBody.add(sssBar, camCenter, camLeft, camRight);
  }

  // Mount real Livox Mid-360 CAD LiDAR head upright in Y-up robot frame
  const lidarHead = await createLivoxMid360Head();
  const lidarAnchor = new THREE.Group();
  const lidarX = variant === 'go2' ? 0.21 : 0.12;
  const lidarBaseOffsetY = variant === 'go2' ? 0.095 : 0.092;
  lidarAnchor.position.set(lidarX, 0.288 + lidarBaseOffsetY, 0);
  lidarAnchor.rotation.z = variant === 'go2' ? -0.14 : -0.08;
  lidarAnchor.add(lidarHead.group);
  root.add(lidarAnchor);

  interface LegJoints {
    thigh: THREE.Group;
    calf: THREE.Group;
    phaseOffset: number;
  }
  const legs: LegJoints[] = [];

  const legSpecs = [
    { name: 'FL', x: 0.1934, y: 0.0465, thighY: 0.0955, mirror: false, hipRot: [0, 0, 0], phase: 0 },
    {
      name: 'FR',
      x: 0.1934,
      y: -0.0465,
      thighY: -0.0955,
      mirror: true,
      hipRot: [Math.PI, 0, 0],
      phase: Math.PI,
    },
    {
      name: 'RL',
      x: -0.1934,
      y: 0.0465,
      thighY: 0.0955,
      mirror: false,
      hipRot: [0, Math.PI, 0],
      phase: Math.PI,
    },
    {
      name: 'RR',
      x: -0.1934,
      y: -0.0465,
      thighY: -0.0955,
      mirror: true,
      hipRot: [0, 0, Math.PI],
      phase: 0,
    },
  ];

  for (const spec of legSpecs) {
    const hip = new THREE.Group();
    hip.position.set(spec.x, spec.y, 0);
    baseBody.add(hip);

    const hipMeshGrp = new THREE.Group();
    hipMeshGrp.rotation.set(spec.hipRot[0], spec.hipRot[1], spec.hipRot[2]);
    hipMeshGrp.add(
      new THREE.Mesh(geoMap['hip_0.obj'], matMetal),
      new THREE.Mesh(geoMap['hip_1.obj'], matGray)
    );
    hip.add(hipMeshGrp);

    const thigh = new THREE.Group();
    thigh.position.set(0, spec.thighY, 0);
    thigh.rotation.y = 0.9;
    hip.add(thigh);

    thigh.add(
      new THREE.Mesh(geoMap[spec.mirror ? 'thigh_mirror_0.obj' : 'thigh_0.obj'], matMetal),
      new THREE.Mesh(geoMap[spec.mirror ? 'thigh_mirror_1.obj' : 'thigh_1.obj'], matGray)
    );

    const calf = new THREE.Group();
    calf.position.set(0, 0, -0.213);
    calf.rotation.y = -1.8;
    thigh.add(calf);

    const foot = new THREE.Mesh(geoMap['foot.obj'], matBlack);
    foot.position.set(0, 0, -0.213);
    calf.add(
      new THREE.Mesh(geoMap[spec.mirror ? 'calf_mirror_0.obj' : 'calf_0.obj'], matGray),
      new THREE.Mesh(geoMap[spec.mirror ? 'calf_mirror_1.obj' : 'calf_1.obj'], matBlack),
      foot
    );

    legs.push({ thigh, calf, phaseOffset: spec.phase });
  }

  enableShadows(root);

  return {
    group: root,
    lidarMountLocal: [lidarX, 0.288 + lidarBaseOffsetY + 0.042, 0],
    updateGait: (speedMps, _steerRad, timeSec) => {
      const moving = speedMps > 0.05;
      const freq = 9.0 + speedMps * 2.5;
      const amp = moving ? Math.min(0.28, 0.14 + speedMps * 0.08) : 0;
      baseBody.position.z = 0.288 + (moving ? Math.abs(Math.sin(timeSec * freq)) * 0.014 : 0);
      lidarAnchor.position.y = baseBody.position.z + lidarBaseOffsetY;
      lidarHead.updateSpin(timeSec);
      for (const leg of legs) {
        const s = Math.sin(timeSec * freq + leg.phaseOffset);
        leg.thigh.rotation.y = 0.9 + amp * s;
        leg.calf.rotation.y = -1.8 - amp * 1.15 * Math.max(0, s);
      }
    },
  };
}

/**
 * Loads the official Unitree G1 23-DoF STL CAD model assembled with exact URDF joint origins.
 */
export async function loadUnitreeG1(): Promise<AnimatedRobotRig> {
  const stlNames = [
    'pelvis.STL',
    'pelvis_contour_link.STL',
    'torso_link_23dof_rev_1_0.STL',
    'head_link.STL',
    'logo_link.STL',
    'left_hip_pitch_link.STL',
    'left_hip_roll_link.STL',
    'left_hip_yaw_link.STL',
    'left_knee_link.STL',
    'left_ankle_roll_link.STL',
    'right_hip_pitch_link.STL',
    'right_hip_roll_link.STL',
    'right_hip_yaw_link.STL',
    'right_knee_link.STL',
    'right_ankle_roll_link.STL',
    'left_shoulder_pitch_link.STL',
    'left_shoulder_roll_link.STL',
    'left_shoulder_yaw_link.STL',
    'left_elbow_link.STL',
    'left_wrist_roll_rubber_hand.STL',
    'right_shoulder_pitch_link.STL',
    'right_shoulder_roll_link.STL',
    'right_shoulder_yaw_link.STL',
    'right_elbow_link.STL',
    'right_wrist_roll_rubber_hand.STL',
  ];

  const loaded = await Promise.all(
    stlNames.map((f) => loadG1Stl(f).catch(() => null))
  );
  const map: Record<string, THREE.BufferGeometry | null> = Object.fromEntries(
    stlNames.map((f, i) => [f, loaded[i]])
  );

  const matWhite = new THREE.MeshStandardMaterial({
    color: 0xd8dee9,
    roughness: 0.34,
    metalness: 0.25,
  });
  const matDark = new THREE.MeshStandardMaterial({
    color: 0x1e2530,
    roughness: 0.5,
    metalness: 0.38,
  });
  const matVisor = new THREE.MeshStandardMaterial({
    color: 0x0ea5e9,
    emissive: 0x0369a1,
    emissiveIntensity: 0.45,
    roughness: 0.15,
    metalness: 0.85,
  });

  const addMesh = (parent: THREE.Object3D, file: string, mat: THREE.Material, offset?: [number, number, number]) => {
    const geo = map[file];
    if (!geo) return;
    const m = new THREE.Mesh(geo, mat);
    if (offset) m.position.set(offset[0], offset[1], offset[2]);
    parent.add(m);
  };

  const root = new THREE.Group();
  const urdf = new THREE.Group();
  urdf.rotation.x = -Math.PI / 2;
  root.add(urdf);

  const pelvis = new THREE.Group();
  pelvis.position.set(0, 0, 0.785);
  urdf.add(pelvis);

  addMesh(pelvis, 'pelvis.STL', matDark);
  addMesh(pelvis, 'pelvis_contour_link.STL', matWhite);

  // Torso + Head + Logo (exact g1_23dof_rev_1_0.urdf offsets)
  const torso = new THREE.Group();
  torso.position.set(-0.0039635, 0, 0.044);
  pelvis.add(torso);
  addMesh(torso, 'torso_link_23dof_rev_1_0.STL', matWhite, [0.0039635, 0, -0.044]);

  const head = new THREE.Group();
  head.position.set(0.0039635, 0, -0.044);
  torso.add(head);
  addMesh(head, 'head_link.STL', matDark);
  addMesh(torso, 'logo_link.STL', matVisor, [0.0039635, 0, -0.044]);

  // Helper to build Left/Right Legs
  const buildLeg = (side: 'left' | 'right') => {
    const s = side === 'left' ? 1 : -1;
    const hipPitch = new THREE.Group();
    hipPitch.position.set(0, s * 0.064452, -0.1027);
    pelvis.add(hipPitch);
    addMesh(hipPitch, `${side}_hip_pitch_link.STL`, matDark);

    const hipRoll = new THREE.Group();
    hipRoll.position.set(0, s * 0.052, -0.030465);
    hipRoll.rotation.y = -0.1749;
    hipPitch.add(hipRoll);
    addMesh(hipRoll, `${side}_hip_roll_link.STL`, matWhite);

    const hipYaw = new THREE.Group();
    hipYaw.position.set(0.025001, 0, -0.12412);
    hipRoll.add(hipYaw);
    addMesh(hipYaw, `${side}_hip_yaw_link.STL`, matWhite);

    const knee = new THREE.Group();
    knee.position.set(-0.078273, s * 0.0021489, -0.17734);
    knee.rotation.y = 0.1749;
    hipYaw.add(knee);
    addMesh(knee, `${side}_knee_link.STL`, matWhite);

    const anklePitch = new THREE.Group();
    anklePitch.position.set(0, s * -0.0000944, -0.30001);
    knee.add(anklePitch);

    const ankleRoll = new THREE.Group();
    ankleRoll.position.set(0, 0, -0.017558);
    anklePitch.add(ankleRoll);
    addMesh(ankleRoll, `${side}_ankle_roll_link.STL`, matDark);

    return { hipPitch, knee, anklePitch };
  };

  const leftLeg = buildLeg('left');
  const rightLeg = buildLeg('right');

  // Helper to build Left/Right Arms
  const buildArm = (side: 'left' | 'right') => {
    const s = side === 'left' ? 1 : -1;
    const shPitch = new THREE.Group();
    shPitch.position.set(0.0039563, s * 0.10022, 0.24778);
    shPitch.rotation.x = s * 0.27931;
    torso.add(shPitch);
    addMesh(shPitch, `${side}_shoulder_pitch_link.STL`, matWhite);

    const shRoll = new THREE.Group();
    shRoll.position.set(0, s * 0.038, -0.013831);
    shRoll.rotation.x = -s * 0.27925;
    shPitch.add(shRoll);
    addMesh(shRoll, `${side}_shoulder_roll_link.STL`, matWhite);

    const shYaw = new THREE.Group();
    shYaw.position.set(0, s * 0.00624, -0.1032);
    shRoll.add(shYaw);
    addMesh(shYaw, `${side}_shoulder_yaw_link.STL`, matWhite);

    const elbow = new THREE.Group();
    elbow.position.set(0.015783, 0, -0.080518);
    elbow.rotation.y = -0.35;
    shYaw.add(elbow);
    addMesh(elbow, `${side}_elbow_link.STL`, matWhite);

    const hand = new THREE.Group();
    hand.position.set(0.1, s * 0.0018879, -0.01);
    elbow.add(hand);
    addMesh(hand, `${side}_wrist_roll_rubber_hand.STL`, matDark);

    return { shPitch, elbow };
  };

  const leftArm = buildArm('left');
  const rightArm = buildArm('right');

  const lidarHead = await createLivoxMid360Head();
  const lidarAnchor = new THREE.Group();
  lidarAnchor.position.set(0.055, 1.258, 0);
  lidarAnchor.rotation.z = -0.1;
  lidarAnchor.add(lidarHead.group);
  root.add(lidarAnchor);

  enableShadows(root);

  return {
    group: root,
    lidarMountLocal: [0.055, 1.3, 0],
    updateGait: (speedMps, _steerRad, timeSec) => {
      const moving = speedMps > 0.05;
      const freq = 5.5 + speedMps * 3.0;
      const swing = moving ? Math.min(0.45, 0.18 + speedMps * 0.25) : 0;
      const s = Math.sin(timeSec * freq);
      pelvis.position.z = 0.785 + (moving ? Math.abs(Math.cos(timeSec * freq)) * 0.018 : 0);
      lidarAnchor.position.y = 1.258 + (pelvis.position.z - 0.785);
      lidarHead.updateSpin(timeSec);

      leftLeg.hipPitch.rotation.y = -0.12 + swing * s;
      leftLeg.knee.rotation.y = 0.34 + Math.max(0, -s) * swing * 1.1;
      leftLeg.anklePitch.rotation.y = -0.18 - swing * 0.3 * s;

      rightLeg.hipPitch.rotation.y = -0.12 - swing * s;
      rightLeg.knee.rotation.y = 0.34 + Math.max(0, s) * swing * 1.1;
      rightLeg.anklePitch.rotation.y = -0.18 + swing * 0.3 * s;

      leftArm.shPitch.rotation.y = -swing * 0.7 * s;
      rightArm.shPitch.rotation.y = swing * 0.7 * s;
    },
  };
}

/**
 * Multi-part detailed Hunter SE Ackermann unmanned ground vehicle (with steering knuckles,
 * treaded tires, wishbone struts, sensor mast, real Livox Mid-360 LiDAR head, stereo bar & GNSS).
 */
export async function createDetailedHunterRover(): Promise<AnimatedRobotRig> {
  const root = new THREE.Group();

  const matHull = new THREE.MeshStandardMaterial({
    color: 0xeab308,
    roughness: 0.36,
    metalness: 0.35,
  });
  const matFrame = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.5,
    metalness: 0.65,
  });
  const matTire = new THREE.MeshStandardMaterial({
    color: 0x111827,
    roughness: 0.85,
    metalness: 0.1,
  });
  const matRim = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    roughness: 0.3,
    metalness: 0.8,
  });
  const matOptic = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: 0x0284c7,
    emissiveIntensity: 0.75,
    roughness: 0.15,
    metalness: 0.85,
  });

  // Main chassis tub + beveled upper deck
  const lowerTub = new THREE.Mesh(new THREE.BoxGeometry(0.96, 0.14, 0.56), matFrame);
  lowerTub.position.set(0, 0.22, 0);
  const upperHull = new THREE.Mesh(new THREE.BoxGeometry(1.04, 0.13, 0.62), matHull);
  upperHull.position.set(0, 0.34, 0);
  const topPlate = new THREE.Mesh(new THREE.BoxGeometry(0.86, 0.04, 0.48), matFrame);
  topPlate.position.set(-0.04, 0.42, 0);
  root.add(lowerTub, upperHull, topPlate);

  // Front bumper & stereo depth bar
  const bumper = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.08, 0.66), matFrame);
  bumper.position.set(0.54, 0.24, 0);
  const stereoBar = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.045, 0.24), matFrame);
  stereoBar.position.set(0.53, 0.36, 0);
  const lensL = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.02, 12), matOptic);
  lensL.rotation.z = Math.PI / 2;
  lensL.position.set(0.55, 0.36, 0.07);
  const lensR = lensL.clone();
  lensR.position.z = -0.07;
  root.add(bumper, stereoBar, lensL, lensR);

  // Sensor mast + real Livox Mid-360 CAD LiDAR head + dual GNSS domes
  const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.038, 0.36, 12), matFrame);
  mast.position.set(0.16, 0.6, 0);
  const lidarBase = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.068, 0.04, 18), matFrame);
  lidarBase.position.set(0.16, 0.78, 0);
  const lidarHead = await createLivoxMid360Head();
  lidarHead.group.scale.setScalar(1.35);
  lidarHead.group.position.set(0.16, 0.805, 0);
  root.add(mast, lidarBase, lidarHead.group);

  for (const side of [-1, 1]) {
    const gnssPole = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.2, 8), matRim);
    gnssPole.position.set(-0.34, 0.54, side * 0.2);
    const gnssMushroom = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.055, 0.035, 14), matHull);
    gnssMushroom.position.set(-0.34, 0.65, side * 0.2);
    root.add(gnssPole, gnssMushroom);
  }

  // Red E-stop button on rear deck
  const eStop = new THREE.Mesh(
    new THREE.CylinderGeometry(0.028, 0.03, 0.035, 14),
    new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.35 })
  );
  eStop.position.set(-0.36, 0.45, 0);
  root.add(eStop);

  // 4 treaded wheels with steering knuckles
  const wheelSpinners: THREE.Group[] = [];
  const frontSteerPivots: THREE.Group[] = [];

  const wheelCoords: Array<[number, number, boolean]> = [
    [0.36, 0.38, true],
    [0.36, -0.38, true],
    [-0.36, 0.38, false],
    [-0.36, -0.38, false],
  ];

  for (const [wx, wz, isFront] of wheelCoords) {
    const strut = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.05, 0.22), matFrame);
    strut.position.set(wx, 0.21, wz * 0.62);
    root.add(strut);

    const steerPivot = new THREE.Group();
    steerPivot.position.set(wx, 0.19, wz);
    root.add(steerPivot);
    if (isFront) frontSteerPivots.push(steerPivot);

    const spinGroup = new THREE.Group();
    steerPivot.add(spinGroup);
    wheelSpinners.push(spinGroup);

    const tire = new THREE.Mesh(new THREE.CylinderGeometry(0.19, 0.19, 0.13, 24), matTire);
    tire.rotation.x = Math.PI / 2;
    const rim = new THREE.Mesh(new THREE.CylinderGeometry(0.105, 0.105, 0.138, 14), matRim);
    rim.rotation.x = Math.PI / 2;
    spinGroup.add(tire, rim);

    // 8 tire tread lugs for visible rotation
    for (let t = 0; t < 8; t++) {
      const ang = (t / 8) * Math.PI * 2;
      const lug = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.022, 0.132), matTire);
      lug.position.set(Math.cos(ang) * 0.188, Math.sin(ang) * 0.188, 0);
      lug.rotation.z = ang;
      spinGroup.add(lug);
    }
  }

  enableShadows(root);

  let wheelAngle = 0;
  return {
    group: root,
    lidarMountLocal: [0.16, 0.86, 0],
    updateGait: (speedMps, steerRad, timeSec) => {
      wheelAngle -= speedMps * 0.12;
      for (const w of wheelSpinners) {
        w.rotation.z = wheelAngle;
      }
      const clampedSteer = Math.max(-0.55, Math.min(0.55, steerRad));
      for (const p of frontSteerPivots) {
        p.rotation.y = clampedSteer;
      }
      lidarHead.updateSpin(timeSec);
    },
  };
}

export async function loadDetailedRobotRig(robotId: RobotId): Promise<AnimatedRobotRig> {
  if (robotId === 'go2' || robotId === 'go1_sss') {
    return loadUnitreeQuadruped(robotId);
  }
  if (robotId === 'g1') {
    return loadUnitreeG1();
  }
  return createDetailedHunterRover();
}
