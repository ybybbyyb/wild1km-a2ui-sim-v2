import {densePreview} from '../../sim/herculesV5';
import {LocalLayers} from './LocalLayers';
import {HighlandsGoal} from './HighlandsGoal';
import {driveLayer} from '../../sim/drive';
import {herculesLayer} from '../../sim/hercules';
import {HERCULES_HARDWARE_OUTPUT_ENABLED} from '../../sim/herculesLiveStream';
import {miamiLayer} from '../../sim/miami';
import {stationX,stationY} from '../../sim/station';
import { highlandsLayer } from '../../sim/highlands';
import { useEffect, useMemo, useRef, useState } from 'react';
import { createComponentImplementation } from '@a2ui/react';
import { CommonSchemas } from '@a2ui/web_core/v1_0';
import { z } from 'zod';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { Eye, Compass, Mountain, Crosshair, Layers, MapPin, Radio, Cpu } from 'lucide-react';
import {
  createFallenLogGeometry,
  createLeafyBushGeometry,
  createOrganicRockGeometry,
  createWhorledPineGeometries,
  loadDetailedRobotRig,
  type AnimatedRobotRig,
} from '../../sim/detailedModels';
import { LivoxMid360Scanner, type LidarFrameOutput } from '../../sim/lidarScanner';
import {
  formatBackendLabel,
  MAPPING_PROFILES,
  ROBOT_PROFILES,
  RSI_NAV_PROFILES,
  SCENE_PROFILES,
  SLAM_PROFILES,
} from '../../sim/profiles';
import { simRuntimeStore } from '../../sim/runtimeStore';
import {
  sampleTerrainHeight,
  sampleTerrainNormal,
} from '../../sim/terrainLoader';
import type {
  CameraMode,
  MappingId,
  ObstacleInstance,
  RobotId,
  RsiNavModuleId,
  SceneId,
  SlamId,
  TerrainData,
} from '../../sim/types';
import { LidarFpvHud } from './LidarFpvHud';

export const WildTerrainViewportApi = {
  name: 'WildTerrainViewport',
  schema: z.object({
    sceneId: CommonSchemas.DynamicString,
    robotId: CommonSchemas.DynamicString,
    slamId: CommonSchemas.DynamicString,
    mappingId: CommonSchemas.DynamicString,
    rsiNavEnabled: CommonSchemas.DynamicBoolean,
    rsiNavModuleId: CommonSchemas.DynamicString,
    routeId: CommonSchemas.DynamicString,
    simStatus: CommonSchemas.DynamicString,
    outcome: CommonSchemas.DynamicString.optional(),
    contactEventCount: CommonSchemas.DynamicNumber.optional(),
    maxPenetrationM: CommonSchemas.DynamicNumber.optional(),
    cameraMode: CommonSchemas.DynamicString,
    activePolicyVersion: CommonSchemas.DynamicString,
    statusMessage: CommonSchemas.DynamicString,
    weight: z.number().optional(),
  }),
};

const glbLoader = new GLTFLoader();
const glbCache = new Map<string, Promise<THREE.Group>>();

function loadGlbSceneCached(url: string): Promise<THREE.Group> {
  let cached = glbCache.get(url);
  if (!cached) {
    cached = glbLoader.loadAsync(url).then((gltf) => gltf.scene);
    glbCache.set(url, cached);
  }
  return cached;
}

function buildFovRing(robotId: RobotId): THREE.Mesh {
  const profile = ROBOT_PROFILES[robotId];
  const color = new THREE.Color(profile.color);
  const rIn = profile.hasLidar30m ? 3.2 : 2.3;
  const ring = new THREE.Mesh(
    new THREE.RingGeometry(
      rIn,
      rIn + 0.09,
      40,
      1,
      -(profile.fovDeg * Math.PI) / 360,
      (profile.fovDeg * Math.PI) / 180
    ),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.42,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = 0.04;
  return ring;
}

function createGoalBeaconGroup(): THREE.Group {
  const grp = new THREE.Group();
  const outerRing = new THREE.Mesh(
    new THREE.RingGeometry(1.15, 1.38, 32),
    new THREE.MeshBasicMaterial({ color: 0xf43f5e, side: THREE.DoubleSide, transparent: true, opacity: 0.9 })
  );
  outerRing.rotation.x = -Math.PI / 2;
  outerRing.position.y = 0.08;

  const innerRing = new THREE.Mesh(
    new THREE.RingGeometry(0.42, 0.58, 24),
    new THREE.MeshBasicMaterial({ color: 0xfda4af, side: THREE.DoubleSide, transparent: true, opacity: 0.95 })
  );
  innerRing.rotation.x = -Math.PI / 2;
  innerRing.position.y = 0.09;

  const beam = new THREE.Mesh(
    new THREE.CylinderGeometry(0.08, 0.24, 5.5, 16, 1, true),
    new THREE.MeshBasicMaterial({
      color: 0xf43f5e,
      transparent: true,
      opacity: 0.34,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  beam.position.y = 2.75;
  grp.add(outerRing, innerRing, beam);
  return grp;
}

function createHazardRoverMesh(radius: number): THREE.Group {
  const grp = new THREE.Group();
  const hull = new THREE.Mesh(
    new THREE.BoxGeometry(radius * 1.1, 0.48, radius * 0.8),
    new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.45, metalness: 0.4 })
  );
  hull.position.y = 0.32;
  hull.castShadow = true;
  const trim = new THREE.Mesh(
    new THREE.BoxGeometry(radius * 1.14, 0.12, radius * 0.84),
    new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.7 })
  );
  trim.position.y = 0.16;
  const beacon = new THREE.Mesh(
    new THREE.SphereGeometry(0.14, 10, 10),
    new THREE.MeshStandardMaterial({
      color: 0xfb923c,
      emissive: 0xf97316,
      emissiveIntensity: 1.2,
    })
  );
  beacon.position.y = 0.66;
  grp.add(hull, trim, beacon);
  return grp;
}

function build3dgsObstacleMeshes(obstacles: ObstacleInstance[]): THREE.Group {
  const grp = new THREE.Group();
  const baseRockGeo = createOrganicRockGeometry(17);

  for (const o of obstacles) {
    const sx = Math.max(0.18, o.sizeXY?.[0] ?? o.radius * 1.4);
    const sy = Math.max(0.18, o.sizeXY?.[1] ?? o.radius * 1.4);
    const z0 = o.zRange?.[0] ?? o.z;
    const z1 = o.zRange?.[1] ?? z0 + 0.9;
    const h = Math.max(0.28, z1 - z0);
    const baseCol = o.colorRgb
      ? new THREE.Color(o.colorRgb[0], o.colorRgb[1], o.colorRgb[2]).lerp(
          new THREE.Color(0xffffff),
          0.12
        )
      : new THREE.Color(0x94a3b8);

    if (o.kind === 'tree_or_pole') {
      const trunkR = Math.max(0.08, Math.min(sx, sy) * 0.18);
      const trunkH = h * 0.72;
      const trunk = new THREE.Mesh(
        new THREE.CylinderGeometry(trunkR * 0.72, trunkR, trunkH, 10),
        new THREE.MeshStandardMaterial({
          color: baseCol.clone().multiplyScalar(0.85),
          roughness: 0.9,
          metalness: 0.05,
        })
      );
      trunk.position.set(o.x, z0 + trunkH * 0.5, -o.y);
      trunk.castShadow = true;
      trunk.receiveShadow = true;

      const crown = new THREE.Mesh(
        new THREE.DodecahedronGeometry(Math.max(sx, sy) * 0.36, 1),
        new THREE.MeshStandardMaterial({
          color: baseCol.clone().lerp(new THREE.Color(0x3f6212), 0.35),
          roughness: 0.85,
          flatShading: true,
        })
      );
      crown.position.set(o.x, z0 + h * 0.78, -o.y);
      crown.scale.set(1, (h * 0.38) / Math.max(0.2, Math.max(sx, sy) * 0.36), 1);
      crown.castShadow = true;
      crown.receiveShadow = true;
      grp.add(trunk, crown);
    } else if (o.kind === 'barrier_wall') {
      const wall = new THREE.Mesh(
        new THREE.BoxGeometry(sx, h, sy),
        new THREE.MeshStandardMaterial({
          color: baseCol,
          roughness: 0.78,
          metalness: 0.08,
          transparent: true,
          opacity: 0.86,
        })
      );
      wall.position.set(o.x, z0 + h * 0.5, -o.y);
      wall.castShadow = true;
      wall.receiveShadow = true;

      const edge = new THREE.LineSegments(
        new THREE.EdgesGeometry(wall.geometry),
        new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.55 })
      );
      edge.position.copy(wall.position);
      grp.add(wall, edge);
    } else {
      const rock = new THREE.Mesh(
        baseRockGeo,
        new THREE.MeshStandardMaterial({
          color: baseCol,
          roughness: 0.84,
          metalness: 0.08,
          flatShading: true,
        })
      );
      rock.position.set(o.x, z0 + h * 0.15, -o.y);
      rock.scale.set(sx * 0.55, h * 0.72, sy * 0.55);
      rock.castShadow = true;
      rock.receiveShadow = true;
      grp.add(rock);
    }
  }
  return grp;
}

function paintTerrainColors(
  geometry: THREE.PlaneGeometry,
  terrain: TerrainData,
  mappingId: MappingId,
  slamPath: Array<[number, number, number]>, sensorRangeM: number
): void {
  const { rows, cols, heights, slopesDeg, validCells, minZ, maxZ, minX, minY, stepX, stepY, isSmall3dgs } =
    terrain;
  const posAttr = geometry.attributes.position;
  let colorAttr = geometry.attributes.color as THREE.BufferAttribute | undefined;
  if (!colorAttr) {
    colorAttr = new THREE.BufferAttribute(new Float32Array(posAttr.count * 3), 3);
    geometry.setAttribute('color', colorAttr);
  }
  const colors = colorAttr.array as Float32Array;
  const zSpan = Math.max(0.25, maxZ - minZ);
  const obsRadius = sensorRangeM;

  const sampledObsPts: Array<[number, number]> = [];
  if (mappingId === 'coremem_dual') {
    const stride = isSmall3dgs ? 1 : 2;
    for (let i = 0; i < slamPath.length; i += stride) {
      sampledObsPts.push([slamPath[i][0], slamPath[i][1]]);
    }
  }

  for (let r = 0; r < rows; r++) {
    const simY = minY + r * stepY;
    for (let c = 0; c < cols; c++) {
      const simX = minX + c * stepX;
      const idx = r * cols + c;
      const z = heights[idx];
      const slope = slopesDeg[idx];
      const normZ = (z - minZ) / zSpan;
      const isValid = validCells ? validCells[idx] === 1 : true;

      let R = 1;
      let G = 1;
      let B = 1;

      if (!isValid && isSmall3dgs && mappingId !== '3dgs_physics') {
        R = 0.1;
        G = 0.13;
        B = 0.19;
      } else if (mappingId === 'elevation_slope') {
        if (slope < 12) {
          R = 0.25;
          G = 0.92;
          B = 0.5;
        } else if (slope < 24) {
          const t = (slope - 12) / 12;
          R = 0.65 + t * 0.35;
          G = 0.85 - t * 0.22;
          B = 0.22;
        } else {
          R = 0.98;
          G = 0.28;
          B = 0.28;
        }
      } else if (mappingId === 'voxel_raycaster') {
        const contour = Math.abs(Math.sin(z * (isSmall3dgs ? 4.5 : 1.15))) * 0.1;
        R = 0.24 + normZ * 0.16 + contour;
        G = 0.48 + normZ * 0.26 + contour;
        B = 0.72 + normZ * 0.26 + contour;
      } else if (mappingId === 'coremem_dual') {
        let minD = Infinity;
        for (const [ox, oy] of sampledObsPts) {
          const d = Math.hypot(simX - ox, simY - oy);
          if (d < minD) minD = d;
        }
        const observed = minD < obsRadius;
        if (observed) {
          R = 0.58 + normZ * 0.18;
          G = 0.92 + normZ * 0.08;
          B = 0.96;
        } else {
          R = 0.18 + normZ * 0.08;
          G = 0.22 + normZ * 0.08;
          B = 0.3 + normZ * 0.1;
        }
      } else {
        // 3DGS PBR daylight: subtle alpine mineral tint so Poly Haven forest_ground_04 shines naturally
        const rockMix = Math.min(1, Math.max(0, (slope - 16) / 28));
        const shade = 0.94 + 0.06 * Math.sin(z * 0.8);
        R = (1.0 * (1 - rockMix) + 0.86 * rockMix) * shade;
        G = (0.98 * (1 - rockMix) + 0.86 * rockMix) * shade;
        B = (0.92 * (1 - rockMix) + 0.84 * rockMix) * shade;
      }

      if (terrain.seasonalTraffic && mappingId === '3dgs_physics') {
        // PlaneGeometry's first row faces north. Paint the same cells used by physics.
        const cell = (rows - 1 - r) * cols + c;
        const surface = terrain.surfaceClasses?.[cell];
        if (!validCells?.[cell]) [R,G,B] = [0.055,0.09,0.14];
        else if (surface === 'ice_slick') [R,G,B] = [0.12,0.67,1.0];
        else if (surface === 'wet_mud') [R,G,B] = [0.38,0.17,0.075];
        else if (surface === 'tall_grass') [R,G,B] = [0.45,0.83,0.14];
        else if (terrain.sceneId === 'winter_snow_ice') [R,G,B] = [0.86,0.95,1];
        else if (terrain.sceneId === 'autumn_slippery_leaves') [R,G,B] = [0.91,0.49,0.18];
        else [R,G,B] = [0.32,0.57,0.31];
      }
      const vIdx = idx * 3;
      colors[vIdx] = R;
      colors[vIdx + 1] = G;
      colors[vIdx + 2] = B;
    }
  }
  colorAttr.needsUpdate = true;
}

export const WildTerrainViewport = createComponentImplementation(
  WildTerrainViewportApi,
  ({ props }) => {
    const replay=useRef<HTMLVideoElement>(null);
    const bindReplay=useRef(false);
    const fillDrive=useRef(false);
    const travelDot=useRef<SVGCircleElement>(null);
    const replayReadout=useRef<HTMLSpanElement>(null);
    const [filled,setFilled]=useState(false);
    const [tracking,setTracking]=useState(false);
    const miamiReplayRef = useRef<HTMLVideoElement>(null);
    const miamiBindRef = useRef(false);
    const miamiVisualRef = useRef(true);
    const miamiCollisionRef = useRef(false);
    const miamiDynamicRef = useRef(true);
    const miamiDotRef = useRef<SVGCircleElement>(null);
    const miamiReadoutRef = useRef<HTMLSpanElement>(null);
    const [miamiTracking, setMiamiTracking] = useState(false);
    const [miamiVisual, setMiamiVisual] = useState(true);
    const [miamiCollision, setMiamiCollision] = useState(false);
    const [miamiDynamic, setMiamiDynamic] = useState(true);
    const herculesVisualRef = useRef(true);
    const herculesCollisionRef = useRef(false);
    const herculesDynamicRef = useRef(true);
    const herculesLwirRef = useRef(false);
    const [herculesVisual, setHerculesVisual] = useState(true);
    const [herculesCollision, setHerculesCollision] = useState(false);
    const [herculesDynamic, setHerculesDynamic] = useState(true);
    const [herculesLwir, setHerculesLwir] = useState(false);
    const [herculesLwirImgOk, setHerculesLwirImgOk] = useState(true);
    const lodRef = useRef<HTMLSpanElement>(null);
    const containerRef = useRef<HTMLDivElement | null>(null);
    const [hudSnap, setHudSnap] = useState(() => simRuntimeStore.engine?.getSnapshot() ?? null);
    const [assetError, setAssetError] = useState('');
    const [loadingModel, setLoadingModel] = useState<string | null>(null);
    const [cameraMode, setCameraMode] = useState<CameraMode>(
      (props.cameraMode as CameraMode) || 'follow'
    );
    const [lidarAssist, setLidarAssist] = useState(true);
    const [lidarHudFrame, setLidarHudFrame] = useState<LidarFrameOutput | null>(null);
    const [goalBearingRad, setGoalBearingRad] = useState<number | null>(null);
    const cameraModeRef = useRef<CameraMode>(cameraMode);
    cameraModeRef.current = cameraMode;
    const lidarAssistRef = useRef(lidarAssist);
    lidarAssistRef.current = lidarAssist;

    const sceneId = (props.sceneId as SceneId) || simRuntimeStore.terrain?.sceneId || 'highlands_1km';
    const robotId = (props.robotId as RobotId) || 'go2';
    const slamId = (props.slamId as SlamId) || 'glam_submap_1km';
    const mappingId = (props.mappingId as MappingId) || '3dgs_physics';
    const rsiNavEnabled = Boolean(props.rsiNavEnabled ?? hudSnap?.rsiNavState?.enabled);
    const rsiNavModuleId =
      ((props.rsiNavModuleId as RsiNavModuleId) ||
        hudSnap?.rsiNavState?.moduleId ||
        'regime_cegis_54d') as RsiNavModuleId;
    const rsiNavInfo = RSI_NAV_PROFILES[rsiNavModuleId] || RSI_NAV_PROFILES.regime_cegis_54d;

    const track=simRuntimeStore.terrain?.drive?.poses;
    const routeLine=useMemo(()=>{
      if(!track)return '';
      const coords=[];
      for(let i=0;i<track.length;i+=5)coords.push(Math.round(track[i])+','+Math.round(-track[i+1]));
      return coords.join(' ');
    },[track]);
    const miamiTraj = simRuntimeStore.terrain?.miami?.trajectory;
    const miamiTrackInfo = useMemo(() => {
      if (!miamiTraj?.length) return { points: '', viewBox: '-120 -45 240 90' };
      let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
      const pts: string[] = [];
      for (const p of miamiTraj) {
        const sx = p.x;
        const sy = -p.y;
        if (sx < minX) minX = sx;
        if (sx > maxX) maxX = sx;
        if (sy < minY) minY = sy;
        if (sy > maxY) maxY = sy;
        pts.push(`${sx.toFixed(1)},${sy.toFixed(1)}`);
      }
      const pad = 16;
      return {
        points: pts.join(' '),
        viewBox: `${(minX - pad).toFixed(1)} ${(minY - pad).toFixed(1)} ${(maxX - minX + pad * 2).toFixed(1)} ${(maxY - minY + pad * 2).toFixed(1)}`,
      };
    }, [miamiTraj]);
    const sceneInfo = SCENE_PROFILES[sceneId] || SCENE_PROFILES.highlands_1km;
    const robotInfo = ROBOT_PROFILES[robotId] || ROBOT_PROFILES.go2;
    const slamInfo = SLAM_PROFILES[slamId] || SLAM_PROFILES.glam_submap_1km;
    const mappingInfo = MAPPING_PROFILES[mappingId] || MAPPING_PROFILES['3dgs_physics'];

    const sceneRefs = useRef<{
      scene: THREE.Scene;
      camera: THREE.PerspectiveCamera;
      controls: OrbitControls;
      sun: THREE.DirectionalLight;
      hemi: THREE.HemisphereLight;
      worldGroup: THREE.Group;
      activeTerrain: TerrainData;
      terrainGeo: THREE.PlaneGeometry;
      terrainMesh: THREE.Mesh;
      disposeWorld: () => void;
      robotAnchor: THREE.Group;
      fovRing: THREE.Mesh;
      activeRig: AnimatedRobotRig | null;
      rigCache: Map<RobotId, Promise<AnimatedRobotRig>>;
      slamGhost: THREE.Mesh;
      gtLine: THREE.Line;
      slamLine: THREE.Line;
      planLine: THREE.Line;
      startMarker: THREE.Mesh;
      goalBeacon: THREE.Group;
      rayPoints: THREE.Points;
      lidarCloudPoints: THREE.Points;
      lidarBeamLines: THREE.LineSegments;
      lidarScanner: LivoxMid360Scanner;
      anchorGroup: THREE.Group;
      dynGroup: THREE.Group;
      rsiArcGroup: THREE.Group;
      currentSceneId: SceneId;
      currentRobotId: RobotId;
      currentMappingId: MappingId;
      lastColorPathLen: number;
      prevYaw: number;
    } | null>(null);

    useEffect(() => {
      const container = containerRef.current;
      const initialTerrain = simRuntimeStore.terrain;
      if (!container || !initialTerrain) return;

      const renderer = new THREE.WebGLRenderer({
        antialias: true,
        powerPreference: 'high-performance',
      });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
      renderer.setSize(container.clientWidth || 800, container.clientHeight || 600);
      renderer.shadowMap.enabled = true;
      renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.05;
      container.innerHTML = '';
      container.appendChild(renderer.domElement);

      const scene = new THREE.Scene();
      const pmrem = new THREE.PMREMGenerator(renderer);
      scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

      const daylightSky = new THREE.Color(0xcfdde9);
      const tacticalSky = new THREE.Color(0x070c16);
      scene.background = daylightSky;
      scene.fog = new THREE.FogExp2(0xcfdde9, 0.0011);

      const camera = new THREE.PerspectiveCamera(
        48,
        (container.clientWidth || 800) / (container.clientHeight || 600),
        0.1,
        2400
      );

      const controls = new OrbitControls(camera, renderer.domElement);
      controls.enableDamping = true;
      controls.dampingFactor = 0.08;
      controls.maxPolarAngle = Math.PI * 0.485;
      controls.minDistance = 2.2;
      controls.maxDistance = 950;

      // Daylight sun + hemisphere sky bounce
      const hemi = new THREE.HemisphereLight(0xeef6ff, 0x4f4634, 0.9);
      scene.add(hemi);

      const sun = new THREE.DirectionalLight(0xfff6e5, 2.3);
      sun.castShadow = true;
      sun.shadow.mapSize.set(2048, 2048);
      sun.shadow.camera.near = 2;
      sun.shadow.camera.far = 220;
      sun.shadow.bias = -0.0004;
      sun.shadow.normalBias = 0.025;
      scene.add(sun);
      scene.add(sun.target);

      const texLoader = new THREE.TextureLoader();
      const maxAniso = Math.min(8, renderer.capabilities.getMaxAnisotropy());
      const loadTiledTex = (url: string, isColor: boolean) => {
        const tex = texLoader.load(url);
        tex.wrapS = THREE.RepeatWrapping;
        tex.wrapT = THREE.RepeatWrapping;
        tex.repeat.set(1000 / 3.5, 1000 / 3.5);
        tex.anisotropy = maxAniso;
        if (isColor) tex.colorSpace = THREE.SRGBColorSpace;
        return tex;
      };

      const diffTex = loadTiledTex('/assets/textures/forest_ground_04_diff_1k.jpg', true);
      const normTex = loadTiledTex('/assets/textures/forest_ground_04_nor_gl_1k.jpg', false);
      const roughTex = loadTiledTex('/assets/textures/forest_ground_04_rough_1k.jpg', false);

      const worldGroup = new THREE.Group();
      scene.add(worldGroup);

      // Robot anchor + FOV ring + SLAM ghost + trajectories + beacons
      const robotAnchor = new THREE.Group();
      scene.add(robotAnchor);
      const fovRing = buildFovRing(robotId);
      robotAnchor.add(fovRing);

      const slamGhost = new THREE.Mesh(
        new THREE.BoxGeometry(0.68, 0.28, 0.36),
        new THREE.MeshBasicMaterial({
          color: 0xfbbf24,
          wireframe: true,
          transparent: true,
          opacity: 0.72,
        })
      );
      scene.add(slamGhost);

      const gtLine = new THREE.Line(
        new THREE.BufferGeometry(),
        new THREE.LineBasicMaterial({ color: 0x10b981, linewidth: 2 })
      );
      const slamLine = new THREE.Line(
        new THREE.BufferGeometry(),
        new THREE.LineBasicMaterial({ color: 0xf59e0b, linewidth: 2 })
      );
      const planLine = new THREE.Line(
        new THREE.BufferGeometry(),
        new THREE.LineBasicMaterial({ color: 0x0ea5e9, transparent: true, opacity: 0.78 })
      );
      scene.add(gtLine, slamLine, planLine);

      const startMarker = new THREE.Mesh(
        new THREE.RingGeometry(0.55, 0.78, 28),
        new THREE.MeshBasicMaterial({ color: 0x0ea5e9, side: THREE.DoubleSide })
      );
      startMarker.rotation.x = -Math.PI / 2;
      scene.add(startMarker);

      const goalBeacon = createGoalBeaconGroup();
      scene.add(goalBeacon);

      const rayPoints = new THREE.Points(
        new THREE.BufferGeometry(),
        new THREE.PointsMaterial({ size: 0.26, vertexColors: true })
      );
      scene.add(rayPoints);

      const lidarScanner = new LivoxMid360Scanner();
      const lidarCloudPoints = new THREE.Points(
        new THREE.BufferGeometry(),
        new THREE.PointsMaterial({
          size: 0.16,
          vertexColors: true,
          transparent: true,
          opacity: 0.92,
          sizeAttenuation: true,
        })
      );
      lidarCloudPoints.frustumCulled = false;
      const lidarBeamLines = new THREE.LineSegments(
        new THREE.BufferGeometry(),
        new THREE.LineBasicMaterial({
          vertexColors: true,
          transparent: true,
          opacity: 0.34,
        })
      );
      lidarBeamLines.frustumCulled = false;
      scene.add(lidarCloudPoints, lidarBeamLines);

      const anchorGroup = new THREE.Group();
      const dynGroup = new THREE.Group();
      const rsiArcGroup = new THREE.Group();
      scene.add(anchorGroup, dynGroup, rsiArcGroup);

      const rigCache = new Map<RobotId, Promise<AnimatedRobotRig>>();
      const getOrLoadRig = (id: RobotId): Promise<AnimatedRobotRig> => {
        let p = rigCache.get(id);
        if (!p) {
          p = loadDetailedRobotRig(id);
          rigCache.set(id, p);
        }
        return p;
      };

      let envBuildSeq = 0;

      let drive:ReturnType<typeof driveLayer>|undefined;
      let miami:ReturnType<typeof miamiLayer>|undefined;
      let hercules:ReturnType<typeof herculesLayer>|undefined;
      let forest: ReturnType<typeof highlandsLayer> | undefined;
      const buildWorldEnvironment = (t: TerrainData): {
        terrainGeo: THREE.PlaneGeometry;
        terrainMesh: THREE.Mesh;
        disposeWorld: () => void;
      } => {
        const mySeq = ++envBuildSeq;
        while (worldGroup.children.length > 0) {
          worldGroup.remove(worldGroup.children[0]);
        }

        const disposableGeos: THREE.BufferGeometry[] = [];
        const disposableMats: THREE.Material[] = [];

        const widthX = Math.max(1, t.maxX - t.minX);
        const depthY = Math.max(1, t.maxY - t.minY);
        const centerX = 0.5 * (t.minX + t.maxX);
        const centerY = 0.5 * (t.minY + t.maxY);

        const terrainGeo = new THREE.PlaneGeometry(widthX, depthY, t.cols - 1, t.rows - 1);
        terrainGeo.rotateX(-Math.PI / 2);
        const posAttr = terrainGeo.attributes.position;
        for (let r = 0; r < t.rows; r++) {
          const simR = t.rows - 1 - r;
          for (let c = 0; c < t.cols; c++) {
            const vIdx = r * t.cols + c;
            posAttr.setY(vIdx, t.heights[simR * t.cols + c]);
          }
        }
        posAttr.needsUpdate = true;
        terrainGeo.computeVertexNormals();
        disposableGeos.push(terrainGeo);

        let terrainMesh: THREE.Mesh;

        if (!t.isSmall3dgs) {
          const terrainMat = new THREE.MeshStandardMaterial({
            map: diffTex,
            normalMap: normTex,
            normalScale: new THREE.Vector2(0.85, 0.85),
            roughnessMap: roughTex,
            roughness: 0.92,
            metalness: 0.02,
            vertexColors: true,
          });
          disposableMats.push(terrainMat);
          terrainMesh = new THREE.Mesh(terrainGeo, terrainMat);
          terrainMesh.position.set(centerX, 0, -centerY);
          terrainMesh.receiveShadow = true;
          worldGroup.add(terrainMesh);

          if(t.drive){
            drive=driveLayer(worldGroup,t.drive);
            for (const o of t.obstacles) if (o.sourceId === 'today_drive_mid') {
              const geo = new THREE.DodecahedronGeometry(o.radius, 1);
              const mat = new THREE.MeshStandardMaterial({ color:0xb75120, flatShading:true });
              const rock = new THREE.Mesh(geo,mat);
              rock.position.set(o.x,o.z + o.radius * .2,-o.y);
              rock.castShadow = true;
              worldGroup.add(rock);
              disposableGeos.push(geo);
              disposableMats.push(mat);
            }
            terrainMesh.visible=false;
          } else if (t.miami) {
            miami = miamiLayer(worldGroup, t.miami);
            terrainMesh.visible = false;
          } else if (t.hercules) {
            hercules = herculesLayer(worldGroup, t, t.hercules, renderer, scene, sun, hemi, camera);
            terrainMesh.visible = false;
          } else if (t.sceneId.startsWith('wild_') || t.sceneId==='highlands_1km') {
            forest=highlandsLayer(t,worldGroup,terrainMesh,terrainMat,()=>setAssetError('Highlands 高精度资源未加载，请检查本地模型和纹理'));
          } else {
          if (t.seasonalTraffic) {
            terrainMat.map = terrainMat.normalMap = terrainMat.roughnessMap = null;
            for (const o of t.obstacles) {
              if (!o.sizeXY || !o.zRange || o.kind === 'logs') continue;
              const [lo,hi] = o.zRange;
              const geom = new THREE.BoxGeometry(o.sizeXY[0], hi-lo, o.sizeXY[1]);
              const mat = new THREE.MeshStandardMaterial({ color: lo > 1 ? 0x426b45 : 0x787d86 });
              const body = new THREE.Mesh(geom,mat);
              body.rotation.y = o.yaw;
              body.position.set(o.x, (hi+lo)/2, -o.y);
              body.castShadow = body.receiveShadow = true;
              worldGroup.add(body);
              disposableGeos.push(geom);
              disposableMats.push(mat);
            }
          }
          const rocks = t.obstacles.filter((o) => o.kind === 'rocks');
          const trees = t.obstacles.filter((o) => o.kind === 'trees');
          const bushes = t.obstacles.filter((o) => o.kind === 'bushes');
          const logs = t.obstacles.filter((o) => o.kind === 'logs');
          const dummy = new THREE.Object3D();

          if (rocks.length > 0) {
            const rockGeo = createOrganicRockGeometry(17);
            const rockMat = new THREE.MeshStandardMaterial({
              vertexColors: true,
              roughness: 0.88,
              metalness: 0.06,
              flatShading: true,
            });
            disposableGeos.push(rockGeo);
            disposableMats.push(rockMat);
            const rockInst = new THREE.InstancedMesh(rockGeo, rockMat, rocks.length);
            rockInst.castShadow = true;
            rockInst.receiveShadow = true;
            rocks.forEach((o, i) => {
              dummy.position.set(o.x, o.z - 0.04 * o.scale, -o.y);
              dummy.rotation.set(0.05, o.yaw, 0.04);
              dummy.scale.set(o.scale * 1.05, o.scale * 0.92, o.scale);
              dummy.updateMatrix();
              rockInst.setMatrixAt(i, dummy.matrix);
            });
            worldGroup.add(rockInst);
          }

          if (trees.length > 0) {
            const { trunkGeo, foliageGeo } = createWhorledPineGeometries();
            const matVtx = new THREE.MeshStandardMaterial({
              vertexColors: true,
              roughness: 0.88,
              metalness: 0.02,
              flatShading: true,
            });
            disposableGeos.push(trunkGeo, foliageGeo);
            disposableMats.push(matVtx);
            const trunkInst = new THREE.InstancedMesh(trunkGeo, matVtx, trees.length);
            const foliageInst = new THREE.InstancedMesh(foliageGeo, matVtx, trees.length);
            trunkInst.castShadow = true;
            trunkInst.receiveShadow = true;
            foliageInst.castShadow = true;
            foliageInst.receiveShadow = true;
            trees.forEach((o, i) => {
              dummy.position.set(o.x, o.z - 0.1 * o.scale, -o.y);
              dummy.rotation.set(0, o.yaw, 0);
              dummy.scale.setScalar(o.scale);
              dummy.updateMatrix();
              trunkInst.setMatrixAt(i, dummy.matrix);
              foliageInst.setMatrixAt(i, dummy.matrix);
            });
            worldGroup.add(trunkInst, foliageInst);
          }

          if (bushes.length > 0) {
            const bushGeo = createLeafyBushGeometry();
            const bushMat = new THREE.MeshStandardMaterial({
              vertexColors: true,
              roughness: 0.9,
              flatShading: true,
            });
            disposableGeos.push(bushGeo);
            disposableMats.push(bushMat);
            const bushInst = new THREE.InstancedMesh(bushGeo, bushMat, bushes.length);
            bushInst.castShadow = true;
            bushInst.receiveShadow = true;
            bushes.forEach((o, i) => {
              dummy.position.set(o.x, o.z - 0.05 * o.scale, -o.y);
              dummy.rotation.set(0, o.yaw, 0);
              dummy.scale.setScalar(o.scale);
              dummy.updateMatrix();
              bushInst.setMatrixAt(i, dummy.matrix);
            });
            worldGroup.add(bushInst);
          }

          if (logs.length > 0) {
            const logGeo = createFallenLogGeometry();
            const logMat = new THREE.MeshStandardMaterial({
              vertexColors: true,
              roughness: 0.92,
              flatShading: true,
            });
            disposableGeos.push(logGeo);
            disposableMats.push(logMat);
            const logInst = new THREE.InstancedMesh(logGeo, logMat, logs.length);
            logInst.castShadow = true;
            logInst.receiveShadow = true;
            logs.forEach((o, i) => {
              dummy.position.set(o.x, o.z - 0.03 * o.scale, -o.y);
              dummy.rotation.set(0, o.yaw, 0);
              dummy.scale.setScalar(o.scale);
              dummy.updateMatrix();
              logInst.setMatrixAt(i, dummy.matrix);
            });
            worldGroup.add(logInst);
          }
          }
        } else {
          // Real 3DGS physicalized scene:
          // 1) Analysis overlay mesh (hidden during raw 3DGS_physics view; visible for slope/voxel/coremem)
          const overlayMat = new THREE.MeshStandardMaterial({
            vertexColors: true,
            roughness: 0.85,
            metalness: 0.05,
            transparent: true,
            opacity: 0.78,
            side: THREE.DoubleSide,
          });
          disposableMats.push(overlayMat);
          terrainMesh = new THREE.Mesh(terrainGeo, overlayMat);
          terrainMesh.position.set(centerX, 0.018, -centerY);
          terrainMesh.receiveShadow = true;
          worldGroup.add(terrainMesh);

          // 2) Metric reference floor grid beneath the scene
          const gridSpan = Math.ceil(Math.max(widthX, depthY) + 4);
          const grid = new THREE.GridHelper(gridSpan, gridSpan, 0x475569, 0x1e293b);
          grid.position.set(centerX, t.minZ - 0.08, -centerY);
          worldGroup.add(grid);

          // 3) Real physical obstacles from obstacles.json
          const obsGrp = build3dgsObstacleMeshes(t.obstacles);
          worldGroup.add(obsGrp);

          // 4) Load reconstructed Z-up visual.glb
          if (t.visualGlbUrl) {
            setLoadingModel(SCENE_PROFILES[t.sceneId].shortName);
            loadGlbSceneCached(t.visualGlbUrl)
              .then((cachedScene) => {
                if (mySeq !== envBuildSeq) return;
                const glbRoot = cachedScene.clone(true);
                glbRoot.rotation.x = -Math.PI / 2;
                glbRoot.traverse((obj) => {
                  if ((obj as THREE.Mesh).isMesh) {
                    const m = obj as THREE.Mesh;
                    if (!m.geometry.attributes.normal) {
                      m.geometry.computeVertexNormals();
                    }
                    const mat = new THREE.MeshStandardMaterial({
                      vertexColors: Boolean(m.geometry.attributes.color),
                      color: m.geometry.attributes.color ? 0xffffff : 0xcbd5e1,
                      roughness: 0.86,
                      metalness: 0.04,
                      side: THREE.DoubleSide,
                    });
                    disposableMats.push(mat);
                    m.material = mat;
                    m.castShadow = true;
                    m.receiveShadow = true;
                  }
                });
                worldGroup.add(glbRoot);
                setLoadingModel(null);
              })
              .catch((err) => {
                console.error('Failed to load 3DGS visual.glb:', err);
                setLoadingModel(null);
              });
          }
        }

        // Adapt lights, controls & markers to scene scale
        const dShadow = t.isSmall3dgs ? 16 : 42;
        sun.shadow.camera.left = -dShadow;
        sun.shadow.camera.right = dShadow;
        sun.shadow.camera.top = dShadow;
        sun.shadow.camera.bottom = -dShadow;
        sun.shadow.camera.updateProjectionMatrix();

        controls.minDistance = t.isSmall3dgs ? 0.8 : 2.2;
        controls.maxDistance = t.drive?4000:t.isSmall3dgs ? 65 : 950;
        camera.far=t.drive?6000:2400;camera.updateProjectionMatrix();

        const markerScale = t.isSmall3dgs ? 0.36 : 1.0;
        goalBeacon.scale.setScalar(markerScale);
        startMarker.scale.setScalar(markerScale);
        slamGhost.scale.setScalar(markerScale);
        (rayPoints.material as THREE.PointsMaterial).size = t.isSmall3dgs ? 0.08 : 0.26;
        (lidarCloudPoints.material as THREE.PointsMaterial).size = forest||t.hercules ? .036 : t.isSmall3dgs ? 0.06 : 0.18;

        return {
          terrainGeo,
          terrainMesh,
          disposeWorld: () => {
            drive?.dispose();drive=undefined;bindReplay.current=false;
            miami?.dispose();miami=undefined;miamiBindRef.current=false;
            hercules?.dispose();hercules=undefined;
            forest?.dispose(); forest=undefined;
            for (const g of disposableGeos) g.dispose();
            for (const m of disposableMats) m.dispose();
          },
        };
      };

      const initialEnv = buildWorldEnvironment(initialTerrain);

      sceneRefs.current = {
        scene,
        camera,
        controls,
        sun,
        hemi,
        worldGroup,
        activeTerrain: initialTerrain,
        terrainGeo: initialEnv.terrainGeo,
        terrainMesh: initialEnv.terrainMesh,
        disposeWorld: initialEnv.disposeWorld,
        robotAnchor,
        fovRing,
        activeRig: null,
        rigCache,
        slamGhost,
        gtLine,
        slamLine,
        planLine,
        startMarker,
        goalBeacon,
        rayPoints,
        lidarCloudPoints,
        lidarBeamLines,
        lidarScanner,
        anchorGroup,
        dynGroup,
        rsiArcGroup,
        currentSceneId: initialTerrain.sceneId,
        currentRobotId: robotId,
        currentMappingId: mappingId,
        lastColorPathLen: -1,
        prevYaw: 0,
      };

      const attachRobotRig = (id: RobotId) => {
        setLoadingModel(ROBOT_PROFILES[id].shortName);
        getOrLoadRig(id)
          .then((rig) => {
            const refs = sceneRefs.current;
            if (!refs || refs.currentRobotId !== id) return;
            if (refs.activeRig) {
              refs.robotAnchor.remove(refs.activeRig.group);
            }
            refs.activeRig = rig;
            refs.robotAnchor.add(rig.group);

            refs.robotAnchor.remove(refs.fovRing);
            refs.fovRing.geometry.dispose();
            refs.fovRing = buildFovRing(id);
            refs.fovRing.scale.setScalar(refs.activeTerrain.isSmall3dgs ? 0.42 : 1.0);
            refs.robotAnchor.add(refs.fovRing);
            setLoadingModel(null);
          })
          .catch((err) => {
            console.error('Failed to load detailed robot model:', err);
            setLoadingModel(null);
          });
      };

      attachRobotRig(robotId);

      const paintFlippedColors = (
        refs: NonNullable<typeof sceneRefs.current>,
        mId: MappingId,
        slamPath: Array<[number, number, number]>, sensorRangeM: number
      ) => {
        const t = refs.activeTerrain;
        if(t.drive || t.miami || t.hercules){refs.terrainMesh.visible=false;return}
        if (t.isSmall3dgs) {
          refs.terrainMesh.visible = mId !== '3dgs_physics';
        } else {
          refs.terrainMesh.visible = true;
        }
        paintTerrainColors(refs.terrainGeo, t, mId, slamPath, sensorRangeM);
        const colorAttr = refs.terrainGeo.attributes.color as THREE.BufferAttribute;
        const arr = colorAttr.array as Float32Array;
        const { rows, cols } = t;
        const rowStride = cols * 3;
        const tmp = new Float32Array(rowStride);
        for (let r = 0; r < Math.floor(rows / 2); r++) {
          const topOff = r * rowStride;
          const botOff = (rows - 1 - r) * rowStride;
          tmp.set(arr.subarray(topOff, topOff + rowStride));
          arr.copyWithin(topOff, botOff, botOff + rowStride);
          arr.set(tmp, botOff);
        }
        colorAttr.needsUpdate = true;
      };

      const applyModeAtmosphere = (mId: MappingId, isSmall: boolean) => {
        if (hercules) {
          hercules.applyAtmosphere(herculesLwirRef.current);
          return;
        }
        if(drive || miami){
          scene.background=new THREE.Color(miami ? 0x0a1626 : 0x081725);
          scene.fog=null;sun.intensity=2.1;hemi.intensity=.95;return;
        }
        const isDarkMode = !forest && (mId === 'voxel_raycaster' || mId === 'coremem_dual');
        scene.background = isDarkMode ? tacticalSky : daylightSky;
        const fogDensity = forest && !isDarkMode ? .0034 : isSmall ? 0.0004 : isDarkMode ? 0.0014 : 0.0011;
        scene.fog = new THREE.FogExp2(isDarkMode ? 0x070c16 : 0xcfdde9, fogDensity);
        sun.intensity = isDarkMode ? 1.55 : 2.3;
        hemi.intensity = isDarkMode ? 0.65 : 0.92;
      };

      let lastFollowSec=0;
      const frameFollowCamera = (
        refs: NonNullable<typeof sceneRefs.current>,
        gx: number,
        gy: number,
        gz: number
      ) => {
        const followFov=refs.activeTerrain.hercules?58:48;
        if (refs.camera.fov !== followFov) {
          refs.camera.fov = followFov;
          refs.camera.updateProjectionMatrix();
        }
        if(refs.activeTerrain.drive){
          const yaw=simRuntimeStore.engine?.getSnapshot().poseGt[3]??0;
          refs.camera.position.set(gx-11*Math.cos(yaw),9,-gy+11*Math.sin(yaw));
          refs.controls.target.set(gx+6*Math.cos(yaw),1,-gy-6*Math.sin(yaw));
        }else if (refs.activeTerrain.miami) {
          const yaw = simRuntimeStore.engine?.getSnapshot().poseGt[3] ?? 0;
          refs.camera.position.set(gx - 11 * Math.cos(yaw), gz + 6.5, -gy + 11 * Math.sin(yaw));
          refs.controls.target.set(gx + 9 * Math.cos(yaw), gz + 1.2, -gy - 9 * Math.sin(yaw));
        }else if (refs.activeTerrain.hercules || forest) {
          const yaw = simRuntimeStore.engine?.getSnapshot().poseGt[3] ?? 0;
          refs.camera.position.set(gx - 2.85 * Math.cos(yaw) - .8*Math.sin(yaw), gz + 1.54, -gy + 2.85 * Math.sin(yaw) - .8*Math.cos(yaw));
          refs.controls.target.set(gx + .75 * Math.cos(yaw), gz + (refs.activeTerrain.hercules?1.03:.38), -gy - .75 * Math.sin(yaw));
        }else if (refs.activeTerrain.isSmall3dgs) {
          refs.camera.position.set(gx - 3.2, gz + 2.4, -gy + 3.8);
          refs.controls.target.set(gx, gz + 0.28, -gy);
        } else {
          refs.camera.position.set(gx - 7.5, gz + 4.2, -gy + 8.5);
          refs.controls.target.set(gx, gz + 0.45, -gy);
        }
        refs.controls.update();
      };

      const fpvCamLocal = new THREE.Vector3();
      const fpvLookLocal = new THREE.Vector3();
      const lidarOriginWorld = new THREE.Vector3();

      const updateFpvCamera = (refs: NonNullable<typeof sceneRefs.current>) => {
        if (refs.camera.fov !== 62) {
          refs.camera.fov = 62;
          refs.camera.updateProjectionMatrix();
        }
        const mount = refs.activeRig?.lidarMountLocal ?? [0.18, 0.425, 0];
        const lookDist = refs.activeTerrain.isSmall3dgs ? 5.5 : 14;
        refs.robotAnchor.updateMatrixWorld(true);
        fpvCamLocal.set(mount[0] - 0.26, mount[1] + 0.09, mount[2]);
        fpvLookLocal.set(mount[0] + lookDist, mount[1] - 0.24, mount[2]);
        refs.camera.position.copy(fpvCamLocal).applyMatrix4(refs.robotAnchor.matrixWorld);
        refs.controls.target.copy(fpvLookLocal).applyMatrix4(refs.robotAnchor.matrixWorld);
        refs.controls.update();
      };

      const initialSnap = simRuntimeStore.engine?.getSnapshot();
      paintFlippedColors(sceneRefs.current, mappingId, initialSnap?.slamPath || [], ROBOT_PROFILES[robotId].sensorRangeM);
      applyModeAtmosphere(mappingId, initialTerrain.isSmall3dgs);

      if (initialSnap) {
        const [rx, ry, rz] = initialSnap.poseGt;
        frameFollowCamera(sceneRefs.current, rx, ry, rz);
      }

      const raycaster = new THREE.Raycaster();
      const pointer = new THREE.Vector2();
      const handlePointerDown = (ev: MouseEvent) => {
        const refs = sceneRefs.current;
        if (!ev.shiftKey || !refs || refs.activeTerrain.drive || refs.activeTerrain.miami) return;
        const rect = renderer.domElement.getBoundingClientRect();
        pointer.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
        pointer.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
        raycaster.setFromCamera(pointer, camera);
        // Vegetation and sky are visual layers. A Shift-click must land on the actual terrain.
        const hits = forest || refs.activeTerrain.hercules
          ? raycaster.intersectObject(refs.terrainMesh, false)
          : raycaster.intersectObject(refs.worldGroup, true);
        if (hits.length > 0) {
          const pt = hits[0].point;
          const t = refs.activeTerrain;
          const gx = Math.min(t.maxX - 0.1, Math.max(t.minX + 0.1, pt.x));
          const gy = Math.min(t.maxY - 0.1, Math.max(t.minY + 0.1, -pt.z));
          simRuntimeStore.triggerCustomGoal(Number(gx.toFixed(2)), Number(gy.toFixed(2)));
        }
      };
      renderer.domElement.addEventListener('pointerdown', handlePointerDown);

      const resizeObs = new ResizeObserver(() => {
        const w = container.clientWidth || 800;
        const h = container.clientHeight || 600;
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
        renderer.setSize(w, h);
      });
      resizeObs.observe(container);

      let lastRouteId = '';
      let lastGoalKey = '';
      let rafId = 0;

      const upVec = new THREE.Vector3();
      const fwdVec = new THREE.Vector3();
      const rightVec = new THREE.Vector3();
      const rotMat = new THREE.Matrix4();

      const updateSceneFromEngine = () => {
        const refs = sceneRefs.current;
        const engine = simRuntimeStore.engine;
        const liveTerrain = simRuntimeStore.terrain;
        if (!refs || !engine || !liveTerrain) return;

        const cfg = engine.getConfig();
        const snap = engine.getSnapshot();

        if (liveTerrain.sceneId !== refs.currentSceneId) {
          refs.lidarScanner.clear();
          refs.disposeWorld();
          refs.controls.maxPolarAngle = Math.PI * .485;
          setTracking(false);setFilled(false);fillDrive.current=false;
          setMiamiTracking(false);miamiBindRef.current=false;
          miamiVisualRef.current=true;setMiamiVisual(true);
          miamiCollisionRef.current=false;setMiamiCollision(false);
          miamiDynamicRef.current=true;setMiamiDynamic(true);
          herculesVisualRef.current=true;setHerculesVisual(true);
          herculesCollisionRef.current=false;setHerculesCollision(false);
          herculesDynamicRef.current=true;setHerculesDynamic(true);
          herculesLwirRef.current=false;setHerculesLwir(false);
          setHerculesLwirImgOk(true);
          refs.activeTerrain = liveTerrain;
          const nextEnv = buildWorldEnvironment(liveTerrain);
          refs.terrainGeo = nextEnv.terrainGeo;
          refs.terrainMesh = nextEnv.terrainMesh;
          refs.disposeWorld = nextEnv.disposeWorld;
          refs.currentSceneId = liveTerrain.sceneId;
          refs.fovRing.scale.setScalar(liveTerrain.isSmall3dgs ? 0.42 : 1.0);
          paintFlippedColors(refs, cfg.mappingId, snap.slamPath, ROBOT_PROFILES[cfg.robotId].sensorRangeM);
          applyModeAtmosphere(cfg.mappingId, liveTerrain.isSmall3dgs);
          refs.currentMappingId = cfg.mappingId;
          refs.lastColorPathLen = snap.slamPath.length;
          lastRouteId = '';
        }

        if (snap.stepCount === 0) {
          refs.lidarScanner.clear();
        }

        if (cfg.robotId !== refs.currentRobotId) {
          refs.lastColorPathLen = -10;
          refs.currentRobotId = cfg.robotId;
          attachRobotRig(cfg.robotId);
        }

        const shouldRepaint =
          cfg.mappingId !== refs.currentMappingId ||
          (cfg.mappingId === 'coremem_dual' &&
            (snap.slamPath.length < refs.lastColorPathLen || Math.abs(snap.slamPath.length - refs.lastColorPathLen) >= 8 || snap.stepCount === 1));
        if (shouldRepaint) {
          paintFlippedColors(refs, cfg.mappingId, snap.slamPath, ROBOT_PROFILES[cfg.robotId].sensorRangeM);
          applyModeAtmosphere(cfg.mappingId, refs.activeTerrain.isSmall3dgs);
          refs.currentMappingId = cfg.mappingId;
          refs.lastColorPathLen = snap.slamPath.length;
        }

        const t = refs.activeTerrain;
        const [gx, gy, gz, gyaw] = snap.liveSource ? snap.poseSlam : snap.poseGt;
        refs.robotAnchor.position.set(gx, gz, -gy);

        const [nx, ny, nz] = sampleTerrainNormal(t, gx, gy);
        upVec.set(nx, nz, -ny).normalize();
        const desiredFwd = new THREE.Vector3(Math.cos(gyaw), 0, -Math.sin(gyaw));
        rightVec.crossVectors(desiredFwd, upVec).normalize();
        fwdVec.crossVectors(upVec, rightVec).normalize();
        rotMat.makeBasis(fwdVec, upVec, rightVec);
        refs.robotAnchor.quaternion.setFromRotationMatrix(rotMat);

        const steerApprox = Math.atan2(Math.sin(gyaw - refs.prevYaw), Math.cos(gyaw - refs.prevYaw)) * 6;
        refs.prevYaw = gyaw;
        refs.activeRig?.updateGait(snap.velocityMps, steerApprox, snap.simTimeSec);
        if(t.hercules||forest) refs.activeRig?.plantFeet?.(t,refs.robotAnchor,snap.velocityMps,snap.simTimeSec);

        const [sx, sy, sz, syaw] = snap.poseSlam;
        refs.slamGhost.position.set(sx, sz + (t.isSmall3dgs ? 0.14 : 0.25), -sy);
        refs.slamGhost.rotation.y = syaw;

        if (snap.activeRoute) {
          const st = snap.activeRoute.start_xyz;
          const sz0 = snap.gtPath[0]?.[2] ?? st[2];
          refs.startMarker.position.set(st[0], sz0 + 0.05, -st[1]);
        }
        const goalPt = (forest||t.hercules)&&cfg.customGoal ? [...cfg.customGoal,sampleTerrainHeight(t,...cfg.customGoal)] : snap.plannedPath[snap.plannedPath.length - 1];
        refs.goalBeacon.visible = !!goalPt;
        if (goalPt) {
          refs.goalBeacon.position.set(goalPt[0], goalPt[2], -goalPt[1]);
        }

        const setLinePoints = (
          line: THREE.Line,
          pts: Array<[number, number, number]>,
          yOff: number
        ) => {
          if (pts.length < 2) {
            line.visible = false;
            return;
          }
          line.visible = true;
          const arr = new Float32Array(pts.length * 3);
          for (let i = 0; i < pts.length; i++) {
            const p = pts[i];
            arr[i * 3] = p[0];
            arr[i * 3 + 1] = p[2] + yOff;
            arr[i * 3 + 2] = -p[1];
          }
          line.geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3));
          line.geometry.computeBoundingSphere();
        };
        const yPad = t.isSmall3dgs ? 0.06 : 0.14;
        setLinePoints(refs.gtLine, snap.gtPath, yPad);
        setLinePoints(refs.slamLine, snap.slamPath, yPad + 0.03);
        setLinePoints(refs.planLine, snap.plannedPath, yPad - 0.02);

        if (
          snap.rayHits.length > 0 &&
          (cfg.mappingId === 'voxel_raycaster' || snap.status === 'running')
        ) {
          const positions = new Float32Array(snap.rayHits.length * 3);
          const pColors = new Float32Array(snap.rayHits.length * 3);
          snap.rayHits.forEach(([hx, hy, hz, ok], i) => {
            positions[i * 3] = hx;
            positions[i * 3 + 1] = hz + (t.isSmall3dgs ? 0.06 : 0.12);
            positions[i * 3 + 2] = -hy;
            pColors[i * 3] = ok ? 0.22 : 0.96;
            pColors[i * 3 + 1] = ok ? 0.85 : 0.26;
            pColors[i * 3 + 2] = ok ? 0.98 : 0.26;
          });
          refs.rayPoints.geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
          refs.rayPoints.geometry.setAttribute('color', new THREE.BufferAttribute(pColors, 3));
          refs.rayPoints.visible = true;
        } else {
          refs.rayPoints.visible = false;
        }

        while (refs.dynGroup.children.length > 0) {
          refs.dynGroup.remove(refs.dynGroup.children[0]);
        }
        for (const d of snap.dynamicObstacles) {
          if (!d.active) continue;
          const dz = sampleTerrainHeight(t, d.x, d.y);
          const hazard = createHazardRoverMesh(d.radius);
          hazard.position.set(d.x, dz, -d.y);
          hazard.rotation.y = Math.atan2(-d.vy, d.vx);
          refs.dynGroup.add(hazard);
        }

        while (refs.anchorGroup.children.length > 0) {
          refs.anchorGroup.remove(refs.anchorGroup.children[0]);
        }
        const anchorRadius = t.isSmall3dgs ? 0.2 : 0.42;
        const anchorLift = t.isSmall3dgs ? 0.52 : 1.05;
        for (const a of snap.anchors) {
          const color =
            a.status === 'protected' ? 0xfacc15 : a.status === 'revoked' ? 0x475569 : 0xc084fc;
          const sphere = new THREE.Mesh(
            new THREE.SphereGeometry(anchorRadius, 12, 12),
            new THREE.MeshBasicMaterial({
              color,
              wireframe: a.status === 'revoked',
              transparent: true,
              opacity: a.status === 'revoked' ? 0.45 : 0.9,
            })
          );
          sphere.position.set(a.x, a.z + anchorLift, -a.y);
          refs.anchorGroup.add(sphere);
        }

        // Render optional FieldHarness-RSI candidate & selected unicycle safety arcs
        while (refs.rsiArcGroup.children.length > 0) {
          const child = refs.rsiArcGroup.children[0] as THREE.Line;
          child.geometry?.dispose();
          (child.material as THREE.Material | undefined)?.dispose();
          refs.rsiArcGroup.remove(child);
        }
        if (snap.rsiNavState?.enabled && snap.rsiNavState.arcPreview.length > 0) {
          const arcLift = t.isSmall3dgs ? 0.1 : 0.24;
          for (const arc of snap.rsiNavState.arcPreview) {
            if (arc.points.length < 2) continue;
            const arr = new Float32Array(arc.points.length * 3);
            for (let i = 0; i < arc.points.length; i++) {
              const p = arc.points[i];
              arr[i * 3] = p[0];
              arr[i * 3 + 1] = p[2] + arcLift;
              arr[i * 3 + 2] = -p[1];
            }
            const geo = new THREE.BufferGeometry();
            geo.setAttribute('position', new THREE.BufferAttribute(arr, 3));
            const color = arc.selected ? 0x34d399 : arc.safe ? 0x38bdf8 : 0xfb7185;
            const opacity = arc.selected ? 0.95 : arc.safe ? 0.35 : 0.42;
            const mat = new THREE.LineBasicMaterial({ color, transparent: true, opacity });
            refs.rsiArcGroup.add(new THREE.Line(geo, mat));
          }
        }

        const goalKey = `${t.sceneId}:${cfg.routeId}:${cfg.customGoal?.join(',') || ''}`;
        if (cfg.routeId !== lastRouteId || goalKey !== lastGoalKey) {
          lastRouteId = cfg.routeId;
          lastGoalKey = goalKey;
          if (cameraModeRef.current === 'follow') {
            frameFollowCamera(refs, gx, gy, gz);
          } else if (cameraModeRef.current === 'fpv') {
            updateFpvCamera(refs);
          } else if (cameraModeRef.current === 'overview') {
            if (refs.camera.fov !== 48) {
              refs.camera.fov = 48;
              refs.camera.updateProjectionMatrix();
            }
            const cx = 0.5 * (t.minX + t.maxX);
            const cy = 0.5 * (t.minY + t.maxY);
            const cz = 0.5 * (t.minZ + t.maxZ);
            const span = Math.max(t.maxX - t.minX, t.maxY - t.minY);
            const dist = t.drive?Math.min(3700,Math.max(1260,1390/refs.camera.aspect)):t.miami || t.hercules ? span * 0.65 : t.isSmall3dgs ? span * 0.85 : 560;
            refs.camera.position.set(cx, cz + dist, -cy + (t.drive?dist*.1:dist));
            refs.controls.target.set(cx, cz, -cy);
            refs.controls.update();
          }
        }

        const mode = cameraModeRef.current;
        if (mode === 'follow' && (forest||t.hercules) && (snap.status==='running'||snap.status==='arrived')) {
          const dx=Math.cos(gyaw),dy=Math.sin(gyaw);
          const offset=refs.camera.position.clone().sub(refs.controls.target);
          const look=new THREE.Vector3(gx+.7*dx,gz+(t.hercules?1.03:.38),-gy-.7*dy);
          const aim=new THREE.Vector3(-3.55*dx-.8*dy,t.hercules?.51:1.16,3.55*dy-.8*dx);
          const rate=1-Math.exp(-Math.max(0,snap.simTimeSec-lastFollowSec)*5);
          lastFollowSec=snap.simTimeSec;
          refs.controls.target.copy(look);
          refs.camera.position.copy(look).add(offset.lerp(aim,rate));
        } else if (mode === 'follow' && snap.status === 'running') {
          const desiredTarget = new THREE.Vector3(gx, gz + (t.isSmall3dgs ? 0.28 : 0.45), -gy);
          const delta = desiredTarget.clone().sub(refs.controls.target);
          refs.controls.target.lerp(desiredTarget, 0.14);
          refs.camera.position.addScaledVector(delta, 0.14);
        } else if (mode === 'fpv') {
          updateFpvCamera(refs);
        }

        if (goalPt) {
          const worldGoalAng = Math.atan2(goalPt[1] - gy, goalPt[0] - gx);
          let rel = worldGoalAng - gyaw;
          while (rel > Math.PI) rel -= Math.PI * 2;
          while (rel < -Math.PI) rel += Math.PI * 2;
          setGoalBearingRad(rel);
        } else {
          setGoalBearingRad(null);
        }

        setHudSnap({ ...snap });
      };

      const unsub = simRuntimeStore.subscribeFrame(updateSceneFromEngine);

      // Strictly read-only visualization camera pose hook (zero impact on SLAM/controller/physics)
      // Used for exact holdout-frame / +1.5m lateral visual comparison captures in headless Chromium.
      const setHerculesCameraView = (opts: {
        posEnu: [number, number, number];
        lookAtEnu: [number, number, number];
        upEnu?: [number, number, number];
        fovDeg?: number;
        hfovDeg?: number;
        hideOverlays?: boolean;
      }): boolean => {
        const refs = sceneRefs.current;
        if (!refs) return false;
        const [px, py, pz] = opts.posEnu;
        const [lx, ly, lz] = opts.lookAtEnu;
        const [ux, uy, uz] = opts.upEnu ?? [0, 0, 1];
        cameraModeRef.current = 'overview';
        setCameraMode('overview');
        refs.controls.maxPolarAngle = Math.PI;
        refs.controls.minDistance = 0.05;
        if (typeof opts.hfovDeg === 'number' && Number.isFinite(opts.hfovDeg)) {
          const hRad = (opts.hfovDeg * Math.PI) / 180;
          const vRad = 2 * Math.atan(Math.tan(hRad * 0.5) / Math.max(0.1, refs.camera.aspect));
          refs.camera.fov = (vRad * 180) / Math.PI;
          refs.camera.updateProjectionMatrix();
        } else if (typeof opts.fovDeg === 'number' && Number.isFinite(opts.fovDeg)) {
          refs.camera.fov = opts.fovDeg;
          refs.camera.updateProjectionMatrix();
        }
        refs.controls.enabled = !opts.hideOverlays;
        refs.controls.target.set(lx, lz, -ly);
        refs.camera.position.set(px, pz, -py);
        refs.camera.up.set(ux, uz, -uy).normalize();
        refs.camera.lookAt(lx, lz, -ly);
        refs.camera.updateMatrixWorld(true);
        if (!opts.hideOverlays) {
          refs.controls.update();
        }
        if (typeof opts.hideOverlays === 'boolean') {
          const vis = !opts.hideOverlays;
          refs.robotAnchor.visible = vis;
          refs.slamGhost.visible = vis;
          refs.gtLine.visible = vis;
          refs.slamLine.visible = vis;
          refs.planLine.visible = vis;
          refs.startMarker.visible = vis;
          refs.goalBeacon.visible = vis;
          refs.rayPoints.visible = vis;
          refs.lidarCloudPoints.visible = vis;
          refs.lidarBeamLines.visible = vis;
          refs.rsiArcGroup.visible = vis;
          if (opts.hideOverlays) {
            lidarAssistRef.current = false;
            setLidarAssist(false);
            herculesDynamicRef.current = false;
            setHerculesDynamic(false);
          }
        }
        if (hercules) {
          hercules.update(
            performance.now() / 1000,
            {
              showVisual: herculesVisualRef.current,
              showCollision: herculesCollisionRef.current,
              showDynamic: herculesDynamicRef.current,
              showLwir: herculesLwirRef.current,
            },
            container.clientHeight || 720,
            undefined,
            undefined
          );
        }
        renderer.render(scene, camera);
        return true;
      };
      (window as unknown as Record<string, unknown>).__herculesSetCameraView = setHerculesCameraView;
      simRuntimeStore.setCameraHandler((mode) => {
        bindReplay.current=false;setTracking(false);
        miamiBindRef.current=false;setMiamiTracking(false);
        setCameraMode(mode);
        if (mode === 'fpv') {
          setLidarAssist(true);
          lidarAssistRef.current = true;
        }
        const engine = simRuntimeStore.engine;
        const refs = sceneRefs.current;
        if (!engine || !refs) return;
        refs.controls.enabled = true;
        refs.camera.up.set(0, 1, 0);
        refs.controls.maxPolarAngle = Math.PI * .485;
        const t = refs.activeTerrain;
        const [gx, gy, gz] = engine.getSnapshot().poseGt;
        if (mode === 'overview') {
          if (refs.camera.fov !== 48) {
            refs.camera.fov = 48;
            refs.camera.updateProjectionMatrix();
          }
          const cx = 0.5 * (t.minX + t.maxX);
          const cy = 0.5 * (t.minY + t.maxY);
          const cz = 0.5 * (t.minZ + t.maxZ);
          const span = Math.max(t.maxX - t.minX, t.maxY - t.minY);
          const dist = t.drive?Math.min(3700,Math.max(1260,1390/refs.camera.aspect)):t.miami || t.hercules ? span * 0.65 : t.isSmall3dgs ? span * 0.85 : 560;
          refs.camera.position.set(cx, cz + dist, -cy + (t.drive?dist*.1:dist));
          refs.controls.target.set(cx, cz, -cy);
          refs.controls.update();
        } else if (mode === 'tactical') {
          if (refs.camera.fov !== 48) {
            refs.camera.fov = 48;
            refs.camera.updateProjectionMatrix();
          }
          const hOff = t.isSmall3dgs ? 12 : 75;
          const zOff = t.isSmall3dgs ? 2.5 : 10;
          refs.camera.position.set(gx, gz + hOff, -gy + zOff);
          refs.controls.target.set(gx, gz, -gy);
          refs.controls.update();
        } else if (mode === 'follow') {
          frameFollowCamera(refs, gx, gy, gz);
        } else if (mode === 'fpv') {
          updateFpvCamera(refs);
        }
      });

      let lastLidarTickMs = 0;
      const animate = () => {
        rafId = requestAnimationFrame(animate);
        const nowMs = performance.now();
        const refs = sceneRefs.current;
        const engine = simRuntimeStore.engine;

        if (refs && engine) {
          const snap = engine.getSnapshot();
          const t = refs.activeTerrain;
          if (snap.status !== 'running') {
            refs.activeRig?.updateGait(0, 0, nowMs / 1000);
            if(t.hercules||forest)refs.activeRig?.plantFeet?.(t,refs.robotAnchor,0,snap.simTimeSec);
          }
          if (cameraModeRef.current === 'fpv') {
            updateFpvCamera(refs);
          }

          if (lidarAssistRef.current && !bindReplay.current && !miamiBindRef.current) {
            if (nowMs - lastLidarTickMs >= 70) {
              lastLidarTickMs = nowMs;
              const mount = refs.activeRig?.lidarMountLocal ?? [0.18, 0.425, 0];
              refs.robotAnchor.updateMatrixWorld(true);
              lidarOriginWorld.set(mount[0], mount[1], mount[2]).applyMatrix4(refs.robotAnchor.matrixWorld);
              const out = engine.getLidarFrame() ?? refs.lidarScanner.scanTick(
                t,
                snap,
                [lidarOriginWorld.x, -lidarOriginWorld.z, lidarOriginWorld.y],
                snap.poseGt[3],
                nowMs / 1000
              );
              if (out.cloudCount > 0) {
                refs.lidarCloudPoints.geometry.setAttribute(
                  'position',
                  new THREE.BufferAttribute(out.cloudPositions, 3)
                );
                refs.lidarCloudPoints.geometry.setAttribute(
                  'color',
                  new THREE.BufferAttribute(out.cloudColors, 3)
                );
                refs.lidarCloudPoints.geometry.computeBoundingSphere();
                refs.lidarCloudPoints.visible = true;
              } else {
                refs.lidarCloudPoints.visible = false;
              }
              if (out.beamVertexCount > 0) {
                refs.lidarBeamLines.geometry.setAttribute(
                  'position',
                  new THREE.BufferAttribute(out.beamPositions, 3)
                );
                refs.lidarBeamLines.geometry.setAttribute(
                  'color',
                  new THREE.BufferAttribute(out.beamColors, 3)
                );
                refs.lidarBeamLines.geometry.computeBoundingSphere();
                refs.lidarBeamLines.visible = true;
              } else {
                refs.lidarBeamLines.visible = false;
              }
              setLidarHudFrame(out);
            }
          } else {
            refs.lidarCloudPoints.visible = false;
            refs.lidarBeamLines.visible = false;
          }
        }

        if (controls.enabled) controls.update();
        if(refs && engine){
          const t=refs.activeTerrain;
          const nearStation=forest && cameraModeRef.current==='overview' &&
            Math.abs(controls.target.x-stationX)<54 && Math.abs(controls.target.z+stationY)<41;
          const [x,y,z]=engine.getSnapshot().poseGt;
          const target=sun.target.position;
          if(nearStation) target.copy(controls.target);
          else target.set(x,z,-y);
          const extent=nearStation ? Math.min(64,Math.max(14,camera.position.distanceTo(target)*.68)) : t.isSmall3dgs?16:42;
          const sc=sun.shadow.camera;
          if(sc.right!==extent){
            sc.left=sc.bottom=-extent;
            sc.right=sc.top=extent;
            sc.updateProjectionMatrix();
          }
          const d=nearStation ? 61 : t.isSmall3dgs ? 12 : 34;
          sun.position.set(target.x+d,target.y+d*1.42,target.z+d*.75);
          sun.target.updateMatrixWorld();
        }
        if(drive){
          const video=replay.current;
          const time=video?.currentTime??0;
          const p=drive.update(time,fillDrive.current);
          if(travelDot.current){
            travelDot.current.setAttribute('cx',String(p.x));
            travelDot.current.setAttribute('cy',String(-p.y));
          }
          if(replayReadout.current){
            const info=Math.round(p.s)+' m · '+p.speed.toFixed(1)+' km/h';
            if(replayReadout.current.textContent!==info)replayReadout.current.textContent=info;
          }
          if(bindReplay.current){
            const x=Math.cos(p.yaw),y=Math.sin(p.yaw);
            camera.position.set(p.x-10*x,8.5,-p.y+10*y);
            controls.target.set(p.x+7*x,1.35,-p.y-7*y);
            if (controls.enabled) controls.update();
          }
        }
        if (miami) {
          const video = miamiReplayRef.current;
          const time = video?.currentTime ?? 0;
          const p = miami.update(
            time,
            {
              showVisual: miamiVisualRef.current,
              showCollision: miamiCollisionRef.current,
              showDynamic: miamiDynamicRef.current,
            },
            container.clientHeight || 720
          );
          if (miamiDotRef.current) {
            miamiDotRef.current.setAttribute('cx', String(p.x));
            miamiDotRef.current.setAttribute('cy', String(-p.y));
          }
          if (miamiReadoutRef.current) {
            const info = `${p.t_sec.toFixed(1)}s · ${Math.round(p.s_m)} m · ${(p.speed_mps * 3.6).toFixed(1)} km/h`;
            if (miamiReadoutRef.current.textContent !== info) miamiReadoutRef.current.textContent = info;
          }
          if (miamiBindRef.current) {
            const x = Math.cos(p.yaw), y = Math.sin(p.yaw);
            camera.position.set(p.x - 10 * x, p.z + 5.8, -p.y + 10 * y);
            controls.target.set(p.x + 8 * x, p.z + 1.2, -p.y - 8 * y);
            if (controls.enabled) controls.update();
          }
        }
        if (hercules) {
          const snapH = engine?.getSnapshot();
          const focusX=snapH?.poseGt[0];
          const focusZ=snapH ? -snapH.poseGt[1] : undefined;
          hercules.update(
            nowMs / 1000,
            {
              showVisual: herculesVisualRef.current,
              showCollision: herculesCollisionRef.current,
              showDynamic: herculesDynamicRef.current,
              showLwir: herculesLwirRef.current,
            },
            container.clientHeight || 720,
            focusX,
            focusZ
          );
        }
        if(forest&&engine){
          const [x,y,z]=engine.getSnapshot().poseGt;
          if(scene.fog instanceof THREE.FogExp2){
            scene.fog.density=.0034/(1+Math.max(0,camera.position.y-z-55)*.012);
          }
          forest.update(camera,x,y,true);
        }
        if (forest && lodRef.current) {
          const {near,mid,far,cover}=forest.stats;
          const text = '近 '+near+' · 中 '+mid+' · 远 '+far+' · 草区 '+cover;
          if (lodRef.current.textContent !== text) lodRef.current.textContent=text;
        }
        renderer.render(scene, camera);
      };
      animate();
      updateSceneFromEngine();

      return () => {
        cancelAnimationFrame(rafId);
        unsub();
        delete (window as unknown as Record<string, unknown>).__herculesSetCameraView;
        resizeObs.disconnect();
        renderer.domElement.removeEventListener('pointerdown', handlePointerDown);
        controls.dispose();
        lidarCloudPoints.geometry.dispose();
        (lidarCloudPoints.material as THREE.Material).dispose();
        lidarBeamLines.geometry.dispose();
        (lidarBeamLines.material as THREE.Material).dispose();
        while (rsiArcGroup.children.length > 0) {
          const child = rsiArcGroup.children[0] as THREE.Line;
          child.geometry?.dispose();
          (child.material as THREE.Material | undefined)?.dispose();
          rsiArcGroup.remove(child);
        }
        simRuntimeStore.setCameraHandler(null);
        sceneRefs.current?.disposeWorld();
        diffTex.dispose();
        normTex.dispose();
        roughTex.dispose();
        pmrem.dispose();
        renderer.dispose();
      };
    }, []);

    const switchCamera = (mode: CameraMode) => {
      setCameraMode(mode);
      simRuntimeStore.triggerCameraMode(mode);
    };

    const statusBadge = useMemo(() => {
      const st = hudSnap?.status || props.simStatus;
      const out = hudSnap?.outcome ?? (props.outcome as string | undefined);
      const contacts = hudSnap?.contactEventCount ?? (props.contactEventCount ?? 0);
      if (st === 'running') {
        return contacts > 0
          ? { label: `运行中 (已发生接触 ${contacts} 次)`, cls: 'badge-paused' }
          : { label: 'RSI 导航运行中', cls: 'badge-running' };
      }
      if (st === 'arrived') {
        return out === 'arrived_with_contact' || contacts > 0
          ? { label: '发生接触后抵达 (非安全成功)', cls: 'badge-paused' }
          : { label: '无碰撞安全抵达', cls: 'badge-arrived' };
      }
      if (st === 'stopped_blocked') return { label: '通行受阻停靠', cls: 'badge-paused' };
      if (st === 'timeout') return { label: '预算超时未达', cls: 'badge-paused' };
      if (st === 'paused') return { label: '已暂停', cls: 'badge-paused' };
      return { label: '就绪', cls: 'badge-ready' };
    }, [hudSnap?.status, hudSnap?.outcome, hudSnap?.contactEventCount, props.simStatus, props.outcome, props.contactEventCount]);

    return (
      <div className="viewport-shell">
        <div className="viewport-hud-top">
          <div className="hud-pills">
            <span className={`hud-status ${statusBadge.cls}`}>{statusBadge.label}</span>
            {(hudSnap?.status === 'stopped_blocked' ||
              hudSnap?.outcome === 'arrived_with_contact' ||
              (hudSnap?.contactEventCount ?? 0) > 0) && (
              <span className="hud-chip" role="status">
                {hudSnap?.statusMessage || props.statusMessage}
              </span>
            )}
            <span className="hud-chip">
              <MapPin size={13} /> {sceneInfo.shortName}
            </span>
            <span className="hud-chip">
              <Compass size={13} /> {robotInfo.shortName}
            </span>
            <span className="hud-chip">
              <Crosshair size={13} /> {hudSnap?.liveSource ? (hudSnap.liveSource === 'replay' ? '只读自检回放' : 'WS 外部实流') : slamInfo.shortName}
            </span>
            <span className="hud-chip">
              <Layers size={13} /> {mappingInfo.shortName}
            </span>
            <span
              className={`hud-chip ${rsiNavEnabled ? 'rsi-nav-active' : 'muted'}`}
              title={
                rsiNavEnabled
                  ? `FieldHarness RSI 底层导航内核 · ${rsiNavInfo.name}`
                  : 'RSI 底层导航模块已关闭，使用默认基线 A*'
              }
            >
              <Cpu size={13} />
              {rsiNavEnabled
                ? `${rsiNavInfo.shortName} · ${(hudSnap?.rsiNavState?.regime || 'regime:open').replace('regime:', '')} → ${formatBackendLabel(
                    hudSnap?.rsiNavState?.activeBackend ?? rsiNavInfo.defaultBackend
                  )}${hudSnap?.rsiNavState?.policySource === 'python_export' ? ' · Py策略' : ''}`
                : '底层: 基线 A*'}
            </span>
            <span className="hud-chip muted">
              策略: {props.activePolicyVersion || hudSnap?.activePolicyVersion || 'v0'}
            </span>
            {sceneId.startsWith('wild_') && <span className="hud-chip" ref={lodRef} title="当前提交的实例数，含相机附近的投影物体" />}
            {assetError && <span role="alert" className="hud-chip">{assetError}</span>}
            {loadingModel && (
              <span className="hud-chip">正在加载 {loadingModel} 精细模型...</span>
            )}
          </div>

          <div className="camera-toolbar">
            {(sceneId==='highlands_1km'||sceneId.startsWith('wild_'))&&<HighlandsGoal key={sceneId}/>}
            {!sceneId.startsWith('ashara_')&&<LocalLayers key={sceneId}/>}
            {sceneId.startsWith('wild_') && <details className="trail-views"><summary className="cam-btn">变电站镜头 ▾</summary><div>{[
              {label:'变电站 · '+(sceneId==='wild_A'?'双主变':sceneId==='wild_B'?'三主变':'检修库'),eye:[39,-76,72],aim:[0,0,2]},
              {label:'主变近景',eye:[-16.5,-15.49,3.05],aim:[-18,-9.4,3.45]},
              {label:'钢架仰视',eye:[-23,-4.75,2.15],aim:[-17,1,4.42]},
            ].map(({label,eye,aim})=><button key={label} className="cam-btn" onClick={ev=>{
              ev.currentTarget.closest('details')?.removeAttribute('open');
              const refs=sceneRefs.current;
              if(!refs)return;
              switchCamera('overview');
              if(eye[2]<aim[2]){
                refs.controls.maxPolarAngle=Math.PI*.61;
                refs.camera.fov=eye[2]===3.05?64:51;
                refs.camera.updateProjectionMatrix();
              }
              const h=sampleTerrainHeight(refs.activeTerrain,stationX,stationY)-.025;
              refs.controls.target.set(stationX+aim[0],h+aim[2],-stationY-aim[1]);
              refs.camera.position.set(stationX+eye[0],h+eye[2],-stationY-eye[1]);
              refs.controls.update();
            }}>{label}</button>)}</div></details>}
            {sceneId === 'ashara_miami' && <a className="cam-btn" style={{textDecoration:'none'}} href="/assets/ashara-miami/compare.html" target="_blank" rel="noopener noreferrer">三路消融对照 ↗</a>}
            {sceneId.startsWith('wild_') && <a className="cam-btn" style={{textDecoration:'none'}} href="/assets/highlands/compare.html" target="_blank" rel="noopener noreferrer">Blender 原图对照 ↗</a>}
            {(
              [
                ['follow', '跟随机器人'],
                ['tactical', '俯视战术'],
                ['overview', '全局视角'],
                ['fpv', '第一视角'],
              ] as Array<[CameraMode, string]>
            ).map(([m, label]) => (
              <button
                key={m}
                type="button"
                className={`cam-btn ${cameraMode === m ? 'active' : ''}`}
                onClick={() => switchCamera(m)}
              >
                <Eye size={12} /> {label}
              </button>
            ))}
            <button
              type="button"
              className={`cam-btn ${lidarAssist ? 'lidar-active' : ''}`}
              onClick={() => setLidarAssist((v) => !v)}
            >
              <Radio size={12} /> 雷达头辅助
            </button>
          </div>
        </div>

        {sceneId==='ashara_drive' && <div className="drive-replay">
          <div><strong>ASHARA　/　05:00</strong><span ref={replayReadout}/></div>
          <video ref={replay} controls muted playsInline autoPlay={new URLSearchParams(location.search).get('scene')==='ashara_drive'} preload="auto" src="/assets/ashara-drive/replay.mp4"
            onPlay={()=>{
              simRuntimeStore.triggerCameraMode('overview');
              bindReplay.current=true;setTracking(true);
            }}/>
          <div>
            <button className={'cam-btn'+(tracking?' active':'')} onClick={()=>{
              if(bindReplay.current){bindReplay.current=false;setTracking(false);return}
              simRuntimeStore.triggerCameraMode('overview');
              bindReplay.current=true;setTracking(true);
            }}>{tracking?'自由观察':'跟随录像'}</button>
            <button className="cam-btn" onClick={()=>{fillDrive.current=!fillDrive.current;setFilled(fillDrive.current)}}>{filled?'隐藏补面':'显示补面'}</button>
          </div>
          <small>06:40–11:40 · 6 fps 回放 · 路面展平</small>
          <svg className="drive-track" viewBox="-590 -465 1180 930" aria-label="估算路线，点击轨迹跳转录像" onClick={e=>{
            const inv=e.currentTarget.getScreenCTM()?.inverse();
            if(!track||!inv||!replay.current)return;
            const pick=new DOMPoint(e.clientX,e.clientY).matrixTransform(inv);
            let closest=Infinity,sec=0;
            for(let i=0;i<track.length;i+=5){
              const distance=Math.hypot(pick.x-track[i],pick.y+track[i+1]);
              if(distance<closest){closest=distance;sec=i/25}
            }
            replay.current.currentTime=sec;
            if(!bindReplay.current)simRuntimeStore.triggerCameraMode('overview');
            bindReplay.current=true;setTracking(true);
          }}>
            <title>点击轨迹跳转到对应画面</title>
            <polyline points={routeLine} fill="none" stroke="#59d2c7" strokeWidth="14" strokeLinejoin="round"/>
            <circle ref={travelDot} r="42" fill="#ffb454" stroke="#fff" strokeWidth="10"/>
          </svg>
        </div>}
        {sceneId === 'ashara_miami' && <div className="drive-replay miami-replay">
          <div><strong>ASHARA MIAMI / 29.6s</strong><span ref={miamiReadoutRef} /></div>
          <video ref={miamiReplayRef} controls muted playsInline autoPlay={new URLSearchParams(location.search).get('scene') === 'ashara_miami'} preload="auto" src="/assets/ashara-miami/replay.mp4"
            onPlay={() => {
              simRuntimeStore.triggerCameraMode('overview');
              miamiBindRef.current = true;
              setMiamiTracking(true);
            }} />
          <div>
            <button type="button" className={'cam-btn' + (miamiTracking ? ' active' : '')} onClick={() => {
              if (miamiBindRef.current) { miamiBindRef.current = false; setMiamiTracking(false); return; }
              simRuntimeStore.triggerCameraMode('overview');
              miamiBindRef.current = true; setMiamiTracking(true);
            }}>{miamiTracking ? '自由漫游' : '跟随录像'}</button>
            <button type="button" className={'cam-btn' + (miamiVisual ? ' active' : '')} onClick={() => {
              miamiVisualRef.current = !miamiVisualRef.current;
              setMiamiVisual(miamiVisualRef.current);
            }}>{miamiVisual ? '视觉高斯:开' : '视觉高斯:关'}</button>
            <button type="button" className={'cam-btn' + (miamiCollision ? ' active' : '')} onClick={() => {
              miamiCollisionRef.current = !miamiCollisionRef.current;
              setMiamiCollision(miamiCollisionRef.current);
            }}>{miamiCollision ? 'TSDF碰撞:开' : 'TSDF碰撞:关'}</button>
            <button type="button" className={'cam-btn' + (miamiDynamic ? ' active' : '')} onClick={() => {
              miamiDynamicRef.current = !miamiDynamicRef.current;
              setMiamiDynamic(miamiDynamicRef.current);
            }}>{miamiDynamic ? '动态目标:开' : '动态目标:关'}</button>
          </div>
          <small>7路环视 · 149双目 · 297雷达 · MVS+2DGS+SHARP 三路融合</small>
          <svg className="drive-track" viewBox={miamiTrackInfo.viewBox} aria-label="Miami 实测轨迹，点击跳转" onClick={e => {
            const inv = e.currentTarget.getScreenCTM()?.inverse();
            if (!miamiTraj || !inv || !miamiReplayRef.current) return;
            const pick = new DOMPoint(e.clientX, e.clientY).matrixTransform(inv);
            let closest = Infinity, sec = 0;
            for (const p of miamiTraj) {
              const dist = Math.hypot(pick.x - p.x, pick.y + p.y);
              if (dist < closest) { closest = dist; sec = p.t_sec; }
            }
            miamiReplayRef.current.currentTime = sec;
            if (!miamiBindRef.current) simRuntimeStore.triggerCameraMode('overview');
            miamiBindRef.current = true; setMiamiTracking(true);
          }}>
            <title>点击轨迹跳转到对应画面</title>
            <polyline points={miamiTrackInfo.points} fill="none" stroke="#38bdf8" strokeWidth="3.2" strokeLinejoin="round" />
            <circle ref={miamiDotRef} r="5.5" fill="#ffb454" stroke="#fff" strokeWidth="1.5" />
          </svg>
        </div>}
        {sceneId === 'hercules_outdoor' && (
          <div className="drive-replay hercules-panel" role="region" aria-label="HERCULES 多模态实景图层控制">
            <div>
              <strong>{densePreview?'HERCULES × Highlands V6':'HERCULES · V5'}</strong>
              <a style={{color:'#91deff',marginLeft:8}} href={(()=>{const link=new URL(location.href);link.searchParams.set('scene','hercules_outdoor');link.searchParams.set('model',densePreview?'v5':'highlands');return link.href})()} title="重新加载本路线并切换外观">{densePreview?'查看原版':'预览 V6'}</a>
              <span>
                {simRuntimeStore.terrain?.hercules?.meta.capture_source ?? 'hercules_outdoor'} · 只读流 (HW:{String(HERCULES_HARDWARE_OUTPUT_ENABLED)})
              </span>
            </div>
            <div className="hercules-layer-grid">
              <button
                type="button"
                className={'cam-btn' + (herculesVisual ? ' active' : '')}
                onClick={() => {
                  herculesVisualRef.current = !herculesVisualRef.current;
                  setHerculesVisual(herculesVisualRef.current);
                }}
              >
                {densePreview?'V6 针叶林与草地':'V5 网格树木与草地'}
              </button>
              <button
                type="button"
                className={'cam-btn' + (herculesCollision ? ' active' : '')}
                onClick={() => {
                  herculesCollisionRef.current = !herculesCollisionRef.current;
                  setHerculesCollision(herculesCollisionRef.current);
                }}
              >
                TSDF 物理碰撞层
              </button>
              <button
                type="button"
                className={'cam-btn' + (herculesDynamic ? ' active' : '')}
                onClick={() => {
                  herculesDynamicRef.current = !herculesDynamicRef.current;
                  setHerculesDynamic(herculesDynamicRef.current);
                }}
              >
                动态智能体轨迹层
              </button>
              <button
                type="button"
                className={'cam-btn' + (herculesLwir ? ' active' : '')}
                onClick={() => {
                  herculesLwirRef.current = !herculesLwirRef.current;
                  setHerculesLwir(herculesLwirRef.current);
                }}
              >
                LWIR 模拟热成像预览层
              </button>
            </div>
            {herculesLwir && herculesLwirImgOk && simRuntimeStore.terrain?.hercules?.meta.lwir_available_in_hf_dataset === true && simRuntimeStore.terrain.hercules.meta.textures?.lwirPreview && (
              <img
                className="hercules-lwir-preview"
                src={`${simRuntimeStore.terrain?.hercules?.baseUrl ?? '/assets/hercules-outdoor/'}${simRuntimeStore.terrain.hercules.meta.textures.lwirPreview}`}
                alt="HERCULES LWIR 热成像预览"
                onError={() => setHerculesLwirImgOk(false)}
              />
            )}
            {herculesLwir && (!herculesLwirImgOk || simRuntimeStore.terrain?.hercules?.meta.lwir_available_in_hf_dataset !== true || !simRuntimeStore.terrain.hercules.meta.textures?.lwirPreview) && (
              <small style={{ color: '#fbbf24' }}>
                LWIR 热成像预览着色器已启用 (HF 静态集不含原生 LWIR 通道，实时流支持 LWIR 帧)
              </small>
            )}
            <small>
              {densePreview?'166 棵图内树 · 64 棵外围树 · 模拟外观':'V5 · 树木实例与弯曲草叶'} · 源数据 ·{' '}
              {(simRuntimeStore.terrain?.hercules?.meta.gaussians_count ?? 0).toLocaleString()}{' '}
              {simRuntimeStore.terrain?.hercules?.gaussiansFormat === 'surfel_2d_aniso_v2'
                ? '2D surfels'
                : 'splats'}{' '}
              · {simRuntimeStore.terrain?.obstacles.length ?? 0} 物理障碍
              {simRuntimeStore.terrain?.herculesIntegrity?.mismatch25cmPct !== undefined
                ? ` · 25cm/12.5cm 误差 ${simRuntimeStore.terrain.herculesIntegrity.mismatch25cmPct.toFixed(1)}%/${(simRuntimeStore.terrain.herculesIntegrity.mismatch12_5cmPct ?? 0).toFixed(1)}%`
                : ''}
            </small>
          </div>
        )}
        <div ref={containerRef} className="webgl-canvas-host" />

        <LidarFpvHud
          visible={lidarAssist && !tracking && !miamiTracking}
          isFpv={cameraMode === 'fpv'}
          frame={lidarHudFrame}
          goalBearingRad={goalBearingRad}
          robotName={robotInfo.shortName}
          sceneIsSmall={sceneInfo.isSmall3dgs}
        />

        <div className="viewport-hud-bottom">
          <div className="legend-row">
            <span className="legend-item">
              <i className="dot gt" /> 真值轨迹 (GT)
            </span>
            <span className="legend-item">
              <i className="dot slam" /> SLAM 估计轨迹
            </span>
            <span className="legend-item">
              <i className="dot plan" /> 规划路径
            </span>
            <span className="legend-item">
              <i className="dot goal" /> 目标信标
            </span>
            <span className="legend-item hint">
              <Mountain size={12} /> {sceneId==='ashara_drive'?'橙色为录像位置 · 青线为估算轨迹':sceneId==='ashara_miami'?'橙色为实拍车位 · 可切换高斯视觉层 / TSDF碰撞层 / 动态目标':sceneId==='hercules_outdoor'?'拖拽自由漫游 · 滚轮缩放 · Shift+点击设目标 · 左下角切换 V5 网格/TSDF/动态/LWIR 图层':'拖拽旋转 · 滚轮缩放 · Shift+点击地面自定义目标'}
            </span>
          </div>
          {hudSnap && (
            <div className="coord-readout">
              <span>
                GT ({hudSnap.poseGt[0].toFixed(1)}, {hudSnap.poseGt[1].toFixed(1)},{' '}
                {hudSnap.poseGt[2].toFixed(2)} m)
              </span>
              <span>剩余 {hudSnap.remainingDistM.toFixed(1)} m</span>
              {simRuntimeStore.engine?.getConfig().customGoal&&<span>选点 {hudSnap.optimalDistanceM.toFixed(1)} m · 已走 {hudSnap.pathLengthM.toFixed(1)} m · 接触 {hudSnap.contactEventCount}</span>}
              <span>
                {sceneInfo.shortName} ·{' '}
                {(sceneId === 'hercules_outdoor' && simRuntimeStore.terrain
                  ? simRuntimeStore.terrain.maxX - simRuntimeStore.terrain.minX
                  : sceneInfo.extentM[0]
                ).toFixed(1)}
                ×
                {(sceneId === 'hercules_outdoor' && simRuntimeStore.terrain
                  ? simRuntimeStore.terrain.maxY - simRuntimeStore.terrain.minY
                  : sceneInfo.extentM[1]
                ).toFixed(1)}{' '}
                m ·{' '}
                {simRuntimeStore.terrain
                  ? simRuntimeStore.terrain.obstacles.filter(o=>o.collidable).length
                  : sceneInfo.obstacleCount}{' '}
                物理障碍体
              </span>
            </div>
          )}
        </div>
      </div>
    );
  }
);
