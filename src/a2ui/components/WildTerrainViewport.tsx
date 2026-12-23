import {skipAgentDraw} from '../../kosmo/agent'
import {stats as perfHD} from '../../kosmo/tiles'
import { mountWalk, solidMode, walkMode, kosmoUrl, solidUrl, walkUrl } from '../../sim/solidWalk';
import {driveLayer} from '../../sim/drive';
import {
  INDOOR_SCAN_IDS,
  INDOOR_SCAN_LABELS,
  indoorScanLayer,
  isIndoorScanSceneId,
  resolveDefaultIndoorVisualMode,
  type IndoorVisualMode,
} from '../../sim/indoorScan';
import {miamiLayer} from '../../sim/miami';
import {stationX,stationY} from '../../sim/station';
import { highlandsLayer } from '../../sim/highlands';
import {
  getDefaultLightingForScene,
  LIGHTING_PRESET_ORDER,
  LIGHTING_PRESETS,
  type LightingPresetId,
} from '../../sim/lightingPresets';
import { waterLayer } from '../../sim/water';
import { useEffect, useMemo, useRef, useState } from 'react';
import { createComponentImplementation } from '@a2ui/react';
import { CommonSchemas } from '@a2ui/web_core/v1_0';
import { z } from 'zod';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { Eye, Compass, Mountain, Crosshair, Layers, MapPin, Radio, Cpu, Sun } from 'lucide-react';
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
    new THREE.CylinderGeometry(0.04, 0.16, 0.72, 16, 1, true),
    new THREE.MeshBasicMaterial({
      color: 0xf43f5e,
      transparent: true,
      opacity: 0.22,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  beam.name = 'goalBeam';
  beam.position.y = 0.36;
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
  gtPath: Array<[number, number, number]>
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
  const obsRadius = isSmall3dgs ? 4.5 : 26;

  const sampledObsPts: Array<[number, number]> = [];
  if (mappingId === 'coremem_dual') {
    const stride = isSmall3dgs ? 1 : 2;
    for (let i = 0; i < gtPath.length; i += stride) {
      sampledObsPts.push([gtPath[i][0], gtPath[i][1]]);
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
    const indoorModeRef = useRef<IndoorVisualMode>('3dgs');
    const indoorTrajRef = useRef(true);
    const indoorObsRef = useRef(false);
    const indoorCeilClipRef = useRef(true);
    const indoorCeilZRef = useRef(2.4);
    const indoorPointScaleRef = useRef(1.0);
    const indoorScrubRef = useRef(0);
    const indoorFollowRef = useRef(false);
    const indoorPlayingRef = useRef(false);
    const indoorDotRef = useRef<SVGCircleElement>(null);
    const indoorReadoutRef = useRef<HTMLSpanElement>(null);
    const [indoorMode, setIndoorMode] = useState<IndoorVisualMode>('3dgs');
    const [indoorTraj, setIndoorTraj] = useState(true);
    const [indoorObs, setIndoorObs] = useState(false);
    const [indoorCeilClip, setIndoorCeilClip] = useState(true);
    const [indoorCeilZ, setIndoorCeilZ] = useState(2.4);
    const [indoorPointScale, setIndoorPointScale] = useState(1.0);
    const [indoorFollow, setIndoorFollow] = useState(false);
    const [indoorPlaying, setIndoorPlaying] = useState(false);
    const [indoorScrubSec, setIndoorScrubSec] = useState(0);
    const [indoorExpanded, setIndoorExpanded] = useState<boolean>(
      () => ((props.sceneId as SceneId) || simRuntimeStore.terrain?.sceneId) !== 'indoor_kosmo1124'
    );
    const lodRef = useRef<HTMLSpanElement>(null);
    const containerRef = useRef<HTMLDivElement | null>(null);
    const [hudSnap, setHudSnap] = useState(() => simRuntimeStore.engine?.getSnapshot() ?? null);
    const [loadingModel, setLoadingModel] = useState<string | null>(null);
    const [cameraMode, setCameraMode] = useState<CameraMode>(
      (props.cameraMode as CameraMode) || 'follow'
    );
    const [lidarAssist, setLidarAssist] = useState(true);
    const [lidarHudFrame, setLidarHudFrame] = useState<LidarFrameOutput | null>(null);
    const [goalBearingRad, setGoalBearingRad] = useState<number | null>(null);
    const finishEnabled = useRef(new URLSearchParams(location.search).get('materials') === 'preview');
    const [finishState, setFinishState] = useState('off');
    const lastFinishState = useRef('off');
    const applyAtmosphereRef = useRef<(() => void) | null>(null);
    const cameraModeRef = useRef<CameraMode>(cameraMode);
    cameraModeRef.current = cameraMode;
    const lidarAssistRef = useRef(lidarAssist);
    lidarAssistRef.current = lidarAssist;

    const sceneId = (props.sceneId as SceneId) || simRuntimeStore.terrain?.sceneId || 'highlands_1km';
    const isKosmo1124Scene = sceneId === 'indoor_kosmo1124';
    const isHighlandsScene = sceneId.startsWith('wild_') || sceneId === 'highlands_1km';
    const [lightingPreset, setLightingPreset] = useState<LightingPresetId>(() =>
      getDefaultLightingForScene(sceneId)
    );
    const lightingPresetRef = useRef<LightingPresetId>(lightingPreset);
    lightingPresetRef.current = lightingPreset;
    useEffect(() => {
      const nextPreset = getDefaultLightingForScene(sceneId);
      lightingPresetRef.current = nextPreset;
      setLightingPreset(nextPreset);
    }, [sceneId]);
    useEffect(() => {
      setIndoorExpanded(sceneId !== 'indoor_kosmo1124');
    }, [sceneId]);
    const robotId = (props.robotId as RobotId) || 'go2';
    const slamId = (props.slamId as SlamId) || 'fast_livo2';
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
    const indoorData = isIndoorScanSceneId(sceneId) ? simRuntimeStore.terrain?.indoorScan : undefined;
    const indoorTrackInfo = useMemo(() => {
      const traj = indoorData?.trajectory;
      if (!traj?.length) return { points: '', viewBox: '-10 -10 20 20' };
      let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
      const pts: string[] = [];
      for (const p of traj) {
        const sx = p.x;
        const sy = -p.y;
        if (sx < minX) minX = sx;
        if (sx > maxX) maxX = sx;
        if (sy < minY) minY = sy;
        if (sy > maxY) maxY = sy;
        pts.push(`${sx.toFixed(2)},${sy.toFixed(2)}`);
      }
      const pad = Math.max(1.2, Math.max(maxX - minX, maxY - minY) * 0.12);
      return {
        points: pts.join(' '),
        viewBox: `${(minX - pad).toFixed(2)} ${(minY - pad).toFixed(2)} ${(Math.max(1, maxX - minX) + pad * 2).toFixed(2)} ${(Math.max(1, maxY - minY) + pad * 2).toFixed(2)}`,
      };
    }, [indoorData]);
    const robotInfo = ROBOT_PROFILES[robotId] || ROBOT_PROFILES.go2;
    const slamInfo = SLAM_PROFILES[slamId] || SLAM_PROFILES.fast_livo2;
    const mappingInfo = MAPPING_PROFILES[mappingId] || MAPPING_PROFILES['3dgs_physics'];

    const sceneRefs = useRef<{
      scene: THREE.Scene;
      camera: THREE.PerspectiveCamera;
      controls: OrbitControls;
      sun: THREE.DirectionalLight;
      fillLight: THREE.DirectionalLight;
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

      let lap=performance.now(),frames=0
      const reviewParams=new URLSearchParams(location.search)
      const local=location.protocol==='kosmo:'
      const renderer = new THREE.WebGLRenderer({
        preserveDrawingBuffer: reviewParams.get('measure')==='1',
        antialias: reviewParams.get("aa")!=="0",
        powerPreference: local?'low-power':'high-performance',
      });
      renderer.setPixelRatio(local ? (reviewParams.get("scale")==="half"?.5:1) : Math.min(window.devicePixelRatio, walkMode ? 1.35 : 2));
      renderer.setSize(container.clientWidth || 800, container.clientHeight || 600);
      renderer.shadowMap.enabled = !local;
      renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.05;
      renderer.localClippingEnabled = true;
      container.innerHTML = '';
      container.appendChild(renderer.domElement);

      const scene = new THREE.Scene();
      const pmrem = new THREE.PMREMGenerator(renderer);
      scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
      if(walkMode)scene.environmentIntensity=.52;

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
      sun.shadow.mapSize.set(local?1024:4096,local?1024:4096);
      sun.shadow.camera.near = 2;
      sun.shadow.camera.far = 280;
      sun.shadow.bias = -0.0006;
      sun.shadow.normalBias = 0.08;
      scene.add(sun);
      scene.add(sun.target);

      const fillLight = new THREE.DirectionalLight(0x88b4e6, 0.38);
      fillLight.castShadow = false;
      scene.add(fillLight);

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

      const loadRepeatTex = (url: string, isColor: boolean) => {
        const tex = texLoader.load(url);
        tex.wrapS = THREE.RepeatWrapping;
        tex.wrapT = THREE.RepeatWrapping;
        tex.anisotropy = maxAniso;
        if (isColor) tex.colorSpace = THREE.SRGBColorSpace;
        return tex;
      };
      const texBedrock = loadRepeatTex('/assets/highlands/ground_bedrock.png', true);
      const texGravel = loadRepeatTex('/assets/highlands/ground_gravel.png', true);
      const texMud = loadRepeatTex('/assets/highlands/ground_mud.png', true);
      const texLitter = loadRepeatTex('/assets/highlands/ground_litter.png', true);
      const texEarth = loadRepeatTex('/assets/highlands/ground_earth.png', true);

      const terrainShaderUniforms = {
        uTexBedrock: { value: texBedrock },
        uTexGravel: { value: texGravel },
        uTexMud: { value: texMud },
        uTexLitter: { value: texLitter },
        uTexEarth: { value: texEarth },
        uTime: { value: 0 },
        uSunDir: { value: new THREE.Vector3(1.45, 0.58, 0.55).normalize() },
        uSunColor: { value: new THREE.Color(0xffe2b0) },
      };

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
      let indoor:ReturnType<typeof indoorScanLayer>|undefined;
      let forest: ReturnType<typeof highlandsLayer> | undefined;
      let water: ReturnType<typeof waterLayer> | undefined;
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
        if (!t.isSmall3dgs && t.surfaceWeights && t.canopyDensity) {
          const nVerts = t.rows * t.cols;
          const splatArr = new Float32Array(nVerts * 4);
          const canopyArr = new Float32Array(nVerts);
          const earthArr = new Float32Array(nVerts);
          const ew = t.earthWeights;
          for (let r = 0; r < t.rows; r++) {
            const simR = t.rows - 1 - r;
            for (let c = 0; c < t.cols; c++) {
              const vIdx = r * t.cols + c;
              const sIdx = simR * t.cols + c;
              const sOff = sIdx * 4;
              const vOff = vIdx * 4;
              splatArr[vOff] = t.surfaceWeights[sOff];
              splatArr[vOff + 1] = t.surfaceWeights[sOff + 1];
              splatArr[vOff + 2] = t.surfaceWeights[sOff + 2];
              splatArr[vOff + 3] = t.surfaceWeights[sOff + 3];
              canopyArr[vIdx] = t.canopyDensity[sIdx];
              earthArr[vIdx] = ew ? ew[sIdx] : 0;
            }
          }
          terrainGeo.setAttribute('aSplat', new THREE.BufferAttribute(splatArr, 4));
          terrainGeo.setAttribute('aCanopy', new THREE.BufferAttribute(canopyArr, 1));
          terrainGeo.setAttribute('aEarth', new THREE.BufferAttribute(earthArr, 1));
        }
        terrainGeo.computeVertexNormals();
        disposableGeos.push(terrainGeo);

        let terrainMesh: THREE.Mesh;

        if (!t.isSmall3dgs) {
          const terrainMat = new THREE.MeshStandardMaterial({
            map: diffTex,
            normalMap: normTex,
            normalScale: new THREE.Vector2(0.88, 0.88),
            roughnessMap: roughTex,
            roughness: 0.92,
            metalness: 0.02,
            vertexColors: true,
          });
          if (t.surfaceWeights && t.canopyDensity && !t.drive && !t.miami) {
            terrainMat.customProgramCacheKey = () => 'wild-terrain-splat-cliff-v2';
            terrainMat.onBeforeCompile = (shader) => {
              shader.uniforms.uTexBedrock = terrainShaderUniforms.uTexBedrock;
              shader.uniforms.uTexGravel = terrainShaderUniforms.uTexGravel;
              shader.uniforms.uTexMud = terrainShaderUniforms.uTexMud;
              shader.uniforms.uTexLitter = terrainShaderUniforms.uTexLitter;
              shader.uniforms.uTexEarth = terrainShaderUniforms.uTexEarth;
              shader.uniforms.uTime = terrainShaderUniforms.uTime;
              shader.uniforms.uSunDir = terrainShaderUniforms.uSunDir;
              shader.uniforms.uSunColor = terrainShaderUniforms.uSunColor;

              shader.vertexShader =
                `attribute vec4 aSplat;
attribute float aCanopy;
attribute float aEarth;
varying vec4 vSplat;
varying float vCanopy;
varying float vEarth;
varying vec3 vSurfWorldPos;
varying vec3 vWorldNormal;
` +
                shader.vertexShader.replace(
                  '#include <worldpos_vertex>',
                  `#include <worldpos_vertex>
                  vSplat = aSplat;
                  vCanopy = aCanopy;
                  vEarth = aEarth;
                  vSurfWorldPos = (modelMatrix * vec4(transformed, 1.0)).xyz;
                  vWorldNormal = normalize(mat3(modelMatrix) * objectNormal);`
                );

              shader.fragmentShader =
                `uniform sampler2D uTexBedrock;
uniform sampler2D uTexGravel;
uniform sampler2D uTexMud;
uniform sampler2D uTexLitter;
uniform sampler2D uTexEarth;
uniform float uTime;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
varying vec4 vSplat;
varying float vCanopy;
varying float vEarth;
varying vec3 vSurfWorldPos;
varying vec3 vWorldNormal;
` +
                shader.fragmentShader
                  .replace(
                    '#include <map_fragment>',
                    `#include <map_fragment>
                    vec3 wp = vSurfWorldPos;
                    vec3 wn = normalize(vWorldNormal);
                    vec2 uvPlanar = wp.xz * 0.14;
                    vec2 uvWide = wp.xz * 0.036 + vec2(0.37, 0.71);

                    // Triplanar projection on sheer cliff walls (zero vertical UV stretching)
                    float steepWall = smoothstep(0.72, 0.36, abs(wn.y));
                    vec3 triW = pow(abs(wn), vec3(4.0));
                    triW /= max(triW.x + triW.y + triW.z, 0.0001);
                    vec3 rockPlanar = texture2D(uTexBedrock, uvPlanar * 0.85).rgb;
                    vec3 rockX = texture2D(uTexBedrock, wp.zy * 0.072).rgb;
                    vec3 rockY = texture2D(uTexBedrock, wp.xz * 0.072).rgb;
                    vec3 rockZ = texture2D(uTexBedrock, wp.xy * 0.072).rgb;
                    vec3 rockTri = rockX * triW.x + rockY * triW.y + rockZ * triW.z;
                    vec3 colRock = mix(rockPlanar, rockTri, steepWall);

                    // Horizontal geological strata & fractured crevices on cliff faces
                    float strataWave = 0.82 + 0.18 * sin(wp.y * 2.0 + sin(wp.x * 0.13 + wp.z * 0.13) * 2.2);
                    float crevice = 0.87 + 0.13 * sin(wp.y * 6.5 + wp.x * 0.4 - wp.z * 0.3);
                    colRock *= mix(1.0, strataWave * crevice, steepWall);

                    // Dual-scale bare earthen/clay slope texture (no visible tiling on 40m slopes)
                    vec3 earthFine = texture2D(uTexEarth, wp.xz * 0.095).rgb;
                    vec3 earthMacro = texture2D(uTexEarth, wp.xz * 0.028 + vec2(0.23, 0.59)).rgb;
                    vec3 colEarth = mix(earthFine, earthMacro, 0.38);

                    vec3 colGravel = texture2D(uTexGravel, uvPlanar * 1.15).rgb;
                    vec3 colMud = texture2D(uTexMud, uvPlanar * 1.25).rgb;
                    vec3 colLitter = texture2D(uTexLitter, uvPlanar * 1.1).rgb;

                    float wRockEff = max(vSplat.x, steepWall * 0.92);
                    float wGravel = vSplat.y;
                    float wMud = vSplat.z;
                    float wLitter = vSplat.w;
                    float wEarth = vEarth;
                    float wSum = wRockEff + wGravel + wMud + wLitter + wEarth;
                    float invS = wSum > 1.0 ? 1.0 / wSum : 1.0;
                    wRockEff *= invS; wGravel *= invS; wMud *= invS; wLitter *= invS; wEarth *= invS;
                    float wGrass = max(0.0, 1.0 - (wRockEff + wGravel + wMud + wLitter + wEarth));

                    // Slight macro tonal break on grass
                    float grassVar = 0.92 + 0.16 * (sin(uvWide.x * 9.0) * cos(uvWide.y * 9.0) * 0.5 + 0.5);
                    vec3 grassCol = diffuseColor.rgb * grassVar;
                    diffuseColor.rgb =
                      grassCol * wGrass +
                      colRock * wRockEff +
                      colGravel * wGravel +
                      colMud * wMud +
                      colLitter * wLitter +
                      colEarth * wEarth;`
                  )
                  .replace(
                    '#include <roughnessmap_fragment>',
                    `#include <roughnessmap_fragment>
                    float matRough =
                      0.88 * max(0.0, 1.0 - (vSplat.x + vSplat.y + vSplat.z + vSplat.w + vEarth)) +
                      0.76 * vSplat.x +
                      0.92 * vSplat.y +
                      0.26 * vSplat.z +
                      0.94 * vSplat.w +
                      0.87 * vEarth;
                    roughnessFactor = clamp(mix(roughnessFactor, matRough, 0.78), 0.18, 0.98);`
                  )
                  .replace(
                    '#include <opaque_fragment>',
                    `vec2 dappleUv = vSurfWorldPos.xz + uSunDir.xz * 4.5 + vec2(sin(uTime * 0.35 + vSurfWorldPos.z * 0.12) * 0.45, cos(uTime * 0.28 + vSurfWorldPos.x * 0.11) * 0.45);
                    float dapple = 0.5 + 0.5 * sin(dappleUv.x * 1.15 + sin(dappleUv.y * 0.85) * 1.6) * cos(dappleUv.y * 1.05 - cos(dappleUv.x * 0.75) * 1.4);
                    float canopyOcc = clamp(vCanopy, 0.0, 1.0);
                    float shadeMul = mix(1.0, 0.46 + 0.32 * dapple, canopyOcc * 0.86);
                    float sunPatch = smoothstep(0.68, 0.95, dapple) * canopyOcc * 0.16;
                    outgoingLight = outgoingLight * shadeMul + uSunColor * diffuseColor.rgb * sunPatch * 0.35;
                    #include <opaque_fragment>`
                  );
            };
          }
          disposableMats.push(terrainMat);
          terrainMesh = new THREE.Mesh(terrainGeo, terrainMat);
          terrainMesh.position.set(centerX, 0, -centerY);
          terrainMesh.receiveShadow = true;
          terrainMesh.castShadow = !t.drive && !t.miami;
          worldGroup.add(terrainMesh);

          if (t.hasWater && !t.drive && !t.miami) {
            water = waterLayer(t, worldGroup);
          }

          if(t.drive){
            drive=driveLayer(worldGroup,t.drive);
            terrainMesh.visible=false;
          } else if (t.miami) {
            miami = miamiLayer(worldGroup, t.miami);
            terrainMesh.visible = false;
          } else if (t.sceneId.startsWith('wild_') || t.sceneId === 'highlands_1km') {
            forest=highlandsLayer(t,worldGroup,terrainMat,()=>console.warn('Highlands 高精度资源未加载'));
          } else {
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
          if (t.indoorScan) {
            indoor = indoorScanLayer(worldGroup, t.indoorScan);
            const initMode: IndoorVisualMode = resolveDefaultIndoorVisualMode(t.indoorScan);
            indoorModeRef.current = initMode;
            setIndoorMode(initMode);
            const drawTrace = !(solidMode && t.sceneId === 'indoor_kosmo1124');
            indoorTrajRef.current = drawTrace;
            setIndoorTraj(drawTrace);
            indoorObsRef.current = false;
            setIndoorObs(false);
            indoorCeilClipRef.current = t.indoorScan.meta.default_ceiling_clip;
            setIndoorCeilClip(t.indoorScan.meta.default_ceiling_clip);
            indoorCeilZRef.current = t.indoorScan.meta.ceiling_clip_z;
            setIndoorCeilZ(t.indoorScan.meta.ceiling_clip_z);
            indoorPointScaleRef.current = 1.0;
            setIndoorPointScale(1.0);
            indoorScrubRef.current = 0;
            setIndoorScrubSec(0);
            indoorFollowRef.current = false;
            setIndoorFollow(false);
            indoorPlayingRef.current = false;
            setIndoorPlaying(false);
            terrainMesh.visible = false;
          } else {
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
        }

        // Adapt lights, controls & markers to scene scale
        const isKosmo1124 = t.sceneId === 'indoor_kosmo1124';
        const outdoorScan = Boolean(t.indoorScan?.meta.is_outdoor);
        const spanXY = Math.max(widthX, depthY);
        const dShadow = isKosmo1124
          ? 58
          : outdoorScan
            ? Math.min(64, Math.max(28, spanXY * 0.55))
            : t.isSmall3dgs ? 16 : 42;
        sun.shadow.camera.left = -dShadow;
        sun.shadow.camera.right = dShadow;
        sun.shadow.camera.top = dShadow;
        sun.shadow.camera.bottom = -dShadow;
        sun.shadow.camera.far = isKosmo1124
          ? 320
          : outdoorScan
            ? Math.max(260, Math.ceil(t.maxZ + 60) * 3)
            : 220;
        sun.shadow.bias = isKosmo1124 ? -0.0005 : outdoorScan || t.isSmall3dgs ? -0.0004 : -0.0006;
        sun.shadow.normalBias = isKosmo1124 ? 0.06 : outdoorScan || t.isSmall3dgs ? 0.025 : 0.08;
        sun.shadow.camera.updateProjectionMatrix();

        controls.minDistance = outdoorScan ? 1.5 : t.isSmall3dgs ? 0.8 : 2.2;
        controls.maxDistance = t.drive
          ? 4000
          : isKosmo1124
            ? Math.max(360, spanXY * 4.5)
            : t.indoorScan
              ? Math.max(75, spanXY * 2.8)
              : t.isSmall3dgs
                ? 65
                : 950;
        controls.maxPolarAngle = t.indoorScan ? (outdoorScan ? Math.PI * 0.495 : Math.PI * 0.62) : Math.PI * 0.485;
        camera.far=t.drive?6000:2400;camera.updateProjectionMatrix();

        const markerScale = t.isSmall3dgs ? 0.36 : 1.0;
        goalBeacon.scale.setScalar(markerScale);
        startMarker.scale.setScalar(markerScale);
        slamGhost.scale.setScalar(markerScale);
        (rayPoints.material as THREE.PointsMaterial).size = t.isSmall3dgs ? 0.08 : 0.26;
        (lidarCloudPoints.material as THREE.PointsMaterial).size = t.isSmall3dgs ? 0.06 : 0.18;

        return {
          terrainGeo,
          terrainMesh,
          disposeWorld: () => {
            drive?.dispose();drive=undefined;bindReplay.current=false;
            miami?.dispose();miami=undefined;miamiBindRef.current=false;
            indoor?.dispose();indoor=undefined;indoorFollowRef.current=false;indoorPlayingRef.current=false;
            forest?.dispose(); forest=undefined;
            water?.dispose(); water=undefined;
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
        fillLight,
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
        gtPath: Array<[number, number, number]>
      ) => {
        const t = refs.activeTerrain;
        if(t.drive || t.miami){refs.terrainMesh.visible=false;return}
        if (t.isSmall3dgs) {
          refs.terrainMesh.visible = mId !== '3dgs_physics';
        } else {
          refs.terrainMesh.visible = true;
        }
        paintTerrainColors(refs.terrainGeo, t, mId, gtPath);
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

      const applyKosmo1124Lighting = (meshMode: boolean) => {
        if (meshMode) {
          scene.background = new THREE.Color(0xcfdcf0);
          scene.fog = null;
          renderer.toneMappingExposure = 0.86;
          sun.color.setHex(0xfff9ee);
          sun.intensity = solidMode ? 2.15 : 1.65;
          fillLight.intensity = 0;
          hemi.color.setHex(0xd6e6f8);
          hemi.groundColor.setHex(0x6e5a44);
          hemi.intensity = solidMode ? .72 : 0.42;
        } else {
          scene.background = new THREE.Color(0x0b1220);
          scene.fog = null;
          renderer.toneMappingExposure = 1.05;
          sun.color.setHex(0xfff6e5);
          sun.intensity = 1.85;
          fillLight.intensity = 0;
          hemi.color.setHex(0xeef6ff);
          hemi.groundColor.setHex(0x4f4634);
          hemi.intensity = 0.85;
        }
      };

      const applyModeAtmosphere = (mId: MappingId, isSmall: boolean) => {
        if (sceneRefs.current?.activeTerrain.sceneId === 'indoor_kosmo1124') {
          applyKosmo1124Lighting(indoorModeRef.current === 'mesh');
          return;
        }
        renderer.toneMappingExposure = 1.05;
        sun.color.setHex(0xfff6e5);
        hemi.color.setHex(0xeef6ff);
        hemi.groundColor.setHex(0x4f4634);
        if(drive || miami || indoor){
          const outdoorMeshBg =
            Boolean(sceneRefs.current?.activeTerrain.indoorScan?.meta.is_outdoor) &&
            indoorModeRef.current === 'mesh';
          scene.background=new THREE.Color(
            outdoorMeshBg ? 0xc5d6e6 : indoor ? 0x0b1220 : miami ? 0x0a1626 : 0x081725
          );
          scene.fog=null;
          sun.intensity=outdoorMeshBg ? 2.25 : 2.1;
          fillLight.intensity=0;
          hemi.intensity=outdoorMeshBg ? 1.0 : .95;
          return;
        }
        const isDarkMode = mId === 'voxel_raycaster' || mId === 'coremem_dual';
        if (isSmall || isDarkMode) {
          fillLight.intensity = isDarkMode ? 0.2 : 0;
          scene.background = isDarkMode ? tacticalSky : daylightSky;
          const fogDensity = isSmall ? 0.0004 : 0.0014;
          scene.fog = new THREE.FogExp2(isDarkMode ? 0x070c16 : 0xcfdde9, fogDensity);
          sun.intensity = isDarkMode ? 1.55 : 2.3;
          hemi.intensity = isDarkMode ? 0.65 : 0.92;
          return;
        }
        const lp = LIGHTING_PRESETS[lightingPresetRef.current] ?? LIGHTING_PRESETS.morning;
        renderer.toneMappingExposure = lp.exposure;
        sun.color.setHex(lp.sunColor);
        sun.intensity = lp.sunIntensity;
        fillLight.color.setHex(lp.fillColor);
        fillLight.intensity = lp.fillIntensity;
        hemi.color.setHex(lp.hemiSky);
        hemi.groundColor.setHex(lp.hemiGround);
        hemi.intensity = lp.hemiIntensity;
        scene.background = new THREE.Color(lp.skyColor);
        scene.fog = new THREE.FogExp2(lp.fogColor, lp.fogDensity);
        terrainShaderUniforms.uSunDir.value.set(lp.sunDir[0], lp.sunDir[1], lp.sunDir[2]).normalize();
        terrainShaderUniforms.uSunColor.value.setHex(lp.sunColor);
      };

      const frameFollowCamera = (
        refs: NonNullable<typeof sceneRefs.current>,
        gx: number,
        gy: number,
        gz: number
      ) => {
        if (refs.camera.fov !== 48) {
          refs.camera.fov = 48;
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
        }else if (refs.activeTerrain.indoorScan?.meta.is_outdoor) {
          const yaw = simRuntimeStore.engine?.getSnapshot().poseGt[3] ?? 0;
          refs.camera.position.set(gx - 11.5 * Math.cos(yaw), gz + 6.8, -gy + 11.5 * Math.sin(yaw));
          refs.controls.target.set(gx + 7.5 * Math.cos(yaw), gz + 1.5, -gy - 7.5 * Math.sin(yaw));
        }else if (refs.activeTerrain.isSmall3dgs) {
          refs.camera.position.set(gx - 3.2, gz + 2.4, -gy + 3.8);
          refs.controls.target.set(gx, gz + 0.28, -gy);
        } else {
          refs.camera.position.set(gx - 7.5, gz + 4.2, -gy + 8.5);
          refs.controls.target.set(gx, gz + 0.45, -gy);
        }
        refs.controls.update();
      };

      const frameOverviewCamera = (
        refs: NonNullable<typeof sceneRefs.current>,
        t: TerrainData
      ) => {
        if (t.sceneId === 'indoor_kosmo1124') {
          const w = container.clientWidth || 800;
          const h = container.clientHeight || 600;
          const aspect = Math.max(0.25, w / Math.max(1, h));
          const overviewFov = 44;
          if (refs.camera.fov !== overviewFov || Math.abs(refs.camera.aspect - aspect) > 1e-4) {
            refs.camera.fov = overviewFov;
            refs.camera.aspect = aspect;
            refs.camera.updateProjectionMatrix();
          }

          // Fit full real model bounds (70.5 x 76.5 x 36.85 m) cleanly into HUD-free viewport
          const b = t.indoorScan?.meta.bounds_m ?? {
            minX: -36.5,
            maxX: 34.0,
            minY: -40.5,
            maxY: 36.0,
            minZ: -0.5,
            maxZ: 36.35,
          };
          const minThree = new THREE.Vector3(b.minX, b.minZ, -b.maxY);
          const maxThree = new THREE.Vector3(b.maxX, b.maxZ, -b.minY);
          const center = minThree.clone().add(maxThree).multiplyScalar(0.5);

          // Match preview.jpg Z-up 3/4 isometric framing: sim (+X, -Y, +Z) => Three.js (+X, +Y, +Z)
          const azRad = THREE.MathUtils.degToRad(50);
          const elRad = THREE.MathUtils.degToRad(29);
          const camBack = new THREE.Vector3(
            Math.cos(elRad) * Math.cos(azRad),
            Math.sin(elRad),
            Math.cos(elRad) * Math.sin(azRad)
          ).normalize();
          const worldUp = new THREE.Vector3(0, 1, 0);
          const camRight = new THREE.Vector3().crossVectors(worldUp, camBack).normalize();
          const camUp = new THREE.Vector3().crossVectors(camBack, camRight).normalize();

          const shell = container.parentElement;
          const topHudH = shell?.querySelector('.viewport-hud-top')?.getBoundingClientRect().height ?? 112;
          const botHudH = shell?.querySelector('.viewport-hud-bottom')?.getBoundingClientRect().height ?? 56;
          const topPadPx = Math.min(h * 0.25, topHudH + 18);
          const botPadPx = Math.min(h * 0.22, botHudH + 34);

          const ndcTop = Math.max(0.18, 1 - (2 * topPadPx) / h);
          const ndcBot = Math.min(-0.18, -1 + (2 * botPadPx) / h);
          const halfNdcY = Math.max(0.24, 0.5 * (ndcTop - ndcBot));
          const centerNdcY = 0.5 * (ndcTop + ndcBot);
          const halfNdcX = 0.93;

          const tanV = Math.tan(THREE.MathUtils.degToRad(refs.camera.fov * 0.5));
          const tanH = tanV * aspect;

          let requiredDist = 60;
          const corner = new THREE.Vector3();
          for (const x of [minThree.x, maxThree.x]) {
            for (const y of [minThree.y, maxThree.y]) {
              for (const z of [minThree.z, maxThree.z]) {
                corner.set(x, y, z).sub(center);
                const u = corner.dot(camRight);
                const v = corner.dot(camUp);
                const wDepth = corner.dot(camBack);
                const dX = wDepth + Math.abs(u) / (halfNdcX * tanH);
                const dYTop = (v / tanV + ndcTop * wDepth) / halfNdcY;
                const dYBot = (-v / tanV - ndcBot * wDepth) / halfNdcY;
                requiredDist = Math.max(requiredDist, dX, dYTop, dYBot);
              }
            }
          }

          const dist = requiredDist * 1.01;
          const target = center.clone().addScaledVector(camUp, -centerNdcY * dist * tanV);
          const eye = target.clone().addScaledVector(camBack, dist);

          refs.controls.target.copy(target);
          refs.camera.position.copy(eye);
          refs.controls.maxDistance = Math.max(refs.controls.maxDistance, dist * 2.4);
          refs.controls.update();
          return;
        }
        if (refs.camera.fov !== 48) {
          refs.camera.fov = 48;
          refs.camera.updateProjectionMatrix();
        }
        const dc = t.indoorScan?.meta.default_camera;
        if (dc) {
          refs.camera.position.set(dc.eye[0], dc.eye[2], -dc.eye[1]);
          refs.controls.target.set(dc.target[0], dc.target[2], -dc.target[1]);
          refs.controls.update();
          return;
        }
        const cx = 0.5 * (t.minX + t.maxX);
        const cy = 0.5 * (t.minY + t.maxY);
        const cz = 0.5 * (t.minZ + t.maxZ);
        const span = Math.max(t.maxX - t.minX, t.maxY - t.minY);
        const dist = t.drive
          ? Math.min(3700, Math.max(1260, 1390 / refs.camera.aspect))
          : t.miami
            ? span * 0.65
            : t.indoorScan
              ? Math.max(9, span * 0.72)
              : t.isSmall3dgs
                ? span * 0.85
                : 560;
        refs.camera.position.set(cx, cz + dist, -cy + (t.drive ? dist * 0.1 : dist));
        refs.controls.target.set(cx, cz, -cy);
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
      paintFlippedColors(sceneRefs.current, mappingId, initialSnap?.gtPath || []);
      applyModeAtmosphere(mappingId, initialTerrain.isSmall3dgs);

      if (initialSnap) {
        const [rx, ry, rz] = initialSnap.poseGt;
        frameFollowCamera(sceneRefs.current, rx, ry, rz);
      }

      const raycaster = new THREE.Raycaster();
      const pointer = new THREE.Vector2();
      const handlePointerDown = (ev: MouseEvent) => {
        const refs = sceneRefs.current;
        if (walkMode || !ev.shiftKey || !refs || refs.activeTerrain.drive || refs.activeTerrain.miami) return;
        const rect = renderer.domElement.getBoundingClientRect();
        pointer.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
        pointer.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
        raycaster.setFromCamera(pointer, camera);
        const hits = raycaster.intersectObject(refs.worldGroup, true);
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
        if (walkMode) return;
        const refs = sceneRefs.current;
        const engine = simRuntimeStore.engine;
        const liveTerrain = simRuntimeStore.terrain;
        if (!refs || !engine || !liveTerrain) return;

        const cfg = engine.getConfig();
        const snap = engine.getSnapshot();

        if (liveTerrain.sceneId !== refs.currentSceneId) {
          refs.lidarScanner.clear();
          refs.disposeWorld();
          refs.controls.maxPolarAngle = liveTerrain.indoorScan
            ? (liveTerrain.indoorScan.meta.is_outdoor ? Math.PI * 0.495 : Math.PI * 0.62)
            : Math.PI * .485;
          setTracking(false);setFilled(false);fillDrive.current=false;
          setMiamiTracking(false);miamiBindRef.current=false;
          miamiVisualRef.current=true;setMiamiVisual(true);
          miamiCollisionRef.current=false;setMiamiCollision(false);
          miamiDynamicRef.current=true;setMiamiDynamic(true);
          indoorFollowRef.current=false;setIndoorFollow(false);
          indoorPlayingRef.current=false;setIndoorPlaying(false);
          refs.activeTerrain = liveTerrain;
          const nextEnv = buildWorldEnvironment(liveTerrain);
          refs.terrainGeo = nextEnv.terrainGeo;
          refs.terrainMesh = nextEnv.terrainMesh;
          refs.disposeWorld = nextEnv.disposeWorld;
          refs.currentSceneId = liveTerrain.sceneId;
          refs.fovRing.scale.setScalar(liveTerrain.isSmall3dgs ? 0.42 : 1.0);
          paintFlippedColors(refs, cfg.mappingId, snap.gtPath);
          applyModeAtmosphere(cfg.mappingId, liveTerrain.isSmall3dgs);
          refs.currentMappingId = cfg.mappingId;
          refs.lastColorPathLen = snap.gtPath.length;
          lastRouteId = '';
        }

        if (snap.stepCount === 0) {
          refs.lidarScanner.clear();
        }

        if (cfg.robotId !== refs.currentRobotId) {
          refs.currentRobotId = cfg.robotId;
          attachRobotRig(cfg.robotId);
        }

        const shouldRepaint =
          cfg.mappingId !== refs.currentMappingId ||
          (cfg.mappingId === 'coremem_dual' &&
            Math.abs(snap.gtPath.length - refs.lastColorPathLen) >= 8);
        if (shouldRepaint) {
          paintFlippedColors(refs, cfg.mappingId, snap.gtPath);
          applyModeAtmosphere(cfg.mappingId, refs.activeTerrain.isSmall3dgs);
          refs.currentMappingId = cfg.mappingId;
          refs.lastColorPathLen = snap.gtPath.length;
        }

        const t = refs.activeTerrain;
        const [gx, gy, gz, gyaw] = snap.poseGt;
        refs.robotAnchor.position.set(gx, gz - (snap.surfaceSinkageM ?? 0), -gy);

        if (snap.poseAttitude) {
          const [roll, pitch] = snap.poseAttitude;
          const cy = Math.cos(gyaw);
          const sy = Math.sin(gyaw);
          const cp = Math.cos(pitch);
          const sp = Math.sin(pitch);
          const cr = Math.cos(roll);
          const sr = Math.sin(roll);
          fwdVec.set(cy * cp, -sp, -(sy * cp)).normalize();
          upVec.set(cy * sp * cr + sy * sr, cp * cr, -(sy * sp * cr - cy * sr)).normalize();
          rightVec.crossVectors(fwdVec, upVec).normalize();
          rotMat.makeBasis(fwdVec, upVec, rightVec);
          refs.robotAnchor.quaternion.setFromRotationMatrix(rotMat);
        } else {
          const [nx, ny, nz] = sampleTerrainNormal(t, gx, gy);
          upVec.set(nx, nz, -ny).normalize();
          const desiredFwd = new THREE.Vector3(Math.cos(gyaw), 0, -Math.sin(gyaw));
          rightVec.crossVectors(desiredFwd, upVec).normalize();
          fwdVec.crossVectors(upVec, rightVec).normalize();
          rotMat.makeBasis(fwdVec, upVec, rightVec);
          refs.robotAnchor.quaternion.setFromRotationMatrix(rotMat);
        }

        const steerApprox = Math.atan2(Math.sin(gyaw - refs.prevYaw), Math.cos(gyaw - refs.prevYaw)) * 6;
        refs.prevYaw = gyaw;
        refs.activeRig?.updateGait(snap.velocityMps, steerApprox, snap.simTimeSec);

        const [sx, sy, sz, syaw] = snap.poseSlam;
        refs.slamGhost.position.set(sx, sz + (t.isSmall3dgs ? 0.14 : 0.25), -sy);
        refs.slamGhost.rotation.y = syaw;

        if (snap.activeRoute) {
          const st = snap.activeRoute.start_xyz;
          const sz0 = snap.gtPath[0]?.[2] ?? st[2];
          refs.startMarker.position.set(st[0], sz0 + 0.05, -st[1]);
        }
        const goalPt = snap.plannedPath[snap.plannedPath.length - 1];
        const distToGoal = goalPt ? Math.hypot(goalPt[0] - gx, goalPt[1] - gy) : 999;
        const isFpv = cameraModeRef.current === 'fpv';
        refs.goalBeacon.visible = !!goalPt && (!isFpv || distToGoal <= 8.0);
        if (goalPt) {
          refs.goalBeacon.position.set(goalPt[0], goalPt[2], -goalPt[1]);
          const beamObj = refs.goalBeacon.getObjectByName('goalBeam');
          if (beamObj) {
            beamObj.visible = !isFpv || distToGoal <= 5.5;
          }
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
            frameOverviewCamera(refs, t);
          }
        }

        const mode = cameraModeRef.current;
        if (mode === 'follow' && snap.status === 'running') {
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

      applyAtmosphereRef.current = () => {
        const refs = sceneRefs.current;
        const engine = simRuntimeStore.engine;
        if (!refs || !engine) return;
        applyModeAtmosphere(engine.getConfig().mappingId, refs.activeTerrain.isSmall3dgs);
      };
      const unsub = simRuntimeStore.subscribeFrame(updateSceneFromEngine);
      simRuntimeStore.setCameraHandler((mode) => {
        bindReplay.current=false;setTracking(false);
        miamiBindRef.current=false;setMiamiTracking(false);
        indoorFollowRef.current=false;setIndoorFollow(false);
        setCameraMode(mode);
        if (mode === 'fpv') {
          setLidarAssist(true);
          lidarAssistRef.current = true;
        }
        const engine = simRuntimeStore.engine;
        const refs = sceneRefs.current;
        if (!engine || !refs) return;
        refs.controls.maxPolarAngle = refs.activeTerrain.indoorScan
          ? (refs.activeTerrain.indoorScan.meta.is_outdoor ? Math.PI * 0.495 : Math.PI * 0.62)
          : Math.PI * .485;
        const t = refs.activeTerrain;
        const [gx, gy, gz] = engine.getSnapshot().poseGt;
        if (mode === 'overview') {
          frameOverviewCamera(refs, t);
        } else if (mode === 'tactical') {
          if (refs.camera.fov !== 48) {
            refs.camera.fov = 48;
            refs.camera.updateProjectionMatrix();
          }
          const outdoorScan = Boolean(t.indoorScan?.meta.is_outdoor);
          const span = Math.max(t.maxX - t.minX, t.maxY - t.minY);
          const hOff = outdoorScan ? Math.max(26, span * 0.45) : t.isSmall3dgs ? 12 : 75;
          const zOff = outdoorScan ? 8 : t.isSmall3dgs ? 2.5 : 10;
          refs.camera.position.set(gx, gz + hOff, -gy + zOff);
          refs.controls.target.set(gx, gz, -gy);
          refs.controls.update();
        } else if (mode === 'follow') {
          frameFollowCamera(refs, gx, gy, gz);
        } else if (mode === 'fpv') {
          updateFpvCamera(refs);
        }
      });

      const walk = walkMode ? mountWalk(container,renderer,camera,controls,scene,sun,(on)=>{
        indoorModeRef.current=on?'pointcloud':'mesh';
        setIndoorMode(indoorModeRef.current);
      },()=>indoor?.isMeshLoaded() ?? false, (x,y)=>sampleTerrainHeight(initialTerrain,x,y)) : null;
      if(walk){
        for(const obj of [robotAnchor,slamGhost,gtLine,slamLine,planLine,startMarker,goalBeacon,rayPoints,lidarCloudPoints,lidarBeamLines,anchorGroup,dynGroup,rsiArcGroup])obj.visible=false;
        sceneRefs.current.terrainMesh.visible=false;
        lidarAssistRef.current=false;
      }
      let lastLidarTickMs = 0;
      let lastIndoorTickMs = performance.now();
      const animate = () => {
        rafId = requestAnimationFrame(animate);
        const nowMs = performance.now();
        if (skipAgentDraw(nowMs, simRuntimeStore.engine?.getSnapshot().status === 'running')) return;
        const dtIndoor = Math.min(0.1, (nowMs - lastIndoorTickMs) / 1000);
        lastIndoorTickMs = nowMs;
        const refs = sceneRefs.current;
        const engine = simRuntimeStore.engine;

        if (refs && engine) {
          const snap = engine.getSnapshot();
          const t = refs.activeTerrain;
          if (snap.status !== 'running') {
            refs.activeRig?.updateGait(0, 0, nowMs / 1000);
          }
          if (cameraModeRef.current === 'fpv') {
            updateFpvCamera(refs);
          }

          if (lidarAssistRef.current && !bindReplay.current && !miamiBindRef.current && !indoorFollowRef.current) {
            if (nowMs - lastLidarTickMs >= 70) {
              lastLidarTickMs = nowMs;
              const mount = refs.activeRig?.lidarMountLocal ?? [0.18, 0.425, 0];
              refs.robotAnchor.updateMatrixWorld(true);
              lidarOriginWorld.set(mount[0], mount[1], mount[2]).applyMatrix4(refs.robotAnchor.matrixWorld);
              const out = refs.lidarScanner.scanTick(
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

        if(controls.enabled) controls.update();
        if(refs && engine){
          const t=refs.activeTerrain;
          const isKosmo1124 = t.sceneId === 'indoor_kosmo1124';
          const outdoorScan = Boolean(t.indoorScan?.meta.is_outdoor);
          const nearStation=forest && cameraModeRef.current==='overview' &&
            Math.abs(controls.target.x-stationX)<54 && Math.abs(controls.target.z+stationY)<41;
          const [x,y,z]=engine.getSnapshot().poseGt;
          const target=sun.target.position;
          if(isKosmo1124){
            const b = t.indoorScan?.meta.bounds_m;
            const cx = b ? 0.5 * (b.minX + b.maxX) : -1.25;
            const cy = b ? 0.5 * (b.minY + b.maxY) : -2.25;
            target.set(cx, 0, solidMode ? -14 : -cy);
          } else if(nearStation) target.copy(controls.target);
          else target.set(x,z,-y);
          const spanXY = Math.max(t.maxX - t.minX, t.maxY - t.minY);
          const extent=isKosmo1124
            ? solidMode ? 78 : 58
            : nearStation
              ? Math.min(72,Math.max(14,camera.position.distanceTo(target)*.72))
              : outdoorScan
                ? Math.min(64, Math.max(28, spanXY * 0.55))
                : t.isSmall3dgs?16:78;
          const sc=sun.shadow.camera;
          if(sc.right!==extent){
            sc.left=sc.bottom=-extent;
            sc.right=sc.top=extent;
            sc.updateProjectionMatrix();
          }
          const lpActive = LIGHTING_PRESETS[lightingPresetRef.current] ?? LIGHTING_PRESETS.morning;
          const sunDirVec = new THREE.Vector3(lpActive.sunDir[0], lpActive.sunDir[1], lpActive.sunDir[2]).normalize();
          if(isKosmo1124){
            sun.position.set(target.x - 82, target.y + 88, target.z + 36);
          } else if (outdoorScan || t.isSmall3dgs || drive || miami || indoor) {
            const d=outdoorScan ? Math.max(42, Math.ceil(t.maxZ + 24)) : t.isSmall3dgs ? 12 : 34;
            sun.position.set(target.x+d,target.y+d*1.42,target.z+d*.75);
          } else {
            const d = nearStation ? 92 : 118;
            sun.position.set(
              target.x + sunDirVec.x * d,
              target.y + sunDirVec.y * d,
              target.z + sunDirVec.z * d
            );
            fillLight.position.set(
              target.x - sunDirVec.x * 80,
              target.y + 42,
              target.z - sunDirVec.z * 80
            );
          }
          sun.target.updateMatrixWorld();
          const tSec = nowMs / 1000;
          terrainShaderUniforms.uTime.value = tSec;
          if (!t.isSmall3dgs && !drive && !miami && !indoor) {
            terrainShaderUniforms.uSunDir.value.copy(sunDirVec);
            terrainShaderUniforms.uSunColor.value.setHex(lpActive.sunColor);
            forest?.setLighting(tSec, sunDirVec, sun.color);
            const curMap = engine.getConfig().mappingId;
            const isDark = curMap === 'voxel_raycaster' || curMap === 'coremem_dual';
            water?.update(tSec, sunDirVec, isDark, {
              skyColorHex: lpActive.waterSkyColor,
              fogColorHex: lpActive.fogColor,
              fogDensity: lpActive.fogDensity,
              sunColorHex: lpActive.sunColor,
            });
          }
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
            controls.update();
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
            controls.update();
          }
        }
        if (indoor && refs?.activeTerrain.indoorScan) {
          const iMeta = refs.activeTerrain.indoorScan.meta;
          const dur = Math.max(0.1, iMeta.trajectory_duration_s);
          if (indoorPlayingRef.current) {
            indoorScrubRef.current += dtIndoor * 2.0;
            if (indoorScrubRef.current > dur) indoorScrubRef.current = 0;
          }
          const p = indoor.update(
            indoorScrubRef.current,
            {
              visualMode: indoorModeRef.current,
              showTrajectory: indoorTrajRef.current,
              showObstacles: indoorObsRef.current,
              ceilingClip: indoorCeilClipRef.current,
              ceilingCutZ: indoorCeilZRef.current,
              pointScale: indoorPointScaleRef.current,
            },
            container.clientHeight || 720, camera, container.clientWidth || 1280
          );
          if (indoorDotRef.current) {
            indoorDotRef.current.setAttribute('cx', String(p.x));
            indoorDotRef.current.setAttribute('cy', String(-p.y));
          }
          if (iMeta.scene_id === 'indoor_kosmo1124') {
            const wantMesh = indoorModeRef.current === 'mesh';
            const wantHex = wantMesh ? 0xcfdcf0 : 0x0b1220;
            if (!(scene.background instanceof THREE.Color) || scene.background.getHex() !== wantHex) {
              applyKosmo1124Lighting(wantMesh);
            }
          } else if (iMeta.is_outdoor) {
            const wantHex = indoorModeRef.current === 'mesh' ? 0xc5d6e6 : 0x0b1220;
            if (!(scene.background instanceof THREE.Color) || scene.background.getHex() !== wantHex) {
              scene.background = new THREE.Color(wantHex);
              sun.intensity = indoorModeRef.current === 'mesh' ? 2.25 : 2.1;
              hemi.intensity = indoorModeRef.current === 'mesh' ? 1.0 : 0.95;
            }
          }
          if (indoorReadoutRef.current) {
            const info = `${p.t_sec.toFixed(1)}s · ${p.s_m.toFixed(1)} m · z=${p.floor_z.toFixed(1)}m`;
            if (indoorReadoutRef.current.textContent !== info) indoorReadoutRef.current.textContent = info;
          }
          if (indoorFollowRef.current) {
            const fx = Math.cos(p.yaw), fy = Math.sin(p.yaw);
            if (iMeta.is_outdoor) {
              camera.position.set(p.x - 5.2 * fx, p.z + 2.4, -p.y + 5.2 * fy);
              controls.target.set(p.x + 6.0 * fx, p.z + 0.3, -p.y - 6.0 * fy);
            } else {
              camera.position.set(p.x - 2.6 * fx, p.z + 1.15, -p.y + 2.6 * fy);
              controls.target.set(p.x + 3.0 * fx, p.z - 0.1, -p.y - 3.0 * fy);
            }
            controls.update();
          }
        }
        if (forest) {
          const next = forest.setFinish(finishEnabled.current);
          if (lastFinishState.current !== next) {
            lastFinishState.current = next;
            setFinishState(next);
          }
        }
        forest?.update(camera);
        if (forest && lodRef.current) {
          const {near,mid,far,cover}=forest.stats;
          const text = '近 '+near+' · 中 '+mid+' · 远 '+far+' · 草蕨 '+cover;
          if (lodRef.current.textContent !== text) lodRef.current.textContent=text;
        }
        walk?.tick(dtIndoor);
        renderer.render(scene, camera);
        perfHD.meshReady = indoor?.isMeshLoaded() ?? false;
        frames++;perfHD.frames++
        const nowHD=performance.now()
        if(nowHD-lap>=1000){perfHD.fps=frames*1000/(nowHD-lap);frames=0;lap=nowHD}
        if(reviewParams.get('measure')==='1'){
          Object.assign(window,{reviewStats:{...perfHD,eye:camera.position.toArray(),quat:camera.quaternion.toArray(),ready:indoor?.isMeshLoaded(),calls:renderer.info.render.calls,tris:renderer.info.render.triangles,step:simRuntimeStore.engine?.getSnapshot().stepCount}})
        }
      };
      animate();
      updateSceneFromEngine();

      return () => {
        cancelAnimationFrame(rafId);
        unsub();
        resizeObs.disconnect();
        renderer.domElement.removeEventListener('pointerdown', handlePointerDown);
        walk?.dispose();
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
        texBedrock.dispose();
        texGravel.dispose();
        texMud.dispose();
        texLitter.dispose();
        texEarth.dispose();
        pmrem.dispose();
        renderer.dispose();
      };
    }, []);

    const switchCamera = (mode: CameraMode) => {
      setCameraMode(mode);
      simRuntimeStore.triggerCameraMode(mode);
    };

    const gateButton=useRef<HTMLButtonElement>(null);
    useEffect(()=>{
      if(sceneId!=='wild_A'||new URLSearchParams(location.search).get('focus')!=='gate')return;
      const id=setTimeout(()=>gateButton.current?.click(),350);
      return ()=>clearTimeout(id);
    },[sceneId]);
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
      <div className={walkMode ? 'viewport-shell kw-shell' : 'viewport-shell'}>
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
              <Crosshair size={13} /> {slamInfo.shortName}
            </span>
            <span className="hud-chip">
              <Layers size={13} />{' '}
              {isKosmo1124Scene && mappingId === '3dgs_physics'
                ? indoorMode === 'pointcloud'
                  ? '激光点云 · 物理高度场'
                  : solidMode ? 'Solid 网格 · 原版高度场' : '实采 3D 网格 · 物理高度场'
                : mappingInfo.shortName}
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
            {!sceneInfo.isSmall3dgs && hudSnap?.surfaceLabel && (
              <span className="hud-chip" title="当前足端地表物理材质、摩擦系数与林下冠层光照">
                地表: {hudSnap.surfaceLabel} μ={(hudSnap.surfaceFriction ?? 0.86).toFixed(2)} · 林下光{' '}
                {Math.round((hudSnap.canopyLightFactor ?? 1) * 100)}%
              </span>
            )}
            {isHighlandsScene && <span className="hud-chip" ref={lodRef} title="当前提交的实例数，含相机附近的投影物体" />}
            {loadingModel && (
              <span className="hud-chip">正在加载 {loadingModel} 精细模型...</span>
            )}
          </div>

          <div className="camera-toolbar">
            {sceneId.startsWith('wild_') && <>
              <button type="button" className={`cam-btn ${finishState === 'active' ? 'active' : ''}`}
                aria-pressed={finishState === 'active'} title="只切换站房混凝土及主变漆面，原材质默认保留"
                onClick={() => { finishEnabled.current = !finishEnabled.current; }}>
                {finishState === 'active' ? '还原站内材质' : finishState === 'loading' ? '载入材质…' : finishState === 'unavailable' ? '试贴不可用' : '试贴站内材质'}
              </button>
              <a href="/materials/index.html" target="_blank" rel="noopener noreferrer" className="cam-btn" style={{textDecoration:'none'}}>材质对照 ↗</a>
            </>}

            {sceneId==='wild_A' && <button type="button" className="cam-btn" onClick={()=>{
              const u=new URL(location.href);
              u.searchParams.set('scene','wild_A');
              u.searchParams.set('gate',u.searchParams.get('gate')==='open'?'closed':'open');
              u.searchParams.set('focus','gate');
              location.assign(u.href);
            }}>{new URLSearchParams(location.search).get('gate')==='open'?'关门并重置':'开门并重置'}</button>}
            {sceneId.startsWith('wild_') && [
              ...(sceneId==='wild_A'?[{label:'站门近景',eye:[2.8,-47,4.25],aim:[0,-31,1.32]}]:[]),
              {label:'变电站 · '+(sceneId==='wild_A'?'双主变':sceneId==='wild_B'?'三主变':'检修库'),eye:[39,-76,72],aim:[0,0,2]},
              {label:'主变近景',eye:[-16.5,-15.49,3.05],aim:[-18,-9.4,3.45]},
              {label:'钢架仰视',eye:[-23,-4.75,2.15],aim:[-17,1,4.42]},
            ].map(({label,eye,aim})=><button key={label} ref={label==='站门近景'?gateButton:undefined} className="cam-btn" onClick={()=>{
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
            }}>{label}</button>)}
            {sceneId === 'ashara_miami' && <a className="cam-btn" style={{textDecoration:'none'}} href="/assets/ashara-miami/compare.html" target="_blank" rel="noopener noreferrer">三路消融对照 ↗</a>}
            {isHighlandsScene && (
              <>
                {LIGHTING_PRESET_ORDER.map((pid) => {
                  const p = LIGHTING_PRESETS[pid];
                  return (
                    <button
                      key={pid}
                      type="button"
                      className={`cam-btn ${lightingPreset === pid ? 'active' : ''}`}
                      title={`切换光照: ${p.label}`}
                      onClick={() => {
                        lightingPresetRef.current = pid;
                        setLightingPreset(pid);
                        applyAtmosphereRef.current?.();
                      }}
                    >
                      <Sun size={12} /> {p.shortLabel}
                    </button>
                  );
                })}
                {[
                  { label: '峭壁崖壁', eye: [-186, -306, 18], aim: [-116, -282, 13] },
                  { label: '大土坡', eye: [-194, -360, 14], aim: [-248, -312, 10] },
                  { label: '高山湖断崖', eye: [36, 118, 17], aim: [96, 180, 16] },
                ].map(({ label, eye, aim }) => (
                  <button
                    key={label}
                    type="button"
                    className="cam-btn"
                    onClick={() => {
                      const refs = sceneRefs.current;
                      if (!refs) return;
                      switchCamera('overview');
                      const baseAim = sampleTerrainHeight(refs.activeTerrain, aim[0], aim[1]);
                      const baseEye = sampleTerrainHeight(refs.activeTerrain, eye[0], eye[1]);
                      refs.controls.target.set(aim[0], Math.max(baseAim, aim[2]), -aim[1]);
                      refs.camera.position.set(eye[0], Math.max(baseEye + 6.5, eye[2]), -eye[1]);
                      refs.controls.update();
                    }}
                  >
                    <Mountain size={12} /> {label}
                  </button>
                ))}
              </>
            )}
            {sceneId!=='ashara_drive' && sceneId!=='ashara_miami' && !sceneInfo.isSmall3dgs && <a className="cam-btn" style={{textDecoration:'none'}} href="/assets/highlands/compare.html" target="_blank" rel="noopener noreferrer">Blender 原图对照 ↗</a>}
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
        {isIndoorScanSceneId(sceneId) && indoorData && <div className={`drive-replay indoor-panel${isKosmo1124Scene && !indoorExpanded ? ' indoor-panel-compact' : ''}`}>
          <div className="indoor-panel-head">
            <strong>{indoorData.meta.device_model} / {indoorData.meta.label}</strong>
            {(!isKosmo1124Scene || indoorExpanded) && <span ref={indoorReadoutRef} />}
            {isKosmo1124Scene && (
              <button
                type="button"
                className="cam-btn"
                onClick={() => setIndoorExpanded((v) => !v)}
              >
                {indoorExpanded ? '收起预览' : '展开详情'}
              </button>
            )}
          </div>
          {(!isKosmo1124Scene || indoorExpanded) && (
            <img
              src={indoorData.previewUrl}
              alt={`${indoorData.meta.label} 实采预览`}
              className="indoor-preview-img"
            />
          )}
           {isKosmo1124Scene && <div className="indoor-toggle-row">
            <a className="kw-link" href={walkUrl}>步行漫游</a>
            <a className="kw-link" href={solidMode?kosmoUrl:solidUrl}>{solidMode?'返回原版':'切换 Solid'}</a>
            {solidMode && <><a className="kw-link" href="/trench_candidate.html">排水沟物理实验</a><small>Solid · 排水沟简化动力学已更新（完整验收待完成）</small></>}
          </div>}
          <div className="indoor-room-chips">
            {INDOOR_SCAN_IDS.map((id) => (
              <button
                key={id}
                type="button"
                className={'cam-btn' + (sceneId === id ? ' active' : '')}
                onClick={() => simRuntimeStore.triggerSceneSwitch(id)}
              >
                {INDOOR_SCAN_LABELS[id]}
              </button>
            ))}
          </div>
          <div className="indoor-toggle-row">
            <button
              type="button"
              className={'cam-btn' + (indoorMode === 'mesh' ? ' active' : '')}
              disabled={!indoorData.meshUrl}
              onClick={() => {
                indoorModeRef.current = 'mesh';
                setIndoorMode('mesh');
              }}
            >
              {isKosmo1124Scene && solidMode ? 'Solid 网格' : indoorData.meta.has_rgb_texture ? '实景RGB贴图' : '3D网格'}
            </button>
            {!isKosmo1124Scene && (
              <button
                type="button"
                className={'cam-btn' + (indoorMode === '3dgs' ? ' active' : '')}
                disabled={!indoorData.gsSplats}
                onClick={() => {
                  indoorModeRef.current = '3dgs';
                  setIndoorMode('3dgs');
                }}
              >
                2DGS高斯
              </button>
            )}
            <button
              type="button"
              className={'cam-btn' + (indoorMode === 'pointcloud' ? ' active' : '')}
              onClick={() => {
                indoorModeRef.current = 'pointcloud';
                setIndoorMode('pointcloud');
              }}
            >
              激光点云
            </button>
            <button
              type="button"
              className={'cam-btn' + (indoorCeilClip ? ' active' : '')}
              onClick={() => {
                indoorCeilClipRef.current = !indoorCeilClipRef.current;
                setIndoorCeilClip(indoorCeilClipRef.current);
              }}
            >
              {indoorCeilClip ? '剖切:开' : '剖切:关'}
            </button>
            {(!isKosmo1124Scene || indoorExpanded) && (
              <>
                <button
                  type="button"
                  className={'cam-btn' + (indoorTraj ? ' active' : '')}
                  onClick={() => {
                    indoorTrajRef.current = !indoorTrajRef.current;
                    setIndoorTraj(indoorTrajRef.current);
                  }}
                >
                  {indoorTraj ? '轨迹:开' : '轨迹:关'}
                </button>
                <button
                  type="button"
                  className={'cam-btn' + (indoorObs ? ' active' : '')}
                  onClick={() => {
                    indoorObsRef.current = !indoorObsRef.current;
                    setIndoorObs(indoorObsRef.current);
                  }}
                >
                  {indoorObs ? '障碍:开' : '障碍:关'}
                </button>
                <button
                  type="button"
                  className={'cam-btn' + (indoorPlaying ? ' active' : '')}
                  onClick={() => {
                    const next = !indoorPlayingRef.current;
                    indoorPlayingRef.current = next;
                    setIndoorPlaying(next);
                    if (next) {
                      indoorFollowRef.current = true;
                      setIndoorFollow(true);
                    }
                  }}
                >
                  {indoorPlaying ? '暂停漫游' : '轨迹漫游'}
                </button>
                <button
                  type="button"
                  className={'cam-btn' + (indoorFollow ? ' active' : '')}
                  onClick={() => {
                    const next = !indoorFollowRef.current;
                    indoorFollowRef.current = next;
                    setIndoorFollow(next);
                  }}
                >
                  {indoorFollow ? '自由观察' : '跟随采集'}
                </button>
              </>
            )}
          </div>
          {(!isKosmo1124Scene || indoorExpanded) && (
            <>
              <label className="indoor-slider-row">
                <span>剖切高度 {indoorCeilZ.toFixed(1)} m</span>
                <input
                  type="range"
                  min={Number((indoorData.meta.bounds_m.minZ + 0.5).toFixed(1))}
                  max={Number(indoorData.meta.bounds_m.maxZ.toFixed(1))}
                  step={0.1}
                  value={indoorCeilZ}
                  onChange={(e) => {
                    const v = Number(e.target.value);
                    indoorCeilZRef.current = v;
                    setIndoorCeilZ(v);
                    if (!indoorCeilClipRef.current) {
                      indoorCeilClipRef.current = true;
                      setIndoorCeilClip(true);
                    }
                  }}
                />
              </label>
              <label className="indoor-slider-row">
                <span>点大小 {indoorPointScale.toFixed(2)}×</span>
                <input
                  type="range"
                  min={0.5}
                  max={2.4}
                  step={0.05}
                  value={indoorPointScale}
                  onChange={(e) => {
                    const v = Number(e.target.value);
                    indoorPointScaleRef.current = v;
                    setIndoorPointScale(v);
                  }}
                />
              </label>
              <label className="indoor-slider-row">
                <span>采集进度 {indoorScrubSec.toFixed(0)} / {indoorData.meta.trajectory_duration_s.toFixed(0)}s</span>
                <input
                  type="range"
                  min={0}
                  max={Math.max(1, indoorData.meta.trajectory_duration_s)}
                  step={0.5}
                  value={indoorScrubSec}
                  onChange={(e) => {
                    const v = Number(e.target.value);
                    indoorScrubRef.current = v;
                    setIndoorScrubSec(v);
                  }}
                />
              </label>
            </>
          )}
          <small>
            {isKosmo1124Scene && solidMode ? "仿真区 " : ""}{indoorData.meta.extent_m[0]}×{indoorData.meta.extent_m[1]}×{indoorData.meta.extent_m[2]}m
            {indoorData.meta.has_rgb_texture ? ` · RGB贴图 ${indoorData.meta.texture_res ?? 2048}² (${indoorData.meta.texture_coverage_pct ?? 0}%)` : ''}
            {isKosmo1124Scene && solidMode ? " · Solid 186万△" : indoorData.meta.mesh_triangles ? ` · ${(indoorData.meta.mesh_triangles / 1000).toFixed(0)}k△` : ''}
            {indoorData.gsSplats ? ` · 2DGS ${(indoorData.gsSplats.length / 8 / 1000).toFixed(0)}k` : ''}
          </small>
          {(!isKosmo1124Scene || indoorExpanded) && (
            <svg className="drive-track" viewBox={indoorTrackInfo.viewBox} aria-label="室内采集轨迹，点击跳转" onClick={e => {
              const inv = e.currentTarget.getScreenCTM()?.inverse();
              const traj = indoorData.trajectory;
              if (!traj.length || !inv) return;
              const pick = new DOMPoint(e.clientX, e.clientY).matrixTransform(inv);
              let closest = Infinity, sec = 0;
              for (const p of traj) {
                const dist = Math.hypot(pick.x - p.x, pick.y + p.y);
                if (dist < closest) { closest = dist; sec = p.t_sec; }
              }
              indoorScrubRef.current = sec;
              setIndoorScrubSec(sec);
              indoorFollowRef.current = true;
              setIndoorFollow(true);
            }}>
              <title>点击轨迹跳转到对应扫描位置</title>
              <polyline points={indoorTrackInfo.points} fill="none" stroke="#38bdf8" strokeWidth={Math.max(0.18, Math.max(indoorData.meta.extent_m[0], indoorData.meta.extent_m[1]) * 0.015)} strokeLinejoin="round" />
              <circle ref={indoorDotRef} r={Math.max(0.32, Math.max(indoorData.meta.extent_m[0], indoorData.meta.extent_m[1]) * 0.026)} fill="#ffb454" stroke="#fff" strokeWidth={Math.max(0.08, Math.max(indoorData.meta.extent_m[0], indoorData.meta.extent_m[1]) * 0.008)} />
            </svg>
          )}
        </div>}
        <div ref={containerRef} className="webgl-canvas-host" />

        <LidarFpvHud
          visible={lidarAssist && !tracking && !miamiTracking && !indoorFollow}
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
              <Mountain size={12} /> {sceneId==='ashara_drive'?'橙色为录像位置 · 青线为估算轨迹':sceneId==='ashara_miami'?'橙色为实拍车位 · 可切换高斯视觉层 / TSDF碰撞层 / 动态目标':'拖拽旋转 · 滚轮缩放 · Shift+点击地面自定义目标'}
            </span>
          </div>
          {hudSnap && (
            <div className="coord-readout">
              <span>
                GT ({hudSnap.poseGt[0].toFixed(1)}, {hudSnap.poseGt[1].toFixed(1)},{' '}
                {hudSnap.poseGt[2].toFixed(2)} m)
              </span>
              <span>剩余 {hudSnap.remainingDistM.toFixed(1)} m</span>
              <span>
                {sceneInfo.shortName} · {sceneInfo.extentM[0].toFixed(1)}×
                {sceneInfo.extentM[1].toFixed(1)} m · {sceneInfo.obstacleCount} 物理障碍体
              </span>
            </div>
          )}
        </div>
      </div>
    );
  }
);
