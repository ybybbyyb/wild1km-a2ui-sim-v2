import { bindAgent, skipAgentDraw } from './kosmo/agent';
import { StrictMode, useEffect, useMemo, useRef, useState } from 'react';
import { createRoot } from 'react-dom/client';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { MeshoptDecoder } from 'three/examples/jsm/libs/meshopt_decoder.module.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { loadDetailedRobotRig, type AnimatedRobotRig } from './sim/detailedModels';
import { sampleTerrainHeight } from './sim/terrainLoader';
import { loadIndoorScanScene } from './sim/indoorScan';
import { createDefaultUnderlyingModules } from './sim/profiles';
import { RsiSimulationEngine } from './sim/rsiEngine';
import {
  TRENCH_PHYSICS_ENGINE_ID,
  TRENCH_PHYSICS_IS_PHYSX,
  TRENCH_PHYSICS_MODEL_NOTE,
  TrenchSurfaceClass,
  formatTrenchSurfaceClass,
  type TrenchSupportPatch,
} from './sim/trenchPhysics';
import type { SimConfig, SimSnapshot, TerrainData } from './sim/types';
import './trenchPreview.css';

type ScenarioId =
  | 'low_kerb'
  | 'forced_open_trench_from_deck'
  | 'normal_planner_deck_edge_avoid'
  | 'cover_plate_on_deck_support'
  | 'normal_ground_baseline'
  | 'forced_open_trench'
  | 'normal_planner_edge_avoid'
  | 'cover_plate_support';

interface PreviewScenarioSpec {
  id: ScenarioId;
  label: string;
  startPose: [number, number, number, number];
  goalXY: [number, number];
  goalSuccessRadiusM?: number;
  forcedDrive: { vMps: number; wRadps: number; bypassEdgeGuard: boolean } | null;
  trenchPhysicsEnabled: boolean;
}

type CameraPreset = 'rim' | 'trench' | 'cover' | 'follow';

const SCENARIO_ORDER: ScenarioId[] = [
  'low_kerb',
  'forced_open_trench_from_deck',
  'normal_planner_deck_edge_avoid',
  'cover_plate_on_deck_support',
  'normal_ground_baseline',
  'forced_open_trench',
  'normal_planner_edge_avoid',
  'cover_plate_support',
];

const DEFAULT_FALLBACK_SCENARIOS: Record<ScenarioId, PreviewScenarioSpec> = {
  low_kerb: {
    id: 'low_kerb',
    label: '跨越低路缘（约 12 cm）',
    startPose: [20.55, -1.225, -0.152, 0],
    goalXY: [22.85, -1.225],
    goalSuccessRadiusM: 0.15,
    forcedDrive: null,
    trenchPhysicsEnabled: true,
  },
  forced_open_trench_from_deck: {
    id: 'forced_open_trench_from_deck',
    label: '1A. 盖板台面强制越无盖开口 (v2 实跌)',
    startPose: [24.32, -1.225, 0.1394, Math.PI / 2],
    goalXY: [24.32, 0.8],
    forcedDrive: { vMps: 0.85, wRadps: 0, bypassEdgeGuard: true },
    trenchPhysicsEnabled: true,
  },
  normal_planner_deck_edge_avoid: {
    id: 'normal_planner_deck_edge_avoid',
    label: '2A. 同盖板初态正常规划 (沟沿安全停)',
    startPose: [24.32, -1.225, 0.1394, Math.PI / 2],
    goalXY: [24.32, 0.8],
    forcedDrive: null,
    trenchPhysicsEnabled: true,
  },
  cover_plate_on_deck_support: {
    id: 'cover_plate_on_deck_support',
    label: '3A. 真实盖板上方行进支撑 (0.139m 平面)',
    startPose: [23.95, -1.225, 0.1394, 0],
    goalXY: [24.65, -1.225],
    goalSuccessRadiusM: 0.15,
    forcedDrive: null,
    trenchPhysicsEnabled: true,
  },
  normal_ground_baseline: {
    id: 'normal_ground_baseline',
    label: '4. 正常实地基准巡检',
    startPose: [28.15, -2.75, -0.2016, 1.5708],
    goalXY: [28.15, 0.25],
    forcedDrive: null,
    trenchPhysicsEnabled: true,
  },
  forced_open_trench: {
    id: 'forced_open_trench',
    label: '1B. 原地面强制接近沟口 (y=-4.7)',
    startPose: [22.92, -4.7, -0.2556, 0],
    goalXY: [25.9, -4.7],
    forcedDrive: { vMps: 0.85, wRadps: 0, bypassEdgeGuard: true },
    trenchPhysicsEnabled: true,
  },
  normal_planner_edge_avoid: {
    id: 'normal_planner_edge_avoid',
    label: '2B. 原地面正常规划 (0.20m台阶前停)',
    startPose: [22.92, -4.7, -0.2556, 0],
    goalXY: [25.9, -4.7],
    forcedDrive: null,
    trenchPhysicsEnabled: true,
  },
  cover_plate_support: {
    id: 'cover_plate_support',
    label: '3B. 盖板高差约 32 cm · 台阶前停车',
    startPose: [22.8, -1.225, -0.1774, 0],
    goalXY: [25.85, -1.225],
    forcedDrive: null,
    trenchPhysicsEnabled: true,
  },
};

interface RegressionSummaryFile {
  generatedAt?: string;
  physicsEngine?: string;
  isPhysX?: boolean;
  geometryVerificationGate?: {
    passed?: boolean;
    status?: string;
    failedChecks?: string[];
  };
  independentPhysicsPassed?: boolean;
  scenarios?: Record<
    string,
    {
      passed?: boolean;
      status?: string;
      minZ?: number;
      dropDepthM?: number;
      peakDropDepthM?: number;
      minVzMps?: number;
      fellIntoTrench?: boolean;
      avoidanceOutcome?: string;
      stopReason?: string;
    }
  >;
  routes12?: {
    total?: number;
    cleanPassed?: number;
  };
}

function buildInitialConfig(spec: PreviewScenarioSpec): SimConfig {
  return {
    sceneId: 'indoor_kosmo1124',
    robotId: 'go2',
    slamId: 'fast_lio2',
    mappingId: 'coremem_dual',
    rsiNavEnabled: true,
    rsiNavModuleId: 'regime_cegis_54d',
    underlyingModules: createDefaultUnderlyingModules('regime_cegis_54d', 'ts_demo_template'),
    routeId: 'K1124-01',
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: spec.goalXY,
    goalSuccessRadiusM: spec.goalSuccessRadiusM,
    trenchPhysicsEnabled: true,
    forcedDrive: spec.forcedDrive,
  };
}

function buildSupportOverlayPoints(patch: TrenchSupportPatch): THREE.Points {
  const { rows, cols, minX, minY, stepM } = patch.grid;
  const positions: number[] = [];
  const colors: number[] = [];

  for (let r = 0; r < rows; r += 2) {
    const wy = minY + r * stepM;
    for (let c = 0; c < cols; c += 2) {
      const idx = r * cols + c;
      const cls = patch.surfaceClass[idx];
      const wx = minX + c * stepM;
      let z = patch.topSupportZ[idx];
      let cr = 0.25;
      let cg = 0.72;
      let cb = 0.55;

      if (cls === TrenchSurfaceClass.OPEN_TRENCH) {
        z = Number.isFinite(patch.bottomZ[idx]) ? patch.bottomZ[idx] : patch.trenchBottomMedianZ ?? -0.93;
        cr = 0.96;
        cg = 0.25;
        cb = 0.28;
      } else if (cls === TrenchSurfaceClass.COVER_PLATE) {
        z = Number.isFinite(patch.upperDeckZ[idx]) ? patch.upperDeckZ[idx] : z;
        cr = 0.14;
        cg = 0.86;
        cb = 0.95;
      } else if (cls === TrenchSurfaceClass.TRENCH_WALL) {
        z = Number.isFinite(patch.wallTopZ[idx]) ? patch.wallTopZ[idx] : z;
        cr = 0.98;
        cg = 0.72;
        cb = 0.18;
      } else if (cls === TrenchSurfaceClass.OBSTACLE_HIGH) {
        cr = 0.98;
        cg = 0.45;
        cb = 0.12;
      } else if (cls === TrenchSurfaceClass.UNKNOWN) {
        z = patch.groundRefZ;
        cr = 0.72;
        cg = 0.45;
        cb = 0.96;
      }

      if (!Number.isFinite(z)) z = patch.groundRefZ;
      positions.push(wx, z + 0.018, -wy);
      colors.push(cr, cg, cb);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  const mat = new THREE.PointsMaterial({
    size: 0.075,
    vertexColors: true,
    transparent: true,
    opacity: 0.88,
  });
  return new THREE.Points(geo, mat);
}

function buildWallSegmentsGroup(patch: TrenchSupportPatch): THREE.LineSegments {
  const verts: number[] = [];
  for (const s of patch.wallSegments) {
    // Convert Z-up (x, y, z) -> Three.js (x, z, -y)
    // Bottom edge, top edge, and vertical end pillars
    verts.push(s.x0, s.zBottom, -s.y0, s.x1, s.zBottom, -s.y1);
    verts.push(s.x0, s.zTop, -s.y0, s.x1, s.zTop, -s.y1);
    verts.push(s.x0, s.zBottom, -s.y0, s.x0, s.zTop, -s.y0);
    verts.push(s.x1, s.zBottom, -s.y1, s.x1, s.zTop, -s.y1);
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
  const mat = new THREE.LineBasicMaterial({ color: 0xfbbf24, transparent: true, opacity: 0.9 });
  return new THREE.LineSegments(geo, mat);
}

function TrenchCandidatePreviewApp() {
  const canvasHostRef = useRef<HTMLDivElement | null>(null);
  const engineRef = useRef<RsiSimulationEngine | null>(null);
  const terrainRef = useRef<TerrainData | null>(null);
  const scenarioSpecRef = useRef<PreviewScenarioSpec>(
    DEFAULT_FALLBACK_SCENARIOS.forced_open_trench_from_deck
  );
  const groundRefZRef = useRef<number>(-0.176);
  const animPlayingRef = useRef<boolean>(false);
  const speedRef = useRef<number>(0.5);
  const followCameraRef = useRef<boolean>(false);

  const sceneObjsRef = useRef<{
    scene: THREE.Scene;
    camera: THREE.PerspectiveCamera;
    controls: OrbitControls;
    candidateGroup: THREE.Group;
    rawSolidGroup: THREE.Group;
    supportOverlay: THREE.Points | null;
    wallWireframe: THREE.LineSegments | null;
    robotAnchor: THREE.Group;
    rig: AnimatedRobotRig | null;
    planLine: THREE.Line;
    gtLine: THREE.Line;
    goalMarker: THREE.Mesh;
    footMarkers: THREE.Mesh[];
  } | null>(null);

  const [loadError, setLoadError] = useState<string | null>(null);
  const [loadingMsg, setLoadingMsg] = useState<string>('正在加载 Kosmo1124 场景与 0.05m 电缆沟支撑层...');
  const [scenarioId, setScenarioId] = useState<ScenarioId>('forced_open_trench_from_deck');
  const [playing, setPlaying] = useState<boolean>(false);
  const [playbackSpeed, setPlaybackSpeed] = useState<number>(0.5);
  const [cameraPreset, setCameraPreset] = useState<CameraPreset>('cover');
  const [useCandidateVisual, setUseCandidateVisual] = useState<boolean>(true);
  const [showSupportGrid, setShowSupportGrid] = useState<boolean>(true);
  const [showWallSegments, setShowWallSegments] = useState<boolean>(true);
  const [snap, setSnap] = useState<SimSnapshot | null>(null);
  const [patchMeta, setPatchMeta] = useState<TrenchSupportPatch | null>(null);
  const [regressionSummary, setRegressionSummary] = useState<RegressionSummaryFile | null>(null);

  const scenarios = useMemo<Record<ScenarioId, PreviewScenarioSpec>>(() => {
    const out: Record<ScenarioId, PreviewScenarioSpec> = { ...DEFAULT_FALLBACK_SCENARIOS };
    const src = patchMeta?.scenarios;
    if (src) {
      for (const id of [
        'forced_open_trench',
        'normal_planner_edge_avoid',
        'cover_plate_support',
        'normal_ground_baseline',
      ] as const) {
        const s = src[id];
        if (s) {
          out[id] = {
            ...DEFAULT_FALLBACK_SCENARIOS[id],
            startPose: s.startPose,
            goalXY: s.goalXY,
            forcedDrive: s.forcedDrive,
            trenchPhysicsEnabled: s.trenchPhysicsEnabled,
          };
        }
      }
    }
    return out;
  }, [patchMeta]);

  const applyCameraPreset = (preset: CameraPreset) => {
    setCameraPreset(preset);
    followCameraRef.current = preset === 'follow';
    const objs = sceneObjsRef.current;
    if (!objs) return;
    if (preset === 'rim') {
      objs.camera.position.set(20.8, 2.25, 6.9);
      objs.controls.target.set(24.2, -0.35, 4.7);
      objs.controls.update();
    } else if (preset === 'trench') {
      objs.camera.position.set(24.3, 3.8, 8.2);
      objs.controls.target.set(24.35, -0.5, 1.5);
      objs.controls.update();
    } else if (preset === 'cover') {
      objs.camera.position.set(21.4, 2.6, 2.8);
      objs.controls.target.set(24.3, 0.0, 1.225);
      objs.controls.update();
    }
  };

  const syncSceneFromSnapshot = (nextSnap: SimSnapshot) => {
    setSnap({
      ...nextSnap,
      gtPath: [...nextSnap.gtPath],
      plannedPath: [...nextSnap.plannedPath],
    });

    const objs = sceneObjsRef.current;
    if (!objs) return;

    const [gx, gy, gz, gyaw] = nextSnap.poseGt;
    objs.robotAnchor.position.set(gx, gz, -gy);

    const [roll, pitch] = nextSnap.poseAttitude ?? [0, 0];
    const cy = Math.cos(gyaw);
    const sy = Math.sin(gyaw);
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    const cr = Math.cos(roll);
    const sr = Math.sin(roll);
    const fwdVec = new THREE.Vector3(cy * cp, -sp, -(sy * cp)).normalize();
    const upVec = new THREE.Vector3(
      cy * sp * cr + sy * sr,
      cp * cr,
      -(sy * sp * cr - cy * sr)
    ).normalize();
    const rightVec = new THREE.Vector3().crossVectors(fwdVec, upVec).normalize();
    const rotMat = new THREE.Matrix4().makeBasis(fwdVec, upVec, rightVec);
    objs.robotAnchor.quaternion.setFromRotationMatrix(rotMat);
    objs.rig?.updateGait(nextSnap.velocityMps, 0, nextSnap.simTimeSec);

    const updateLine = (line: THREE.Line, pts: Array<[number, number, number]>, yOff: number) => {
      if (pts.length < 2) {
        line.visible = false;
        return;
      }
      line.visible = true;
      const arr = new Float32Array(pts.length * 3);
      for (let i = 0; i < pts.length; i++) {
        arr[i * 3] = pts[i][0];
        arr[i * 3 + 1] = pts[i][2] + yOff;
        arr[i * 3 + 2] = -pts[i][1];
      }
      line.geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3));
      line.geometry.computeBoundingSphere();
    };
    updateLine(objs.planLine, nextSnap.plannedPath, 0.05);
    updateLine(objs.gtLine, nextSnap.gtPath, 0.08);

    const spec = scenarioSpecRef.current;
    const goalZ = terrainRef.current
      ? sampleTerrainHeight(terrainRef.current, ...spec.goalXY) : groundRefZRef.current;
    objs.goalMarker.position.set(spec.goalXY[0], goalZ + 0.15, -spec.goalXY[1]);

    const feet = nextSnap.trenchTelemetry?.feet ?? [];
    for (let i = 0; i < objs.footMarkers.length; i++) {
      const m = objs.footMarkers[i];
      const f = feet[i];
      if (!f) {
        m.visible = false;
        continue;
      }
      m.visible = true;
      m.position.set(f.wx, f.footZ + 0.02, -f.wy);
      (m.material as THREE.MeshBasicMaterial).color.setHex(f.inContact ? 0x34d399 : 0xef4444);
    }

    if (followCameraRef.current) {
      const fx = Math.cos(gyaw);
      const fy = Math.sin(gyaw);
      objs.camera.position.set(gx - 2.7 * fx, gz + 1.45, -gy + 2.7 * fy);
      objs.controls.target.set(gx + 0.4 * fx, gz - 0.15, -gy - 0.4 * fy);
      objs.controls.update();
    }
  };

  const activateScenario = (id: ScenarioId) => {
    const engine = engineRef.current;
    if (!engine) return;
    animPlayingRef.current = false;
    setPlaying(false);
    setScenarioId(id);
    const spec = scenarios[id];
    scenarioSpecRef.current = spec;
    engine.setCustomStartPose([spec.startPose[0], spec.startPose[1], spec.startPose[3]]);
    engine.updateConfig({
      customGoal: spec.goalXY,
      goalSuccessRadiusM: spec.goalSuccessRadiusM,
      forcedDrive: spec.forcedDrive,
      trenchPhysicsEnabled: true,
    });
    engine.resetSimulation();
    syncSceneFromSnapshot(engine.getSnapshot());
    if (id === 'low_kerb') {
      applyCameraPreset('follow');
    } else if (
      id === 'cover_plate_support' ||
      id === 'cover_plate_on_deck_support' ||
      id === 'forced_open_trench_from_deck' ||
      id === 'normal_planner_deck_edge_avoid'
    ) {
      applyCameraPreset('cover');
    } else if (id === 'normal_ground_baseline') {
      applyCameraPreset('trench');
    } else {
      applyCameraPreset('rim');
    }
  };

  useEffect(() => {
    speedRef.current = playbackSpeed;
  }, [playbackSpeed]);

  useEffect(() => {
    const objs = sceneObjsRef.current;
    if (!objs) return;
    objs.candidateGroup.visible = useCandidateVisual;
    objs.rawSolidGroup.visible = !useCandidateVisual;
    if (objs.supportOverlay) objs.supportOverlay.visible = showSupportGrid;
    if (objs.wallWireframe) objs.wallWireframe.visible = showWallSegments;
  }, [useCandidateVisual, showSupportGrid, showWallSegments]);

  useEffect(() => {
    let disposed = false;
    let rafId = 0;

    const host = canvasHostRef.current;
    if (!host) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x09111f);
    const camera = new THREE.PerspectiveCamera(
      52,
      Math.max(1, host.clientWidth) / Math.max(1, host.clientHeight),
      0.05,
      180
    );
    camera.position.set(21.4, 2.6, 2.8);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(host.clientWidth, host.clientHeight);
    renderer.shadowMap.enabled = true;
    host.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.target.set(24.3, 0.0, 1.225);
    controls.update();

    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.15);
    const sun = new THREE.DirectionalLight(0xfff7ed, 2.1);
    sun.position.set(16, 28, 18);
    scene.add(hemi, sun);

    const candidateGroup = new THREE.Group();
    const rawSolidGroup = new THREE.Group();
    rawSolidGroup.visible = false;
    const robotAnchor = new THREE.Group();
    scene.add(candidateGroup, rawSolidGroup, robotAnchor);

    const planLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x38bdf8 })
    );
    const gtLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0xf43f5e })
    );
    const goalMarker = new THREE.Mesh(
      new THREE.CylinderGeometry(0.14, 0.14, 0.3, 16),
      new THREE.MeshBasicMaterial({ color: 0x34d399, wireframe: true })
    );
    scene.add(planLine, gtLine, goalMarker);

    const footMarkers: THREE.Mesh[] = [];
    for (let i = 0; i < 4; i++) {
      const m = new THREE.Mesh(
        new THREE.SphereGeometry(0.036, 12, 12),
        new THREE.MeshBasicMaterial({ color: 0x34d399 })
      );
      m.visible = false;
      scene.add(m);
      footMarkers.push(m);
    }

    sceneObjsRef.current = {
      scene,
      camera,
      controls,
      candidateGroup,
      rawSolidGroup,
      supportOverlay: null,
      wallWireframe: null,
      robotAnchor,
      rig: null,
      planLine,
      gtLine,
      goalMarker,
      footMarkers,
    };

    const loadGlbIntoGroup = async (url: string, targetGroup: THREE.Group) => {
      const loader = new GLTFLoader();
      loader.setMeshoptDecoder(MeshoptDecoder);
      const gltf = await loader.loadAsync(url);
      if (disposed) return;
      const root = gltf.scene;
      root.rotation.x = -Math.PI / 2;
      root.traverse((obj) => {
        if ((obj as THREE.Mesh).isMesh) {
          const m = obj as THREE.Mesh;
          if (!m.geometry.attributes.normal) m.geometry.computeVertexNormals();
          m.material = new THREE.MeshStandardMaterial({
            vertexColors: Boolean(m.geometry.attributes.color),
            color: m.geometry.attributes.color ? 0xffffff : 0xcbd5e1,
            roughness: 0.85,
            metalness: 0.04,
            side: THREE.DoubleSide,
          });
        }
      });
      targetGroup.add(root);
    };

    Promise.all([
      loadIndoorScanScene('indoor_kosmo1124', { loadTrenchCandidate: true }),
      loadDetailedRobotRig('go2'),
      fetch('/assets/indoor-scans/indoor_kosmo1124/trench_candidate/regression_summary_v3.json')
        .then(async (r) => {
          if (r.ok) {
            const v3 = await r.json();
            return { ...v3, independentPhysicsPassed: v3.v3CoreAndRoutesPassed, scenarios: v3.coreScenarios } as RegressionSummaryFile;
          }
          const r2 = await fetch('/assets/indoor-scans/indoor_kosmo1124/trench_candidate/regression_summary_v2.json');
          if (r2.ok) return await r2.json() as RegressionSummaryFile;
          const r1 = await fetch('/assets/indoor-scans/indoor_kosmo1124/trench_candidate/regression_summary.json');
          return r1.ok ? await r1.json() as RegressionSummaryFile : null;
        })
        .catch(() => null),
    ])
      .then(async ([terrain, rig, regJson]) => {
        if (disposed) return;
        terrainRef.current = terrain;
        groundRefZRef.current = terrain.trenchSupport?.groundRefZ ?? -0.176;
        setPatchMeta(terrain.trenchSupport ?? null);
        setRegressionSummary(regJson);

        const objs = sceneObjsRef.current;
        if (!objs) return;

        objs.rig = rig;
        objs.robotAnchor.add(rig.group);

        if (terrain.trenchSupport) {
          const overlay = buildSupportOverlayPoints(terrain.trenchSupport);
          const walls = buildWallSegmentsGroup(terrain.trenchSupport);
          objs.supportOverlay = overlay;
          objs.wallWireframe = walls;
          objs.scene.add(overlay, walls);
        }

        const initSpec = DEFAULT_FALLBACK_SCENARIOS.forced_open_trench_from_deck;
        scenarioSpecRef.current = initSpec;
        const engine = new RsiSimulationEngine(terrain, buildInitialConfig(initSpec));
        engine.setCustomStartPose([initSpec.startPose[0], initSpec.startPose[1], initSpec.startPose[3]]);
        engine.resetSimulation();
        engineRef.current = engine;
        syncSceneFromSnapshot(engine.getSnapshot());

        setLoadingMsg('正在载入 solid_trench_candidate.glb 候选几何...');
        const baseAsset = '/assets/indoor-scans/indoor_kosmo1124/';
        const candUrl = `${baseAsset}${terrain.trenchSupport?.candidateVisualFile ?? 'solid_trench_candidate.glb'}`;
        await loadGlbIntoGroup(candUrl, objs.candidateGroup);
        void loadGlbIntoGroup(`${baseAsset}solid.glb`, objs.rawSolidGroup);
        setLoadingMsg('');
      })
      .catch((err: unknown) => {
        if (disposed) return;
        const msg = err instanceof Error ? err.message : String(err);
        setLoadError(msg);
        setLoadingMsg('');
      });

    let lastMs = performance.now();
    let accSec = 0;
    const tick = (nowMs: number) => {
      rafId = requestAnimationFrame(tick);
      const dtReal = Math.min(0.05, Math.max(0, (nowMs - lastMs) / 1000));
      lastMs = nowMs;

      const engine = engineRef.current;
      if (engine && animPlayingRef.current && engine.getSnapshot().status === 'running') {
        accSec += dtReal * speedRef.current;
        const fixedDt = 0.02;
        let stepped = false;
        let guard = 0;
        while (accSec >= fixedDt && guard < 4 && engine.getSnapshot().status === 'running') {
          engine.step(fixedDt);
          accSec -= fixedDt;
          guard++;
          stepped = true;
        }
        if (engine.getSnapshot().status !== 'running') {
          animPlayingRef.current = false;
          setPlaying(false);
        }
        if (stepped) {
          syncSceneFromSnapshot(engine.getSnapshot());
        }
      }

      if (skipAgentDraw(nowMs, animPlayingRef.current)) return;
      controls.update();
      renderer.render(scene, camera);
    };
    rafId = requestAnimationFrame(tick);

    const onResize = () => {
      if (!host) return;
      camera.aspect = Math.max(1, host.clientWidth) / Math.max(1, host.clientHeight);
      camera.updateProjectionMatrix();
      renderer.setSize(host.clientWidth, host.clientHeight);
    };
    window.addEventListener('resize', onResize);

    return () => {
      disposed = true;
      cancelAnimationFrame(rafId);
      window.removeEventListener('resize', onResize);
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === host) {
        host.removeChild(renderer.domElement);
      }
    };
  }, []);

  const handleTogglePlay = () => {
    const engine = engineRef.current;
    if (!engine) return;
    if (animPlayingRef.current) {
      engine.pause();
      animPlayingRef.current = false;
      setPlaying(false);
      syncSceneFromSnapshot(engine.getSnapshot());
      return;
    }
    const st = engine.getSnapshot().status;
    if (st === 'arrived' || st === 'stopped_blocked' || st === 'timeout') {
      engine.resetSimulation();
    }
    engine.start();
    animPlayingRef.current = true;
    setPlaying(true);
    syncSceneFromSnapshot(engine.getSnapshot());
  };

  const handleSingleStep = () => {
    const engine = engineRef.current;
    if (!engine) return;
    animPlayingRef.current = false;
    setPlaying(false);
    if (engine.getSnapshot().status === 'ready' || engine.getSnapshot().status === 'paused') {
      engine.start();
    }
    if (engine.getSnapshot().status === 'running') {
      engine.step(0.02);
    }
    syncSceneFromSnapshot(engine.getSnapshot());
  };

  const handleReset = () => {
    const engine = engineRef.current;
    if (!engine) return;
    animPlayingRef.current = false;
    setPlaying(false);
    engine.resetSimulation();
    syncSceneFromSnapshot(engine.getSnapshot());
  };

  useEffect(() => {
    const engine = engineRef.current, terrain = terrainRef.current;
    if (!engine || !terrain || loadingMsg || loadError) return;
    return bindAgent({
      engine, terrain, page: 'trench',
      list: () => SCENARIO_ORDER.map(id => scenarios[id]),
      selected: () => scenarioSpecRef.current.id,
      select: id => activateScenario(id as ScenarioId),
      sync: () => {
        const snapshot = engine.getSnapshot();
        animPlayingRef.current = snapshot.status === 'running';
        setPlaying(animPlayingRef.current);
        syncSceneFromSnapshot(snapshot);
      }
    });
  }, [loadingMsg, loadError, scenarios]);

  const telem = snap?.trenchTelemetry;
  const geomPassed = Boolean(patchMeta?.verificationPassed);

  return (
    <div className="tp-shell">
      <aside className="tp-sidebar">
        <div className="tp-header">
          <a style={{color:'#82cfff'}} href="/index.html?scene=indoor_kosmo1124&amp;visual=solid&amp;nav=mapped">← 返回变电站</a>
          <h1>Kosmo1124 电缆沟与低路缘</h1>
          <div className="tp-sub">
            排水沟仿真实验 ({patchMeta?.candidateVisualFile ?? 'solid_trench_candidate.glb'}) · 几何完整验收待完成
          </div>
        </div>

        <div className={`tp-banner ${geomPassed ? 'ok' : 'hold'}`}>
          <div>
            <strong>几何门控状态：</strong>
            {geomPassed ? 'PASS' : 'GEOMETRY HOLD (verificationPassed=false)'}
          </div>
          <div>
            {geomPassed
              ? '严格几何开窗与可达性检查通过。'
              : '0.34m 严格 BFS 检查 openPairDerived=false，保留 HOLD 状态；以下物理对照属于独立落体/支撑诊断，不代表放行整场自动绕行。'}
          </div>
        </div>

        <div className="tp-banner physics">
          <div>
            <strong>动力学引擎：</strong>
            {TRENCH_PHYSICS_ENGINE_ID} (isPhysX={String(TRENCH_PHYSICS_IS_PHYSX)})
          </div>
          <div>{TRENCH_PHYSICS_MODEL_NOTE}</div>
        </div>

        {loadError && <div className="tp-banner hold">加载失败: {loadError}</div>}

        <div className="tp-card">
          <div className="tp-card-title">Go2 地面与沟沿对照</div>
          <div className="tp-btn-col">
            {SCENARIO_ORDER.map((id) => (
              <button
                key={id}
                type="button"
                className={`tp-btn ${scenarioId === id ? 'active' : ''}`}
                onClick={() => activateScenario(id)}
              >
                {scenarios[id].label}
              </button>
            ))}
          </div>
        </div>

        <div className="tp-card">
          <div className="tp-card-title">仿真与视角控制</div>
          <div className="tp-row" style={{ marginBottom: 6 }}>
            <button type="button" className="tp-btn primary" onClick={handleTogglePlay}>
              {playing ? '暂停' : '运行场景'}
            </button>
            <button type="button" className="tp-btn" onClick={handleSingleStep}>
              单步 +0.02s
            </button>
            <button type="button" className="tp-btn warn" onClick={handleReset}>
              重置初态
            </button>
          </div>
          <div className="tp-row" style={{ marginBottom: 6 }}>
            {[0.25, 0.5, 1.0].map((sp) => (
              <button
                key={sp}
                type="button"
                className={`tp-btn ${playbackSpeed === sp ? 'active' : ''}`}
                onClick={() => setPlaybackSpeed(sp)}
              >
                {sp}x
              </button>
            ))}
          </div>
          <div className="tp-row" style={{ marginBottom: 6 }}>
            {(
              [
                ['rim', '沟沿近景'],
                ['trench', '沟内纵览'],
                ['cover', '盖板俯视'],
                ['follow', '跟随机器人'],
              ] as Array<[CameraPreset, string]>
            ).map(([k, lbl]) => (
              <button
                key={k}
                type="button"
                className={`tp-btn ${cameraPreset === k ? 'active' : ''}`}
                onClick={() => applyCameraPreset(k)}
              >
                {lbl}
              </button>
            ))}
          </div>
          <div className="tp-row">
            <button
              type="button"
              className={`tp-btn ${useCandidateVisual ? 'active' : ''}`}
              onClick={() => setUseCandidateVisual((v) => !v)}
            >
              {useCandidateVisual ? '视觉: 候选开窗固模' : '视觉: 原始 solid.glb'}
            </button>
            <button
              type="button"
              className={`tp-btn ${showSupportGrid ? 'active' : ''}`}
              onClick={() => setShowSupportGrid((v) => !v)}
            >
              0.05m支撑层
            </button>
            <button
              type="button"
              className={`tp-btn ${showWallSegments ? 'active' : ''}`}
              onClick={() => setShowWallSegments((v) => !v)}
            >
              3D沟壁框线
            </button>
          </div>
        </div>

        <div className="tp-card">
          <div className="tp-card-title">实时重力与接触遥测</div>
          <div className="tp-grid-2">
            <div className="tp-kv">
              <span>状态</span>
              <span>{snap?.status ?? 'loading'}</span>
            </div>
            <div className="tp-kv">
              <span>仿真时间</span>
              <span>{(snap?.simTimeSec ?? 0).toFixed(2)} s</span>
            </div>
            <div className="tp-kv">
              <span>Z 高程</span>
              <span>{(snap?.poseGt[2] ?? 0).toFixed(3)} m</span>
            </div>
            <div className="tp-kv">
              <span>竖向速度 vz</span>
              <span>{(telem?.verticalVelMps ?? 0).toFixed(3)} m/s</span>
            </div>
            <div className="tp-kv">
              <span>最低高程 minZ</span>
              <span>{(telem?.minZ ?? 0).toFixed(3)} m</span>
            </div>
            <div className="tp-kv">
              <span>最大下落(峰值)</span>
              <span>{(telem?.peakDropDepthM ?? 0).toFixed(3)} m</span>
            </div>
            <div className="tp-kv">
              <span>最小 vz</span>
              <span>{(telem?.minVzMps ?? 0).toFixed(3)} m/s</span>
            </div>
            <div className="tp-kv">
              <span>俯仰 / 横滚</span>
              <span>
                {(telem?.pitchDeg ?? 0).toFixed(1)}° / {(telem?.rollDeg ?? 0).toFixed(1)}°
              </span>
            </div>
            <div className="tp-kv">
              <span>支撑脚</span>
              <span>
                {telem?.supportedFeetCount ?? 0} / {telem?.totalFeetCount ?? 4}
              </span>
            </div>
            <div className="tp-kv">
              <span>跌入沟底判定</span>
              <span>{telem?.fellIntoTrench ? 'YES' : 'NO'}</span>
            </div>
            <div className="tp-kv">
              <span>首次失撑</span>
              <span>
                {telem?.firstSupportLossTimeSec !== null && telem?.firstSupportLossTimeSec !== undefined
                  ? `${telem.firstSupportLossTimeSec.toFixed(2)} s`
                  : '-'}
              </span>
            </div>
            <div className="tp-kv">
              <span>首次落底 / 碰壁</span>
              <span>
                {telem?.firstBottomContactTimeSec !== null && telem?.firstBottomContactTimeSec !== undefined
                  ? `${telem.firstBottomContactTimeSec.toFixed(2)}s`
                  : '-'}
                {' / '}
                {telem?.firstWallContactTimeSec !== null && telem?.firstWallContactTimeSec !== undefined
                  ? `${telem.firstWallContactTimeSec.toFixed(2)}s`
                  : '-'}
              </span>
            </div>
          </div>
          <div style={{ marginTop: 6, fontSize: 11, color: '#cbd5e1' }}>
            <div>stopReason: {telem?.stopReason ?? 'none'}</div>
            <div style={{ color: '#94a3b8', marginTop: 2 }}>{snap?.statusMessage ?? ''}</div>
          </div>
        </div>

        <div className="tp-card">
          <div className="tp-card-title">4脚高分辨率接触状态 (0.05m)</div>
          <table className="tp-table">
            <thead>
              <tr>
                <th>脚</th>
                <th>类别</th>
                <th>footZ</th>
                <th>supZ</th>
                <th>接触</th>
              </tr>
            </thead>
            <tbody>
              {(telem?.feet ?? []).map((f) => (
                <tr key={f.name}>
                  <td>{f.name}</td>
                  <td>{formatTrenchSurfaceClass(f.surfaceClass)}</td>
                  <td>{f.footZ.toFixed(3)}</td>
                  <td>{Number.isFinite(f.supportZ) ? f.supportZ.toFixed(3) : 'NaN'}</td>
                  <td>
                    <span className={`tp-pill ${f.inContact ? 'ok' : 'bad'}`}>
                      {f.inContact ? '支撑' : '悬空'}
                    </span>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>

        {regressionSummary && (
          <div className="tp-card">
            <div className="tp-card-title">历史回归记录（地面校正前）</div>
            <div style={{ fontSize: 11, marginBottom: 6 }}>
              <span>独立物理/12路线检查: </span>
              <span className={`tp-pill ${regressionSummary.independentPhysicsPassed ? 'ok' : 'bad'}`}>
                {regressionSummary.independentPhysicsPassed ? 'PASS' : 'FAIL'}
              </span>{' '}
              <span className="tp-pill hold">
                几何门: {regressionSummary.geometryVerificationGate?.status ?? 'HOLD'}
              </span>
            </div>
            {regressionSummary.routes12 && (
              <div style={{ fontSize: 11, color: '#cbd5e1', marginBottom: 4 }}>
                原12条路线 ({regressionSummary.routes12.cleanPassed}/{regressionSummary.routes12.total} 无碰撞无跌落)
              </div>
            )}
            <div style={{ fontSize: 11, color: '#94a3b8', lineHeight: 1.45 }}>
              {Object.entries(regressionSummary.scenarios ?? {}).map(([k, v]) => (
                <div key={k}>
                  • {k}: {v.passed ? 'PASS' : 'FAIL'} | {v.status} | minZ={v.minZ?.toFixed(3)}m |{' '}
                  {v.avoidanceOutcome ?? v.stopReason}
                </div>
              ))}
            </div>
          </div>
        )}
      </aside>

      <main className="tp-viewport">
        <div ref={canvasHostRef} className="tp-canvas-host" />
        <div className="tp-hud-overlay">
          {loadingMsg ? (
            <div>{loadingMsg}</div>
          ) : (
            <>
              <div>
                <strong>{scenarios[scenarioId].label}</strong>
              </div>
              <div>
                坐标 X={snap?.poseGt[0].toFixed(2) ?? '-'} Y={snap?.poseGt[1].toFixed(2) ?? '-'} Z=
                {snap?.poseGt[2].toFixed(3) ?? '-'}
              </div>
              <div>
                引擎={snap?.physicsEngine ?? '-'} · v={snap?.velocityMps.toFixed(2) ?? '0.00'} m/s · vz=
                {(snap?.verticalVelMps ?? 0).toFixed(2)} m/s
              </div>
            </>
          )}
        </div>
        <div className="tp-legend">
          <span>
            <i className="tp-dot" style={{ background: '#f87171' }} />
            OPEN_TRENCH (无盖)
          </span>
          <span>
            <i className="tp-dot" style={{ background: '#22d3ee' }} />
            COVER_PLATE (盖板)
          </span>
          <span>
            <i className="tp-dot" style={{ background: '#fbbf24' }} />
            TRENCH_WALL (沟壁/压顶)
          </span>
          <span>
            <i className="tp-dot" style={{ background: '#34d399' }} />
            SOLID_GROUND
          </span>
          <span>
            <i className="tp-dot" style={{ background: '#c084fc' }} />
            UNKNOWN (缺测禁入)
          </span>
        </div>
      </main>
    </div>
  );
}

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <TrenchCandidatePreviewApp />
  </StrictMode>
);
