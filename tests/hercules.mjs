// Run from project root: node tests/hercules.mjs
// Set HERCULES_REQUIRE_REAL_ASSETS=1 to enforce real public/assets/hercules-outdoor/ verification.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { existsSync, readFileSync, statSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/hercules';",
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/herculesLiveStream';",
      "export * from './src/sim/rsiEngine';",
      "export * from './src/sim/profiles';",
      "export * from './src/sim/station';",
    ].join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const {
  loadHercules,
  parseNpyBuffer,
  buildHerculesObstacleInstances,
  detectHerculesGaussiansFormat,
  sampleTerrainHeight,
  HERCULES_DETAIL_TILE_M,
  HERCULES_GRASS_LOD_RADIUS_M,
  HERCULES_SURFEL_V2_BYTES,
  HERCULES_SURFEL_V2_FLOATS,
  HerculesLiveStreamClient,
  HERCULES_HARDWARE_OUTPUT_ENABLED,
  HERCULES_LIVESTREAM_SCHEMA,
  RsiSimulationEngine,
  SLAM_PROFILES,
  SCENE_PROFILES,
  bodyRadius,
} = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

function makeNpyBuffer(shape, descr, typedArray) {
  const shapeStr = shape.length === 1 ? `(${shape[0]},)` : `(${shape.join(', ')})`;
  let header = `{'descr': '${descr}', 'fortran_order': False, 'shape': ${shapeStr}, }`;
  const padLen = (16 - ((10 + header.length + 1) % 16)) % 16;
  header = header + ' '.repeat(padLen) + '\n';
  const headerBytes = Buffer.from(header, 'ascii');
  const preamble = Buffer.alloc(10);
  preamble.set([0x93, 0x4e, 0x55, 0x4d, 0x50, 0x59, 1, 0]);
  preamble.writeUInt16LE(headerBytes.length, 8);
  const dataBytes = Buffer.from(typedArray.buffer, typedArray.byteOffset, typedArray.byteLength);
  const combined = Buffer.concat([preamble, headerBytes, dataBytes]);
  return combined.buffer.slice(combined.byteOffset, combined.byteOffset + combined.byteLength);
}

assert.ok(SCENE_PROFILES.hercules_outdoor, 'hercules_outdoor must be registered in SCENE_PROFILES');
assert.equal(HERCULES_DETAIL_TILE_M, 2.5, 'Detail terrain micro tile must be exact 2.5m x 2.5m');
assert.equal(HERCULES_GRASS_LOD_RADIUS_M, 25.0, 'Near-field grass LOD ring must be 25.0m');
assert.equal(HERCULES_SURFEL_V2_BYTES, 64, 'surfel_2d_aniso_v2 must be 64 B/splat');

// Verify Phase 2 view-space normal shader fix, 25m grass InstancedMesh, and oriented 2D surfel quad in source
const herculesSrc = readFileSync('src/sim/hercules.ts', 'utf8');
assert.ok(
  herculesSrc.includes('(viewMatrix * vec4(worldPerturb, 0.0)).xyz'),
  'src/sim/hercules.ts must rotate world-space normal perturbation into view space via viewMatrix'
);
assert.ok(
  herculesSrc.includes('new THREE.InstancedMesh(grassTuftGeo'),
  'src/sim/hercules.ts must render near-field crossed grass cards with THREE.InstancedMesh'
);
assert.ok(
  herculesSrc.includes('new THREE.InstancedBufferGeometry()') &&
    herculesSrc.includes('aCenter + corner.x * aAxisU * 2.5 + corner.y * aAxisV * 2.5'),
  'src/sim/hercules.ts must render anisotropic oriented 2D surfels with InstancedBufferGeometry'
);
assert.ok(
  herculesSrc.includes('!tex.flipY && wrapMode === THREE.ClampToEdgeWrapping') &&
    herculesSrc.includes('uMacroAlbedoFlipY'),
  'src/sim/hercules.ts must invert V when KTX2Loader uploads flipY=false textures'
);
assert.ok(
  herculesSrc.includes('if (vSemantic < 0.5) alpha *= smoothstep(20.0, 34.0, vFogDepth);') &&
    herculesSrc.includes('if (alpha < 0.16) discard;'),
  'src/sim/hercules.ts surfelMat must apply near-field sem=0 distance fade smoothstep(20.0, 34.0, vFogDepth) with alpha < 0.16 discard'
);

// Build deterministic in-memory HERCULES fixture (unit test only, never written to public/)
const rows = 41;
const cols = 41;
const heightsF32 = new Float32Array(rows * cols);
const slopesF32 = new Float32Array(rows * cols);
const validU8 = new Uint8Array(rows * cols).fill(1);
for (let r = 0; r < rows; r++) {
  for (let c = 0; c < cols; c++) {
    const x = -20 + c;
    const y = -20 + r;
    heightsF32[r * cols + c] = 0.25 * Math.sin(x * 0.15) * Math.cos(y * 0.15);
    slopesF32[r * cols + c] = 2.0;
  }
}
const heightsNpy = makeNpyBuffer([rows, cols], '<f4', heightsF32);
const slopesNpy = makeNpyBuffer([rows, cols], '<f4', slopesF32);
const validNpy = makeNpyBuffer([rows, cols], '|u1', validU8);

const parsedHeights = parseNpyBuffer(heightsNpy);
assert.deepEqual(parsedHeights.shape, [rows, cols]);
assert.equal(parsedHeights.data.length, rows * cols);

// Build synthetic surfel_2d_aniso_v2 (16 float32 = 64 B/splat)
const mockGaussV2 = new Float32Array(16 * HERCULES_SURFEL_V2_FLOATS);
for (let i = 0; i < 16; i++) {
  const o = i * HERCULES_SURFEL_V2_FLOATS;
  mockGaussV2[o + 0] = -8 + i; // px
  mockGaussV2[o + 1] = 0; // py
  mockGaussV2[o + 2] = 1.2; // pz (>0.45m above terrain)
  mockGaussV2[o + 3] = 0.92; // opacity
  mockGaussV2[o + 4] = 0.18; // ux
  mockGaussV2[o + 5] = 0.0; // uy
  mockGaussV2[o + 6] = 0.04; // uz
  mockGaussV2[o + 7] = Math.hypot(0.18, 0.04); // sx
  mockGaussV2[o + 8] = 0.0; // vx
  mockGaussV2[o + 9] = 0.09; // vy
  mockGaussV2[o + 10] = 0.02; // vz
  mockGaussV2[o + 11] = Math.hypot(0.09, 0.02); // sy
  mockGaussV2[o + 12] = 0.35; // r
  mockGaussV2[o + 13] = 0.55; // g
  mockGaussV2[o + 14] = 0.28; // b
  mockGaussV2[o + 15] = 2; // tree_trunk
}
const detV2 = detectHerculesGaussiansFormat(mockGaussV2.byteLength, {
  gaussians_count: 16,
  gaussians_format: 'surfel_2d_aniso_v2',
});
assert.equal(detV2.format, 'surfel_2d_aniso_v2');
assert.equal(detV2.count, 16);

const validGlb = new Uint8Array(32);
new DataView(validGlb.buffer).setUint32(0, 0x46546c67, true); // 'glTF'

const mockMeta = {
  scene_id: 'hercules_outdoor',
  capture_source: 'hercules_official_hf_dataset',
  gaussians_count: 16,
  gaussians_format: 'surfel_2d_aniso_v2',
  gaussians_stride_bytes: 64,
  collision_triangles: 1200,
  collision_obstacle_count: 2,
  bounds_m: { minX: -20, maxX: 20, minY: -20, maxY: 20, minZ: -1, maxZ: 5 },
  lwir_available_in_hf_dataset: false,
};

const mockObstacles = {
  source: 'tsdf_static_only',
  height_band_m: [0.15, 0.45],
  obstacle_count: 2,
  obstacles: [
    {
      source_id: 'SM_Chestnut_01',
      kind: 'trees',
      x: 0.0,
      y: 0.0,
      z: 0.0,
      radius: 0.85,
      height_m: 3.5,
      z_range_m: [0.0, 3.5],
    },
    {
      source_id: 'SM_Stone_04',
      kind: 'rocks',
      x: 6.0,
      y: 5.5,
      z: 0.0,
      radius: 0.9,
      size_xy_m: [1.4, 0.9],
      yaw: 0.45,
      z_range_m: [0.0, 1.2],
    },
  ],
};

const mockGate = {
  bounds_m: mockMeta.bounds_m,
  mismatch_25cm_pct: 4.2,
  mismatch_12_5cm_pct: 6.8,
  passed: true,
};

const mockTasks = {
  schema: 'hercules-tasks/v1',
  seed: 20261222,
  usd: 'hercules_outdoor/collision_tsdf.glb',
  goal_success_radius_m: 1.5,
  splits: {
    dev: [
      {
        start_idx: 0,
        goal_idx: 1,
        start_xyz: [-12, -10, 0],
        goal_xyz: [10, -10, 0],
        goal_distance_m: 22.0,
        initial_yaw_rad: 0,
        elev_delta_m: 0,
        slope_ratio: 0.01,
        start_clearance_m: 4.5,
        goal_clearance_m: 4.5,
        corridor_obstacles: 0,
        obstacle_types: {},
        route_id: 'hercules_dev_00',
        split: 'dev',
        max_nav_steps: 360,
      },
    ],
    protection: [],
    confirm: [],
  },
};

function installMockFetch(overrides = {}) {
  const routes = {
    'meta.json': () => new Response(JSON.stringify(mockMeta)),
    'gaussians.bin': () => new Response(mockGaussV2.buffer),
    'heights.npy': () => new Response(heightsNpy),
    'slope_deg.npy': () => new Response(slopesNpy),
    'valid_cells.npy': () => new Response(validNpy),
    'collision_obstacles.json': () => new Response(JSON.stringify(mockObstacles)),
    'collision_tsdf.glb': () => new Response(validGlb),
    'tasks_hercules.json': () => new Response(JSON.stringify(mockTasks)),
    'physics_gate_report.json': () => new Response(JSON.stringify(mockGate)),
    ...overrides,
  };
  globalThis.fetch = async (url) => {
    const key = String(url).split('/').pop();
    const handler = routes[key];
    return handler ? handler() : new Response('', { status: 404 });
  };
}

// 1. Valid synthetic HERCULES load (surfel_2d_aniso_v2) & reversible source_id preservation
installMockFetch();
const mockTerrain = await loadHercules();
assert.equal(mockTerrain.sceneId, 'hercules_outdoor');
assert.equal(mockTerrain.hercules?.gaussiansFormat, 'surfel_2d_aniso_v2');
assert.equal(mockTerrain.hercules?.gaussiansCount, 16);
assert.equal(mockTerrain.herculesIntegrity?.physicsEnabled, true);
assert.equal(mockTerrain.herculesIntegrity?.mismatch25cmPct, 4.2);
assert.equal(mockTerrain.herculesIntegrity?.mismatch12_5cmPct, 6.8);
assert.equal(mockTerrain.obstacles.length, 2);
assert.equal(mockTerrain.obstacles[0].sourceId, 'SM_Chestnut_01');
assert.equal(mockTerrain.obstacles[1].sourceId, 'SM_Stone_04');
assert.deepEqual(mockTerrain.obstacles[1].sizeXY, [1.4, 0.9]);
console.log('1. HERCULES loader (surfel_2d_aniso_v2), viewMatrix shader & reversible source_id contract PASSED');

// 2. Integrity gating: missing source_id or corrupt GLB must disable physics mode & block start()
{
  installMockFetch({
    'collision_obstacles.json': () =>
      new Response(
        JSON.stringify({
          obstacles: [{ kind: 'rocks', x: 1, y: 1, z: 0, radius: 0.5 }], // missing source_id
        })
      ),
  });
  const badObsTerrain = await loadHercules();
  assert.equal(badObsTerrain.herculesIntegrity?.physicsEnabled, false);
  assert.ok(badObsTerrain.herculesIntegrity?.warnings[0].includes('source_id'));

  const blockedEng = new RsiSimulationEngine(badObsTerrain, {
    sceneId: 'hercules_outdoor',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: '3dgs_physics',
    rsiNavEnabled: false,
    routeId: 'hercules_dev_00',
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  });
  blockedEng.start();
  assert.equal(blockedEng.getSnapshot().status, 'stopped_blocked');

  installMockFetch({
    'collision_tsdf.glb': () => new Response(new Uint8Array(32).fill(0xaa)),
  });
  const badGlbTerrain = await loadHercules();
  assert.equal(badGlbTerrain.herculesIntegrity?.physicsEnabled, false);
  assert.ok(badGlbTerrain.herculesIntegrity?.warnings[0].includes('魔数校验失败'));
  console.log('2. HERCULES integrity gating (missing source_id & corrupt GLB) PASSED');
}

// 3. Hard Constraint #1: +100m poseGt / poseSlam isolation across ALL 6 SLAM schemes
{
  for (const slamId of Object.keys(SLAM_PROFILES)) {
    const mk = () =>
      new RsiSimulationEngine(mockTerrain, {
        sceneId: 'hercules_outdoor',
        robotId: 'go2',
        slamId,
        mappingId: 'coremem_dual',
        rsiNavEnabled: true,
        rsiNavModuleId: 'guarded_arc',
        routeId: 'hercules_dev_00',
        asyncLatencyNoise: false,
        dynamicObstacles: false,
        speedMultiplier: 1.0,
        cameraMode: 'follow',
        customGoal: null,
      });
    const cleanEng = mk();
    const biasedEng = mk();
    cleanEng.start();
    biasedEng.start();
    for (let i = 0; i < 25; i++) {
      if (cleanEng.getSnapshot().status === 'running') cleanEng.step(0.1);
      if (biasedEng.getSnapshot().status === 'running') {
        const s = biasedEng.getSnapshot();
        s.poseSlam = [s.poseSlam[0] + 100, s.poseSlam[1] + 100, s.poseSlam[2], s.poseSlam[3] + 1.2];
        biasedEng.step(0.1);
      }
    }
    const trajDiff = Math.hypot(
      cleanEng.getSnapshot().poseGt[0] - biasedEng.getSnapshot().poseGt[0],
      cleanEng.getSnapshot().poseGt[1] - biasedEng.getSnapshot().poseGt[1]
    );
    assert.ok(
      trajDiff > 0.5,
      `HERCULES SLAM GT leak on ${slamId}: +100m poseSlam bias produced only ${trajDiff.toFixed(6)}m change`
    );
  }
  console.log('3. HERCULES +100m SLAM isolation across all 6 SLAM modes PASSED');
}

// 4. Hard Constraint #2: Step-1 stopped_blocked collision stop (zero sliding/clipping)
{
  const stopTerrain = {
    ...mockTerrain,
    obstacles: buildHerculesObstacleInstances([
      {
        source_id: 'SM_Chestnut_stop_test',
        kind: 'trees',
        x: 0,
        y: 0,
        z: 0,
        radius: 1.0,
        height_m: 3.0,
        z_range_m: [-0.5, 3.0],
      },
    ]),
    tasks: {
      ...mockTasks,
      splits: {
        dev: [
          {
            ...mockTasks.splits.dev[0],
            route_id: 'HERCULES-STOP-CHECK',
            start_xyz: [-1.58, 0, 0],
            goal_xyz: [5.0, 0, 0],
            goal_distance_m: 6.58,
            initial_yaw_rad: 0,
          },
        ],
        protection: [],
        confirm: [],
      },
    },
  };
  const eng = new RsiSimulationEngine(stopTerrain, {
    sceneId: 'hercules_outdoor',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: '3dgs_physics',
    rsiNavEnabled: false,
    routeId: 'HERCULES-STOP-CHECK',
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1.0,
    cameraMode: 'follow',
    customGoal: null,
  });
  eng.start();
  eng.getSnapshot().plannedPath = [
    [-1.58, 0, 0],
    [5.0, 0, 0],
  ];
  eng.getSnapshot().poseGt = [-1.58, 0, 0, 0];
  for (let i = 0; i < 30 && eng.getSnapshot().status === 'running'; i++) {
    eng.step(0.1);
  }
  const fin = eng.getSnapshot();
  assert.equal(fin.stepCount, 1, `Expected step-1 stop, ran ${fin.stepCount} steps`);
  assert.equal(fin.status, 'stopped_blocked');
  assert.equal(fin.outcome, 'stopped_blocked');
  assert.equal(fin.velocityMps, 0);
  assert.equal(fin.contactEventCount, 1);
  const stopPos = [...fin.poseGt];
  const distFromCenter = Math.hypot(stopPos[0], stopPos[1]);
  assert.ok(
    distFromCenter >= 1.0 + bodyRadius.go2 - 0.008,
    `Penetration detected at stop: r=${distFromCenter.toFixed(4)}m`
  );
  eng.step(0.5);
  assert.equal(
    Math.hypot(eng.getSnapshot().poseGt[0] - stopPos[0], eng.getSnapshot().poseGt[1] - stopPos[1]),
    0,
    'Post-collision step() must produce zero sliding'
  );
  console.log(
    `4. HERCULES step-1 collision stop PASSED: step=${fin.stepCount}, r=${distFromCenter.toFixed(4)}m, outcome=${fin.outcome}`
  );
}

// 5. HerculesLiveStream read-only protocol & poseSlam isolation (hardware_output_enabled = false)
{
  assert.equal(HERCULES_HARDWARE_OUTPUT_ENABLED, false);
  const received = [];
  const errors = [];
  const client = new HerculesLiveStreamClient({
    maxSyncSkewMs: 25,
    onObservation: (obs) => received.push(obs),
    onError: (err) => errors.push(err),
  });
  assert.equal(client.hardware_output_enabled, false);
  assert.throws(() => client.sendActuationCommand({ vx: 1.0 }), /hardware_output_enabled/);

  const validPacket = {
    schema: HERCULES_LIVESTREAM_SCHEMA,
    hardware_output_enabled: false,
    frame_id: 42,
    timestamp_ns: 1_700_000_000_000_000,
    sim_time_sec: 10.5,
    coord_frame: 'ENU',
    slam_pose_enu: [3.2, -1.4, 0.35, 0.25],
    gt_pose_enu: [103.2, 98.6, 0.35, 1.45], // +100m shifted GT must be stripped!
    sensors: {
      rgb: { width: 752, height: 480, encoding: 'jpeg', timestamp_ns: 1_700_000_000_002_000, fov_deg: 90 },
      lwir: {
        width: 640,
        height: 512,
        encoding: 'png16',
        timestamp_ns: 1_700_000_000_005_000,
        min_temp_c: 8.5,
        max_temp_c: 37.2,
      },
      nvg: { width: 752, height: 480, encoding: 'jpeg', timestamp_ns: 1_700_000_000_004_000, gain_db: 18 },
      lidar: {
        frame_id: 'lidar_link',
        timestamp_ns: 1_700_000_000_003_000,
        point_count: 2,
        points_xyz: [2.1, 0.3, 0.2, 4.5, -1.1, 0.4],
      },
    },
  };

  const obs = client.ingestRawMessage(JSON.stringify(validPacket));
  assert.ok(obs, 'Valid synchronized HERCULES packet should be accepted');
  assert.equal(obs.hardwareOutputEnabled, false);
  assert.equal(obs.gtPoseStripped, true);
  assert.deepEqual(obs.poseSlam, [3.2, -1.4, 0.35, 0.25]);
  assert.equal('gt_pose_enu' in obs, false, 'gt_pose_enu must NEVER leak into SLAM observation');
  assert.deepEqual(obs.modalitiesPresent, ['rgb', 'lwir', 'nvg', 'lidar']);
  assert.equal(obs.lidarPointsBody.length, 6);

  const badHw = client.ingestRawMessage({ ...validPacket, hardware_output_enabled: true });
  assert.equal(badHw, null);
  assert.ok(errors.at(-1)?.message.includes('hardware_output_enabled'));

  const badSkew = client.ingestRawMessage({
    ...validPacket,
    sensors: {
      ...validPacket.sensors,
      lwir: { ...validPacket.sensors.lwir, timestamp_ns: validPacket.timestamp_ns + 80_000_000 },
    },
  });
  assert.equal(badSkew, null);
  assert.ok(errors.at(-1)?.message.includes('skew'));
  console.log('5. HerculesLiveStream read-only protocol & poseSlam isolation PASSED');
}

// 6. Real on-disk asset acceptance check (runs automatically once real assets are present, or always if HERCULES_REQUIRE_REAL_ASSETS=1)
const ASSET_DIR = 'public/assets/hercules-outdoor';
const requireReal = process.env.HERCULES_REQUIRE_REAL_ASSETS === '1';
const hasRealManifest = existsSync(`${ASSET_DIR}/manifest.json`) || existsSync(`${ASSET_DIR}/meta.json`);

if (requireReal || hasRealManifest) {
  const REQUIRED_REAL = [
    'gaussians.bin',
    'env_sky_2k.hdr',
    'collision_tsdf.glb',
    'heights.npy',
    'slope_deg.npy',
    'valid_cells.npy',
    'collision_obstacles.json',
    'tasks_hercules.json',
    'physics_gate_report.json',
    'visual_eval.csv',
  ];
  for (const fn of REQUIRED_REAL) {
    const p = `${ASSET_DIR}/${fn}`;
    assert.ok(existsSync(p), `Missing real HERCULES asset: ${p}`);
    assert.ok(statSync(p).size > 0, `Empty real HERCULES asset: ${p}`);
  }

  let manifest = null;
  if (existsSync(`${ASSET_DIR}/manifest.json`)) {
    manifest = JSON.parse(readFileSync(`${ASSET_DIR}/manifest.json`, 'utf8'));
    assert.ok(
      manifest.capture_source === 'ue5_live_render' ||
        manifest.capture_source === 'hercules_official_hf_dataset',
      `Unexpected capture_source: ${manifest.capture_source}`
    );
    const hashes = manifest.sha256 || manifest.files_sha256 || {};
    for (const [rel, expectedHash] of Object.entries(hashes)) {
      if (typeof expectedHash !== 'string' || expectedHash.length !== 64) continue;
      const fullPath = `${ASSET_DIR}/${rel}`;
      if (!existsSync(fullPath)) continue;
      const actualHash = createHash('sha256').update(readFileSync(fullPath)).digest('hex');
      assert.equal(actualHash, expectedHash, `SHA-256 mismatch for ${fullPath}`);
    }
  }

  const gate = JSON.parse(readFileSync(`${ASSET_DIR}/physics_gate_report.json`, 'utf8'));
  const m25 =
    gate.mismatch_25cm_pct ??
    gate.resolutions?.['25cm']?.mismatch_pct ??
    (gate.resolutions?.['25cm']?.mismatch_rate !== undefined
      ? gate.resolutions['25cm'].mismatch_rate * 100
      : undefined);
  const m125 =
    gate.mismatch_12_5cm_pct ??
    gate.resolutions?.['12.5cm']?.mismatch_pct ??
    (gate.resolutions?.['12.5cm']?.mismatch_rate !== undefined
      ? gate.resolutions['12.5cm'].mismatch_rate * 100
      : undefined);
  assert.ok(Number.isFinite(m25) && m25 < 10, `25cm mismatch must be < 10%, got ${m25}`);
  assert.ok(Number.isFinite(m125) && m125 < 10, `12.5cm mismatch must be < 10%, got ${m125}`);

  globalThis.fetch = async (url) => {
    const rel = String(url).startsWith('/') ? `public${url}` : `public/${url}`;
    if (!existsSync(rel)) return new Response('', { status: 404 });
    return new Response(readFileSync(rel));
  };
  const realTerrain = await loadHercules();
  assert.equal(realTerrain.sceneId, 'hercules_outdoor');
  assert.equal(realTerrain.herculesIntegrity?.physicsEnabled, true);
  assert.ok(realTerrain.obstacles.length > 0, 'Expected real TSDF obstacles');
  assert.ok(
    realTerrain.obstacles.every((o) => typeof o.sourceId === 'string' && o.sourceId.length > 0),
    'Every real HERCULES obstacle must preserve reversible sourceId'
  );

  // If Phase 2 anisotropic surfel v2 is landed, verify non-degenerate surfels & zero <0.45m non-rigid fog splats
  if (realTerrain.hercules?.gaussiansFormat === 'surfel_2d_aniso_v2') {
    const g = realTerrain.hercules.gaussians;
    const n = realTerrain.hercules.gaussiansCount;
    let nonDegenerate = 0;
    let lowNonRigidCount = 0;
    for (let i = 0; i < n; i++) {
      const o = i * HERCULES_SURFEL_V2_FLOATS;
      const px = g[o];
      const py = g[o + 1];
      const pz = g[o + 2];
      const uLen = Math.hypot(g[o + 4], g[o + 5], g[o + 6]);
      const vLen = Math.hypot(g[o + 8], g[o + 9], g[o + 10]);
      if (uLen > 0.005 && vLen > 0.005) nonDegenerate++;
      const sem = Math.round(g[o + 15]);
      if (
        sem !== 1 &&
        sem !== 2 &&
        px >= realTerrain.minX &&
        px <= realTerrain.maxX &&
        py >= realTerrain.minY &&
        py <= realTerrain.maxY
      ) {
        const fc = (px - realTerrain.minX) / realTerrain.stepX;
        const fr = (py - realTerrain.minY) / realTerrain.stepY;
        const c0 = Math.max(0, Math.min(realTerrain.cols - 2, Math.floor(fc)));
        const r0 = Math.max(0, Math.min(realTerrain.rows - 2, Math.floor(fr)));
        const allValid =
          realTerrain.validCells?.[r0 * realTerrain.cols + c0] === 1 &&
          realTerrain.validCells?.[r0 * realTerrain.cols + c0 + 1] === 1 &&
          realTerrain.validCells?.[(r0 + 1) * realTerrain.cols + c0] === 1 &&
          realTerrain.validCells?.[(r0 + 1) * realTerrain.cols + c0 + 1] === 1;
        const hBil = sampleTerrainHeight(realTerrain, px, py);
        if (allValid && pz - hBil < 0.45 - 1e-3) {
          lowNonRigidCount++;
        }
      }
    }
    assert.equal(nonDegenerate, n, `Found degenerate surfels: ${n - nonDegenerate}`);
    assert.equal(
      lowNonRigidCount,
      0,
      `Found ${lowNonRigidCount} blurry non-trunk/non-rock splats below z - h_terrain < 0.45m`
    );
    for (const p2File of ['terrain_detail_albedo.ktx2', 'terrain_detail_normal.ktx2', 'grass_blade_card.ktx2']) {
      assert.ok(existsSync(`${ASSET_DIR}/${p2File}`), `Missing Phase 2 visual asset: ${p2File}`);
    }
  }

  const allRoutes = [
    ...realTerrain.tasks.splits.dev,
    ...realTerrain.tasks.splits.protection,
    ...realTerrain.tasks.splits.confirm,
  ];
  assert.equal(allRoutes.length, 24, `Expected 24 HERCULES tasks, got ${allRoutes.length}`);
  for (const rt of allRoutes) {
    assert.ok(rt.start_clearance_m >= 2.0, `Route ${rt.route_id} start_clearance < 2.0m: ${rt.start_clearance_m}`);
    assert.ok(rt.goal_clearance_m >= 2.0, `Route ${rt.route_id} goal_clearance < 2.0m: ${rt.goal_clearance_m}`);
  }

  const isV3 =
    process.env.HERCULES_REQUIRE_V3 === '1' ||
    manifest?.schema === 'hercules-outdoor-manifest/v3';

  if (isV3) {
    // v3 Mandatory Assertion #2: dual-res mismatch < 5.0% AND corridor rigid body-band occupied_iou >= 0.25
    assert.ok(m25 < 5.0, `v3 25cm full mismatch_pct must be < 5.0%, got ${m25}`);
    assert.ok(m125 < 5.0, `v3 12.5cm full mismatch_pct must be < 5.0%, got ${m125}`);
    const corr = gate.corridor_resolutions || gate.corridor_roi?.resolutions || gate.corridor || {};
    const c25 = corr['25cm'] || {};
    const c125 = corr['12.5cm'] || {};
    const c25Mis =
      c25.mismatch_pct ?? (c25.mismatch_rate !== undefined ? c25.mismatch_rate * 100 : undefined);
    const c125Mis =
      c125.mismatch_pct ?? (c125.mismatch_rate !== undefined ? c125.mismatch_rate * 100 : undefined);
    const c25Iou = c25.occupied_iou;
    const c125Iou = c125.occupied_iou;
    assert.ok(Number.isFinite(c25Mis) && c25Mis < 5.0, `v3 corridor 25cm mismatch must be < 5.0%, got ${c25Mis}`);
    assert.ok(Number.isFinite(c125Mis) && c125Mis < 5.0, `v3 corridor 12.5cm mismatch must be < 5.0%, got ${c125Mis}`);
    assert.ok(Number.isFinite(c25Iou) && c25Iou >= 0.25, `v3 corridor 25cm occupied_iou must be >= 0.25, got ${c25Iou}`);
    assert.ok(Number.isFinite(c125Iou) && c125Iou >= 0.25, `v3 corridor 12.5cm occupied_iou must be >= 0.25, got ${c125Iou}`);

    // Verify dual honest holdout columns in visual_eval.csv
    const evalHeader = readFileSync(`${ASSET_DIR}/visual_eval.csv`, 'utf8').split(/\r?\n/)[0] || '';
    assert.ok(
      evalHeader.includes('full_frame_psnr') && evalHeader.includes('non_grass_rigid_canopy_psnr'),
      `v3 visual_eval.csv must include both full_frame_* and non_grass_rigid_canopy_* metrics, got header: ${evalHeader}`
    );

    // v3 Mandatory Assertion #3: ALL 24 routes inside [-40,40]x[-38,38]m + closed-loop contacts === 0 & arrived_clean >= 23
    let arrivedClean = 0;
    let totalContacts = 0;
    const nonClean = [];
    for (const rt of allRoutes) {
      assert.ok(
        Math.abs(rt.start_xyz[0]) <= 40.0 + 1e-6 &&
          Math.abs(rt.start_xyz[1]) <= 38.0 + 1e-6 &&
          Math.abs(rt.goal_xyz[0]) <= 40.0 + 1e-6 &&
          Math.abs(rt.goal_xyz[1]) <= 38.0 + 1e-6,
        `v3 route ${rt.route_id} terminal outside [-40,40]x[-38,38]m`
      );
      const eng24 = new RsiSimulationEngine(realTerrain, {
        sceneId: 'hercules_outdoor',
        robotId: 'go2',
        slamId: 'fast_livo2',
        mappingId: '3dgs_physics',
        rsiNavEnabled: true,
        rsiNavModuleId: 'regime_cegis_54d',
        routeId: rt.route_id,
        asyncLatencyNoise: false,
        dynamicObstacles: false,
        speedMultiplier: 1.0,
        cameraMode: 'follow',
        customGoal: null,
      });
      eng24.start();
      const maxSteps = rt.max_nav_steps || 420;
      for (let step = 0; step < maxSteps && eng24.getSnapshot().status === 'running'; step++) {
        eng24.step(0.1);
      }
      const s24 = eng24.getSnapshot();
      totalContacts += s24.contactEventCount;
      if (s24.outcome === 'arrived_clean') {
        arrivedClean++;
      } else {
        nonClean.push(`${rt.route_id}:${s24.outcome}(rem=${s24.remainingDistM.toFixed(1)}m,c=${s24.contactEventCount})`);
      }
    }
    assert.equal(totalContacts, 0, `v3 24-route closed-loop contacts must be 0, got ${totalContacts}: ${nonClean.join(', ')}`);
    assert.ok(
      arrivedClean >= 23,
      `v3 24-route closed-loop arrived_clean must be >= 23/24, got ${arrivedClean}/24: ${nonClean.join(', ')}`
    );
    console.log(
      `6. REAL HERCULES v3 asset & 24-route closed-loop test PASSED: format=${realTerrain.hercules?.gaussiansFormat}, splats=${realTerrain.hercules?.gaussiansCount}, obstacles=${realTerrain.obstacles.length}, full=${m25.toFixed(2)}%/${m125.toFixed(2)}%, corrIoU=${c25Iou.toFixed(3)}/${c125Iou.toFixed(3)}, 24-route=${arrivedClean}/24 arrived_clean, contacts=${totalContacts}`
    );
  } else {
    const realEng = new RsiSimulationEngine(realTerrain, {
      sceneId: 'hercules_outdoor',
      robotId: 'go2',
      slamId: 'fast_livo2',
      mappingId: '3dgs_physics',
      rsiNavEnabled: true,
      rsiNavModuleId: 'regime_cegis_54d',
      routeId: realTerrain.tasks.splits.dev[0].route_id,
      asyncLatencyNoise: false,
      dynamicObstacles: false,
      speedMultiplier: 1.5,
      cameraMode: 'follow',
      customGoal: null,
    });
    realEng.start();
    for (let i = 0; i < 60 && realEng.getSnapshot().status === 'running'; i++) {
      realEng.step(0.1);
    }
    const snap = realEng.getSnapshot();
    assert.ok(snap.pathLengthM > 0.5, `Expected robot navigation on real HERCULES terrain, moved ${snap.pathLengthM}m`);
    console.log(
      `6. REAL HERCULES on-disk asset & closed-loop test PASSED: format=${realTerrain.hercules?.gaussiansFormat}, splats=${realTerrain.hercules?.gaussiansCount}, obstacles=${realTerrain.obstacles.length}, 25cm=${m25.toFixed(2)}%, 12.5cm=${m125.toFixed(2)}%, routes=${allRoutes.length}`
    );
  }
} else {
  console.log('6. Real public/assets/hercules-outdoor/ assets not yet landed; synthetic contract suite PASSED');
}
