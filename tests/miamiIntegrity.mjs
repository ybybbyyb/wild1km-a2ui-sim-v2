// Run from project root: node tests/miamiIntegrity.mjs
import assert from 'node:assert/strict';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['miami', 'rsiEngine']
      .map((name) => `export * from './src/sim/${name}';`)
      .join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const { loadMiami, RsiSimulationEngine } = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

const mockMeta = {
  scene_id: 'ashara_miami',
  sequence_id: '64724064',
  city: 'Miami',
  duration_s: 29.6,
  path_length_m: 120,
  sweeps: 297,
  gaussians_count: 2,
  collision_triangles: 12000,
  dynamic_tracks: 1,
  bounds_m: { minX: -20, maxX: 40, minY: -20, maxY: 20 },
};

const mockTraj = {
  trajectory: Array.from({ length: 20 }, (_, i) => ({
    sweep_idx: i,
    t_sec: i * 0.2,
    x: i * 2,
    y: 0,
    z: 0,
    yaw: 0,
    speed_mps: 5,
    s_m: i * 2,
    split: 'dev',
  })),
};

const mockDyn = { frames: [{ t_sec: 0, actors: [] }] };
const mockGauss = new Float32Array(2 * 8).fill(0).buffer;

// 1. Missing collision_obstacles.json + missing collision_tsdf.glb must disable physics mode & warn
{
  globalThis.fetch = async (url) => {
    if (url.endsWith('meta.json')) return new Response(JSON.stringify(mockMeta));
    if (url.endsWith('trajectory.json')) return new Response(JSON.stringify(mockTraj));
    if (url.endsWith('dynamic_objects.json')) return new Response(JSON.stringify(mockDyn));
    if (url.endsWith('gaussians.bin')) return new Response(mockGauss);
    return new Response('', { status: 404 });
  };
  const terrain = await loadMiami();
  assert.equal(terrain.miamiIntegrity?.physicsEnabled, false);
  assert.ok(terrain.miamiIntegrity?.warnings[0].includes('禁用物理导航模式'));

  const eng = new RsiSimulationEngine(terrain, {
    sceneId: 'ashara_miami',
    robotId: 'go2',
    slamId: 'fast_livo2',
    mappingId: '3dgs_physics',
    rsiNavEnabled: false,
    routeId: terrain.tasks.splits.dev[0].route_id,
    asyncLatencyNoise: false,
    dynamicObstacles: false,
    speedMultiplier: 1,
    cameraMode: 'follow',
    customGoal: null,
  });
  eng.start();
  const s = eng.getSnapshot();
  assert.equal(s.status, 'stopped_blocked');
  assert.equal(s.outcome, 'stopped_blocked');
  assert.ok(s.statusMessage.includes('禁用物理导航模式'));
  console.log('1. Missing Miami collision assets cleanly disabled physics mode PASSED');
}

// 2. Corrupt collision_tsdf.glb magic header must disable physics mode
{
  globalThis.fetch = async (url) => {
    if (url.endsWith('meta.json')) return new Response(JSON.stringify(mockMeta));
    if (url.endsWith('trajectory.json')) return new Response(JSON.stringify(mockTraj));
    if (url.endsWith('dynamic_objects.json')) return new Response(JSON.stringify(mockDyn));
    if (url.endsWith('gaussians.bin')) return new Response(mockGauss);
    if (url.endsWith('collision_obstacles.json'))
      return new Response(JSON.stringify({ obstacles: [{ x: 10, y: 5, z: 0, radius: 0.6, height_m: 1.5 }] }));
    if (url.endsWith('collision_tsdf.glb')) return new Response(new Uint8Array(32).fill(0xff));
    return new Response('', { status: 404 });
  };
  const terrain = await loadMiami();
  assert.equal(terrain.miamiIntegrity?.physicsEnabled, false);
  assert.ok(terrain.miamiIntegrity?.warnings[0].includes('魔数校验失败'));
  console.log('2. Corrupt Miami GLB disabled physics mode PASSED');
}

// 3. Valid collision assets enable physics mode
{
  const validGlb = new Uint8Array(32);
  new DataView(validGlb.buffer).setUint32(0, 0x46546c67, true); // 'glTF'
  globalThis.fetch = async (url) => {
    if (url.endsWith('meta.json')) return new Response(JSON.stringify(mockMeta));
    if (url.endsWith('trajectory.json')) return new Response(JSON.stringify(mockTraj));
    if (url.endsWith('dynamic_objects.json')) return new Response(JSON.stringify(mockDyn));
    if (url.endsWith('gaussians.bin')) return new Response(mockGauss);
    if (url.endsWith('collision_obstacles.json'))
      return new Response(JSON.stringify({ obstacles: [{ x: 10, y: 5, z: 0, radius: 0.6, height_m: 1.5 }] }));
    if (url.endsWith('collision_tsdf.glb')) return new Response(validGlb);
    return new Response('', { status: 404 });
  };
  const terrain = await loadMiami();
  assert.equal(terrain.miamiIntegrity?.physicsEnabled, true);
  assert.equal(terrain.obstacles.length, 1);
  console.log('3. Valid Miami collision assets enabled physics mode PASSED');
}
