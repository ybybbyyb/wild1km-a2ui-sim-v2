// Run from the project root with: node tests/miami.mjs
import assert from 'node:assert/strict';
import { existsSync, readFileSync, statSync } from 'node:fs';
import { build } from 'esbuild';

const ASSET_DIR = 'public/assets/ashara-miami';
const REQUIRED_FILES = [
  'meta.json',
  'trajectory.json',
  'dynamic_objects.json',
  'gaussians.bin',
  'collision_tsdf.glb',
  'collision_obstacles.json',
  'replay.mp4',
  'manifest.json',
  'compare.html',
  'ablation_metrics.csv',
  'ablation_by_category.csv',
  'REPORT.md',
];

for (const f of REQUIRED_FILES) {
  const full = `${ASSET_DIR}/${f}`;
  assert.ok(existsSync(full), `Missing Miami deliverable asset: ${full}`);
  assert.ok(statSync(full).size > 0, `Empty Miami deliverable asset: ${full}`);
}

const meta = JSON.parse(readFileSync(`${ASSET_DIR}/meta.json`, 'utf8'));
assert.ok(meta.gs2d_splats > 50000, `Expected real 2DGS splats, got ${meta.gs2d_splats}`);
assert.ok(
  meta.sharp_gap_fill_splats > 1000,
  `Expected real SHARP gap-fill splats in fused gaussians.bin, got ${meta.sharp_gap_fill_splats}`
);
assert.equal(
  statSync(`${ASSET_DIR}/gaussians.bin`).size,
  meta.gaussians_count * 32,
  'gaussians.bin byte size must match gaussians_count * 32'
);
assert.ok(meta.collision_triangles > 10000, 'Expected real decimated TSDF collision mesh');
assert.ok(meta.collision_obstacle_count > 20, 'Expected real extracted TSDF collision obstacles');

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
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.fetch = async (url) => new Response(readFileSync('public' + url));

const terrain = await loadMiami();
assert.equal(terrain.sceneId, 'ashara_miami');
assert.ok(
  terrain.obstacles.length >= 20,
  `Miami terrain must load real TSDF collision obstacles, got ${terrain.obstacles.length}`
);
assert.equal(terrain.tasks.splits.dev.length, 6);
assert.equal(terrain.tasks.splits.protection.length, 3);
assert.equal(terrain.tasks.splits.confirm.length, 3);

const engine = new RsiSimulationEngine(terrain, {
  sceneId: 'ashara_miami',
  robotId: 'go2',
  slamId: 'fast_livo2',
  mappingId: '3dgs_physics',
  rsiNavEnabled: true,
  rsiNavModuleId: 'regime_cegis_54d',
  routeId: terrain.tasks.splits.dev[0].route_id,
  asyncLatencyNoise: false,
  dynamicObstacles: false,
  speedMultiplier: 2.0,
  cameraMode: 'follow',
  customGoal: null,
});

engine.start();
for (let i = 0; i < 80 && engine.getSnapshot().status === 'running'; i++) {
  engine.step(0.1);
}
const snap = engine.getSnapshot();
assert.ok(snap.pathLengthM > 1.0, 'Robot should navigate on Miami terrain');
assert.equal(snap.collisionCount, 0, 'Robot should have zero collisions on Miami route');

const rec = engine.triggerRsiGeneration();
assert.equal(rec.evalMode, 'closed_loop_rollout');
assert.equal(rec.rolloutRoutes, 9, 'Miami dev(6)+protection(3)=9 real rollout routes');
assert.ok(rec.rolloutSteps > 100);

console.log(
  `Miami 3-way fusion assets & navigation test PASSED: gs2d=${meta.gs2d_splats}, sharp_fill=${meta.sharp_gap_fill_splats}, tsdf_tris=${meta.collision_triangles}, obstacles=${terrain.obstacles.length}, outer_rsi_steps=${rec.rolloutSteps}`
);
