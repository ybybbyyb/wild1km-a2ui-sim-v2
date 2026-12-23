import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const { outputFiles } = await build({
  stdin: {
    contents: ['indoorScan', 'rsiEngine', 'profiles'].map(
      name => `export * from './src/sim/${name}'`
    ).join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true, format: 'esm', platform: 'node', write: false,
});
const sim = await import('data:text/javascript;base64,' + Buffer.from(outputFiles[0].contents).toString('base64'));
globalThis.fetch = async url => new Response(readFileSync('public' + url));

const sceneId = 'indoor_kosmo1124';
const base = '/assets/indoor-scans/' + sceneId + '/';
async function load(search, file, trench) {
  globalThis.location = { search };
  const terrain = await sim.loadIndoorScanScene(sceneId);
  assert.equal(terrain.indoorScan.meshUrl, base + file, search);
  assert.equal(Boolean(terrain.trenchSupport), trench, search);
  return terrain;
}

const terrain = await load('', 'solid_trench_candidate.glb', true);
assert.equal(terrain.trenchSupport.verificationPassed, false);
await load('?scene=' + sceneId, 'solid_trench_candidate.glb', true);
await load('?visual=solid&walk=1', 'solid_trench_candidate.glb', true);
await load('?visual=mesh', 'mesh.glb', false);
await load('?visual=solid&trench_candidate=0', 'solid.glb', false);
globalThis.location = { search: '' };
const other = await sim.loadIndoorScanScene('indoor_floor1');
assert.equal(other.trenchSupport, undefined);
assert.equal(other.indoorScan.meshUrl, '/assets/indoor-scans/indoor_floor1/mesh.glb');

const routes = Object.values(terrain.tasks.splits).flat();
assert.equal(routes.length, 12);
for (const route of routes) {
  const engine = new sim.RsiSimulationEngine(terrain, {
    sceneId, routeId: route.route_id, robotId: 'go2', slamId: 'fast_livo2',
    mappingId: '3dgs_physics', rsiNavEnabled: true, rsiNavModuleId: 'regime_cegis_54d',
    underlyingModules: sim.createDefaultUnderlyingModules('regime_cegis_54d', 'ts_demo_template'),
    asyncLatencyNoise: false, dynamicObstacles: false, speedMultiplier: 1,
    cameraMode: 'follow', customGoal: null, trenchPhysicsEnabled: true,
  }, { headlessRollout: true });
  const dt = 0.02;
  const limit = sim.computeFairRouteBudget(route, sim.ROBOT_PROFILES.go2, terrain, dt);
  engine.start();
  for (let i = 0; i < limit && engine.getSnapshot().status === 'running'; i++) {
    engine.step(dt);
    const snap = engine.getSnapshot();
    assert.ok(snap.poseGt.every(Number.isFinite));
    assert.equal(snap.trenchTelemetry?.fellIntoTrench, false);
  }
  const result = engine.getSnapshot();
  assert.equal(result.outcome, 'arrived_clean', route.route_id);
  assert.equal(result.contactEventCount, 0);
  assert.equal(result.collisionCount, 0);
}
console.log('Solid V4 default, legacy mesh, indoor isolation and 12 routes passed.');
