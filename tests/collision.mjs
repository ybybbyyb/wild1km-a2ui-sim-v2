// Run from project root: node tests/collision.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/rsiEngine';",
      "export * from './src/sim/profiles';",
      "export * from './src/sim/collision';",
      "export * from './src/sim/station';",
      "export { WildSimA2uiAgent } from './src/a2ui/simulationAgent';",
    ].join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const { loadWild1kmTerrain, RsiSimulationEngine, bodyRadius, sweptCollision, WildSimA2uiAgent } = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
globalThis.fetch = async (url) => new Response(readFileSync('public' + url));

// Independent geometric ground-truth verifier (does NOT call engine or collision.ts helpers)
function independentDistToRawObstacle(o, px, py) {
  if (o.sizeXY || o.rectXY) {
    const cx = o.rectXY ? 0.5 * (o.rectXY[0] + o.rectXY[2]) : o.x;
    const cy = o.rectXY ? 0.5 * (o.rectXY[1] + o.rectXY[3]) : o.y;
    const hx = o.rectXY ? 0.5 * (o.rectXY[2] - o.rectXY[0]) : 0.5 * o.sizeXY[0];
    const hy = o.rectXY ? 0.5 * (o.rectXY[3] - o.rectXY[1]) : 0.5 * o.sizeXY[1];
    const yaw = o.yaw || 0;
    const c = Math.cos(yaw);
    const s = Math.sin(yaw);
    const lx = c * (px - cx) + s * (py - cy);
    const ly = -s * (px - cx) + c * (py - cy);
    const ex = Math.max(0, Math.abs(lx) - hx);
    const ey = Math.max(0, Math.abs(ly) - hy);
    return Math.hypot(ex, ey);
  }
  return Math.max(0, Math.hypot(px - o.x, py - o.y) - o.radius);
}

function assertTrajectoryZeroPenetration(trajXY, obstacles, robotRadius, tol = 0.008) {
  let minMargin = Infinity;
  for (let i = 1; i < trajXY.length; i++) {
    const [x0, y0] = trajXY[i - 1];
    const [x1, y1] = trajXY[i];
    const steps = 40;
    for (let k = 0; k <= steps; k++) {
      const t = k / steps;
      const x = x0 + (x1 - x0) * t;
      const y = y0 + (y1 - y0) * t;
      for (const o of obstacles) {
        if (!o.collidable || o.kind === 'bushes') continue;
        const d = independentDistToRawObstacle(o, x, y);
        const margin = d - robotRadius;
        if (margin < minMargin) minMargin = margin;
        assert.ok(
          margin >= -tol,
          `Independent GT penetration detected at (${x.toFixed(3)}, ${y.toFixed(3)}) vs ${o.kind}: d=${d.toFixed(4)} < r=${robotRadius}`
        );
      }
    }
  }
  return minMargin;
}

const baseWildA = await loadWild1kmTerrain('wild_A');
const flatTerrain = (obstacles, start = [-1.6, 0], goal = [5, 0]) => {
  const cols = 41;
  const rows = 41;
  const heights = new Float32Array(cols * rows).fill(0);
  const slopesDeg = new Float32Array(cols * rows).fill(0);
  const route = {
    ...baseWildA.tasks.splits.dev[0],
    route_id: 'TEST-PHYS',
    start_xyz: [start[0], start[1], 0],
    goal_xyz: [goal[0], goal[1], 0],
    goal_distance_m: Math.hypot(goal[0] - start[0], goal[1] - start[1]),
    initial_yaw_rad: Math.atan2(goal[1] - start[1], goal[0] - start[0]),
    max_nav_steps: 400,
    astar_path_xy_m: undefined,
  };
  return {
    ...baseWildA,
    cols,
    rows,
    gridSize: cols,
    minX: -20,
    maxX: 20,
    minY: -20,
    maxY: 20,
    stepX: 1,
    stepY: 1,
    stepM: 1,
    minZ: 0,
    maxZ: 0,
    heights,
    slopesDeg,
    station: undefined,
    obstacles,
    tasks: { ...baseWildA.tasks, splits: { dev: [route], protection: [], confirm: [] } },
  };
}

const cfg = (terrain, extra = {}) => ({
  sceneId: terrain.sceneId,
  robotId: 'go2',
  mappingId: 'coremem_dual',
  slamId: 'fast_livo2',
  speedMultiplier: 1,
  rsiNavEnabled: false,
  rsiNavModuleId: 'symbolic_guard_56',
  routeId: terrain.tasks.splits.dev[0].route_id,
  asyncLatencyNoise: false,
  dynamicObstacles: false,
  cameraMode: 'follow',
  customGoal: null,
  ...extra,
});

// 1. Permanent regression: 1m rock counterexample (-1.6,0) -> (5,0) forced straight path (strict collision-stop default)
{
  const rockObs = [{ kind: 'rocks', x: 0, y: 0, z: 0, collidable: true, radius: 1, scale: 1, yaw: 0 }];
  const t = flatTerrain(rockObs, [-1.6, 0], [5, 0]);
  const e = new RsiSimulationEngine(t, cfg(t));
  e.start();
  const s = e.getSnapshot();
  s.plannedPath = [[-1.6, 0, 0], [5, 0, 0]];
  s.poseGt = [-1.6, 0, 0, 0];
  const trace = [[-1.6, 0]];
  let minCenterDist = Infinity;
  for (let i = 0; i < 80 && e.getSnapshot().status === 'running'; i++) {
    e.step(0.1);
    const snap = e.getSnapshot();
    trace.push([snap.poseGt[0], snap.poseGt[1]]);
    minCenterDist = Math.min(minCenterDist, Math.hypot(snap.poseGt[0], snap.poseGt[1]));
  }
  const fin = e.getSnapshot();
  assert.equal(fin.stepCount, 1, `Expected immediate collision stop on step 1, ran ${fin.stepCount} steps`);
  assert.equal(fin.status, 'stopped_blocked');
  assert.equal(fin.outcome, 'stopped_blocked');
  assert.equal(fin.velocityMps, 0);
  assert.equal(fin.spl, 0);
  assert.ok(fin.poseGt[0] <= -1.49, `Expected immediate stop in front of rock, got x=${fin.poseGt[0]}`);
  const stoppedXY = [fin.poseGt[0], fin.poseGt[1]];
  e.step(0.5);
  assert.equal(
    Math.hypot(e.getSnapshot().poseGt[0] - stoppedXY[0], e.getSnapshot().poseGt[1] - stoppedXY[1]),
    0,
    'Expected zero post-contact sliding after collision stop'
  );
  assert.ok(minCenterDist >= 1.0 + bodyRadius.go2 - 0.008, `Rock penetrated! minCenterDist=${minCenterDist}`);
  assert.ok(fin.maxPenetrationM <= 0.001, `Expected zero interior penetration, got ${fin.maxPenetrationM}`);
  assert.equal(fin.contactEventCount, 1, 'Expected independent contact event on forced rock collision');
  assert.ok(fin.contactDurationSec > 0, 'Expected nonzero contact duration');
  assert.ok(
    fin.statusMessage.includes('已碰撞刹停') &&
      !fin.statusMessage.includes('安全抵达') &&
      !fin.statusMessage.includes('安全停靠') &&
      !fin.statusMessage.includes('安全'),
    `Collision stop statusMessage must never claim 安全: ${fin.statusMessage}`
  );
  assertTrajectoryZeroPenetration(trace, rockObs, bodyRadius.go2);
  console.log(`1. Rock counterexample strict-stop PASSED: step=${fin.stepCount}, minCenterDist=${minCenterDist.toFixed(4)}m, events=${fin.contactEventCount}, outcome=${fin.outcome}`);
}

// 1b. Normal navigation around 1m rock achieves clean arrival
{
  const rockObs = [{ kind: 'rocks', x: 0, y: 0, z: 0, collidable: true, radius: 1, scale: 1, yaw: 0 }];
  const t = flatTerrain(rockObs, [-3.0, 0], [5.0, 0]);
  const e = new RsiSimulationEngine(t, cfg(t, { rsiNavEnabled: true, rsiNavModuleId: 'symbolic_guard_56' }));
  e.start();
  const trace = [[-3.0, 0]];
  for (let i = 0; i < 160 && e.getSnapshot().status === 'running'; i++) {
    e.step(0.1);
    trace.push(e.getSnapshot().poseGt.slice(0, 2));
  }
  const fin = e.getSnapshot();
  assert.equal(fin.outcome, 'arrived_clean');
  assert.equal(fin.collisionCount, 0);
  assert.equal(fin.contactEventCount, 0);
  assertTrajectoryZeroPenetration(trace, rockObs, bodyRadius.go2);
  console.log('1b. Rock bypass clean navigation PASSED');
}

// 2. Rotated OBB / fallen log (4m x 0.4m at 45 deg) + thin wall (0.05m x 4m at 25 deg)
{
  const rotObs = [
    { kind: 'logs', x: 1.5, y: 0, z: 0, collidable: true, radius: 2.0, scale: 1, yaw: Math.PI / 4, sizeXY: [4.0, 0.4] },
    { kind: 'barrier_wall', x: 4.5, y: 0.2, z: 0, collidable: true, radius: 2.0, scale: 1, yaw: 0.4, sizeXY: [0.05, 4.0] },
  ];
  const t = flatTerrain(rotObs, [-2.0, 0], [7.5, 0]);
  const e = new RsiSimulationEngine(t, cfg(t));
  e.start();
  const s = e.getSnapshot();
  s.plannedPath = [[-2.0, 0, 0], [7.5, 0, 0]];
  const trace = [[-2.0, 0]];
  for (let i = 0; i < 60 && e.getSnapshot().status === 'running'; i++) {
    e.step(0.1);
    trace.push(e.getSnapshot().poseGt.slice(0, 2));
  }
  assertTrajectoryZeroPenetration(trace, rotObs, bodyRadius.go2);
  console.log('2. Rotated OBB log + thin wall swept collision PASSED');
}

// 3. High-speed cross-frame tunneling check (0.05m thin wall, dt=0.5, speedMultiplier=4)
{
  const wallObs = [{ kind: 'barrier_wall', x: 0, y: 0, z: 0, collidable: true, radius: 3, scale: 1, yaw: 0, sizeXY: [0.05, 6.0] }];
  const t = flatTerrain(wallObs, [-2.0, 0], [4.0, 0]);
  const e = new RsiSimulationEngine(t, cfg(t, { speedMultiplier: 4 }));
  e.start();
  e.getSnapshot().plannedPath = [[-2.0, 0, 0], [4.0, 0, 0]];
  e.step(0.5); // 1.65 * 4 * 0.5 = 3.3m in one call!
  const snap = e.getSnapshot();
  assert.ok(snap.poseGt[0] <= -0.025 - bodyRadius.go2 + 0.01, `Tunneled past thin wall! x=${snap.poseGt[0]}`);
  assert.ok(snap.contactEventCount >= 1);
  console.log(`3. High-speed cross-frame thin-wall check PASSED: stopped at x=${snap.poseGt[0].toFixed(3)}`);
}

// 4. Vertical zRange ground clearance & slope check (overhead beam vs low curb vs body barrier)
{
  const zObs = [
    { kind: 'barrier_wall', x: 1.0, y: 0, z: 1.0, collidable: true, radius: 0.8, scale: 1, yaw: 0, sizeXY: [0.5, 2.0], zRange: [1.0, 2.5] }, // overhead > 0.60m Go2
    { kind: 'rigid_entity', x: 2.5, y: 0, z: -0.5, collidable: true, radius: 0.8, scale: 1, yaw: 0, sizeXY: [0.5, 2.0], zRange: [-0.5, 0.02] }, // below step clearance
    { kind: 'barrier_wall', x: 4.0, y: 0, z: 0.0, collidable: true, radius: 0.8, scale: 1, yaw: 0, sizeXY: [0.5, 2.0], zRange: [0.0, 1.5] }, // true body obstacle
  ];
  const t = flatTerrain(zObs, [-1.5, 0], [6.0, 0]);
  // Give terrain a gentle 10 deg uphill slope along x
  for (let r = 0; r < t.rows; r++) {
    for (let c = 0; c < t.cols; c++) {
      const x = t.minX + c * t.stepX;
      t.heights[r * t.cols + c] = 0.05 * x;
      t.slopesDeg[r * t.cols + c] = 2.86;
    }
  }
  const hitOverhead = sweptCollision(t, [], 0.0, 0, 2.0, 0, bodyRadius.go2, { bodyHeightM: 0.60 });
  assert.equal(hitOverhead, null, 'Overhead beam above 0.60m should NOT falsely block Go2');
  const hitCurb = sweptCollision(t, [], 1.8, 0, 3.2, 0, bodyRadius.go2, { bodyHeightM: 0.60 });
  assert.equal(hitCurb, null, 'Low ground curb <= 0.02m should NOT block');
  const hitWall = sweptCollision(t, [], 3.0, 0, 5.0, 0, bodyRadius.go2, { bodyHeightM: 0.60 });
  assert.ok(hitWall !== null, 'Body-band barrier must block');
  console.log('4. Vertical zRange clearance & slope elevation PASSED');
}

// 5. 90-degree corner sweep + initial overlap escape + goal inside wall
{
  const cornerObs = [
    { kind: 'barrier_wall', x: 0, y: 1.0, z: 0, collidable: true, radius: 2, scale: 1, yaw: 0, sizeXY: [4.0, 0.2] },
    { kind: 'barrier_wall', x: 1.9, y: -1.0, z: 0, collidable: true, radius: 2, scale: 1, yaw: 0, sizeXY: [0.2, 4.0] },
  ];
  const t = flatTerrain(cornerObs, [0, 0], [3, 3]);
  // Corner sweep check across inner vertex (1.8, 0.9)
  assert.ok(sweptCollision(t, [], 1.2, 0.4, 2.6, 1.8, bodyRadius.go2), 'Diagonal corner crossing must collide');

  // Initial overlap: robot inside rock at (0.2, 0)
  const overlapRock = [{ kind: 'rocks', x: 0, y: 0, z: 0, collidable: true, radius: 1, scale: 1, yaw: 0 }];
  const tOverlap = flatTerrain(overlapRock, [0.2, 0], [5, 0]);
  const deeper = sweptCollision(tOverlap, [], 0.2, 0, 0.0, 0, bodyRadius.go2, { allowEscapingOverlap: true });
  assert.ok(deeper && deeper.initialOverlap && !deeper.escaping, 'Moving deeper during overlap must be blocked');
  const escaping = sweptCollision(tOverlap, [], 0.2, 0, 1.8, 0, bodyRadius.go2, { allowEscapingOverlap: true });
  assert.equal(escaping, null, 'Moving strictly outward from overlap should be allowed');

  // Goal inside rock/wall
  const tGoalInWall = flatTerrain(overlapRock, [-4, 0], [0, 0]);
  const eGoal = new RsiSimulationEngine(tGoalInWall, cfg(tGoalInWall));
  eGoal.start();
  assert.equal(eGoal.getSnapshot().status, 'stopped_blocked');
  assert.equal(eGoal.getSnapshot().outcome, 'stopped_blocked');
  console.log('5. Corner sweep, initial overlap escape & goal-in-wall PASSED');
}

// 6. Dynamic obstacle continuous relative sweep
{
  const tDyn = flatTerrain([], [-3, 0], [5, 0]);
  const eDyn = new RsiSimulationEngine(tDyn, cfg(tDyn));
  eDyn.start();
  const s = eDyn.getSnapshot();
  s.plannedPath = [[-3, 0, 0], [5, 0, 0]];
  s.dynamicObstacles = [{ id: 'headon', x: 0, y: 0, vx: -1.5, vy: 0, radius: 0.9, active: true }];
  let minGap = Infinity;
  for (let i = 0; i < 40 && eDyn.getSnapshot().status === 'running'; i++) {
    eDyn.step(0.1);
    const snap = eDyn.getSnapshot();
    const d = snap.dynamicObstacles[0];
    const gap = Math.hypot(snap.poseGt[0] - d.x, snap.poseGt[1] - d.y) - (d.radius + bodyRadius.go2);
    if (gap < minGap) minGap = gap;
  }
  assert.ok(minGap >= -0.02, `Dynamic obstacle penetrated! minGap=${minGap}`);
  console.log(`6. Dynamic obstacle relative sweep PASSED: minGap=${minGap.toFixed(4)}m`);
}

// 7. Soft vegetation (`bushes`) must NOT create invisible air walls
{
  const bushObs = [
    { kind: 'bushes', x: 1.0, y: 0, z: 0, collidable: false, radius: 0.9, scale: 1, yaw: 0 },
    { kind: 'bushes', x: 2.5, y: 0, z: 0, collidable: true, radius: 0.9, scale: 1, yaw: 0 }, // even if flagged, bushes are soft
  ];
  const tBush = flatTerrain(bushObs, [-2.0, 0], [5.0, 0]);
  const eBush = new RsiSimulationEngine(tBush, cfg(tBush));
  eBush.start();
  for (let i = 0; i < 80 && eBush.getSnapshot().status === 'running'; i++) eBush.step(0.1);
  const fin = eBush.getSnapshot();
  assert.equal(fin.outcome, 'arrived_clean');
  assert.equal(fin.contactEventCount, 0);
  console.log('7. Soft vegetation pass-through PASSED (no air wall)');
}

// 8. Ordinary obstacle dead-end block statusMessage & A2UI post-contact surface propagation
{
  // Tight 4-wall enclosure around (-0.63, 0) sized for Go2 bodyRadius=0.50m (zero initial overlap)
  const boxObs = [
    { kind: 'barrier_wall', x: 0.0, y: 0.0, z: 0, collidable: true, radius: 2, scale: 1, yaw: 0, sizeXY: [0.2, 2.0] },
    { kind: 'barrier_wall', x: -1.25, y: 0.0, z: 0, collidable: true, radius: 2, scale: 1, yaw: 0, sizeXY: [0.2, 2.0] },
    { kind: 'barrier_wall', x: -0.625, y: 0.615, z: 0, collidable: true, radius: 2, scale: 1, yaw: 0, sizeXY: [1.4, 0.2] },
    { kind: 'barrier_wall', x: -0.625, y: -0.615, z: 0, collidable: true, radius: 2, scale: 1, yaw: 0, sizeXY: [1.4, 0.2] },
  ];
  const tDeadEnd = flatTerrain(boxObs, [-0.63, 0], [3.0, 0]);
  const eDead = new RsiSimulationEngine(tDeadEnd, cfg(tDeadEnd));
  eDead.start();
  eDead.getSnapshot().plannedPath = [[-0.63, 0, 0], [3.0, 0, 0]];
  for (let i = 0; i < 60 && eDead.getSnapshot().status === 'running'; i++) {
    eDead.step(0.1);
  }
  const deadFin = eDead.getSnapshot();
  assert.equal(deadFin.status, 'stopped_blocked');
  assert.equal(deadFin.outcome, 'stopped_blocked');
  assert.ok(
    (deadFin.statusMessage.includes('已碰撞刹停') || deadFin.statusMessage.includes('阻挡，已停靠')) &&
      !deadFin.statusMessage.includes('安全停靠') &&
      !deadFin.statusMessage.includes('安全抵达') &&
      !deadFin.statusMessage.includes('安全'),
    `Dead-end blocked statusMessage must not say 安全停靠/安全抵达: ${deadFin.statusMessage}`
  );

  // 8a. Verify default strict collision-stop propagates stopped_blocked & retry label to A2UI surfaces
  const rockObs = [{ kind: 'rocks', x: 0, y: 0, z: 0, collidable: true, radius: 1, scale: 1, yaw: 0 }];
  const tRock = flatTerrain(rockObs, [-1.6, 0], [5, 0]);
  const agent = new WildSimA2uiAgent(tRock);
  agent.engine.updateConfig({ rsiNavEnabled: false });
  agent.engine.start();
  agent.engine.getSnapshot().plannedPath = [[-1.6, 0, 0], [5, 0, 0]];
  agent.engine.getSnapshot().poseGt = [-1.6, 0, 0, 0];
  for (let i = 0; i < 80 && agent.engine.getSnapshot().status === 'running'; i++) {
    agent.engine.step(0.1);
  }
  agent.syncAllSurfaces(true);
  const simSurface = agent.processor.model.getSurface('viewport-surface');
  const telSurface = agent.processor.model.getSurface('telemetry-surface');
  const ctrlSurface = agent.processor.model.getSurface('control-surface');
  assert.ok(simSurface && telSurface && ctrlSurface);
  const simStatusMsg = String(simSurface.dataModel.get('/sim/statusMessage'));
  const simOutcome = String(simSurface.dataModel.get('/sim/outcome'));
  const runLabel = String(ctrlSurface.dataModel.get('/ui/runButtonLabel'));
  assert.equal(simOutcome, 'stopped_blocked');
  assert.ok(simStatusMsg.includes('已碰撞刹停') && !simStatusMsg.includes('安全'), simStatusMsg);
  assert.equal(runLabel, '受阻后重试导航');

  // 8b. Defense-in-depth: explicit stopOnCollision=false allows hold-and-replan arrival, which MUST report arrived_with_contact (SPL=0, never 安全抵达)
  agent.engine.updateConfig({ rsiNavEnabled: false, stopOnCollision: false });
  agent.engine.resetSimulation();
  agent.engine.start();
  agent.engine.getSnapshot().plannedPath = [[-1.6, 0, 0], [5, 0, 0]];
  agent.engine.getSnapshot().poseGt = [-1.6, 0, 0, 0];
  for (let i = 0; i < 120 && agent.engine.getSnapshot().status === 'running'; i++) {
    agent.engine.step(0.1);
  }
  agent.syncAllSurfaces(true);
  const softOutcome = String(simSurface.dataModel.get('/sim/outcome'));
  const softMsg = String(simSurface.dataModel.get('/sim/statusMessage'));
  const softRunLabel = String(ctrlSurface.dataModel.get('/ui/runButtonLabel'));
  assert.ok(!softMsg.includes('安全抵达') && !softMsg.includes('安全停靠'), `Soft-contact mode leaked 安全: ${softMsg}`);
  if (softOutcome === 'arrived_with_contact') {
    assert.equal(agent.engine.getSnapshot().spl, 0);
    assert.ok(softMsg.includes('发生接触后抵达'), softMsg);
    assert.equal(softRunLabel, '接触后重跑 RSI 导航');
  } else {
    assert.equal(softOutcome, 'stopped_blocked');
  }
  agent.dispose();
  console.log('8. Ordinary obstacle stopped_blocked & A2UI defense-in-depth post-contact status text PASSED');
}

console.log('ALL COLLISION REGRESSION TESTS PASSED.');
