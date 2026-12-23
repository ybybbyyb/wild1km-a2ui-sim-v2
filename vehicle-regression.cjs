const assert = require('node:assert/strict');
const fs = require('fs'), es = require('esbuild'), m = {};
global.self = global;
global.location = { search: '?scene=indoor_kosmo1124&visual=solid' };
global.fetch = async (u) => { if (!u.startsWith('/assets/') || u.includes('..'))
    throw Error(u); return new Response(fs.readFileSync((process.argv[2] || 'public') + u.split('?')[0])); };
let b = es.buildSync({ stdin: { contents: ['rsiEngine', 'profiles', 'terrainLoader', 'collision'].map(k => "export * from './src/sim/" + k + "'").join(';'), resolveDir: process.cwd() }, platform: 'node', bundle: true, write: false, logLevel: 'silent' });
new Function('module', 'require', b.outputFiles[0].text)(m, require);
const { RsiSimulationEngine, loadSceneTerrain, createDefaultUnderlyingModules, isTerrainValidCell, sweptCollision } = m.exports;
(async () => {
    let t = await loadSceneTerrain('indoor_kosmo1124'), valid = (x, y) => +isTerrainValidCell(t, x, y);
    console.log(t.indoorScan.meshUrl, !!t.trenchSupport, t.tasks.seed, t.tasks.splits.dev[0].route_id);
    assert.ok(t.trenchSupport);
    const parts = t.obstacles.filter(o => o.parkedVehicle);
    assert.equal(parts.length, 11);
    for (const part of parts) {
        assert.equal(valid(part.x, part.y), 0);
        for (const sign of [-1, 1]) {
            const distance = part.radius + 1;
            const hit = sweptCollision(t, [], part.x, part.y + sign * distance, part.x, part.y, .25, { staticObstacles: [part] });
            assert.ok(hit && hit.fraction > 0 && hit.fraction < 1 && hit.kind === 'parked_vehicle');
        }
    }
    for (const [x, y] of [[-12.185, -23.477], [-14.061, -22.502], [-14.305, -23.374], [11.248, -1.748]]) {
        for (const d of [-1, 1]) {
            const hit = sweptCollision(t, [], x, y - 1.5 * d, x, y + 1.5 * d, .25, { bodyHeightM: .6, allowEscapingOverlap: true });
            assert.equal(hit?.kind, 'parked_vehicle');
        }
    }
    for (const [start, goal, x, y] of [
        [[-13.68, -24.457], [-15.18, -21.858], -14.305, -23.374],
        [[11.248, -.248], [11.248, -8], 11.248, -1.748],
    ]) for (const d of [1, -1]) {
        let [A, B] = [start, goal];
        if (d < 0)
            [A, B] = [B, A];

        assert.ok(valid(...A) && valid(...B));
        for (let force of [false, true]) {
            let e = new RsiSimulationEngine(t, { sceneId: 'indoor_kosmo1124', robotId: 'go2', slamId: 'fast_livo2', mappingId: '3dgs_physics', rsiNavEnabled: true, rsiNavModuleId: 'regime_cegis_54d', underlyingModules: createDefaultUnderlyingModules('regime_cegis_54d', 'ts_demo_template'), routeId: t.tasks.splits.dev[0].route_id, asyncLatencyNoise: false, dynamicObstacles: false, speedMultiplier: 1, cameraMode: 'follow', customGoal: B, trenchPhysicsEnabled: true, forcedDrive: force ? { vMps: .65, wRadps: 0, bypassEdgeGuard: false } : null }, { headlessRollout: false, recordStepTrace: true });
            e.setCustomStartPose([...A, Math.atan2(B[1] - A[1], B[0] - A[0])]);
            e.start();
            let s = e.getSnapshot(), P = s.plannedPath, min = 99, iv = 0, i = 0, near;
            for (; i < 600 && s.status === 'running'; i++) {
                e.step(.05);
                s = e.getSnapshot();
                let [u, v] = s.poseGt, r = Math.hypot(u - x, v - y);
                if (r < min) {
                    min = r;
                    near = [i + 1, u, v];
                }
                if (!valid(u, v))
                    iv++;
            }
            assert.equal(s.status, force ? 'stopped_blocked' : 'arrived');
            assert.equal(s.collisionCount, force ? 1 : 0);
            if (!force) assert.equal(iv, 0);
            assert.ok(min > .25);
            if (force)
                assert.equal(s.velocityMps, 0);
            console.log({ A, B, force, steps: i, planned: P.length, status: s.status, min, near });
        }
    }
})().catch(e => { console.error(e); process.exitCode = 1; });
