// Run after build-kosmo-ground.cjs. Read the original survey, never last run's routes.
// Project non-ground V4 surfaces intersecting the Go2 body height band onto 5 cm cells.
const fs = require('fs'), es = require('esbuild'), m = {};
global.self = global;
global.location = { search: '?scene=indoor_kosmo1124&visual=solid' };
global.fetch = async (u) => { if (!u.startsWith('/assets/') || u.includes('..'))
    throw Error(u); if (u.endsWith('route-cells.bin'))
    return new Response(new Uint8Array(Math.ceil(1451 * 1571 / 8))); return new Response(fs.readFileSync('public' + u.split('?')[0])); };
let b = es.buildSync({ stdin: { contents: ['rsiEngine', 'profiles', 'terrainLoader', 'collision'].map(k => "export * from './src/sim/" + k + "'").join(';'), resolveDir: process.cwd() }, platform: 'node', bundle: true, write: false, logLevel: 'silent' });
new Function('module', 'require', b.outputFiles[0].text)(m, require);
const { loadSceneTerrain, isTerrainValidCell, sweptCollision } = m.exports;
(async () => {
    let t = await loadSceneTerrain('indoor_kosmo1124'), valid = (x, y) => +isTerrainValidCell(t, x, y);
    console.log(t.indoorScan.meshUrl, !!t.trenchSupport, t.tasks.seed, t.tasks.splits.dev[0].route_id);
    let g = t.trenchSupport.siteGround, w = fs.readFileSync('public/assets/indoor-scans/indoor_kosmo1124/walk.bin');
    const meshMask = new Uint8Array(g.mm.length);
    function paint(a, b, c, d, e, f) {
        const n = Math.max(1, Math.ceil(Math.max(Math.abs(d - a), Math.abs(e - b), Math.abs(c - f)) * 40));
        for (let i = 0; i <= n; i++) {
            const x = Math.round((a + (d - a) * i / n + 37.5) * 20), y = Math.round((b + (e - b) * i / n + 41.5) * 20), z = c + (f - c) * i / n, k = y * g.cols + x;
            if (x >= 0 && x < g.cols && y >= 0 && y < g.rows && z > g.mm[k] / 1000 + .11 && z < g.mm[k] / 1000 + .65)
                meshMask[k] = 1;
        }
    }
    const dir = 'public/assets/indoor-scans/indoor_kosmo1124/';
    let buf = fs.readFileSync(dir + 'solid_trench_candidate.glb'), n = buf.readUInt32LE(12), j = JSON.parse(buf.subarray(20, 20 + n));
    function data(i) { let a = j.accessors[i], v = j.bufferViews[a.bufferView]; return new ({ 5123: Uint16Array, 5125: Uint32Array, 5126: Float32Array }[a.componentType])(buf.buffer, buf.byteOffset + 28 + n + (v.byteOffset || 0) + (a.byteOffset || 0), a.count * (a.type == 'VEC3' ? 3 : 1)); }
    for (let node of j.nodes) {
        if (/^Solid_0[123]_/.test(node.name))
            continue;
        let q = j.meshes[node.mesh].primitives[0], v = data(q.attributes.POSITION), r = data(q.indices);
        for (let i = 0; i < r.length; i += 3) {
            let l = r[i] * 3, m = r[i + 1] * 3, k = r[i + 2] * 3;
            let a = v[l], b = v[l + 1], c = v[l + 2], d = v[m], e = v[m + 1], f = v[m + 2], h = v[k], s = v[k + 1], z = v[k + 2];
            if (Math.min(c, f, z) > 1.1 || Math.max(c, f, z) < -.5 || Math.min(a, d, h) > 35 || Math.max(a, d, h) < -37.5 || Math.min(b, e, s) > 37 || Math.max(b, e, s) < -41.5)
                continue;
            let steps = Math.max(1, Math.ceil(Math.max(Math.abs(d - a), Math.abs(e - b), Math.abs(c - f), Math.abs(h - a), Math.abs(s - b), Math.abs(z - c)) * 40));
            for (let n = 0; n <= steps; n++) {
                let t = n / steps;
                paint(a + (d - a) * t, b + (e - b) * t, c + (f - c) * t, a + (h - a) * t, b + (s - b) * t, c + (z - c) * t);
            }
        }
    }
    const occ = meshMask;
    if (process.argv[2])
        fs.writeFileSync(process.argv[2], meshMask);
    // Two-pass obstacle distance, in centimetres. Keep the 33 cm edge guard.
    let W = 726, H = 786, N = W * H, coords = i => [+(i % W / 10 - 37.5).toFixed(1), +(Math.floor(i / W) / 10 - 41.5).toFixed(1)], id = (x, y) => Math.round((y + 41.5) * 10) * W + Math.round((x + 37.5) * 10), gi = i => Math.floor(i / W) * 2 * g.cols + i % W * 2;
    const distance = Uint8Array.from(occ, a => a ? 0 : 255);
    for (const dir of [1, -1])
        for (let k = dir === 1 ? 0 : occ.length - 1; k >= 0 && k < occ.length; k += dir) {
            const p = k - dir * g.cols;
            if (p <= 0 || p >= occ.length - 1)
                continue;
            distance[k] = Math.min(distance[k], distance[k - dir] + 5, distance[p] + 5, distance[p - 1] + 7, distance[p + 1] + 7);
        }
    const margin = new Uint8Array(N), free = new Uint8Array(N), cost = new Float32Array(N);
    for (let i = 0; i < N; i++) {
        let k = gi(i), x = i % W / 10 - 37.5, y = Math.floor(i / W) / 10 - 41.5;
        const z = g.mm[k];
        if (g.clearance[k] < 36 || distance[k] < 33 || z < -480 || z > 350 || sweptCollision(t, [], x, y, x, y, .29))
            continue;
        const b = w[Math.round((y + 50) * 10) * 960 + Math.round((x + 56) * 10)];
        let d = Math.min(distance[k], g.clearance[k], 130);
        if (d > 45 && sweptCollision(t, [], x, y, x, y, .55))
            d = 40;
        margin[i] = d;
        free[i] = 1;
        cost[i] = 1 + Math.max(0, 1.1 - d / 100) ** 2 * 8 + (!valid(x, y) ? 1 : 0) + (!b ? 0.7 : 0);
    }
    // Label-correcting shortest path on an eight-neighbour 10 cm grid.
    // Require both axial neighbours to be free before taking a diagonal.
    function plan(start, goal) {
        const D = new Float64Array(N).fill(Infinity), parent = new Int32Array(N).fill(-1);
        const a = id(...start), b = id(...goal), q = [a], inQueue = new Uint8Array(N);
        if (!free[a] || !free[b])
            return [];
        D[a] = 0;
        for (let head = 0; head < q.length; head++) {
            const i = q[head];
            inQueue[i] = 0;
            for (let delta of [-1, 1, -W, W, -W - 1, W - 1, -W + 1, W + 1]) {
                const j = i + delta;
                if (!free[j] || Math.abs(j % W - i % W) > 1)
                    continue;
                let diag = Math.abs(delta) !== 1 && Math.abs(delta) !== W;
                if (diag && (!free[i + (delta > 0 ? W : -W)] || !free[j - (delta > 0 ? W : -W)]))
                    continue;
                let d = D[i] + (diag ? Math.SQRT2 : 1) * cost[j];
                if (d < D[j]) {
                    D[j] = d;
                    parent[j] = i;
                    if (!inQueue[j]) {
                        q.push(j);
                        inQueue[j] = 1;
                    }
                }
            }
        }
        if (!isFinite(D[b]))
            return [];
        let path = [];
        for (let i = b; i !== -1; i = parent[i])
            path.push(coords(i));
        path.reverse();
        path[0] = start;
        path[path.length - 1] = goal;
        return path;
    }
    // Only surveyed endpoints outside the reachable safe component move.
    // Start and goal are optional. Null keeps the original XY.
    const settings = { 1: [], 2: [], 7: [], 11: [], 12: [], 3: [[-6.1, 21.55]], 4: [[-13.9, 7.7461], [9.9, 7.9299]], 5: [[-14, 10.9]], 6: [[-3.6, 3.8]], 8: [null, [12.18, -8]], 9: [], 10: [[10.1, -29.7]] };
    const plans = {};
    for (let rt of JSON.parse(fs.readFileSync(dir + 'trajectory.json')).routes) {
        const n = +rt.route_id.slice(-2), opt = settings[n];
        if (!opt)
            continue;
        const a = opt[0] || rt.start_xyz.slice(0, 2), b = opt[1] || rt.goal_xyz.slice(0, 2), path = plan(a, n === 2 ? [10.2, 23.5] : b);
        // The 02 approach ends 0.34 m from the equipment landmark. Keep its original scoring target.
        console.log(n, margin[id(...a)], margin[id(...b)], path.length, path.filter((p, i) => i % 35 === 0).map(p => p.join(',')).join(' '));
        plans[n] = path;
    }
    const extra = new Uint8Array(Math.ceil(g.mm.length / 8));
    const routes = {};
    for (let [n, path] of Object.entries(plans)) {
        if (!path.length)
            throw Error('No path ' + n);
        for (let [x, y] of path) {
            const k = gi(id(x, y));
            for (let l = -14; l <= 14; l++)
                for (let a = -14; a <= 14; a++) {
                    const idx = k + l * g.cols + a;
                    if (l * l + a * a > 196 || distance[idx] < 32 || g.clearance[idx] <= 33 || g.mm[idx] < -480 || g.mm[idx] > 350)
                        continue;
                    let px = idx % g.cols / 20 - 37.5, py = Math.floor(idx / g.cols) / 20 - 41.5;
                    if (!(extra[idx >> 3] & (1 << (idx & 7))) && !sweptCollision(t, [], px, py, px, py, .28))
                        extra[idx >> 3] |= 1 << (idx & 7);
                }
        }
        routes['K1124-' + n.padStart(2, '0')] = path;
    }
    fs.writeFileSync('src/sim/kosmoRoutes.ts', '// V4 site XY in metres, generated by build-kosmo-routes.cjs.\nexport const siteRoutes: Record<string, [number,number][]> = {\n' + Object.entries(routes).map(([name, line]) => '  "' + name + '": ' + JSON.stringify(line)).join(',\n') + '\n};\n');
    fs.writeFileSync('public/assets/indoor-scans/indoor_kosmo1124/trench_candidate/route-cells.bin', extra);
})().catch(e => { console.error(e); process.exitCode = 1; });
