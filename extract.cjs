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

    const save=(key,v)=>fs.writeFileSync('../grid/'+key+'.bin',v);
    const v0=new Uint8Array(g.mm.length),v1=v0.slice(),hit=v0.slice(),wall=v0.slice()
    g.routeCells=fs.readFileSync(dir+'trench_candidate/route-cells.bin')
    for(let k=0;k<v0.length;k++){
      const x=k%g.cols/20+g.minX,y=Math.floor(k/g.cols)/20+g.minY
      v1[k]=valid(x,y)
      hit[k]=+!!sweptCollision(t,[],x,y,x,y,.29)
      wall[k]=+!!sweptCollision(t,[],x,y,x,y,.25)
    }
    g.routeCells=null
    for(let k=0;k<v0.length;k++)v0[k]=valid(k%g.cols/20+g.minX,Math.floor(k/g.cols)/20+g.minY)
    for(let [k,v]of Object.entries({before:v0,valid:v1,proxy:hit,body:wall,margin:distance,edge:g.clearance}))save(k,v)
})().catch(e=>{console.error(e);process.exitCode=1})
