// Run from the project root with: node tests/indoorScan.mjs
import assert from 'node:assert/strict';
import { existsSync, readFileSync, statSync } from 'node:fs';
import path from 'node:path';

const EXPECTED_SWLS_SCENES = [
  'indoor_floor1',
  'indoor_stairs',
  'indoor_meeting1',
  'indoor_meeting2',
  'indoor_office3',
];
const KOSMO_SCENE_ID = 'indoor_kosmo1124';

const root = process.cwd();
const typesSrc = readFileSync(path.join(root, 'src', 'sim', 'types.ts'), 'utf8');
const profilesSrc = readFileSync(path.join(root, 'src', 'sim', 'profiles.ts'), 'utf8');
const indoorSrc = readFileSync(path.join(root, 'src', 'sim', 'indoorScan.ts'), 'utf8');
const loaderSrc = readFileSync(path.join(root, 'src', 'sim', 'terrainLoader.ts'), 'utf8');
const viewportSrc = readFileSync(path.join(root, 'src', 'a2ui', 'components', 'WildTerrainViewport.tsx'), 'utf8');

assert.ok(loaderSrc.includes('loadIndoorScanScene'), 'terrainLoader.ts must wire loadIndoorScanScene');
assert.ok(viewportSrc.includes('indoorScanLayer'), 'WildTerrainViewport.tsx must mount indoorScanLayer');
assert.ok(typesSrc.includes(`'${KOSMO_SCENE_ID}'`), `types.ts missing ${KOSMO_SCENE_ID}`);
assert.ok(profilesSrc.includes(`${KOSMO_SCENE_ID}:`), `profiles.ts missing ${KOSMO_SCENE_ID}`);
assert.ok(indoorSrc.includes(`'${KOSMO_SCENE_ID}'`), `indoorScan.ts missing ${KOSMO_SCENE_ID}`);
assert.ok(
  existsSync(path.join(root, 'scripts', 'importKosmo1124.mjs')),
  'scripts/importKosmo1124.mjs must exist'
);

const assetsRoot = path.join(root, 'public', 'assets', 'indoor-scans');
assert.ok(existsSync(path.join(assetsRoot, 'catalog.json')), 'catalog.json must exist');

const kosmoImported = existsSync(path.join(assetsRoot, KOSMO_SCENE_ID, 'meta.json'));
const catalog = JSON.parse(readFileSync(path.join(assetsRoot, 'catalog.json'), 'utf8'));
const expectedCatalogCount = kosmoImported ? 6 : 5;
assert.equal(
  catalog.scenes.length,
  expectedCatalogCount,
  `catalog.json must list ${expectedCatalogCount} scenes (kosmoImported=${kosmoImported})`
);

function distPointToSeg(px, py, ax, ay, bx, by) {
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;
  if (lenSq <= 1e-12) return Math.hypot(px - ax, py - ay);
  const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / lenSq));
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

let totalBytes = 0;
for (const sceneId of EXPECTED_SWLS_SCENES) {
  assert.ok(typesSrc.includes(`'${sceneId}'`), `types.ts missing ${sceneId}`);
  assert.ok(profilesSrc.includes(`${sceneId}:`), `profiles.ts missing ${sceneId}`);

  const dir = path.join(assetsRoot, sceneId);
  for (const file of ['meta.json', 'splats.bin', 'grid.bin', 'trajectory.json', 'obstacles.json', 'preview.jpg']) {
    const full = path.join(dir, file);
    assert.ok(existsSync(full), `${sceneId}/${file} missing`);
    const sz = statSync(full).size;
    assert.ok(sz > 0, `${sceneId}/${file} is empty`);
    assert.ok(sz < 20 * 1024 * 1024, `${sceneId}/${file} exceeds 20 MB (${sz} bytes)`);
    totalBytes += sz;
  }

  const meta = JSON.parse(readFileSync(path.join(dir, 'meta.json'), 'utf8'));
  assert.equal(meta.scene_id, sceneId);
  assert.equal(meta.device_model, 'SWLS-H70');
  assert.equal(meta.has_3dgs, true, `${sceneId} must have has_3dgs=true`);
  assert.equal(meta.has_mesh, true, `${sceneId} must have has_mesh=true`);
  assert.ok(meta.splat_count >= 50000, `${sceneId} too few splats: ${meta.splat_count}`);

  // Verify Ashara 2DGS gaussians_3dgs.bin
  const gsPath = path.join(dir, 'gaussians_3dgs.bin');
  assert.ok(existsSync(gsPath), `${sceneId}/gaussians_3dgs.bin missing`);
  const gsBuf = readFileSync(gsPath);
  assert.equal(gsBuf.byteLength, meta.gs_splat_count * 32, `${sceneId} gaussians_3dgs.bin length mismatch`);
  assert.ok(gsBuf.byteLength > 1000000 && gsBuf.byteLength < 15 * 1024 * 1024);
  const gsArr = new Float32Array(gsBuf.buffer, gsBuf.byteOffset, meta.gs_splat_count * 8);
  let gsOk = true;
  for (let i = 0; i < meta.gs_splat_count; i += Math.max(1, Math.floor(meta.gs_splat_count / 2000))) {
    for (let j = 0; j < 8; j++) if (!Number.isFinite(gsArr[i * 8 + j])) gsOk = false;
  }
  assert.ok(gsOk, `${sceneId} gaussians_3dgs.bin contains non-finite values`);
  totalBytes += gsBuf.byteLength;

  // Verify local Open3D Poisson mesh.glb with embedded RGB photo UV texture
  const meshPath = path.join(dir, 'mesh.glb');
  assert.ok(existsSync(meshPath), `${sceneId}/mesh.glb missing`);
  const meshBuf = readFileSync(meshPath);
  assert.ok(meshBuf.byteLength > 100000 && meshBuf.byteLength < 15 * 1024 * 1024);
  assert.equal(meshBuf.readUInt32LE(0), 0x46546c67, `${sceneId}/mesh.glb invalid glTF magic`);
  const jsonLen = meshBuf.readUInt32LE(12);
  const gltfJson = JSON.parse(meshBuf.subarray(20, 20 + jsonLen).toString('utf8'));
  assert.ok(
    gltfJson.meshes?.[0]?.primitives?.[0]?.attributes?.TEXCOORD_0 !== undefined,
    `${sceneId}/mesh.glb missing TEXCOORD_0 UV map`
  );
  assert.ok(Array.isArray(gltfJson.images) && gltfJson.images.length >= 1, `${sceneId}/mesh.glb missing embedded RGB texture image`);
  assert.equal(meta.has_rgb_texture, true, `${sceneId} must have has_rgb_texture=true`);
  assert.equal(meta.default_visual_mode, 'mesh', `${sceneId} must default to mesh mode`);
  const minCov = sceneId === 'indoor_floor1' ? 45 : 55;
  assert.ok((meta.texture_coverage_pct ?? 0) >= minCov, `${sceneId} RGB texture coverage too low: ${meta.texture_coverage_pct}%`);
  totalBytes += meshBuf.byteLength;

  const splatBuf = readFileSync(path.join(dir, 'splats.bin'));
  assert.equal(splatBuf.byteLength, meta.splat_count * 32, `${sceneId} splats.bin byteLength mismatch`);
  const splats = new Float32Array(splatBuf.buffer, splatBuf.byteOffset, meta.splat_count * 8);
  let rMin = 1, rMax = 0, finiteOk = true;
  const step = Math.max(1, Math.floor(meta.splat_count / 2000));
  for (let i = 0; i < meta.splat_count; i += step) {
    const o = i * 8;
    for (let j = 0; j < 8; j++) {
      if (!Number.isFinite(splats[o + j])) finiteOk = false;
    }
    rMin = Math.min(rMin, splats[o + 4]);
    rMax = Math.max(rMax, splats[o + 4]);
  }
  assert.ok(finiteOk, `${sceneId} splats.bin has non-finite values`);
  assert.ok(rMax - rMin > 0.25, `${sceneId} RGB color variance too low (${rMin}..${rMax})`);

  const cellCount = meta.grid.rows * meta.grid.cols;
  const gridBuf = readFileSync(path.join(dir, 'grid.bin'));
  assert.equal(gridBuf.byteLength, cellCount * 9, `${sceneId} grid.bin size mismatch`);
  const validCells = new Uint8Array(gridBuf.buffer, gridBuf.byteOffset + cellCount * 8, cellCount);
  let validCnt = 0;
  for (let i = 0; i < cellCount; i++) if (validCells[i] === 1) validCnt++;
  assert.ok(validCnt >= 20, `${sceneId} too few walkable cells: ${validCnt}`);

  const trajDoc = JSON.parse(readFileSync(path.join(dir, 'trajectory.json'), 'utf8'));
  assert.ok(trajDoc.trajectory.length >= 50, `${sceneId} trajectory too short`);
  assert.equal(trajDoc.routes.length, 12, `${sceneId} must have 12 routes`);
  for (const sp of ['dev', 'protection', 'confirm']) {
    assert.ok(trajDoc.routes.some((r) => r.split === sp), `${sceneId} missing split ${sp}`);
  }
}

if (kosmoImported) {
  const dir = path.join(assetsRoot, KOSMO_SCENE_ID);
  for (const file of [
    'mesh.glb',
    'meta.json',
    'splats.bin',
    'grid.bin',
    'trajectory.json',
    'obstacles.json',
    'preview.jpg',
  ]) {
    const full = path.join(dir, file);
    assert.ok(existsSync(full), `${KOSMO_SCENE_ID}/${file} missing`);
    const sz = statSync(full).size;
    assert.ok(sz > 0, `${KOSMO_SCENE_ID}/${file} is empty`);
    totalBytes += sz;
  }

  const meta = JSON.parse(readFileSync(path.join(dir, 'meta.json'), 'utf8'));
  assert.equal(meta.scene_id, KOSMO_SCENE_ID);
  assert.equal(meta.default_ceiling_clip, false, `${KOSMO_SCENE_ID} must disable ceiling clip by default`);
  assert.equal(meta.default_visual_mode, 'mesh', `${KOSMO_SCENE_ID} must default to mesh mode`);
  assert.equal(meta.has_mesh, true, `${KOSMO_SCENE_ID} must set has_mesh=true`);
  assert.equal(meta.mesh_file, 'mesh.glb', `${KOSMO_SCENE_ID} must set mesh_file=mesh.glb`);
  assert.equal(meta.is_outdoor, true, `${KOSMO_SCENE_ID} must set is_outdoor=true`);

  const splatBuf = readFileSync(path.join(dir, 'splats.bin'));
  assert.equal(splatBuf.byteLength, meta.splat_count * 32, `${KOSMO_SCENE_ID} splats.bin byteLength mismatch`);

  const cellCount = meta.grid.rows * meta.grid.cols;
  const gridBuf = readFileSync(path.join(dir, 'grid.bin'));
  assert.equal(gridBuf.byteLength, cellCount * 9, `${KOSMO_SCENE_ID} grid.bin size mismatch`);
  const validCells = new Uint8Array(gridBuf.buffer, gridBuf.byteOffset + cellCount * 8, cellCount);
  let validCnt = 0;
  for (let i = 0; i < cellCount; i++) if (validCells[i] === 1) validCnt++;
  assert.ok(validCnt >= 20, `${KOSMO_SCENE_ID} too few walkable cells: ${validCnt}`);

  const trajDoc = JSON.parse(readFileSync(path.join(dir, 'trajectory.json'), 'utf8'));
  assert.ok(trajDoc.trajectory.length >= 50, `${KOSMO_SCENE_ID} trajectory too short`);
  assert.equal(trajDoc.routes.length, 12, `${KOSMO_SCENE_ID} must have 12 routes`);
  for (const sp of ['dev', 'protection', 'confirm']) {
    assert.ok(trajDoc.routes.some((r) => r.split === sp), `${KOSMO_SCENE_ID} missing split ${sp}`);
  }

  const obsDoc = JSON.parse(readFileSync(path.join(dir, 'obstacles.json'), 'utf8'));
  for (const rt of trajDoc.routes) {
    const poly = rt.path_xy_m;
    for (const o of obsDoc.obstacles || []) {
      for (let j = 1; j < poly.length; j++) {
        const d = distPointToSeg(o.x, o.y, poly[j - 1][0], poly[j - 1][1], poly[j][0], poly[j][1]);
        assert.ok(
          d >= o.radius * 1.15,
          `${KOSMO_SCENE_ID} route ${rt.route_id} collides with obstacle at (${o.x},${o.y}), d=${d.toFixed(3)}m`
        );
      }
    }
  }
}

console.log(
  `Indoor scan test PASSED (${kosmoImported ? '5 SWLS-H70 + indoor_kosmo1124' : '5 SWLS-H70 + indoor_kosmo1124 registration'} verified, total ${(totalBytes / 1024 / 1024).toFixed(2)} MB).`
);
