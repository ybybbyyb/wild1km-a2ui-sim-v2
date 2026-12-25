import { fitStationGate } from './stationGate';
import { stationFinish } from './stationFinish';
import { stationX, stationY, yardDistance } from './station';
import { createShrubSpeciesAssets } from './shrubModels';
import { sampleTerrainHeight } from './terrainLoader';
import { sampleWaterInfo } from './water';
import * as T from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import type { TerrainData } from './types';

const base = '/assets/highlands/';
let library: Promise<T.Group> | undefined;

interface FoliageUniforms {
  uTime: { value: number };
  uSunDir: { value: T.Vector3 };
  uSunColor: { value: T.Color };
}

/**
 * Patch a foliage MeshStandardMaterial with subtle height-weighted wind sway and
 * sunlit backlit subsurface scattering transmission so conifer crowns & shrubs
 * visibly filter and react to sunlight.
 */
function patchFoliageMaterial(
  mat: T.MeshStandardMaterial,
  shared: FoliageUniforms,
  cacheTag: string,
  swayAmp = 0.032,
  translucency = 0.85
): void {
  mat.customProgramCacheKey = () => 'wild-foliage-v1-' + cacheTag;
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.uTime = shared.uTime;
    shader.uniforms.uSunDir = shared.uSunDir;
    shader.uniforms.uSunColor = shared.uSunColor;

    shader.vertexShader =
      `uniform float uTime;\nvarying vec3 vFolWorldPos;\n` +
      shader.vertexShader.replace(
        '#include <begin_vertex>',
        `#include <begin_vertex>
        float swayH = smoothstep(0.18, 1.0, position.y);
        #ifdef USE_INSTANCING
          vec3 instOrigin = vec3(instanceMatrix[3][0], instanceMatrix[3][1], instanceMatrix[3][2]);
        #else
          vec3 instOrigin = vec3(0.0);
        #endif
        float phase = uTime * 1.45 + instOrigin.x * 0.25 + instOrigin.z * 0.21;
        transformed.x += sin(phase) * ${swayAmp.toFixed(4)} * swayH;
        transformed.z += cos(phase * 0.83 + 1.1) * ${(swayAmp * 0.7).toFixed(4)} * swayH;`
      ).replace(
        '#include <worldpos_vertex>',
        `#include <worldpos_vertex>
        #ifdef USE_INSTANCING
          vFolWorldPos = (modelMatrix * instanceMatrix * vec4(transformed, 1.0)).xyz;
        #else
          vFolWorldPos = (modelMatrix * vec4(transformed, 1.0)).xyz;
        #endif`
      );

    shader.fragmentShader =
      `uniform vec3 uSunDir;\nuniform vec3 uSunColor;\nvarying vec3 vFolWorldPos;\n` +
      shader.fragmentShader.replace(
        '#include <opaque_fragment>',
        `vec3 folViewDir = normalize(cameraPosition - vFolWorldPos);
        vec3 folSunDir = normalize(uSunDir);
        vec3 folWorldN = normalize(normal);
        float backScatter = pow(clamp(dot(folViewDir, -folSunDir + folWorldN * 0.35), 0.0, 1.0), 2.8) * 0.62
          + max(0.0, dot(-folWorldN, folSunDir)) * 0.22;
        vec3 sssTint = vec3(1.18, 1.38, 0.52);
        outgoingLight += uSunColor * diffuseColor.rgb * sssTint * backScatter * ${translucency.toFixed(3)};
        #include <opaque_fragment>`
      );
  };
}

export function highlandsLayer(
  t: TerrainData,
  root: T.Group,
  ground: T.MeshStandardMaterial,
  failed: () => void
) {
  const isHighlands1km = t.sceneId === 'highlands_1km';
  const key = isHighlands1km ? 'A' : t.sceneId.slice(-1);
  const textures: T.Texture[] = [];
  if (!isHighlands1km) {
    for (const ch of ['Diffuse', 'nor_gl', 'Rough']) {
      const tex = new T.TextureLoader().load(base + key + ch + '.jpg', undefined, undefined, failed);
      tex.wrapS = tex.wrapT = T.RepeatWrapping;
      tex.repeat.set(310, 310);
      tex.anisotropy = 4;
      if (ch === 'Diffuse') tex.colorSpace = T.SRGBColorSpace;
      textures.push(tex);
    }
    [ground.map, ground.normalMap, ground.roughnessMap] = textures;
    ground.color.set(key === 'A' ? 0xc7edb4 : key === 'B' ? 0xffdfbf : 0xa4b7ac);
    ground.roughness = key === 'C' ? 0.55 : 0.96;
  }

  const foliageUniforms: FoliageUniforms = {
    uTime: { value: 0 },
    uSunDir: { value: new T.Vector3(1.45, 0.58, 0.55).normalize() },
    uSunColor: { value: new T.Color(0xffe2b0) },
  };

  let dead = false;
  const finish = stationFinish();
  let yard: T.Group | undefined;
  function releaseYard(g: T.Group) {
    g.removeFromParent();
    g.traverse((o) => {
      if (o instanceof T.Mesh) {
        o.geometry.dispose();
        for (const m of [o.material].flat()) {
          for (const v of Object.values(m)) if (v instanceof T.Texture) v.dispose();
          m.dispose();
        }
      }
    });
  }
  if (!isHighlands1km) {
    new GLTFLoader().load(
      '/assets/substations/' + key + '.glb?v=20261215-weather',
      ({ scene }) => {
        if (dead) {
          releaseYard(scene);
          return;
        }
        yard = scene;
        if (key === 'A') fitStationGate(scene, !!t.station?.some((b) => b.stationPart === '外开门扇'));
        scene.position.set(stationX, sampleTerrainHeight(t, stationX, stationY) - 0.025, -stationY);
        scene.traverse((o) => {
          if (!(o instanceof T.Mesh)) return;
          o.castShadow = o.receiveShadow = true;
          for (const m of [o.material].flat()) {
            if (m.map) m.map.anisotropy = 8;
            if (m.normalMap) m.normalMap.anisotropy = 4;
          }
        });
        finish.attach(scene);
        root.add(scene);
      },
      undefined,
      failed
    );
  }

  const parts: T.InstancedMesh[] = [];
  const geom: T.BufferGeometry[] = [];
  const mats: T.Material[] = [];
  const depthMats: T.Material[] = [];
  const pools = new Map<string, T.InstancedMesh[]>();

  function add(
    id: string,
    g: T.BufferGeometry,
    m: T.Material,
    capacity: number,
    customDepth?: T.Material
  ) {
    const inst = new T.InstancedMesh(g, m, capacity);
    inst.count = 0;
    inst.frustumCulled = false;
    inst.receiveShadow = true;
    inst.castShadow = id.length > 1;
    if (customDepth) inst.customDepthMaterial = customDepth;
    root.add(inst);
    parts.push(inst);
    pools.set(id, [...(pools.get(id) || []), inst]);
    geom.push(g);
    mats.push(m);
    return inst;
  }

  const ids = ['fir', 'pine', 'rock', 'shrub', 'log', 'grass', 'fern'];
  const last = new T.Matrix4();
  let dirty = true;
  let ready = false;
  let atlasReady = false;

  const atlas = new T.TextureLoader().load(
    base + 'atlas.png',
    () => {
      atlasReady = true;
      dirty = true;
    },
    undefined,
    failed
  );
  atlas.colorSpace = T.SRGBColorSpace;

  const tiles = new T.InstancedBufferAttribute(new Float32Array((t.obstacles.length + 9000) * 2), 2);
  const plane = new T.PlaneGeometry(1, 1);
  plane.setAttribute('tile', tiles);
  const distant = new T.MeshBasicMaterial({ map: atlas, alphaTest: 0.21, side: T.DoubleSide });
  distant.onBeforeCompile = (shader) => {
    shader.vertexShader =
      'attribute vec2 tile;\n' +
      shader.vertexShader.replace(
        '#include <uv_vertex>',
        '#include <uv_vertex>\n vMapUv=(tile+mix(vec2(.016),vec2(.984),uv))/vec2(8.,21.);'
      );
  };
  const cards = add('atlas', plane, distant, tiles.count);
  cards.castShadow = false;

  // 4 new botanical shrub species with alpha-cutout shadows + wind sway + backlit translucency
  const shrubAssets = createShrubSpeciesAssets(key, failed);
  const shrubPools = new Map<number, T.InstancedMesh>();
  for (const entry of shrubAssets.entries) {
    patchFoliageMaterial(entry.material, foliageUniforms, `shrub-${entry.species}`, 0.024, 0.72);
    const depthMat = new T.MeshDepthMaterial({
      depthPacking: T.RGBADepthPacking,
      map: entry.texture,
      alphaTest: 0.38,
      side: T.DoubleSide,
    });
    depthMats.push(depthMat);
    const inst = new T.InstancedMesh(entry.geometry, entry.material, 2400);
    inst.count = 0;
    inst.frustumCulled = false;
    inst.castShadow = true;
    inst.receiveShadow = true;
    inst.customDepthMaterial = depthMat;
    root.add(inst);
    parts.push(inst);
    shrubPools.set(entry.species, inst);
  }

  library ??= new GLTFLoader().loadAsync(base + 'models.glb').then((g) => g.scene);
  Promise.all([
    library,
    fetch(base + 'lod.json').then((r) => r.json() as Promise<Record<string, number[][]>>),
  ])
    .then(([group, lod]) => {
      if (dead) return;
      for (const id of ids.slice(0, 5)) {
        const src = group.getObjectByName(id)!;
        const box = new T.Box3().setFromObject(src);
        const size = box.getSize(new T.Vector3());
        const mid = box.getCenter(new T.Vector3());
        const isTree = id === 'fir' || id === 'pine';
        const isFoliage = isTree || id === 'shrub';
        const nearCap = isTree ? 2048 : 512;
        const midCap = isTree ? 6144 : 2048;
        let index = 0;
        src.traverse((obj) => {
          if (!(obj instanceof T.Mesh)) return;
          const g = obj.geometry.clone().applyMatrix4(obj.matrixWorld);
          g.translate(-mid.x, -box.min.y, -mid.z);
          g.scale(1 / size.x, 1 / size.y, 1 / size.z);
          const m = obj.material.clone() as T.MeshStandardMaterial;
          m.transparent = false;
          m.alphaTest = 0.38;
          m.depthWrite = true;
          m.side = T.DoubleSide;
          if (id === 'rock') {
            m.color.set(key === 'A' ? 0xbbcc96 : key === 'B' ? 0xffca90 : 0x899a99);
            m.roughness = key === 'C' ? 0.47 : 0.91;
          }

          let customDepth: T.MeshDepthMaterial | undefined;
          const matName = (m.name || '').toLowerCase();
          const isLeafSubmesh =
            isFoliage && (id === 'shrub' || matName.includes('twig') || matName.includes('leaf') || index === 1);
          if (isFoliage && m.map) {
            customDepth = new T.MeshDepthMaterial({
              depthPacking: T.RGBADepthPacking,
              map: m.map,
              alphaTest: 0.35,
              side: T.DoubleSide,
            });
            depthMats.push(customDepth);
          }
          if (isLeafSubmesh) {
            patchFoliageMaterial(m, foliageUniforms, `${id}-${index}`, isTree ? 0.032 : 0.022, isTree ? 0.85 : 0.72);
          }

          const mediumMat = m.clone();
          if (isLeafSubmesh) {
            patchFoliageMaterial(mediumMat, foliageUniforms, `${id}-mid-${index}`, isTree ? 0.028 : 0.018, isTree ? 0.82 : 0.68);
          }

          add(id, g, m, nearCap, customDepth);
          const medium = g.clone();
          medium.setIndex(lod[id][index++]);
          add(id + '-medium', medium, mediumMat, midCap, customDepth);
        });
      }
      ready = true;
      dirty = true;
    })
    .catch(() => {
      library = undefined;
      if (!dead) failed();
    });

  // 20x20 spatial grid (50 m cells) for O(1) cell frustum culling across 30,000+ obstacles
  const GRID_N = 20;
  const CELL_M = 1000 / GRID_N;
  interface GridCell {
    indices: number[];
    sphere: T.Sphere;
  }
  const cellBoxes = Array.from({ length: GRID_N * GRID_N }, () => new T.Box3());
  const cellLists: number[][] = Array.from({ length: GRID_N * GRID_N }, () => []);
  const tmpPt = new T.Vector3();
  t.obstacles.forEach((o, i) => {
    if (o.kind === 'rigid_entity') return;
    const cx = Math.max(0, Math.min(GRID_N - 1, Math.floor((o.x + 500) / CELL_M)));
    const cy = Math.max(0, Math.min(GRID_N - 1, Math.floor((o.y + 500) / CELL_M)));
    const ci = cy * GRID_N + cx;
    cellLists[ci].push(i);
    const h = o.heightM ?? (o.kind === 'trees' ? 10 : 2);
    tmpPt.set(o.x, o.z, -o.y);
    cellBoxes[ci].expandByPoint(tmpPt);
    tmpPt.set(o.x, o.z + h, -o.y);
    cellBoxes[ci].expandByPoint(tmpPt);
  });
  const cells: GridCell[] = [];
  for (let ci = 0; ci < GRID_N * GRID_N; ci++) {
    if (cellLists[ci].length === 0) continue;
    const sphere = new T.Sphere();
    cellBoxes[ci].getBoundingSphere(sphere);
    sphere.radius += 8;
    cells.push({ indices: cellLists[ci], sphere });
  }

  const dummy = new T.Object3D();
  const cam = new T.Vector3();
  const center = new T.Vector3();
  const clip = new T.Matrix4();
  const frustum = new T.Frustum();
  const sphere = new T.Sphere();
  const layer = new Uint8Array(t.obstacles.length);

  function billboard(
    type: number,
    x: number,
    y: number,
    z: number,
    yaw: number,
    span: number,
    aspect = 1
  ) {
    if (!atlasReady || cards.count >= tiles.count) return;
    const dx = cam.x - x;
    const dz = cam.z - z;
    const dy = cam.y - y;
    const az = Math.atan2(dx, dz);
    const el = Math.atan2(dy, Math.hypot(dx, dz));
    const col = ((Math.round(((az - yaw) * 4) / Math.PI) % 8) + 8) % 8;
    const row = Math.min(2, Math.max(0, Math.round((el * 180) / Math.PI / 42)));
    tiles.setXY(cards.count, col, 20 - type * 3 - row);
    dummy.position.set(x, y, z);
    dummy.rotation.set(-el, az, 0, 'YXZ');
    dummy.scale.set(span, span * aspect, 1);
    dummy.updateMatrix();
    cards.setMatrixAt(cards.count++, dummy.matrix);
  }

  const coverSeed = (x: number, y: number) => {
    let h = Math.imul(x, 374761393) + Math.imul(y, 668265263);
    h = Math.imul(h ^ (h >>> 13), 1274126177);
    return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
  };

  function cover() {
    if (!atlasReady) return;
    const cx = Math.floor(cam.x * 2);
    const cy = Math.floor(-cam.z * 2);
    for (let ix = cx - 43; ix <= cx + 43; ix++) {
      for (let iy = cy - 43; iy <= cy + 43; iy++) {
        const a = coverSeed(ix, iy);
        const b = coverSeed(iy, ix + 913);
        const x = (ix + a) * 0.5;
        const y = (iy + b) * 0.5;
        if (
          !isHighlands1km &&
          (yardDistance(x, y) < 0.6 ||
            (key === 'A' && Math.abs(x - stationX) < 4 && y < stationY - 31 && y > stationY - 39))
        ) {
          continue;
        }
        if (Math.max(Math.abs(x), Math.abs(y)) > 499.9) continue;
        const patch = Math.sin(x * 0.8 + y * 0.42) + Math.cos(y * 1.26 - x * 0.73);
        if (patch + 2 * a < (key === 'B' ? 1.5 : key === 'C' ? 0.3 : 0.7)) continue;
        const z = sampleTerrainHeight(t, x, y);
        if (t.hasWater && sampleWaterInfo(x, y, z).depth > -0.05) continue;
        const dist = cam.distanceTo(center.set(x, z, -y));
        if (dist > 21 || !frustum.containsPoint(center)) continue;
        const fern = b > 0.88 && key !== 'B';
        const scale = (0.62 + 0.8 * a) * Math.min(1, (21 - dist) / 4);
        billboard(
          fern ? 6 : 5,
          x,
          z + (fern ? 0.21 : 0.098) * scale,
          -y,
          a * 6.28,
          (fern ? 1.45 : 0.65) * scale
        );
      }
    }
  }

  const stats = { near: 0, mid: 0, far: 0, cover: 0 };

  return {
    stats,
    setFinish: finish.set,
    setLighting(timeSec: number, sunDir: T.Vector3, sunColor: T.Color) {
      foliageUniforms.uTime.value = timeSec;
      foliageUniforms.uSunDir.value.copy(sunDir).normalize();
      foliageUniforms.uSunColor.value.copy(sunColor);
    },
    update(camera: T.PerspectiveCamera) {
      camera.updateMatrixWorld();
      clip.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
      if (!dirty && last.equals(clip)) return;
      dirty = false;
      last.copy(clip);
      frustum.setFromProjectionMatrix(clip);
      cam.copy(camera.position);

      for (const o of parts) o.count = 0;
      stats.near = stats.mid = 0;

      for (let ci = 0; ci < cells.length; ci++) {
        const cell = cells[ci];
        if (
          cam.distanceTo(cell.sphere.center) > cell.sphere.radius + 45 &&
          !frustum.intersectsSphere(cell.sphere)
        ) {
          continue;
        }
        const indices = cell.indices;
        for (let k = 0; k < indices.length; k++) {
          const i = indices[k];
          const o = t.obstacles[i];
          const { x, y, z, yaw, scale: s, kind } = o;

          if (kind === 'bushes' && o.shrubSpecies && o.shrubSpecies >= 1 && o.shrubSpecies <= 4) {
            const spPool = shrubPools.get(o.shrubSpecies);
            if (!spPool || spPool.count >= spPool.instanceMatrix.count) continue;
            const h = o.heightM ?? 1.1;
            const w = o.widthM ?? 1.1;
            sphere.center.set(x, z + h * 0.5, -y);
            sphere.radius = Math.max(w, h) * 0.6;
            const dist = cam.distanceTo(sphere.center);
            if (dist > 95) continue;
            if (dist > 16 && !frustum.intersectsSphere(sphere)) continue;
            const fade = dist > 78 ? Math.max(0.01, (95 - dist) / 17) : 1;
            dummy.position.set(x, z - 0.06, -y);
            dummy.rotation.set(0, yaw, 0);
            dummy.scale.set(w * fade, h * fade, w * fade);
            dummy.updateMatrix();
            spPool.setMatrixAt(spPool.count++, dummy.matrix);
            stats.near++;
            continue;
          }

          const tree = kind === 'trees';
          const rock = kind === 'rocks';
          const log = kind === 'logs';
          const type = tree
            ? o.treeSpecies ?? Number((i * 73) % 100 < (key === 'A' ? 12 : key === 'B' ? 90 : 48))
            : rock
              ? 2
              : log
                ? 4
                : 3;

          const h = tree
            ? o.heightM ?? (7 + (i % 4)) * s
            : rock
              ? 1.4 * s
              : log
                ? 0.55 * s
                : o.heightM ?? 1.0 * s;
          const w = tree
            ? o.widthM ?? h * (type === 0 ? 0.4 : 0.46)
            : rock
              ? 1.7 * s
              : log
                ? 4 * s
                : o.widthM ?? 1.3 * s;
          const d = tree ? w : rock ? 1.3 * s : log ? 0.55 * s : w;

          const bottom = z - (tree ? 0.14 : rock ? 0.22 * s : log ? 0.08 * s : 0.08);
          const span = Math.hypot(w, h, d) / 0.94;
          sphere.center.set(x, bottom + h / 2, -y);
          sphere.radius = span * 0.52;
          const dist = cam.distanceTo(sphere.center);
          if (dist > 36 && !frustum.intersectsSphere(sphere)) continue;

          // Tall 2-15m trees keep full high-poly GLB detail much farther
          const sizeBoost = tree ? Math.max(0.9, h / 8.5) : 1;
          const near = (tree ? 58 * sizeBoost : 26) * (layer[i] === 1 ? 1.12 : 1);
          const far = (tree ? 190 * sizeBoost : log ? 105 : 80) * (layer[i] === 2 ? 1.1 : 1);
          const level = dist < near ? 1 : dist < far ? 2 : 3;
          layer[i] = level;

          const pool = pools.get(ids[type] + (level === 1 ? '' : '-medium'));
          if (ready && pool && pool[0].count < pool[0].instanceMatrix.count && (level < 3 || !atlasReady)) {
            if (level === 1) stats.near++;
            else stats.mid++;
            dummy.position.set(x, bottom, -y);
            dummy.rotation.set(0, yaw, 0);
            dummy.scale.set(w, h, d);
            dummy.updateMatrix();
            for (const p of pool) p.setMatrixAt(p.count++, dummy.matrix);
          } else {
            const aspect = tree ? Math.min(1.55, Math.max(0.55, (h / Math.max(1, w)) * 0.48)) : 1;
            billboard(type, x, bottom + h / 2, -y, yaw, span, aspect);
          }
        }
      }

      stats.far = cards.count;
      cover();
      stats.cover = cards.count - stats.far;
      tiles.needsUpdate = true;
      for (const o of parts) o.instanceMatrix.needsUpdate = true;
    },
    dispose() {
      dead = true;
      finish.dispose();
      shrubAssets.dispose();
      if (yard) releaseYard(yard);
      for (const r of [...parts, ...mats, ...depthMats, ...geom, ...textures, atlas]) r.dispose();
    },
  };
}
