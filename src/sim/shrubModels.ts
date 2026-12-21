import * as T from 'three';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';

export const SHRUB_SPECIES_COUNT = 5;

export interface ShrubSpeciesSpec {
  id: number;
  key: 'leafy' | 'juniper' | 'rhodo' | 'heather' | 'riparian';
  label: string;
  textureUrl?: string;
}

export const SHRUB_SPECIES: ShrubSpeciesSpec[] = [
  { id: 0, key: 'leafy', label: '林下阔叶灌木' },
  { id: 1, key: 'juniper', label: '高山匍匐刺柏', textureUrl: '/assets/highlands/shrub_juniper.png' },
  { id: 2, key: 'rhodo', label: '高原杜鹃浆果丛', textureUrl: '/assets/highlands/shrub_rhodo.png' },
  { id: 3, key: 'heather', label: '石楠蕨丛灌木', textureUrl: '/assets/highlands/shrub_heather.png' },
  { id: 4, key: 'riparian', label: '河岸柳丛芦苇', textureUrl: '/assets/highlands/shrub_riparian.png' },
];

function hash1(n: number): number {
  const s = Math.sin(n * 127.1 + 311.7) * 43758.5453123;
  return s - Math.floor(s);
}

/**
 * Create a gently arched rectangular foliage card with bottom edge at y = 0,
 * vertex-colored with ambient occlusion at the base and subtle sunlit tips.
 */
function createArchedCard(
  width: number,
  height: number,
  arch: number,
  tintBottom: [number, number, number],
  tintTop: [number, number, number]
): T.BufferGeometry {
  const geo = new T.PlaneGeometry(width, height, 2, 3);
  const pos = geo.attributes.position;
  const colors = new Float32Array(pos.count * 3);
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const yRaw = pos.getY(i) + height * 0.5; // shift to [0, height]
    const v = Math.max(0, Math.min(1, yRaw / Math.max(1e-4, height)));
    const zCurve = arch * v * v - Math.abs(x / Math.max(1e-4, width * 0.5)) * arch * 0.22;
    pos.setXYZ(i, x, yRaw, zCurve);
    colors[i * 3] = tintBottom[0] + (tintTop[0] - tintBottom[0]) * v;
    colors[i * 3 + 1] = tintBottom[1] + (tintTop[1] - tintBottom[1]) * v;
    colors[i * 3 + 2] = tintBottom[2] + (tintTop[2] - tintBottom[2]) * v;
  }
  geo.setAttribute('color', new T.BufferAttribute(colors, 3));
  geo.computeVertexNormals();
  return geo.index ? geo.toNonIndexed() : geo;
}

function normalizeToUnitBox(geo: T.BufferGeometry): T.BufferGeometry {
  geo.computeBoundingBox();
  const bb = geo.boundingBox!;
  const size = bb.getSize(new T.Vector3());
  const center = bb.getCenter(new T.Vector3());
  geo.translate(-center.x, -bb.min.y, -center.z);
  geo.scale(
    1 / Math.max(1e-4, size.x),
    1 / Math.max(1e-4, size.y),
    1 / Math.max(1e-4, size.z)
  );
  geo.computeBoundingSphere();
  return geo;
}

/** Species 1: Alpine Creeping Juniper — wide, low-spreading layered evergreen cushion. */
function buildJuniperGeometry(): T.BufferGeometry {
  const cards: T.BufferGeometry[] = [];
  const count = 14;
  for (let i = 0; i < count; i++) {
    const r = hash1(i * 11.3);
    const tier = i < 8 ? 0 : 1;
    const w = tier === 0 ? 0.85 + 0.30 * r : 0.65 + 0.22 * r;
    const h = tier === 0 ? 0.52 + 0.20 * r : 0.56 + 0.18 * r;
    const card = createArchedCard(w, h, 0.20 + 0.12 * r, [0.58, 0.64, 0.60], [1.0, 1.0, 0.98]);
    // Spreading low-pitch angle
    card.rotateX(tier === 0 ? 0.42 + 0.28 * r : 0.18 + 0.22 * r);
    const az = i * 2.39996 + (r - 0.5) * 0.25;
    card.rotateY(az);
    const rad = tier === 0 ? 0.14 + 0.12 * r : 0.05 + 0.08 * r;
    card.translate(Math.sin(az) * rad, tier === 0 ? 0 : 0.08, Math.cos(az) * rad);
    cards.push(card);
  }
  const merged = normalizeToUnitBox(mergeGeometries(cards, false));
  cards.forEach((c) => c.dispose());
  return merged;
}

/** Species 2: Highland Rhododendron — dense, full-volume multi-tier broadleaf shrub. */
function buildRhodoGeometry(): T.BufferGeometry {
  const cards: T.BufferGeometry[] = [];
  const count = 18;
  for (let i = 0; i < count; i++) {
    const r = hash1(i * 17.7 + 3.1);
    const tier = i < 10 ? 0 : 1;
    const w = tier === 0 ? 0.72 + 0.26 * r : 0.62 + 0.24 * r;
    const h = tier === 0 ? 0.78 + 0.25 * r : 0.74 + 0.22 * r;
    const card = createArchedCard(w, h, 0.16 + 0.10 * r, [0.55, 0.60, 0.54], [1.02, 1.02, 0.98]);
    card.rotateX(tier === 0 ? 0.28 + 0.22 * r : 0.06 + 0.20 * r);
    const az = i * 2.39996;
    card.rotateY(az);
    const rad = tier === 0 ? 0.16 + 0.10 * r : 0.04 + 0.09 * r;
    card.translate(Math.sin(az) * rad, tier === 0 ? 0.0 : 0.16, Math.cos(az) * rad);
    cards.push(card);
  }
  const merged = normalizeToUnitBox(mergeGeometries(cards, false));
  cards.forEach((c) => c.dispose());
  return merged;
}

/** Species 3: Highland Heather & Bracken — feathery golden-angle radiating tuft. */
function buildHeatherGeometry(): T.BufferGeometry {
  const cards: T.BufferGeometry[] = [];
  const count = 14;
  for (let i = 0; i < count; i++) {
    const r = hash1(i * 7.9 + 5.7);
    const w = 0.68 + 0.28 * r;
    const h = 0.76 + 0.30 * r;
    const card = createArchedCard(w, h, 0.22 + 0.14 * r, [0.60, 0.56, 0.48], [1.04, 0.98, 0.92]);
    card.rotateX(0.20 + 0.30 * r);
    const az = i * 2.39996 + r * 0.2;
    card.rotateY(az);
    const rad = 0.06 + 0.12 * r;
    card.translate(Math.sin(az) * rad, 0, Math.cos(az) * rad);
    cards.push(card);
  }
  const merged = normalizeToUnitBox(mergeGeometries(cards, false));
  cards.forEach((c) => c.dispose());
  return merged;
}

/** Species 4: Riparian Willow & River Reed — tall slender arching riverbank clump. */
function buildRiparianGeometry(): T.BufferGeometry {
  const cards: T.BufferGeometry[] = [];
  const count = 16;
  for (let i = 0; i < count; i++) {
    const r = hash1(i * 23.1 + 1.4);
    const w = 0.46 + 0.22 * r;
    const h = 0.95 + 0.45 * r;
    const card = createArchedCard(w, h, 0.26 + 0.16 * r, [0.58, 0.66, 0.52], [1.02, 1.0, 0.92]);
    card.rotateX(0.08 + 0.22 * r);
    const az = i * 2.39996;
    card.rotateY(az);
    const rad = 0.04 + 0.14 * r;
    card.translate(Math.sin(az) * rad, 0, Math.cos(az) * rad);
    cards.push(card);
  }
  const merged = normalizeToUnitBox(mergeGeometries(cards, false));
  cards.forEach((c) => c.dispose());
  return merged;
}

export interface ShrubSpeciesAssets {
  /** Indexed by species id (1..4). */
  entries: Array<{
    species: number;
    key: string;
    geometry: T.BufferGeometry;
    material: T.MeshStandardMaterial;
    texture: T.Texture;
  }>;
  dispose: () => void;
}

export function createShrubSpeciesAssets(
  biomeKey: string,
  failed?: () => void
): ShrubSpeciesAssets {
  const loader = new T.TextureLoader();
  const builders: Record<number, () => T.BufferGeometry> = {
    1: buildJuniperGeometry,
    2: buildRhodoGeometry,
    3: buildHeatherGeometry,
    4: buildRiparianGeometry,
  };

  // Subtle biome color grading to harmonize with Highlands A / B / C / default
  const tintHex =
    biomeKey === 'A'
      ? 0xe8f4e4
      : biomeKey === 'B'
        ? 0xf6e6d0
        : biomeKey === 'C'
          ? 0xd9e8e2
          : 0xecf2e8;

  const entries = SHRUB_SPECIES.slice(1).map((spec) => {
    const texture = loader.load(spec.textureUrl!, undefined, undefined, failed);
    texture.colorSpace = T.SRGBColorSpace;
    texture.anisotropy = 4;
    const geometry = builders[spec.id]();
    const material = new T.MeshStandardMaterial({
      map: texture,
      color: tintHex,
      alphaTest: 0.40,
      side: T.DoubleSide,
      roughness: 0.86,
      metalness: 0.02,
      vertexColors: true,
    });
    return { species: spec.id, key: spec.key, geometry, material, texture };
  });

  return {
    entries,
    dispose: () => {
      for (const e of entries) {
        e.geometry.dispose();
        e.material.dispose();
        e.texture.dispose();
      }
    },
  };
}
