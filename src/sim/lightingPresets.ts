import type { SceneId } from './types';

export type LightingPresetId = 'morning' | 'noon' | 'golden' | 'overcast' | 'dusk';

export interface LightingPreset {
  id: LightingPresetId;
  label: string;
  shortLabel: string;
  /** Normalized or raw direction vector pointing from target toward the sun. */
  sunDir: [number, number, number];
  sunColor: number;
  sunIntensity: number;
  /** Cool counter-fill directional light opposite the sun for strong warm/cool separation. */
  fillColor: number;
  fillIntensity: number;
  hemiSky: number;
  hemiGround: number;
  hemiIntensity: number;
  skyColor: number;
  fogColor: number;
  fogDensity: number;
  exposure: number;
  waterSkyColor: number;
}

export const LIGHTING_PRESET_ORDER: LightingPresetId[] = [
  'morning',
  'noon',
  'golden',
  'overcast',
  'dusk',
];

export const LIGHTING_PRESETS: Record<LightingPresetId, LightingPreset> = {
  morning: {
    id: 'morning',
    label: '清晨斜阳',
    shortLabel: '清晨',
    sunDir: [1.45, 0.58, 0.55],
    sunColor: 0xffe2b0,
    sunIntensity: 3.0,
    fillColor: 0x7aa8d8,
    fillIntensity: 0.42,
    hemiSky: 0xa4cbf0,
    hemiGround: 0x2b3828,
    hemiIntensity: 0.72,
    skyColor: 0xc6dbea,
    fogColor: 0xc8dce9,
    fogDensity: 0.00125,
    exposure: 1.04,
    waterSkyColor: 0xbdd8ee,
  },
  noon: {
    id: 'noon',
    label: '高原晴昼',
    shortLabel: '晴昼',
    sunDir: [0.75, 1.55, 0.62],
    sunColor: 0xfffaf0,
    sunIntensity: 2.85,
    fillColor: 0x8cc2f5,
    fillIntensity: 0.35,
    hemiSky: 0x9ed0ff,
    hemiGround: 0x4e4835,
    hemiIntensity: 0.88,
    skyColor: 0xb6d6f0,
    fogColor: 0xbddaf0,
    fogDensity: 0.00078,
    exposure: 1.06,
    waterSkyColor: 0xa8d4f4,
  },
  golden: {
    id: 'golden',
    label: '落日余晖',
    shortLabel: '落日',
    sunDir: [-1.62, 0.42, -0.78],
    sunColor: 0xffa654,
    sunIntensity: 3.35,
    fillColor: 0x627ab8,
    fillIntensity: 0.46,
    hemiSky: 0x8fa0c8,
    hemiGround: 0x4d311d,
    hemiIntensity: 0.66,
    skyColor: 0xdfa982,
    fogColor: 0xdca884,
    fogDensity: 0.0014,
    exposure: 1.08,
    waterSkyColor: 0xebb68a,
  },
  overcast: {
    id: 'overcast',
    label: '雨后阴云',
    shortLabel: '雨雾',
    sunDir: [0.62, 1.35, -0.82],
    sunColor: 0xd6e5ec,
    sunIntensity: 1.45,
    fillColor: 0x9bb2bc,
    fillIntensity: 0.55,
    hemiSky: 0xb4cad2,
    hemiGround: 0x2a3b35,
    hemiIntensity: 1.28,
    skyColor: 0x9cb1bb,
    fogColor: 0x9cb1bb,
    fogDensity: 0.00205,
    exposure: 0.98,
    waterSkyColor: 0xa6bcc6,
  },
  dusk: {
    id: 'dusk',
    label: '暮色蓝调',
    shortLabel: '暮色',
    sunDir: [-1.65, 0.28, 0.92],
    sunColor: 0x84aeff,
    sunIntensity: 1.45,
    fillColor: 0x3b588c,
    fillIntensity: 0.38,
    hemiSky: 0x3d598a,
    hemiGround: 0x131c28,
    hemiIntensity: 0.62,
    skyColor: 0x24344d,
    fogColor: 0x24344d,
    fogDensity: 0.00165,
    exposure: 0.94,
    waterSkyColor: 0x3b5982,
  },
};

export function getDefaultLightingForScene(sceneId: SceneId): LightingPresetId {
  switch (sceneId) {
    case 'wild_A':
      return 'morning';
    case 'wild_B':
      return 'golden';
    case 'wild_C':
      return 'overcast';
    case 'highlands_1km':
      return 'noon';
    default:
      return 'noon';
  }
}
