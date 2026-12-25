/** Static per-corner UV overlays. Every source triangle belongs to exactly one draw. */
export type Layer = 'apron' | 'horizontal' | 'facade';
type Part = { file: string; hash: string; count: number; map: Layer };
type Atlas = {
  maps: Record<Layer, { hash: string; size: [number, number] }>;
  parts: Record<string, Part[]>;
};
export const layers: Layer[] = ['apron', 'facade', 'horizontal'];
export const isDigest = (value: unknown): value is string =>
  typeof value === 'string' && /^[0-9a-f]{64}$/.test(value);

export function readAtlas(bytes: ArrayBuffer): Atlas {
  const atlas: Atlas = JSON.parse(new TextDecoder().decode(bytes));
  if (Object.keys(atlas.maps).length !== layers.length) throw Error('T11 贴图数量错误');
  for (const name of layers) {
    const m = atlas.maps[name];
    if (!m || !isDigest(m.hash) || m.size.length !== 2 ||
        !m.size.every(n => Number.isSafeInteger(n) && n > 0 && n <= 4096))
      throw Error('T11 贴图清单错误');
  }
  for (const entries of Object.values(atlas.parts)) {
    for (const e of entries) {
      if (!isDigest(e.hash) || !Number.isSafeInteger(e.count) || e.count <= 0 ||
          !layers.includes(e.map) || !/^[a-zA-Z0-9_-]+\.bin$/.test(e.file))
        throw Error('T11 UV 清单错误');
    }
  }
  return atlas;
}

// Little-endian u32 count, u32[count] triangle IDs, f32[count,3,2] UV.
export function unpackPart(pack: ArrayBuffer, count: number, keep: Uint8Array,
                           ix: Uint32Array, src: Float32Array, rgba: Uint8Array) {
  if (pack.byteLength !== 4 + count * 28 || new DataView(pack).getUint32(0, true) !== count)
    throw Error('T11 UV 长度错误');
  const list = new Uint32Array(pack, 4, count);
  const uv = new Float32Array(pack, 4 + count * 4);
  if (!uv.every(v => Number.isFinite(v) && v >= 0 && v <= 1)) throw Error('T11 UV 越界');
  const pos = new Float32Array(count * 9);
  const colors = new Uint8Array(count * 12);
  for (let i = 0; i < count; ++i) {
    const f = list[i];
    if (!keep[f]) throw Error('T11 面重复或越界');
    keep[f] = 0;
    for (let j = 0; j < 3; ++j) {
      const a = ix[3 * f + j], k = 3 * i + j;
      if (a === undefined || 3 * a + 2 >= src.length || 4 * a + 3 >= rgba.length)
        throw Error('T11 顶点越界');
      pos.set(src.subarray(3 * a, 3 * a + 3), 3 * k);
      colors.set(rgba.subarray(4 * a, 4 * a + 4), 4 * k);
    }
  }
  return { pos, colors, uv };
}

export function verifyCounts(chunks: number, total: number, uv: number, maps: number) {
  if (chunks !== 279 || total !== 27612918 || uv !== 5144 || maps !== layers.length)
    throw Error('T11 细模或贴图计数错误');
}
