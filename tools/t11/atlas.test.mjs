import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readAtlas, unpackPart, verifyCounts, layers } from '../../src/sim/t11.ts';

const bytes = x => new TextEncoder().encode(JSON.stringify(x)).buffer;
const hash = 'a'.repeat(64);
function fixture() {
  const maps = Object.fromEntries(layers.map(k => [k, { hash, size: [2, 2] }]));
  const parts = { demo: [{ count: 1, map: 'apron', file: 'demo.bin', hash }] };
  return { maps, parts };
}
function packet(face = 0, firstU = 0) {
  const buf = new ArrayBuffer(32);
  new Uint32Array(buf, 0, 2).set([1, face]);
  new Float32Array(buf, 8).set([firstU, 0, 1, 0, 0, 1]);
  return buf;
}
const indices = Uint32Array.of(0, 1, 2, 2, 1, 3);
const vertices = Float32Array.of(0,0,0, 1,0,0, 0,1,0, 1,1,0);
const colors = Uint8Array.from({length:16}, (_, i) => i);
function split(buf, keep = Uint8Array.of(1,1), ix = indices) {
  return unpackPart(buf, 1, keep, ix, vertices, colors);
}
test('manifest with three layers', () => assert.deepEqual(readAtlas(bytes(fixture())), fixture()));
test('missing maps and malformed parts are rejected', () => {
  const f = fixture();
  delete f.maps.horizontal;
  assert.throws(() => readAtlas(bytes(f)));
  for (const bad of [{file:'../out.bin'}, {hash:'bad'}, {count:-1}, {map:'unknown'}]) {
    const a = fixture();
    Object.assign(a.parts.demo[0], bad);
    assert.throws(() => readAtlas(bytes(a)));
  }
});
test('one triangle moves to a layer without losing winding, UV or RGBA', () => {
  const keep = Uint8Array.of(1,1);
  const {pos,colors:rgba,uv} = split(packet(1), keep);
  assert.deepEqual([...pos],[0,1,0, 1,0,0, 1,1,0]);
  assert.deepEqual([...rgba],[8,9,10,11, 4,5,6,7, 12,13,14,15]);
  assert.deepEqual([...uv], [0,0,1,0,0,1]);
  assert.deepEqual([...keep],[1,0]);
  assert.deepEqual([...indices],[0,1,2,2,1,3]);
  assert.throws(() => split(packet(1),keep));
});
test('reject truncation, invalid face, vertex and UV', () => {
  assert.throws(() => split(packet().slice(0,20)));
  assert.throws(() => split(packet(2)));
  assert.throws(() => split(packet(),undefined,Uint32Array.of(0,1,5)));
  for (const u of [-1,1.1,NaN,Infinity]) assert.throws(() => split(packet(0,u)));
});
test('T11 requires full geometry and exact texture coverage', () => {
  const counts = [279,27612918,5144,3];
  verifyCounts(...counts);
  for (const i of counts.keys()) {
    const changed = [...counts];
    changed[i] -= 1;
    assert.throws(() => verifyCounts(...changed));
  }
});
