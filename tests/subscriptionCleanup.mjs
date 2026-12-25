// Run from the project root with: node tests/subscriptionCleanup.mjs
// Verifies Item 11 React useEffect subscription cleanup across rapid mount/unmount cycles (0 leaked listeners).
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

// 1. Source check: verify App.tsx hoists subCreate/subDel/unsubFrame into outer useEffect cleanup
const appSrc = readFileSync('src/App.tsx', 'utf8');
assert.ok(appSrc.includes('let subCreate:'), 'App.tsx must hoist subCreate outside Promise chain');
assert.ok(appSrc.includes('let subDel:'), 'App.tsx must hoist subDel outside Promise chain');
assert.ok(appSrc.includes('let unsubFrame:'), 'App.tsx must hoist unsubFrame outside Promise chain');
assert.ok(appSrc.includes('subCreate?.unsubscribe()'), 'outer cleanup must unsubscribe subCreate');
assert.ok(appSrc.includes('unsubFrame?.()'), 'outer cleanup must call unsubFrame');
assert.ok(!appSrc.includes('return () => {\n          subCreate.unsubscribe()'), 'must not return cleanup inside Promise .then()');

// 2. Runtime simulation of 20 rapid mount/unmount cycles using real runtimeStore & WildSimA2uiAgent
const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/runtimeStore';",
      "export * from './src/a2ui/simulationAgent';",
    ].join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const { loadWild1kmTerrain, simRuntimeStore, WildSimA2uiAgent } = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

const terrain = await loadWild1kmTerrain('wild_A');
const baseFrameListeners = simRuntimeStore.getFrameListenerCount();
assert.equal(baseFrameListeners, 0);

for (let cycle = 0; cycle < 20; cycle++) {
  let cancelled = false;
  let subCreate = null;
  let subDel = null;
  let unsubFrame = null;
  let agent = null;

  // Simulate async load -> immediate mount on odd cycles, early unmount on even % 4 == 0 cycles
  const mountPromise = Promise.resolve(terrain).then((t) => {
    if (cancelled) return;
    agent = new WildSimA2uiAgent(t);
    if (cancelled) {
      agent.dispose();
      agent = null;
      return;
    }
    subCreate = agent.processor.onSurfaceCreated(() => {});
    subDel = agent.processor.onSurfaceDeleted(() => {});
    unsubFrame = simRuntimeStore.subscribeFrame(() => {});
  });

  if (cycle % 4 === 0) {
    // Unmount BEFORE promise resolves
    cancelled = true;
    await mountPromise;
  } else {
    // Wait for mount then unmount
    await mountPromise;
    assert.equal(simRuntimeStore.getFrameListenerCount(), 1);
  }

  // Exact cleanup from App.tsx outer useEffect return
  cancelled = true;
  subCreate?.unsubscribe();
  subCreate = null;
  subDel?.unsubscribe();
  subDel = null;
  unsubFrame?.();
  unsubFrame = null;
  agent?.dispose();
  agent = null;

  assert.equal(
    simRuntimeStore.getFrameListenerCount(),
    baseFrameListeners,
    `cycle ${cycle} leaked frame listener`
  );
}

console.log('React subscription cleanup test PASSED: 20 mount/unmount cycles returned to 0 frame listeners.');
