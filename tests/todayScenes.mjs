// Run from project root with node tests/todayScenes.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: [
      "export * from './src/sim/terrainLoader';",
      "export * from './src/sim/rsiEngine';",
      "export * from './src/sim/profiles';",
      "export * from './src/sim/today';",
      "export * from './src/a2ui/simulationAgent';",
    ].join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const {
  loadSceneTerrain, SCENE_PROFILES, runChoices, prepareRun, WildSimA2uiAgent,
} = await import(
  'data:text/javascript;base64,' +
    Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

globalThis.self = globalThis;
globalThis.createImageBitmap = async () => ({ width: 1, height: 1 });
const fetchBlob = globalThis.fetch;
globalThis.fetch = async (url) =>
  url.startsWith('blob:') ? fetchBlob(url) : new Response(readFileSync('public' + url));

let total=0;
for(const id of Object.keys(SCENE_PROFILES)){
  const t=await loadSceneTerrain(id);
  const initial=[t.tasks.splits.dev.length,t.obstacles.length];
  const runs=await runChoices(t);
  assert.ok(runs.length,id);
  assert.equal(new Set(runs.map(r=>r.id)).size,runs.length,id);
  if(id==='highlands_1km')assert.equal(runs.filter(r=>r.extra).length,12);
  if(id==='hercules_outdoor')assert.equal(runs.filter(r=>r.extra).length,17);
  if(id==='ashara_drive')assert.equal(runs.filter(r=>r.roadRock).length,12);
  if(t.seasonalTraffic)assert.equal(runs.length,7);
  for(const [i,run] of runs.entries()){
    const {terrain,preset}=prepareRun(t,run);
    assert.ok(Object.values(terrain.tasks.splits).flat().some(r=>r.route_id===preset.routeId));
    if(run.roadRock)assert.equal(terrain.obstacles.at(-1).sourceId,'today_drive_mid');
    total++;
    if(i!==0 && !run.extra && !run.seed && i!==runs.length-1 && !run.roadRock)continue;
    const agent=new WildSimA2uiAgent(terrain,preset);
    try{
      const e=agent.engine, snap=e.getSnapshot();
      assert.equal(snap.activeRoute.route_id,preset.routeId);
      assert.deepEqual(snap.poseSlam.slice(0,2),run.route.start_xyz.slice(0,2));
      assert.equal(snap.liveStream.hardwareOutputEnabled,false);
      if(terrain.seasonalTraffic)assert.deepEqual(snap.dynamicObstacles,terrain.seasonalTraffic);
      e.start();
      e.step(.1/e.getConfig().speedMultiplier);
      if(run.blocked)assert.equal(snap.status,'stopped_blocked');
      if(run.id.startsWith('ridge_') && !run.id.endsWith('_sim') && id==='highlands_1km'){
        for(let j=0;j<3800 && snap.status==='running';j++)e.step(.1/1.5);
        console.log('Highlands',run.id,snap.outcome,snap.pathLengthM,snap.ateM,snap.contactEventCount);
        assert.equal(snap.perception.gnss.accepted,0);
        if (['ridge_1','ridge_3'].includes(run.id)) assert.equal(snap.outcome,'arrived_clean');
      }
    } finally{agent.dispose()}
  }
  assert.deepEqual([t.tasks.splits.dev.length,t.obstacles.length],initial);
  console.log(id,runs.length);
}
console.log('Verified scenario catalog',total);
