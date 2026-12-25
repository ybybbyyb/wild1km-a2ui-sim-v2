import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {buildSync} from 'esbuild';
import * as T from 'three';
import {createRequire} from 'node:module';
const code=buildSync({stdin:{resolveDir:process.cwd(),contents:[
  "export * from './src/sim/terrainLoader'",
  "export * from './src/sim/highlandsConifers'",
  "export * from './src/sim/collision'",
].join('\n')},bundle:true,external:['three'],platform:'node',format:'cjs',write:false}).outputFiles[0].text;
const m={};
new Function('module','require',code)(m,createRequire(import.meta.url));
const {loadSceneTerrain,addHighlandsConifers,obstacleContainsPoint3D,sweptCollision,sampleTerrainHeight,getRobotCollisionRadius}=m.exports;
globalThis.fetch=async url=>new Response(readFileSync('public'+url));
const t=await loadSceneTerrain('highlands_1km');
const a=new Float32Array(new Uint8Array(readFileSync('public/assets/highlands/scatter.bin')).buffer);
const trees=t.obstacles.filter(o=>o.kind==='trees');
const rows=new Map(trees.map(o=>[o.forestId,o]));
const radius=getRobotCollisionRadius('go2',t);
assert.equal(radius,.5);
assert.equal(rows.size,2449);
assert.equal(trees.length,2449);
assert.equal(t.obstacles.filter(o=>o.collidable).length,4310);
let verified=0;
for(let i=0;i<a.length;i+=5) {
  const [x,y,prototype,scale,yaw]=a.subarray(i,i+5);
  if(prototype<3||prototype>5)continue;
  const o=rows.get(i/5+1);
  assert.ok(o.collidable);
  assert.deepEqual([o.x,o.y,o.treePrototype,o.scale,o.yaw],[x,y,prototype,scale,yaw]);
  assert.equal(o.sourceId,'highlands/scatter.bin#'+i/5);
  assert.ok(Math.abs(o.z-sampleTerrainHeight(t,x,y))<1e-6);
  assert.ok(obstacleContainsPoint3D(o,x,y,o.z+.4));
  const hit=sweptCollision(t,[],x-1.4,y,x+1.4,y,radius,{staticObstacles:[o]});
  assert.ok(hit && hit.kind==='trees');
  assert.ok(Math.abs(hit.fraction-(1.4-radius-o.radius)/2.8)<1e-6);
  verified++;
}
assert.equal(verified,2449);
const g=new T.Group(),layer=addHighlandsConifers(g,t.obstacles,{value:0});
const base=g.children.filter(o=>o.count>0);
const ids=new Set(),mx=new T.Matrix4(),dummy=new T.Object3D();
function check(o,permanent) {
  const id=o.geometry.getAttribute('treeId');
  for(let k=0;k<o.count;k++){
    const tree=rows.get(id.getX(k));
    o.getMatrixAt(k,mx);
    dummy.position.set(tree.x,tree.z,-tree.y);
    dummy.rotation.y=tree.yaw;
    dummy.scale.setScalar(tree.scale);
    dummy.updateMatrix();
    assert.ok(dummy.matrix.elements.every((x,j)=>Math.abs(mx.elements[j]-x)<.00001));
    if(permanent)ids.add(tree.forestId);
  }
}
base.forEach(o=>check(o,true));
assert.equal(ids.size,2449);
const cam=new T.PerspectiveCamera(48,1.25,.1,2400);
for(const z of [34,35,36,85,86,87,88,89,300,86,35]){
  cam.position.set(0,4,z);cam.lookAt(0,2,0);layer.update(cam);
  assert.equal(base.reduce((n,m)=>n+m.count,0),2449);
  for(const o of g.children) if(!base.includes(o))check(o,false);
}
console.log({verified,permanentInstances:ids.size,go2Radius:radius,lodViews:11});
