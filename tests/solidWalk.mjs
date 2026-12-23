import assert from 'node:assert/strict'
import fs from 'node:fs'
import {MeshoptDecoder} from 'three/examples/jsm/libs/meshopt_decoder.module.js'
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js'
const base='public/assets/indoor-scans/indoor_kosmo1124/'
const bin=fs.readFileSync(base+'solid.glb')
const g=await new GLTFLoader().setMeshoptDecoder(MeshoptDecoder).parseAsync(bin.buffer.slice(bin.byteOffset,bin.byteOffset+bin.byteLength),'')
let tris=0,n=0
g.scene.traverse(obj=>{
 if(!obj.isMesh)return
 const geo=obj.geometry,{position,normal,color}=geo.attributes
 assert.equal(position.count,color.count)
 assert.equal(position.count,normal.count)
 assert.ok(position.array.every(Number.isFinite)&&normal.array.every(Number.isFinite))
 assert.ok(geo.index.array.every(i=>i>=0&&i<position.count))
 tris+=geo.index.count/3;n++
})
console.log({nodes:n,triangles:tris,bytes:bin.length})
assert.ok(tris>1e6&&tris<2.5e6&&bin.length<5e7)
const src=fs.readFileSync('src/sim/solidWalk.ts','utf8')
const get=(id)=>JSON.parse(src.split('const '+id)[1].split('= [')[1].split('\n]')[0].replaceAll("'",'"').replace(/^/,'[')+']')
const route=get('route'),stops=get('stops')
const nav=fs.readFileSync(base+'walk.bin')
const valid=(x,y)=>nav[Math.round((y+50)*10)*960+Math.round((x+56)*10)]>0
assert.equal(nav.length,960*1340)
for(const [id,x,y]of stops)assert.ok(valid(x,y),id)
let meters=0
for(let i=1;i<route.length;i++){
 let [x,y]=route[i-1],[a,b]=route[i],d=Math.hypot(a-x,b-y)
 meters+=d
 for(let k=0;k<d;k+=.01)assert.ok(valid(x+(a-x)*k/d,y+(b-y)*k/d),'obstacle at segment '+i)
}
assert.ok(!valid(24.3,-3.6),'open trench must block movement')
console.log('Walk map passed:',stops.length,'stops,',meters.toFixed(2),'metres.')
