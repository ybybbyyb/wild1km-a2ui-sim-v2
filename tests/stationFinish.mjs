import assert from 'node:assert/strict'
import {readFileSync} from 'node:fs'
import * as THREE from 'three'
import ts from 'typescript'
const js=ts.transpileModule(readFileSync('src/sim/stationFinish.ts','utf8'),{compilerOptions:{target:ts.ScriptTarget.ES2022,module:ts.ModuleKind.CommonJS}}).outputText
const exp={}
const calls=[],tex=[]
let fail=false
class Loader{
  async loadAsync(path){
    calls.push(path)
    if(fail&&path.includes('/03_')) throw Error('deliberate failure')
    const t=new THREE.Texture()
    tex.push(t)
    t.addEventListener('dispose',()=>{t.disposed=true})
    return t
  }
}
new Function('exports','require',js)(exp,id=>{assert.equal(id,'three');return {...THREE,TextureLoader:Loader}})
const next=()=>new Promise(resolve=>setImmediate(resolve))
for (const scene of 'ABC'){
  const bin=readFileSync('public/assets/substations/'+scene+'.glb')
  const json=JSON.parse(bin.subarray(20,20+bin.readUInt32LE(12)).toString())
  const group=new THREE.Group(), initial=[]
  for (const name of ['WX · Formwork','WX · tank','unrelated']) {
    if(name!=='unrelated'){
      const mat=json.materials.find(m=>m.name===name)
      assert.ok(mat.pbrMetallicRoughness.baseColorTexture)
    }
    const base=new THREE.MeshStandardMaterial({name,map:new THREE.Texture(),normalMap:new THREE.Texture()})
    group.add(new THREE.Mesh(new THREE.BoxGeometry(),base))
    initial.push(base)
  }
  const before=calls.length
  const api=exp.stationFinish()
  api.attach(group);assert.equal(api.set(false),'off');assert.equal(calls.length,before)
  assert.equal(api.set(true),'loading');api.set(false);await next()
  group.children.forEach((o,i)=>assert.equal(o.material,initial[i]))
  assert.equal(api.set(true),'active')
  group.children.forEach((o,i)=>{
    if (i===2) {assert.equal(o.material,initial[i]);return}
    assert.notEqual(o.material,initial[i]);assert.equal(o.material.normalMap,initial[i].normalMap)
    const shader={fragmentShader:'#include <map_fragment>',uniforms:{}}
    o.material.onBeforeCompile(shader)
    assert.match(shader.fragmentShader,/mix\(diffuseColor/)
    assert.equal(shader.uniforms.stationTint.value.wrapS,THREE.MirroredRepeatWrapping)
  })
  api.set(false);api.set(true);api.dispose()
  group.children.forEach((o,i)=>assert.equal(o.material,initial[i]))
  assert.equal(calls.length-before,2)
  const closing=exp.stationFinish();closing.set(true);closing.attach(group);closing.dispose();await next()
  fail=true
  const missing=exp.stationFinish();missing.attach(group);missing.set(true);await next()
  assert.equal(missing.set(true),'unavailable');missing.dispose();fail=false
  group.children.forEach((o,i)=>assert.equal(o.material,initial[i]))
  assert.ok(tex.every(t=>t.disposed))
  console.log(scene,'GLB names, opt-in, restore, interrupted load, missing file and cleanup PASS')
}
