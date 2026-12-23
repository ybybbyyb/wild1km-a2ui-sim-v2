import * as T from 'three'
type Chunk={name:string,file:string,bytes:number,triangles:number,lo:number[],hi:number[],sha256:string}
export const stats={meshReady:false,enabled:false,status:'V4',visible:0,mb:0,loadMs:0,firstMs:0,frames:0,fps:0,peakMB:0}
export async function requestHD(){
 if(stats.enabled){stats.enabled=false;stats.status='V4';return}
 const res=await fetch('/hd/manifest.json').catch(()=>null)
 if(!res?.ok){stats.status='请用 ⌘O 导入 Solid-HD';return}
 stats.enabled=true;stats.status='按距离加载'
}
export function lod(root:T.Group){
 const base=new Map<string,T.Mesh>()
 root.traverse(n=>{if(n instanceof T.Mesh)base.set(n.name,n)})
 const active=new Map<string,T.Mesh>()
 let chunks:Chunk[]=[],dead=false,busy=false,clock=0,started=0
 const abort=new AbortController()
 function drop(name:string){
  const m=active.get(name)
  if(!m)return
  m.removeFromParent();m.geometry.dispose();(m.material as T.Material).dispose()
  active.delete(name)
  const b=base.get(name);if(b)b.visible=true
 }
 function clear(){for(const k of active.keys())drop(k);stats.visible=stats.mb=0}
 async function load(target:T.Vector3){
  if(!chunks.length){
   started=performance.now()
   const res=await fetch('/hd/manifest.json',{signal:abort.signal})
   chunks=(await res.json()).chunks
  }
  const dist=(c:Chunk)=>new T.Box3(new T.Vector3().fromArray(c.lo),new T.Vector3().fromArray(c.hi)).distanceToPoint(target)
  const tiles=chunks.filter(c=>dist(c)<18 && !/^Solid_0[123]_/.test(c.name)).sort((a,b)=>dist(a)-dist(b)||a.file.localeCompare(b.file))
  let limit=3000000
  const keep=tiles.filter(c=>{if(c.triangles>limit||!base.has(c.name))return false;limit-=c.triangles;return true}).slice(0,8)
  for(const k of active.keys())if(!keep.some(c=>c.name===k))drop(k)
  const c=keep.find(c=>!active.has(c.name))
  if(c){
   const t=performance.now()
   const b=await (await fetch('/hd/'+c.file,{signal:abort.signal})).arrayBuffer()
   if(dead||!stats.enabled)return
   if(b.byteLength!==c.bytes)throw Error()
   const [n,i]=new Uint32Array(b,0,2)
   if(8+n*16+i*4!==b.byteLength||i!==c.triangles*3)throw Error()
   const g=new T.BufferGeometry()
   g.setAttribute('position',new T.BufferAttribute(new Float32Array(b,8,n*3),3))
   g.setAttribute('color',new T.BufferAttribute(new Uint8Array(b,8+n*12,n*4),4,true))
   g.setIndex(new T.BufferAttribute(new Uint32Array(b,8+n*16,i),1))
   const mat=new T.MeshStandardMaterial({vertexColors:true,flatShading:true,roughness:.78,metalness:.08,side:T.DoubleSide})
   const m=new T.Mesh(g,mat);m.castShadow=m.receiveShadow=true;root.add(m)
   base.get(c.name)!.visible=false;active.set(c.name,m)
   stats.loadMs=performance.now()-t
   if(!stats.firstMs)stats.firstMs=performance.now()-started
  }
  stats.visible=active.size;stats.mb=keep.reduce((a,c)=>a+(active.has(c.name)?c.bytes/1048576:0),0)
  stats.peakMB=Math.max(stats.peakMB,stats.mb)
  stats.status='高模 '+stats.visible+' 块 · '+stats.mb.toFixed(0)+' MiB'
 }
 return {update(cam:T.Camera){
  if(!stats.enabled){if(active.size)clear();return}
  if(busy||performance.now()-clock<250)return
  clock=performance.now();busy=true
  const p=cam.position
  load(new T.Vector3(p.x,-p.z,p.y)).catch(()=>{if(!dead){stats.enabled=false;stats.status='加载失败，已回 V4';clear()}}).finally(()=>busy=false)
 },dispose(){dead=true;abort.abort();clear()}}
}
