import { isDigest, layers, readAtlas, unpackPart, verifyCounts } from './t11';
import * as THREE from 'three';
import type { TerrainData,ObstacleInstance } from './types';
// Full geometry is the station default. Legacy views require an explicit selection.
export function hdRequested(): boolean {
  const visual = typeof location === 'undefined' ? null : new URLSearchParams(location.search).get('visual');
  return !visual || visual === 'hd' || visual === 'mesh';
}
export async function verifiedBytes(response: Response, expected: string): Promise<ArrayBuffer> {
  if (!response.ok) throw new Error('HD10 资源缺失，请核对本地模型包');
  const bytes = await response.arrayBuffer();
  if (t11Requested && !globalThis.crypto?.subtle) throw Error('请使用 localhost 安全上下文验证资源');
  if (globalThis.crypto?.subtle) {
    const hash = new Uint8Array(await crypto.subtle.digest('SHA-256', bytes));
    if (Array.from(hash, v => v.toString(16).padStart(2, '0')).join('') !== expected)
      throw new Error('HD10 资源校验失败 ' + response.url.split('/').pop());
  }
  return bytes;
}
export const t11Requested = typeof location !== 'undefined' &&
  new URLSearchParams(location.search).get('t11') === '1';

type Mode=0|1|2;
export const hd9={photo:true,faceTotal:0,uv:0,command:null as ((name:"toggle_run"|"reset_sim")=>void)|null,trike:0 as Mode,crane:0 as Mode,ready:false,count:0,error:'',visible:true};
const rigged=new WeakMap<TerrainData,ObstacleInstance[]>();
export function displacement(t:number){return hd9.trike===2?.75*(1-Math.cos(t*Math.PI/6)):0}
export function updateVehicles(t:TerrainData,sec:number){
 if(t.indoorScan?.meshUrl!=='/assets/kosmo-hd9/manifest.json')return;
 const old=rigged.get(t)??[];
 const d=displacement(sec);
 const next:ObstacleInstance[]=[];
 function box(x:number,y:number,w:number,h:number,z:number,top:number,yaw=0){
  next.push({kind:'rigid_entity',x,y,z,radius:Math.hypot(w,h)*.5,scale:1,yaw,collidable:true,sizeXY:[w,h],zRange:[z,top],colorRgb:[.72,.5,.16]});
 }
 if(hd9.ready&&hd9.visible){
 if(hd9.trike){
 const tr=(x:number,y:number,w:number,h:number,z:number,a:number)=>box(x+.232995*d,y+.972478*d,w,h,z,a,-.235);
 tr(20.48,-11.46,1.04,2.06,.14,1.14);tr(20.8,-10.1,.49,.75,.21,1.04);
 tr(20.918,-9.802,.16,.52,-.16,.38);tr(20.04,-11.668,.17,.54,-.16,.41);tr(20.846,-11.861,.17,.54,-.16,.41)
 }
 if(hd9.crane){
 box(19.18,9.53,2.55,9.18,.12,1.7,-.03);box(19.42,13.5,2.93,4.6,.04,2.6,-.03);
 for(const [x,y] of [[18.27,8.65],[20.08,8.59],[18.23,7.3],[20.04,7.24],[18.3,13.1],[20.28,13]])box(x,y,.6,1.09,-.13,1,-.03)
 for(const [x,y] of [[17.08,11.09],[16.96,5.96],[21.35,10.67],[21.21,5.53]]){
  box(x,y,2.2,.53,.26,1.1);box(x+(x<19?-.83:.83),y,.62,1.21,-.2,.64)
 }
 }
 }
 if(!old.length&&!next.length)return;
 for(const o of old){const i=t.obstacles.indexOf(o);if(i!==-1)t.obstacles.splice(i,1)}
 t.obstacles.push(...next);rigged.set(t,next);
}
export function loadDetail(root:THREE.Group,plane:THREE.Plane,done:()=>void){
 const base='/assets/kosmo-hd9/',abort=new AbortController();
 const world=new THREE.Group();world.rotation.x=-Math.PI/2;root.add(world);
 const movers=Array.from({length:6},()=>new THREE.Group());world.add(...movers);
 const mat=new THREE.MeshStandardMaterial({flatShading:true,side:THREE.DoubleSide,vertexColors:true,roughness:.8,metalness:.06,clippingPlanes:[plane]});
 mat.envMapIntensity=.34;
 const road=mat.clone();
 road.onBeforeCompile=shader=>{
   shader.vertexShader='varying vec2 apronXY;\n'+shader.vertexShader.replace('#include <begin_vertex>', '#include <begin_vertex>\n apronXY=position.xy;');
   shader.fragmentShader='varying vec2 apronXY;\n'+shader.fragmentShader.replace('#include <color_fragment>',`
     #include <color_fragment>
     vec2 edge=abs(fract(apronXY/2.5+.5)-.5)*2.5;
     float fw=max(.002,max(fwidth(apronXY.x),fwidth(apronXY.y)));
     float seam=(1.-smoothstep(.001,.007+fw,min(edge.x,edge.y)))*min(1.,.007/fw);
     float agg=sin(dot(apronXY,vec2(96.,62.)))*sin(dot(apronXY,vec2(-18.,87.)));
     diffuseColor.rgb*=.91-.32*seam+.036*agg*(1.-smoothstep(.004,.024,fw));
   `);
 };
 const wheels=['trike_frontWheel','trike_rearLeft','trike_rearRight'];
 const axis=new THREE.Vector3(.972478,-.232995,0).normalize();
 let origins:number[][]=[],z:number[][]=[];
 Object.assign(hd9,{faceTotal:0,uv:0,count:0,ready:false,error:'',visible:true});
 async function read(name:string){
  const r=await fetch(base+name,{signal:abort.signal});if(!r.ok)throw Error(name);return r;
 }
 const bind:{o:THREE.Mesh;on:THREE.Material;off:THREE.Material}[]=[];
 const maps=new Map<string,THREE.MeshStandardMaterial>();
 const prefix='/kosmo11/maps/';
 async function get(path:string,hash:string){
   return verifiedBytes(await fetch(prefix+path,{signal:abort.signal}),hash);
 }
 async function build(){
  const raw = await verifiedBytes(await read('manifest.json'), '2b5d98e77700a975c45f06043dfacd72af7e9e2462f5b2d8747deb2c99ba9b80');
  const m = JSON.parse(new TextDecoder().decode(raw));
  if (m.chunks.length !== 279 || new Set(m.chunks.map((c:{file:string}) => c.file)).size !== 279 ||
      m.chunks.reduce((n:number,c:{triangles:number})=>n+c.triangles,0)!==27612918)
    throw new Error('必须加载 279 块完整细模');
  origins=[[19.2,10,0],m.rig.pivot,[20.45,-11.76,0],...wheels.map(n=>m.vehicles.parts[n].pivot)];z=m.wheelZ;
  const digest = (import.meta as ImportMeta & {env?: Record<string,string>}).env?.VITE_T11_ATLAS_SHA256;
  if (t11Requested && !isDigest(digest)) throw Error('缺少本地 T11 贴图清单摘要');
  const atlas = t11Requested ? readAtlas(await get('atlas.json',digest!)) : null;
  if (atlas) for (const name of layers) {
    const entry=atlas.maps[name];
    const bytes=await get(name+'.png',entry.hash);
    const url=URL.createObjectURL(new Blob([bytes],{type:'image/png'}));
    try {
      const tx=await new THREE.TextureLoader().loadAsync(url);
      if(tx.image.width!==entry.size[0]||tx.image.height!==entry.size[1])throw Error(name);
      tx.flipY=false;tx.colorSpace=THREE.SRGBColorSpace;tx.anisotropy=4;
      const baseMat=name==='apron'?road:mat;
      const layer=baseMat.clone();layer.onBeforeCompile=baseMat.onBeforeCompile;layer.map=tx;maps.set(name,layer);
    }finally{URL.revokeObjectURL(url)}
  }
  const queue=m.chunks.slice();
  async function worker(){
   while(queue.length&&!abort.signal.aborted){
    const c=queue.shift(),b=await verifiedBytes(await read(c.file),c.sha256);
    if(abort.signal.aborted)return;
    const [nv,ni]=new Uint32Array(b,0,2);
    if(b.byteLength!==c.bytes||ni!==3*c.triangles||8+16*nv+4*ni!==b.byteLength)throw Error(c.file);
    const geo=new THREE.BufferGeometry();
    geo.setAttribute('position',new THREE.BufferAttribute(new Float32Array(b,8,nv*3),3));
    geo.setAttribute('color',new THREE.BufferAttribute(new Uint8Array(b,8+12*nv,4*nv),4,true));
    geo.setIndex(new THREE.BufferAttribute(new Uint32Array(b,8+16*nv,ni),1));
    const apron=c.file==='aprons.bin';
    const receives=apron||c.hi[2]<.55||!!m.vehicles.parts[c.name];
    if(receives)geo.computeVertexNormals();
    const mesh=new THREE.Mesh(geo,apron?road:mat);
    mesh.name=c.name;mesh.receiveShadow=receives;
    mesh.castShadow=!!m.vehicles.parts[c.name]||c.name.endsWith('_roof');
    geo.boundingBox=new THREE.Box3(new THREE.Vector3().fromArray(c.lo),new THREE.Vector3().fromArray(c.hi));
    geo.boundingSphere=geo.boundingBox.getBoundingSphere(new THREE.Sphere());
    const entries=atlas?.parts[c.file];
    let faces=ni/3;
    if(entries){
      if(m.vehicles.parts[c.name])throw Error('仅允许静态贴图');
      const ix=new Uint32Array(b,8+16*nv,ni),keep=new Uint8Array(ni/3).fill(1);
      const src=new Float32Array(b,8,3*nv),rgba=new Uint8Array(b,8+12*nv,4*nv);
      for(const entry of entries){
        const n = entry.count;
        const pack = await get(entry.file,entry.hash);
        const {pos,colors,uv} = unpackPart(pack,n,keep,ix,src,rgba);
        const g=new THREE.BufferGeometry();
        g.setAttribute('position',new THREE.BufferAttribute(pos,3));
        g.setAttribute('color',new THREE.BufferAttribute(colors,4,true));
        g.setAttribute('uv',new THREE.BufferAttribute(uv,2));
        g.computeVertexNormals();
        const on=maps.get(entry.map)!,off=apron?road:mat;
        const o=new THREE.Mesh(g,hd9.photo?on:off);o.receiveShadow=receives;o.castShadow=mesh.castShadow;
        mesh.add(o);bind.push({o,on,off});hd9.uv+=n;faces-=n;
      }
      const rest=ix.filter((_,i)=>!!keep[Math.floor(i/3)]);
      if(rest.length!==faces*3)throw Error(c.name);
      geo.setIndex(new THREE.BufferAttribute(rest,1))
    }
    hd9.faceTotal+=faces;
    if(m.vehicles.parts[c.name]){
     const j=wheels.includes(c.name)?3+wheels.indexOf(c.name):c.name.startsWith('trike_')?2:m.rig.slewing.includes(c.name)?1:0;
     mesh.position.fromArray(origins[j]).multiplyScalar(-1);mesh.position.z+=m.rig.craneAdjustmentZ[c.name];
     movers[j].add(mesh)
    }else world.add(mesh);
    hd9.count++;
   }
  }
  await Promise.all(Array.from({length:5},worker));
  if(!abort.signal.aborted){hd9.faceTotal+=hd9.uv;
    if (t11Requested) verifyCounts(hd9.count,hd9.faceTotal,hd9.uv,maps.size);
    hd9.ready=true;done()}
 }
 build().catch(e=>{if(!abort.signal.aborted)hd9.error='细模或贴图加载已停止 '+String(e)});
 return {update(t:number){
  hd9.visible=root.visible;
  if(!hd9.ready)return;
  for(const {o,on,off} of bind)o.material=hd9.photo?on:off;
  const d=displacement(t),s=hd9.crane===2?t:0;
  movers.forEach((o,i)=>{
   o.visible=!!(i<2?hd9.crane:hd9.trike);
   o.position.fromArray(origins[i]);
   if(i===1)o.rotation.z=(-4.5+3.5*Math.cos(s*Math.PI/6))*Math.PI/180;
   if(i>=2){
    o.position.x+=.232995*d;o.position.y+=.972478*d;
    const k=Math.round(d*200);
    o.position.z+=i===2?(z[0][k]+z[1][k]+z[2][k])/3:z[i-3][k];
    if(i>=3)o.quaternion.setFromAxisAngle(axis,-d/(i===3?.258:.269))
   }
  })
 },dispose(){abort.abort();world.traverse(o=>{if(o instanceof THREE.Mesh)o.geometry.dispose()});maps.forEach(m=>{m.map?.dispose();m.dispose()});road.dispose();mat.dispose();world.removeFromParent();hd9.ready=false}}
}
