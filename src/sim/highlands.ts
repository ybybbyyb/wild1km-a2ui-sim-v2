import {buildForest} from './herculesV5';
import {highlandsSurface} from './highlandsSurface';
import {stationX,stationY} from './station';
import { sampleTerrainHeight } from './terrainLoader';
import * as T from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import type { TerrainData } from './types';

const base='/assets/highlands/';
let library: Promise<T.Group> | undefined;
export function highlandsLayer(t:TerrainData, root:T.Group, source:T.Mesh, ground:T.MeshStandardMaterial, failed:()=>void) {
  const key=t.sceneId==='highlands_1km'?'A':t.sceneId.slice(-1);
  const textures=['Diffuse','nor_gl','Rough'].map(ch=>{
    const tex=new T.TextureLoader().load(base+key+ch+'.jpg',undefined,undefined,failed);
    tex.wrapS=tex.wrapT=T.RepeatWrapping; tex.repeat.set(310,310); tex.anisotropy=4;
    if(ch==='Diffuse') tex.colorSpace=T.SRGBColorSpace;
    return tex;
  });
  [ground.map,ground.normalMap,ground.roughnessMap]=textures;
  ground.color.set(key==='A'?0xc7edb4:key==='B'?0xffdfbf:0xa4b7ac);
  ground.roughness=key==='C'?.55:.96;
  let dead=false;
  let yard:T.Group|undefined;
  function releaseYard(g:T.Group){
    g.removeFromParent();
    g.traverse(o=>{if(o instanceof T.Mesh){
      o.geometry.dispose();
      for(const m of [o.material].flat()){for(const v of Object.values(m))if(v instanceof T.Texture)v.dispose();m.dispose()}
    }});
  }
  if(t.station)new GLTFLoader().load('/assets/substations/'+key+'.glb?v=20261215-weather',({scene})=>{
    if(dead){releaseYard(scene);return}
    yard=scene;
    scene.position.set(stationX,sampleTerrainHeight(t,stationX,stationY)-.025,-stationY);
    scene.traverse(o=>{
      if(!(o instanceof T.Mesh))return;
      o.castShadow=o.receiveShadow=true;
      for(const m of [o.material].flat()){
        if(m.map)m.map.anisotropy=8;
        if(m.normalMap)m.normalMap.anisotropy=4;
      }
    });
    root.add(scene);
  },undefined,failed);
  const v5=buildForest(t,root),surface=highlandsSurface(t,root,source);
  const parts:T.InstancedMesh[]=[];
  const geom:T.BufferGeometry[]=[], mats:T.Material[]=[];
  const pools=new Map<string,T.InstancedMesh[]>();
  function add(id:string,g:T.BufferGeometry,m:T.Material,capacity:number) {
    const inst=new T.InstancedMesh(g,m,capacity);inst.count=0;inst.frustumCulled=false;
    inst.receiveShadow=true;inst.castShadow=id.length>1;
    root.add(inst);parts.push(inst);pools.set(id,[...(pools.get(id)||[]),inst]);
    geom.push(g);mats.push(m);
  }
  const ids=['fir','pine','rock','shrub','log','grass','fern'];
  const last=new T.Matrix4();
  let dirty=true,ready=false,atlasReady=false;
  const atlas=new T.TextureLoader().load(base+'atlas.png',()=>{atlasReady=true;dirty=true},undefined,failed);
  atlas.colorSpace=T.SRGBColorSpace;
  const tiles=new T.InstancedBufferAttribute(new Float32Array((t.obstacles.length+9000)*2),2);
  const plane=new T.PlaneGeometry(1,1);
  plane.setAttribute('tile',tiles);
  const distant=new T.MeshBasicMaterial({map:atlas,alphaTest:.21,side:T.DoubleSide});
  distant.onBeforeCompile=shader=>{
    shader.vertexShader='attribute vec2 tile;\n'+shader.vertexShader.replace('#include <uv_vertex>',
      '#include <uv_vertex>\n vMapUv=(tile+mix(vec2(.016),vec2(.984),uv))/vec2(8.,21.);');
  };
  add('atlas',plane,distant,tiles.count);
  const cards=parts[0];cards.castShadow=false;
  library??=new GLTFLoader().loadAsync(base+'models.glb').then(g=>g.scene);
  Promise.all([library,fetch(base+'lod.json').then(r=>r.json() as Promise<Record<string,number[][]>>)])
    .then(([group,lod])=>{
      if(dead)return;
      for(const id of ids.slice(2,5)){
        const src=group.getObjectByName(id)!;
        const box=new T.Box3().setFromObject(src),size=box.getSize(new T.Vector3()),mid=box.getCenter(new T.Vector3());
        let index=0;
        src.traverse(obj=>{
          if(!(obj instanceof T.Mesh))return;
          const g=obj.geometry.clone().applyMatrix4(obj.matrixWorld);
          g.translate(-mid.x,-box.min.y,-mid.z);g.scale(1/size.x,1/size.y,1/size.z);
          const m=obj.material.clone() as T.MeshStandardMaterial;
          m.transparent=false;m.alphaTest=.38;m.depthWrite=true;m.side=T.DoubleSide;
          if(id==='rock'){m.color.set(key==='A'?0xbbcc96:key==='B'?0xffca90:0x899a99);m.roughness=key==='C'?.47:.91}
          add(id,g,m,512);
          const medium=g.clone();medium.setIndex(lod[id][index++]);
          add(id+'-medium',medium,m.clone(),2048);
        });
      }
      ready=true;dirty=true;
    }).catch(()=>{library=undefined;if(!dead)failed()});

  const dummy=new T.Object3D(),cam=new T.Vector3();
  const clip=new T.Matrix4(),frustum=new T.Frustum(),sphere=new T.Sphere();
  const layer=new Uint8Array(t.obstacles.length);
  // Atlas cameras orbit the centre of the normalized mesh. Match their azimuth and elevation.
  function billboard(type:number,x:number,y:number,z:number,yaw:number,span:number,aspect=1){
    if(!atlasReady||cards.count>=tiles.count)return;
    const dx=cam.x-x,dz=cam.z-z,dy=cam.y-y;
    const az=Math.atan2(dx,dz),el=Math.atan2(dy,Math.hypot(dx,dz));
    const col=(Math.round((az-yaw)*4/Math.PI)%8+8)%8;
    const row=Math.min(2,Math.max(0,Math.round(el*180/Math.PI/42)));
    tiles.setXY(cards.count,col,20-type*3-row);
    dummy.position.set(x,y,z);
    dummy.rotation.set(-el,az,0,'YXZ');
    dummy.scale.set(span,span*aspect,1);dummy.updateMatrix();
    cards.setMatrixAt(cards.count++,dummy.matrix);
  }
  const stats={near:0,mid:0,far:0,cover:0};
  return {
    stats,
    update(camera:T.PerspectiveCamera,x:number,y:number,physical:boolean){
      surface.update(camera,x,y,physical);
      v5.update(camera,performance.now()/1000,x,-y,false);
      camera.updateMatrixWorld();
      clip.multiplyMatrices(camera.projectionMatrix,camera.matrixWorldInverse);
      if(!dirty&&last.equals(clip))return;
      dirty=false;last.copy(clip);frustum.setFromProjectionMatrix(clip);cam.copy(camera.position);
      for(const o of parts)o.count=0;
      stats.near=stats.mid=0;
      t.obstacles.forEach(({x,y,z,yaw,scale:s,kind},i)=>{
        if(kind==='rigid_entity')return;
        if(kind==='trees'){
          const d=Math.hypot(cam.x-x,cam.z+y,cam.y-z);
          if(d<34)stats.near++;else if(d<84)stats.mid++;
          return;
        }
        const rock=kind==='rocks',log=kind==='logs';
        const type=rock?2:log?4:3;
        const w=(rock?1.7:log?4:1.3)*s,h=(rock?1.4:log?.55:1)*s;
        const d=(rock?1.3:log?.55:1.2)*s;
        const bottom=z-(rock?.22:log?.08:.1)*s;
        const span=Math.hypot(w,h,d)/.94;
        sphere.center.set(x,bottom+h/2,-y);sphere.radius=span*.52;
        const dist=cam.distanceTo(sphere.center);
        if(dist>40&&!frustum.intersectsSphere(sphere))return;
        // Hysteresis avoids flicker at a boundary. Small objects need fewer pixels sooner.
        const near=(23)*(layer[i]===1?1.12:1);
        const far=(log?95:72)*(layer[i]===2?1.1:1);
        const level=dist<near?1:dist<far?2:3;layer[i]=level;
        const pool=pools.get(ids[type]+(level===1?'':'-medium'));
        if(ready&&pool&&pool[0].count<pool[0].instanceMatrix.count&&(level<3||!atlasReady)){
          if(level===1)stats.near++;else stats.mid++;
          dummy.position.set(x,bottom,-y);dummy.rotation.set(0,yaw,0);
          dummy.scale.set(w,h,d);dummy.updateMatrix();
          for(const o of pool)o.setMatrixAt(o.count++,dummy.matrix);
        }else billboard(type,x,bottom+h/2,-y,yaw,span);
      });
      stats.far=cards.count;
      stats.cover=v5.cover;tiles.needsUpdate=true;
      for(const o of parts)o.instanceMatrix.needsUpdate=true;
    },
    dispose(){v5.dispose();surface.dispose();dead=true;if(yard)releaseYard(yard);for(const r of [...parts,...mats,...geom,...textures,atlas])r.dispose()}
  };
}
