import * as T from 'three';
import type { TerrainData } from './types';
import { sampleTerrainHeight } from './terrainLoader';

// Stream finer triangles only near the viewer and the robot. Both levels share
// the 2.5 m boundary knots and interpolate the identical physics height field.
export function highlandsSurface(t:TerrainData, root:T.Group, source:T.Mesh) {
 const ground=new T.Group();root.add(ground);
 const mat=(source.material as T.MeshStandardMaterial).clone();
 mat.vertexColors=false;
 mat.onBeforeCompile=s=>{
  s.vertexShader='varying vec3 meadowPos;\n'+s.vertexShader.replace('#include <begin_vertex>','#include <begin_vertex>\nmeadowPos=position;');
  s.fragmentShader=`
    varying vec3 meadowPos;
    float seed5(vec2 p){vec3 q=fract(p.xyx*.1031);q+=dot(q,q.yzx+33.33);return fract((q.x+q.y)*q.z);}
    float patch5(vec2 p){
     vec2 i=floor(p),f=fract(p); f=f*f*(3.-2.*f);
     return mix(mix(seed5(i),seed5(i+vec2(1,0)),f.x),mix(seed5(i+vec2(0,1)),seed5(i+1.),f.x),f.y);
    }
  `+s.fragmentShader.replace('#include <map_fragment>',`
    #include <map_fragment>
    vec2 p5=meadowPos.xz;
    float variation=patch5(p5*.063)*.58+patch5(p5*.27)*.31+patch5(p5*1.7)*.11;
    vec3 meadow=mix(vec3(.044,.068,.026),vec3(.23,.255,.085),smoothstep(.25,.79,variation));
    float incline=abs(normalize(cross(dFdx(meadowPos),dFdy(meadowPos))).y);
    float rock=1.-smoothstep(.76,.96,incline);
    float blend5=smoothstep(6.,34.,distance(meadowPos,cameraPosition));
    diffuseColor.rgb=mix(diffuseColor.rgb,meadow,(.40+blend5*.45)*(1.-rock*.89));
    diffuseColor.rgb*=.77+.28*patch5(p5*3.2)+.16*patch5(p5*13.);
  `);
 };
 const blocks=new Map<number,T.Mesh>(),near=new Map<number,T.BufferGeometry>();
 function tile(i:number,j:number,n:number){
   const a=16*n,g=new T.PlaneGeometry(40,40,a,a);
   const pos=g.getAttribute('position'),uv=g.getAttribute('uv');
   for(let k=0;k<pos.count;k++){
     const x=-480+40*i+pos.getX(k),y=-480+40*j+pos.getY(k);
     pos.setXYZ(k,x,sampleTerrainHeight(t,x,y),-y);
     uv.setXY(k,(x+500)/1000,(y+500)/1000);
   }
   g.computeVertexNormals();return g;
 }
 const far:T.BufferGeometry[]=[];
 for(let i=0;i<25;i++)for(let j=0;j<25;j++){
   const g=tile(i,j,1),mesh=new T.Mesh(g,mat);
   mesh.receiveShadow=true;far.push(g);blocks.set(25*i+j,mesh);ground.add(mesh);
 }
 let last='';
 return {
  update(cam:T.Camera,x:number,y:number,physical:boolean){
   source.visible=!physical;ground.visible=physical;
   if(!physical)return;
   const u=Math.round((cam.position.x+480)/40),v=Math.round((-cam.position.z+480)/40);
   const a=Math.round((x+480)/40),b=Math.round((y+480)/40);
   const key=[u,v,a,b].join('/');
   if(last===key)return;last=key;
   for(const [k,m] of blocks){
    const i=Math.floor(k/25),j=k%25;
    const want=(Math.abs(i-u)<=1&&Math.abs(j-v)<=1)||(Math.abs(i-a)<=1&&Math.abs(j-b)<=1);
    if(want&&!near.has(k)){const g=tile(i,j,14);near.set(k,g);m.geometry=g}
    if(!want&&near.has(k)){m.geometry=far[k];near.get(k)!.dispose();near.delete(k)}
   }
  },
  dispose(){ground.removeFromParent();for(const g of [...far,...near.values()])g.dispose();mat.dispose()}
 };
}
