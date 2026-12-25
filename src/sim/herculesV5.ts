import { addHighlandsConifers } from './highlandsConifers';
import * as T from 'three';

import type {TerrainData} from './types';
import {yardDistance} from './station';
import {sampleTerrainHeight,sampleTerrainSlopeDeg} from './terrainLoader';
const V=T.Vector3, tau=2*Math.PI;
function rng(s:number) {return ()=>((s=(Math.imul(s,1664525)+1013904223)>>>0)/4294967296)}
const attr=(a:number[],n:number)=>new T.Float32BufferAttribute(a,n);
const noise=`
float hash(vec2 p) {vec3 q=fract(p.xyx*.1031); q+=dot(q,q.yzx+33.33);return fract((q.x+q.y)*q.z);}
float noise2(vec2 p){vec2 b=floor(p),f=fract(p);f=f*f*(3.-2.*f);
return mix(mix(hash(b),hash(b+vec2(1,0)),f.x),mix(hash(b+vec2(0,1)),hash(b+1.),f.x),f.y);}`;
// Geometry carries persistent IDs, including bark and each spray of leaves.
// The ID pass uses the very same depth tests, vertex motion and draw calls.
export const densePreview=typeof window!=='undefined' && new URLSearchParams(window.location.search).get('model')==='highlands';
export function buildForest(t:TerrainData,parent:T.Group) {
 const large=t.sceneId==='highlands_1km'||t.sceneId.startsWith('wild_');
 const restored=t.sceneId==='highlands_1km';
 const forest=t.groveData;
 const dense=!!forest&&!large&&densePreview;
 if (!large && !forest) throw new Error('缺失 HERCULES 树木绑定，已停止渲染');
 const trees=large?t.obstacles.flatMap((o,i)=>{
   if(o.kind!=='trees')return [];
   const id=o.forestId??(i+1),r=rng(id*7901),{x,y,z,scale}=o;
   const fir=(i*73%100)>=(t.sceneId==='wild_A'?12:t.sceneId==='wild_B'?90:48);
   const color=fir?[65+r()*32,101+r()*30,63+r()*22]:[83+r()*30,117+r()*28,68+r()*19];
   return [{x,y,z,id,label:o.sourceId??t.sceneId+'-tree-'+id,color,
    crownX:x+.31*Math.cos(o.yaw),crownY:y+.31*Math.sin(o.yaw),
    height:(restored?(o.treePrototype===4?8.6:7.6):7+i%4)*scale,stem:Math.min(.159*scale,o.radius/1.33),radius:(restored?(o.treePrototype===4?1.58:o.treePrototype===3?1.94:2.16):fir?1.87:2.27)*scale,
    profile:Array.from({length:12},()=>.84+r()*.3),fir}];
 }):forest!.trees;
 const group=new T.Group(); group.name=large?'Highlands V5':'Hercules V5';
 const ground=parent.children.filter((o:any)=>o.geometry?.attributes.aContactAo) as T.Mesh[];
 const original=ground.map(o=>o.material),audit={value:0},time={value:0},foot={value:new T.Vector2(999,999)};
 const meadow=large?new Uint8Array(4):Uint8Array.from(atob(forest!.meadow),c=>c.charCodeAt(0));
 const shade=new Uint8Array(1024*1024).fill(255);
 for(const q of trees){
   const r=q.radius*(restored?1.7:large?2.5:9.7),x0=(q.x-t.minX-.20*q.height)*1024/(t.maxX-t.minX),y0=(q.y-t.minY+.14*q.height)*1024/(t.maxY-t.minY);
   for(let i=Math.max(0,Math.floor(x0-r));i<Math.min(1024,x0+r);i++)for(let j=Math.max(0,Math.floor(y0-r));j<Math.min(1024,y0+r);j++){
    const f=Math.hypot(i-x0,j-y0)/r,k=j*1024+i;
    shade[k]=Math.min(shade[k],Math.round(255*(.54+.46*Math.min(1,Math.max(0,(f-.48)*1.93)))));
   }
 }
 function texture(a:Uint8Array<ArrayBuffer>,w:number,h:number,fmt:T.PixelFormat){
  const v=new T.DataTexture(a,w,h,fmt);v.magFilter=v.minFilter=T.LinearFilter;v.needsUpdate=true;return v;
 }
 const field=texture(meadow,large?1:213,large?1:209,T.RGBAFormat),shadows=texture(shade,1024,1024,T.RedFormat);
 const mats:T.ShaderMaterial[]=[],matsExtra:T.Material[]=[];
 function material(kind:string) {
 const m=new T.ShaderMaterial({side:T.DoubleSide,transparent:false,depthWrite:true,
 defines:{[kind]:1,...(dense?{DENSE:1}:{}),...(large?{HIGHLANDS:1}:{})},uniforms:{audit,time,foot,field:{value:field},shadows:{value:shadows}},
 vertexShader:`
 uniform vec2 foot;uniform float time;
 #if (defined(HIGHLANDS) || defined(DENSE)) && defined(GRASS)
 attribute vec2 gradient;
 #endif
 varying vec3 p,c;varying vec2 key,st;
 #if defined(GRASS) || defined(LEAF)
 #ifdef LEAF
 attribute float tag;
 #endif
 attribute vec4 origin;attribute vec4 tint;attribute float bright;
 #elif defined(WOOD)
 attribute vec4 pigment;
 #endif
 void main(){
   p=(modelMatrix*vec4(position,1.)).xyz;c=vec3(1.);key=vec2(0.);st=uv;
   #if defined(GRASS) || defined(LEAF)
   float a=tint.w; mat2 turn=mat2(cos(a),sin(a),-sin(a),cos(a));
   vec3 local=position*origin.w;local.xz=turn*local.xz;
   #ifdef GRASS
    if(uv.x>1.5 && uv.x<2.5 && sin(a*25.)<.35)local*=0.;
    if(uv.x>2.5 && cos(a*40.)<.86)local*=0.;
    #if defined(HIGHLANDS) || defined(DENSE)
    local.y+=dot(gradient,local.xz)*(1.-uv.y);
    #endif
    float flex=1.-smoothstep(.26,.62,length(foot-origin.xz));
    float wind=.09*sin(dot(origin.xz,vec2(1.23,.72))+time*1.6);
    local.x+=wind*local.y*uv.y;
    local.xz+=(origin.xz-foot)*flex*uv.y*.52;
    local.y*=1.-flex*.78;
    #if defined(HIGHLANDS) || defined(DENSE)
    float limit=19.+18.*fract(a*18.26);
    local*=1.-smoothstep(limit*.49,limit,distance(cameraPosition,origin.xyz));
    #else
    local*=1.-smoothstep(15.,21.,distance(cameraPosition,origin.xyz));
    #endif
    key=vec2(0.,1.);
   #else
    key=vec2(tag,3.);
    #ifdef HIGHLANDS
    local*=1.-smoothstep(52.,84.,distance(cameraPosition,origin.xyz));
    #endif
   #endif
   p=origin.xyz+local;
   c=tint.xyz*bright;
   #ifdef GRASS
    if(uv.x>2.5)c=mix(c,vec3(.79,.72,.51),smoothstep(.72,.85,uv.y));
    if(uv.x==2.)c*=vec3(.70,1.08,.78);
   #endif
   #endif
   #ifdef WOOD
    c=pigment.xyz;key=vec2(pigment.w,2.);
   #endif
   gl_Position=projectionMatrix*viewMatrix*vec4(p,1.);
 }`,
 fragmentShader:`
 uniform float audit;uniform vec2 foot;uniform sampler2D field,shadows;
 varying vec3 p,c;varying vec2 key,st;
 ${noise}
 void main(){
  if(audit>.5){float n=floor(key.x+.5);gl_FragColor=vec4(mod(n,256.),floor(n/256.),key.y,255.)/255.;return;}
  vec3 col=c;float d=length(p-cameraPosition);
  #if defined(GRASS) || defined(SOIL)
    vec2 xy=vec2(p.x,-p.z);vec2 tc=(xy+vec2(53.,52.))/vec2(106.,104.);
    #ifdef HIGHLANDS
    tc=xy*.001+.5;
    #endif
    float ao=texture2D(shadows,tc).r;
    float shade=mix(ao,1.,(1.-ao)*smoothstep(.36,.73,noise2(xy*3.7)));
    #ifdef SOIL
     vec3 ref=texture2D(field,tc).gba;
     float v=noise2(xy*1.2)+.52*noise2(xy*4.6)+.38*noise2(xy*18.);
     col=mix(vec3(.365,.349,.197),ref*vec3(.85,.93,.70),smoothstep(.38,1.27,v));
     #ifdef DENSE
      float variation=noise2(p.xz*.063)*.58+noise2(p.xz*.27)*.31+noise2(p.xz*1.7)*.11;
      vec3 meadow=mix(vec3(.244,.296,.176),vec3(.52,.54,.329),smoothstep(.25,.79,variation));
      float incline=abs(normalize(cross(dFdx(p),dFdy(p))).y);
      col=mix(col,meadow,(.4+.45*smoothstep(6.,34.,d))*smoothstep(.76,.96,incline));
      col*=.77+.28*noise2(p.xz*3.2)+.16*noise2(p.xz*13.);
     #endif
     col*=mix(.53,1.08,smoothstep(3.,22.,d))*(.74+v*.26);
    #endif
    #ifdef DENSE
     shade=mix(shade,ao,.58)*(.91+.10*noise2(xy*.52));
    #endif
    col*=shade*(.52+.48*smoothstep(.13,.68,length((p.xz-foot)*vec2(1.,1.16))));
  #endif
  #ifdef WOOD
    if(key.x>.5){
     vec2 q=st*vec2(55.,2.7);
     float band=noise2(q+2.5*noise2(q*.42));
     col*=(.60+.49*band+.27*noise2(q*vec2(4.,12.))+.15*noise2(p.xy*47.));
     col+=vec3(.08,.095,.04)*smoothstep(.58,.84,noise2(p.xz*5.+p.y*2.));
    }else col*=.68+.36*noise2(p.xz*9.+p.y)+.32*noise2(p.xy*41.);
  #endif
  // Diffuse skylight estimated from training-set ground and canopy pixels.
  #if defined(GRASS) || defined(SOIL)
   col+=vec3(.17,.147,.157)*(1.-.64*smoothstep(.53,.91,col.g));
  #else
   col+=vec3(.092,.102,.105)*(1.-.70*smoothstep(.53,.91,col.g));
  #endif
  #ifdef HIGHLANDS
   col=mix(col,vec3(.827,.873,.91),1.-exp(-.0034*d/(1.+.012*max(0.,cameraPosition.y-60.))));
  #else
   col=mix(col,vec3(.88,.904,.921),1.-exp(-.0068*d-.000051*d*d));
  #endif
  gl_FragColor=vec4(col,1.);
 }`});
 mats.push(m);return m;
 }
 const soil=material('SOIL'),wood=material('WOOD'),leaf=material('LEAF'),grass=material('GRASS');
 ground.forEach(o=>o.material=soil);
 // Continue the boundary elevation outside the surveyed area only.
 // No navigation/height samples are changed or extrapolated into the active map.
 if(!large){
 const outer:number[]=[],faces:number[]=[];
 for(let k=0;k<4;k++){
   const len=k%2?212:208,side=k<2?1:-1;
   for(let i=0;i<=len;i++){
    const v=(i-len/2)*.5;
    const x=k%2?v:53*side,y=k%2?52*side:v;
    const h=t.heights[Math.round((y+52)*2)*213+Math.round((x+53)*2)];
    const n=outer.length/3;
    outer.push(x,h,-y,x+(k%2?0:side*32),h,-y-(k%2?side*32:0));
    if(i>0)faces.push(n-2,n-1,n,n,n-1,n+1);
   }
   const a=side*53,b=(k%2?1:-1)*52,n=outer.length/3;
   const h=t.heights[(b+52)*426+(a+53)*2];
   outer.push(a,h,-b,a*1.6,h,-b,a,h,-b*1.6,a*1.6,h,-b*1.6);faces.push(n,n+1,n+2,n+2,n+1,n+3);
 }
 const apron=new T.BufferGeometry();apron.setAttribute('position',attr(outer,3));apron.setIndex(faces);group.add(new T.Mesh(apron,soil));
 }
 const skyMat=new T.ShaderMaterial({side:T.BackSide,depthWrite:false,uniforms:{audit},
 vertexShader:'varying vec3 dir;void main(){dir=position;gl_Position=projectionMatrix*viewMatrix*vec4(position*11.+cameraPosition,1.);}',
 fragmentShader:`varying vec3 dir;uniform float audit;${noise}
 void main(){vec3 v=normalize(dir);vec2 q=v.xz*2.5/max(.13,v.y+.2);
 float cloud=noise2(q)*.53+noise2(q*2.2)*.29+noise2(q*5.)*.18;
 vec3 sky=mix(vec3(.963,.974,.997),vec3(.738,.843,.922),sqrt(max(v.y,0.)));
 gl_FragColor=vec4(audit>.5?vec3(0.):mix(sky,vec3(.99),smoothstep(.39,.89,cloud)*.48),1.);}`});
 const sky=new T.Mesh(new T.SphereGeometry(160,24,16),skyMat);sky.frustumCulled=false;sky.renderOrder=100;group.add(sky);
 // Shared templates. No alpha cards, distance sorting or camera-facing surfaces.
 function plant(base:T.BufferGeometry,orig:number[],col:number[],mat:T.Material,box:T.Box3,ids?:number[]){
  const g=new T.InstancedBufferGeometry();g.index=base.index;
  for(const k in base.attributes)g.setAttribute(k,base.attributes[k]);
  g.setAttribute('origin',new T.InstancedBufferAttribute(new Float32Array(orig),4));
  g.setAttribute('tint',new T.InstancedBufferAttribute(new Float32Array(col),4));
  if(ids)g.setAttribute('tag',new T.InstancedBufferAttribute(new Float32Array(ids),1));
  g.instanceCount=orig.length/4;g.boundingSphere=box.getBoundingSphere(new T.Sphere());
  const o=new T.Mesh(g,mat);group.add(o);return o;
 }
 function template(blade:boolean){
  const random=rng(blade?707:74),pos:number[]=[],light:number[]=[],uv:number[]=[],ix:number[]=[];
  for(let i=0;i<(blade?15:23);i++){
   const a=i*2.4+random()*.8,f=Math.cos(a),s=Math.sin(a),b=pos.length/3;
   if(blade){
    const x=random()*.31-.155,z=random()*.31-.155,h=.50+random()*.70,w=.013+random()*.023,lean=.12+random()*.55;
    const bloom=i===5&&h>.9;
    for(const k of [0,.50,1]){
     const d=lean*k*k;
     for(const j of (k===1?[0]:[-1,1])){
      pos.push(x+f*d-s*w*j*(1-.65*k),k*h-.076,z+s*d+f*w*j*(1-.65*k));
      light.push((.26+.92*k+random()*.16)*(bloom?1.21:1));uv.push(j,k);
     }
    }
    ix.push(b,b+1,b+2,b+1,b+2,b+3,b+2,b+3,b+4);
   }else{
    const dist=random()*.24,h=random()*.34-.17,len=.16+.18*random(),w=len*(.14+.12*random()),rise=.23*random()-.13,lit=.60+random()*.56;
    for(const [k,j] of [[0,0],[.44,1],[.5,0],[.44,-1],[1,0]]){
     const d=dist+len*k;
     pos.push(f*d-s*j*w,h+k*rise+(j===0&&k===.5?.04:0)-k*k*.046,s*d+f*j*w);light.push(lit*(.8+.27*k+(j>0?.13:0)));uv.push(0,k);
    }
    ix.push(b,b+1,b+2,b,b+2,b+3,b+1,b+4,b+2,b+2,b+4,b+3);
   }
  }
  if(blade){
    // Seed heads and low broad-leaf rosettes interspersed with the narrow blades.
    for(let i=0;i<7;i++){
     const a=i*2.4,b=pos.length/3;
     for(const [k,j] of [[0,0],[.62,-1],[.62,1],[1,0]]){
      const u=.36*k,v=j*.081;
      pos.push(.16+u*Math.cos(a)-v*Math.sin(a),k*.26+.12*Math.sin(k*3.14),.13+u*Math.sin(a)+v*Math.cos(a));
      light.push(.35+.56*k);uv.push(2,k);
     }
     ix.push(b,b+1,b+2,b+1,b+2,b+3);
    }
    for(let i=0;i<3;i++){
     const b=pos.length/3,a=i*2.4,h=.93+random()*.27;
     for(const [k,w] of [[0,.007],[.78,.006],[.85,.017],[1,.004]]){
      for(const j of [-1,1]){
       pos.push((.11+k*k*.23)*Math.cos(a)+w*j,k*h-.09,(.11+k*k*.23)*Math.sin(a)-w*j*.7);
       light.push(k+.44);uv.push(3,k);
      }
     }
     for(let n=b;n<b+6;n+=2)ix.push(n,n+1,n+2,n+1,n+3,n+2);
    }
  }
  const base=new T.BufferGeometry();base.setAttribute('position',attr(pos,3));base.setAttribute('bright',attr(light,1));base.setAttribute('uv',attr(uv,2));base.setIndex(ix);return base;
 }
 const blades=template(true),spray=template(false);

 const tiles:T.Mesh[]=[];
 const grassCache=new Map<number,T.Mesh>();
 const crownDetails:T.Mesh[]=[];
 const cores:{center:T.Vector3,w:number,h:number,color:T.Color}[]=[];
 function meadowTile(i:number,j:number){
  const gradients:number[]=[],orig:number[]=[],col:number[]=[],box=new T.Box3();
  const random=rng(Math.imul(i+133,374761393)^Math.imul(j+161,668265263));
  const warm=t.sceneId==='wild_B',wet=t.sceneId==='wild_C';
  for(let n=0;n<515;n++){
   const x=(j+random())*4,y=(i+random())*4;
   if(dense&&(x<t.minX||x>t.maxX||y<t.minY||y>t.maxY))continue;
   if(Math.abs(x)>499.98||Math.abs(y)>499.98||(t.station&&yardDistance(x,y)<.65))continue;
   const z=sampleTerrainHeight(t,x,y),slope=sampleTerrainSlopeDeg(t,x,y);
   const patch=.95+.16*Math.sin(x*1.44+Math.sin(y*1.3))+.13*Math.cos(y*1.81-x)+.07*Math.sin(x*.37-y*.34);
   const h=(warm?.295:wet?.415:.36)*patch*(.62+.78*random())*Math.max(.18,1-slope/52);
   const v=(.76+random()*.45)*(.83+.16*patch)/255,dry=random()**4;
   // Bend the root plane with the local height gradient on sloping cells.
   const dx=(sampleTerrainHeight(t,x+.09,y)-sampleTerrainHeight(t,x-.09,y))/.18;
   const dy=(sampleTerrainHeight(t,x,y+.09)-sampleTerrainHeight(t,x,y-.09))/.18;
   const angle=random()*tau;
   orig.push(x,z-.009,-y,h);
   col.push(((warm?152:wet?90:119)+dry*47)*v,(wet?143:155+dry*15)*v,(warm?66:82)*v,angle);
   gradients.push(dx,-dy);
   box.expandByPoint(new V(x,z,-y));
  }
  const o=plant(blades,orig,col,grass,box.expandByScalar(1.6));
  o.geometry.setAttribute('gradient',new T.InstancedBufferAttribute(new Float32Array(gradients),2));
  return o;
 }
 function streamGrass(camera:T.Camera){
   const i=Math.floor(-camera.position.z/4),j=Math.floor(camera.position.x/4);
   const wanted=new Set<number>();
   if(Math.abs(camera.position.y-sampleTerrainHeight(t,camera.position.x,-camera.position.z))<39)
   for(let u=i-10;u<=i+10;u++)for(let v=j-10;v<=j+10;v++){
     if(dense&&(u< -13||u>12||v< -14||v>13))continue;
     if(u< -125||u>=125||v< -125||v>=125)continue;
     const k=(u+125)*250+v+125;
     if(Math.hypot(camera.position.x-v*4-2,-camera.position.z-u*4-2)>40)continue;
     wanted.add(k);
     if(!grassCache.has(k))grassCache.set(k,meadowTile(u,v));
   }
   for(const [k,o] of grassCache)if(!wanted.has(k)){group.remove(o);o.geometry.dispose();grassCache.delete(k)}
 }
 if(!large&&!dense){

 const random=rng(874801);
 for(let i=0;i<26;i++)for(let j=0;j<27;j++){
  const orig:number[]=[],col:number[]=[],box=new T.Box3();
  for(let n=0;n<524;n++){
   const x=-53+(j+random())*4,y=-52+(i+random())*4;
   if(x>53)continue;
   const k=(Math.round(2*(x+53))+213*Math.round(2*(y+52)))*4;
   const z=sampleTerrainHeight(t,x,y),p=new V(x,z,-y);
   box.expandByPoint(p);
   const patch=.91+.15*Math.sin(x*2.44+Math.sin(y*3.3))+.10*Math.cos(y*2.1-x);
   const h=Math.max(.16,Math.min(.56,meadow[k]/255))*patch*(.52+.77*random());
   const v=(.76+random()*.41)*(.91+.1*patch)/255,dry=random()**5;
   orig.push(x,z-.012,-y,h);col.push((meadow[k+1]*.82+dry*49)*v,(meadow[k+2]*.96+dry*14)*v,meadow[k+3]*.83*v,tau*random());
  }
  tiles.push(plant(blades,orig,col,grass,box.expandByScalar(1.4)));
 }
 }
 const pos:number[]=[],pig:number[]=[],uv:number[]=[],ix:number[]=[];
 function limb(a:T.Vector3,b:T.Vector3,r:number,s:number,id:number,n=7){
  const dir=b.clone().sub(a).normalize(),v=new V(0,0,1).cross(dir).normalize(),u=dir.clone().cross(v),k=pos.length/3;
  for(let i=0;i<=n;i++){
   const angle=i*tau/n,N=v.clone().multiplyScalar(Math.cos(angle)).addScaledVector(u,Math.sin(angle));
   const intensity=(.71+.31*Math.max(-.12,N.x*.67+N.z*.50+N.y*.55))*(1+.09*Math.sin(13*angle+id));
   for(const [p,w] of [[a,r],[b,s]] as const){
     const q=p.clone().addScaledVector(N,w);
     pos.push(q.x,q.y,q.z);uv.push(i/n,q.y);pig.push(.51*intensity,.42*intensity,.35*intensity,id);
   }
   const j=k+2*i;if(i<n)ix.push(j,j+1,j+2,j+2,j+1,j+3);
  }
 }
 // Read-only projection, one model per bound tree. No obstacle or planner writes.
 const conifers=restored?addHighlandsConifers(group,t.obstacles,audit):
   dense?addHighlandsConifers(group,forest!.trees.map(tr=>{
     const prototype=([3,4,5] as const)[Math.floor(tr.id/3)%3];
     const crownScale=tr.radius/(prototype===3?1.94:prototype===4?1.58:2.16);
     return {kind:'trees' as const,x:tr.x,y:tr.y,z:tr.z,forestId:tr.id,treePrototype:prototype,
       yaw:Math.atan2(tr.crownY-tr.y,tr.crownX-tr.x),scale:tr.height/(prototype===4?8.6:7.6),
       crownScale,stemScale:tr.stem/(.22*crownScale)};
   }),audit,true):null;
 if(conifers)matsExtra.push(...conifers.materials);
 if(!restored&&!dense)for(const tr of trees){
  const {x,y,z,height:h,id,radius:R,stem:r}=tr,rand=rng(65027*id),base=new V(x,z,-y);
  const orig:number[]=[],col:number[]=[],ids:number[]=[],box=new T.Box3();
  const off=new V(tr.crownX-x,0,y-tr.crownY).clampLength(0,R*.45);
  const spine=(f:number)=>base.clone().add(new V(0,h*f,0)).addScaledVector(off,Math.max(0,f-.23));
  const footY=Math.min(z,...[0,1,2,3,4,5,6,7].map(k=>sampleTerrainHeight(t,x+r*1.3*Math.cos(k*.7854),y+r*1.3*Math.sin(k*.7854))));
  const bottom=base.clone();bottom.y=footY-.08;
  const knee=spine(.067),fork=spine(.25);
  limb(bottom,knee,1.32*r,r,id,15);limb(knee,fork,r,r*.88,id,15);
  limb(fork,spine(.60),r*.88,r*.46,id,15);limb(spine(.60),spine(.93),r*.46,.018,id,12);
  const fir='fir' in tr && tr.fir;
  const n=Math.round((large?15:10)+R*4),phase=rand()*tau;
  for(let i=0;i<n;i++){
   const f=(i+rand()*.64)/n,a=phase+2.39996*i+rand()*.42;
   const extent=tr.profile[Math.floor((a/tau+.5)%1*12)]*R;
   const spread=extent*(.56+.24*rand())*(fir?1-.88*f:Math.sqrt(1-(f-.30)**2*1.58));
   const H=fir?.27+.69*f:.37+.56*f,start=spine(fir?.23+.65*f:.25+.49*f),end=spine(H).add(new V(Math.cos(a)*spread,0,-Math.sin(a)*spread));
   const mid=start.clone().lerp(end,.55).add(new V((rand()-.5)*r,-h*.038,(rand()-.5)*r));
   limb(start,mid,r*(.26-.16*f),r*.108,id);limb(mid,end,r*.108,.009,id);
   const tint=.75+.36*f+.19*rand()+.10*Math.cos(a+.6);
   const rad=(.26+rand()*.14)*extent*(fir?1-.5*f:1),vert=(.12+rand()*.08)*h*(fir?.47:1);
   if(large)cores.push({center:end.clone().lerp(mid,.20),w:rad*1.08,h:vert*.83,color:new T.Color().setRGB((tr.color[0]+8)*tint/255,(tr.color[1]+12)*tint/255,tr.color[2]*tint/255,T.SRGBColorSpace)});
   const count=8+Math.round(R*R*54/n);
   for(let k=0;k<count;k++){
    const l=rand()*tau,v=rand()*2-1,rho=Math.sqrt(1-v*v)*Math.sqrt(rand());
    const center=end.clone().add(new V(Math.cos(l)*rad*rho,v*vert,Math.sin(l)*rad*rho));
    // Keep the outer sprays inside the height envelope, including leaf tips.
    if(center.y>z+h-.22)center.y=z+h-.22-.34*rand();
    if(h>4)center.y=Math.max(center.y,z+1.3);
    box.expandByPoint(center);
    const strength=tint*(.74+.38*rand()+.23*v)/255,scale=(.63+.53*rand())*Math.min(1.55,.57+R*.31);
    orig.push(center.x,center.y,center.z,scale);ids.push(id);
    col.push((tr.color[0]+rand()*24)*strength,(tr.color[1]+16)*strength,(tr.color[2]-9)*strength,rand()*tau);
    if(!large&&k%3===0)limb(end,center,.012,.002,id,4);
   }
  }
  const o=plant(spray,orig,col,leaf,box.expandByScalar(1.4),ids);o.name=tr.label;o.userData.forestId=id;
  if(large)crownDetails.push(o);
 }
 if(large&&!restored){
   // A permanent opaque crown below each spray retains its silhouette at range.
   const hull=new T.IcosahedronGeometry(1,1);
   const hp=hull.getAttribute('position'),values:number[]=[];
   for(let i=0;i<hp.count;i++){
     const x=hp.getX(i),y=hp.getY(i),z=hp.getZ(i);
     const k=.95+.17*Math.sin(x*26+y*81-z*14);
     hp.setXYZ(i,x*k,y*k,z*k);
     const l=.86+.12*y+.12*Math.cos(32*y+6*z);
     values.push(l,l,l);
   }
   hull.setAttribute('color',attr(values,3));
   const m=new T.MeshBasicMaterial({vertexColors:true,toneMapped:false});
   const crowns=new T.InstancedMesh(hull,m,cores.length);
   const obj=new T.Object3D();
   cores.forEach(({center,w,h,color},i)=>{
     obj.position.copy(center);obj.scale.set(w*1.04,h*.89,w*1.04);obj.rotation.set(.24*Math.sin(i),i*.731,.21*Math.cos(i));
     obj.updateMatrix();crowns.setMatrixAt(i,obj.matrix);crowns.setColorAt(i,color.multiplyScalar(1.38));
   });
   crowns.castShadow=true;crowns.receiveShadow=true;group.add(crowns);
   matsExtra.push(m);
 }
 const stone=new T.DodecahedronGeometry(1,1);
 if(!large)for(const o of t.obstacles.filter(o=>o.kind==='rocks')){
  const g=stone.getAttribute('position'),n=stone.getAttribute('normal'),r=o.radius,rz=Math.min(r*1.15,(o.zRange?o.zRange[1]-o.zRange[0]:r)*.75);
  for(let i=0;i<g.count;i++){
   const x=g.getX(i),y=g.getY(i),z=g.getZ(i),v=.92+.13*Math.sin(5*x+z*7+o.x+y*4),b=.36+.14*n.getY(i)+.12*n.getX(i);
   ix.push(pos.length/3);pos.push(o.x+r*x*v*.9,o.z+y*rz*v,-o.y+r*z*v*.89);
   pig.push(b,b*.97,b*.9,0);uv.push(0,0);
  }
 }
 stone.dispose();
 const bark=new T.BufferGeometry();bark.setAttribute('position',attr(pos,3));bark.setAttribute('pigment',attr(pig,4));bark.setAttribute('uv',attr(uv,2));bark.setIndex(ix);
 if(!restored)group.add(new T.Mesh(bark,wood));else bark.dispose();
 parent.add(group);group.userData.audit=audit;
 return {
  treeCount:trees.length,
  get cover(){return grassCache.size},
  update(camera:T.Camera,sec:number,x:number|undefined,z:number|undefined,thermal:boolean){
   if(large||dense){
     streamGrass(camera);
     conifers?.update(camera);
     for(const o of crownDetails){
       const b=o.geometry.boundingSphere!;
       o.visible=camera.position.distanceToSquared(b.center)<(84+b.radius)**2;
     }
   }
   time.value=sec;group.visible=!thermal;foot.value.set(x??999,z??999);
   ground.forEach((o,i)=>o.material=thermal?original[i]:soil);
   for(const tile of tiles){const b=tile.geometry.boundingSphere!;tile.visible=b.center.distanceTo(camera.position)<21+b.radius;}
  },
  dispose(){group.traverse((o:any)=>{o.geometry?.dispose();if(o.isInstancedMesh)o.dispose()});for(const m of [...mats,...matsExtra])m.dispose();skyMat.dispose();field.dispose();shadows.dispose();}
 };
}
