import * as THREE from 'three';
import type { TerrainData } from './types';
import { sampleTerrainHeight } from './terrainLoader';

// Bilinear interpolation differs from an inscribed triangle by at most
// |h00 - h10 - h01 + h11| / (4 n^2). Retain original samples even at mask edges.
export const displayToleranceM = 0.002;
export function divisions(t: TerrainData, j: number) {
  const a=t.heights, w=t.cols;
  return Math.max(1, Math.ceil(Math.sqrt(Math.abs(a[j]-a[j+1]-a[j+w]+a[j+w+1])/(4*displayToleranceM))));
}
export function displayHeight(t: TerrainData,x:number,y:number) {
  const u=Math.min(t.cols-1.0001,Math.max(0,(x-t.minX)/t.stepX));
  const v=Math.min(t.rows-1.0001,Math.max(0,(y-t.minY)/t.stepY));
  const c=Math.floor(u), r=Math.floor(v), j=r*t.cols+c, h=t.heights;
  const n=divisions(t,j), a=((u-c)*n)%1, b=((v-r)*n)%1;
  const twist=h[j]-h[j+1]-h[j+t.cols]+h[j+t.cols+1];
  return sampleTerrainHeight(t,x,y)+(Math.min(a,b)-a*b)*twist/(n*n);
}
export function refineGrid(t:TerrainData, source:THREE.PlaneGeometry) {
  const w=t.cols,h=t.rows, levels=new Uint16Array(w*h);
  for(let r=0;r<h-1;r++)for(let c=0;c<w-1;c++)levels[r*w+c]=divisions(t,r*w+c);
  const coords:number[]=[], tex:number[]=[], ao:number[]=[], slope:number[]=[], indices:number[]=[];
  const shared = new Map<number,number>();
  const ao0=source.getAttribute('aContactAo');
  for(let r=0;r<h-1;r++)for(let c=0;c<w-1;c++){
    const j=r*w+c,n=levels[j], base=(h-1-r)*w+c;
    function vertex(a:number,b:number,forced?:number){
      const key=Math.round((c+a)*10000)*3000000+Math.round((r+b)*10000);
      const common=a===0||a===1||b===0||b===1;
      if(common && shared.has(key))return shared.get(key)!;
      const x=t.minX+(c+a)*t.stepX,y=t.minY+(r+b)*t.stepY;
      const id=ao.length;
      if(common)shared.set(key,id);
      coords.push(x-(t.minX+t.maxX)*.5,forced??sampleTerrainHeight(t,Math.min(x,t.maxX-t.stepX*.0001),Math.min(y,t.maxY-t.stepY*.0001)),(t.minY+t.maxY)*.5-y);
      // At outer edges sampling normally clamps inward. Preserve exact raw heights.
      if(forced===undefined&&(x>=t.maxX||y>=t.maxY)){
        const v=t.heights;
        coords[coords.length-2]=((1-a)*v[j]+a*v[j+1])*(1-b)+((1-a)*v[j+w]+a*v[j+w+1])*b;
      }
      tex.push((c+a)/(w-1),(r+b)/(h-1));
      ao.push(((1-a)*ao0.getX(base)+a*ao0.getX(base+1))*(1-b)+((1-a)*ao0.getX(base-w)+a*ao0.getX(base-w+1))*b);
      const s=t.slopesDeg;
      slope.push(((1-a)*s[j]+a*s[j+1])*(1-b)+((1-a)*s[j+w]+a*s[j+w+1])*b);
      return id;
    }
    const ids:number[]=[];
    for(let y=0;y<=n;y++)for(let x=0;x<=n;x++)ids.push(vertex(x/n,y/n));
    // Insert all knots from the adjacent cell along the common edge.
    const face=(a:number,b:number,d:number,extras1:number[],extras2:number[])=>{
      if(!extras1.length&&!extras2.length){indices.push(a,b,d);return;}
      const loop=[a,...extras1,b,...extras2,d];
      const mid=coords.length/3;
      for(const arr of [coords,tex,ao,slope]){
        const size=arr===coords?3:arr===tex?2:1;
        for(let k=0;k<size;k++)arr.push((arr[a*size+k]+arr[b*size+k]+arr[d*size+k])/3);
      }
      for(let k=0;k<loop.length;k++)indices.push(loop[k],loop[(k+1)%loop.length],mid);
    };
    const extra=(i:number,m:number,side:number)=>{
      const list:number[]=[];
      if(!m||m===n)return list;
      for(let k=Math.floor(i*m/n)+1;k*n<(i+1)*m;k++){
        list.push(side<2?vertex(k/m,side):vertex(side-2,k/m));
      }
      return list;
    };
    const none:number[]=[];
    for(let y=0;y<n;y++)for(let x=0;x<n;x++){
      const i=y*(n+1)+x;
      face(ids[i],ids[i+1],ids[i+n+2],y===0&&r?extra(x,levels[j-w],0):none,x===n-1?extra(y,levels[j+1],3):none);
      face(ids[i+n+2],ids[i+n+1],ids[i],y===n-1?extra(x,levels[j+w],1).reverse():none,x===0&&c?extra(y,levels[j-1],2).reverse():none);
    }
  }
  source.dispose();
  const g=new THREE.BufferGeometry();
  g.setAttribute('position',new THREE.Float32BufferAttribute(coords,3));
  g.setAttribute('uv',new THREE.Float32BufferAttribute(tex,2));
  g.setAttribute('aContactAo',new THREE.Float32BufferAttribute(ao,1));
  g.setAttribute('aSlopeDeg',new THREE.Float32BufferAttribute(slope,1));
  g.setIndex(indices);
  return g;
}

// Sample the real sole in the ankle frame. Its orientation changes with the knee.
export function soleHull(meshes:THREE.BufferGeometry[]) {
  const points:number[][]=[];
  for(let k=0;k<192;k++){
    const z=1-(2*k+1)/192, radius=Math.sqrt(1-z*z);
    const x=radius*Math.cos(k*2.39996323),y=radius*Math.sin(k*2.39996323);
    let best=-Infinity, winner:number[]=[];
    meshes.forEach((mesh,index)=>{
      const p=mesh.getAttribute('position');
      for(let j=0;j<p.count;j++){
        const a=p.getX(j),b=p.getY(j),c=p.getZ(j)+(index===0?0:.213);
        const d=x*a+y*b+z*c;
        if(d>best){winner=[a,b,c];best=d;}
      }
    });
    points.push(winner);
  }
  return points;
}
export function terrainGait(t:TerrainData,anchor:THREE.Object3D,body:THREE.Group,
  legs:{thigh:THREE.Group;calf:THREE.Group;phaseOffset:number}[],
  soles:number[][][],speed:number,time:number) {
  anchor.updateMatrixWorld(true);
  const m=anchor.matrixWorld.elements;
  const moving=speed>.05;
  const phase=time*12.5;
  const reach=moving?Math.min(.086,speed*.061):0;
  function groundGap(x:number,y:number,z:number) {
    const X=m[12]+m[0]*x-m[8]*y+m[4]*z;
    const Y=-(m[14]+m[2]*x-m[10]*y+m[6]*z);
    return m[13]+m[1]*x-m[9]*y+m[5]*z-sampleTerrainHeight(t,X,Y);
  }
  let height=.288+(moving?.006*Math.sin(2*phase):0);
  // Apply the chassis clearance correction before solving the four legs.
  let clearance=1;
  for(let x=-.2;x<.35;x+=.02)for(let y=-.1;y<.11;y+=.04){
    clearance=Math.min(clearance,groundGap(x,y,height-.097));
  }
  height+=Math.max(0,.008-clearance);
  for(let pass=0;pass<6;pass++){
  let worst=1;
  body.position.z=height;
  for(let i=0;i<4;i++){
    const leg=legs[i], angle=phase+leg.phaseOffset;
    const desired=-reach*Math.cos(angle);
    const lift=moving?.054*Math.max(0,Math.sin(angle)):0;
    const hx=i<2?.1934:-.1934,hy=i%2===0?.142:-.142;
    let score=Infinity, chosenGap=0;
    // Search feasible support positions along the sagittal plane when the shin
    // meets an up-step before the sole. Segment lengths and hip pivots are fixed.
    for(const offset of [0,.024,-.024,.052,-.052,.083,-.083,.116,-.116,.15,-.15,.19,-.19]){
      const slide=desired+offset;
      if(Math.abs(slide)>.185)continue;
      const cap=Math.sqrt(.425*.425-slide*slide);
      let ext=.265-lift;
      for(let iter=0;iter<9;iter++){
        const bend=Math.acos(Math.min(1,Math.hypot(slide,ext)/.426));
        const upper=bend-Math.atan2(slide,ext), lower=-2*bend;
        const cs=Math.cos(upper+lower),sn=Math.sin(upper+lower);
        let gap=Infinity,shin=Infinity;
        for(const [a,b,c] of soles[i%2]){
          gap=Math.min(gap,groundGap(hx+slide+cs*a+sn*c,hy+b,height-ext-sn*a+cs*c));
        }
        const change=gap-lift-.0027;
        if(Math.abs(change)>.0001&&iter<8){
          const trial=Math.min(cap,Math.max(.105,ext+change));
          if(Math.abs(trial-ext)>.00003){ext=trial;continue;}
        }
        for(const [a,b,c] of soles[2+i%2]){
          shin=Math.min(shin,groundGap(hx+slide+cs*a+sn*c,hy+b,height-ext-sn*a+cs*c));
        }
        const cost=Math.abs(change)+.035*Math.abs(offset)+100*Math.max(0,.0025-Math.min(shin,gap));
        if(cost<score){
          score=cost;chosenGap=Math.min(shin,gap);
          leg.thigh.rotation.y=upper;
          leg.calf.rotation.y=lower;
        }
        break;
      }
      if(score<.0002)break;
    }
    worst=Math.min(worst,chosenGap);
  }
  if(worst>=.002)break;
  height+=Math.min(.028,.005-worst);
  }
}
export function shinHull(mesh:THREE.BufferGeometry) {
  const p=mesh.getAttribute('position'), out:number[][]=[];
  // Extremal vertices in 1 cm slices retain the curved shaft profile.
  for(let s=-23;s<=3;s++){
    for(let k=0;k<12;k++){
      const dx=Math.cos(k*Math.PI/6),dy=Math.sin(k*Math.PI/6);
      let best=-Infinity, index=-1;
      for(let j=0;j<p.count;j++){
        if(Math.floor(p.getZ(j)*100)!==s)continue;
        const d=p.getX(j)*dx+p.getY(j)*dy;
        if(d>best){index=j;best=d;}
      }
      if(index>=0)out.push([p.getX(index),p.getY(index),p.getZ(index)+.213]);
    }
  }
  return out;
}

// Immutable surfel records on the GPU. Only the index stream changes with view direction.
export function indirectSurfels(geo:THREE.InstancedBufferGeometry){
  const n=geo.instanceCount, data=new Float32Array(2048*Math.ceil(n/512)*4);
  const centers=geo.getAttribute('aCenter').array;
  const index=new THREE.InstancedBufferAttribute(new Float32Array(n),1);
  index.setUsage(THREE.DynamicDrawUsage);
  for(let k=0;k<n;k++)index.array[k]=k;
  geo.setAttribute('aRecord',index);
  for(const [name,offset] of [['aCenter',0],['aSemantic',3],['aAxisU',4],['aAxisV',8],['aColorOpacity',12]] as const){
    const a=geo.getAttribute(name);
    for(let i=0;i<n;i++)for(let d=0;d<a.itemSize;d++)data[16*i+offset+d]=a.array[i*a.itemSize+d];
  }
  const texture=new THREE.DataTexture(data,2048,data.length/8192,THREE.RGBAFormat,THREE.FloatType);
  texture.needsUpdate=true;
  const keys=new Uint16Array(n),counts=new Uint32Array(16384),forward=new THREE.Vector3(),last=new THREE.Vector3();
  let radius=1;
  for(let j=0;j<n*3;j+=3)radius=Math.max(radius,Math.hypot(centers[j],centers[j+1],centers[j+2]));
  const scale=8191/radius;
  return {texture,sort(camera:THREE.Camera){
    camera.getWorldDirection(forward);
    if(last.equals(forward))return;
    last.copy(forward);
    const {x,y,z}=forward;
    counts.fill(0);
    for(let i=0,j=0;i<n;i++,j+=3){
      const k=Math.round(8192-(x*centers[j]+y*centers[j+1]+z*centers[j+2])*scale);
      keys[i]=k;counts[k]++;
    }
    for(let k=0,sum=0;k<counts.length;k++){
      const count=counts[k];counts[k]=sum;sum+=count;
    }
    for(let i=0;i<n;i++)index.array[counts[keys[i]]++]=i;
    index.needsUpdate=true;
  }};
}

// Spatially bound only terrain draw calls. The mixed surfel batch is never culled.
export function terrainTiles(full:THREE.BufferGeometry) {
  const pos=full.getAttribute('position'),idx=full.index!;
  const groups=new Map<string,number[]>();
  for(let i=0;i<idx.count;i+=3){
    const v=idx.getX(i);
    const key=Math.floor(pos.getX(v)/10)+','+Math.floor(pos.getZ(v)/10);
    let list=groups.get(key);
    if(!list)groups.set(key,list=[]);
    list.push(v,idx.getX(i+1),idx.getX(i+2));
  }
  const point=new THREE.Vector3();
  return [...groups.values()].map(list=>{
    const tile=new THREE.BufferGeometry();
    for(const [k,a] of Object.entries(full.attributes))tile.setAttribute(k,a);
    tile.setIndex(list);
    const box=new THREE.Box3();
    for(const i of list)box.expandByPoint(point.fromBufferAttribute(pos,i));
    tile.boundingBox=box;
    tile.boundingSphere=box.getBoundingSphere(new THREE.Sphere());
    return tile;
  });
}
