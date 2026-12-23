import type { TrenchSupportPatch } from './trenchPhysics';

export interface KosmoGround {
  minX: number; minY: number; cols: number; rows: number;
  triangles: Float32Array;
  buckets: number[][];
  routeCells?: Uint8Array;
  mm: Int16Array;
  clearance: Uint8Array;
}

const VOID = -32768;
const SCALE = 20;

export function groundIndex(g: KosmoGround, x: number, y: number): number {
  const i = Math.round((x-g.minX)*SCALE), j = Math.round((y-g.minY)*SCALE);
  return i < 0 || i >= g.cols || j < 0 || j >= g.rows ? -1 : j*g.cols+i;
}

// Half-metre spatial buckets keep point/triangle intersection local.
function indexFaces(f:Float32Array, minX:number, minY:number, cols:number, rows:number) {
  if(!f.length || f.length%9) throw Error('Invalid V4 ground triangles');
  const buckets:number[][]=Array.from({length:cols*rows},()=>[]);
  for(let i=0;i<f.length;i+=9){
    const left=Math.floor(2*(Math.min(f[i],f[i+3],f[i+6])-minX));
    const right=Math.floor(2*(Math.max(f[i],f[i+3],f[i+6])-minX));
    const bottom=Math.floor(2*(Math.min(f[i+1],f[i+4],f[i+7])-minY));
    const top=Math.floor(2*(Math.max(f[i+1],f[i+4],f[i+7])-minY));
    for(let y=Math.max(0,bottom);y<=Math.min(rows-1,top);y++)
      for(let x=Math.max(0,left);x<=Math.min(cols-1,right);x++) buckets[y*cols+x].push(i);
  }
  return buckets;
}

export function surfaceZ(g:KosmoGround,x:number,y:number):number {
  const k=groundIndex(g,x,y);
  if(k<0 || g.mm[k]===VOID) return NaN;
  const col=Math.max(0,Math.floor((x-g.minX)*2));
  const row=Math.max(0,Math.floor((y-g.minY)*2));
  const bucket=g.buckets[row*((g.cols-1)/10+1)+col];
  const f=g.triangles;
  let z=-Infinity;
  for(const i of bucket){
    const dx=x-f[i], dy=y-f[i+1];
    const ax=f[i+3]-f[i], ay=f[i+4]-f[i+1], bx=f[i+6]-f[i], by=f[i+7]-f[i+1];
    const det=ax*by-ay*bx;
    const u=dx*by-dy*bx, v=ax*dy-ay*dx;
    if(u<0 || v<0 || u+v>det) continue;
    z=Math.max(z,f[i+2]+((f[i+5]-f[i+2])*u+(f[i+8]-f[i+2])*v)/det);
  }
  return Number.isFinite(z) ? z : groundZ(g,x,y);
}

// Never interpolate from a deck over a void, or turn a kerb into a ramp.
export function groundZ(g: KosmoGround, x: number, y: number): number {
  const u = (x-g.minX)*SCALE, v = (y-g.minY)*SCALE;
  const i = Math.floor(u), j = Math.floor(v);
  const { mm, cols, rows } = g;
  if (u<0 || v<0 || u>cols-1 || v>rows-1) return NaN;
  const k = j*cols+i;
  const a=mm[k], b=mm[k+1], c=mm[k+cols], d=mm[k+cols+1];
  if (i===cols-1 || j===rows-1 || Math.min(a,b,c,d)===VOID ||
      Math.max(a,b,c,d)-Math.min(a,b,c,d)>35) {
    const z=mm[Math.round(v)*cols+Math.round(u)];
    return z===VOID ? NaN : z/1000;
  }
  const tx=u-i, ty=v-j;
  return ((a+(b-a)*tx)*(1-ty)+(c+(d-c)*tx)*ty)/1000;
}

// Estimate inclination on the local face only. Discrete steps are tested
// separately against the physical climb limit, not as continuous slopes.
export function groundNormal(g: KosmoGround, x: number, y: number): [number,number,number] {
  const k=groundIndex(g,x,y), z=g.mm[k];
  if (k<0 || z===VOID) return [0,0,1];
  const dx=k%g.cols;
  const grad=(l:number,r:number) => {
    const a=g.mm[l], b=g.mm[r];
    const left=Math.abs(a-z)<=35, right=Math.abs(b-z)<=35;
    return left && right ? (a-b)/100 : left ? (a-z)/50 : right ? (z-b)/50 : 0;
  };
  const nx=grad(dx?k-1:-1,dx<g.cols-1?k+1:-1), ny=grad(k-g.cols,k+g.cols);
  const norm=Math.hypot(nx,ny,1);
  return [nx/norm,ny/norm,1/norm];
}

export async function loadKosmoGround(base:string, grid:{
  minX:number; minY:number; cols:number; rows:number; stepX:number; stepY:number;
}, patch:TrenchSupportPatch, heights:Float32Array, slopes:Float32Array, mask:Uint8Array, climb:number) {
  const response=await fetch(base+'trench_candidate/ground-v4-mm.bin');
  if (!response.ok) throw Error('Missing V4 ground samples');
  const mm=new Int16Array(await response.arrayBuffer());
  const { minX,minY }=grid;
  const cols=(grid.cols-1)*10+1, rows=(grid.rows-1)*10+1;
  if (grid.stepX!==.5 || grid.stepY!==.5 || mm.length!==rows*cols)
    throw Error('V4 ground grid mismatch');
  const clearance=new Uint8Array(mm.length).fill(255);
  const faces=await fetch(base+'trench_candidate/ground-v4-triangles.bin');
  if(!faces.ok) throw Error('Missing V4 ground triangles');
  const triangles=new Float32Array(await faces.arrayBuffer());
  const buckets=indexFaces(triangles,minX,minY,grid.cols,grid.rows);
  const g:KosmoGround={minX,minY,cols,rows,mm,clearance,triangles,buckets};
  // Distance to holes and abrupt edges in centimetres. The detailed trench
  // patch keeps its own layer-aware guard and under-deck floor.
  for(let k=0;k<mm.length;k++){
    const z=mm[k];
    if(z===VOID || z < (patch.groundRefZ-.55)*1000) clearance[k]=0;
    if(k%cols && Math.abs(z-mm[k-1])>climb*1000) clearance[k]=clearance[k-1]=0;
    if(k>=cols && Math.abs(z-mm[k-cols])>climb*1000) clearance[k]=clearance[k-cols]=0;
  }
  for(const dir of [1,-1]){
    for(let k=dir===1?0:mm.length-1; k>=0 && k<mm.length; k+=dir){
      const x=k%cols, prev=k-dir*cols;
      let d=clearance[k];
      if(dir===1?x>0:x<cols-1) d=Math.min(d,clearance[k-dir]+5);
      if(prev>=0 && prev<mm.length){
        d=Math.min(d,clearance[prev]+5);
        if(x) d=Math.min(d,clearance[prev-1]+7);
        if(x<cols-1) d=Math.min(d,clearance[prev+1]+7);
      }
      clearance[k]=d;
    }
  }
  for(let k=0;k<heights.length;k++){
    const x=minX+(k%grid.cols)*.5, y=minY+Math.floor(k/grid.cols)*.5;
    const z=groundZ(g,x,y);
    if(!Number.isFinite(z)) continue;
    heights[k]=z;
    slopes[k]=Math.acos(groundNormal(g,x,y)[2])*180/Math.PI;
  }
  // Repair isolated gaps only between two originally valid neighbours.
  // Require all 25 walk samples on the half-metre cell to agree with the mesh.
  const res=await fetch(base+'walk.bin');
  if (!res.ok) throw Error('Missing Kosmo walk mask');
  const walk=new Uint8Array(await res.arrayBuffer());
  if(walk.length!==960*1340) throw Error('Invalid Kosmo walk mask');
  const old=mask.slice();
  for(let k=grid.cols;k<old.length-grid.cols;k++){
    const col=k%grid.cols, row=Math.floor(k/grid.cols);
    if(!col || col===grid.cols-1 || old[k] ||
        !((old[k-1] && old[k+1]) || (old[k-grid.cols] && old[k+grid.cols]))) continue;
    const x=minX+col*.5, y=minY+row*.5;
    let consistent=true;
    for(let a=-2;a<=2;a++) for(let b=-2;b<=2;b++){
      const z=walk[(Math.round((y+50)*10)+b)*960+Math.round((x+56)*10)+a];
      const idx=groundIndex(g,x+a*.1,y+b*.1);
      if(!z || clearance[idx]<35 || Math.abs(mm[idx]-(z-110)*10)>35) consistent=false;
    }
    if(consistent) mask[k]=1;
  }
  const p=patch.grid;
  for(let k=0;k<patch.surfaceClass.length;k++){
    const x=p.minX+k%p.cols*p.stepM, y=p.minY+Math.floor(k/p.cols)*p.stepM;
    const z=groundZ(g,x,y), cls=patch.surfaceClass[k];
    if(!Number.isFinite(z) || cls===0 || cls===5) continue;
    patch.topSupportZ[k]=z;
    if(cls===2) patch.upperDeckZ[k]=z;
    if(cls===3) patch.bottomZ[k]=z;
    if(cls===4) patch.wallTopZ[k]=z;
    [patch.normalX[k],patch.normalY[k],patch.normalZ[k]]=groundNormal(g,x,y);
  }
  return g;
}
