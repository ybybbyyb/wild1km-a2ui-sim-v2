// Rebuild with node build-kosmo-ground.cjs from desktop/code.
// Registered V4 Z-up positions. The 5 cm grid shares its origin with grid.bin.
const fs = require('node:fs');
const crypto = require('node:crypto');
const dir = 'public/assets/indoor-scans/indoor_kosmo1124/';
const buf = fs.readFileSync(dir + 'solid_trench_candidate.glb');
const hash = crypto.createHash('sha256').update(buf).digest('hex');
if(hash!=='dc28fd79b807e9005738b8ff0f67d33807980dd30d83538203cde302f09d5bac')
  throw Error('Review layer selection for the new mesh before rebuilding');
const n = buf.readUInt32LE(12);
const j = JSON.parse(buf.subarray(20, 20+n));
const grid = require('./'+dir+'meta.json').grid;
const patch = require('./'+dir+'trench_candidate/support_patch.json').grid;
const raw = fs.readFileSync(dir+'trench_candidate/support_patch.bin');
const count = patch.rows*patch.cols;
const walk = fs.readFileSync(dir+'walk.bin');
const cols = (grid.cols-1)*10+1, rows = (grid.rows-1)*10+1;
const size = rows*cols;
const ground = new Float32Array(size).fill(-Infinity);
const channel = new Float32Array(size).fill(-Infinity);
const covers = new Float32Array(size).fill(-Infinity);
const other = null;
const triangles=[];
function data(index) {
  const a = j.accessors[index], view = j.bufferViews[a.bufferView];
  if (view.byteStride || a.sparse) throw Error('Expected packed V4 accessors');
  const T = {5123:Uint16Array,5125:Uint32Array,5126:Float32Array}[a.componentType];
  return new T(buf.buffer,buf.byteOffset+28+n+(view.byteOffset||0)+(a.byteOffset||0),
    a.count*(a.type==='VEC3'?3:1));
}
for (const node of j.nodes) {
  if (node.matrix?.some((v,i)=>v!==Number(i%5===0)) || node.rotation || node.scale || node.translation) throw Error('Expected registered V4 coordinates');
  const layer = /^Solid_0[12]_/.test(node.name) ? ground :
    /^Solid_03_/.test(node.name) ? channel : other;
  for (const q of j.meshes[node.mesh].primitives) {
    const v = data(q.attributes.POSITION), r = data(q.indices);
    for (let i=0; i<r.length; i+=3) {
      const l=r[i]*3,m=r[i+1]*3,k=r[i+2]*3;
      const x=v[l], y=v[l+1], z=v[l+2];
      if (Math.min(z,v[m+2],v[k+2])>0.65) continue;
      const a=v[m]-x,b=v[m+1]-y,c=v[k]-x,d=v[k+1]-y,det=a*d-b*c;
      if (det<=1e-10) continue; // exclude undersides
      const x0=Math.max(0,Math.ceil((Math.min(x,v[m],v[k])-grid.minX)*20));
      const x1=Math.min(cols-1,Math.floor((Math.max(x,v[m],v[k])-grid.minX)*20));
      const y0=Math.max(0,Math.ceil((Math.min(y,v[m+1],v[k+1])-grid.minY)*20));
      const y1=Math.min(rows-1,Math.floor((Math.max(y,v[m+1],v[k+1])-grid.minY)*20));
      if (Math.max(x,v[m],v[k])<grid.minX || Math.min(x,v[m],v[k])>grid.maxX ||
          Math.max(y,v[m+1],v[k+1])<grid.minY || Math.min(y,v[m+1],v[k+1])>grid.maxY) continue;
      // Keep sub-cell triangles even when they contain no raster sample.
      if(layer===other && (node.name!=='Solid_2_-1_base' ||
         Math.max(x,v[m],v[k])<23.6 || Math.min(x,v[m],v[k])>25.1 ||
         Math.max(y,v[m+1],v[k+1])< -1.85 || Math.min(y,v[m+1],v[k+1])>-.6 ||
         z<.08 || z>.2)) continue;
      triangles.push(x,y,z,v[m],v[m+1],v[m+2],v[k],v[k+1],v[k+2]);
      for (let row=y0;row<=y1;row++) for (let col=x0;col<=x1;col++) {
        const X=grid.minX+col/20,Y=grid.minY+row/20;
        const u=((X-x)*d-(Y-y)*c)/det,w=((Y-y)*a-(X-x)*b)/det;
        if (u < -1e-7 || w < -1e-7 || u+w>1.0000001) continue;
        const h=z*(1-u-w)+u*v[m+2]+w*v[k+2], index=row*cols+col;
        if (layer===other) {
          if (X>=23.6 && X<=25.1 && Y>=-1.85 && Y<=-.6 && h>.08 && h<.2)
            covers[index]=Math.max(covers[index],h);
          continue;
        }
        layer[index]=Math.max(layer[index],h);
      }
    }
  }
}
fs.writeFileSync(dir+'trench_candidate/ground-v4-triangles.bin',Buffer.from(new Float32Array(triangles).buffer));
const H=new Int16Array(size).fill(-32768);
const stats={}, delta=[];
for(let row=0;row<rows;row++) for(let col=0;col<cols;col++){
  const idx=row*cols+col;
  const X=grid.minX+col/20,Y=grid.minY+row/20;
  const px=Math.round((X-patch.minX)*20),py=Math.round((Y-patch.minY)*20);
  const p=py*patch.cols+px;
  const cls=px>=0 && px<patch.cols && py>=0 && py<patch.rows ? raw[count*28+p] : -1;
  let h=Math.max(ground[idx],channel[idx]);
  if(cls===3) h=channel[idx];
  if(cls===2) h=covers[idx];
  if(cls>=0) {
    const ref=raw.readFloatLE(p*4);
    const key=cls+' '+(!Number.isFinite(h)?'miss':Math.abs(ref-h)>.04?'different':'ok');
    stats[key]=(stats[key]||0)+1;
    // Preserve authenticated support under thin cable runs and equipment.
    // An unknown patch cell must never become a bridge.
    if(cls===0 || cls===5 || !Number.isFinite(h) || (cls!==1 && Math.abs(h-ref)>.04)) h=ref;
  }
  if(Number.isFinite(h)) H[idx]=Math.round(h*1000);
  if(row%2===0&&col%2===0){
    const b=walk[Math.round((Y+50)*10)*960+Math.round((X+56)*10)];
    if(b)delta.push(Math.abs(H[idx]-(b-110)*10));
  }
}
delta.sort((a,b)=>a-b);
console.log(hash,stats,delta.length,[.5,.95,.99,1].map(p=>delta[Math.floor(p*(delta.length-1))]));
console.log('missing',H.filter(x=>x===-32768).length,'of',size);

fs.writeFileSync(dir+'trench_candidate/ground-v4-mm.bin',Buffer.from(H.buffer));

