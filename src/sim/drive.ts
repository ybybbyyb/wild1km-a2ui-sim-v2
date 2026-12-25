import * as T from 'three';
import type {TerrainData,TaskRoute,TasksPayload} from './types';

const base='/assets/ashara-drive/';
export type DriveData={poses:Float32Array, points:Float32Array, surface:Uint8Array};
export const driveId='ashara_drive';
const n=1500;
export function pose(p:Float32Array,frame:number){
  const f=Math.min(n-1,Math.max(0,frame));
  const i=Math.min(n-2,Math.floor(f)),a=f-i;
  const at=(j:number)=>p[5*i+j]*(1-a)+p[5*i+j+5]*a;
  return {x:at(0),y:at(1),yaw:at(2),speed:at(3),s:at(4)};
}
export function decodeDrive(buf:ArrayBuffer,surface:ArrayBuffer,dense:ArrayBuffer):DriveData {
  const poses=new Float32Array(buf,0,n*5),counts=new Uint16Array(buf,n*20,n);
  const data=new Uint8Array(buf,n*22);
  if(counts.reduce((a,b)=>a+b,0)*4!==data.length || surface.byteLength!==2*6300*40*2)throw Error('驾驶重建数据不完整');
  if(!dense.byteLength || dense.byteLength%6)throw Error('稠密点数据不完整');
  const extra=new Uint16Array(dense);
  const points=new Float32Array(data.length+extra.length/3*4);
  let o=0;
  for(let i=0;i<n;i++){
    const {x,y,yaw}=pose(poses,i),c=Math.cos(yaw),s=Math.sin(yaw);
    for(let j=0;j<counts[i];j++){
      const z=data[o]/8,d=(data[o+1]-128)/7;
      points[o]=x+z*c+d*s;points[o+1]=y+z*s-d*c;
      points[o+2]=data[o+2]/14;points[o+3]=data[o+3];o+=4;
    }
  }
  for(let i=0;i<extra.length;i+=3){
    points[o++]=extra[i]/50-640;
    points[o++]=extra[i+1]/50-640;
    points[o++]=(extra[i+2]&255)/16;
    points[o++]=extra[i+2]>>8;
  }
  return {poses,points,surface:new Uint8Array(surface)};
}
export function buildDriveTerrain(d:DriveData):TerrainData {
  const cols=581,rows=461,minX=-580,minY=-460,stepM=2;
  const validCells=new Uint8Array(cols*rows);
  for(let i=0;i<n;i++){
    const {x,y}=pose(d.poses,i);
    const c=Math.round((x-minX)/2),r=Math.round((y-minY)/2);
    for(let j=r-2;j<=r+2;j++)for(let k=c-2;k<=c+2;k++){
      if(Math.hypot(minX+k*2-x,minY+j*2-y)<3.75)validCells[j*cols+k]=1;
    }
  }
  const splits:TasksPayload['splits']={dev:[],protection:[],confirm:[]};
  [12,40,65,95,118,149,178,207,236,252,270,287].forEach((sec,i)=>{
    const split=i<6?'dev':i<9?'protection':'confirm';
    const a=sec*5,start=pose(d.poses,a);
    let b=a+1;
    while(b<n-1&&pose(d.poses,b).s<start.s+48)b++;
    const end=pose(d.poses,b);
    const path:TaskRoute['astar_path_xy_m']=[];
    for(let j=a;j<=b;j++){const p=pose(d.poses,j);path.push([p.x,p.y])}
    splits[split].push({split,start_idx:a,goal_idx:b,start_xyz:[start.x,start.y,0],goal_xyz:[end.x,end.y,0],
      goal_distance_m:Math.hypot(end.x-start.x,end.y-start.y),initial_yaw_rad:start.yaw,
      elev_delta_m:0,slope_ratio:0,start_clearance_m:3,goal_clearance_m:3,corridor_obstacles:0,obstacle_types:{},
      route_id:'DRV-'+String(sec).padStart(3,'0')+'s',max_nav_steps:1200,astar_path_xy_m:path});
  });
  return {sceneId:driveId,isSmall3dgs:false,drive:d,cols,rows,gridSize:cols,minX,minY,maxX:580,maxY:460,
    minZ:0,maxZ:0,stepX:stepM,stepY:stepM,stepM,heights:new Float32Array(cols*rows),
    slopesDeg:new Float32Array(cols*rows),validCells,obstacles:[],
    tasks:{schema:'drive-track-v1',seed:20261215,usd:'',goal_success_radius_m:1.8,splits},
    buildMeta:{seed:20261215,step_m:2,source:'rec_day14.hdf5',height_m:[0,0],
      slope_deg_p50_p90_p99_max:[0,0,0,0],vertices:d.points.length/4,triangles:0,
      counts:{rocks:0,trees:0,bushes:0,logs:0},safe_candidates:12,usd_sha256:''}};
}
export async function loadDrive(){
  const [cloud,surface,dense]=await Promise.all(['drive.bin','surface.bin','dense.bin'].map(async file=>{
    const r=await fetch(base+file);if(!r.ok)throw Error('缺少驾驶场景 '+file);
    return r.arrayBuffer();
  }));
  return buildDriveTerrain(decodeDrive(cloud,surface,dense));
}
// Each column represents 40 cm of measured travel. Fill only cells supported by nearby matches.
export function buildSurface(d:DriveData){
  const pos:number[]=[],color:number[]=[],idx:number[]=[];
  const w=6300,h=40;
  const indices=new Int32Array(2*w*h).fill(-1);
  const p=d.poses;
  let j=0;
  for(let i=0;i<w;i++){
    const distance=i*.4;
    while(j<n-2&&p[5*j+9]<distance)j++;
    const q=pose(p,j+(distance-p[5*j+4])/Math.max(.001,p[5*j+9]-p[5*j+4]));
    for(let side=0;side<=1;side++)for(let row=0;row<h;row++){
      const k=side*w*h+row*w+i,dep=d.surface[2*k];
      if(!dep)continue;
      const off=dep*.1*(side===0?-1:1),z=(row+.5)*.38;
      indices[k]=pos.length/3;
      pos.push(q.x-off*Math.sin(q.yaw),z,-q.y-off*Math.cos(q.yaw));
      const l=Math.pow(.15+.81*d.surface[2*k+1]/255,1.82);
      color.push(l*.77,l*.92,l);
      if(row&&i){
        const faces=[[k-w-1,k-w,k],[k-w-1,k-1,k]];
        for(const [a,b,c] of faces){
          if(indices[a]<0||indices[b]<0)continue;
          if(Math.abs(d.surface[2*a]-dep)>12||Math.abs(d.surface[2*b]-dep)>12)continue;
          idx.push(indices[a],indices[b],indices[c]);
        }
      }
    }
  }
  return new T.BufferGeometry().setAttribute('position',new T.Float32BufferAttribute(pos,3))
    .setAttribute('color',new T.Float32BufferAttribute(color,3)).setIndex(idx);
}
export function driveLayer(root:T.Group,d:DriveData){
  const group=new T.Group();root.add(group);
  const surface=new T.Mesh(buildSurface(d),new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide,toneMapped:false}));
  group.add(surface);
  const xyz=new Float32Array(d.points.length/4*3),rgb=new Float32Array(xyz.length);
  for(let i=0;i<d.points.length;i+=4){
    const j=i/4*3;
    xyz[j]=d.points[i];xyz[j+1]=d.points[i+2];xyz[j+2]=-d.points[i+1];
    const g=.078+.88*(d.points[i+3]/255)**1.62;
    rgb[j]=.56*g;rgb[j+1]=.87*g;rgb[j+2]=g;
  }
  const geom=new T.BufferGeometry().setAttribute('position',new T.Float32BufferAttribute(xyz,3))
    .setAttribute('color',new T.Float32BufferAttribute(rgb,3));
  const dots=new T.Points(geom,new T.PointsMaterial({vertexColors:true,size:.155,toneMapped:false}));
  dots.material.onBeforeCompile=shader=>{
    shader.fragmentShader=shader.fragmentShader.replace('#include <clipping_planes_fragment>',
      '#include <clipping_planes_fragment>\nif (distance(gl_PointCoord, vec2(.5))>.5) discard;');
  };
  group.add(dots);
  const at:number[]=[],uv:number[]=[],tri:number[]=[],line:T.Vector3[]=[];
  let source=0;
  for(let i=0;i<n;i++){
    const {x,y,yaw,s}=pose(d.poses,i);
    while(source<i&&d.poses[source*5+4]+9.8<s)source++;
    for(const offset of [-4.3,4.3]){
      at.push(x-offset*Math.sin(yaw),.012,-y-offset*Math.cos(yaw));
      uv.push(offset<0?1:0,1-(source+.5)/n);
    }
    line.push(new T.Vector3(x,.089,-y));
    const k=i*2;if(i)tri.push(k-2,k-1,k,k,k-1,k+1);
  }
  const roadMap=new T.TextureLoader().load(base+'road.jpg');roadMap.colorSpace=T.SRGBColorSpace;roadMap.anisotropy=4;
  const road=new T.Mesh(new T.BufferGeometry().setAttribute('position',new T.Float32BufferAttribute(at,3))
    .setAttribute('uv',new T.Float32BufferAttribute(uv,2)).setIndex(tri),new T.MeshBasicMaterial({map:roadMap,side:T.DoubleSide,toneMapped:false}));
  group.add(road);
  const trace=new T.Line(new T.BufferGeometry().setFromPoints(line),new T.LineBasicMaterial({color:0x3de7d3,toneMapped:false}));
  group.add(trace);
  const grid=new T.GridHelper(1200,120,0x285365,0x173143);grid.position.y=-.38;group.add(grid);
  const car=new T.Mesh(new T.ConeGeometry(1.12,3.6,4).rotateZ(-Math.PI/2),new T.MeshBasicMaterial({color:0xffb454,toneMapped:false}));
  group.add(car);
  return {update(time:number,fill:boolean){
    const q=pose(d.poses,time*5);surface.visible=fill;dots.material.size=fill ? .12 : .39;
    car.position.set(q.x,1,-q.y);car.rotation.y=q.yaw;
    return q;
  },dispose(){
    group.removeFromParent();
    group.traverse(o=>{if(o instanceof T.Mesh||o instanceof T.Points||o instanceof T.Line){
      o.geometry.dispose();for(const m of [o.material].flat())m.dispose();
    }});roadMap.dispose();
  }};
}
