import type {HighlandsId, ObstacleInstance, RobotId} from './types';

export const stationX=160, stationY=-30;
export function yardDistance(x:number,y:number){
  return Math.max(Math.abs(x-stationX)-45,Math.abs(y-stationY)-32);
}

export interface StationBox extends ObstacleInstance {
  stationPart: string;
  rectXY: [number, number, number, number];
  zRange: [number, number];
}

// Conservative horizontal envelope, including the legs while turning.
export const bodyRadius: Record<RobotId, number> = {
  go2: .50, go1_sss: .48, hunter_se: .68, g1: .42,
};

export function insideFence(x:number,y:number) {
  return Math.abs(x-stationX)<44 && Math.abs(y-stationY)<31;
}

// Ground-level collision proxies, in the Blender local XY frame (Three.js X,-Z).
// Match work/sub/make.py and work/sub/v2/detail.py. Leave roads and overhead buses open.
export function stationBoxes(id:HighlandsId, level:number, gateOpen=false):StationBox[] {
  const boxes:StationBox[]=[];
  function box(stationPart:string, u:number,v:number,w:number,d:number,h:number) {
    const x=stationX+u, y=stationY+v;
    boxes.push({
      kind:'rigid_entity',stationPart,x,y,z:level,collidable:true,scale:1,yaw:0,
      radius:Math.hypot(w,d)/2,sizeXY:[w,d],
      rectXY:[x-w/2,y-d/2,x+w/2,y+d/2],zRange:[level-.05,level+h],
    });
  }
  for(const side of [-1,1]) {
    box('围栏',side*44,0,.22,62.24,2.86);
    box('围栏',side*23.7,-31,40.6,.22,2.86);
    box('门柱',side*3.45,-31.36,.34,.8,3.12);
  }
  box('围栏',0,31,88.2,.22,2.86);
  if(id==='wild_A') {
    // Fixed USD poses. Keep the 1 cm centre seam closed in the navigation envelope.
    if(gateOpen) for(const side of [-1,1]) box('外开门扇',side*3.28,-32.8475,.22,3.275,2.55);
    else box('关闭的大门',0,-31.21,6.56,.22,2.55);
  } else box('关闭的大门',0,-31.21,6.9,.58,2.55);
  box('控制楼',0,-24,14.6,8.6,4.7);
  if(id==='wild_C')box('设备库',14,5.9,12.1,18.2,4.35);

  const bays=id==='wild_A'?[-18,18]:id==='wild_B'?[-18,0,18]:[-18];
  for(const x of bays) {
    box('变压器',x,-9,8.6,6.7,4.5);
    for(const side of [-1,1]) {
      box('防火墙',x+side*4.7,-9,.64,8.06,5.6);
      box('构架柱',x+side*6,24,2.2,2.2,16);
      box('构架柱',x+side*6,1,1.3,1.3,11);
    }
    for(const a of [x-3,x,x+3]) {
      for(const y of [-17,11])box('开关支架',a,y,1.15,4,2.75);
      for(const y of [0,3.7,6.3,17])box('设备底座',a,y,1.2,1.2,2.6);
    }
  }
  for(const side of [-1,1]) {
    for(const y of [-25,23])box('灯塔基座',side*39,y,1.56,1.56,16.2);
    for(const y of [-14,0,14])box('构架柱',side*36,y,1.3,1.3,7.55);
    for(const y of [-9,6])for(const dx of [-2.86,0,2.86]) {
      box('设备底座',side*36+dx,y,1.66,1.66,2.76);
    }
    for(const y of [17,19,21])for(const x of [7,25,36]) {
      box('支柱',side*x,y,1.06,1.06,8.2);
    }
  }
  return boxes;
}

// Slab intersection over the entire displacement. Returns the first fraction in
// [0,1] or Infinity. Motion uses an expanded XY box, LiDAR uses the finite Z slab.
export function entryFraction(b:StationBox,x:number,y:number,dx:number,dy:number,
                              pad:number,z?:number,dz=0):number {
  const [l,s,r,n]=b.rectXY;
  let lo=0,hi=1;
  if(dx===0) {
    if(x<l-pad||x>r+pad)return Infinity;
  } else {
    const a=(l-pad-x)/dx,c=(r+pad-x)/dx;
    lo=Math.max(lo,Math.min(a,c));hi=Math.min(hi,Math.max(a,c));
    if(lo>hi)return Infinity;
  }
  if(dy===0) {
    if(y<s-pad||y>n+pad)return Infinity;
  } else {
    const a=(s-pad-y)/dy,c=(n+pad-y)/dy;
    lo=Math.max(lo,Math.min(a,c));hi=Math.min(hi,Math.max(a,c));
    if(lo>hi)return Infinity;
  }
  if(z!==undefined) {
    const [bottom,top]=b.zRange;
    if(dz===0) {
      if(z<bottom||z>top)return Infinity;
    } else {
      const a=(bottom-z)/dz,c=(top-z)/dz;
      lo=Math.max(lo,Math.min(a,c));hi=Math.min(hi,Math.max(a,c));
    }
  }
  return lo<=hi?lo:Infinity;
}

export function stationHit(boxes:StationBox[]|undefined,x:number,y:number,
                           nx:number,ny:number,pad:number) {
  if(!boxes || Math.min(x,nx)>stationX+45+pad || Math.max(x,nx)<stationX-45-pad ||
     Math.min(y,ny)>stationY+32+pad || Math.max(y,ny)<stationY-34.5-pad)return;
  let first=Infinity, part='';
  for(const b of boxes) {
    const t=entryFraction(b,x,y,nx-x,ny-y,pad);
    if(t<first){first=t;part=b.stationPart}
  }
  if(first<=1)return {fraction:first,part};
}
