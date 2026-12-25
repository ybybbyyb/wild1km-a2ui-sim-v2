import {useEffect,useRef,useState} from 'react';
import type {MouseEvent} from 'react';
import {goalError} from '../../sim/trailGoal';
import {ROBOT_PROFILES} from '../../sim/profiles';
import {MapPin} from 'lucide-react';
import {createPortal} from 'react-dom';
import {simRuntimeStore as store} from '../../sim/runtimeStore';
import {sampleTerrainHeight,sampleTerrainSlopeDeg} from '../../sim/terrainLoader';

// Keep the expensive terrain raster by asset identity. Route markings are drawn separately.
const rasters=new WeakMap<object,{version:string;image:ImageData}>();
type Point=[number,number];
const dist=(p:Point,q:Point)=>Math.hypot(p[0]-q[0],p[1]-q[1]);
const coord=([x,y]:Point)=>[500+x,500-y] as const;
export function HighlandsGoal(){
 const t=store.terrain!,sim=store.engine!,snap=sim.getSnapshot();
 const from=snap.activeRoute?.start_xyz??t.tasks.splits.dev[0].start_xyz;
 const start:Point=[from[0],from[1]];
 const button=useRef<HTMLButtonElement>(null);
 const [open,show]=useState(false),[selection,choose]=useState<Point|null>(null);
 const [hover,aim]=useState<Point|null>(null),canvas=useRef<HTMLCanvasElement>(null);
 const current=sim.getConfig().customGoal,goal=selection??hover??current;
 const running=snap.status==='running' || !!snap.liveSource;
 const robot=sim.getConfig().robotId,limit=ROBOT_PROFILES[robot].maxSlopeDeg;
 const error=goal ? goalError(t,robot,...goal) : '';
 const version=[t.sceneId,t.buildMeta.usd_sha256,t.buildMeta.seed,t.obstacles.length,limit].join('/');

 useEffect(()=>{
   if(!open||!canvas.current)return;
   const c=canvas.current.getContext('2d')!,cached=rasters.get(t);
   if(cached?.version===version) c.putImageData(cached.image,0,0);
   else {
   const im=c.createImageData(1000,1000);
   for(let i=0;i<1000;i++)for(let j=0;j<1000;j++){
     const x=j-500,y=500-i,z=sampleTerrainHeight(t,x,y),s=sampleTerrainSlopeDeg(t,x,y);
     const hill=Math.min(1,Math.max(.06,.45+.7*(sampleTerrainHeight(t,x-1,y+1)-z)+.014*z));
     const a=(i*1000+j)*4;
     im.data[a]=s>limit?151:28+hill*72;
     im.data[a+1]=s>limit?77:59+hill*105;
     im.data[a+2]=s>limit?50:61+hill*74;
     im.data[a+3]=255;
   }
   c.putImageData(im,0,0);c.lineWidth=1.2;c.strokeStyle='#eefcff4c';c.fillStyle='#eefcfff0';c.font='16px system-ui';
   for(let k=100;k<1000;k+=100){
     c.beginPath();c.moveTo(k,0);c.lineTo(k,1000);c.moveTo(0,k);c.lineTo(1000,k);c.stroke();
     c.fillText(String(k-500),k+4,989);c.fillText(String(500-k),6,k-5);
   }
   for(const o of t.obstacles){
    if(!o.collidable)continue;
    c.fillStyle=o.kind==='trees'?'#94ce84':o.stationPart?'#f8bd75':'#122f37';
    c.beginPath();c.arc(500+o.x,500-o.y,Math.max(1.8,o.radius),0,Math.PI*2);c.fill();
   }
   rasters.set(t,{version,image:c.getImageData(0,0,1000,1000)});
   }
   c.fillStyle='#fff'; c.font='bold 21px system-ui';
   c.strokeStyle='#ffffffa0';c.lineWidth=2;c.setLineDash([9,8]);c.beginPath();c.arc(...coord(start),300,0,Math.PI*2);c.stroke();c.setLineDash([]);
   c.fillStyle='#fff';c.font='bold 21px system-ui';c.fillText('300 m',start[0]+506,189-start[1]);c.fillText('N ↑',940,38);
 },[open,t,start[0],start[1],version,limit]);
 function point(e:MouseEvent<SVGSVGElement>):Point{
  const box=e.currentTarget.getBoundingClientRect();
  return [Math.round((e.clientX-box.left)*1000/box.width-500),Math.round(500-(e.clientY-box.top)*1000/box.height)];
 }
 const [x,y]=coord(start),[u,v]=coord(goal??start);
 return <>
  <button ref={button} className="cam-btn pick-goal" type="button" disabled={running} onClick={()=>{choose(null);aim(null);show(true)}}><MapPin size={13}/>地图选点</button>
  {open&&createPortal(<div className="v5-map" role="dialog" aria-label="地图选择导航目标" onKeyDown={e=>{if(e.key==='Escape')show(false)}}>
   <section>
    <header><strong>选择导航目标</strong><span>1 km × 1 km　 /　 每格 100 m</span><button type="button" onClick={()=>show(false)}>取消</button></header>
    <div className="v5-raster">
    <canvas width="1000" height="1000" ref={canvas}/>
    <svg aria-label="高程与障碍物地图" viewBox="0 0 1000 1000" onMouseMove={e=>aim(point(e))} onClick={e=>choose(point(e))}>
      {goal&&<line x1={x} y1={y} x2={u} y2={v} stroke="#fff" strokeWidth="3" strokeDasharray="9 8"/>}
      <circle cx={x} cy={y} r="10" fill="#12cefe" stroke="#fff" strokeWidth="3"/>
      <text x={x+18} y={y+7}>起点</text>
      {goal&&<><circle cx={u} cy={v} r="13" fill="#ff684d" stroke="white" strokeWidth="3"/><text x={u>800?u-150:u+24} y={v<41?v+40:v-14}>{dist(start,goal).toFixed(1)} m</text></>}
    </svg></div>
    <footer><span>{goal?'目标 ('+goal.join(', ')+') m':'点击地图选择目标'}<br/><b style={{color:error?'#ffb585':undefined}}>{error || (goal?'直线距离 '+dist(start,goal).toFixed(1)+' m':'白色虚线为 300 米半径')}</b></span>
    {current&&<button type="button" disabled={running} onClick={()=>{store.clearCustomGoal();choose(null);aim(null);show(false)}}>清除自定义目标</button>}
    <button type="button" disabled={!!error||!selection||running} onClick={()=>{if(selection){store.triggerCustomGoal(...selection);show(false)}}}>设为目标</button></footer>
   </section>
  </div>,button.current!.closest('.viewport-shell')!)}
 </>;
}
