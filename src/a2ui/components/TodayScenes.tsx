import {useEffect, useMemo, useRef, useState} from 'react';
import {ArrowUpRight, ChevronRight, Layers3, X} from 'lucide-react';
import {SCENE_PROFILES} from '../../sim/profiles';
import {loadSceneTerrain, sampleTerrainHeight, isTerrainValidCell} from '../../sim/terrainLoader';
import {runChoices, prepareRun, type RunChoice} from '../../sim/today';
import type {SceneId, TerrainData} from '../../sim/types';

type Key=SceneId|'kosmo';
const groups:[string,Key[]][]=[
  ['野外与站区',['highlands_1km','wild_A','wild_B','wild_C','hercules_outdoor','kosmo']],
  ['道路',['ashara_drive','ashara_miami']],
  ['季节试验',['spring_wet_mud_grass','summer_dense_canopy','autumn_slippery_leaves','winter_snow_ice']],
  ['3DGS 实景',['stump','bicycle','garden','train','truck','pondicherry_nurec']],
];
const format=(p:number[])=>p.slice(0,2).map(x=>Number(x.toFixed(2))).join(', ');

function Plan({terrain:t,run}:{terrain:TerrainData;run:RunChoice}){
  const canvas=useRef<HTMLCanvasElement>(null);
  const {start_xyz:a,goal_xyz:b}=run.route;
  useEffect(()=>{
    const ctx=canvas.current?.getContext('2d');
    if(!ctx)return;
    const w=760,h=476;
    const extent=Math.max(12,Math.abs(a[0]-b[0])*1.35,Math.abs(a[1]-b[1])*2.15);
    const scale=w/extent;
    const ox=(a[0]+b[0])/2, oy=(a[1]+b[1])/2;
    const px=(x:number)=>(x-ox)*scale+w/2, py=(y:number)=>(oy-y)*scale+h/2;
    const image=ctx.createImageData(w,h);
    for(let j=0;j<h;j++)for(let i=0;i<w;i++){
      const x=ox+(i-w/2)/scale, y=oy-(j-h/2)/scale;
      const idx=(j*w+i)*4;
      if(x<t.minX||y<t.minY||x>t.maxX||y>t.maxY||!isTerrainValidCell(t,x,y))continue;
      const z=sampleTerrainHeight(t,x,y);
      const shade=Math.min(1,Math.max(0,.55+(sampleTerrainHeight(t,x-.55,y+.55)-z)*1.65));
      const band=Math.abs(z*1.2-Math.round(z*1.2))<.025?.84:1;
      const cell=Math.round((y-t.minY)/t.stepY)*t.cols+Math.round((x-t.minX)/t.stepX);
      const surface=t.surfaceClasses?.[cell];
      const m=surface==='wet_mud'?[138,87,46]:surface==='ice_slick'?[94,166,231]:surface==='tall_grass'?[125,166,66]:[35+shade*47,66+shade*85,72+shade*73];
      image.data[idx]=m[0]*band;image.data[idx+1]=m[1]*band;image.data[idx+2]=m[2]*band;image.data[idx+3]=255;
    }
    ctx.putImageData(image,0,0);
    for(const o of t.obstacles){
      if(!o.collidable||px(o.x)<-50||px(o.x)>w+50||py(o.y)<-50||py(o.y)>h+50) continue;
      ctx.fillStyle=o.kind==='trees'?'#99cc88':o.stationPart?'#d8a65e':'#162b3a';
      ctx.save();ctx.translate(px(o.x),py(o.y));ctx.rotate(-o.yaw);
      if(o.sizeXY)ctx.fillRect(-o.sizeXY[0]*scale/2,-o.sizeXY[1]*scale/2,o.sizeXY[0]*scale,o.sizeXY[1]*scale);
      else {ctx.beginPath();ctx.arc(0,0,Math.max(2,o.radius*scale),0,2*Math.PI);ctx.fill()}
      ctx.restore();
    }
    ctx.strokeStyle='#d4edf02c';ctx.lineWidth=1;
    for(let x=0;x<w;x+=76){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke()}
    for(let y=0;y<h;y+=76){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke()}
    ctx.strokeStyle='#ffffffb5';ctx.lineWidth=3;ctx.setLineDash([9,8]);
    ctx.beginPath();ctx.moveTo(px(a[0]),py(a[1]));ctx.lineTo(px(b[0]),py(b[1]));ctx.stroke();ctx.setLineDash([]);
    for(const [point,color] of [[a,'#47caff'],[b,'#ffbc4b']] as const){
      ctx.beginPath();ctx.arc(px(point[0]),py(point[1]),11,0,2*Math.PI);
      ctx.fillStyle=color;ctx.fill();ctx.strokeStyle='white';ctx.stroke();
    }
    ctx.fillStyle='white';ctx.font='bold 21px system-ui';ctx.fillText('N ↑',w-58,35);
    const meters=Math.pow(10,Math.floor(Math.log10(extent*.22)));
    ctx.fillRect(24,h-26,meters*scale,3);ctx.fillText(meters+' m',24,h-36);
  },[t,a,b]);
  return <canvas ref={canvas} width={760} height={476} aria-label="起终点与场地高程示意"/>;
}

function Catalog({active,close}:{active:SceneId;close:()=>void}){
  const modal=useRef<HTMLDialogElement>(null);
  const [scene,setScene]=useState<Key>(active);
  const [data,setData]=useState<{t:TerrainData;runs:RunChoice[]}>();
  const [idx,select]=useState(0);
  const [error,setError]=useState('');
  useEffect(()=>{modal.current?.showModal()},[]);
  useEffect(()=>{
    let stale=false;
    if(scene!=='kosmo')loadSceneTerrain(scene).then(async t=>{
      const runs=await runChoices(t);
      if(!stale)setData({t,runs});
    }).catch(err=>{if(!stale)setError(String(err))});
    return ()=>{stale=true};
  },[scene]);
  const run=data?.runs[idx];
  const prepared=useMemo(()=>data&&run?prepareRun(data.t,run):null,[data,run]);
  const profile=scene==='kosmo'?null:SCENE_PROFILES[scene];
  return <dialog ref={modal} className="today-modal" aria-label="今日场景" onCancel={close}
    onClick={e=>{if(e.target===modal.current)close()}}>
    <section>
      <header><Layers3 size={19}/><strong>今日场景</strong><time>2026.12.23</time>
        <button aria-label="关闭" onClick={close}><X size={19}/></button></header>
      <div className="today-grid">
        <nav>{groups.map(([title,ids])=><div key={title}><h4>{title}</h4>
          {ids.map(id=><button key={id} aria-pressed={id===scene} onClick={()=>{
            if(id!==scene){setData(undefined);setError('');select(0);setScene(id)}
          }}>{id==='kosmo'?'Kosmo · 轨迹回放':SCENE_PROFILES[id].shortName.split(' (')[0]}{id===scene&&<ChevronRight size={14}/>}</button>)}
        </div>)}</nav>
        {scene==='kosmo'?<iframe sandbox="allow-scripts" title="Kosmo 独立轨迹报告" src="/assets/today/kosmo.html"/>:
          !run||!prepared||!data?<p className="today-load">{error||'正在读取地形和路线…'}</p>:<>
          <main>
            <h2>{profile?.shortName}</h2>
            <p>{profile?.extentM.join(' × ')} m　·　{prepared.terrain.obstacles.filter(o=>o.collidable).length.toLocaleString()} 个碰撞体　·　{data.runs.length} 项可选</p>
            <Plan terrain={prepared.terrain} run={run}/>
            <div className="today-coords"><span>起点　{format(run.route.start_xyz)}</span><span>目标　{format(run.route.goal_xyz)}</span></div>
            <p>虚线为起终点连线，实际路径由导航引擎规划。</p>
            <div className="today-detail"><b>{run.name}</b><p>
              {run.route.goal_distance_m.toFixed(1)} m 直线距离　·　{run.preset.slamId==='fast_livo2'?'漂移噪声模拟':'GLAM 在线建图'}　·　{run.preset.dynamicObstacles?'有动态障碍':'静态场景'}
            </p>{run.blocked&&<strong>预期行为为目标受阻，立即刹停。</strong>}</div>
            <a href={'?scene='+scene+'&run='+encodeURIComponent(run.id)}>载入场景与路线 <ArrowUpRight size={17}/></a>
          </main>
          <aside key={scene}><h4>选择路线 · {data.runs.length}</h4>
            {data.runs.map((r,i)=><button key={r.id} aria-pressed={i===idx} onClick={()=>select(i)}>
              <small>{String(i+1).padStart(2,'0')}</small>{r.name}</button>)}
          </aside>
        </>}
      </div>
    </section>
  </dialog>
}

export function TodayScenes({active}:{active:SceneId}){
  const [open,setOpen]=useState(false);
  return <><button className="today-open" onClick={()=>setOpen(true)}><Layers3 size={14}/>今日场景</button>
    {open&&<Catalog active={active} close={()=>setOpen(false)}/>}</>
}
