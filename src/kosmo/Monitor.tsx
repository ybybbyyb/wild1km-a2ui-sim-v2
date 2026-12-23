import {useEffect,useState} from 'react'
import {stats,requestHD} from './tiles'
import type {WildSimA2uiAgent} from '../a2ui/simulationAgent'
import './monitor.css'
export function Monitor({agent}:{agent:WildSimA2uiAgent}){
 const cpu=new URLSearchParams(location.search).get('render')==='cpu'
 const [focus,set]=useState(false)
 const [,tick]=useState(0)
 useEffect(()=>{
  const esc=(e:KeyboardEvent)=>{if(e.key==='Escape')set(false)}
  const hd=()=>{if(!stats.enabled)void requestHD()}
  window.addEventListener('keydown',esc);window.addEventListener('hd-attached',hd)
  const t=setInterval(()=>tick(k=>k+1),250)
  return ()=>{clearInterval(t);window.removeEventListener('keydown',esc);window.removeEventListener('hd-attached',hd)}
 },[])
 useEffect(()=>{
  document.body.classList.toggle('immersed',focus)
  requestAnimationFrame(()=>window.dispatchEvent(new Event('resize')))
  return ()=>document.body.classList.remove('immersed')
 },[focus])
 const e=agent.engine,s=e.getSnapshot(),id=e.getEffectiveUnderlyingModules().controllerId,backend=s.rsiNavState.activeBackend
 const active=s.stepCount>0
 const fallback=!active?'未执行':id==='auto'?'自动路由':id===backend?'无回退':'不一致，原因待查'
 return <div className="kosmo-monitor">
  <button id="immerse" onClick={()=>set(!focus)}>{focus?'退出 · Esc':'沉浸导航'}</button>
  <button id="pause-local" onClick={()=>{if(s.status==='running')e.pause();else e.start();agent.syncAllSurfaces(true);tick(k=>k+1)}}>{s.status==='running'?'暂停':s.status==='paused'?'继续':'开始导航'}</button>
  <strong className="kosmo-alert">{s.status==='stopped_blocked'?'已阻停':s.collisionCount?'碰撞警告':'几何 HOLD'} · 仅仿真</strong>
  {!focus&&<>
   {location.protocol==='kosmo:'&&<a title="切换会重置当前回合" href={'?scene=indoor_kosmo1124&visual=solid&nav=mapped'+(cpu?'':'&render=cpu')}>{cpu?'轻量显示 · 切回 V4':'轻量显示 ↻'}</a>}
   <button id="hd"  onClick={()=>void requestHD()}>{stats.enabled?'返回 V4':'高模 LOD'}</button>
   <span id="hd-state">{cpu&&!stats.enabled&&stats.status==='V4'?'CPU':stats.status} · {stats.fps.toFixed(1)} fps</span>
   <span id="nav-state" data-step={s.stepCount} data-status={s.status}>{id} → {active?backend:'等待执行'} · {fallback} · {s.stepCount} 步</span>
   <a href="/trench_candidate.html">沟区与路缘</a>
   <a href="?scene=indoor_kosmo1124&visual=solid&bench=1">轨迹对比</a>
  </>}
 </div>
}
