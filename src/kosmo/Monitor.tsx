import {useEffect,useState} from 'react'
import {stats} from './tiles'
import type {WildSimA2uiAgent} from '../a2ui/simulationAgent'
import {simRuntimeStore} from '../sim/runtimeStore'
import './mobile.css'
type Battery=EventTarget&{level:number,charging:boolean}
export function Monitor({agent}:{agent:WildSimA2uiAgent}){
 const [focus,set]=useState(false)
 const [drawer,open]=useState('')
 const [battery,power]=useState('电量未知')
 const [link,online]=useState(navigator.onLine)
 const [,tick]=useState(0)
 const e=agent.engine,s=e.getSnapshot()
 useEffect(()=>{
  let off=false,b:Battery|undefined
  const update=()=>{if(b)power((b.level<.15?'低电 ':'电量 ')+Math.round(b.level*100)+'%'+(b.charging?' ⚡':''))}
  const api=navigator as Navigator&{getBattery?:()=>Promise<Battery>}
  api.getBattery?.().then(x=>{if(off)return;b=x;update();b.addEventListener('levelchange',update);b.addEventListener('chargingchange',update)}).catch(()=>{})
  const esc=(ev:KeyboardEvent)=>{if(ev.key==='Escape'){open('');set(false)}}
  const connect=()=>online(navigator.onLine)
  const hide=()=>{if(document.hidden&&e.getSnapshot().status==='running')e.pause()}
  window.addEventListener('keydown',esc);window.addEventListener('offline',connect);window.addEventListener('online',connect)
  document.addEventListener('visibilitychange',hide)
  const t=setInterval(()=>tick(k=>k+1),300)
  return ()=>{off=true;b?.removeEventListener('levelchange',update);b?.removeEventListener('chargingchange',update)
    clearInterval(t);window.removeEventListener('keydown',esc);window.removeEventListener('offline',connect);window.removeEventListener('online',connect);document.removeEventListener('visibilitychange',hide)}
 },[e])
 useEffect(()=>{
  document.body.dataset.drawer=drawer;document.body.classList.toggle('immersed',focus)
  return ()=>{delete document.body.dataset.drawer;document.body.classList.remove('immersed')}
 },[focus,drawer])
 const error=s.status==='stopped_blocked'?'已阻停':s.collisionCount?'碰撞':'几何 HOLD'
 return <>
 <header className="mobile-top">
  <div className="notice" role="status"><b>{error}</b><span>{battery}</span><span>{link?'本地仿真':'网络失联'}</span><span>无实机</span></div>
  <div className="m-buttons">
   <button id="pause-local" onClick={()=>{if(s.status==='running')e.pause();else e.start();agent.syncAllSurfaces(true);tick(k=>k+1)}}>{s.status==='running'?'暂停':s.status==='paused'?'继续':'开始'}</button>
   {!focus&&<><button id="left" onClick={()=>open(drawer==='left'?'':'left')}>{drawer==='left'?'关闭':'控制'}</button>
   <button id="right" onClick={()=>open(drawer==='right'?'':'right')}>{drawer==='right'?'关闭':'遥测'}</button></>}
   <button id="immerse" onClick={()=>{open('');set(!focus)}}>{focus?'退出':'沉浸导航'}</button>
  </div>
 </header>
 {!focus&&<footer className="mobile-bottom">
  <div id="m-state" data-status={s.status} data-step={s.stepCount}>Go2 · {s.stepCount} 步 · {s.stepCount?s.rsiNavState.activeBackend:'待命'} · {stats.fps.toFixed(1)} fps · {stats.status}</div>
  <nav>{(['follow','overview','fpv'] as const).map((m,i)=><button key={m} onClick={()=>{e.updateConfig({cameraMode:m});simRuntimeStore.triggerCameraMode(m)}}>{['跟随','全站','前视'][i]}</button>)}</nav>
 </footer>}
 </>
}
