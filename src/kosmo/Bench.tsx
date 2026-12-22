import {chargeDemo} from './charge'
import {useEffect,useRef,useState} from 'react'
import {A2uiSurface} from '@a2ui/react'
import {WildSimA2uiAgent} from '../a2ui/simulationAgent'
import {loadSceneTerrain,sampleTerrainHeight} from '../sim/terrainLoader'
import {computeFairRouteBudget} from '../sim/rsiEngine'
import {ROBOT_PROFILES,CONTROLLER_PROFILES} from '../sim/profiles'
import {mapped} from './scene'
import './monitor.css'
const pause=(n=50)=>new Promise<void>(r=>setTimeout(r,n))
const round=(v:number)=>Math.round(v*10000)/10000
const controllers=['baseline_astar','guarded_pursuit','guarded_arc','dwa','mppi'] as const
const ink=['#4ddad5','#ffcd68','#f397b4','#66b4fd','#c299fd','#9cd456']
async function hash(data:unknown){
 const a=await crypto.subtle.digest('SHA-256',new TextEncoder().encode(JSON.stringify(data)))
 return Array.from(new Uint8Array(a),v=>v.toString(16).padStart(2,'0')).join('')
}
async function trial(agent:WildSimA2uiAgent,routeId:string,selection:typeof controllers[number],reference:boolean){
 const e=agent.engine
 const click=async(label:string,prefix=false)=>{
   const options=[...document.querySelectorAll<HTMLButtonElement>('#real-controls button.a2ui-chip')]
   const btn=options.filter(b=>prefix?b.innerText.trim().startsWith(label):b.innerText.trim()===label).at(-1)
   if(!btn)throw Error('界面未发现 '+label)
   if(btn.getAttribute('aria-pressed')!=='true')btn.click()
   await pause(80)
 }
 await click(routeId==='K1124-08'?'保护集':'开发集',true)
 await click(routeId,true)
 const choice=CONTROLLER_PROFILES[selection].shortName
 await click(choice)
 if(e.getConfig().routeId!==routeId||e.getEffectiveUnderlyingModules().controllerId!==selection)throw Error('控件值与引擎不一致 '+choice+' '+e.getConfig().routeId+' '+e.getEffectiveUnderlyingModules().controllerId)
 e.resetSimulation()
 const terrain=await loadSceneTerrain('indoor_kosmo1124')
 const route=Object.values(terrain.tasks.splits).flat().find(r=>r.route_id===routeId)!
 const s0=e.getSnapshot()
 if(!terrain.trenchSupport||s0.physicsEngine!=='simplified_rigid_body_3d')throw Error('缺少 V4 支撑')
 if(reference&&!route.astar_path_xy_m?.length)throw Error('缺少参考航点')
 const path=reference?route.astar_path_xy_m!.map(([x,y])=>[x,y,sampleTerrainHeight(terrain,x,y)] as [number,number,number]):s0.plannedPath
 const start=s0.poseGt.slice()
 const max=computeFairRouteBudget(route,ROBOT_PROFILES.go2,terrain,.05)
 const initial=await hash(path)
 const rows=[],actual=new Set<string>()
 const peek=e as unknown as {lastChosenV:number,lastChosenW:number,rngState:number,waypointIdx:number}
 const seed=peek.rngState
 let replans=0
 e.start()
 for(let k=0;k<=max;k++){
  const before=e.getSnapshot()
  if(before.status!=='running')break
  before.plannedPath=path
  const old=before.poseGt.slice(),step=before.stepCount
  e.step(1/30)
  const s=e.getSnapshot()
  if(s.plannedPath!==path)replans++
  const delta=Math.atan2(Math.sin(s.poseGt[3]-old[3]),Math.cos(s.poseGt[3]-old[3]))/.05
  const moved=s.stepCount>step
  if(moved)actual.add(s.rsiNavState.activeBackend)
  rows.push({step:s.stepCount,time:round(s.simTimeSec),pose:s.poseGt.map(round),backend:s.rsiNavState.activeBackend,wp:peek.waypointIdx,replan:s.plannedPath!==path,v:moved?round(peek.lastChosenV):null,w:moved?round(peek.lastChosenW):null,velocity:round(s.velocityMps),yawRate:round(delta),collisions:s.collisionCount,status:s.status})
  if(s.status==='running'&&s.stepCount>=max)e.markTimeout()
 }
 const end=e.getSnapshot()
 return {routeId,selection,choice,global:reference?'reference':'slope',start,goal:route.goal_xyz,seed,initial,path,actual:[...actual],mismatch:[...actual].some(a=>a!==selection),replans,steps:end.stepCount,collisions:end.collisionCount,contacts:end.contactEventCount,blocks:end.gateBlockCount,remaining:end.remainingDistM,length:end.pathLengthM,v:end.velocityMps,vz:end.verticalVelMps,feet:end.trenchTelemetry?.supportedFeetCount,status:end.outcome,rows}
}
type Result=Awaited<ReturnType<typeof trial>>
export function Bench(){
 const [agent,set]=useState<WildSimA2uiAgent>()
 const [msg,status]=useState('等待加载')
 const [data,show]=useState<Result[]>([])
 const running=useRef(false)
 useEffect(()=>{let gone=false;let a:WildSimA2uiAgent|undefined
  void loadSceneTerrain('indoor_kosmo1124').then(t=>{if(!gone){a=new WildSimA2uiAgent(t);set(a);status('就绪')}})
  return ()=>{gone=true;a?.dispose()}
 },[])
 async function run(){
  if(!agent||running.current)return
  running.current=true
  const results:Result[]=[]
  try{
   for(const id of ['K1124-01','K1124-02','K1124-08']){
    for(const [n,key] of [...controllers,'guarded_pursuit' as const].entries()){
     status(id+' · '+key)
     const row=await trial(agent,id,key,n===5)
     results.push(row);show(results.slice())
     await pause()
    }
   }
   Object.assign(window,{benchResult:results});status('完成')
  }catch(e){status(String(e))}finally{running.current=false}
 }
 const surface=agent?.processor.getSurface('control-surface')
 return <div className="bench"><a href={mapped}>返回仿真</a><button id="run-bench" onClick={()=>void run()}>三路线 × 六组对照</button><span id="bench-state">{msg}</span>
 <details><summary>充电状态机 · 合成信号自检</summary>{(['normal','retry','fault','lost','moving','disconnect'] as const).map(t=><p key={t}>{t}　{chargeDemo(t).map(a=>a.phase).join(' → ')}</p>)}</details>
 <p>使用实际 A2UI 控制组件。前五组固定坡度路线，最后一组使用采集航点。仅本地 TS，未调用 LLM。标记终态速度，不判持续停稳。</p>
 <div style={{display:'grid',gridTemplateColumns:'minmax(0,1fr) 310px',gap:14}}>
 <section>{['K1124-01','K1124-02','K1124-08'].map(id=>{
 const group=data.filter(d=>d.routeId===id)
 return <article key={id}><h2>{id}</h2>
 <svg width="100%" height="180" viewBox="-26 -27 54 47" style={{background:'#132838'}}>
 {group.map((d,i)=><polyline key={i} stroke={ink[i]} strokeWidth=".19" fill="none" points={d.rows.map(t=>t.pose[0]+','+(-t.pose[1])).join(' ')}/>)}
 </svg><table><thead><tr>{['选择','实际执行','全局','步数','路程 m','碰撞','重规划','终速','状态'].map(h=><th key={h}>{h}</th>)}</tr></thead>
 <tbody>{group.map((d,i)=><tr style={{color:ink[i]}} key={i}><td>{d.choice}</td><td>{d.actual.join(',')}{d.mismatch?' · 不一致':''}</td><td>{d.global}</td><td>{d.steps}</td><td>{d.length.toFixed(3)}</td><td>{d.collisions}</td><td>{d.replans}</td><td>{d.v.toFixed(2)}</td><td>{d.status}</td></tr>)}</tbody></table></article>
 })}</section>
 <aside id="real-controls" style={{pointerEvents:running.current?'none':'auto'}}>{surface&&<A2uiSurface surface={surface}/>}</aside>
 </div></div>
}
