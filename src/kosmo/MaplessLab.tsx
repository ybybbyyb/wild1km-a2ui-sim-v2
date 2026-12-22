import {useEffect,useRef,useState} from 'react'
import {mapless,mapped,strategies,walkthrough,type Strategy} from './scene'
import {mountLocal} from './localView'
import './lab.css'

const labels = {
  repeatRatio:'重复探索',coverage:'覆盖率',stableStopSec:'停稳时间',
  collisions:'碰撞次数',linkLossSec:'失联时长'
}
function Evaluator() {
  return <aside className="sidebar-right">
    <h2>评测屏 <small>仿真参考全图</small></h2>
    <img src="/evaluator.svg" alt="全站有效栅格、障碍代理、沟口和固定机位" />
    <p><b style={{color:'#6af4ed'}}>● 机位</b>　<b style={{color:'#f1b968'}}>● 障碍</b>　<b style={{color:'#ff637c'}}>■ 沟口</b></p>
    <p>蓝灰表示采集有效区，不代表可通行。几何仍待复核。</p>
    <h2>回合指标</h2>
    {Object.values(labels).map(k=><div className="kl-row" key={k}>{k}<span>未测</span></div>)}
  </aside>
}
export function MaplessLab({strategy}:{strategy:Strategy}){
  const ref=useRef<HTMLCanvasElement>(null)
  const view=useRef<ReturnType<typeof mountLocal>>()
  const [light,setLight]=useState(0)
  const [state,setState]=useState('正在校验 Solid V4 简模 …')
  const [reason,setReason]=useState('INTERLOCK')
  useEffect(()=>{
    try{view.current=mountLocal(ref.current!,setState)}catch{setState('WebGL 不可用 · 已停止')}
    return ()=>view.current?.dispose()
  },[])
  useEffect(()=>{
    let w:Worker|undefined
    try{
      w=new Worker('/stop.worker.js')
      w.onmessage=({data})=>setReason(data?.command==='STOP' && data?.reason==='NO_OBSERVATION' ? 'NO_OBSERVATION':'REJECTED_INPUT')
      w.onerror=()=>setReason('WORKER_ERROR')
      w.postMessage({strategy})
    }catch{setReason('WORKER_ERROR')}
    return ()=>w?.terminate()
  },[strategy])
  function save(){
    const row={utc:new Date().toISOString(),strategy,phase:'preview',command:'STOP',reason,
      observationCount:0, measured:false,metrics:Object.fromEntries(Object.keys(labels).map(k=>[k,null]))}
    const a=document.createElement('a')
    a.href=URL.createObjectURL(new Blob([JSON.stringify(row)+'\n'],{type:'application/x-ndjson'}))
    a.download='preview-'+strategy+'.jsonl';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000)
  }
  return <div className="app-shell kl">
    <header className="app-header">
      <strong>KOSMO　1124　/　Solid V4 简模</strong>
      <nav><a href={mapped}>A　有图导航</a><b>B　无图观察</b><a href={walkthrough}>步行漫游 ↗</a></nav>
      <small>仅仿真 · HOLD</small>
    </header>
    <div className="sim-workspace">
      <main className="workbench-body">
        <aside className="sidebar-left">
          <h2>探索策略 <small>预览禁动</small></h2>
          {(Object.keys(strategies) as Strategy[]).map((id,i)=>
            <a className="kl-choice" key={id} aria-current={id===strategy?'page':undefined} href={mapless(id)}>
              <strong>0{i+1}　{strategies[id][0]}</strong><p>{strategies[id][1]}</p>
            </a>)}
          <h2>同机位光照</h2>
          {[0,90,180,-1].map(n=><button key={n} aria-pressed={light===n} onClick={()=>{view.current?.light(n);setLight(n)}}>{n<0?'环境光':n+'°'}</button>)}
          <p>调光只影响画面。策略尚未运行，没有深度和里程计输入，所有未观测区域均禁止进入。</p>
          <button onClick={save}>导出当前状态 ↓</button>
        </aside>
        <section className="viewport-center">
          <canvas ref={ref} aria-label="沟边固定机位，可拖动环视"/>
          <span className="kl-tag">电缆沟　/　{state}</span>
        </section>
        <Evaluator/>
      </main>
      <footer className="protocol-footer"><b>STOP　·　{reason}</b>　 无运动输出　 /　 尚无测量回合　 /　 简化物理，非 PhysX</footer>
    </div>
  </div>
}
