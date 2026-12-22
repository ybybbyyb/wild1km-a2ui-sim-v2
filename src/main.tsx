import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import { injectBasicCatalogStyles } from '@a2ui/web_core/catalogs/basic/v1'
import './styles/theme.css'
import { mapped, selectMode } from './kosmo/scene'

if(!location.search)history.replaceState(null,'','/?scene=indoor_kosmo1124&visual=solid&nav=mapped')
if('serviceWorker'in navigator)void navigator.serviceWorker.register('/sw.js')
injectBasicCatalogStyles()
const root = createRoot(document.getElementById('root')!)
async function boot() {
  const probe=document.createElement('canvas').getContext('webgl2')
  if(!probe){root.render(<div className="loading-screen">WebGL 2 不可用 · 仿真已停止</div>);return}
  document.body.dataset.webgl=String(probe.getParameter(probe.MAX_TEXTURE_SIZE))
  probe.getExtension('WEBGL_lose_context')?.loseContext()
  const mode = selectMode(location.search)
  if(mode==='mapped' && new URLSearchParams(location.search).get('bench')==='1'){
    const {Bench}=await import('./kosmo/Bench')
    root.render(<Bench/>)
  }else if (mode === 'invalid') {
    root.render(<div className="loading-screen">参数冲突 · 已停止加载。<a href={mapped}>返回有图 V4</a></div>)
  } else if (mode === 'mapped') {
    const {default:App} = await import('./App')
    root.render(<StrictMode><App /></StrictMode>)
  } else {
    const {MaplessLab} = await import('./kosmo/MaplessLab')
    root.render(<MaplessLab strategy={mode}/>)
  }
}
void boot().catch(() => root.render(<div className="loading-screen">候选加载失败 · 已停止</div>))
