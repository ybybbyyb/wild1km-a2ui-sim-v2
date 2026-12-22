import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import { injectBasicCatalogStyles } from '@a2ui/web_core/catalogs/basic/v1'
import './styles/theme.css'
import { mapped, selectMode } from './kosmo/scene'

injectBasicCatalogStyles()
const root = createRoot(document.getElementById('root')!)
async function boot() {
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
