import * as THREE from 'three'

// Local survey axes are X, Y, Z. Three.js uses X, Z, -Y.
// Rotate the previous sunlight about the vertical without varying elevation or power.
const base = new THREE.Vector3(-82,88,36)
const height0 = THREE.MathUtils.radToDeg(Math.atan2(88,Math.hypot(82,36)))
const presets = [
  ['original','原光照',0], ['side','转 90°',90], ['reverse','转 180°',180], ['ambient','仅环境光',0]
] as const
export function walkLighting(hud: HTMLElement, renderer: THREE.WebGLRenderer, sun: THREE.DirectionalLight) {
 const panel = document.createElement('div')
 panel.className = 'kw-light'
 panel.innerHTML = `
  <div role="group" aria-label="同机位光照对照">
    ${presets.map(([id,title])=>`<button type="button" data-light="${id}">${title}</button>`).join('')}
    <button type="button" data-tune aria-expanded="false">调光 ▾</button>
  </div>
  <section hidden>
    <label>水平转角<input type="range" min="-180" max="180" step="1" value="0"><span></span></label>
    <label>太阳高度<input type="range" min="12" max="85" step="1" value="45"><span></span></label>
    <label>太阳强度<input type="range" min="0" max="4" step=".05" value="2.15"><span></span></label>
    <label>曝光<input type="range" min=".4" max="1.6" step=".01" value=".86"><span></span></label>
    <p>转角相对原光照。选择预设会复位高度、强度和曝光。</p>
  </section>`
 hud.appendChild(panel)
 const buttons = Array.from(panel.querySelectorAll<HTMLButtonElement>('[data-light]'))
 const sliders = Array.from(panel.querySelectorAll<HTMLInputElement>('input'))
 const output = panel.querySelectorAll('span')
 const tune = panel.querySelector<HTMLButtonElement>('[data-tune]')!
 const section = panel.querySelector('section')!
 const offset = base.clone()
 let angle=0, elevation=height0, power=2.15, exposure=.86
 function apply(id:string){
  const a=THREE.MathUtils.degToRad(angle), e=THREE.MathUtils.degToRad(elevation)
  offset.copy(base).applyAxisAngle(new THREE.Vector3(0,1,0),a)
  offset.y=0
  offset.setLength(base.length()*Math.cos(e))
  offset.y=base.length()*Math.sin(e)
  buttons.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.light===id)))
  const values=[angle,elevation,power,exposure]
  values.forEach((v,i)=>{
   sliders[i].value=String(v)
   output[i].textContent=i<2?Math.round(v)+'°':v.toFixed(2)
  })
  renderer.shadowMap.needsUpdate=true
 }
 function preset(id:string) {
  const item=presets.find(p=>p[0]===id)??presets[0]
  angle=item[2];elevation=height0;power=item[0]==='ambient'?0:2.15;exposure=.86
  apply(item[0])
 }
 buttons.forEach(b=>b.onclick=()=>preset(b.dataset.light!))
 sliders.forEach((sl,i)=>sl.oninput=()=>{
   const values=[angle,elevation,power,exposure]
   values[i]=sl.valueAsNumber
   ;[angle,elevation,power,exposure]=values
   apply('')
 })
 tune.onclick=()=>{
  section.hidden=!section.hidden
  tune.setAttribute('aria-expanded',String(!section.hidden))
  tune.textContent=section.hidden?'调光 ▾':'收起 ▴'
 }
 preset(new URLSearchParams(location.search).get('light')??'original')
 return {
  update(cloud:boolean){
   panel.hidden=cloud
   if(cloud)return
   sun.position.copy(sun.target.position).add(offset)
   sun.intensity=power
   renderer.toneMappingExposure=exposure
  }
 }
}
