import { walkLighting } from './walkLighting'
import * as THREE from 'three'
import type { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import './solidWalk.css'

const q = new URLSearchParams(typeof location === 'undefined' ? '' : location.search)
export const solidMode = q.get('visual') === 'solid'
export const walkMode = solidMode && q.get('walk') === '1' && q.get('scene') === 'indoor_kosmo1124'
export const kosmoUrl='?scene=indoor_kosmo1124'
export const solidUrl=kosmoUrl+'&visual=solid'
export const walkUrl=solidUrl+'&walk=1'

// Coordinates are in the local scan frame, metres, Z-up. Yaw starts at +X.
const stops: [string, number, number, number, number][] = [
 ['主通道',18.4,-15,116,1], ['GIS 设备',15,14,151,-5], ['电缆沟',22.3,-3.5,45,-30],
 ['汇控柜',7.7,24.6,-73,-8], ['吊车',16,-3,123,10], ['三轮车',-10,-25.6,143,-14]
]
const route = [
 [10,-24,55,-5],[16,-24,99,0],[18.4,-20,121,1],[18.4,-12,104,-4],
 [18,-6,46,-6],[21,-3,31,-16],[22,1,-54,-27],[22,3,63,0],
 [22.7,5,109,5],[22.7,13,115,15],[22.7,18,161,7]
]
const length = route.map(()=>0)
for(let i=1;i<route.length;i++)length[i]=length[i-1]+Math.hypot(route[i][0]-route[i-1][0],route[i][1]-route[i-1][1])
const rad=Math.PI/180
export function mountWalk(host:HTMLElement, renderer:THREE.WebGLRenderer, camera:THREE.PerspectiveCamera, controls:OrbitControls, scene:THREE.Scene, sun:THREE.DirectionalLight, setCloud:(on:boolean)=>void, loaded:()=>boolean, sampleZ?:(x:number,y:number)=>number){
 const canvas=renderer.domElement
 const hud=document.createElement('section')
 hud.className='kw'
 hud.innerHTML=`
  <div class="kw-head"><div class="kw-title"><i></i><strong>KOSMO <b>1124</b></strong><span>Solid 漫游</span></div>
   <div class="kw-tabs"><button data-cloud>激光点云</button><a href="${solidUrl}">A2UI 控制台</a><a href="${kosmoUrl}">原版</a></div></div>
  <aside><canvas width="320" height="380" aria-label="漫游位置图"></canvas><output>加载中</output></aside>
  <div class="kw-bottom"><div class="kw-help">W A S D 移动　·　拖动环视　·　Shift 加速　·　方向键转向　·　R 复位</div>
  <nav><button class="kw-play">▶ 自动漫游</button><button data-over>全站</button>${stops.map(([label],i)=>'<button data-stop="'+i+'">'+label+'</button>').join('')}</nav></div>
  <div class="kw-load">正在载入站区模型…</div>
  <div class="kw-pad"><button data-key="KeyW">↑</button><button data-key="KeyA">←</button><button data-key="KeyS">↓</button><button data-key="KeyD">→</button></div>`
 host.appendChild(hud)
 const light=walkLighting(hud,renderer,sun)
 const get=<T extends HTMLElement=HTMLElement>(s:string)=>hud.querySelector<T>(s)!
 const play=get('.kw-play'),load=get('.kw-load'),status=get('output'),map=get<HTMLCanvasElement>('canvas'),ctx=map.getContext('2d')!
 const abort=new AbortController(), opt={signal:abort.signal}
 const sky=new THREE.Mesh(new THREE.SphereGeometry(850,32,16),new THREE.ShaderMaterial({
   vertexShader:'varying vec3 v; void main(){v=position; gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}',
   fragmentShader:'varying vec3 v; void main(){float h=smoothstep(-.06,.7,normalize(v).y);gl_FragColor=vec4(mix(vec3(.86,.9,.92),vec3(.26,.54,.80),sqrt(h)),1.);}',
   side:THREE.BackSide,depthWrite:false
 }))
 sky.renderOrder=-2
 scene.add(sky)
 let grid:Uint8Array|undefined, dead=false,ready=false, cloud=false
 let x=0,y=0,yaw=0,pitch=0,z=0,orbit=false,playing=false,s=0,step=0,drag=-1,px=0,py=0,lastMap=0
 const keys=new Set<string>(), bg=document.createElement('canvas')
 bg.width=320; bg.height=380
 const ground=(x:number,y:number)=>{
   const i=Math.round((x+56)*10),j=Math.round((y+50)*10)
   if(!grid||i<0||i>=960||j<0||j>=1340)return 0
   return grid[j*960+i]
 }
 function eyeHeight(){
   const z0 = sampleZ?.(x,y)
   return (z0 !== undefined && Number.isFinite(z0) ? z0 : (ground(x,y)-110)*.01)+1.64
 }
 function error(){if(!dead)load.innerHTML='模型或步行地图加载失败　<a href="">重新载入</a>　<a href="'+kosmoUrl+'">原版</a>'}
 window.addEventListener('kosmo-load-error',error,opt)
 fetch('/assets/indoor-scans/indoor_kosmo1124/walk.bin',opt).then(r=>r.arrayBuffer()).then(b=>{
   if(b.byteLength!==960*1340)throw Error('walk map size')
   grid=new Uint8Array(b)
   const c=bg.getContext('2d')!
   c.fillStyle='#0e2330'; c.fillRect(0,0,320,380); c.fillStyle='#385462'
   for(let j=0;j<380;j++)for(let i=0;i<320;i++)if(ground(i/2.8-65,84-j/2.8))c.fillRect(i,j,1,1)
   c.lineWidth=3;c.strokeStyle='#efb355';c.setLineDash([5,5]);c.beginPath()
   for(const [a,b] of route)c.lineTo((a+65)*2.8,(84-b)*2.8)
   c.stroke()
   for(const [,a,b]of stops){c.fillStyle='#e3edf0';c.beginPath();c.arc((a+65)*2.8,(84-b)*2.8,4,0,7);c.fill()}
   select(0)
 }).catch(error)
 function updateMap(){
   ctx.drawImage(bg,0,0)
   if(!orbit){
    ctx.save();ctx.translate((x+65)*2.8,(84-y)*2.8);ctx.rotate(-yaw)
    ctx.fillStyle='#55f7d7';ctx.strokeStyle='#091621';ctx.lineWidth=2;ctx.beginPath()
    ctx.moveTo(19,0);ctx.lineTo(-10,11);ctx.lineTo(-5,0);ctx.lineTo(-10,-11);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore()
   }
   status.textContent=orbit?'拖动旋转 · 滚轮缩放':playing?'自动漫游  '+Math.round(s)+' / '+Math.round(length.at(-1)!)+' m':x.toFixed(1)+' , '+y.toFixed(1)+' m'
 }
 function pause(reset=false){playing=false;if(reset)s=0;play.textContent=s>0?'▶ 继续漫游':'▶ 自动漫游';play.classList.remove('sel')}
 function projection(fov:number){camera.fov=fov;camera.near=.055;camera.updateProjectionMatrix()}
 function mark(b?:HTMLElement){hud.querySelectorAll('nav button').forEach(e=>e.classList.toggle('sel',e===b))}
 function select(i:number){
   keys.clear();tap=''
   pause(true);orbit=false;controls.enabled=false;projection(68)
   const [,a,b,h,t]=stops[i];x=a;y=b;yaw=h*rad;pitch=t*rad;z=eyeHeight()
   mark(get('[data-stop="'+i+'"]'))
 }
 function overview(){
   pause(true);orbit=true;controls.enabled=true;projection(48)
   controls.target.set(-6,9,-14);camera.position.set(104,84,66);controls.update();mark(get('[data-over]'))
 }
 function tour(){
   if(playing){pause();return}
   orbit=false;controls.enabled=false;projection(68)
   playing=true;mark(play);play.textContent='Ⅱ 暂停漫游';follow(0);z=eyeHeight()
 }
 function follow(dt:number){
   s=Math.min(length.at(-1)!,s+dt*1.85)
   let i=1;while(i<length.length-1&&length[i]<s)i++
   const t=(s-length[i-1])/(length[i]-length[i-1]),a=route[i-1],b=route[i]
   x=a[0]+(b[0]-a[0])*t;y=a[1]+(b[1]-a[1])*t
   const k=t*t*(3-2*t)
   yaw=(a[2]+(b[2]-a[2])*k)*rad;pitch=(a[3]+(b[3]-a[3])*k)*rad
   if(s>=length.at(-1)!)pause(true)
 }
 play.onclick=tour;get('[data-over]').onclick=overview
 hud.querySelectorAll<HTMLButtonElement>('[data-stop]').forEach(b=>b.onclick=()=>select(Number(b.dataset.stop)))
 get('[data-cloud]').onclick=()=>{
   cloud=!cloud;sky.visible=!cloud;setCloud(cloud);get('[data-cloud]').textContent=cloud?'返回 Solid':'激光点云'
   renderer.shadowMap.needsUpdate=true
 }
 const cancel=()=>{if(playing||s)pause(true);mark()}
 canvas.addEventListener('pointerdown',e=>{if(!orbit&&ready){cancel();drag=e.pointerId;canvas.setPointerCapture(drag);px=e.clientX;py=e.clientY}},opt)
 canvas.addEventListener('pointermove',e=>{if(e.pointerId===drag&&!orbit){yaw-=(e.clientX-px)*.004;pitch=THREE.MathUtils.clamp(pitch-(e.clientY-py)*.004,-1.5,1.5);px=e.clientX;py=e.clientY}},opt)
 canvas.addEventListener('lostpointercapture',()=>drag=-1,opt)
 let tap=''
 const move=(key:string)=>{if(orbit)select(0);cancel();if(!keys.has(key))tap=key;keys.add(key)}
 window.addEventListener('keydown',e=>{
   if(e.target instanceof HTMLInputElement && e.code.startsWith('Arrow'))return
   if(e.metaKey||e.ctrlKey||e.altKey||!ready)return
   if(e.code==='KeyR'){select(0);return}
   if(e.code==='Escape'){if(orbit)select(0);else pause();return}
   if(/^Key[WASD]$|^Arrow|^Shift/.test(e.code)){e.preventDefault();move(e.code)}
 },opt)
 window.addEventListener('keyup',e=>keys.delete(e.code),opt)
 window.addEventListener('blur',()=>{keys.clear();drag=-1},opt)
 hud.querySelectorAll<HTMLButtonElement>('[data-key]').forEach(b=>{
   b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);move(b.dataset.key!)}
   b.onlostpointercapture=()=>keys.delete(b.dataset.key!)
 })
 controls.enabled=false
 const pressed=(k:string)=>Number(keys.has(k)||tap===k)
 return {tick(dt:number){
   if(!ready){
    if(!grid||!loaded())return
    ready=true;load.remove();select(0)
    renderer.shadowMap.autoUpdate=false;renderer.shadowMap.needsUpdate=true
   }
   if(!orbit){
    if(playing)follow(dt)
    yaw+=(pressed('ArrowLeft')-pressed('ArrowRight'))*dt*1.7
    pitch=THREE.MathUtils.clamp(pitch+(pressed('ArrowUp')-pressed('ArrowDown'))*dt*1.35,-1.5,1.5)
    let f=pressed('KeyW')-pressed('KeyS'),r=pressed('KeyD')-pressed('KeyA')
    const speed=keys.has('ShiftLeft')||keys.has('ShiftRight')?4.6:2.05,travel=dt*speed/Math.max(1,Math.hypot(f,r))
    if(f||r){
      const n=Math.ceil(travel/.04)
      for(let i=0;i<n;i++){
       const a=x+travel*(f*Math.cos(yaw)+r*Math.sin(yaw))/n,b=y+travel*(f*Math.sin(yaw)-r*Math.cos(yaw))/n
       if(ground(a,y))x=a
       if(ground(x,b))y=b
      }
      step+=dt*speed
    }
    tap=''
    z+=(eyeHeight()-z)*(1-Math.exp(-12*dt))
    camera.position.set(x,z+((f||r) ? .012*Math.sin(step*8):0),-y)
    camera.lookAt(x+Math.cos(yaw)*Math.cos(pitch),camera.position.y+Math.sin(pitch),-y-Math.sin(yaw)*Math.cos(pitch))
   }
   light.update(cloud)
   sky.position.copy(camera.position)
   if(performance.now()-lastMap>90){updateMap();lastMap=performance.now()}
 },dispose(){dead=true;abort.abort();sky.geometry.dispose();sky.material.dispose();hud.remove()}}
}
