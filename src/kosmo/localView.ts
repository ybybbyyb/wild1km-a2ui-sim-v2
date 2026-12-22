import * as T from 'three'
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js'
import {visual} from './scene'

// Fixed position. Dragging changes only the direction of the preview camera.
export function mountLocal(canvas:HTMLCanvasElement, report:(s:string)=>void) {
  const r = new T.WebGLRenderer({canvas,antialias:true})
  r.setPixelRatio(Math.min(devicePixelRatio,1.5))
  r.toneMapping=T.ACESFilmicToneMapping
  r.toneMappingExposure=.86
  const s = new T.Scene(), c=new T.PerspectiveCamera(68,1,.06,160)
  s.background=new T.Color(0xcfdcf0)
  const [x,y,z]=visual.eye
  c.position.set(x,z,-y)
  let yaw:number=visual.yaw,pitch:number=visual.pitch,dead=false
  const sun=new T.DirectionalLight(0xfff9ee,2.15)
  r.shadowMap.enabled=true
  r.shadowMap.type=T.PCFSoftShadowMap
  sun.castShadow=true
  sun.shadow.mapSize.set(2048,2048)
  Object.assign(sun.shadow.camera,{left:-22,right:22,top:22,bottom:-22,near:2,far:270})
  sun.shadow.camera.updateProjectionMatrix()
  sun.shadow.bias=-.0005
  sun.shadow.normalBias=.06
  sun.target.position.set(x,0,-y)
  s.add(sun.target)
  sun.position.set(-82,88,36).add(sun.target.position)
  s.add(sun,new T.HemisphereLight(0xd6e6f8,0x6e5a44,.72))
  const rad=Math.PI/180
  function draw(){
    if(dead)return
    c.lookAt(x+Math.cos(yaw*rad),z+Math.tan(pitch*rad),-y-Math.sin(yaw*rad))
    r.render(s,c)
  }
  const resize=new ResizeObserver(()=>{
    const w=Math.max(1,canvas.clientWidth),h=Math.max(1,canvas.clientHeight)
    r.setSize(w,h,false); c.aspect=w/h;c.updateProjectionMatrix();draw()
  })
  resize.observe(canvas)
  const abort=new AbortController(),{signal}=abort
  canvas.addEventListener('pointerdown',e=>canvas.setPointerCapture(e.pointerId),{signal})
  canvas.addEventListener('pointermove',e=>{
    if(!canvas.hasPointerCapture(e.pointerId))return
    yaw-=e.movementX*.17
    pitch=T.MathUtils.clamp(pitch+e.movementY*.17,-75,50)
    draw()
  },{signal})
  const material=new T.MeshStandardMaterial({vertexColors:true,roughness:.78,metalness:.08,side:T.DoubleSide})
  function free(group:T.Object3D) {
    group.traverse(m=>{if(m instanceof T.Mesh){m.geometry.dispose(); for(const mat of [m.material].flat())mat.dispose()}})
  }
  void (async()=>{
    const res=await fetch(visual.url,{signal})
    if(!res.ok)throw Error()
    const buf=await res.arrayBuffer()
    const digest=await crypto.subtle.digest('SHA-256',buf)
    if(Array.from(new Uint8Array(digest),v=>v.toString(16).padStart(2,'0')).join('')!==visual.sha)throw Error()
    if(dead)return
    const {scene}=await new GLTFLoader().parseAsync(buf,'')
    if(dead){free(scene);return}
    scene.rotation.x=-Math.PI/2
    scene.traverse(m=>{
      if(m instanceof T.Mesh){
        for(const mat of [m.material].flat())mat.dispose()
        m.material=material; m.castShadow=true; m.receiveShadow=true
      }
    })
    s.add(scene);draw();report('拖动环视 · 位置固定')
  })().catch(()=>{if(!dead)report('资产校验或加载失败 · 已停止')})
  return {
    light:(angle:number)=>{
      r.shadowMap.enabled=true
  r.shadowMap.type=T.PCFSoftShadowMap
  sun.castShadow=true
  sun.shadow.mapSize.set(2048,2048)
  Object.assign(sun.shadow.camera,{left:-22,right:22,top:22,bottom:-22,near:2,far:270})
  sun.shadow.camera.updateProjectionMatrix()
  sun.shadow.bias=-.0005
  sun.shadow.normalBias=.06
  sun.target.position.set(x,0,-y)
  s.add(sun.target)
  sun.position.set(-82,88,36).add(sun.target.position).applyAxisAngle(new T.Vector3(0,1,0),angle*rad).add(sun.target.position)
      sun.intensity=angle===-1?0:2.15
      draw()
    },
    dispose:()=>{dead=true;abort.abort();resize.disconnect();free(s);sun.shadow.dispose();material.dispose();r.dispose()}
  }
}
