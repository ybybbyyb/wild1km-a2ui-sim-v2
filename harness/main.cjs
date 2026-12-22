const {BrowserWindow,app,session}=require('electron')
const fs=require('fs'),path=require('path')
const out=process.env.MOBILE_OUT
app.setPath('userData',path.join(out,'profile'))
app.enableSandbox()
app.commandLine.appendSwitch('use-angle','swiftshader')
const sleep=ms=>new Promise(r=>setTimeout(r,ms))
app.whenReady().then(async()=>{
 const win=new BrowserWindow({width:1320,height:900,show:true,webPreferences:{contextIsolation:true,nodeIntegration:false,sandbox:true,backgroundThrottling:false}})
 const origin='http://127.0.0.1:5594'
 session.defaultSession.webRequest.onBeforeRequest({urls:['http://*/*','https://*/*','ws://*/*','wss://*/*']},(r,cb)=>cb({cancel:new URL(r.url).origin!==origin}))
 const wc=win.webContents
 await wc.loadURL('about:blank')
 console.log('ready')
 wc.debugger.attach('1.3')
 const send=(m,p={})=>wc.debugger.sendCommand(m,p)
 const js=s=>wc.executeJavaScript(s)
 const info=()=>js(`(()=>{
 const el=s=>document.querySelector(s),box=s=>el(s)?.getBoundingClientRect().toJSON()
 return {screen:[innerWidth,innerHeight],touch:navigator.maxTouchPoints,gl:document.body.dataset.webgl,sw:!!navigator.serviceWorker.controller,stats:window.reviewStats,strip:el('.notice')?.innerText,buttons:['#pause-local','#immerse','#left','#right','.notice'].map(box),step:el('#m-state')?.dataset.step,state:el('#m-state')?.dataset.status,canvas:box('canvas.webgl, .webgl-canvas-host canvas'),left:box('.sidebar-left'),right:box('.sidebar-right'),overflow:document.body.scrollWidth>innerWidth,loaded:performance.getEntriesByType('resource').filter(r=>r.name.includes('solid_trench')).map(r=>r.name.split('/').pop())}
 })()`)
 const report={}
 async function snap(id,save=false){
  const data=await info();report[id]=data;fs.writeFileSync(path.join(out,'results.json'),JSON.stringify(report,null,2))
  console.log(id,JSON.stringify([data.screen,data.state,data.stats?.step,data.stats?.fps,data.stats?.scale,data.stats?.distance,data.strip,data.loaded]))
  if(save){
   const pic=await send('Page.captureScreenshot',{format:'png',captureBeyondViewport:true,clip:{x:0,y:0,width:data.screen[0],height:data.screen[1],scale:1}})
   fs.writeFileSync(path.join(out,id+'.png'),Buffer.from(pic.data,'base64'))
  }
 }
 async function size(w,h){await send('Emulation.setDeviceMetricsOverride',{width:w,height:h,deviceScaleFactor:1,mobile:true,screenWidth:w,screenHeight:h});await sleep(750)}
 const touch=(type,points)=>send('Input.dispatchTouchEvent',{type:'touch'+type,touchPoints:points.map(([x,y],id)=>({x,y,id,radiusX:2,radiusY:2,force:.7}))})
 async function tap(sel){const p=await js(`(()=>{const b=document.querySelector('${sel}').getBoundingClientRect();return [b.x+b.width/2,b.y+b.height/2]})()`);await touch('Start',[p]);await touch('End',[]);await sleep(1000)}
 console.log('attach')
 await send('Emulation.setTouchEmulationEnabled',{enabled:true,maxTouchPoints:5})
 console.log('touch')
 await size(390,844)
 console.log('size')
 await wc.loadURL(origin+'/?scene=indoor_kosmo1124&visual=solid&nav=mapped&measure=1')
 for(let i=0;i<60;i++){if(await js('!!window.reviewStats?.ready'))break;await sleep(500)}
 await sleep(2300)
 await snap('phone390',true)
 await touch('Start',[[125,364]])
 for(const x of [160,190,230,260])await touch('Move',[[x,373]])
 await touch('End',[]);await sleep(1150);await snap('drag')
 await touch('Start',[[151,401],[239,401]])
 for(const x of [15,32,56,76])await touch('Move',[[151-x,401],[239+x,401]])
 await touch('End',[]);await sleep(1250);await snap('pinch',true)
 await tap('#left');await snap('controller',true);await tap('#left')
 await tap('#right');await snap('telemetry',true);await tap('#right')
 await tap('#pause-local');await snap('started')
 await tap('#immerse');await snap('focus',true)
 await size(844,390);await snap('rotate',true)
 await tap('#immerse');await snap('exit')
 await tap('#pause-local');await snap('paused');await sleep(1400);await snap('pause-check')
 for(const [w,h] of [[360,800],[800,360],[430,932],[932,430],[800,1280],[1280,800]]){await size(w,h);await snap('size-'+w+'x'+h,true)}
 await send('Network.enable')
 await send('Network.emulateNetworkConditions',{offline:true,latency:0,downloadThroughput:0,uploadThroughput:0})
 await sleep(1300);await snap('offline',true)
 await send('Network.emulateNetworkConditions',{offline:false,latency:0,downloadThroughput:-1,uploadThroughput:-1})
 wc.reload()
 await sleep(8000);await snap('repeat',false)
 await send('Network.emulateNetworkConditions',{offline:true,latency:0,downloadThroughput:0,uploadThroughput:0})
 wc.reload();await sleep(11000);await snap('offline-boot',true)
 console.log('cache',await js("navigator.serviceWorker.ready.then(async()=>[!!navigator.serviceWorker.controller,(await caches.keys()).length])"))
 await send('Network.emulateNetworkConditions',{offline:false,latency:0,downloadThroughput:-1,uploadThroughput:-1})
 await send('Network.disable')
 await size(360,800)
 await send('Page.enable')
 await send('Page.addScriptToEvaluateOnNewDocument',{source:"(()=>{const b=Object.assign(new EventTarget(),{level:.09,charging:false});Object.defineProperty(navigator,'getBattery',{value:async()=>b})})()"})
 await wc.loadURL(origin+'/')
 for(let i=0;i<50;i++){if(await js("!!document.querySelector('#pause-local')"))break;await sleep(300)}
 await sleep(3800)
 await js(`(async()=>{const b=await navigator.getBattery();Object.defineProperties(b,{level:{value:0.09,configurable:true},charging:{value:false,configurable:true}});b.dispatchEvent(new Event('levelchange'))})()`)
 await sleep(600)
 const label=await js("document.querySelector('.notice').innerText")
 console.log('synthetic 9 percent',JSON.stringify(label))
 if(!label.includes('低电 9%'))throw Error('simulated battery')
 await send('Page.captureScreenshot',{format:'png'}).then(x=>fs.writeFileSync(path.join(out,'mock-low.png'),Buffer.from(x.data,'base64')))
 await wc.loadURL(origin+'/?scene=indoor_kosmo1124&visual=solid&nav=mapless&strategy=frontier')
 for(let i=0;i<50;i++){if(await js("document.body.innerText.includes('拖动环视')"))break;await sleep(300)}
 const text=await js("document.body.innerText")
 console.log('preview',text.includes('拖动环视'),text.includes('NO_OBSERVATION'),text.includes('STOP'))
 if(!text.includes('拖动环视')||!text.includes('STOP')||!text.includes('NO_OBSERVATION'))throw Error('no-map preview')
}).catch(e=>{console.error(e);process.exitCode=1}).finally(()=>app.quit())
