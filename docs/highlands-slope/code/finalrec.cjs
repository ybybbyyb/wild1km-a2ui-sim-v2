const fs=require('fs'),launch=require('../browser.cjs');
const O=process.env.O,tag=process.argv[2]||'capture';
fs.mkdirSync(tag,{recursive:true});
(async()=>{
const b=await launch();
try{
 const p=await b.newPage({viewport:{width:1904,height:1071},deviceScaleFactor:1920/1904});
 p.on('pageerror',e=>console.log('error',e.message.slice(0,470)));p.on('console',m=>{if(m.type()==='error')console.log(m.type(),m.text().slice(0,380))});
 await p.route('**/*',r=>r.request().url().startsWith('http://127.0.0.1:5398/')?r.continue():r.abort());
 await p.goto('http://127.0.0.1:5398/?scene=highlands_1km');
 await p.waitForSelector('.pick-goal',{timeout:25000});
 await p.waitForTimeout(2200);
 const slider=p.locator('input[type=range]');
 if(await slider.count()===1){
  console.log('slider',await slider.first().evaluate(e=>e.outerHTML.slice(0,190)));
  await slider.first().press('End',{timeout:3500});
  await p.getByText('开始 RSI 导航',{exact:true}).first().scrollIntoViewIfNeeded();
  await p.waitForTimeout(700);
 }
 
 const wait=n=>p.waitForTimeout(n);
 await p.evaluate(async()=>{
  const s=(await import('/src/sim/runtimeStore.ts')).simRuntimeStore;
  const pointer=document.createElement('div');
  pointer.style.cssText='width:32px;height:38px;position:fixed;z-index:2147483647;top:0;left:0;pointer-events:none;filter:drop-shadow(1px 2px 2px #0009)';
  pointer.innerHTML='<svg width="31" height="38" viewBox="0 0 31 38"><path d="M2 2 L4 31 L11 24 L17 36 L23 33 L17 21 L28 21 Z" fill="white" stroke="#102532" stroke-width="2" stroke-linejoin="round"/></svg>';
  pointer.style.visibility='hidden';document.body.append(pointer);
  if(s.terrain.obstacles.filter(o=>o.kind==='trees').length!==2449)throw Error('Unexpected Highlands version');window.__t=[];window.__ui=[];
  document.addEventListener('mousemove',e=>{pointer.style.transform='translate('+(e.clientX-2)+'px,'+(e.clientY-2)+'px)';pointer.style.visibility='visible'},true);
  document.addEventListener('pointerdown',e=>{
    const ring=document.createElement('div');ring.style.cssText='position:fixed;z-index:2147483646;border:4px solid #44f8e3;pointer-events:none;border-radius:50%;height:48px;width:48px;left:'+(e.clientX-24)+'px;top:'+(e.clientY-24)+'px';document.body.append(ring);
    ring.animate([{transform:'scale(.3)',opacity:1},{transform:'scale(1.35)',opacity:0}],650);setTimeout(()=>ring.remove(),680);
    window.__ui.push({at:Date.now(),x:e.clientX,y:e.clientY,target:e.target.closest('button')?.innerText||e.target.closest('svg')?.ariaLabel})
  },true);
  let last=-1;
  function measure(){
   const r=s.engine.getSnapshot();
   if(last===r.stepCount&&r.status==='running')return;
   last=r.stepCount;
   window.__t.push({at:Date.now(),i:r.stepCount,t:r.simTimeSec,gt:[...r.poseGt],slam:[...r.poseSlam],v:r.velocityMps,status:r.status,goal:s.engine.getConfig().customGoal,outcome:r.outcome,contacts:r.contactEventCount,pen:r.maxPenetrationM,walk:r.pathLengthM,left:r.remainingDistM,slope:r.currentSlopeDeg,ate:r.ateM,gnss:r.perception?.gnss?.accepted,backend:r.rsiNavState.activeBackend});
  }
  s.subscribeFrame(measure);measure();window.__cfg=()=>s.engine.getConfig();
 });
 const cd=await p.context().newCDPSession(p);
 const frames=[];let n=0;
 cd.on('Page.screencastFrame',e=>{
   cd.send('Page.screencastFrameAck',{sessionId:e.sessionId}).catch(()=>{});
   fs.writeFileSync(tag+'/'+String(n).padStart(5,'0')+'.jpg',Buffer.from(e.data,'base64'));
   frames.push([n++,e.metadata.timestamp*1000]);
 });
 await cd.send('Page.startScreencast',{format:'jpeg',quality:92,maxWidth:1920,maxHeight:1080,everyNthFrame:2});
 async function center(l){const a=await l.boundingBox();return [a.x+a.width*.5,a.y+a.height*.5]}
 let x=807,y=445;await p.mouse.move(x,y);
 async function move(X,Y,duration=760){
   const t=Date.now(),sx=x,sy=y;
   while(true){
    const u=Math.min(1,(Date.now()-t)/duration),v=u*u*(3-2*u);
    await p.mouse.move(sx+(X-sx)*v,sy+(Y-sy)*v);
    if(u===1)break;await wait(18)
   }
   x=X;y=Y
 }
 async function tap(...to){await move(...to);await wait(330);await p.mouse.down();await wait(110);await p.mouse.up();await wait(690)}
 await wait(1350);await tap(...await center(p.locator('.pick-goal')));
 const map=p.locator('.v5-raster svg');await map.waitFor();
 const box=await map.boundingBox();
 await move(box.x+.29*box.width,box.y+.8525*box.height);
 await tap(Math.round(box.x+.18*box.width),Math.round(box.y+.534*box.height),1720);await wait(800);
 await tap(...await center(p.getByText('设为目标',{exact:true})));
 await wait(950);
 const cfg=await p.evaluate(()=>window.__cfg());console.log('cfg',cfg.sceneId,cfg.slamId,cfg.customGoal,cfg.speedMultiplier);
 if(cfg.customGoal?.join()!=="-320,-34"||Math.hypot(cfg.customGoal[0]+210,cfg.customGoal[1]+352.5)<300)throw Error('invalid goal');
 await tap(...await center(p.getByText('开始 RSI 导航',{exact:true}).first()));
 await move(1904,1071,970);
 let prev=0,stale=0;
 for(let k=0;k<230;k++){
  const s=await p.evaluate(()=>window.__t.at(-1));
  if(k%7===0||s.status!=='running'){
   console.log(n,k,s.status,s.t.toFixed(1),s.left.toFixed(2),s.contacts);
   const state=await p.evaluate(()=>({trace:window.__t,actions:window.__ui}));fs.writeFileSync(tag+'/log.json',JSON.stringify({cfg,...state,frames}));
  }
  if(s.status!=='running')break;
  stale=s.walk-prev<.005?stale+1:0;prev=s.walk;if(stale>12)break;
  await wait(1000)
 }
 await wait(2650);await cd.send('Page.stopScreencast');
 const state=await p.evaluate(()=>({trace:window.__t,actions:window.__ui}));fs.writeFileSync(tag+'/log.json',JSON.stringify({cfg,...state,frames}));
 console.log(n,state.trace.at(-1));
}finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
