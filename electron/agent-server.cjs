const {app,ipcMain} = require('electron')
const fs = require('node:fs')
const net = require('node:net')
const {endpoint} = require('./agent-path.cjs')
const pages = {
  mapped:'kosmo://local/index.html?scene=indoor_kosmo1124&visual=solid&nav=mapped',
  trench:'kosmo://local/trench_candidate.html'
}
const sleep = ms => new Promise(resolve=>setTimeout(resolve,ms))
const commands = ['info','page','status','list','select','route','reset','play','pause','step','run','plan','track','probe','sweep','screenshot','quit']

function serve(win, session, isolated) {
  const {socket} = endpoint(session)
  const wc = win.webContents
  const clients = new Set()
  let id=0, pending, idle, busy=false, closed=false
  function reply(event,n,data) {
    if (event.sender!==wc || event.senderFrame!==wc.mainFrame || n!==pending?.id) return
    pending.finish(data)
  }
  function abort(){ pending?.finish({error:'PAGE_CHANGED'}) }
  ipcMain.on('kosmo:reply',reply)
  wc.on('did-start-navigation',abort)
  function ask(args) {
    if(closed || wc.isDestroyed()) throw Error('CLOSED')
    return new Promise((resolve,reject)=>{
      const n=++id
      const timer=setTimeout(()=>{pending=undefined;reject(Error('COMMAND_TIMEOUT'))},25000)
      pending={id:n,finish(data){clearTimeout(timer);pending=undefined;resolve(data)}}
      try { wc.send('kosmo:request',n,args) }
      catch(e) {clearTimeout(timer);pending=undefined;reject(e)}
    })
  }
  async function dispatch(args) {
    const [cmd,param]=args
    if(!commands.includes(cmd)) throw Error('UNKNOWN_COMMAND')
    if(cmd==='route' && !isolated) throw Error('Use an isolated session')
    if(cmd==='info' && args.length!==1)throw Error('Unexpected arguments')
    if(cmd==='info') return {build:'R12-agent-v1',commands:isolated?commands:commands.filter(c=>!['route','quit'].includes(c)),isolated,pid:process.pid,webgl:app.getGPUFeatureStatus().webgl}
    if(cmd==='quit'){
      if(!isolated || args.length!==1) throw Error('Only isolated sessions can quit')
      return {closing:true}
    }
    if(cmd==='page'){
      if(args.length!==2 || !Object.hasOwn(pages,param)) throw Error('page mapped|trench')
      if(wc.getURL()!==pages[param]) await win.loadURL(pages[param])
      args=['status']
    }
    const here=new URL(wc.getURL())
    if(here.protocol!=='kosmo:' || here.host!=='local' ||
       !['/index.html','/trench_candidate.html','/'].includes(here.pathname)) throw Error('UNSUPPORTED_PAGE')
    if(here.searchParams.get('nav')==='mapless' || here.searchParams.get('bench')==='1') throw Error('UNSUPPORTED_PAGE')
    if(cmd==='screenshot'){
      if(args.length!==1) throw Error('Unexpected arguments')
      args=['frame']
    }
    const until=Date.now()+20000
    while(true){
      const res=await ask(args)
      if(res.error==='NOT_READY' && Date.now()<until){await sleep(100);continue}
      if(res.error) throw Error(res.error)
      if(cmd!=='screenshot') return res.result
      const image=await wc.capturePage()
      if(image.isEmpty()) throw Error('EMPTY_FRAME')
      return {...image.getSize(),png:image.toPNG().toString('base64')}
    }
  }
  function heartbeat(){
    if(!isolated || closed) return
    clearTimeout(idle)
    idle=setTimeout(()=>app.quit(),600000)
  }
  const server=net.createServer(client=>{
    clients.add(client)
    client.setTimeout(50000,()=>client.destroy())
    client.on('close',()=>clients.delete(client))
    client.on('error',()=>client.destroy())
    let buf='',used=false
    client.setEncoding('utf8')
    client.on('data',async s=>{
      if(used)return
      buf+=s
      if(buf.length>2048) return client.destroy()
      if(!buf.includes('\n'))return
      used=true
      function send(body) {client.end(JSON.stringify({api:1,session,...body})+'\n')}
      if(busy)return send({ok:false,error:'BUSY'})
      clearTimeout(idle)
      busy=true
      try{
        const args=JSON.parse(buf)
        if(!Array.isArray(args) || !args.length || args.length>8 ||
           args.some(x=>typeof x!=='string' || x.length>96)) throw Error('INVALID_ARGS')
        const result=await dispatch(args)
        send({ok:true,result})
        if(args[0]==='quit')setTimeout(()=>app.quit(),120)
      } catch(e){send({ok:false,error:e.message})}
      finally {busy=false;heartbeat()}
    })
  })
  function stop(){
    if(closed)return
    closed=true;clearTimeout(idle);abort()
    ipcMain.off('kosmo:reply',reply)
    wc.off('did-start-navigation',abort)
    for(const c of clients)c.destroy()
    if(server.listening)server.close()
  }
  // Isolated sessions own the profile lock. Interactive sessions include the window PID.
  try{
    const st=fs.lstatSync(socket)
    if(!st.isSocket() || st.uid!==process.getuid()) throw Error('Unsafe socket path')
    fs.unlinkSync(socket)
  }catch(e){if(e.code!=='ENOENT')throw e}
  server.on('error',err=>{console.error(err);stop();if(isolated)app.exit(1)})
  server.listen(socket,()=>{fs.chmodSync(socket,0o600);heartbeat()})
  return stop
}
module.exports={serve}
