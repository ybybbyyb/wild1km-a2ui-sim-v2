const fs = require('node:fs')
const net = require('node:net')
const path = require('node:path')
const {spawn} = require('node:child_process')
const {setTimeout:sleep} = require('node:timers/promises')
const {endpoint} = require('./agent-path.cjs')

const args = process.argv.slice(2)
let session = process.env.KOSMO_SESSION || 'default'
if (args[0]==='--session') { args.shift(); session=args.shift() || '' }
const commands = 'info status list page select route reset play pause step run plan track probe sweep screenshot suite quit'.split(' ')
if (!args.length || args[0]==='--help' || args[0]==='help') {
  console.log(`kosmoctl [--session NAME] COMMAND [ARGS]
  info | status | list | page mapped|trench | select ID | reset | play | pause
  route X0 Y0 X1 Y1 [plan|straight]   (isolated mapped Go2)
  step [count=1] [dtMs] | run [maxSteps=6000] [dtMs] | plan | track
  probe X Y | sweep X0 Y0 X1 Y1 | screenshot NEW.png | suite | quit
默认打开独立离线实例。单步和批量执行结束后暂停或保留终态。
有图默认 50 ms，沟区默认 20 ms。suite 重置并遍历有图 12 条路线。
窗口菜单开启后可指定 --session current-PID。此模式禁用 route、suite 和 quit。`)
  process.exit(0)
}
function request(socket, command) {
  return new Promise((resolve,reject)=>{
    const client=net.createConnection(socket)
    let data='', sent=false
    client.setEncoding('utf8')
    client.setTimeout(50000,()=>client.destroy(Error('TIMEOUT')))
    client.on('connect',()=>{ sent=true; client.write(JSON.stringify(command)+'\n') })
    client.on('data',s=>{ data+=s })
    client.on('error',e=>{
      if (!sent && ['ENOENT','ECONNREFUSED'].includes(e.code)) return resolve(null)
      reject(e)
    })
    client.on('end',()=>{
      try {
        const res=JSON.parse(data)
        if(res.api!==1 || res.session!==session) throw Error('VERSION_OR_SESSION_MISMATCH')
        if(!res.ok) throw Error(res.error)
        resolve(res)
      }catch(e){reject(e)}
    })
  })
}
async function main() {
  const [cmd,file]=args
  if(args.length>8 || args.some(a=>a.length>96 && cmd!=='screenshot')) throw Error('INVALID_ARGS')
  if(!commands.includes(cmd)) throw Error('UNKNOWN_COMMAND')
  const {socket}=endpoint(session)
  const current=session.startsWith('current-')
  if(current && ['route','suite','quit'].includes(cmd)) throw Error('Use an isolated session')
  if(cmd==='screenshot' && (args.length!==2 || !file)) throw Error('screenshot NEW.png')
  if(cmd==='suite' && args.length!==1) throw Error('Unexpected arguments')
  let started=false
  async function call(...command) {
    let res=await request(socket,command)
    if(!res) {
      if(current || started || cmd==='quit') throw Error('SESSION_NOT_RUNNING')
      const binary=path.resolve(__dirname,'../../MacOS/Electron')
      fs.accessSync(binary,fs.constants.X_OK)
      const child=spawn(binary,['--kosmo-agent='+session],{detached:true,stdio:'ignore'})
      child.unref()
      let failure
      child.on('error',e=>{failure=e})
      const deadline=Date.now()+30000
      while(!res && Date.now()<deadline && !failure) {
        await sleep(160)
        res=await request(socket,command)
      }
      if(!res) throw failure || Error('APP_START_TIMEOUT')
    }
    started=true
    return res
  }
  if(cmd==='suite'){
    const state=(await call('page','mapped')).result
    if(state.robot!=='go2') throw Error('Expected Go2')
    const results=[]
    for(const {id} of (await call('list')).result){
      await call('select',id)
      const s=(await call('run')).result
      const pass=s.id===id && s.status==='arrived' && s.collisionCount===0 && s.contactEventCount===0 &&
        !s.trench?.fellIntoTrench && s.remainingDistM<=.65
      results.push({id,pass,status:s.status,steps:s.stepCount,timeSec:s.simTimeSec,lengthM:s.pathLengthM,
        remainingM:s.remainingDistM,collisions:s.collisionCount,contacts:s.contactEventCount,backend:s.backend})
    }
    const passed=results.filter(r=>r.pass).length
    const ok=passed===12 && results.length===12 && new Set(results.map(r=>r.id)).size===12
    if(!ok)process.exitCode=1
    return {api:1,session,ok,result:{scene:state.scene,robot:state.robot,seed:state.seed,dtMs:50,passed,results}}
  }
  if(cmd==='screenshot'){
    const res=await call(cmd)
    fs.writeFileSync(file,Buffer.from(res.result.png,'base64'),{flag:'wx'})
    delete res.result.png
    res.result.file=path.resolve(file)
    return res
  }
  return call(...args)
}
main().then(res=>console.log(JSON.stringify(res))).catch(e=>{
  console.log(JSON.stringify({api:1,session,ok:false,error:e.message}))
  process.exitCode=1
})
