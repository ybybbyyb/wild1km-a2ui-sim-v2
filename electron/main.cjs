const {app,BrowserWindow,protocol,dialog,Menu,session}=require('electron')
const fs=require('node:fs/promises'),path=require('node:path'),crypto=require('node:crypto')
const base=path.join(__dirname,'dist')
const digest=b=>crypto.createHash('sha256').update(b).digest('hex')
const {serve}=require('./agent-server.cjs')
const {endpoint}=require('./agent-path.cjs')
const flag=process.argv.find(a=>a.startsWith('--kosmo-agent='))
const isolated=flag!==undefined
const agentSession=isolated?flag.slice('--kosmo-agent='.length):'current-'+process.pid
let win,pack,manifest,stopAgent
if(isolated){
 if(agentSession.startsWith('current-'))throw Error('Reserved session')
 const {profile}=endpoint(agentSession)
 require('node:fs').mkdirSync(profile,{recursive:true,mode:0o700})
 app.setPath('userData',profile)
 if(!app.requestSingleInstanceLock())app.exit(0)
 app.dock?.hide()
}
function toggleAgent(item){
 if(item.checked)stopAgent=serve(win,agentSession,false)
 else {stopAgent?.();stopAgent=undefined}
}
app.on('will-quit',()=>stopAgent?.())
app.enableSandbox()
// Let Chromium select native Metal on macOS and manage its own fallback.
app.commandLine.appendSwitch('disable-background-networking')
protocol.registerSchemesAsPrivileged([{scheme:'kosmo',privileges:{standard:true,secure:true,supportFetchAPI:true,corsEnabled:true}}])
const types={html:'text/html',js:'text/javascript',css:'text/css',svg:'image/svg+xml',json:'application/json',png:'image/png',jpg:'image/jpeg',glb:'model/gltf-binary',obj:'text/plain'}
const fail=()=>new Response('Unavailable',{status:404})
async function read(req){
 try {
  const u=new URL(req.url)
  if(req.method!=='GET'||u.host!=='local')return fail()
  const rel=decodeURIComponent(u.pathname.slice(1))||'index.html'
  if(!/^[A-Za-z0-9_.\/-]+$/.test(rel)||rel.includes('..')||rel.startsWith('/'))return fail()
  let data
  if(rel.startsWith('hd/')){
   if(!pack)return fail()
   if(rel==='hd/manifest.json')data=manifest
   else{
    const rec=pack.files.get(rel.slice(3))
    if(!rec)return fail()
    const file=path.join(pack.dir,rec.file)
    const st=await fs.lstat(file)
    if(!st.isFile()||st.size!==rec.bytes)return fail()
    data=await fs.readFile(file)
    if(digest(data)!==rec.sha256)return fail()
   }
  }else data=await fs.readFile(path.join(base,rel))
  const policy=rel==='stop.worker.js'?"default-src 'none'; connect-src 'none'":"default-src 'self'; frame-src 'none'; object-src 'none'; connect-src 'self'; img-src 'self' data: blob:; script-src 'self' 'wasm-unsafe-eval'; style-src 'self' 'unsafe-inline'; worker-src 'self' blob:; base-uri 'none'; form-action 'none'"
  return new Response(data,{headers:{'Content-Type':types[rel.split('.').pop()]||'application/octet-stream','Content-Security-Policy':policy,'Cache-Control':'no-store'}})
 }catch{return fail()}
}
async function attach(dir){
 const file=path.join(dir,'manifest.json')
 const st=await fs.lstat(file)
 if(!st.isFile()||st.size>1048576)throw Error('manifest')
 const b=await fs.readFile(file)
 const pin=(await fs.readFile(path.join(__dirname,'manifest.sha256'),'utf8')).trim()
 if(digest(b)!==pin)throw Error('version')
 const j=JSON.parse(b)
 if(j.schema!=='kosmo-solid-v1'||!j.chunks.every(c=>/^chunk-\d{3}\.bin$/.test(c.file)))throw Error('pack')
 pack={dir,files:new Map(j.chunks.map(c=>[c.file,c]))};manifest=b
}
async function choose(){
 const r=await dialog.showOpenDialog(win,{title:'选择 Solid-HD 文件夹',properties:['openDirectory']})
 if(r.canceled)return
 try{await attach(r.filePaths[0]);await win.webContents.executeJavaScript("window.dispatchEvent(new Event('hd-attached'))")}
 catch{dialog.showErrorBox('导入未完成','请选择与此版本配套的 Solid-HD 文件夹。')}
}
app.whenReady().then(async()=>{
 const s=session.defaultSession
 s.setPermissionCheckHandler(()=>false);s.setPermissionRequestHandler((_w,_p,cb)=>cb(false))
 s.on('will-download',e=>e.preventDefault())
 s.webRequest.onBeforeRequest({urls:['http://*/*','https://*/*','ws://*/*','wss://*/*','file://*/*']},(_,cb)=>cb({cancel:true}))
 protocol.handle('kosmo',read)
 Menu.setApplicationMenu(Menu.buildFromTemplate([{label:'Kosmo',submenu:[{label:'Kosmo · Go2 十二路线版 · Agent v1',enabled:false},
 {label:'Agent 接口 · '+agentSession,type:'checkbox',visible:!isolated,click:toggleAgent},{type:'separator'},{label:'导入高模目录…',accelerator:'CmdOrCtrl+O',click:choose},{role:'quit'}]},{label:'窗口',submenu:[{role:'minimize'},{role:'togglefullscreen'}]}]))
 win=new BrowserWindow({title:'Kosmo',show:!isolated,width:1440,height:920,minWidth:1024,minHeight:680,backgroundColor:'#091728',webPreferences:{additionalArguments:isolated?['--kosmo-isolated']:[],preload:path.join(__dirname,'agent-preload.cjs'),backgroundThrottling:!isolated,sandbox:true,nodeIntegration:false,contextIsolation:true,webSecurity:true,devTools:false}})
 win.webContents.setWindowOpenHandler(()=>({action:'deny'}))
 win.webContents.on('will-navigate',(e,url)=>{const u=new URL(url);if(u.protocol!=='kosmo:'||u.host!=='local'||!['/','/index.html','/trench_candidate.html'].includes(u.pathname))e.preventDefault()})
 await win.loadURL('kosmo://local/index.html?scene=indoor_kosmo1124&visual=solid&nav=mapped')
 if(isolated)stopAgent=serve(win,agentSession,true)
})
app.on('window-all-closed',()=>app.quit())
