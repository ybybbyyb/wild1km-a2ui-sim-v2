// No general IPC, filesystem, process or shell access in the web page.
const {contextBridge,ipcRenderer} = require('electron')
if (process.isMainFrame && location.protocol === 'kosmo:' && location.host === 'local') {
  let handler
  contextBridge.exposeInMainWorld('kosmoAgent', {
    isolated: process.argv.includes('--kosmo-isolated'),
    listen(fn) {
      handler = fn
      return () => { if (handler === fn) handler = undefined }
    }
  })
  ipcRenderer.on('kosmo:request', async (_event, id, args) => {
    if (!handler) return ipcRenderer.send('kosmo:reply',id,{error:'NOT_READY'})
    try {
      const result = await handler(args)
      ipcRenderer.send('kosmo:reply',id,{result})
    } catch (e) {
      ipcRenderer.send('kosmo:reply',id,{error:String(e.message || e).slice(0,250)})
    }
  })
}
