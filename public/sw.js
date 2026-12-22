const CACHE='kosmo-touch-review-2'
self.addEventListener('install',e=>e.waitUntil(caches.open(CACHE).then(c=>c.addAll(['/','/manifest.webmanifest','/kosmo.svg']))))
self.addEventListener('fetch',e=>{
 const r=e.request,u=new URL(r.url)
 if(r.method!=='GET'||u.origin!==location.origin||u.pathname.startsWith('/api/'))return
 e.respondWith((async()=>{
  const c=await caches.open(CACHE)
  try{
   const res=await fetch(r)
   if(res.ok&&res.status===200)await c.put(r,res.clone()).catch(()=>{})
   return res
  }catch{
   return await c.match(r)||(r.mode==='navigate'?await c.match('/'):undefined)||Response.error()
  }
 })())
})

self.addEventListener('activate',e=>e.waitUntil(self.clients.claim()))
