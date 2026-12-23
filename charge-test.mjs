import {build} from 'esbuild'
import assert from 'node:assert/strict'
import fs from 'node:fs'
const b=await build({entryPoints:['src/kosmo/charge.ts'],bundle:true,format:'esm',write:false})
const {chargeDemo}=await import('data:text/javascript;base64,'+Buffer.from(b.outputFiles[0].contents).toString('base64'))
const results={}
for(const test of ['normal','retry','fault','lost','moving','disconnect']){
 const r=results[test]=chargeDemo(test)
 assert.equal(r.at(-1).phase,['normal','retry'].includes(test)?'完成':'故障停车')
 if(test==='fault')assert.equal(r.at(-1).retries,2)
 if(test==='moving')assert(!r.some(x=>x.phase==='充电'))
}
console.log(JSON.stringify(results,null,2))
