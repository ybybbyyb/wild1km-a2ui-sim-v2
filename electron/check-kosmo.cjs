// Run the signed desktop app through its public CLI. No imports from simulator source.
const {spawnSync} = require('node:child_process')
const assert = require('node:assert/strict')
const path = require('node:path')
const fs = require('node:fs')
const os = require('node:os')
const cli = path.resolve(process.argv[2] || path.join(__dirname,'kosmoctl'))
const session = 'check-'+process.pid
const dir = fs.mkdtempSync(path.join(os.tmpdir(),'kosmo-check-'))

function command(...args) {
  const p = spawnSync(cli,['--session',session,...args.map(String)],{encoding:'utf8',timeout:90000,maxBuffer:8<<20})
  if (p.error) throw p.error
  const res = JSON.parse(p.stdout)
  assert.equal(res.api,1)
  assert.equal(res.session,session)
  assert.equal(p.status,res.ok ? 0 : 1)
  return res
}
function run(...args){
  const res=command(...args)
  assert.ok(res.ok, JSON.stringify({args,res}))
  return res.result
}
const report = {api:1}
function frame(page){
  const file=path.join(dir,page+'.png')
  const {width,height}=run('screenshot',file)
  const buf=fs.readFileSync(file)
  assert.equal(buf.readUInt32BE(0),0x89504e47)
  assert.ok(buf.length>40000)
  assert.equal(command('screenshot',file).ok,false)
  return {width,height,bytes:buf.length}
}
try {
  const info=run('info')
  assert.ok(info.isolated)
  report.build=info.build
  report.webgl=info.webgl
  assert.equal(run('status').page,'mapped')
  assert.equal(run('list').length,12)
  assert.equal(run('select','K1124-06').id,'K1124-06')
  assert.equal(command('select','unknown').error,'UNKNOWN_SELECTION')
  assert.equal(command('page','https://example.invalid').ok,false)
  assert.equal(command('step',-1).ok,false)
  assert.equal(command('probe','NaN',0).ok,false)
  assert.equal(run('status').stepCount,0)
  const step=run('step',10)
  assert.equal(step.id,'K1124-06')
  assert.equal(step.status,'paused')
  assert.equal(step.stepCount,10)
  assert.ok(Math.abs(step.simTimeSec-.5)<1e-6)
  const plan=run('plan').length,track=run('track').length
  assert.ok(plan>1 && track>1)
  report.control={stepCount:step.stepCount,simTimeSec:step.simTimeSec,plan,track,frame:frame('mapped')}
  assert.equal(run('play').status,'running')
  Atomics.wait(new Int32Array(new SharedArrayBuffer(4)),0,0,350)
  const paused=run('pause')
  assert.equal(paused.status,'paused')
  assert.ok(paused.stepCount>10)
  assert.equal(run('reset').stepCount,0)
  report.wheels=[]
  for(const [x,y] of [[-12.185,-23.477],[-14.061,-22.502],[-14.305,-23.374],[11.248,-1.748]]){
    const {valid}=run('probe',x,y)
    assert.equal(valid,false)
    for(const d of [1,-1]){
      // The crane chassis extends beyond the tyre. Start both sweeps clear of the entire vehicle.
      const low=x>0?-8:y-1.5,high=y+1.5
      const [fromY,toY]=d===1?[low,high]:[high,low]
      const {hit,vehicleParts}=run('sweep',x,fromY,x,toY)
      const tyre=vehicleParts.find(({center})=>Math.hypot(x-center[0],y-center[1])<.01)
      assert.equal(tyre?.kind,'parked_vehicle')
      assert.ok(!tyre.initialOverlap && tyre.fraction>0 && tyre.fraction<1)
      assert.ok(hit && !hit.initialOverlap && hit.fraction>0 && hit.fraction<=tyre.fraction)
      report.wheels.push({x,y,valid,fromY,toY,label:tyre.label,tyreFraction:tyre.fraction,
        first:hit.label,firstFraction:hit.fraction})
    }
  }
  report.vehicles=[]
  for(const [a,b] of [[[-13.68,-24.457],[-15.18,-21.858]],[[11.248,-.248],[11.248,-8]]]){
    for(const [from,to] of [[a,b],[b,a]])for(const mode of ['plan','straight']){
      assert.equal(run('route',...from,...to,mode).id,'custom')
      const s=run('run',600)
      assert.equal(s.status,mode==='plan'?'arrived':'stopped_blocked')
      assert.equal(s.collisionCount,mode==='plan'?0:1)
      if(mode==='straight')assert.equal(s.velocityMps,0)
      report.vehicles.push({from,to,mode,status:s.status,collisions:s.collisionCount,steps:s.stepCount,pose:s.poseGt})
    }
  }
  report.mapped=run('suite')
  assert.equal(report.mapped.passed,12)
  assert.equal(run('status').forcedDrive,null)
  assert.equal(run('page','trench').page,'trench')
  assert.equal(run('list').length,8)
  const deck=run('probe',24.3,-1.2),bottom=run('probe',24.3,-2.5)
  assert.ok(deck.valid && !bottom.valid && deck.heightM-bottom.heightM>1)
  report.ground={deck,bottom}
  report.trench=[]
  for(const id of ['low_kerb','normal_ground_baseline','normal_planner_edge_avoid','normal_planner_deck_edge_avoid',
    'cover_plate_on_deck_support','cover_plate_support','forced_open_trench','forced_open_trench_from_deck']){
    assert.equal(run('select',id).id,id)
    const s=run('run',1200)
    const t=s.trench
    const crosses=['low_kerb','normal_ground_baseline','cover_plate_on_deck_support'].includes(id)
    assert.equal(s.status,crosses?'arrived':'stopped_blocked')
    assert.equal(t.fellIntoTrench,id==='forced_open_trench_from_deck')
    if(t.fellIntoTrench)assert.ok(t.bottomContactCount>0 && t.peakDropDepthM>1 && t.stopReason==='trench_fall_bottom_arrest')
    if(id==='forced_open_trench')assert.equal(t.stopReason,'curb_step_blocked')
    if(id==='cover_plate_on_deck_support')assert.ok(t.coverPlateFootContacts>0)
    report.trench.push({id,status:s.status,steps:s.stepCount,reason:t.stopReason,fall:t.fellIntoTrench,
      dropM:t.peakDropDepthM,bottomContacts:t.bottomContactCount,plateContacts:t.coverPlateFootContacts})
  }
  report.trenchFrame=frame('trench')
  assert.equal(run('page','mapped').page,'mapped')
  assert.equal(run('info').pid,info.pid)
  report.ok=true
} finally {
  try{run('quit')}finally{fs.rmSync(dir,{recursive:true,force:true})}
}
console.log(JSON.stringify(report,null,2))
