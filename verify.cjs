// node route-regression.cjs public /path/to/mask.bin
const fs=require('node:fs'), assert=require('node:assert/strict'),es=require('esbuild');
const base=process.argv[2] || 'public';
const assets=base+'/assets/indoor-scans/indoor_kosmo1124/';
global.self=global;
global.location={search:'?scene=indoor_kosmo1124&visual=solid'};
global.fetch=async u=>{
  assert.ok(u.startsWith('/assets/') && !u.includes('..'));
  return new Response(fs.readFileSync(base+u.split('?')[0]));
};
const bundle=es.buildSync({stdin:{contents:['rsiEngine','profiles','terrainLoader','trenchPhysics','collision']
  .map(k=>"export * from './src/sim/"+k+"'").join(';'),resolveDir:process.cwd()},
  platform:'node',bundle:true,write:false,logLevel:'silent'});
const mod={};
new Function('module','require',bundle.outputFiles[0].text)(mod,require);
const {RsiSimulationEngine,loadSceneTerrain,createDefaultUnderlyingModules,
  sampleTerrainHeight,isTerrainValidCell,TRENCH_STEP_CLIMB_LIMIT_M}=mod.exports;
// Generate the projected equipment mask first with build-kosmo-routes.cjs <mask>.
const {ROBOT_PROFILES,computeFairRouteBudget}=mod.exports;
const equipment=fs.readFileSync(process.argv[3]);
const original=JSON.parse(fs.readFileSync(assets+'trajectory.json')).routes;
const delta=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
(async()=>{
  const terrain=await loadSceneTerrain('indoor_kosmo1124');
  const g=terrain.trenchSupport.siteGround;
  assert.equal(g.mm.length,equipment.length);
  const routes=Object.values(terrain.tasks.splits).flat();
  assert.equal(routes.length,12);
  const report={scene:terrain.sceneId,robot:'go2',seed:terrain.tasks.seed,
    goalRadiusM:terrain.tasks.goal_success_radius_m,results:[]};
  assert.equal(report.goalRadiusM,.65);
  const read=p=>JSON.parse(fs.readFileSync(p))
  const grid=read('../grid/locked.json'),oldDir=process.env.u
  const risk=fs.readFileSync(oldDir+'/data/risk-mm.bin'),margin=fs.readFileSync('../grid/margin.bin')
  const {sweptCollision,stepTrenchRigidBody}=mod.exports
  const motion=[]
  for(let n=1;n<=12;n++){
    const routeId='K1124-'+String(n).padStart(2,'0'), rt=routes.find(x=>x.route_id===routeId)
    const raw=original.find(x=>x.route_id===routeId)
    const task=grid[n]?.[n===9?'combined':'r12']??{status:'r12',start:rt.start_xyz.slice(0,2),goal:rt.goal_xyz.slice(0,2)}
    assert.deepEqual(rt.start_xyz.slice(0,2),task.start)
    assert.deepEqual(rt.goal_xyz.slice(0,2),task.goal)
    if([3,4,5,9].includes(n)){
      assert.deepEqual(rt.start_xyz,raw.start_xyz);assert.deepEqual(rt.goal_xyz,raw.goal_xyz)
      assert.equal(rt.initial_yaw_rad,raw.initial_yaw_rad)
    }
    if(n===6)assert.deepEqual(rt.goal_xyz,raw.goal_xyz)
    let row={route:routeId,start:rt.start_xyz,goal:rt.goal_xyz,yaw:rt.initial_yaw_rad,seed:(terrain.buildMeta.seed||20261212)+rt.start_idx*31,modelCalls:0,preflight:task.status,runs:[]}
    motion.push(row)

    for(const dt of [.05,1/60,1/120]){
      const speedMultiplier=dt===.05?1:1.5;
      const e=new RsiSimulationEngine(terrain,{
        sceneId:terrain.sceneId,robotId:'go2',slamId:'fast_livo2',mappingId:'3dgs_physics',
        rsiNavEnabled:true,rsiNavModuleId:'regime_cegis_54d',
        underlyingModules:createDefaultUnderlyingModules('regime_cegis_54d','ts_demo_template'),
        routeId,asyncLatencyNoise:false,dynamicObstacles:false,speedMultiplier,
        cameraMode:'follow',customGoal:null,trenchPhysicsEnabled:true,forcedDrive:null
      });
      const budgetSec=.05*computeFairRouteBudget(rt,ROBOT_PROFILES.go2,terrain,.05)
      e.start()
      let s=e.getSnapshot(),logs=[],start=s.poseGt.slice(),planned=structuredClone(s.plannedPath)
      assert.deepEqual(start.slice(0,2),task.start);assert.equal(start[3],row.yaw)
      if (['reject_start','disconnected'].includes(task.status)) {
        for(let k=0;k<30;k++)e.step(dt)
        s=e.getSnapshot()
        assert.deepEqual(s.poseGt,start);assert.equal(s.status,'stopped_blocked')
        assert.equal(s.plannedPath.length,0);assert.equal(s.velocityMps,0)
        row.runs.push({dt,status:s.status,steps:s.stepCount,reason:s.statusMessage,position:s.poseGt})
        continue
      }
      const dense={samples:0,invalid:0,minEdge:255,minEquipment:255,minFusion:65535,bodyHits:0,proxy:0,maxStride:0}
      function audit(p,q){
        const step=Math.max(1,Math.ceil(delta(p,q)/.004))
        dense.maxStride=Math.max(dense.maxStride,delta(p,q)/step)
        if(sweptCollision(terrain,[],...p.slice(0,2),...q.slice(0,2),.29)) dense.proxy++
        const cuts=[0,1]
        for(let j=0;j<2;j++)for(const scale of [20,50]){
          const a=p[j]*scale,b=q[j]*scale
          for(let x=Math.ceil(Math.min(a,b)-.5)+.5;x<Math.max(a,b);x++)if(x>Math.min(a,b))cuts.push((x-a)/(b-a))
        }
        cuts.sort((a,b)=>a-b)
        const samples=Array.from({length:step},(_,i)=>(i+1)/step)
        for(let i=1;i<cuts.length;i++)samples.push((cuts[i-1]+cuts[i])*.5,cuts[i])
        for(const ratio of samples){const i=ratio*step;
          let x=p[0]+(q[0]-p[0])*i/step,y=p[1]+(q[1]-p[1])*i/step
          let k=Math.round((y-g.minY)*20)*g.cols+Math.round((x-g.minX)*20)
          dense.samples++;dense.invalid+=+!isTerrainValidCell(terrain,x,y)
          dense.minEdge=Math.min(dense.minEdge,g.clearance[k]);dense.minEquipment=Math.min(dense.minEquipment,margin[k])
          let r=risk.readUInt16LE(2*(Math.round((y+42)*50)*3701+Math.round((x+38)*50)))
          if(r<dense.minFusion){dense.minFusion=r;dense.minAt=[x,y]}
          if(margin[k]<=26)for(let u=-5;u<=5;u++)for(let v=-5;v<=5;v++)if(u*u+v*v<=25 && equipment[k+u+g.cols*v])dense.bodyHits++
        }
      }
      function save(){const {poseGt,poseAttitude,simTimeSec,pathLengthM,velocityMps,collisionCount,remainingDistM,status,stepCount,rsiNavState}=s
        logs.push(structuredClone({poseGt,attitude:poseAttitude,simTimeSec,pathLengthM,velocityMps,collisionCount,remainingDistM,status,step:stepCount,activeBackend:rsiNavState.activeBackend,v:e.lastChosenV,w:e.lastChosenW}))}
      audit(start,start);save()
      while(s.status==='running'&&logs.length*dt*speedMultiplier<=budgetSec+dt*speedMultiplier){
        let last=s.poseGt.slice();e.step(dt);s=e.getSnapshot();audit(last,s.poseGt);save()
      }
      const hold=[]
      if(s.status==='arrived')for(let k=0;k<200;k++){
        const b=e.trenchBody,p=[b.x,b.y],foot=stepTrenchRigidBody(terrain.trenchSupport,terrain,'go2',b,0,0,.005)
        audit(p,[b.x,b.y])
        hold.push({xy:[b.x,b.y],v:Math.hypot(b.vx,b.vy),vz:b.vz,count:foot.supportedFeetCount,stable:foot.staticallySupported,wall:b.wallContactCount,bottom:b.bottomContactCount,fall:b.fellIntoTrench})
      }
      let rest=hold.length===200&&hold.slice(-100).every(f=>f.v<.01&&Math.abs(f.vz)<.02&&f.stable&&f.count===4&&!f.wall&&!f.bottom&&!f.fall&&delta(f.xy,rt.goal_xyz)<=.65)
      const result={route:routeId,dt,speedMultiplier,steps:logs.length-1,start,goal:rt.goal_xyz,status:s.status,seconds:s.simTimeSec,backend:[...new Set(logs.slice(1).map(z=>z.activeBackend))],budgetSec,dense,rest,collisions:s.collisionCount,contacts:s.contactEventCount,fallen:s.trenchTelemetry.fellIntoTrench,length:s.pathLengthM,remaining:delta(s.poseGt,rt.goal_xyz),end:s.poseGt}
      assert.ok(s.status==='arrived' && rest && !dense.invalid && !dense.bodyHits && dense.minEdge>33 && !result.collisions && !result.contacts && !result.fallen && result.remaining<=.65,JSON.stringify(result))
      if(n===9||n===6)assert.ok(dense.minFusion>=290 && dense.minEquipment>=33 && !dense.proxy && dense.minEdge>=36,JSON.stringify(result))
      row.runs.push(result)
      fs.writeFileSync('../runs/'+routeId+'-'+Math.round(1/dt)+'.json',JSON.stringify({...result,planned,stepLogs:logs,hold}))
      console.log(routeId,dt,result.status,rest,result.length,result.remaining,dense.minFusion,dense.minEquipment,dense.minEdge,dense.proxy,dense.invalid,result.backend)
    }
  }
  fs.writeFileSync('../runs/results.json',JSON.stringify(motion,null,2))
})().catch(err=>{console.error(err);process.exitCode=1})
