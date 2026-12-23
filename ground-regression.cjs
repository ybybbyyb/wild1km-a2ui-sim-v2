// node ground-regression.cjs [public-or-packaged-dist]
const fs=require('node:fs'), assert=require('node:assert/strict'),es=require('esbuild');
const base=process.argv[2] || 'public';
const assets=base+'/assets/indoor-scans/indoor_kosmo1124/';
global.self=global;
global.location={search:'?scene=indoor_kosmo1124&visual=solid'};
global.fetch=async u=>{
  assert.ok(u.startsWith('/assets/') && !u.includes('..'));
  return new Response(fs.readFileSync(base+u.split('?')[0]));
};
const bundle=es.buildSync({stdin:{contents:['rsiEngine','profiles','terrainLoader','trenchPhysics']
  .map(k=>"export * from './src/sim/"+k+"'").join(';'),resolveDir:process.cwd()},
  platform:'node',bundle:true,write:false,logLevel:'silent'});
const mod={};
new Function('module','require',bundle.outputFiles[0].text)(mod,require);
const {RsiSimulationEngine,loadSceneTerrain,createDefaultUnderlyingModules,
  sampleTerrainHeight,isTerrainValidCell,TRENCH_STEP_CLIMB_LIMIT_M}=mod.exports;

// Independent vertical intersections at off-grid XY positions. Restrict the
// comparison to ground/road/trench layers, not vehicle or equipment meshes.
function verifyGround(t){
  const buf=fs.readFileSync(assets+'solid_trench_candidate.glb');
  const j=JSON.parse(buf.subarray(20,20+buf.readUInt32LE(12)));
  const offset=buf.byteOffset+28+buf.readUInt32LE(12);
  function view(id){
    const a=j.accessors[id], v=j.bufferViews[a.bufferView];
    const C={5123:Uint16Array,5125:Uint32Array,5126:Float32Array}[a.componentType];
    return new C(buf.buffer,offset+(v.byteOffset||0)+(a.byteOffset||0),a.count*(a.type==='VEC3'?3:1));
  }
  const bins=new Map();
  for(const node of j.nodes.filter(n=>/^Solid_0[123]_/.test(n.name)||n.name==='Solid_2_-1_base')){
    for(const q of j.meshes[node.mesh].primitives){
      const p=view(q.attributes.POSITION), r=view(q.indices);
      for(let i=0;i<r.length;i+=3){
        const a=r[i]*3,b=r[i+1]*3,c=r[i+2]*3;
        const x=p[a],y=p[a+1],u=p[b]-x,v=p[b+1]-y,s=p[c]-x,w=p[c+1]-y;
        const det=u*w-s*v;
        if(det<=1e-10) continue;
        if(node.name==='Solid_2_-1_base' && (p[a+2]<.08 || p[a+2]>.2 || x<23.5 || x>25.2 || y< -1.95 || y>-.5))continue;
        const tri=[x,y,u,v,s,w,det,p[a+2],p[b+2],p[c+2]];
        for(let X=Math.floor(Math.min(x,p[b],p[c]));X<=Math.max(x,p[b],p[c]);X++)
          for(let Y=Math.floor(Math.min(y,p[b+1],p[c+1]));Y<=Math.max(y,p[b+1],p[c+1]);Y++){
            const key=1000*X+Y;
            if(!bins.has(key)) bins.set(key,[]);
            bins.get(key).push(tri);
          }
      }
    }
  }
  const old=fs.readFileSync(assets+'grid.bin');
  const legacy={...t,trenchSupport:undefined,heights:new Float32Array(old.buffer,old.byteOffset,t.cols*t.rows)};
  const before=[],after=[];
  let seed=20261221;
  const rand=()=>((seed=(Math.imul(1664525,seed)+1013904223)>>>0)/4294967296);
  let missing=0, candidates=0;
  for(let i=0;i<50000;i++){
    const x=t.minX+rand()*(t.maxX-t.minX), y=t.minY+rand()*(t.maxY-t.minY);
    if(!isTerrainValidCell(t,x,y)) continue;
    candidates++;
    let h=-Infinity;
    for(const [X,Y,u,v,s,w,det,A,B,C] of bins.get(1000*Math.floor(x)+Math.floor(y))||[]){
      const m=((x-X)*w-(y-Y)*s)/det, n=(u*(y-Y)-v*(x-X))/det;
      if(m>=0 && n>=0 && m+n<=1) h=Math.max(h,A+(B-A)*m+(C-A)*n);
    }
    if(!Number.isFinite(h)){missing++;continue}
    before.push(1000*Math.abs(sampleTerrainHeight(legacy,x,y)-h));
    after.push(1000*Math.abs(sampleTerrainHeight(t,x,y)-h));
  }
  const stats=a=>{
    a.sort((x,y)=>x-y);
    const q=p=>+a[Math.floor((a.length-1)*p)].toFixed(3);
    return {median:q(.5),p95:q(.95),p99:q(.99),max:q(1),over50:a.filter(x=>x>50).length};
  };
  const result={candidates,missing,compared:after.length,beforeMM:stats(before),afterMM:stats(after)};
  assert.ok(after.length>10000 && result.afterMM.p95<1 && result.afterMM.over50===0);
  return result;
}
(async()=>{
 const t=await loadSceneTerrain('indoor_kosmo1124');
 const patch=t.trenchSupport;
 assert.ok(patch?.siteGround);
 assert.equal(TRENCH_STEP_CLIMB_LIMIT_M,.20);
 const points=[[18.4,-15,-.1218],[10,-24,-.0732],[22.3,-3.5,-.1388],[22.7,13,-.1532],
  [23.4,-1.2,-.1865],[24.3,-1.2,.1396],[24.3,-2.5,-.9928],
  [21.4,-1.225,-.1539],[21.55,-1.225,-.0375],[21.7,-1.225,-.1649]];
 const checks=points.map(([x,y,z])=>{
   const sample=sampleTerrainHeight(t,x,y);
   assert.ok(Math.abs(sample-z)<.002,JSON.stringify({x,y,z,sample}));
   return {x,y,z,sample};
 });
 const report={seed:t.tasks.seed,checks,ground:verifyGround(t),episodes:[],routes:[]};
 function run(name,A,B,force=false,routeId='K1124-01',dt=.02){
   const engine=new RsiSimulationEngine(t,{
     sceneId:t.sceneId, robotId:'go2', slamId:dt===.02?'fast_lio2':'fast_livo2',
     mappingId:dt===.02?'coremem_dual':'3dgs_physics',rsiNavEnabled:true,
     rsiNavModuleId:'regime_cegis_54d',
     underlyingModules:createDefaultUnderlyingModules('regime_cegis_54d','ts_demo_template'),
     routeId,asyncLatencyNoise:false,dynamicObstacles:false,speedMultiplier:1,
     cameraMode:'follow',customGoal:B,goalSuccessRadiusM:['kerb','deck'].includes(name)?.15:undefined,
     trenchPhysicsEnabled:true,forcedDrive:force?{vMps:dt===.02?.85:.65,wRadps:0,bypassEdgeGuard:true}:null
   },{headlessRollout:false,recordStepTrace:true});
   if(A) engine.setCustomStartPose([...A,Math.atan2(B[1]-A[1],B[0]-A[0])]);
   engine.start();
   let s=engine.getSnapshot(),startZ=s.poseGt[2],min=startZ,max=startZ,i=0;
   const route = engine.getAllRoutes().find(r=>r.route_id===routeId);
   const budget = A ? 450 : mod.exports.computeFairRouteBudget(route, mod.exports.ROBOT_PROFILES.go2, t, dt);
   for(;s.status==='running' && i<budget;i++){
     engine.step(dt);s=engine.getSnapshot();
     min=Math.min(min,s.poseGt[2]);max=Math.max(max,s.poseGt[2]);
     assert.ok(s.poseGt.every(Number.isFinite));
     if(name==='open') assert.ok(Math.abs(s.poseGt[0]-A[0])<.1,'lateral ejection');
   }
   const tr=s.trenchTelemetry;
   const result={name,A,B,force,dt,steps:i,status:s.status,pose:s.poseGt,
     contacts:s.contactEventCount,feet:tr.supportedFeetCount,reason:tr.stopReason,
     drop:startZ-min,peakZ:max,fallen:tr.fellIntoTrench,bottom:tr.bottomContactCount,
     firstBottom:tr.firstBottomContactTimeSec,message:s.statusMessage};
   if(A) report.episodes.push(result);else {
     report.routes.push(result);
     assert.equal(s.status,'arrived',JSON.stringify(result));
   }
   assert.notEqual(s.status,'running',JSON.stringify(result));
   assert.equal(s.collisionCount,0,JSON.stringify(result));
   if(name==='open' && force){
     assert.equal(tr.stopReason,'trench_fall_bottom_arrest');
     assert.ok(tr.fellIntoTrench && tr.bottomContactCount>0 && result.drop>1 && tr.firstBottomContactTimeSec>0);
   }else{
     assert.ok(!tr.fellIntoTrench && !tr.bottomContactCount);
     if(A) assert.equal(tr.supportedFeetCount,4,JSON.stringify(result));
     if(['kerb','deck','road'].includes(name)){
       assert.equal(s.status,'arrived');
       if(name==='kerb') assert.ok((s.poseGt[0]-21.55)*(A[0]-21.55)<0 && max-startZ>.03);
       if(name==='deck') assert.ok(s.poseGt[0]>24.45 && min>.1);
     }else if(A){
       assert.equal(s.status,'stopped_blocked');
       if(name==='high'){
         assert.ok(s.poseGt[0]<23.56);
         if(force) assert.equal(tr.stopReason,'curb_step_blocked');
       }
     }
   }
 }
 for(const dt of [.02,.05]) {
   run('kerb',[20.55,-1.225],[22.85,-1.225],false,undefined,dt);
   run('kerb',[22.85,-1.225],[20.55,-1.225],false,undefined,dt);
   run('deck',[23.95,-1.225],[24.65,-1.225],false,undefined,dt);
   run('road',[28.15,-2.75],[28.15,.25],false,undefined,dt);
   for(const force of [false,true]){
     run('high',[22.8,-1.225],[25.85,-1.225],force,undefined,dt);
     run('high',[22.92,-4.7],[25.9,-4.7],force,undefined,dt);
     for(const x of [24.16,24.32,24.48]) for(const y of [.8,-3.1])
       run('open',[x,-1.225],[x,y],force,undefined,dt);
   }
 }
 for(const rt of Object.values(t.tasks.splits).flat())run(rt.route_id,null,null,false,rt.route_id,.05);
 console.log(JSON.stringify(report,null,2));
})().catch(err=>{console.error(err);process.exitCode=1});

