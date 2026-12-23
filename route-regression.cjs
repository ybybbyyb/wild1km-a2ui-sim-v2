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
const bundle=es.buildSync({stdin:{contents:['rsiEngine','profiles','terrainLoader','trenchPhysics']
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
  for(const rt of routes){
    const routeId=rt.route_id, old=original.find(r=>r.route_id===routeId);
    const result={routeId,split:rt.split,previousStart:old.start_xyz,previousGoal:old.goal_xyz,
      start:rt.start_xyz,goal:rt.goal_xyz,startMoveM:delta(old.start_xyz,rt.start_xyz),
      goalMoveM:delta(old.goal_xyz,rt.goal_xyz),runs:[]};
    for (const dt of [.05,1/60,1/120]) {
      const speedMultiplier=dt===.05?1:1.5;
      const e=new RsiSimulationEngine(terrain,{
        sceneId:terrain.sceneId,robotId:'go2',slamId:'fast_livo2',mappingId:'3dgs_physics',
        rsiNavEnabled:true,rsiNavModuleId:'regime_cegis_54d',
        underlyingModules:createDefaultUnderlyingModules('regime_cegis_54d','ts_demo_template'),
        routeId,asyncLatencyNoise:false,dynamicObstacles:false,speedMultiplier,
        cameraMode:'follow',customGoal:null,trenchPhysicsEnabled:true,forcedDrive:null
      });
      const budgetSec=.05*computeFairRouteBudget(rt,ROBOT_PROFILES.go2,terrain,.05);
      e.start();
      let s=e.getSnapshot(), invalid=0, meshHits=0, minClearanceCm=Infinity, steps=0;
      let length=0, last=s.poseGt;
      const track=[];
      while(s.status==='running' && steps*dt*speedMultiplier<budgetSec){
        e.step(dt); steps++;
        s=e.getSnapshot();
        const [x,y]=s.poseGt;
        length+=delta(last,s.poseGt);
        last=s.poseGt;
        if(dt===.05 && steps%10===1)track.push([+x.toFixed(3),+y.toFixed(3)]);
        if(!isTerrainValidCell(terrain,x,y))invalid++;
        const idx=Math.round((y-g.minY)*20)*g.cols+Math.round((x-g.minX)*20);
        minClearanceCm=Math.min(minClearanceCm,g.clearance[idx]);
        let hit=false;
        for(let u=-5;u<=5;u++)for(let v=-5;v<=5;v++)
          if(u*u+v*v<=25 && equipment[idx+u+g.cols*v])hit=true;
        if(hit)meshHits++;
      }
      const run={dt,speedMultiplier,steps,budgetSec,seconds:s.simTimeSec,status:s.status,
        collisions:s.collisionCount,contacts:s.contactEventCount,fallen:s.trenchTelemetry.fellIntoTrench,
        invalid,meshHits,minClearanceCm,length,remaining:delta(s.poseGt,rt.goal_xyz),end:s.poseGt};
      result.runs.push(run);
      if(dt===.05)result.trackXY=track;
      console.error(routeId,dt,run.status,steps,run.remaining.toFixed(3),invalid,meshHits);
      assert.ok(run.status==='arrived' && !run.collisions && !run.contacts && !run.fallen &&
        run.remaining<=report.goalRadiusM && !invalid && !meshHits && minClearanceCm>33,JSON.stringify(run));
    }
    report.results.push(result);
  }
  console.log(JSON.stringify(report,null,2));
})().catch(err=>{console.error(err);process.exitCode=1});
