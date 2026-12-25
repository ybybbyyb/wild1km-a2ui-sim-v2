const fs=require('fs'),path=require('path'),e=require('esbuild');
const code=e.buildSync({stdin:{contents:"export * from './src/sim/terrainLoader'; export {RsiSimulationEngine} from './src/sim/rsiEngine';export {createDefaultUnderlyingModules} from './src/sim/profiles';export {obstacleDistanceXY} from './src/sim/collision'",resolveDir:process.cwd()},format:'cjs',platform:'node',bundle:true,write:false}).outputFiles[0].text;
const m={};new Function('module','require',code)(m,require);
global.fetch=async url=>fs.existsSync('public'+url)?new Response(fs.readFileSync('public'+url)):new Response('',{status:404});
const M=m.exports;
(async()=>{
const sceneId=process.argv[2]||'highlands_1km',t=await M.loadSceneTerrain(sceneId),r=t.tasks.splits.dev[0];
console.log(t.sceneId,t.obstacles.length,r.start_xyz,t.obstacles.filter(o=>o.kind==='trees').length,t.heights[0]);
const arr=[];
const config={sceneId,robotId:'go2',slamId:'glam_submap_1km',mappingId:'3dgs_physics',rsiNavEnabled:true,rsiNavModuleId:'regime_cegis_54d',underlyingModules:M.createDefaultUnderlyingModules('regime_cegis_54d','ts_demo_template'),asyncLatencyNoise:false,dynamicObstacles:false,speedMultiplier:1.5,cameraMode:'follow',routeId:r.route_id,customGoal:null}
const dest=[[-320,-34]];
for(const goal of dest){
 const g=new M.RsiSimulationEngine(t,config);g.updateConfig({customGoal:goal});g.start();let s=g.getSnapshot(),trace=[];
 let prev=0,noProgress=0;
 for(let i=0;i<3800&&s.status==='running';i++){
 g.step(1/15);s=g.getSnapshot();if(i%100===0||noProgress===30){
 const map=g.getNavigationTerrain(),[x,y]=s.poseSlam,nav={...s.rsiNavState};delete nav.arcPreview;
 console.log(i,s.remainingDistM.toFixed(2),nav.activeBackend,nav.chosenV?.toFixed(2),nav.chosenW?.toFixed(2),M.sampleTerrainSlopeDeg(map,x,y).toFixed(1),s.currentSlopeDeg.toFixed(1),g.consecutiveBlocks,s.plannedPath.length,g.waypointIdx);
 if(noProgress===30){console.log(JSON.stringify({nav,path:s.plannedPath,gt:s.poseGt,slam:s.poseSlam,near:map.obstacles.filter(o=>Math.hypot(o.x-x,o.y-y)<5).slice(0,4)}).slice(0,2400));let f=[];for(let dy=4;dy>=-4;dy-=.5){let row=[];for(let dx=-4;dx<=4;dx+=.5)row.push(Math.round(M.sampleTerrainSlopeDeg(map,x+dx,y+dy)));f.push(row.join(' '))}console.log(f.join('\n'))}
 }
 trace.push([s.stepCount,s.simTimeSec,...s.poseGt,...s.poseSlam,s.remainingDistM,s.contactEventCount,s.maxPenetrationM,s.velocityMps]);if(s.pathLengthM-prev<.0001)noProgress++;else noProgress=0;prev=s.pathLengthM;
 }
 console.log(goal,s.status,s.pathLengthM,s.remainingDistM,s.contactEventCount,s.simTimeSec,s.poseGt,s.plannedPath.length);
 arr.push({goal,trace,status:s.status,outcome:s.outcome,remaining:s.remainingDistM,ate:s.ateM,walk:s.pathLengthM,contacts:s.contactEventCount,penetration:s.maxPenetrationM,time:s.simTimeSec,steps:s.stepCount,stale:noProgress,backend:s.rsiNavState.activeBackend,message:s.statusMessage,seed:t.buildMeta.seed,startIndex:r.start_idx,config});fs.writeFileSync(process.env.O+'/data/baseline.json',JSON.stringify(arr))
}
})().catch(e=>{console.error(e);process.exitCode=1})
