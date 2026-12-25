// Run from project root. Same route budgets and controller as tests/hercules.mjs,
// here with explicit onboard mapping instead of implicit compatibility mode.
const assert=require('node:assert/strict');
const fs=require('fs'),e=require('esbuild');
const root='src',code=e.buildSync({stdin:{contents:['terrainLoader','profiles','collision','rsiEngine'].map(n=>"export * from './"+root+"/sim/"+n+"'").join(';'),resolveDir:process.cwd()},format:'cjs',platform:'node',bundle:true,write:false}).outputFiles[0].text;
const m={};new Function('module','require',code)(m,require);
global.fetch=async url=>new Response(fs.readFileSync('public'+url));
const M=m.exports;
(async()=>{
const t=await M.loadSceneTerrain('hercules_outdoor');
let rows=[];
for(const rt of Object.values(t.tasks.splits).flat()){
 const eng=new M.RsiSimulationEngine(t,{sceneId:t.sceneId,robotId:'go2',slamId:'fast_livo2',mappingId:'3dgs_physics',onlineLocalMapping:true,rsiNavEnabled:true,rsiNavModuleId:'regime_cegis_54d',routeId:rt.route_id,asyncLatencyNoise:false,dynamicObstacles:false,speedMultiplier:1,cameraMode:'follow',customGoal:null});
 eng.start();const s=eng.getSnapshot(); for(let i=0;i<(rt.max_nav_steps||420)&&s.status==='running';i++)eng.step(.1);
 rows.push([rt.route_id,s.outcome,s.remainingDistM,s.stepCount,s.contactEventCount,s.maxPenetrationM,eng.getNavigationTerrain()!==t]);console.log(rows.at(-1).join(' '));
}
assert.equal(rows.length,24); for(const row of rows) { assert.equal(row[1],'arrived_clean',row.join(' ')); assert.equal(row[4],0);assert.equal(row[5],0);assert.equal(row[6],true); }
})()
