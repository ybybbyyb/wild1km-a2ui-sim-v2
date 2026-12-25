const fs=require('fs'),e=require('esbuild'),crypto=require('crypto'),assert=require('assert/strict');
const sha=v=>crypto.createHash('sha256').update(v).digest('hex');
global.fetch=async url=>new Response(fs.readFileSync('public'+url));
async function run(dir){
 const code=e.buildSync({entryPoints:[dir+'/sim/terrainLoader.ts'],format:'cjs',platform:'node',bundle:true,write:false}).outputFiles[0].text;
 const m={};new Function('module','require',code)(m,require);
 const result={};
 for(const id of ['highlands_1km','wild_A','wild_B','wild_C']){
 const t=await m.exports.loadSceneTerrain(id);
 const trees=t.obstacles.filter(o=>o.kind==='trees');
 result[id]={heights:sha(Buffer.from(t.heights.buffer)),slopes:sha(Buffer.from(t.slopesDeg.buffer)),other:sha(JSON.stringify(t.obstacles.filter(o=>o.kind!=='trees'))),tasks:sha(JSON.stringify(t.tasks)),all:sha(JSON.stringify(t.obstacles)),trees:trees.length,hard:t.obstacles.filter(o=>o.collidable).length};
 if(id==='highlands_1km' && dir==='src'){
 fs.writeFileSync(process.env.O+'/data/trees.json',JSON.stringify(trees));
 const non=t.obstacles.filter(o=>o.collidable&&o.kind!=='trees');
 console.log('Tree centres within a non-tree circumcircle',trees.filter(o=>non.some(b=>(o.x-b.x)**2+(o.y-b.y)**2<b.radius**2)).length);
 }
 }
 return result;
}
(async()=>{
 const old=await run('prior'),current=await run('src');
 for(const id of Object.keys(old)){
 for(const k of ['heights','slopes','other','tasks'])assert.equal(old[id][k],current[id][k]);
 if(id!=='highlands_1km')assert.deepEqual(old[id],current[id]);
 }
 const source=sha(fs.readFileSync('public/assets/highlands/scatter.bin'));
 console.log('all checks passed',source);
 fs.writeFileSync(process.env.O+'/data/maps.json',JSON.stringify({source,old,current},null,2));
})()
