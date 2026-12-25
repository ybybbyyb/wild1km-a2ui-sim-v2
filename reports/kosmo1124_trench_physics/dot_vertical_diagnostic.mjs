import fs from 'node:fs';import path from 'node:path';import {build} from 'esbuild';
const b=await build({entryPoints:['src/sim/trenchPhysics.ts'],bundle:true,platform:'node',format:'esm',write:false,loader:{'.css':'empty'},logLevel:'silent'});
const p=await import('data:text/javascript;base64,'+Buffer.from(b.outputFiles[0].text).toString('base64'));
const base='public/assets/indoor-scans/indoor_kosmo1124/';
const mb=fs.readFileSync(base+'trench_candidate/support_patch.json');const man=JSON.parse(mb);const buf=fs.readFileSync(base+'trench_candidate/support_patch.bin');
const patch=p.parseTrenchSupportPatch(man,buf.buffer.slice(buf.byteOffset,buf.byteOffset+buf.byteLength));
const meta=JSON.parse(fs.readFileSync(base+'meta.json'));const g=fs.readFileSync(base+'grid.bin'),n=meta.grid.rows*meta.grid.cols,ab=g.buffer.slice(g.byteOffset,g.byteOffset+g.byteLength);
const terrain={...meta.grid,heights:new Float32Array(ab,0,n),slopesDeg:new Float32Array(ab,n*4,n),validCells:new Uint8Array(ab,n*8,n),trenchSupport:patch};
let records=[];
function run(label,body,num,cmd,sc){
 let ev,hist=[],minFeet=4;
 for(let i=0;i<num;i++){ev=p.stepTrenchRigidBody(patch,terrain,'go2',body,cmd(i),0,.025);minFeet=Math.min(minFeet,ev.supportedFeetCount);if(i%8===0)hist.push([body.simTimeSec,body.x,body.y,body.z,body.vz,ev.supportedFeetCount,body.bottomContactCount]);}
 records.push({label,init:sc,final:[body.x,body.y,body.z],minZ:body.minZ,minVz:body.minVzMps,firstSupportLoss:body.firstSupportLossTimeSec,firstBottom:body.firstBottomContactTimeSec,bottomContacts:body.bottomContactCount,wallContacts:body.wallContactCount,fell:body.fellIntoTrench,stop:body.stopReason,minFeet,coverFootContacts:body.coverPlateFootContacts,hist});
}
for(const key of ['forced_open_trench','cover_plate_support','normal_ground_baseline']){const sc=man.scenarios[key];const [x,y,z,yaw]=sc.startPose;run(key,p.createTrenchRigidBodyState(patch,terrain,'go2',x,y,yaw),240,i=>i<120?0.85:0,sc.startPose);}
let xOpen=null;const y=-4.7;for(let x=23.3;x<25.7;x+=.05){if(p.getRobotFootLayout('go2').every(f=>p.queryTrenchCell(patch,x+f.lx,y+f.ly)?.surfaceClass===3)){xOpen=x;break;}}
if(xOpen===null)throw Error('No verified open footprint');
const body=p.createTrenchRigidBodyState(patch,terrain,'go2',xOpen,y,0);body.z=man.wallCopingMedianZ+.05;body.startZ=body.minZ=body.z;run('vertical_release_above_open_footprint',body,100,()=>0,[body.x,body.y,body.z,body.yaw]);
const out={status:'DIAGNOSTIC_ONLY_NOT_A2UI_OR_PHYSX',geometryVerificationPassed:man.verificationPassed,dt:.025,substep:.005,source:base+'trench_candidate/support_patch.json',records};
fs.writeFileSync('reports/kosmo1124_trench_physics/dot_vertical_diagnostic.json',JSON.stringify(out,null,2));
console.log(JSON.stringify(records.map(({hist,...r})=>r),null,2));
