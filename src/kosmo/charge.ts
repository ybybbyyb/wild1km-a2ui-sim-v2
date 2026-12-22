// Pure simulation. Inputs are test telemetry, outputs are labels, never hardware commands.
export type Signals={dt:number,soc:number,arrived:boolean,speed:number,yawRate:number,
 stableFeet:boolean,nearDock:boolean,aligned:boolean,contact:boolean,current:number,
 blocked:boolean,stale:boolean}
export type Phase='巡检'|'返航'|'停稳'|'对接'|'验电'|'充电'|'重试'|'完成'|'故障停车'
export class ChargingSimulation {
 phase:Phase='巡检'
 retries=0
 elapsed=0
 stable=0
 reason=''
 private enter(p:Phase,reason=''){this.phase=p;this.reason=reason;this.elapsed=0;this.stable=0}
 private retry(reason:string){
  if(this.retries>=2)this.enter('故障停车',reason)
  else{this.retries++;this.enter('重试',reason)}
 }
 tick(s:Signals){
  if(this.phase==='故障停车'||this.phase==='完成')return
  if(s.stale||s.blocked||![s.dt,s.speed,s.yawRate,s.soc,s.current].every(Number.isFinite)||s.dt<=0||s.dt>.25||s.soc<=.04||s.soc>1){
   this.enter('故障停车','遥测或安全条件不满足');return
  }
  const still=Math.abs(s.speed)<=.02&&Math.abs(s.yawRate)<=.03&&s.stableFeet
  this.elapsed+=s.dt;this.stable=still?this.stable+s.dt:0
  switch(this.phase){
   case '巡检':if(s.soc<=.20)this.enter('返航');break
   case '返航':if(s.arrived&&s.nearDock)this.enter('停稳');else if(this.elapsed>120)this.enter('故障停车','返航超时');break
   case '停稳':if(this.stable>=1.5&&s.nearDock)this.enter('对接');else if(this.elapsed>8)this.enter('故障停车','未停稳');break
   case '对接':if(!s.nearDock)this.enter('故障停车','离开对接区')
    else if(s.aligned&&s.contact&&still)this.enter('验电')
    else if(this.elapsed>3)this.retry('对接超时')
    break
   case '验电':if(!still||!s.contact||!s.aligned||!s.nearDock)this.retry('接触异常')
    else if(s.current>0&&this.elapsed>=1)this.enter('充电')
    else if(this.elapsed>3)this.retry('无电流')
    break
   case '充电':if(!still||!s.nearDock||!s.aligned||!s.contact||s.current<=0)this.enter('故障停车','充电互锁')
    else if(s.soc>=.9)this.enter('完成')
    else if(this.elapsed>7200)this.enter('故障停车','充电超时')
    break
   case '重试':if(this.stable>=1&&s.nearDock)this.enter('停稳')
    else if(this.elapsed>5)this.enter('故障停车','重试未停稳')
  }
 }
}
export function chargeDemo(test:'normal'|'retry'|'fault'|'lost'|'moving'|'disconnect'){
 const state=new ChargingSimulation()
 const trace:Array<{t:number,phase:Phase,retries:number,reason:string}>=[]
 for(let i=0;i<550;i++){
  const aligned=test!=='fault'&&(test!=='retry'||state.retries>0)
  const contact=aligned&&!(test==='disconnect'&&state.phase==='充电')
  state.tick({dt:.1,soc:i<3?.35:i>320?.91:.18,arrived:i>46,speed:i>46&&test!=='moving'?0:.7,yawRate:0,
    stableFeet:true,nearDock:i>46,aligned,contact,current:contact?1:0,blocked:false,stale:test==='lost'&&i===34})
  if(trace.at(-1)?.phase!==state.phase)trace.push({t:i/10,phase:state.phase,retries:state.retries,reason:state.reason})
 }
 return trace
}
