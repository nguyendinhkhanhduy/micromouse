function validAvoidExtension(d){
 const a=d?.nav_avoid;
 return a===undefined||(Array.isArray(a)&&a.length===4&&a.every(Number.isInteger)&&
  [0,1].includes(a[0])&&a[1]>=0&&a[1]<=8&&a.slice(2).every(x=>x>=0&&x<=65535));
}
function validAvoidPlan(d){
 const a=d?.avoid_plan;
 return a===undefined||(integers(a,8)&&uint(a[0],23)&&uint(a[1],3)&&a.slice(2,6).every(x=>uint(x,255))&&
  a[6]>=0&&a[6]<=1800&&a[7]>=-205&&a[7]<=1200);
}
export function validPidFrame(d){
 return d?.v===1&&Number.isFinite(d.ms)&&Array.isArray(d.pid)&&d.pid.length===15&&d.pid.every(Number.isFinite)&&validAvoidExtension(d);
}
export function validNavTraceFrame(d){
 const t=d?.nav_trace;
 return d?.v===1&&Number.isFinite(d.ms)&&t&&[t.id,t.state,t.total,t.offset,t.interval_ms,t.start_ms,t.reason,t.error,t.changed].every(Number.isInteger)&&
  t.id>0&&[2,3].includes(t.state)&&t.total>0&&t.total<=275&&t.offset>=0&&t.offset<=t.total&&t.interval_ms>=100&&
  [0,1].includes(t.changed)&&Array.isArray(t.config)&&t.config.length===7&&t.config.every(Number.isInteger)&&
  Array.isArray(t.rows)&&t.rows.length<=8&&t.offset+t.rows.length<=t.total&&
  t.rows.every(r=>Array.isArray(r)&&r.length===15&&r.every(Number.isInteger)&&r[0]>=0);
}
const uint=(x,max=4294967295)=>Number.isInteger(x)&&x>=0&&x<=max;
const integers=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(Number.isInteger);
/* [taken, empty, blocks]; bit k = random spot k+1. Optional for older firmware. */
function validSpots(d){
 const s=d?.spots;
 return s===undefined||(integers(s,3)&&uint(s[0],15)&&uint(s[1],15)&&!(s[0]&s[1])&&uint(s[2],255));
}
export function validNavLiveFrame(d){
 const n=d?.nav,r=d?.route_info,a=d?.nav_avoid;
 return validSpots(d)&&d?.v===1&&uint(d.ms)&&d.nav_live===1&&uint(d.motion_rev,65535)&&d.motion_rev>=55&&
  integers(d.ctrl,3)&&d.ctrl[0]===2&&d.ctrl.slice(1).every(x=>uint(x))&&
  integers(n,8)&&(d.confidence_samples===undefined||uint(d.confidence_samples,2))&&validAvoidPlan(d)&&uint(n[0],7)&&uint(n[1],255)&&n[2]>=-100&&n[2]<=1900&&n[3]>=-400&&n[3]<=1300&&Math.abs(n[4])<=1800&&n.slice(5).every(x=>uint(x))&&
  integers(d.drive,4)&&d.drive.every(x=>Math.abs(x)<=1000000)&&
  integers(a,4)&&uint(a[0],1)&&uint(a[1],8)&&a.slice(2).every(x=>uint(x,65535))&&
  integers(r,3)&&uint(r[0])&&(r[1]===0||(r[1]>=2&&r[1]<=65))&&uint(r[2])&&
  Array.isArray(d.vl_live)&&d.vl_live.length===4&&d.vl_live.every(v=>integers(v,6)&&uint(v[0],1)&&uint(v[1],1)&&v[1]<=v[0]&&uint(v[2],65535)&&uint(v[3],255)&&uint(v[4],65535)&&uint(v[5]));
}
export function validRouteFrame(d){
 const r=d?.nav_route;
 return d?.v===1&&uint(d.ms)&&r&&uint(r.epoch)&&uint(r.total,65)&&r.total>=2&&uint(r.offset)&&r.offset<r.total&&
  Array.isArray(r.points)&&r.points.length>0&&r.points.length<=16&&r.offset+r.points.length<=r.total&&
  r.points.every(p=>integers(p,2)&&p[0]>=0&&p[0]<=1800&&p[1]>=-205&&p[1]<=1200);
}
export function validSurveyFrame(d){
 const s=d?.survey;
 return d?.v===1&&uint(d.ms)&&s&&uint(s.count,64)&&uint(s.offset,s.count)&&Array.isArray(s.steps)&&
  s.steps.length<=8&&s.offset+s.steps.length<=s.count&&(s.steps.length>0||s.count===0)&&
  s.steps.every(r=>integers(r,7)&&r.slice(0,3).every(x=>x>=-32768&&x<=32767)&&r.slice(3).every(x=>uint(x,65535)))&&
  (s.check===undefined||(Array.isArray(s.check)&&s.check.length===5&&
   s.check.every(c=>integers(c,4)&&uint(c[0],65535)&&uint(c[1],65535)&&c.slice(2).every(x=>Math.abs(x)<=2000))));
}
export function validIdentFrame(d){
 const s=d?.sysid;
 return d?.v===1&&Number.isFinite(d.ms)&&s&&[s.id,s.state,s.reason,s.total,s.offset].every(Number.isInteger)&&
  s.id>0&&[2,3].includes(s.state)&&s.total>=0&&s.total<=200&&s.offset>=0&&s.offset<=s.total&&
  Array.isArray(s.geom)&&s.geom.length===5&&s.geom.every(Number.isFinite)&&
  Array.isArray(s.rows)&&s.rows.length<=4&&s.offset+s.rows.length<=s.total&&
  s.rows.every(r=>Array.isArray(r)&&(s.speed_test?[4,6].includes(r.length):r.length===4)&&r.every(Number.isFinite));
}
export function validFrame(d) {
 const nums=a=>Array.isArray(a)&&a.every(Number.isFinite);
 if(d?.pwm_tof===1)return d.v===1&&uint(d.ms)&&Array.isArray(d.vl_live)&&d.vl_live.length===4&&
  d.vl_live.every(r=>integers(r,6)&&uint(r[0],1)&&uint(r[1],r[0])&&uint(r[2],65535)&&uint(r[3],255)&&uint(r[4],65535)&&uint(r[5]));
 return d?.v===1&&Number.isFinite(d.ms)&&Number.isFinite(d.seq)&&
  Array.isArray(d.vl)&&d.vl.length===4&&d.vl.every(a=>nums(a)&&a.length===5)&&
  nums(d.imu)&&d.imu.length===8&&nums(d.ir)&&d.ir.length===4&&
  nums(d.enc)&&d.enc.length===2&&nums(d.motor)&&d.motor.length===3&&validAvoidExtension(d);
}

export class LineDecoder {
 constructor(onFrame,onError){this.buffer='';this.decoder=new TextDecoder();this.onFrame=onFrame;this.onError=onError;}
 push(bytes){
  this.buffer+=this.decoder.decode(bytes,{stream:true});
  let end;
  while((end=this.buffer.indexOf('\n'))!==-1){
   const line=this.buffer.slice(0,end).trim();this.buffer=this.buffer.slice(end+1);
   if(!line)continue;
   try{const frame=JSON.parse(line);if(!validFrame(frame)&&!validPidFrame(frame)&&!validIdentFrame(frame)&&!validNavTraceFrame(frame)&&!validNavLiveFrame(frame)&&!validRouteFrame(frame)&&!validSurveyFrame(frame))throw Error('Invalid telemetry v1');this.onFrame(frame);}catch{this.onError();}
  }
  if(this.buffer.length>16384){this.buffer='';this.onError();}
 }
}
