export class RunTimer{
 constructor(){this.reset();}
 reset(){this.runId=null;this.lastStamp=null;this.phase=0;this.controlMode=0;this.clearRun();}
 clearRun(){this.startMs=null;this.elapsedMs=0;this.finished=false;this.exact=false;this.outcome='Chờ xe chạy';}
 stop(outcome){if(this.startMs!==null&&!this.finished){this.finished=true;this.outcome=outcome;}}
 receive(frame){
  if(!Number.isFinite(frame.ms))return;
  const stamp=frame.ms>>>0;
  if(this.lastStamp!==null&&stamp<this.lastStamp&&this.lastStamp-stamp<0x80000000)this.reset();
  this.lastStamp=stamp;
  const run=frame.route_info?.[2];
  if(Number.isInteger(run)&&run!==this.runId){if(this.runId!==null)this.clearRun();this.runId=run;}
  const nav=frame.nav;
  if(Array.isArray(frame.ctrl))this.controlMode=frame.ctrl[0];
  else if(Number.isInteger(frame.ctrl_mode))this.controlMode=frame.ctrl_mode;
  else if(frame.pwm_tof===1)this.controlMode=0;
  if(Array.isArray(nav)){
   if(nav[0]===1&&this.phase!==1)this.clearRun();
   this.phase=nav[0];
   if(this.startMs===null&&this.controlMode===2&&[2,5,6,7].includes(this.phase)){
    this.startMs=stamp;this.outcome='Đang chạy';
   }
  }
  if(this.startMs!==null&&!this.finished&&(Array.isArray(nav)||Array.isArray(frame.ctrl)||Number.isInteger(frame.ctrl_mode)||frame.pwm_tof===1)){
   this.elapsedMs=(stamp-this.startMs)>>>0;
   if(this.controlMode!==2)this.stop('Đã dừng');
   else if(this.phase===3)this.stop('Đã về đích');
   else if(this.phase===4)this.stop('Dừng do lỗi');
  }
  // Match the start as well as the ID, since an unsent old trace can retain its ID.
  const trace=frame.nav_trace;
  if(trace?.id===this.runId&&this.startMs!==null&&Number.isFinite(trace.start_ms)&&
     ((this.startMs-trace.start_ms)>>>0)<=1000&&trace.rows?.length&&trace.offset+trace.rows.length===trace.total){
   const elapsed=trace.rows.at(-1)[0];
   if(Number.isFinite(elapsed)&&elapsed>=0&&[1,2,3].includes(trace.reason)){
    this.elapsedMs=elapsed;this.finished=true;this.exact=true;
    this.outcome=trace.reason===1?'Đã về đích':trace.reason===2?'Đã dừng':'Dừng do lỗi';
   }
  }
 }
 get display(){
  if(this.startMs===null)return '—';
  const tenths=Math.floor(this.elapsedMs/100),minutes=Math.floor(tenths/600);
  return `${String(minutes).padStart(2,'0')}:${String(Math.floor(tenths/10)%60).padStart(2,'0')}.${tenths%10}`;
 }
 get label(){return this.startMs===null?this.outcome:`${this.exact?'Theo bản ghi xe':'Ước tính từ dữ liệu xe'} · ${this.outcome}`;}
}
