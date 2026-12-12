import {validNavTraceFrame} from './protocol.js';
export const NAV_TRACE_STORAGE='team15.navtrace.v1';
const LIMITS=['cua','profile cua/phanh','sai lệch bám','chênh tốc bánh chưa đạt','đang tăng tốc','bánh chưa theo kịp','gần đích','PWM chạm trần'];
function ordered(meta,rows){
 if(!meta||rows.length!==meta.total||!meta.config||meta.config.length!==7)throw Error('Chưa nhận đủ dữ liệu A*.');
 if(!validNavTraceFrame({v:1,ms:0,nav_trace:{...meta,state:3,offset:0,rows:rows.slice(0,8)}}))throw Error('Thông tin lượt A* không hợp lệ.');
 let last=-1;
 for(const row of rows){if(row.length!==15||!row.every(Number.isInteger)||row[0]<=last)throw Error('Mẫu A* thiếu hoặc sai thứ tự thời gian.');last=row[0];}
 return rows;
}
export function navTraceSummary(meta,rows){
 ordered(meta,rows);const groups=[{time:0,target:0,speed:0},{time:0,target:0,speed:0}],limits=Array(8).fill(0);
 rows.forEach((r,i)=>{const dt=i?(r[0]-rows[i-1][0])/1000:0,g=groups[(r[14]&1)?1:0];g.time+=dt;g.target+=(r[3]+r[4])/20*dt;g.speed+=(r[5]+r[6])/20*dt;limits.forEach((_,bit)=>{if(r[14]&(1<<bit))limits[bit]+=dt;});});
 return {duration:rows.at(-1)[0]/1000,straight:groups[0],curve:groups[1],limits};
}
export function navTraceCSV(meta,rows){
 ordered(meta,rows);
 const header=['run_id','start_ms','time_s','dt_s','x_mm','y_mm','left_target_mm_s','right_target_mm_s','left_mm_s','right_mm_s','left_pwm_pct','right_pwm_pct','cross_track_mm','heading_error_deg','curvature_per_mm','curve_index','speed_scale','limit_flags','limited_curve','limited_profile','limited_tracking','limited_wheel_lag','limited_accel','limited_speed_lead','near_goal','pwm_saturated','clipped','left_kp','left_ki','left_kd','right_kp','right_ki','right_kd','cruise_mm_s','end_reason','end_error','settings_changed','firmware','imu_retries','curve_max_mm_s','accel_mm_s2'];
 const lines=rows.map((r,i)=>[meta.id,meta.start_ms,r[0]/1000,i?(r[0]-rows[i-1][0])/1000:0,r[1]/10,r[2]/10,r[3]/10,r[4]/10,r[5]/10,r[6]/10,r[7]/100,r[8]/100,r[9]/100,r[10]*180/(1000*Math.PI),r[11]/1e6,r[12],r[13]/1000,r[14],...Array.from({length:8},(_,b)=>Number(!!(r[14]&(1<<b)))),Number(!!(r[14]&32768)),...meta.config.slice(0,6).map(v=>v/1e6),meta.config[6],meta.reason,meta.error,meta.changed,meta.firmware??39,(r[14]>>8)&3,meta.limits?.[1]??'',meta.limits?.[2]??''].join(','));
 return header.join(',')+'\n'+lines.join('\n')+'\n';
}
export class NavTracePanel{
 constructor({after,connected,send}){
  this.connected=connected;this.send=send;this.rows=new Map();this.meta=null;this.state=0;this.id=0;this.conflict=false;
  const section=document.createElement('section');section.className='panel';
  section.innerHTML='<div class="panel-head"><div><span class="eyebrow">A* · THU TỰ ĐỘNG</span><h2>Dữ liệu tốc độ và ôm cua</h2></div></div><p>FW39 trở lên tự ghi từ lúc bám tuyến tới khi về đích, STOP hoặc dừng lỗi. Giữ nguyên PID trong lượt chạy. Sau khi dừng, chờ truyền đủ rồi xuất CSV; nhận dữ liệu không tự bật motor. Lượt dài tự giảm mật độ mẫu để giữ cả đầu và cuối tuyến.</p><p id="nav-trace-status" role="status">Nạp FW39 rồi chạy A* để tự thu dữ liệu.</p><div class="pid-actions"><button id="nav-trace-export" type="button" disabled>Xuất CSV A*</button><button id="nav-trace-replay" type="button">Nhận lại dữ liệu</button></div><p id="nav-trace-summary"></p>';
  after.after(section);this.section=section;
  section.querySelector('#nav-trace-export').onclick=()=>{
   try{const csv=navTraceCSV(this.meta,this.list()),url=URL.createObjectURL(new Blob([csv],{type:'text/csv;charset=utf-8'})),a=document.createElement('a');a.href=url;a.download=`team15-astar-${this.meta.id}-${Date.now()}.csv`;a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);}catch(e){this.status(e.message);}
  };
  section.querySelector('#nav-trace-replay').onclick=()=>{
   if(!connected()){this.status('Kết nối Bluetooth trước khi nhận lại.');return;}
   if(this.state===1||this.motionBusy){this.status('Xe đang chạy/hiệu chuẩn; dừng xe trước khi yêu cầu truyền lại.');return;}
   if(this.state===2){this.status('Đang truyền lượt hiện tại; chờ kết thúc truyền rồi nhận lại nếu còn thiếu.');return;}
   this.rows.clear();this.meta=null;this.conflict=false;section.querySelector('#nav-trace-export').disabled=true;
   this.transferEnded=false;this.state=2;
   send('H');this.status('Đã yêu cầu truyền lại lượt A* còn giữ trên xe; motor không được bật.');
  };
  try{const saved=JSON.parse(globalThis.localStorage?.getItem(NAV_TRACE_STORAGE)||'null');if(saved?.version===1){navTraceCSV(saved.meta,saved.rows);this.meta=saved.meta;this.id=saved.meta.id;this.state=3;saved.rows.forEach((r,i)=>this.rows.set(i,r));this.complete('Đã khôi phục dữ liệu A* đã lưu trên trình duyệt.');}}catch{}
 }
 status(message){this.section.querySelector('#nav-trace-status').textContent=message;}
 list(){return [...this.rows.entries()].sort((a,b)=>a[0]-b[0]).map(([,r])=>r);}
 reset(id){this.id=id;this.runLimits=this.limits||null;this.rows.clear();this.meta=null;this.conflict=false;this.transferEnded=false;this.section.querySelector('#nav-trace-export').disabled=true;this.section.querySelector('#nav-trace-summary').textContent='';}
 accept(frame){
  if(Array.isArray(frame.nav_limits)&&frame.nav_limits.length===3&&frame.nav_limits.every(Number.isInteger))this.limits=frame.nav_limits;
  if(Array.isArray(frame.ctrl)&&Array.isArray(frame.nav))this.motionBusy=frame.ctrl[0]===2&&[1,2].includes(frame.nav[0]);
  const s=frame.nav_trace_status;
  if(Array.isArray(s)&&s.length===7&&s.every(Number.isInteger)&&s[0]>0){
   if(s[0]!==this.id||(s[1]===1&&this.state!==1))this.reset(s[0]);
   this.state=s[1];
   if(s[1]===1)this.status(`Đang tự thu A* #${s[0]} · ${s[2]} mẫu · khoảng ${s[3]} ms/mẫu. Đủ đường sẽ tự chốt; STOP vẫn dừng ngay.`);
   if(s[1]===2)this.status(`Xe đã dừng · đang chờ truyền dữ liệu A* #${s[0]}. Chờ nhận đủ trước lượt chạy mới.`);
   if(s[1]===3&&(!this.meta||this.rows.size<this.meta.total)){this.transferEnded=true;this.status(`Lượt A* #${s[0]} đã truyền xong trên xe; trình duyệt chưa nhận đủ. Bấm Nhận lại dữ liệu.`);}
  }
  if(!validNavTraceFrame(frame))return;
  const t=frame.nav_trace;
  if(t.id!==this.id||(this.meta&&this.meta.start_ms!==t.start_ms))this.reset(t.id);
  if(this.meta&&(this.meta.total!==t.total||JSON.stringify(this.meta.config)!==JSON.stringify(t.config)))this.conflict=true;
  this.meta={limits:this.runLimits||null,id:t.id,total:t.total,start_ms:t.start_ms,interval_ms:t.interval_ms,config:t.config,reason:t.reason,error:t.error,changed:t.changed,firmware:Number.isInteger(frame.motion_rev)?frame.motion_rev:39};this.transferEnded=this.transferEnded||t.state===3;this.state=this.transferEnded?3:t.state;
  t.rows.forEach((r,i)=>{const index=t.offset+i,old=this.rows.get(index);if(old&&JSON.stringify(old)!==JSON.stringify(r))this.conflict=true;this.rows.set(index,r);});
  this.status(`Đang nhận A* #${t.id} · ${this.rows.size}/${t.total} mẫu.`);
  if(this.rows.size===t.total&&!this.conflict){
   try{this.complete();}catch(e){this.status(e.message+' Bấm Nhận lại dữ liệu.');}
  }else if(this.transferEnded)this.status(`Thiếu dữ liệu A* #${t.id}: ${this.rows.size}/${t.total} mẫu. Bấm Nhận lại dữ liệu; chưa dùng file để chỉnh.`);
  if(this.conflict)this.status('Các gói cùng lượt không khớp; bấm Nhận lại dữ liệu.');
 }
 complete(message){
  this.state=3;this.transferEnded=true;
  const rows=this.list(),summary=navTraceSummary(this.meta,rows);let stored=false;
  try{globalThis.localStorage.setItem(NAV_TRACE_STORAGE,JSON.stringify({version:1,meta:this.meta,rows}));stored=true;}catch{}
  this.section.querySelector('#nav-trace-export').disabled=false;
  this.status(message||`Đã nhận đủ ${rows.length}/${rows.length} mẫu A* #${this.meta.id} · ${summary.duration.toFixed(1)} giây · ${this.meta.reason===1?'đến đích':this.meta.reason===2?'STOP':'dừng lỗi '+this.meta.error}. ${stored?'Đã lưu trên trình duyệt; bấm Xuất CSV A*.':'Bấm Xuất CSV A* để giữ file.'}`);
  const describe=(g,name)=>g.time?`${name}: đặt ${(g.target/g.time).toFixed(1)}, đo ${(g.speed/g.time).toFixed(1)} mm/s`:null;
  const primary=summary.limits.map((time,i)=>({time,i})).sort((a,b)=>b.time-a.time).filter(x=>x.time>0).slice(0,3).map(x=>`${LIMITS[x.i]} ${x.time.toFixed(1)} s`).join('; ');
  this.section.querySelector('#nav-trace-summary').textContent=[describe(summary.straight,'Thẳng'),describe(summary.curve,'Cua'),primary?`Giới hạn được ghi: ${primary}`:null,this.meta.changed?'PID/mục tiêu đã đổi giữa lượt; cần đối chiếu trước khi chỉnh.':null].filter(Boolean).join(' · ');
 }
}
