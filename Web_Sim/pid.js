export const PID_DEFAULTS=[0.08,0.2,0,0.08,0.2,0,30];
export const PID_STORAGE_KEY='team15.pid.settings.v1';
export function manualSpeedCSV(meta,rows){
 if(!meta||!Number.isInteger(meta.total)||meta.total<1||meta.total>200||rows.size!==meta.total||
    !Array.isArray(meta.config)||meta.config.length!==8||!meta.config.every(Number.isFinite)||
    !Array.isArray(meta.geom)||meta.geom.length!==5||!meta.geom.every(Number.isFinite)||
    meta.geom.slice(0,3).some(x=>x<=0)||meta.geom.slice(3).some(x=>Math.abs(x)!==1))throw Error('Chưa nhận đủ dữ liệu/config/geometry để xuất CSV.');
 const names=['sample','time_s','dt_s','left_delta','right_delta','target_left_mm_s','target_right_mm_s','left_mm_s','right_mm_s','left_raw_mm_s','right_raw_mm_s','left_pwm_requested_pct','right_pwm_requested_pct','left_pwm_timer_pct','right_pwm_timer_pct','left_distance_mm','right_distance_mm','kp_left_start','ki_left_start','kd_left_start','kp_right_start','ki_right_start','kd_right_start','requested_speed_start_mm_s','settings_changed','zero_io_valid','pwm_mode_bits','pwm_af_bits','pwm_pin_levels','direction_io_bits'];
 const io=Array.isArray(meta.io_zero)&&meta.io_zero.length===5&&meta.io_zero.every(Number.isFinite)?meta.io_zero:[0,0,0,0,0];
 const lines=[names.join(',')],direction=meta.command===66?-1:1,g=meta.geom;
 let t=0,dl=0,dr=0;
 for(let i=0;i<meta.total;i++){
  const r=rows.get(i);if(!r||r.length!==11||!r.every(Number.isFinite)||r[0]<=0)throw Error('Thiếu hoặc sai mẫu tốc độ.');
  const dt=r[0]/1000,l=direction*r[1]*g[3]*Math.PI*g[0]/g[1],right=direction*r[2]*g[4]*Math.PI*g[0]/g[2];
  t+=dt;dl+=l;dr+=right;
  lines.push([i+1,t,dt,r[1],r[2],r[3]/10,r[4]/10,r[5]/10,r[6]/10,l/dt,right/dt,r[7]/1e6,r[8]/1e6,r[9]/1e6,r[10]/1e6,dl,dr,...meta.config.slice(1,7).map(x=>x/1e6),meta.config[7],meta.changed?1:0,...io].join(','));
 }
 return lines.join('\n')+'\n';
}
// Describe one MCU capture only.
export function summarizeManualSpeed(meta,rows){
 if(!meta||!Number.isInteger(meta.total)||meta.total<2||meta.total>200||rows.size!==meta.total)return null;
 const samples=Array.from({length:meta.total},(_,i)=>rows.get(i));
 if(samples.some(r=>!Array.isArray(r)||r.length!==11||!r.every(Number.isFinite)||r[0]<=0))return null;
 const duration=samples.reduce((t,r)=>t+r[0]/1000,0),start=duration/2;
 const wheels=[0,1].map(w=>{
  let time=0,weight=0,sum=0,square=0,target=0,pwm=0,min=Infinity,max=-Infinity;
  for(const r of samples){
   const dt=r[0]/1000,end=time+dt,span=Math.max(0,end-Math.max(time,start));time=end;
   if(!span)continue;
   const value=r[5+w]/10;
   weight+=span;sum+=span*value;square+=span*value*value;
   target+=span*r[3+w]/10;pwm+=span*r[9+w]/1e6;
   min=Math.min(min,value);max=Math.max(max,value);
  }
  const mean=sum/weight;
  return {mean,target:target/weight,stddev:Math.sqrt(Math.max(0,square/weight-mean*mean)),min,max,pwm:pwm/weight};
 });
 return {count:meta.total,duration,window:duration-start,wheels,changed:!!meta.changed};
}
export function pidPacket(id,values,scale=1000000){
 const limits=[2,5,.1,2,5,.1,65535];
 if(!Number.isInteger(id)||id<1||id>999999||values.length!==7||values.some((x,i)=>!Number.isFinite(x)||x<0||x>limits[i])||values[6]<10)throw Error('Thông số PID ngoài giới hạn');
 if(![1000,1000000].includes(scale))throw Error('Độ phân giải PID không hợp lệ');
 const rounded=values.slice(0,6).map(x=>Math.round(x*scale));
 if(rounded.some((v,i)=>v===0&&values[i]>0))throw Error('Hệ số quá nhỏ cho firmware hiện tại. Cần bản PID độ phân giải 0,000001.');
 return (scale===1000000?'~':'@')+[id,...rounded,Math.round(values[6])].join(',')+';';
}

export class PIDPanel{
 constructor({after,connected,send,startTrial,captureManual}){
  this.connected=connected;this.send=send;this.id=0;this.request=null;this.data=null;this.at=0;this.history=[];
  this.runs=new Map();this.lastBoardMs=null;this.runCutoff=0;
  this.haveUserSettings=false;
  this.speedTraceId=null;this.speedTraceRows=new Set();
  this.speedTraceData=new Map();this.speedTraceMeta=null;this.capturePending=false;
  this.autoSyncAttempted=false;
  this.gainScale=1000000;
  const section=document.createElement('section');section.className='panel pid-panel';
  section.innerHTML=`<div class="panel-head"><div><span class="eyebrow">ENCODER · 50 HZ</span><h2>1 · Chạy thẳng PID liên tục</h2></div><label><input id="pid-live" type="checkbox" checked> Gửi khi chỉnh</label></div>
   <p>Chọn Điều khiển tay · PID tốc độ, bật điều khiển và đặt mục tiêu 30 mm/s. Giữ Tiến/W để chạy liên tục; giữ Trái/Phải để quay một góc tối đa 30° bằng PID (FW30). Thả nút hoặc Space để dừng. Khi đang chạy tay, A* không tham gia điều khiển. Các hệ số bên dưới cũng dùng khi chạy A*.</p>
   <div class="pid-grid"><b>Bánh</b><b>Kp</b><b>Ki</b><b>Kd</b>
   ${['Trái','Phải'].map((name,w)=>`<b>${name}</b>${['Kp','Ki','Kd'].map((g,i)=>`<label><span class="sr-only">${g} bánh ${name}</span><input id="pid-${w*3+i}" type="number" min="0" max="${[2,5,.1][i]}" step="0.000001" value="${PID_DEFAULTS[w*3+i]}"></label>`).join('')}`).join('')}</div>
   <div class="pid-actions"><label>Tốc độ mục tiêu <input id="pid-6" type="number" min="10" max="65535" step="1" value="30"> mm/s</label><button id="pid-apply" type="button">Gửi xuống xe</button><button id="pid-step-30" type="button">Đặt mục tiêu 30 mm/s</button><button id="pid-default" type="button">Hệ số khởi đầu</button></div>
   <p id="pid-storage">Thông số hợp lệ sẽ được lưu trên trình duyệt này.</p><p id="pid-status" role="status">Kết nối Bluetooth để nhận PID từ xe.</p><p id="pid-applied">Chưa có thông số xe xác nhận.</p>
   <div class="pid-metrics"><strong id="pid-left">Trái: —</strong><strong id="pid-right">Phải: —</strong><strong id="pid-skew">Lệch: —</strong></div><details class="pid-details"><summary>Chi tiết PWM và chẩn đoán</summary><p id="pid-timer">Chờ phản hồi PWM timer.</p><p id="pid-pwm-test" role="status"></p></details>
   <div class="pid-distance" role="status" aria-live="polite"><b>Quãng đường lượt Tiến/Lùi · từ encoder</b><div class="pid-metrics"><strong id="pid-distance-left">Trái: — cm</strong><strong id="pid-distance-right">Phải: — cm</strong><strong id="pid-distance-mean">Trung bình: — cm</strong></div><p id="pid-distance-note">Chờ firmware gửi quãng đường. Dòng lệch hai bánh phía trên không phải tổng quãng đường.</p></div>
   <svg id="pid-chart" viewBox="0 0 600 130" role="img" aria-label="Đồ thị tốc độ: trái màu xanh, phải màu cam, mục tiêu nét đứt"></svg>
   <p>Đồ thị phản hồi trực tiếp chỉ để theo dõi. Lượt thu 20 ms bên dưới dùng để đánh giá tốc độ; xe chạy PID tay có PWM tối đa 20%, A* tối đa 100%. Giữ nguyên PID trong một lượt đo. FW35 bỏ chặn tốc độ 100 mm/s. Với A*, mục tiêu là tốc độ hành trình tối đa; xe giảm tốc trước cua và khi sai lệch bám tăng. Xem tốc độ đặt và tốc độ đo bên dưới; Dùng nút A* thẳng 700 để gửi mục tiêu đoạn thẳng; tâm xe qua cua tối đa 50 mm/s và có thể thấp hơn theo bán kính. Đoạn thẳng ngắn có thể chưa đạt đủ 700 trước khi phải giảm tốc. Chỉ dùng giá trị khi dòng Xe xác nhận đã áp dụng.</p>`;
  after.after(section);this.section=section;
  const capture=document.createElement('div');capture.className='pid-actions';capture.innerHTML='<label>Số mẫu <select id="pid-capture-count"><option value="25">25 mẫu · 0,5 giây</option><option value="50" selected>50 mẫu · 1 giây</option><option value="100">100 mẫu · 2 giây</option><option value="200">200 mẫu · 4 giây</option></select></label><button id="pid-capture-manual" type="button">Thu khi chạy tay</button><button id="pid-export-speed" type="button" disabled>Xuất CSV tốc độ</button>';section.append?.(capture);
  const speedLog=document.createElement('p');speedLog.id='pid-speed-log';speedLog.textContent='Mặc định 50 mẫu (~1 giây chạy). Giữ W cho xe khởi động và chạy đều rồi bấm Thu; hoặc bấm Thu trước khi giữ Tiến để xem cả lúc khởi động. Đủ mẫu vẫn chạy liên tục, thả W/Space để dừng và chờ truyền dữ liệu. Mỗi lượt phân tích riêng.';section.append?.(speedLog);
  section.querySelector('#pid-capture-manual').onclick=()=>{
   if(this.request){section.querySelector('#pid-speed-log').textContent='Chờ xe xác nhận PID trước khi thu.';return;}
   if(this.traceWaiting){section.querySelector('#pid-speed-log').textContent='Chờ truyền xong lượt cũ trước khi thu lượt mới.';return;}
   if(captureManual?.(Number(section.querySelector('#pid-capture-count').value)||50)){
    this.capturePending=true;section.querySelector('#pid-export-speed').disabled=true;section.querySelector('#pid-speed-summary').textContent='Đang chờ lượt thu mới; chưa có kết quả mới.';
    section.querySelector('#pid-speed-log').textContent='Đã yêu cầu thu. Giữ Tiến/W để chạy; nhả nút để dừng. Thu dữ liệu không tự bật hoặc dừng motor.';
   }
  };
  section.querySelector('#pid-export-speed').onclick=()=>{
   try{
    const csv=manualSpeedCSV(this.speedTraceMeta,this.speedTraceData),url=URL.createObjectURL(new Blob([csv],{type:'text/csv;charset=utf-8'}));
    const a=document.createElement('a');a.href=url;a.download=`team15-speed-${this.speedTraceId}-${Date.now()}.csv`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
   }catch(e){section.querySelector('#pid-speed-log').textContent=e.message;}
  };
  const summary=document.createElement('p');summary.id='pid-speed-summary';summary.setAttribute?.('role','status');summary.textContent='Chưa có lượt thu hoàn chỉnh. Kết quả tốc độ sẽ hiện ở đây, không cần MATLAB.';section.append?.(summary);
  const later=document.createElement('details');later.className='pid-details';later.innerHTML='<summary>2 · Đo quãng đường 20/30/50 cm và lịch sử lượt chạy</summary>';section.append?.(later);
  const trial=document.createElement('div');trial.className='pid-actions';trial.innerHTML=[20,30,50].map(cm=>`<button id="pid-${cm}cm" type="button">Thử đi thẳng ${cm} cm</button>`).join('')+'<p id="pid-trial">Đánh dấu mốc trên sàn, bật điều khiển tay rồi bấm thử. Xe tự dừng theo encoder; STOP/Space hủy ngay. Mỗi bài đo từ vị trí lúc bấm; Clear chỉ xóa lịch sử. Đo cùng một điểm trên thân xe trước và sau khi xe đứng hẳn.</p>';later.append?.(trial);
  for(const cm of [20,30,50])section.querySelector(`#pid-${cm}cm`).onclick=()=>startTrial?.(cm);
  const runs=document.createElement('div');runs.innerHTML='<h3>5 nhịp tiến/lùi gần nhất</h3><p id="pid-run-help">Chờ bản ghi từng nhịp từ firmware mới.</p><div style="overflow-x:auto"><table style="width:100%;text-align:left"><thead><tr><th>Nhịp</th><th>Lệnh</th><th>Thời gian</th><th>Xung trái/phải</th><th>Đỉnh mm/s trái/phải</th><th>PWM lệnh đỉnh trái/phải</th><th>Lý do dừng</th></tr></thead><tbody id="pid-runs"></tbody></table></div><p>PWM lệnh đỉnh là mức điều khiển cao nhất đã yêu cầu, không phải phép đo điện tại chân.</p>';later.append?.(runs);
  for(let i=0;i<7;i++)section.querySelector('#pid-'+i).addEventListener('input',()=>{
   clearTimeout(this.debounce);this.request=null;
   this.haveUserSettings=true;
   try{this.saveSettings();}catch{} /* Incomplete input must not replace the saved valid settings. */
   section.querySelector('#pid-status').textContent='Đã sửa, chưa được xe xác nhận.';
   if(section.querySelector('#pid-live').checked)this.debounce=setTimeout(()=>this.apply(),180);
  });
  section.querySelector('#pid-apply').onclick=()=>this.apply();
  section.querySelector('#pid-step-30').onclick=()=>{section.querySelector('#pid-6').value=30;this.apply();};
  const fast=document.createElement('button');fast.type='button';fast.id='pid-nav-700';fast.textContent='A* · thẳng 700, cua tự giảm';
  section.querySelector('#pid-step-30').after?.(fast);
  section.querySelector('#pid-nav-700').onclick=()=>{
   if(!(this.motionRevision>=38)){section.querySelector('#pid-status').textContent='Chế độ thẳng 700 / cua chậm cần FW38. Nạp lại rồi chờ xe xác nhận phiên bản.';return;}
   section.querySelector('#pid-6').value=700;this.apply();
  };
  section.querySelector('#pid-default').onclick=()=>{PID_DEFAULTS.forEach((v,i)=>section.querySelector('#pid-'+i).value=v);this.apply();};
  section.querySelector('#pid-live').onchange=()=>{clearTimeout(this.debounce);try{this.saveSettings();}catch{}if(section.querySelector('#pid-live').checked)this.apply();};
  this.restoreSettings();
  this.timer=setInterval(()=>this.refresh(),250);
 }
 readValues(){
  const values=Array.from({length:7},(_,i)=>{const input=this.section.querySelector('#pid-'+i);return String(input.value).trim()===''?NaN:Number(input.value);});
  pidPacket(1,values);return values;
 }
 saveSettings(values=this.readValues()){
  pidPacket(1,values);
  this.haveUserSettings=true;
  try{
   if(!globalThis.localStorage)throw Error('Storage unavailable');
   globalThis.localStorage.setItem(PID_STORAGE_KEY,JSON.stringify({version:1,values,live:this.section.querySelector('#pid-live').checked}));
   this.section.querySelector('#pid-storage').textContent='Đã lưu thông số trên trình duyệt. Xe chỉ xác nhận khi nhận được lệnh gửi.';
  }catch{this.section.querySelector('#pid-storage').textContent='Trình duyệt không cho lưu thông số; đóng trang có thể mất cài đặt.';}
 }
 restoreSettings(){
  try{
   const raw=globalThis.localStorage?.getItem(PID_STORAGE_KEY);if(!raw)return;
   const saved=JSON.parse(raw);
   if(saved.version!==1||!Array.isArray(saved.values)||typeof saved.live!=='boolean')throw Error('Invalid settings');
   pidPacket(1,saved.values);
   saved.values.forEach((v,i)=>this.section.querySelector('#pid-'+i).value=String(v));
   this.section.querySelector('#pid-live').checked=saved.live;
   this.haveUserSettings=true;
   this.section.querySelector('#pid-storage').textContent='Đã khôi phục thông số đã lưu. Khi bật Gửi khi chỉnh, web tự gửi lại lúc kết nối và xe đang dừng; chờ xe xác nhận.';
  }catch{this.section.querySelector('#pid-storage').textContent='Không đọc được thông số đã lưu; đang dùng hệ số khởi đầu.';}
 }
 clearHistory(){
  this.runs.clear();this.runCutoff=this.lastBoardMs??Infinity;
  this.section.querySelector('#pid-runs').innerHTML='';
  this.section.querySelector('#pid-run-help').textContent='Đã clear. Bắt đầu đếm nhịp mới.';
  this.section.querySelector('#pid-speed-summary').textContent='Lịch sử đồ thị đã xóa; lượt CSV gần nhất vẫn được giữ để xuất.';
  this.history=[];this.data=null;this.at=0;this.refresh();
 }
 includeRun(run){return Array.isArray(run)&&[11,13].includes(run.length)&&run.every(Number.isFinite)&&run[0]>0&&run[1]>=this.runCutoff;}
 apply(){
  clearTimeout(this.debounce);
  const status=this.section.querySelector('#pid-status');
  try{
   const values=this.readValues();this.saveSettings(values);
   if(!this.connected()){status.textContent='Chưa kết nối Bluetooth; chưa gửi thông số.';return;}
   if(values[6]>100&&!(this.motionRevision>=35))throw Error('Mục tiêu trên 100 mm/s cần FW35. Nạp lại rồi chờ xe xác nhận phiên bản.');
   this.id=this.id%999999+1;
   const packet=pidPacket(this.id,values,this.gainScale);
   this.request={id:this.id,packet,scale:this.gainScale,expected:packet.slice(1,-1).split(',').map(Number),sent:Date.now(),tries:1};
   this.send(this.request.packet);status.textContent='Đang gửi #'+this.id+' · chờ xe xác nhận…';
  }catch(e){this.request=null;status.textContent=e.message;}
 }
 accept(frame){
  const d=frame.pid;
  if(!Array.isArray(d)||d.length!==15||!d.every(Number.isFinite))return;
  const scale=frame.gain_scale??1000;
  if(![1000,1000000].includes(scale))return;
  this.gainScale=scale;
  if(!this.haveUserSettings&&this.connected()){
   const values=[...d.slice(1,7).map(v=>v/this.gainScale),d[7]];
   try{
    pidPacket(1,values);
    values.forEach((v,i)=>this.section.querySelector('#pid-'+i).value=String(v));
    this.saveSettings(values);
   }catch{}
  }
  if(Number.isFinite(frame.ms)&&this.lastBoardMs!==null&&frame.ms<this.lastBoardMs)this.manualDistance=null;
  if(Number.isFinite(frame.ms)){
   if(this.lastBoardMs!==null&&frame.ms<this.lastBoardMs){this.runs.clear();this.runCutoff=0;this.autoSyncAttempted=false;this.speedTraceId=null;this.speedTraceRows.clear();this.speedTraceData.clear();this.speedTraceMeta=null;this.capturePending=false;}
   if(this.runCutoff===Infinity)this.runCutoff=frame.ms;
   this.lastBoardMs=frame.ms;
  }
  if(this.includeRun(frame.run)){
   this.runs.set(frame.run[0],frame.run);
   const recent=[...this.runs.values()].sort((a,b)=>b[0]-a[0]).slice(0,5);
   this.runs=new Map(recent.map(r=>[r[0],r]));
   const reasons=['','Thả nút / STOP','Đổi lệnh','Mất heartbeat','Vòng lặp trễ','Encoder / lệch >20 mm','Bánh không tiến triển','Lỗi UART','Đổi chế độ','Kết thúc bài thử · đã phanh','Quá thời gian thử','Vượt tốc độ cho phép'];
   this.section.querySelector('#pid-run-help').textContent='Đã ghi '+recent.length+'/5 nhịp mới. Bản ghi vẫn giữ sau khi dừng; xuất JSONL khi đủ 5.';
   const commandLabel=c=>({70:'Tiến',66:'Lùi',84:'Thử 20 cm',85:'Thử 30 cm',86:'Thử 50 cm'})[c]||'Khác';
   this.section.querySelector('#pid-runs').innerHTML=recent.map(r=>`<tr><td>#${r[0]}</td><td>${commandLabel(r[3])}</td><td>${r[2]} ms</td><td>${r[5]} / ${r[6]}</td><td>${(r[7]/10).toFixed(1)} / ${(r[8]/10).toFixed(1)}</td><td>${(r.length===13?r[11]/10:r[9]).toFixed(1)}% / ${(r.length===13?r[12]/10:r[10]).toFixed(1)}%</td><td>${reasons[r[4]]||'Khác'}</td></tr>`).join('');
  }
  this.navDrive=frame.ctrl_mode===2&&Array.isArray(frame.nav_drive)&&frame.nav_drive.length===14&&frame.nav_drive.every(Number.isFinite)?frame.nav_drive:null;
  this.controlMode=frame.ctrl_mode??0;
  this.manualPWM=frame.manual_pwm===1;this.data=d;this.pwm10=Array.isArray(frame.pwm10)&&frame.pwm10.length===2&&frame.pwm10.every(Number.isFinite)?frame.pwm10:null;
  this.pwmU6=Array.isArray(frame.pwm_u6)&&frame.pwm_u6.length===2&&frame.pwm_u6.every(Number.isFinite)?frame.pwm_u6:null;
  this.pwmHardware=Array.isArray(frame.pwm_hw)&&frame.pwm_hw.length===6&&frame.pwm_hw.every(Number.isFinite)?frame.pwm_hw:null;
  this.speedGuard=Array.isArray(frame.guard)&&frame.guard.length===2&&frame.guard.every(Number.isFinite)?frame.guard:null;
  this.motionRevision=Number.isInteger(frame.motion_rev)?frame.motion_rev:null;
  if(Array.isArray(frame.manual_distance)&&frame.manual_distance.length===8&&frame.manual_distance.every(Number.isFinite))this.manualDistance=frame.manual_distance.slice();
  this.pwmTiming=Array.isArray(frame.pwm_timing)&&frame.pwm_timing.length===4&&frame.pwm_timing.every(Number.isFinite)?frame.pwm_timing:null;
  this.pwmRight=Array.isArray(frame.pwm_right)&&frame.pwm_right.length===5&&frame.pwm_right.every(Number.isFinite)?frame.pwm_right:null;
  this.pwmTest=Array.isArray(frame.pwm_test)&&[5,7].includes(frame.pwm_test.length)&&frame.pwm_test.every(Number.isInteger)?frame.pwm_test:null;
  this.at=Date.now();
  const traceStatus=frame.speed_trace_status,log=this.section.querySelector('#pid-speed-log');
  const captureLimit=[25,50,100,200].includes(frame.speed_capture_limit)?frame.speed_capture_limit:200;
  if(Array.isArray(traceStatus)&&traceStatus[1]===4)log.textContent=`Đã sẵn sàng thu ${captureLimit} mẫu (~${captureLimit*.02} giây). Giữ Tiến/W để chạy; nhả nút để dừng xe.`;
  if(Array.isArray(traceStatus)&&traceStatus.length===4&&traceStatus.every(Number.isInteger)&&traceStatus[0]>0){
   const [id,state,total]=traceStatus;
   if(id!==this.speedTraceId){this.speedTraceId=id;this.speedTraceRows.clear();this.speedTraceData.clear();this.speedTraceMeta=null;this.capturePending=false;}
   this.traceWaiting=state===2;
   if(state===1)log.textContent=`Đang ghi tốc độ/PWM 20 ms · lượt #${id} · ${total}/${captureLimit} mẫu. Nhả Tiến/Space để dừng xe.`;
   else if(state===2)log.textContent=d[14]?`Đã ghi ${total} mẫu. Motor vẫn do bạn điều khiển; nhả Tiến/Space để dừng và truyền dữ liệu.`:`Đang nhận dữ liệu tốc độ lượt #${id}: ${this.speedTraceRows.size}/${total} mẫu. Chờ nhận đủ; không bấm Clear hoặc chạy lượt khác.`;
   else if(state===3)log.textContent=this.speedTraceRows.size===total&&total>0?`Đã nhận đủ ${total} mẫu tốc độ 20 ms. Xuất JSONL để phân tích PID.`:`Xe đã gửi ${total} mẫu tốc độ, trang đang có ${this.speedTraceRows.size}. Cần đủ mẫu trước khi phân tích.`;
  }
  const st=frame.speed_trace;
  if(st&&Number.isInteger(st.id)&&st.id>0&&Number.isInteger(st.total)&&st.total>=0&&st.total<=200&&Number.isInteger(st.offset)&&st.offset>=0&&Array.isArray(st.rows)&&st.offset+st.rows.length<=st.total&&st.rows.every(r=>Array.isArray(r)&&r.length===11&&r.every(Number.isFinite))){
   if(st.id!==this.speedTraceId){this.speedTraceId=st.id;this.speedTraceRows.clear();this.speedTraceData.clear();this.capturePending=false;}
   this.speedTraceMeta=st;
   st.rows.forEach((_,i)=>this.speedTraceRows.add(st.offset+i));
   st.rows.forEach((r,i)=>this.speedTraceData.set(st.offset+i,r));
   log.textContent=st.total===0?'Lượt chạy chưa có mẫu điều khiển 20 ms để phân tích.':this.speedTraceRows.size===st.total?`Đã nhận đủ ${st.total} mẫu tốc độ 20 ms · lượt #${st.id}. Bấm Xuất CSV tốc độ.`:`Đang nhận dữ liệu tốc độ lượt #${st.id}: ${this.speedTraceRows.size}/${st.total} mẫu. Chờ nhận đủ; không bấm Clear.`;
   if(st.changed)log.textContent+=' PID/tốc độ mục tiêu đã thay đổi trong lượt này.';
   if(st.dropped)log.textContent+=' Bộ đệm đã đạt giới hạn của firmware.';
  }
  this.renderSpeedSummary();
  this.section.querySelector('#pid-export-speed').disabled=!!this.capturePending||!this.speedTraceMeta||this.speedTraceMeta.total<1||this.speedTraceData.size!==this.speedTraceMeta.total||!Array.isArray(this.speedTraceMeta.config)||!Array.isArray(this.speedTraceMeta.geom);
  if(Array.isArray(frame.trial)&&frame.trial.length===5&&frame.trial.every(Number.isFinite)){
   const t=frame.trial;
   const distance=[200,300,500].includes(frame.trial_target_mm)?frame.trial_target_mm/10:20;
   this.section.querySelector('#pid-trial').textContent=[`Sẵn sàng thử ${distance} cm`,`Đang thử ${distance} cm`,`Đã kết thúc bài ${distance} cm`,'Đã hủy bài thử','Đã dừng lỗi'][t[0]]+` · trái ${(t[1]/100).toFixed(1)} / phải ${(t[2]/100).toFixed(1)} cm · ${(t[3]/1000).toFixed(2)} giây · lý do ${t[4]}. Đo trên sàn sau khi xe đứng hẳn rồi xuất JSONL.`;
   if(Array.isArray(frame.brake)&&frame.brake.length===5&&frame.brake.every(Number.isFinite)&&frame.brake[0]>0){
    const b=frame.brake;
    this.section.querySelector('#pid-trial').textContent=(b[4]?`Đang phanh bài ${distance} cm`:`Đã kết thúc bài ${distance} cm`)+` · trái ${(t[1]/100).toFixed(1)} / phải ${(t[2]/100).toFixed(1)} cm · phanh từ ${(b[0]/100).toFixed(1)} cm · quay thêm ${(b[2]/100).toFixed(1)} cm sau lệnh phanh. Đo trên sàn khi xe đứng hẳn.`;
   }
  }
  if(this.request&&this.request.expected.every((v,i)=>i>=1&&i<=6?Math.round(d[i]/this.gainScale*1e6)===Math.round(v/this.request.scale*1e6):d[i]===v)){this.request=null;this.section.querySelector('#pid-status').textContent='Xe đã áp dụng #'+d[0];}
  this.history.push(this.navDrive?[Math.abs(this.navDrive[4]/10),Math.abs(this.navDrive[5]/10),Math.abs(this.navDrive[2]/10),Math.abs(this.navDrive[3]/10)]:[d[8]/10,d[9]/10,d[14]?d[7]:0,d[14]?d[7]:0]);if(this.history.length>100)this.history.shift();
  // A restored form is not an MCU acknowledgement.
  const stopped=this.controlMode===0&&!d[14]&&d[10]===0&&d[11]===0&&
   (!this.pwmU6||this.pwmU6.every(x=>x===0))&&
   (!this.pwmHardware||this.pwmHardware.slice(1).every(x=>x===0))&&
   (!Array.isArray(frame.ident)||frame.ident[1]!==1);
  if(this.connected()&&stopped&&this.haveUserSettings&&this.section.querySelector('#pid-live').checked&&!this.request&&!this.autoSyncAttempted){
   this.autoSyncAttempted=true;
   try{
    const wanted=this.readValues(),actual=[...d.slice(1,7).map(x=>x/scale),d[7]];
    if(wanted.some((v,i)=>Math.round(v*1e6)!==Math.round(actual[i]*1e6)))this.apply();
   }catch{} // Invalid edits are never transmitted automatically.
  }
  this.refresh();
 }
 renderSpeedSummary(){
  const result=summarizeManualSpeed(this.speedTraceMeta,this.speedTraceData);
  if(!result||this.capturePending){if(this.speedTraceId&&!this.capturePending)this.section.querySelector('#pid-speed-summary').textContent='Chờ nhận đủ mẫu của lượt #'+this.speedTraceId+'.';return;}
  const wheel=(w,i)=>`${i?'Phải':'Trái'}: trung bình ${w.mean.toFixed(1)} / mục tiêu ${w.target.toFixed(1)} mm/s; dao động tốc độ lọc σ ${w.stddev.toFixed(1)} mm/s; PWM timer ${w.pwm.toFixed(2)}%`;
  this.section.querySelector('#pid-speed-summary').textContent=`Lượt #${this.speedTraceId} · ${result.count} mẫu / ${result.duration.toFixed(2)} giây chạy. Nửa cuối ${result.window.toFixed(2)} giây: `+result.wheels.map(wheel).join(' · ')+'. '+(result.changed?'PID/mục tiêu đã đổi trong lượt: không dùng để so sánh hệ số cố định.':'Đây là tốc độ theo encoder; nửa cuối vẫn có thể đang tăng tốc. Đo bằng thước ở bước 2.');
 }
 renderDistance(fresh){
  const q=s=>this.section.querySelector(s),d=this.manualDistance;
  if(!d||!d[0]){
   q('#pid-distance-left').textContent='Trái: — cm';q('#pid-distance-right').textContent='Phải: — cm';q('#pid-distance-mean').textContent='Trung bình: — cm';
   q('#pid-distance-note').textContent=d?'Giữ Tiến/Lùi để bắt đầu đo; mỗi lượt chạy mới tự đặt mốc 0.':'Chờ dữ liệu quãng đường từ FW20. Dòng lệch hai bánh không phải tổng quãng đường.';
   return;
  }
  q('#pid-distance-left').textContent=`Trái: ${(d[3]/100).toFixed(2)} cm (${(d[3]/10).toFixed(1)} mm)`;
  q('#pid-distance-right').textContent=`Phải: ${(d[4]/100).toFixed(2)} cm (${(d[4]/10).toFixed(1)} mm)`;
  q('#pid-distance-mean').textContent=`Trung bình${d[7]?' (tham khảo)':''}: ${(d[5]/100).toFixed(2)} cm`;
  const states=['Chờ','Đang đo','Đang ghi phần bánh còn trôi','Đã chốt sau dừng','Số đo lỗi'];
  q('#pid-distance-note').textContent=`Lượt #${d[0]} · ${d[2]===66?'Lùi':'Tiến'} · ${states[d[1]]||'Chưa rõ trạng thái'} · ${(d[6]/1000).toFixed(2)} giây. `+
   (d[7]?'Encoder sai/thiếu count hoặc hai bánh lệch: chưa dùng trung bình để hiệu chuẩn. ':'Số đo từ encoder; đối chiếu bằng thước khi xe đứng hẳn. ')+
   (!fresh?'Đang giữ số liệu cuối, chưa có phản hồi mới.':'');
 }
 refresh(){
  const s=this.section,q=x=>s.querySelector(x),fresh=this.connected()&&Date.now()-this.at<2000;
  if(!this.connected()){this.autoSyncAttempted=false;this.request=null;this.data=null;this.at=0;this.history=[];q('#pid-status').textContent='Chưa kết nối Bluetooth; thông số chưa gửi.';}
  else if(this.request&&Date.now()-this.request.sent>1200){
   if(this.request.tries<3){this.request.tries++;this.request.sent=Date.now();this.send(this.request.packet);}
   else{this.request=null;q('#pid-status').textContent='Chưa được xe xác nhận. Kiểm tra firmware PID và kết nối.';}
  }
  this.renderDistance(fresh);
  if(!fresh){q('#pid-applied').textContent='Chưa có phản hồi PID mới từ xe.';q('#pid-left').textContent='Trái: —';q('#pid-right').textContent='Phải: —';q('#pid-skew').textContent='Lệch: —';q('#pid-timer').textContent='Chưa có phản hồi PWM timer mới.';q('#pid-pwm-test').textContent='';q('#pid-chart').innerHTML='';return;}
  const d=this.data;
  q('#pid-applied').textContent=`Xe #${d[0]} · trái ${d.slice(1,4).map(x=>(x/this.gainScale).toFixed(6)).join(' / ')} · phải ${d.slice(4,7).map(x=>(x/this.gainScale).toFixed(6)).join(' / ')} · mục tiêu ${d[7]} mm/s · ${this.navDrive?['A* chờ','A* hiệu chuẩn','A* đang bám đường','A* đã đến đích','A* dừng lỗi','A* chờ đứng yên','A* đang quét VL','A* tìm lại đường'][this.navDrive[0]]:d[14]?(this.manualPWM?'PWM trực tiếp đang chạy':'PID đang chạy'):'Đã dừng'}`;
  const faults=['','Vòng điều khiển trễ','Encoder sai chiều/lệch quá lớn','Bánh không tiến triển','Vượt tốc độ cho phép; kiểm tra PWM thực tế','','Không khởi tạo được driver motor'];
  if(d[13])q('#pid-status').textContent='Đã dừng: '+(faults[d[13]]||'lỗi PID')+(d[13]===6?'. Kiểm tra kết quả khởi tạo firmware rồi reset xe.':'. Thả nút/dừng trước khi chạy lại.');
  else if(q('#pid-status').textContent?.startsWith('Đã dừng:'))q('#pid-status').textContent='Xe đã xóa lỗi dừng. Có thể bắt đầu lượt thử mới.';
  const duty=i=>this.pwmU6?(Math.abs(this.pwmU6[i])/1e6).toFixed(6):(Math.abs(this.pwm10?this.pwm10[i]/10:d[10+i])).toFixed(1);
  q('#pid-left').textContent=`Trái: ${(d[8]/10).toFixed(1)} mm/s · PWM ${duty(0)}%`;
  q('#pid-right').textContent=`Phải: ${(d[9]/10).toFixed(1)} mm/s · PWM ${duty(1)}%`;
  const hw=this.pwmHardware;
  q('#pid-timer').textContent=hw?`PWM trung bình timer: trái ${(hw[3]/1e6).toFixed(6)}% / phải ${(hw[4]/1e6).toFixed(6)}% · chu kỳ trái ${hw[0]} tick${this.pwmRight?` / phải ${this.pwmRight[1]} tick`:''} · ${hw[5]?'đang phân bố duty lẻ':'PWM cố định/đã dừng'}`:'Firmware chưa có phản hồi PWM timer.';
  q('#pid-skew').textContent=`Lệch quãng đường: ${(d[12]/10).toFixed(1)} mm`;
  if(this.navDrive){
   const n=this.navDrive;
   q('#pid-left').textContent=`Trái: ${(n[4]/10).toFixed(1)} mm/s · mục tiêu ${(n[2]/10).toFixed(1)} · PWM ${(Math.abs(n[6])/1e6).toFixed(3)}%`;
   q('#pid-right').textContent=`Phải: ${(n[5]/10).toFixed(1)} mm/s · mục tiêu ${(n[3]/10).toFixed(1)} · PWM ${(Math.abs(n[7])/1e6).toFixed(3)}%`;
   q('#pid-skew').textContent=`A* · tốc độ hành trình ${n[1]} mm/s · PWM tối đa 50%`;
   q('#pid-timer').textContent+=' · A* dùng PID của bảng này; nét đứt xanh/cam là mục tiêu riêng từng bánh. Đồ thị dùng độ lớn tốc độ.';
  }
  if(this.speedGuard?.[1])q('#pid-timer').textContent+=this.motionRevision>=29?` · Cảnh báo tốc độ ${this.speedGuard[1]} lần; PID điều chỉnh PWM liên tục`:` · Giảm PWM bảo vệ ${this.speedGuard[1]} lần${this.speedGuard[0]===1?' · đang chờ tốc độ giảm':''}`;
  if(this.motionRevision)q('#pid-timer').textContent+=` · FW chuyển động ${this.motionRevision}`;
  if(hw&&this.pwmTiming?.[0]>0){
   const hz=this.pwmTiming[0],periodUs=hw[0]*1e6/hz;
   const right=this.pwmRight,hr=right?.[0]>0?right[0]:hz,pr=right?.[1]>0?right[1]:hw[0],rightUs=pr*1e6/hr;
   q('#pid-timer').textContent+=` · TIM1 ${(hz/hw[0]/1000).toFixed(2)} kHz, chu kỳ ${periodUs.toFixed(3)} µs${right?` · TIM2 ${(hr/pr/1000).toFixed(2)} kHz, chu kỳ ${rightUs.toFixed(3)} µs`:''} · CCR trái/phải ${hw[1]}/${hw[2]} tick = ${(hw[1]*1e6/hz).toFixed(3)}/${(hw[2]*1e6/hr).toFixed(3)} µs · thời gian HIGH trung bình trái/phải ${(periodUs*hw[3]/1e8).toFixed(6)}/${(rightUs*hw[4]/1e8).toFixed(6)} µs · CCER TIM1=0x${this.pwmTiming[1].toString(16)}${right?` / TIM2=0x${right[3].toString(16)}`:''}. Đây là giá trị timer, chưa phải phép đo điện tại ${right?'PA8/PB10':'PA8/PB1'}.`;
  }
  q('#pid-pwm-test').textContent='';
  if([14,15,16].includes(this.motionRevision))q('#pid-pwm-test').textContent='Đã khôi phục chạy liên tục: thu đủ mẫu không tự dừng motor; nhả Tiến hoặc bấm STOP/Space để dừng.';
  if(this.pwmTest){
   const p=this.pwmTest,levels=x=>`${x&1?'H':'L'}/${x&2?'H':'L'}`;
   q('#pid-pwm-test').textContent=`PWM tự kiểm tra: ${p[0]?'ĐẠT':'LỖI'} · PA8/PB1 tại 0%=${levels(p[3])}, tại 100%=${levels(p[2])} · sửa cực tính=${p[4]}`;
   if(p.length===7){
    q('#pid-pwm-test').textContent+=` · GPIO xuất LOW=${levels(p[5])}, HIGH=${levels(p[6])}`;
    if(!p[0])q('#pid-pwm-test').textContent+=p[5]===0&&p[6]===3?' · GPIO đọc đúng; kiểm tra đường TIM1/AF.':' · GPIO đọc lại chưa khớp mức xuất; chưa thể kết luận do PID.';
   }
  }
  const max=Math.max(40,...this.history.flat()),path=i=>this.history.map((v,n)=>`${(n*560/99+30).toFixed(1)},${(115-Math.max(0,v[i]??v[2])*95/max).toFixed(1)}`).join(' ');
  q('#pid-chart').innerHTML=`<text x="2" y="14" fill="currentColor" font-size="10">${Math.ceil(max)} mm/s</text><path d="M30 20V115H595" stroke="#64748b" fill="none"/>`+[0,1,2,3].map((i)=>`<polyline points="${path(i)}" fill="none" stroke="${['#22c9b4','#f5aa55','#22c9b4','#f5aa55'][i]}" stroke-width="2" ${i>=2?'stroke-dasharray="5 4"':''}/>`).join('');
 }
}
