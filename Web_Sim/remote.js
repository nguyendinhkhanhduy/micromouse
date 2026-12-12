export class RemotePad {
 constructor({connected,send,notify,compact=false}){
  this.connected=connected;this.send=send;this.notify=notify;this.motion='S';this.armed=false;this.busy=false;this.pending=null;this.auto=false;this.navigation=false;this.checkTrial=null;this.motionCheck=null;this.nav=null;this.navCal=null;this.encoderDiag=null;this.ranges=null;this.imuDiag=null;this.imuCheck=null;this.calDiag=null;this.latestImu=null;this.turnDiag=null;this.gyroScale=131;this.gyroRange=250;this.gyroClip=240;this.angleDiag=null;this.angleZero=null;this.angleFrameAt=0;this.angleMs=null;this.confirmed=null;this.ackAt=0;this.armAt=0;this.motor=null;this.motorAt=0;
  this.manualPWM=false;this.directSupported=false;
  this.obstacleNavigation=false;this.obstacleSupported=false;this.navAvoid=null;this.fullRouteSupported=false;this.navStalled=false;this.pidTurnSupported=false;
  const sheet=document.createElement('link');sheet.rel='stylesheet';sheet.href='./remote.css';document.head.append(sheet);
  const section=document.createElement('section');section.className='panel remote-panel';
  section.innerHTML=compact?`<div class="panel-head"><div><span class="eyebrow">ĐIỀU KHIỂN</span><h2>Điều khiển xe</h2></div><label class="remote-arm"><input id="remote-arm" type="checkbox"> Bật điều khiển</label></div><div class="mode-picker"><label>Chế độ<select id="remote-mode"><option value="manual">Điều khiển tay · PID</option><option value="nav">A* · bo cua toàn tuyến</option><option value="nav-avoid">A* · né vật cản theo vùng</option><option value="manual-pwm">Điều khiển tay · PWM</option></select></label><p id="mode-confirm" aria-live="polite">Chưa có xác nhận từ xe</p></div><div class="remote-content"><div class="dpad"><button data-motion="F" aria-label="Giữ để tiến">↑<small>Tiến</small></button><button data-motion="L" aria-label="Giữ để quay trái">←<small>Trái</small></button><button data-motion="S" class="stop" aria-label="Dừng xe">■<small>Dừng</small></button><button data-motion="R" aria-label="Giữ để quay phải">→<small>Phải</small></button><button data-motion="B" aria-label="Giữ để lùi">↓<small>Lùi</small></button></div><div class="remote-info"><b id="remote-action">Chưa bật điều khiển</b><p>Giữ W/A/S/D hoặc mũi tên.<br>Thả để dừng · Space dừng ngay.</p><label>PWM<select id="remote-speed"><option value="1">10%</option><option value="2">20%</option><option value="3">30%</option><option value="4">40%</option><option value="5">50%</option></select></label><p id="remote-pwm"></p></div></div>`:`<div class="panel-head"><div><span class="eyebrow">BLUETOOTH / MANUAL CONTROL</span><h2>Điều khiển xe</h2></div><label class="remote-arm"><input id="remote-arm" type="checkbox"> Bật điều khiển</label></div><div class="mode-picker"><label>Chế độ <select id="remote-mode"><option value="manual">Điều khiển tay · PID tốc độ</option><option value="manual-pwm">Điều khiển tay · PWM trực tiếp</option><option value="auto">Tự hành · né vật cản</option><option value="nav">A* · bo cua toàn tuyến</option><option value="nav-avoid">A* · né vật cản theo vùng</option></select></label><p id="imu-check"></p><div id="imu-angle-panel" hidden><strong id="imu-angle-value"></strong> <button type="button" id="imu-angle-zero">Đặt góc 0°</button><p id="imu-angle-help"></p></div><p id="motion-check-result"></p><p id="mode-confirm">Chưa có xác nhận từ xe</p><p>Đã dùng J4–J7; J5 bù +10 mm theo yêu cầu. Tự né dùng J5/J6. Điều khiển tay PID tiến/lùi và quay 30°, PWM tối đa 20%. A*: đặt tâm xe tại X=31,25 cm, Y=-6 cm dưới trục X, đầu xe hướng lên bản đồ. Giữ yên khi khởi động; A* bo cua khi đang tiến, chỉ căn hướng lúc xuất phát; chạy đến tâm đích X=130 cm, Y=-6 cm dưới trục X 6 cm. Chế độ bo cua cũ không dùng VL. Chế độ A* né vật cản dùng J4–J7, dùng tốc độ A* đã gửi, vừa chạy vừa quét; tìm lại đường tới cùng đích. Khoảng lắp 6 cm còn gần đúng nên bản đồ chừa vùng sai số lớn.</p></div><div class="remote-content"><div class="dpad"><button data-motion="F" aria-label="Giữ để tiến">↑<small>Tiến</small></button><button data-motion="L" aria-label="Giữ để quay trái">←<small>Trái</small></button><button data-motion="S" class="stop" aria-label="Dừng xe">■<small>Dừng</small></button><button data-motion="R" aria-label="Giữ để quay phải">→<small>Phải</small></button><button data-motion="B" aria-label="Giữ để lùi">↓<small>Lùi</small></button></div><div class="remote-info"><b id="remote-action">Chưa bật điều khiển</b><p>Giữ nút hoặc phím W A S D / mũi tên để chạy. Thả tay để dừng; Space dừng ngay.</p><label>Tốc độ PWM <select id="remote-speed"><option value="1" selected>10%</option><option value="2">20%</option></select></label><p id="remote-pwm" aria-live="polite">Chưa có PWM phản hồi từ xe.</p><p>PWM là mức điều khiển điện, không phải phần trăm vận tốc đo được.</p><p>Cần firmware HW_TEST_REMOTE. Điều khiển tay: giữ nút để chạy. Tự né dùng PWM 25%. A* dùng encoder + IMU và PID trên bảng bên dưới, PWM tối đa 100%; chế độ A* né vật cản quét VL trong vùng đánh dấu và tìm lại đường. Mất liên lạc 500 ms sẽ dừng.</p></div></div>`;
  document.querySelector('.statusbar').after(section);this.section=section;
  const feedback=document.createElement('p');feedback.id='remote-feedback';feedback.setAttribute?.('role','status');
  section.querySelector('.remote-info').append?.(feedback);
  if(!compact)section.querySelector('.remote-info').insertAdjacentHTML?.('beforeend','<p id="remote-distance" aria-live="polite">Quãng đường lượt chạy: chờ firmware gửi số đo.</p><p>Số đo từ encoder, không phải cảm biến đo khoảng cách thực. Encoder chập chờn sẽ làm kết quả sai.</p>');
  const arm=section.querySelector('#remote-arm');arm.onchange=()=>{if(arm.checked&&!connected()){arm.checked=false;notify('Kết nối cổng HC-05 / HC-06 trước khi bật điều khiển.');return;}if(arm.checked&&this.imuCheck?.[0]){arm.checked=false;notify('Firmware đang kiểm tra IMU, motor tắt. Chọn HW_TEST_REMOTE và nạp lại khi kiểm tra xong.');return;}if(arm.checked&&this.navigation&&this.navTracePending){arm.checked=false;notify('Chờ truyền đủ dữ liệu A* lượt trước rồi bật lại.');return;}if(arm.checked&&this.navigation&&!this.fullRouteSupported){arm.checked=false;notify('Chạy A* bo cua cần firmware FW45. Build/nạp lại rồi chờ phản hồi mới.');return;}if(arm.checked&&this.obstacleNavigation&&!this.obstacleSupported){arm.checked=false;notify('Né vật cản theo tuyến cần firmware FW53.');return;}const requested=arm.checked;this.stop();this.armed=requested;arm.checked=requested;if(this.armed){this.armAt=Date.now();this.confirmed=null;this.stopFirst=true;/* S releases a button stop or a finished button route */if(this.auto)this.queue(this.autoCommand());else this.queue(section.querySelector('#remote-speed').value);}this.show();};
  section.querySelector('#remote-mode').onchange=e=>{
   /* stop() calls show(), which writes the select's value. */
   const selectedMode=e.target.value;
   this.stop();this.manualPWM=selectedMode==='manual-pwm';this.auto=!['manual','manual-pwm'].includes(selectedMode);this.navigation=['nav','nav-avoid'].includes(selectedMode);this.obstacleNavigation=selectedMode==='nav-avoid';this.checkTrial=/^check-[012]$/.test(selectedMode)?Number(selectedMode.slice(-1)):null;this.confirmed=null;
   /* Switching only selects a mode. Arm again explicitly to start. */
   this.armed=false;arm.checked=false;this.show();
  };
  const angleZeroButton=section.querySelector('#imu-angle-zero');
  if(angleZeroButton)angleZeroButton.onclick=()=>{
   const ic=this.imuCheck;
   if(!ic?.[0]||ic[1]!==2||!this.angleDiag?.[0]||Date.now()-this.angleFrameAt>2500||Math.abs(ic[10])>20){notify('Giữ xe yên, chờ mẫu góc mới hợp lệ rồi đặt 0°.');return;}
   this.angleZero=ic[13]/10;this.show();
  };
  section.querySelector('#remote-speed').onchange=e=>{if(this.armed&&!this.auto)this.queue(this.motion==='S'?e.target.value:this.motion);this.show();};
  for(const button of section.querySelectorAll('[data-motion]')){
   button.addEventListener('pointerdown',e=>{e.preventDefault();const command=button.dataset.motion;if(command==='S'){this.stop();return;}if(!this.armed||!connected()){notify('Kết nối HC-06 và bật điều khiển trước.');return;}button.setPointerCapture(e.pointerId);this.start(command);});
   for(const type of ['pointerup','pointercancel','lostpointercapture'])button.addEventListener(type,()=>this.stop());
   button.addEventListener('contextmenu',e=>e.preventDefault());
  }
  const keys={ArrowUp:'F',w:'F',ArrowDown:'B',s:'B',ArrowLeft:'L',a:'L',ArrowRight:'R',d:'R'};
  window.addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();this.stop();return;}if(/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;const c=keys[e.key]||keys[e.key.toLowerCase()];if(!c||!this.armed||!connected())return;e.preventDefault();if(!e.repeat)this.start(c);});
  window.addEventListener('keyup',e=>{const c=keys[e.key]||keys[e.key.toLowerCase()];if(c&&c===this.motion){e.preventDefault();this.stop();}});
  window.addEventListener('blur',()=>this.stop());document.addEventListener('visibilitychange',()=>{if(document.hidden)this.stop();});
  this.timer=setInterval(()=>{if(!connected()){this.stop();this.armed=false;arm.checked=false;this.show();}else if(this.armed&&this.auto){
    /* User choice: a silent car only warns, it is not stopped. */
    const silent=Date.now()-Math.max(this.armAt,this.ackAt)>3000;
    if(silent&&!this.silentNoticed)this.notify('Chưa nhận được phản hồi từ xe hơn 3 giây; xe KHÔNG bị dừng. Bấm Dừng/Space hoặc nút trên xe nếu cần.');
    this.silentNoticed=silent;
    if(silent)this.queue(this.autoCommand());
    else if(Date.now()-this.armAt>2500&&this.confirmed&&this.confirmed[0]!== (this.checkTrial!==null?3:this.navigation?2:1)){
     this.stop();this.notify('Xe vẫn báo chế độ khác, chưa xác nhận '+(this.checkTrial!==null?'kiểm tra chuyển động':this.navigation?'A*':'tự né')+'. Nếu vừa bấm nút trên xe thì xe đã dừng theo nút; nếu không, hãy Build và nạp firmware HW_TEST_REMOTE mới rồi thử lại.');
    }
    else this.queue(this.autoCommand());
   }else if(this.armed&&['Q','G'].includes(this.motion)){
    if(Date.now()-this.identStarted>(this.motion==='G'?24000:8000)||Date.now()-(this.identAt||this.identStarted)>3000){this.stop();this.notify('Đã dừng bài đo motor vì thiếu phản hồi hoặc quá thời gian.');}else this.queue(this.motion);
   }else if(this.armed&&/^[TUV]$/.test(this.motion)){
    if(Date.now()-this.trialStarted>(this.trialTimeoutMs||31000)||Date.now()-(this.trialAt||this.trialStarted)>3000||(!this.trialSeen&&Date.now()-this.trialStarted>3000)){this.stop();this.notify('Đã dừng bài thử quãng đường: quá thời gian hoặc thiếu phản hồi từ xe.');}
    else this.queue(this.motion);
   }else if(this.armed&&this.motion!=='S')this.queue(this.motion);},120);
 }
 startIdentification(command='Q'){
  if(!this.connected()||!this.armed||this.auto||this.motion!=='S'){this.notify('Chọn điều khiển tay, bật điều khiển và dừng xe trước khi thu MATLAB.');return;}
  if(!this.identAt||Date.now()-this.identAt>3000){this.notify('Chưa nhận được firmware thu MATLAB. Nạp firmware mới rồi chờ phản hồi.');return;}
  if(this.identState===2){this.notify('Chờ xe truyền xong dữ liệu lượt trước.');return;}
  if(!['Q','G'].includes(command))return;
  if(command==='G'&&!this.speedRangeSupported){this.notify('Đo toàn dải cần firmware 17. Nạp lại rồi chờ phản hồi mới.');return;}
  this.identStarted=Date.now();this.identSeen=false;this.motion=command;this.queue(command);this.show();
 }
 prepareSpeedCapture(samples=50){if(this.navTracePending){this.notify('Chờ truyền xong dữ liệu A* trước khi thu tay.');return false;}
  if(this.manualPWM){this.notify('Chọn Điều khiển tay · PID tốc độ trước khi thu dữ liệu chỉnh PID.');return false;}
  if(this.pidFault===6){this.notify('Chưa khởi tạo được driver motor. Reset xe và kiểm tra firmware.');return false;}
  if(![25,50,100,200].includes(samples))return false;
  if(!this.connected()||!this.armed||this.auto||!['S','F','B'].includes(this.motion)){
   this.notify('Chọn điều khiển tay và bật điều khiển. Có thể thu khi đang tiến/lùi hoặc trước khi giữ Tiến.');return false;
  }
  if(!this.manualCaptureSupported){this.notify('Nạp firmware chuyển động 10 rồi chờ phản hồi mới để chọn số mẫu thu ngắn.');return false;}
  this.queueTuning(({25:'W',50:'X',100:'Y',200:'Z'})[samples]);return true;
 }
 acceptIdentification(frame){
  const d=frame.ident,s=frame.sysid;
  if(Array.isArray(d)&&d.length===4&&d.every(Number.isFinite)){
   this.identAt=Date.now();this.identState=d[1];
   if(['Q','G'].includes(this.motion)){if(d[1]===1)this.identSeen=true;if(this.identSeen&&d[1]>=2)this.stop();}
  }
  if(s){this.identAt=Date.now();this.identState=s.state;if(['Q','G'].includes(this.motion))this.stop();}
 }
 startDistanceTrial(distance=20){
  if(this.manualPWM){this.notify('Chọn Điều khiển tay · PID tốc độ để thử 20/30/50 cm. PWM trực tiếp chỉ thử tiến/lùi theo nút giữ.');return;}
  if(![20,30,50].includes(distance))return;
  if(distance!==20&&!this.multiDistance){this.notify('Bài 30/50 cm cần firmware chuyển động 7. Nạp lại rồi chờ phản hồi mới.');return;}
  if(this.trialBraking){this.notify('Đợi xe phanh xong lượt trước rồi thử lại.');return;}
  if(!this.connected()||!this.armed||this.auto||this.motion!=='S'){this.notify('Kết nối, chọn điều khiển tay, bật điều khiển và dừng xe trước khi thử quãng đường.');return;}
  if(!this.trialAt){this.notify('Chưa nhận được trạng thái bài thử quãng đường. Kiểm tra kết nối Bluetooth và chờ phản hồi từ xe.');return;}
  if(Date.now()-this.trialAt>3000){this.notify('Phản hồi từ xe đã cũ quá 3 giây. Kiểm tra Bluetooth, bấm Dừng và chờ dữ liệu mới rồi thử lại.');return;}
  if(this.pidFault){this.notify(this.pidFault===6?'Chưa khởi tạo được driver motor. Reset xe và kiểm tra firmware.':'Xe đang khóa lỗi PID. Bấm Dừng/Space, chờ xe xác nhận xóa lỗi rồi thử lại.');return;}
  this.trialDistance=distance;this.trialTimeoutMs=11000+distance*1000;
  this.trialStarted=Date.now();this.trialSeen=false;this.motion=({20:'T',30:'U',50:'V'})[distance];this.queue(this.motion);this.show();
 }
 acceptTrial(frame){
  if(Array.isArray(frame.nav_trace_status))this.navTracePending=frame.nav_trace_status[1]===2;
  if(Number.isInteger(frame.motion_rev)){
   this.fullRouteSupported=frame.motion_rev>=45;this.obstacleSupported=frame.motion_rev>=53;
   this.directSupported=frame.motion_rev>=25;
   this.pidTurnSupported=frame.motion_rev>=30;
  }
  this.acceptDistance(frame);
  if(Array.isArray(frame.nav_avoid)&&frame.nav_avoid.length===4&&frame.nav_avoid.every(Number.isInteger)&&[0,1].includes(frame.nav_avoid[0])&&frame.nav_avoid[1]>=0&&frame.nav_avoid[1]<=8&&frame.nav_avoid.slice(2).every(x=>x>=0&&x<=65535))this.navAvoid=frame.nav_avoid;
  const t=frame.trial;if(!Array.isArray(t)||t.length!==5||!t.every(Number.isFinite))return;
  this.trialBraking=Array.isArray(frame.brake)&&frame.brake[4]===1;
  this.multiDistance=[200,300,500].includes(frame.trial_target_mm);
  this.manualCaptureSupported=frame.motion_rev>=10;
  this.speedRangeSupported=frame.motion_rev>=17;
  if(Array.isArray(frame.pid)&&frame.pid.length===15&&frame.pid.every(Number.isFinite)){
   this.pidFault=frame.pid[13];
   const reasons={1:'vòng điều khiển bị trễ',2:'encoder nhảy số, sai chiều hoặc hai bánh lệch quá 20 mm',3:'một bánh không ghi nhận tiến triển',4:'vượt tốc độ',6:'khởi tạo driver thất bại'};
   const status=this.section.querySelector('#remote-feedback');
   if(status)status.textContent=this.pidFault?`Xe xác nhận đã dừng: ${reasons[this.pidFault]||'lỗi '+this.pidFault}. Thả nút rồi bấm Dừng; giữ Tiến không tự xóa lỗi.`:frame.pid[14]?(frame.manual_pwm===1?'Xe xác nhận: PWM trực tiếp đang chạy.':'Xe xác nhận: PID đang chạy.'):'Xe xác nhận: PID đang dừng.';
   if(status&&frame.ctrl_mode===2&&Array.isArray(frame.nav_drive)&&frame.nav_drive.length===14){
    status.textContent=this.atPartialEnd&&frame.nav_drive[0]===4?'Xe đã dừng ở cuối đoạn tránh.': 'Xe xác nhận: '+(['A* chờ','A* đang hiệu chuẩn IMU','A* đang bám đường bằng PID','A* đã đến đích','A* đã dừng lỗi; xem chi tiết phía trên','A* chờ xe đứng yên để quét','A* đang quét VL','A* đang tìm lại đường'][frame.nav_drive[0]]||'A*');
   }
   const turn=frame.manual_turn;
   if(!this.auto&&frame.ctrl_mode!==2&&Array.isArray(turn)&&turn.length===6&&turn.every(Number.isFinite)){
    const results=['Đang quay','Đã đạt góc theo gyro','Đã đạt góc theo encoder','Đã dừng: hết thời gian quay','Đã dừng: phản hồi trễ','Đã dừng: lỗi IMU/encoder','Đã hủy quay'];
    if(status)status.textContent=`Quay ${turn[0]===76?'trái':'phải'} 30° · ${results[turn[5]]||'Đã dừng'} · gyro ${(turn[2]/10).toFixed(1)}° / encoder ${(turn[3]/10).toFixed(1)}° · mục tiêu bánh ${(turn[4]/10).toFixed(1)} mm/s.`;
    if(!turn[1]&&turn[5]&&/^[LR]$/.test(this.motion)){
     this.motion='S';if(/^[LR]$/.test(this.pending||''))this.pending=null;
     this.show(); // Release/STOP rearms the MCU latch; a held button never repeats.
    }
   }
   if(this.pidFault&&!this.auto&&/^[FBLR]$/.test(this.motion)){
    /* Stop refreshing a motion the MCU has rejected. */
    this.motion='S';if(/^[FBLR]$/.test(this.pending||''))this.pending=null;
    this.show();
   }
  }
  this.trialAt=Date.now();
  if(!/^[TUV]$/.test(this.motion))return;
  if(t[0]===1)this.trialSeen=true;
  if(t[0]===4&&this.pidFault){
   this.stop();this.notify(this.pidFault===4?'Xe đã dừng do vượt tốc. Xuất JSONL để kiểm tra PWM; bấm Dừng để xóa khóa lỗi.':'Xe đã dừng lỗi PID; xem lý do trong bảng PID.');return;
  }
  if(this.trialSeen&&t[0]>=2){this.stop();this.notify(t[0]===2?`Xe đã kết thúc bài ${this.trialDistance||20} cm. Đợi xe đứng hẳn rồi đo trên sàn.`:'Bài thử quãng đường đã dừng; xem kết quả trên bảng PID.');}
 }
 acceptDistance(frame){
  const d=frame.manual_distance;
  if(!Array.isArray(d)||d.length!==8||!d.every(Number.isFinite))return;
  const el=this.section.querySelector('#remote-distance');if(!el)return;
  if(!d[0]){el.textContent='Quãng đường lượt chạy: giữ Tiến/Lùi để bắt đầu; mỗi lượt mới tự đặt mốc 0.';return;}
  const state=['Chờ','Đang đo','Đang ghi phần trôi sau khi nhả nút','Đã chốt','Số đo lỗi'][d[1]]||'Trạng thái chưa rõ';
  el.textContent=`Lượt #${d[0]} · ${d[2]===66?'Lùi':'Tiến'} · ${state} · trái ${(d[3]/100).toFixed(2)} cm / phải ${(d[4]/100).toFixed(2)} cm · trung bình ${(d[5]/100).toFixed(2)} cm · ${(d[6]/1000).toFixed(2)} giây.`;
  if(d[7])el.textContent+=' Cảnh báo encoder/độ lệch: trung bình chưa tin cậy, chưa dùng hiệu chuẩn quãng đường.';
 }
 autoCommand(){return this.checkTrial!==null?['I','J','K'][this.checkTrial]:this.navigation?(this.obstacleNavigation?'O':'P'):'N';}
 accept(frame){
  this.atPartialEnd=frame.atPartialEnd===true;
  if(Number.isInteger(frame.nav_warning))this.navWarning=frame.nav_warning;
  if(frame.nav_live===1)this.rangeWarning=Number.isInteger(frame.vl_warn)?frame.vl_warn:0;
  if(Array.isArray(frame.nav_trace_status))this.navTracePending=frame.nav_trace_status[1]===2;
  if(frame.nav_trace)this.navTracePending=frame.nav_trace.state===2;
  this.acceptDistance(frame);
  if(Array.isArray(frame.nav_avoid)&&frame.nav_avoid.length===4&&frame.nav_avoid.every(Number.isInteger)&&[0,1].includes(frame.nav_avoid[0])&&frame.nav_avoid[1]>=0&&frame.nav_avoid[1]<=8&&frame.nav_avoid.slice(2).every(x=>x>=0&&x<=65535))this.navAvoid=frame.nav_avoid;
  if(Array.isArray(frame.motion_check)&&frame.motion_check.length===11&&frame.motion_check.every(Number.isFinite))this.motionCheck=frame.motion_check;
  if(Array.isArray(frame.encoder_diag)&&frame.encoder_diag.length===8&&frame.encoder_diag.every(Number.isFinite))this.encoderDiag=frame.encoder_diag;
  if(Array.isArray(frame.nav_cal)&&frame.nav_cal.length===3&&frame.nav_cal.every(Number.isFinite))this.navCal=frame.nav_cal;
  if(Array.isArray(frame.gyro_cfg)&&frame.gyro_cfg.length===3&&frame.gyro_cfg.every(Number.isFinite)&&frame.gyro_cfg[1]>0){this.gyroRange=frame.gyro_cfg[0];this.gyroScale=frame.gyro_cfg[1]/1000;this.gyroClip=frame.gyro_cfg[2];}
  if(Array.isArray(frame.turn_diag)&&frame.turn_diag.length===4&&frame.turn_diag.every(Number.isFinite))this.turnDiag=frame.turn_diag;
  if(Array.isArray(frame.cal_diag)&&frame.cal_diag.length===3&&frame.cal_diag.every(Number.isFinite))this.calDiag=frame.cal_diag;
  if(Array.isArray(frame.imu)&&frame.imu.length===8&&frame.imu.every(Number.isFinite))this.latestImu=frame.imu;
  if(Array.isArray(frame.mpu_check)&&frame.mpu_check.length===14&&frame.mpu_check.every(Number.isFinite)){
   if(frame.mpu_check[1]!==2||(Number.isFinite(frame.ms)&&this.angleMs!==null&&frame.ms<this.angleMs))this.angleZero=null;
   if(Number.isFinite(frame.ms))this.angleMs=frame.ms;
   this.angleDiag=Array.isArray(frame.angle_diag)&&frame.angle_diag.length===2&&frame.angle_diag.every(Number.isFinite)?frame.angle_diag:null;
   this.angleFrameAt=Date.now();this.imuCheck=frame.mpu_check;if(this.imuCheck[0]&&this.armed)this.stop();
  }
  if(Array.isArray(frame.imu_diag)&&frame.imu_diag.length===5&&frame.imu_diag.every(Number.isFinite))this.imuDiag=frame.imu_diag;
  if(Array.isArray(frame.vl)&&frame.vl.length===4)this.ranges=frame.vl;
  if(Array.isArray(frame.nav)&&frame.nav.length===8&&frame.nav.every(Number.isFinite)){this.nav=frame.nav;if(frame.nav[0]!==4)this.navFault=null;if(frame.nav[0]!==2)this.navStalled=false;}
  if(frame.nav_stalled===0||frame.nav_stalled===1)this.navStalled=!!frame.nav_stalled;
  if(Array.isArray(frame.nav_track)&&frame.nav_track.length===3&&frame.nav_track.every(Number.isFinite))this.navTracking=frame.nav_track;
  if(Number.isInteger(frame.nav_follow))this.navFollow=frame.nav_follow;
  else if(this.nav?.[0]!==4)this.navFollow=0;
  if(Array.isArray(frame.nav_fault)&&frame.nav_fault.length===7&&frame.nav_fault.every(Number.isFinite))this.navFault=frame.nav_fault;
  if(Array.isArray(frame.motor)&&frame.motor.length===3&&frame.motor.every(Number.isFinite)){this.motor=frame.motor;this.motorAt=Date.now();this.show();}
  if(!Array.isArray(frame.ctrl)||frame.ctrl.length!==3)return;
  this.confirmed=frame.ctrl;this.ackAt=Date.now();
  this.show();
 }
 show(){
  const check=this.section.querySelector('#imu-check'),ic=this.imuCheck;
  if(check){
   let text='';
   if(ic?.[0]){
    const phases=['Khởi tạo MPU lỗi','Giữ xe yên: '+ic[3]+'/200 mẫu','Đang đo; xoay xe chậm bằng tay','Chưa lấy được chuỗi đứng yên trong 20 giây; xem số đo rồi reset','Đợi cảm biến ổn định 2 giây'];
    text='KIỂM TRA IMU — MOTOR TẮT · '+(phases[ic[1]]||'')+' · config '+(ic[2]?'OK':'FAIL');
    text+=ic[1]===2?' · bias Z '+(ic[7]/1000).toFixed(3)+' °/s · nhiễu '+(ic[8]/1000).toFixed(3)+' °/s · Z đã bù '+(ic[10]/10).toFixed(1)+' °/s':' · bias/nhiễu: chưa hiệu chuẩn xong';
    const d=this.calDiag,raw=this.latestImu;
    if(d){const reasons=['chưa loại mẫu','số đo không hữu hạn','gyro >5 °/s: chuyển động hoặc bias lớn','độ lớn gia tốc ngoài 0,9–1,1 g','nhiễu gyro cao','lỗi đọc I2C'];text+=' · |a| '+(d[2]/1000).toFixed(3)+' g · loại '+d[1]+' mẫu: '+(reasons[d[0]]||d[0]);}
    if(raw?.[0])text+=' · gyro XYZ '+raw.slice(4,7).map(x=>(x/this.gyroScale).toFixed(1)).join(' / ')+' °/s';
    text+=' · thang ±'+this.gyroRange+'°/s · lỗi đọc '+ic[4]+' · mẫu vượt '+this.gyroClip+'°/s '+ic[11];
    if(ic[1]===2&&this.turnDiag){const t=this.turnDiag;text+=' · đỉnh Z đã ghi '+(t[0]/10).toFixed(1)+' / '+(t[1]/10).toFixed(1)+' °/s · mẫu quay −/+ '+t[3]+'/'+t[2]+' · '+(t[2]>=3&&t[3]>=3?'đã ghi nhận hai chiều (chưa kết luận độ chính xác)':'xoay chậm thêm theo cả hai chiều');}
   }
   check.textContent=text;
  }
  const anglePanel=this.section.querySelector('#imu-angle-panel');
  if(anglePanel){
   anglePanel.hidden=!ic?.[0];
   const fresh=Date.now()-this.angleFrameAt<=2500,valid=ic?.[1]===2&&!!this.angleDiag?.[0]&&fresh;
   this.section.querySelector('#imu-angle-zero').disabled=!valid||Math.abs(ic?.[10]||0)>20;
   this.section.querySelector('#imu-angle-value').textContent=valid?(this.angleZero===null?'Góc từ hiệu chuẩn: ':'Góc từ mốc 0°: ')+((ic[13]/10)-(this.angleZero??0)).toFixed(1)+'°':'Góc chưa hợp lệ';
   this.section.querySelector('#imu-angle-help').textContent=!fresh?'Chờ dữ liệu góc mới.':!this.angleDiag?'Cần nạp firmware đo góc mới.':ic?.[1]!==2?'Chờ hiệu chuẩn xong.':!this.angleDiag[0]?'Bài đo bị mất mẫu hoặc vượt thang gyro; reset xe để đo lại. Số khoảng lỗi: '+this.angleDiag[1]:'Đặt xe thẳng theo cạnh bàn, giữ yên và bấm Đặt góc 0°. Xoay chậm 90°, dừng chờ dữ liệu rồi xem góc khoảng +90° hoặc −90°. Xoay về hướng đầu để kiểm tra gần 0°.';
  }
  const mc=this.motionCheck,mcEl=this.section.querySelector('#motion-check-result');
  if(mcEl){
   let msg='';
   if(mc&&mc[0]){
    const phase=['Chờ','Giữ xe yên để lấy bias','Đang phát xung chậm','Đã tắt motor, ghi chuyển động còn trôi','Đã kết thúc','Đã dừng lỗi'];
    const errors=['OK','MPU chưa sẵn sàng/đọc lỗi','Chưa đứng yên','Lỗi','Vòng điều khiển quá chậm','Quay vượt 120°/s','Encoder nhảy số','Đã hủy bài thử'];
    const results=['Chưa kết luận','Số đo cùng chiều theo cấu hình (cần đối chiếu xe thật)','Encoder và gyro ngược dấu','Cùng dấu nhưng lệch biên độ','Bánh chưa chuyển động rõ','Encoder tiến bị ngược hoặc chỉ một bánh chạy','Góc quá nhỏ để đối chiếu'];
    msg='KIỂM TRA CHUYỂN ĐỘNG · '+(['Tiến','Quay trái','Quay phải'][mc[1]]||'')+' · '+phase[mc[0]]+' · '+(mc[2]?errors[mc[2]]:results[mc[3]])+' · raw L/R '+mc[4]+'/'+mc[5]+' · L/R '+(mc[6]/1000).toFixed(1)+'/'+(mc[7]/1000).toFixed(1)+' mm · góc encoder/gyro '+(mc[8]/1000).toFixed(1)+'/'+(mc[9]/1000).toFixed(1)+'° · đỉnh '+(mc[10]/10).toFixed(1)+'°/s';
   }
   if(this.checkTrial!==null&&!this.armed)msg+=' · Đặt xe trên sàn trống, chọn bài rồi bật điều khiển. Mỗi bài phát xung tối đa 1 giây, tự dừng; không tự chạy lại.';
   mcEl.textContent=msg;
  }
  const pwm=this.section.querySelector('#remote-pwm'),m=this.motor;
  if(pwm)pwm.textContent=m&&Date.now()-this.motorAt<3000 ? 'PWM xe báo: A '+Math.abs(m[0])+'% · B '+Math.abs(m[1])+'% · '+(m[2]?'Driver bật':'Driver tắt') : 'Chưa có PWM phản hồi mới từ xe.';
  this.section.querySelector('#remote-mode').value=this.auto?(this.checkTrial!==null?'check-'+this.checkTrial:this.navigation?(this.obstacleNavigation?'nav-avoid':'nav'):'auto'):(this.manualPWM?'manual-pwm':'manual');
  this.section.querySelector('#remote-speed').disabled=this.auto||!this.manualPWM;
  for(const b of this.section.querySelectorAll('[data-motion]'))b.disabled=this.auto&&b.dataset.motion!=='S';
  const c=this.confirmed, fresh=c&&Date.now()-this.ackAt<3000;
  this.section.querySelector('#mode-confirm').textContent=!fresh?'Chưa có xác nhận chế độ từ xe':c[2]?'Xe báo lỗi cảm biến/động cơ: '+c[2]:(c[0]===2?'Xe xác nhận: A* · chạy toàn tuyến':c[0]?'Xe xác nhận: tự né vật cản':'Xe xác nhận: điều khiển tay');
 if(fresh&&c[0]===3)this.section.querySelector('#mode-confirm').textContent='Xe xác nhận: kiểm tra chuyển động';
 if(fresh&&c[0]===2){
  const errors=['OK','Không có đường bo đủ khoảng hở','Lỗi IMU/cảm biến chưa sẵn sàng','Xe chưa đứng yên','Vòng điều khiển quá chậm','Không bám được đường bo','Bánh chưa quay/kẹt','Mã 7 không còn dùng','Đã đủ 20 cm — kết thúc thử','Hết thời gian thử','Encoder/gyro không khớp'];
  let text=errors[c[2]]||'Lỗi '+c[2];const n=this.nav;
  if(n){const phases=['Chờ','Giữ xe yên để hiệu chuẩn','Đang bám toàn tuyến',c[2]===0?'Đã đến đích':'Đã dừng','Đã dừng vì lỗi','Chờ đứng yên để quét','Đang quét J4–J7','Đang tìm lại đường'];text=(this.atPartialEnd&&n[0]===4&&c[2]===1?'Đã hết đoạn tránh · chưa có tuyến tới đích':(phases[n[0]]||'A*')+' · '+text)+' · X '+(n[2]/10).toFixed(1)+' / Y '+(n[3]/10).toFixed(1)+' cm · điểm '+n[5]+'/'+n[6];}
  if(this.navAvoid?.[0])text+=` · né VL: quét ${this.navAvoid[2]} lượt · tìm lại đường ${this.navAvoid[3]} lần`;
  if(this.navTracking&&[2,4].includes(this.nav?.[0])){const t=this.navTracking;text+=' · lệch bo '+(t[0]/1000).toFixed(1)+' mm · lệch góc '+Math.abs(t[1]*180/(1000*Math.PI)).toFixed(1)+'°';if(this.nav?.[0]===2&&t[2]>0&&t[2]<990)text+=' · đang giảm tốc để bám đường';}
  if(this.navAvoid?.[0]&&this.rangeWarning){
   const ports=['J4','J5','J6','J7'].filter((_,i)=>this.rangeWarning&(1<<i));
   text+=' · Cảnh báo '+ports.join(', ')+': số đo thiếu, ngoài dải hoặc dao động';
  }
  if(this.navWarning&&this.nav?.[0]===2){
   const warnings=[[1,'lệch tuyến'],[2,'khoảng hở trên map'],[4,'lệch hướng'],[8,'encoder/gyro'],[16,'không có đường tránh hợp lệ'],[32,'gyro gần hết dải đo'],[64,'MẤT ENCODER MỘT BÁNH, vị trí không đáng tin'],[128,'ĐÃ BỎ QUA một cảm biến ToF báo giả']].filter(([bit])=>this.navWarning&bit).map(([,label])=>label);
   text+=' · Cảnh báo đã ghi: '+warnings.join(', ');
  }
  if(this.navStalled&&this.nav?.[0]===2)text+=' · Cảnh báo: chưa có tiến triển; bộ điều khiển vẫn chạy để chỉnh PID. Space để dừng.';
  if(this.nav?.[0]===1&&this.navCal)text+=' · hiệu chuẩn '+this.navCal[0]+'/200 mẫu · lấy lại cửa sổ '+this.navCal[1]+' lần';
  if(c[2]&&this.navFault){const d=this.navFault;text+=' · lúc dừng: mục tiêu L/R '+(d[1]/10).toFixed(1)+'/'+(d[2]/10).toFixed(1)+' mm/s · đo '+(d[3]/10).toFixed(1)+'/'+(d[4]/10).toFixed(1)+' · PWM '+(d[5]/1e6).toFixed(2)+'/'+(d[6]/1e6).toFixed(2)+'%';}
  if(c[2]===5&&this.navFollow){const causes={1:'đường bo không hợp lệ hoặc map đã đổi',3:'lệch đường bo quá 5 mm',4:'pose ước tính không đủ khoảng hở với bản đồ',5:'hướng lệch tiếp tuyến quá 60°'};text+=' · '+(causes[this.navFollow]||'lỗi bám '+this.navFollow);}
  if(c[2]===10&&this.encoderDiag){
   const d=this.encoderDiag,reasons=['chưa có chi tiết','encoder nhảy quãng đường >20 mm/mẫu','encoder nhảy góc >57°/mẫu','encoder và gyro quay ngược dấu','góc encoder và gyro lệch >8,6°/mẫu','khởi tạo encoder lỗi'];
   text+=' · '+(reasons[d[0]]||d[0])+' · ΔL/R '+(d[1]/1000).toFixed(2)+'/'+(d[2]/1000).toFixed(2)+' mm · góc enc/gyro '+(d[3]/1000).toFixed(2)+'/'+(d[4]/1000).toFixed(2)+'° trong '+d[5]+' ms · PWM trước dừng '+d[6]+'/'+d[7]+'%';
  }
  if(c[2]===2&&this.imuDiag){
   const d=this.imuDiag,reasons=['chưa có lỗi đọc cụ thể','MPU chưa khởi tạo','đọc I2C thất bại','mẫu không hợp lệ','gyro không hữu hạn','gyro vượt 240 độ/giây'];
   const hal=['OK','ERROR','BUSY','TIMEOUT'];
   text+=' · MPU: '+(reasons[d[0]]||d[0])+' · HAL='+(hal[d[1]]||d[1])+' · I2C=0x'+d[2].toString(16)+' · đọc '+d[3]+' ms · retry '+d[4];
  }
  if(c[2]===7&&this.ranges){
   const describe=(index,label)=>{
    const r=this.ranges[index];
    if(!Array.isArray(r)||r.length!==5)return label+': chưa có dữ liệu';
    if(!r[0])return label+': chưa khởi tạo (init='+r[3]+')';
    const reasons={1:'độ bất định số đo cao',2:'tín hiệu phản xạ không đạt ngưỡng',3:'ngoài giới hạn đo gần',4:'lỗi pha phép đo',5:'lỗi phần cứng cảm biến'};
    if(!r[1])return label+': số đo không hợp lệ (range='+r[4]+': '+(reasons[r[4]]||'chưa có phép đo tin cậy')+')';
    const near=this.navAvoid?.[0]?30:100;
    return label+': '+r[2]+' mm'+(r[2]<near?' — dưới ngưỡng '+near+' mm':'');
   };
   text+=' · '+describe(0,'J4 phải')+' · '+describe(1,'J5 phải')+' · '+describe(2,'J6 trái')+' · '+describe(3,'J7 trái');
  }
  this.section.querySelector('#mode-confirm').textContent=text;
 }
 this.section.querySelector('#remote-action').textContent=!this.armed?'Chưa bật điều khiển':this.checkTrial!==null?'Bài kiểm tra đã bật · xem kết quả ở trên':this.auto?'Đã yêu cầu tự hành · chờ xác nhận bên trên':({G:'Đang đo tốc độ motor 0–100%',Q:'Đang thu dữ liệu MATLAB',T:'Đang thử đi thẳng 20 cm',U:'Đang thử đi thẳng 30 cm',V:'Đang thử đi thẳng 50 cm',F:'Đang tiến',B:'Đang lùi',L:'Đang quay trái',R:'Đang quay phải',S:'Đang dừng'})[this.motion];}
 start(command){if(this.auto)return;if(!this.manualPWM&&/^[LR]$/.test(command)&&!this.pidTurnSupported){this.notify('Quay trong chế độ PID cần FW30. Build/nạp lại rồi chờ phản hồi mới.');return;}if(this.manualPWM&&!this.directSupported){this.notify('PWM trực tiếp cần firmware FW25. Build/nạp lại rồi chờ phản hồi mới.');return;}if(this.pidFault){this.notify(this.pidFault===6?'Chưa khởi tạo được driver motor. Reset xe và kiểm tra firmware.':'Xe đang khóa lỗi PID. Bấm Dừng/Space rồi chờ xác nhận xóa lỗi trước khi chạy.');return;}this.motion=command;this.queue(command);this.show();}
 stop(){const shouldSend=this.motion!=='S'||this.armed;this.motion='S';if(this.auto){this.armed=false;this.section.querySelector('#remote-arm').checked=false;}if(shouldSend)this.queue('S');this.show();}
 queue(command){if(!this.connected())return;this.pending=command;this.flush();}
 queueTuning(packet){if(!this.connected())return;this.pendingTuning=packet;this.flush();}
 async flush(){if(this.busy)return;this.busy=true;try{while((this.pending||this.pendingTuning)&&this.connected()){if(this.stopFirst){this.stopFirst=false;if(this.pending!=='S'){await this.send('S');continue;}}const c=this.pending||this.pendingTuning;if(this.pending)this.pending=null;else this.pendingTuning=null;/* Motion/STOP has priority over tuning. Both use the same serial writer. */const wire=this.manualPWM&&/^[FBLR]$/.test(c)?({F:'E',B:'D',L:'A',R:'C'})[c]:c;const packet=/^[FBLR]$/.test(c)?this.section.querySelector('#remote-speed').value+wire:c;await this.send(packet);}}catch(e){this.motion='S';this.armed=false;this.pending=null;this.pendingTuning=null;this.section.querySelector('#remote-arm').checked=false;this.notify('Lỗi gửi lệnh: '+e.message);this.show();}finally{if(!this.connected())this.pendingTuning=null;this.busy=false;}}
}
