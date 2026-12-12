/* Run: node tests/remote_speed_test.cjs. No packages or hardware required. */
const assert = require('node:assert/strict');
const vm = require('node:vm');
async function run(source) {
 async function settle(){for(let i=0;i<12;++i)await Promise.resolve();}
 const elements = new Map();
 function el(key) {
  if (!elements.has(key)) elements.set(key, {value:'',checked:false,textContent:'',addEventListener(){}});
  return elements.get(key);
 }
 const section = {querySelector:el,querySelectorAll:()=>[]};
 let now=10000;class TestDate extends Date{static now(){return now;}}
 const context = {
  document:{createElement:tag=>tag==='section'?section:{},head:{append(){}},
   querySelector:()=>({after(){}}),addEventListener(){}},
  window:{addEventListener(){}},setInterval:fn=>{context.heartbeat=fn;return 1;},Date:TestDate,
 };
 vm.runInNewContext(source.replace('export class RemotePad','class RemotePad')+'\nglobalThis.RemotePad=RemotePad;',context);
 let release, block=true;
 const writes=[], notices=[];
 const pad=new context.RemotePad({connected:()=>true,notify:s=>notices.push(s),send:async s=>{
  writes.push(s); if(block){block=false;await new Promise(resolve=>{release=resolve;});}
 }});
 pad.armed=true;
 el('#remote-speed').value='5';pad.start('F');
 assert.equal(writes[0],'5F');
 el('#remote-speed').value='1';el('#remote-speed').onchange({target:el('#remote-speed')});
 context.heartbeat(); // Used to overwrite the pending speed byte with just F.
 release();await settle();
 assert.deepEqual(writes,['5F','1F']);
 // A continuously held forward command only refreshes F, never inserts STOP.
 const heldStart=writes.length;
 for(let i=0;i<50;++i){now+=120;context.heartbeat();await settle();}
 assert.deepEqual(writes.slice(heldStart),Array(50).fill('1F'));
 assert.equal(pad.motion,'F');
 pad.acceptDistance({manual_distance:[1,1,70,1200,1210,1205,1000,0]});
 assert.match(el('#remote-distance').textContent,/12.00 cm/);
 assert.match(el('#remote-distance').textContent,/12.10 cm/);assert.equal(pad.motion,'F');
 pad.acceptDistance({manual_distance:[1,3,70,1200,0,600,1500,8]});
 assert.match(el('#remote-distance').textContent,/chưa tin cậy/);
 for(const speed of ['2','3','4','5','1']){
  el('#remote-speed').value=speed;
  context.heartbeat();await settle();
  assert.equal(writes.at(-1),speed+'F');
 }
 // A stop replaces any pending motion, including its speed prefix.
 const beforePidTurnGate=writes.length;
 pad.start('R');await settle();assert.equal(writes.length,beforePidTurnGate);assert.match(notices.at(-1),/FW30/);
 pad.acceptTrial({trial:[0,0,0,0,0],motion_rev:30});
 block=true;pad.start('R');
 el('#remote-speed').value='2';context.heartbeat();pad.stop();
 release();await settle();
 assert.equal(writes.at(-1),'S');
 const n=writes.length;context.heartbeat();assert.equal(writes.length,n);
 pad.auto=true;pad.armed=true;pad.armAt=now;context.heartbeat();
 await settle();assert.equal(writes.at(-1),'N');
 pad.accept({motor:[-10,-10,1],ctrl:[0,12,0]});
 assert.match(el('#remote-pwm').textContent,/A 10%.*B 10%/);
 // Use the actual element as event.target. stop()->show() mutates its value.
 for(const mode of ['manual','nav','auto','nav','manual']){
  el('#remote-mode').value=mode;
  el('#remote-mode').onchange({target:el('#remote-mode')});await settle();
  assert.equal(el('#remote-mode').value,mode);
  assert.equal(pad.auto,mode!=='manual');assert.equal(pad.navigation,mode==='nav');
  assert.equal(pad.armed,false);assert.equal(el('#remote-arm').checked,false);
  const count=writes.length;
  context.heartbeat();pad.accept({motor:[0,0,0],ctrl:[0,15,0]});await settle();
  assert.equal(writes.length,count);assert.equal(el('#remote-mode').value,mode);
 }
 el('#remote-mode').value='nav';
 el('#remote-mode').onchange({target:el('#remote-mode')});await settle();
 assert.equal(el('#remote-mode').value,'nav');
 assert.equal(pad.armed,false);assert.equal(pad.navigation,true);
 pad.acceptTrial({trial:[0,0,0,0,0],motion_rev:27});
 const beforeFullRouteGate=writes.length;
 el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();
 assert.equal(pad.armed,false);assert.equal(writes.length,beforeFullRouteGate);assert.match(notices.at(-1),/FW45/);
 pad.acceptTrial({trial:[0,0,0,0,0],pid:Array(15).fill(0),motion_rev:45});
 pad.acceptTrial({motion_rev:45,nav_trace_status:[1,2,200,200,1,0,0]});
 el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();
 assert.equal(pad.armed,false);assert.match(notices.at(-1),/truyền đủ dữ liệu A\*/);
 pad.accept({nav_trace:{state:3}});
 el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();
 assert.equal(writes.at(-1),'P');context.heartbeat();await settle();assert.equal(writes.at(-1),'P');
 pad.accept({ctrl:[2,20,8],nav:[3,8,312,137,900,3,87,200]});
 assert.match(el('#mode-confirm').textContent,/20 cm/);
 pad.accept({ctrl:[2,20,0],nav:[2,0,312,137,900,6,87,250],nav_stalled:1});
 assert.match(el('#mode-confirm').textContent,/Đang bám toàn tuyến/);assert.match(el('#mode-confirm').textContent,/Cảnh báo/);assert(pad.armed);
 pad.accept({ctrl:[2,20,0],nav:[3,0,1637,137,0,87,87,3500],nav_stalled:0});
 assert.match(el('#mode-confirm').textContent,/Đã đến đích/);
 pad.accept({ctrl:[2,20,0],nav:[1,0,312,137,900,0,87,0],nav_cal:[120,2,0]});
 assert.ok(el('#mode-confirm').textContent.includes('hiệu chuẩn 120/200 mẫu'));
 pad.accept({ctrl:[2,20,0],nav:[2,0,500,700,900,20,87,600],nav_track:[3000,80,650]});
 assert.match(el('#mode-confirm').textContent,/lệch bo 3.0 mm.*đang giảm tốc/);
 pad.accept({ctrl:[2,20,5],nav:[4,5,500,700,900,20,87,600],nav_follow:3,nav_track:[5200,80,650]});
 assert.match(el('#mode-confirm').textContent,/lệch đường bo quá 5 mm/);
 pad.accept({ctrl:[2,20,5],nav:[4,5,500,700,900,20,87,600]});
 assert.match(el('#mode-confirm').textContent,/lệch đường bo quá 5 mm/);
 pad.accept({ctrl:[2,20,7],nav:[4,7,312,137,900,0,87,0],vl:[[0,0,0,-1,255],[1,1,55,0,0],[1,1,240,0,0],[0,0,0,-1,255]]});
 assert.match(el('#mode-confirm').textContent,/J5 phải: 55 mm/);
 assert.match(el('#mode-confirm').textContent,/dưới ngưỡng 100 mm/);
 assert.match(el('#mode-confirm').textContent,/J6 trái: 240 mm/);
 pad.accept({ctrl:[2,20,7],nav:[4,7,312,137,900,0,87,0],vl:[[0,0,0,-1,255],[1,0,0,0,4],[0,0,0,-20,255],[0,0,0,-1,255]]});
 assert.match(el('#mode-confirm').textContent,/J5 phải: số đo không hợp lệ \(range=4\)/);
 assert.match(el('#mode-confirm').textContent,/J6 trái: chưa khởi tạo/);
 assert.doesNotMatch(el('#mode-confirm').textContent,/J5 phải: 0 mm/);
 pad.accept({ctrl:[2,20,2],nav:[4,2,308,145,900,1,87,10],imu_diag:[2,3,32,11,1]});
 assert.match(el('#mode-confirm').textContent,/đọc I2C thất bại/);
 assert.match(el('#mode-confirm').textContent,/HAL=TIMEOUT/);
 assert.match(el('#mode-confirm').textContent,/I2C=0x20/);
 pad.accept({ctrl:[2,20,2],nav:[4,2,308,145,900,1,87,10],imu_diag:[5,0,0,2,0]});
 assert.match(el('#mode-confirm').textContent,/gyro vượt 240/);
 pad.stop();await settle();assert.equal(writes.at(-1),'S');
 // Silence warns but does not stop the car.
 el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();
 now+=3100;context.heartbeat();await settle();
 assert.equal(pad.armed,true);assert.equal(writes.at(-1),'P');assert.match(notices.at(-1),/3 giây/);
 pad.stop();await settle();assert.equal(writes.at(-1),'S');
 // Fresh packets from old/manual firmware are not an A* acknowledgement.
 el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();
 now+=2600;pad.accept({ctrl:[0,22,0]});context.heartbeat();await settle();
 assert.equal(pad.armed,false);assert.equal(writes.at(-1),'S');assert.match(notices.at(-1),/chưa xác nhận/);
 // Matching feedback maintains the lease after the transition deadline.
 el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();
 now+=2600;pad.accept({ctrl:[2,23,0]});context.heartbeat();await settle();
 assert.equal(pad.armed,true);assert.equal(writes.at(-1),'P');
 pad.stop();await settle();
 pad.accept({ctrl:[0,25,0],mpu_check:[1,1,1,40,0,0,0,0,0,0,0,0,2,0]});
 assert.match(el('#imu-check').textContent,/40\/200 mẫu/);
 assert.match(el('#imu-check').textContent,/chưa hiệu chuẩn xong/);
 pad.accept({ctrl:[0,25,0],mpu_check:[1,1,1,0,0,0,0,0,0,0,0,0,2,0],cal_diag:[3,2,700],imu:[1,0,0,11469,131,0,0,0]});
 assert.match(el('#imu-check').textContent,/0.700 g/);
 assert.match(el('#imu-check').textContent,/gia tốc ngoài/);
 assert.match(el('#imu-check').textContent,/gyro XYZ 1.0 \/ 0.0 \/ 0.0/);
 pad.accept({ctrl:[0,25,0],mpu_check:[1,2,1,200,0,0,0,-312,277,2500,0,3,2,0],turn_diag:[-312,451,12,15]});
 assert.match(el('#imu-check').textContent,/đỉnh Z đã ghi -31.2 \/ 45.1/);
 assert.match(el('#imu-check').textContent,/đã ghi nhận hai chiều/);
 const angleFrame=(yaw,rate=0,good=1)=>({ms:1000,ctrl:[0,25,0],mpu_check:[1,2,1,200,0,0,0,-312,277,500,rate,0,2,yaw],angle_diag:[good,good?0:1]});
 pad.accept(angleFrame(127));assert.equal(el('#imu-angle-zero').disabled,false);
 el('#imu-angle-zero').onclick();assert.match(el('#imu-angle-value').textContent,/0.0°/);
 pad.accept(angleFrame(1027));assert.match(el('#imu-angle-value').textContent,/90.0°/);
 pad.accept(angleFrame(127));assert.match(el('#imu-angle-value').textContent,/0.0°/);
 pad.accept(angleFrame(127,300));assert.equal(el('#imu-angle-zero').disabled,true);
 pad.accept(angleFrame(127,0,0));assert.equal(el('#imu-angle-zero').disabled,true);
 assert.match(el('#imu-angle-help').textContent,/mất mẫu/);
 pad.accept({...angleFrame(0),ms:10});assert.equal(pad.angleZero,null);
 now+=3000;pad.show();assert.equal(el('#imu-angle-zero').disabled,true);
 pad.accept(angleFrame(0));
 pad.accept({...angleFrame(0),gyro_cfg:[1000,32800,960],imu:[1,0,0,16384,328,-328,16400,0]});
 assert.match(el('#imu-check').textContent,/thang ±1000/);
 assert.match(el('#imu-check').textContent,/mẫu vượt 960/);
 assert.match(el('#imu-check').textContent,/gyro XYZ 10.0 \/ -10.0 \/ 500.0/);
 const beforeCheckArm=writes.length;
 el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();
 assert.equal(el('#remote-arm').checked,false);assert.equal(pad.armed,false);
 assert.equal(writes.length,beforeCheckArm);
 pad.accept({ctrl:[2,20,10],nav:[4,10,303,137,900,1,87,10],encoder_diag:[3,-3925,3961,5320,-4000,20,-5,5]});
 assert.match(el('#mode-confirm').textContent,/quay ngược dấu/);
 assert.ok(el('#mode-confirm').textContent.includes('5.32/-4.00° trong 20 ms'));
 pad.accept({ctrl:[2,21,6],nav:[4,6,296,137,900,1,87,80],nav_fault:[6,188,188,0,0,19000000,20000000]});
 assert.match(el('#mode-confirm').textContent,/X 29\.6 \/ Y 13\.7 cm/);
 assert.match(el('#mode-confirm').textContent,/mục tiêu L\/R 18\.8\/18\.8/);
 assert.match(el('#mode-confirm').textContent,/PWM 19\.00\/20\.00%/);
 pad.accept({ctrl:[2,22,0],nav:[1,0,312,137,900,0,87,0]});assert.equal(pad.navFault,null);
 pad.accept({mpu_check:[0,0,0,0,0,0,0,0,0,0,0,0,0,0],ctrl:[0,25,0]});
 for(let trial=0;trial<3;++trial){
  el('#remote-mode').value='check-'+trial;el('#remote-mode').onchange({target:el('#remote-mode')});await settle();
  assert.equal(pad.checkTrial,trial);assert.equal(el('#remote-mode').value,'check-'+trial);assert.equal(pad.armed,false);
  el('#remote-arm').checked=true;el('#remote-arm').onchange();await settle();assert.equal(writes.at(-1),['I','J','K'][trial]);
  now+=2600;pad.accept({ctrl:[3,26,0],motion_check:[4,trial,0,2,100,100,-13000,13000,18000,-17000,200]});
  context.heartbeat();await settle();assert.equal(pad.armed,true);assert.equal(writes.at(-1),['I','J','K'][trial]);
  assert.match(el('#motion-check-result').textContent,/ngược dấu/);
  assert.match(el('#mode-confirm').textContent,/kiểm tra chuyển động/);
  pad.stop();await settle();assert.equal(writes.at(-1),'S');assert.equal(pad.armed,false);
 }
 // PID turn telemetry reports the angle/result and ends only this held turn.
 pad.auto=false;pad.armed=true;pad.manualPWM=false;
 const turnFrame={trial:[0,0,0,0,0],motion_rev:30,ctrl_mode:0,pid:Array(15).fill(0)};
 pad.acceptTrial(turnFrame);pad.start('L');await settle();assert.match(writes.at(-1),/L$/);
 pad.acceptTrial({...turnFrame,manual_turn:[76,1,120,118,300,0]});
 assert.match(el('#remote-feedback').textContent,/gyro 12.0°.*encoder 11.8°/);assert.equal(pad.motion,'L');
 const beforeTurnDone=writes.length;
 pad.acceptTrial({...turnFrame,manual_turn:[76,0,301,299,0,1]});await settle();
 assert.equal(pad.motion,'S');assert.equal(writes.length,beforeTurnDone);
 assert.match(el('#remote-feedback').textContent,/Đã đạt góc theo gyro/);
 pad.stop();await settle();assert.equal(writes.at(-1),'S');
 // STOP precedes queued tuning; tuning survives a motion heartbeat.
 pad.auto=false;pad.armed=true;block=true;pad.start('F');
 pad.queueTuning('@7,80,200,0,80,200,0,30;');
 context.heartbeat();pad.stop();release();await settle();
 assert.equal(writes.at(-2),'S');assert.equal(writes.at(-1),'@7,80,200,0,80,200,0,30;');
 pad.auto=false;pad.armed=true;pad.motion='S';
 pad.trialAt=0; // Exercise missing distance status independently of PID-turn telemetry.
 pad.startDistanceTrial();await settle();assert.equal(pad.motion,'S'); // Firmware capability required.
 pad.acceptTrial({trial:[0,0,0,0,0]});pad.startDistanceTrial();await settle();assert.equal(writes.at(-1),'T');
 context.heartbeat();await settle();assert.equal(writes.at(-1),'T');
 pad.acceptTrial({trial:[1,100,100,300,0]});
 pad.acceptTrial({trial:[2,2000,2000,7000,9]});await settle();assert.equal(pad.motion,'S');assert.equal(writes.at(-1),'S');
 pad.acceptTrial({trial:[4,30,30,60,11],pid:[1,0,223,0,0,214,0,30,0,0,0,0,0,4,0]});
 const blockedCount=writes.length;pad.startDistanceTrial();await settle();assert.equal(writes.length,blockedCount);
 pad.acceptTrial({trial:[4,30,30,60,11],pid:[1,0,223,0,0,214,0,30,0,0,0,0,0,0,0]});
 pad.startDistanceTrial();await settle();assert.equal(writes.at(-1),'T');
 pad.acceptTrial({trial:[4,30,30,60,11],pid:[1,0,223,0,0,214,0,30,0,0,0,0,0,4,0]});
 await settle();assert.equal(pad.motion,'S');assert.equal(writes.at(-1),'S');assert.match(notices.at(-1),/vượt tốc/);
 pad.acceptTrial({trial:[4,30,30,60,11],pid:[1,0,223,0,0,214,0,30,0,0,0,0,0,0,0]});
 pad.acceptIdentification({ident:[0,0,0,0]});pad.startIdentification();await settle();assert.equal(writes.at(-1),'Q');
 context.heartbeat();await settle();assert.equal(writes.at(-1),'Q');
 pad.acceptIdentification({ident:[1,1,25,0]});pad.acceptIdentification({ident:[1,2,200,0]});await settle();assert.equal(writes.at(-1),'S');
 for(const [distance,command] of [[30,'U'],[50,'V']]){
  pad.acceptTrial({trial:[0,0,0,0,0],trial_target_mm:200});
  pad.startDistanceTrial(distance);await settle();assert.equal(writes.at(-1),command);
  context.heartbeat();await settle();assert.equal(writes.at(-1),command);
  pad.acceptTrial({trial:[1,100,100,100,0],trial_target_mm:distance*10});
  pad.acceptTrial({trial:[2,distance*100,distance*100,1000,9],trial_target_mm:distance*10});
  await settle();assert.equal(pad.motion,'S');assert.equal(writes.at(-1),'S');
 }
 pad.acceptTrial({trial:[0,0,0,0,0],trial_target_mm:200,motion_rev:10});
 assert(pad.prepareSpeedCapture());await settle();assert.equal(writes.at(-1),'X');assert.equal(pad.motion,'S');
 pad.start('F');await settle();assert(pad.prepareSpeedCapture());await settle();
 assert.equal(writes.at(-1),'X');assert.equal(pad.motion,'F');
 for(const [samples,c] of [[25,'W'],[50,'X'],[100,'Y'],[200,'Z']]){
  assert(pad.prepareSpeedCapture(samples));await settle();assert.equal(writes.at(-1),c);assert.equal(pad.motion,'F');
 }
 pad.stop();await settle();
 pad.armed=true;pad.auto=false;pad.start('F');await settle();
 const beforeFault=writes.length;
 const faultPid=Array(15).fill(0);faultPid[13]=2;
 pad.acceptTrial({trial:[0,0,0,0,0],pid:faultPid,motion_rev:20});await settle();
 assert.equal(pad.motion,'S');assert.equal(writes.length,beforeFault);
 assert.match(el('#remote-feedback').textContent,/encoder/);
 context.heartbeat();await settle();assert.equal(writes.length,beforeFault);
 pad.acceptTrial({trial:[0,0,0,0,0],pid:Array(15).fill(0),motion_rev:20});
 assert.equal(pad.motion,'S'); // An ACK clearing the fault must not restart motion.
 pad.armed=true;pad.auto=false;pad.identAt=now;pad.identState=0;
 pad.acceptTrial({trial:[0,0,0,0,0],trial_target_mm:200,motion_rev:17});
 pad.startIdentification('G');await settle();assert.equal(writes.at(-1),'G');
 for(let i=0;i<100;++i){now+=120;pad.acceptIdentification({ident:[1,1,i,0]});context.heartbeat();await settle();assert.equal(pad.motion,'G');}
 pad.acceptIdentification({ident:[1,2,200,0]});await settle();assert.equal(pad.motion,'S');assert.equal(writes.at(-1),'S');
 el('#remote-mode').value='manual-pwm';el('#remote-mode').onchange({target:el('#remote-mode')});await settle();
 assert.equal(pad.auto,false);assert.equal(pad.armed,false);assert(pad.manualPWM);
 assert.equal(el('#remote-speed').disabled,false);
 const oldFirmwareWrites=writes.length;pad.armed=true;pad.start('F');await settle();
 assert.equal(writes.length,oldFirmwareWrites);assert.match(notices.at(-1),/FW25/);
 pad.acceptTrial({trial:[0,0,0,0,0],pid:Array(15).fill(0),motion_rev:25,manual_pwm:0});
 el('#remote-speed').value='5';pad.start('F');await settle();assert.equal(writes.at(-1),'5E');
 for(let i=0;i<35;i++){now+=120;context.heartbeat();await settle();assert.equal(writes.at(-1),'5E');}
 pad.stop();await settle();assert.equal(writes.at(-1),'S');
 pad.start('B');await settle();assert.equal(writes.at(-1),'5D');
 pad.stop();await settle();pad.start('L');await settle();assert.equal(writes.at(-1),'5A');
 context.heartbeat();await settle();assert.equal(writes.at(-1),'5A');pad.stop();await settle();
 pad.start('R');await settle();assert.equal(writes.at(-1),'5C');pad.stop();await settle();
 const noTrialWrites=writes.length;pad.startDistanceTrial();await settle();assert.equal(writes.length,noTrialWrites);
 assert.equal(pad.prepareSpeedCapture(),false);
 el('#remote-speed').value='2';el('#remote-mode').value='manual';el('#remote-mode').onchange({target:el('#remote-mode')});await settle();
 assert.equal(pad.manualPWM,false);assert.equal(pad.armed,false);assert.equal(el('#remote-speed').disabled,true);
 pad.armed=true;pad.start('F');await settle();assert.equal(writes.at(-1),'2F');pad.stop();await settle();
 // A* control ACKs carried by PID packets keep the auto lease alive even without general sensor frames during several seconds of calibration.
 pad.stop();await settle();el('#remote-mode').value='nav';el('#remote-mode').onchange({target:el('#remote-mode')});await settle();
 pad.armed=true;pad.armAt=now;pad.confirmed=null;
 for(let i=0;i<50;++i){now+=120;if(i%8===0)pad.accept({ctrl:[2,i,0],nav:[1,0,3125,1375,900,0,87,0],nav_cal:[i*4,0,0]});context.heartbeat();await settle();assert(pad.armed);assert.equal(writes.at(-1),'P');}
 pad.stop();await settle();
 const noticesBeforeFailure=notices.length;
 pad.send=async()=>{throw new Error('disconnected');};
 pad.queue('N');await settle();
 assert.equal(pad.armed,false);assert.equal(pad.pending,null);assert.equal(notices.length,noticesBeforeFailure+1);
 return 'PASS: held PWM-direct forward/reverse, firmware gate, disarmed mode switch, PID restoration, distance/capture gate, STOP priority, heartbeat and write failure';
}
module.exports=run;
if(require.main===module){
 const fs=require('node:fs'),path=require('node:path');
 run(fs.readFileSync(path.join(__dirname,'../../Web_Sim/remote.js'),'utf8'))
  .then(console.log).catch(e=>{console.error(e);process.exitCode=1;});
}
