import {RunTimer} from './run-timer.js';
import {LineDecoder,validFrame,validPidFrame,validNavTraceFrame,validIdentFrame,validNavLiveFrame,validRouteFrame,validSurveyFrame} from './protocol.js';
import {SurveyPanel} from './survey-map.js';
import {Retry} from './retry.js';
import {RemotePad} from './remote.js';
import {LiveState,DemoRun,SENSOR_COLORS,tofCardReading,PHASES,avoidSummary,spotSummary} from './live-state.js';
import {LiveMapView} from './live-map.js';
import {DriveSettings} from './drive-settings.js';
const $=s=>document.querySelector(s),text=(s,value)=>$(s).textContent=value;
const runTimer=new RunTimer();
const state=new LiveState(),view=new LiveMapView($('#live-map'),state);
let mode='offline',port=null,reader=null,readLoop=null,connecting=false,demoTimer=null,demoRun=null;
let records=[],received=0,bad=0,routeRequested=false,lastPacketAt=null,lastUiAt=0;
const connected=()=>mode==='serial'&&!!port?.writable;
function toast(message){text('#toast',message);$('#toast').classList.add('visible');clearTimeout(toast.timer);toast.timer=setTimeout(()=>$('#toast').classList.remove('visible'),5000);}
const remote=new RemotePad({compact:true,connected,notify:toast,send:async command=>{
 if(!connected())throw Error('Không còn kết nối xe.');
 const writer=port.writable.getWriter();try{await writer.write(new TextEncoder().encode(command));record({event:'tx',command,at:new Date().toISOString()});}finally{writer.releaseLock();}
}});
$('#control-host').append(remote.section);
const settings=new DriveSettings({connected,send:packet=>remote.queueTuning(packet)});
$('#tof-cards').innerHTML=[['J4','Phải 57,5°'],['J5','Phải 12,5°'],['J6','Trái 12,5°'],['J7','Trái 57,5°']].map(([name,angle],i)=>`<div class="tof-card" id="tof-${i}" style="--sensor:${SENSOR_COLORS[i]}"><header><span><i class="sensor-dot"></i>${name}</span><small>${angle}</small></header><strong>—<small>mm</small></strong><p>Chưa có dữ liệu</p></div>`).join('');
const surveyPanel=new SurveyPanel($('#survey-panel'),{connected,notify:toast,send:command=>remote.queueTuning(command),colors:SENSOR_COLORS});
// A lost route packet would otherwise leave the new route incomplete for good.
const routeRetry=new Retry({send:()=>remote.queueTuning('?')});
function record(frame){records.push({source:mode,received_at:new Date().toISOString(),...frame});if(records.length>10000)records.shift();}
function status(){
 const age=lastPacketAt===null?null:performance.now()-lastPacketAt;
 let label='CHƯA KẾT NỐI',detail='Kết nối HC-05 / HC-06 để theo dõi xe, hoặc mở mô phỏng để xem giao diện.',cls='';
 if(mode==='demo'){label='MÔ PHỎNG MINH HỌA';detail='Chạy trong trình duyệt · không kết nối hoặc gửi lệnh tới xe thật.';cls='demo';}
 else if(mode==='serial'){label=age===null?'ĐANG CHỜ XE':age>3000?'DỮ LIỆU ĐÃ CŨ':'ĐANG NHẬN DỮ LIỆU';detail=age===null?'Cổng đã mở. Đang chờ phản hồi firmware.':age>3000?'Vị trí cuối được giữ lại; kiểm tra kết nối Bluetooth.':'Vị trí từ encoder/IMU · đường đi do firmware gửi.';cls=age!==null&&age>3000?'stale':'live';}
 $('#connection').className='badge '+cls;$('#connection').innerHTML='<i></i>'+label;text('#status-detail',detail);
 $('#connect').textContent=mode==='serial'?'Ngắt kết nối':'Kết nối Bluetooth';$('#demo').textContent=mode==='demo'?'Dừng mô phỏng':'Xem mô phỏng';
 $('#demo-obstacle').hidden=mode!=='demo';$('#request-route').disabled=!connected()||state.firmware<55||!state.isNavigation;
 remote.section.querySelector('#remote-arm').disabled=!connected();
 $('#drive-apply').disabled=!connected();$('#drive-use-car').disabled=!connected();
 text('#map-source',mode==='demo'?'MÔ PHỎNG':mode==='serial'?'DỮ LIỆU XE':'THAM KHẢO');
 text('#source',mode==='demo'?'Nguồn: mô phỏng trong trình duyệt':mode==='serial'?'Nguồn: HC-05 / HC-06 · Serial':'Chưa có dữ liệu xe');
 text('#view-mode-note',mode==='demo'?'Mô phỏng minh họa · Không gửi lệnh tới xe':'Giám sát trực tiếp · Không tự bật motor');
}
function consume(d){
 if(d.nav_live&&!validNavLiveFrame(d)||d.nav_route&&!validRouteFrame(d)){bad++;return;}
 if(!validFrame(d)&&!validPidFrame(d)&&!validNavTraceFrame(d)&&!validIdentFrame(d)&&!validNavLiveFrame(d)&&!validRouteFrame(d)&&!validSurveyFrame(d)){bad++;return;}
 if(d.survey&&!validSurveyFrame(d)){bad++;return;}
 received++;lastPacketAt=performance.now();record(d);runTimer.receive(d);
 const diag=d.avoid_diag;
 if(Array.isArray(diag)&&diag.length===8&&diag.every(Number.isFinite)&&diag[0]>0){
  const retrying=d.nav?.[0]===7&&[3,4].includes(diag[0]);
  const result=retrying?'Chưa có đường hợp lệ · đang thử lại':['','Đang tính đường tránh','Đã tạo đường tránh','Đã dừng: không tìm được đường trên lưới','Đã dừng: không dựng được đường bo','Vật không cắt tuyến còn lại','Đã dừng: không xác nhận được vật'][diag[0]]||'Chưa rõ kết quả';
  text('#avoid-diagnostic',result+' · J'+(diag[1]+4)+' · vật X '+(diag[2]/10).toFixed(1)+' / Y '+(diag[3]/10).toFixed(1)+' cm · xác nhận '+diag[5]+' ms · A* '+diag[6]+' ms · bo cua '+diag[7]+' ms');
 }
 if(mode==='serial')surveyPanel.accept(d.survey?d:{motion_rev:d.motion_rev});
 if(d.survey){text('#last-event',`Nhận bản quét ${d.survey.offset+d.survey.steps.length}/${d.survey.count} bước.`);return;}
 state.receive(d,lastPacketAt);
 const plan=avoidSummary(state.avoidPlan,state.phase);
 if(Array.isArray(d.spots))text('#random-spots',spotSummary(d.spots));
 if((d.avoid_plan||d.avoid_diag)&&plan)text('#avoid-diagnostic',plan+(Number.isInteger(d.confidence_samples)&&d.confidence_samples>0?' · Xác nhận '+d.confidence_samples+'/2 mẫu đứng yên':'')+(diag?.[0]>0?' · J'+(diag[1]+4)+' · vật X '+(diag[2]/10).toFixed(1)+' / Y '+(diag[3]/10).toFixed(1)+' cm · xác nhận '+diag[5]+' ms · A* '+diag[6]+' ms · bo cua '+diag[7]+' ms':''));
 if(mode==='serial'){
  if(Array.isArray(d.enc)&&d.enc.length===2&&d.enc.every(Number.isInteger))text('#encoder-counts','Encoder · Trái '+d.enc[0]+' · Phải '+d.enc[1]+' (count)');
  const normalized=d.nav_live?{...d,ctrl_mode:2,vl:d.vl_live.map(r=>[r[0],r[1],r[2],0,r[3]])}:d;
  if(Array.isArray(normalized.ctrl))remote.accept({...normalized,atPartialEnd:state.atPartialEnd});
  remote.acceptTrial(normalized);settings.accept(normalized);
  if(validIdentFrame(d))remote.acceptIdentification(d);
  if(state.firmware>=55&&!routeRequested){remote.queueTuning('?');routeRequested=true;}
 }
 if(d.nav_live&&d.nav[0]===4)text('#last-event',PHASES[d.nav[0]]+' · mã '+d.nav[1]);
 else if(d.nav_route)text('#last-event',`Nhận đường firmware #${d.nav_route.epoch} · ${d.nav_route.offset+d.nav_route.points.length}/${d.nav_route.total} điểm hiển thị.`);
 else if(d.nav_live)text('#last-event',PHASES[d.nav[0]]||'Đã nhận dữ liệu');
}
async function disconnect(){
 const wasDemo=mode==='demo';
 settings.request=null;settings.limits.request=null;
 if(demoTimer!==null){clearInterval(demoTimer);demoTimer=null;}
 if(mode==='serial'){
  remote.stop();const deadline=performance.now()+1000;
  while(remote.busy&&performance.now()<deadline)await new Promise(resolve=>setTimeout(resolve,10));
 }
 mode='offline';state.setMode(mode);runTimer.stop('Ngắt kết nối');if(wasDemo){state.reset();runTimer.reset();lastPacketAt=null;}
 if(reader){try{await reader.cancel();}catch{}}
 if(readLoop){await readLoop;readLoop=null;}else if(port){try{await port.close();}catch{}port=null;}
 remote.armed=false;remote.section.querySelector('#remote-arm').checked=false;remote.show();status();
}
async function readSerial(){
 const decoder=new LineDecoder(consume,()=>{bad++;});
 try{reader=port.readable.getReader();while(mode==='serial'){const {value,done}=await reader.read();if(done)break;decoder.push(value);}}
 catch(e){toast('Mất kết nối Serial: '+e.message);}
 finally{reader?.releaseLock();reader=null;if(port){try{await port.close();}catch{}port=null;}if(mode==='serial'){mode='offline';state.setMode(mode);remote.stop();toast('Đã mất kết nối. Giữ lại vị trí cuối để xem.');status();}}
}
function resetSession(source){
 text('#encoder-counts','Encoder · Trái — · Phải — (count)');
 state.reset();runTimer.reset();state.setMode(source);surveyPanel.revision=0;records=[];received=bad=0;lastPacketAt=null;routeRequested=false;
 remote.confirmed=null;remote.fullRouteSupported=remote.obstacleSupported=remote.directSupported=remote.pidTurnSupported=false;
 remote.navTracePending=false;settings.rev=0;settings.request=null;settings.car=null;settings.limits.rev=null;settings.limits.request=null;
}
$('#connect').onclick=async()=>{
 if(connecting)return;
 if(mode==='serial'){await disconnect();return;}
 if(!('serial' in navigator)){toast('Mở trang localhost bằng Chrome hoặc Edge để kết nối Bluetooth Serial.');return;}
 await disconnect();connecting=true;$('#connect').disabled=true;
 try{port=await navigator.serial.requestPort();await port.open({baudRate:Number($('#baud').value),dataBits:8,stopBits:1,parity:'none',flowControl:'none'});resetSession('serial');mode='serial';status();readLoop=readSerial();}
 catch(e){if(port){try{await port.close();}catch{}port=null;}mode='offline';state.setMode(mode);toast(e.name==='NotFoundError'?'Đã hủy chọn cổng.':e.message);status();}
 finally{connecting=false;$('#connect').disabled=false;}
};
$('#demo').onclick=async()=>{
 if(connecting)return;
 if(mode==='demo'){await disconnect();return;}
 await disconnect();mode='demo';resetSession(mode);demoRun=new DemoRun();
 const step=()=>{for(const packet of demoRun.packets())consume(packet);state.demoObstacles=[...demoRun.sim.planner.dynamic];};
 step();demoTimer=setInterval(step,100);status();
};
$('#demo-obstacle').onclick=()=>{if(mode==='demo'){demoRun.addObstacle();toast('Đã thêm vật cản mô phỏng và tìm lại đường trong trình duyệt.');}};
$('#global-stop').onclick=()=>{remote.stop();if(mode==='demo'){disconnect();toast('Đã dừng mô phỏng.');}else toast(connected()?'Đã gửi STOP.':'Chưa kết nối xe.');};
window.addEventListener('keydown',e=>{if(mode==='demo'&&e.code==='Space'){$('#global-stop').click();}});
$('#request-route').onclick=()=>{if(connected()&&state.firmware>=55){state.restartRoute();remote.queueTuning('?');toast('Đang yêu cầu nhận lại đường từ firmware.');}};
$('#clear-trail').onclick=()=>{state.clearTrail();toast('Đã xóa vệt hiển thị; không đổi vị trí hoặc điều khiển xe.');};
for(const layer of ['route','trail','rays','scan'])$('#show-'+layer).onchange=e=>view.layers[layer]=e.target.checked;
$('#live-map').addEventListener('pointermove',e=>{const r=e.currentTarget.getBoundingClientRect(),p=view.world(e.clientX-r.left,e.clientY-r.top);text('#map-coordinate',`X ${(p.x/10).toFixed(1)} · Y ${(p.y/10).toFixed(1)} cm`);});
$('#live-map').addEventListener('pointerleave',()=>text('#map-coordinate','Tọa độ theo tâm trục bánh · cm'));
$('#export').onclick=()=>{
 if(!records.length){toast('Chưa có dữ liệu để xuất.');return;}
 const url=URL.createObjectURL(new Blob([records.map(r=>JSON.stringify(r)).join('\n')+'\n'],{type:'application/x-ndjson'})),a=document.createElement('a');a.href=url;a.download=`team15-${mode}-${Date.now()}.jsonl`;a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);
};
function renderUi(now){
 text('#run-time',runTimer.display);
 text('#run-time-state',runTimer.label+(runTimer.startMs!==null&&!runTimer.finished&&lastPacketAt!==null&&now-lastPacketAt>3000?' · Chờ dữ liệu mới':''));
 const sample=state.sample(now),pose=state.pose;
 text('#firmware',mode==='demo'?'MÔ PHỎNG / KHÔNG KẾT NỐI':state.firmware?'FW'+state.firmware:'Chờ firmware');
 text('#position-value',pose?`${(pose.x/10).toFixed(1)} / ${(pose.y/10).toFixed(1)}`:'— / —');text('#heading-value',pose?(pose.yaw*180/Math.PI).toFixed(1)+'°':'—');
 text('#speed-value',state.drive?((state.drive[2]+state.drive[3])/2).toFixed(1):'—');
 text('#speed-target',state.drive?'mm/s · mục tiêu '+((state.drive[0]+state.drive[1])/2).toFixed(0):'mm/s · chờ mục tiêu');
 text('#scan-value',state.avoid[0]?`${state.avoid[2]} / ${state.avoid[3]}`:'— / —');
 text('#telemetry-age',lastPacketAt===null?'Chưa có dữ liệu':`Gói cuối ${((now-lastPacketAt)/1000).toFixed(1)} giây trước`);
 text('#packet-count',received.toLocaleString('vi-VN')+' gói đã nhận');text('#parse-errors',bad+' gói không hợp lệ');
 text('#map-tracking',!pose?'Chưa có vị trí từ xe':!state.isNavigation?'Giữ vị trí A* cuối · đang ở chế độ khác':sample.stale?'Dữ liệu vị trí đã cũ · giữ điểm cuối':state.atPartialEnd?'Đã hết đoạn tránh · chưa tới đích':(mode==='demo'?'Mô phỏng · ':'')+(PHASES[state.phase]||'Theo dõi xe'));
 const incoming=state.incoming;
 const waiting=connected()&&state.firmware>=55&&state.isNavigation&&incoming&&!state.route.length;
 routeRetry.tick(waiting?incoming.epoch:null,incoming?.points.size,now);
 text('#map-route-status',state.routeConflict?'Các gói đường không khớp; bấm ↻ để nhận lại.':state.route.length?`${mode==='demo'?'Đường mô phỏng':'Đường firmware'} #${state.routeEpoch} · ${state.route.length} điểm hiển thị`:state.routePreview?state.routePreview.label:incoming?`Đang nhận đường mới · ${incoming.points.size}/${incoming.total} điểm`:state.routeEpoch!==null?(state.avoidPlan?.[0]>=4&&state.avoidPlan[0]<=8?'Tuyến cũ hết hiệu lực · firmware không lập được đường mới':'Firmware chưa có đường hợp lệ'):state.firmware>0&&state.firmware<55?'Cần FW55 để nhận đường và tia ToF có thời điểm đo':'Đường nét đứt là tuyến tham khảo');
 let fresh=0;
 sample.rays.forEach((r,i)=>{const el=$('#tof-'+i),ok=r?.ready&&r.valid&&r.fresh;if(ok)fresh++;
  const card=tofCardReading(r);
  el.classList.toggle('invalid',card.error);el.classList.toggle('stale',!!r&&!r.fresh&&!card.error);
  el.querySelector('strong').innerHTML=card.value+'<small>mm</small>';
  el.querySelector('p').textContent=card.label;
 });
 text('#range-summary',fresh+'/4 số đo mới');status();
}
function animate(){const now=performance.now();view.draw(now);if(now-lastUiAt>200){renderUi(now);lastUiAt=now;}requestAnimationFrame(animate);}
setInterval(()=>text('#clock',new Date().toLocaleTimeString('vi-VN')),1000);
status();requestAnimationFrame(animate);
// A shareable, explicitly demo-only preview; never opens Web Serial.
if(location.hash==='#demo')$('#demo').onclick();
// Same for an illustrative survey map: no car data, nothing is sent.
if(location.hash==='#survey-sample'){$('#survey-sample').click();$('#survey-panel').scrollIntoView();}
