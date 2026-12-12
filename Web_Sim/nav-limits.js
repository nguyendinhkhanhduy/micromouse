export const NAV_LIMITS_STORAGE='team15.navlimits.v1';
export const NAV_LIMITS_RANGE={straight:[50,65535],curve:[30,65535],accel:[50,1500]};
// curve 0 asks the car for automatic curve speed. Older firmware ignores such a packet.
export const AUTO_CURVE_REV=105;
export function limitsPacket(id,curve,accel){
 const ok=(v,[lo,hi])=>Number.isInteger(v)&&v>=lo&&v<=hi;
 if(!Number.isInteger(id)||id<1||id>999999||(curve!==0&&!ok(curve,NAV_LIMITS_RANGE.curve))||!ok(accel,NAV_LIMITS_RANGE.accel))throw Error('Cua 0 hoặc 30–65535 mm/s, gia tốc 50–1500 mm/s².');
 return `^${id},${curve},${accel};`;
}
// Curve speed / acceleration limits for A* tests.
export class NavLimitsPanel{
 constructor({after,connected,send,setStraight}){
  Object.assign(this,{connected,send,setStraight});this.id=Math.floor(Date.now()/1000)%900000;this.request=null;this.rev=null;this.busy=false;
  const section=document.createElement('section');section.className='panel';
  section.innerHTML='<div class="panel-head"><div><span class="eyebrow">A* · TỐC ĐỘ TỐI ĐA</span><h2>Chỉnh tốc độ để thử</h2></div></div><p>Dừng xe, chỉnh, bấm Gửi và chờ xe xác nhận; áp dụng từ lượt A* kế tiếp. Reset xe thì về mặc định. Tăng từng nấc nhỏ: cua quá nhanh xe sẽ trôi và dừng lỗi ở lệch 5 mm.</p><div class="pid-actions"><label>Thẳng tối đa <input id="lim-straight" type="number" min="50" max="65535" step="10" value="700"> mm/s</label><label>Cua tối đa <input id="lim-curve" type="number" min="0" max="65535" step="5" value="150"> mm/s (65535 = theo tốc độ thẳng, FW129; 0 = tự động theo độ cong, từ FW105)</label><label>Gia tốc và phanh <input id="lim-accel" type="number" min="50" max="1500" step="50" value="600"> mm/s²</label></div><div class="pid-actions"><button id="lim-apply" type="button">Gửi xuống xe</button><button id="lim-safe" type="button">Chậm (100/350)</button><button id="lim-default" type="button">Mặc định (150/600)</button><button id="lim-auto" type="button">Cua tự động (0/600)</button><button id="lim-fast" type="button">Nhanh (180/1000)</button><button id="lim-burst" type="button">Bứt tốc (200/1500)</button></div><p id="lim-status" role="status">Chờ xe báo FW47.</p>';
  after.after(section);this.section=section;
  const $=k=>section.querySelector('#lim-'+k);
  $('apply').onclick=()=>this.apply();
  for(const [k,c,a] of [['safe',100,350],['default',150,600],['auto',0,600],['fast',180,1000],['burst',200,1500]])$(k).onclick=()=>{
   const full=this.rev>=109&&(k==='default'||k==='burst');
   if(full)$('straight').value=this.rev>=129?65535:this.rev>=122?2000:1500;
   $('curve').value=full?(this.rev>=129?65535:this.rev>=122?1500:this.rev>=121?1000:500):c;$('accel').value=full?1500:a;this.apply();
  };
  try{const v=JSON.parse(globalThis.localStorage?.getItem(NAV_LIMITS_STORAGE)||'null');if(v){limitsPacket(1,v.curve,v.accel);if(v.straight>=50&&v.straight<=65535)$('straight').value=v.straight;$('curve').value=v.curve;$('accel').value=v.accel;}}catch{}
  this.timer=setInterval(()=>this.retry(),600);
 }
 status(text){this.section.querySelector('#lim-status').textContent=text;}
 apply(){
  const n=k=>{const v=this.section.querySelector('#lim-'+k).value;return String(v).trim()===''?NaN:Number(v);};
  try{
   if(!this.connected())throw Error('Kết nối Bluetooth trước khi gửi.');
   if(!(this.rev>=47))throw Error('Cần FW47. Nạp lại rồi chờ xe báo phiên bản.');
   if(this.busy)throw Error('Xe đang chạy A*; dừng xe rồi gửi.');
   const straight=n('straight'),curve=n('curve'),accel=n('accel');
   if(curve===0&&!(this.rev>=AUTO_CURVE_REV))throw Error('Cua tự động cần FW'+AUTO_CURVE_REV+' trở lên.');
   if(curve===65535&&!(this.rev>=129))throw Error('Cua theo tốc độ thẳng cần FW129.');
   if(!Number.isInteger(straight)||straight<50||straight>65535)throw Error('Tốc độ thẳng phải là số nguyên 50–65535 mm/s.');
   this.id=this.id%999999+1;
   this.request={packet:limitsPacket(this.id,curve,accel),id:this.id,curve,accel,tries:0};
   try{globalThis.localStorage?.setItem(NAV_LIMITS_STORAGE,JSON.stringify({straight,curve,accel}));}catch{}
   this.status('Đang gửi, chờ xe xác nhận…');this.retry();
   this.pendingStraight=straight;
  }catch(e){this.request=null;this.status(e.message);}
 }
 retry(){
  if(!this.request)return;
  if(!this.connected()||this.busy){this.request=null;this.status('Đã hủy gửi: mất kết nối hoặc xe đang chạy.');return;}
  if(this.request.tries++>=6){this.request=null;this.status('Xe chưa xác nhận. Kiểm tra kết nối rồi gửi lại.');return;}
  this.send(this.request.packet);
 }
 accept(frame){
  if(Number.isInteger(frame.motion_rev)){
   // A setting of 0 saved for newer firmware is shown as the fixed default on older firmware.
   const input=this.section.querySelector('#lim-curve');
   if(this.rev===null&&frame.motion_rev<AUTO_CURVE_REV&&Number(input.value)===0)input.value=150;
   this.rev=frame.motion_rev;
   this.section.querySelector('#lim-default').textContent=this.rev>=109?'Mặc định (toàn sân)':'Mặc định (150/600)';
   this.section.querySelector('#lim-burst').textContent=this.rev>=109?'Bứt tốc toàn sân':'Bứt tốc (200/1500)';
  }
  if(Number.isInteger(frame.ctrl_mode))this.busy=frame.ctrl_mode===2;
  const d=frame.nav_limits;
  if(!Array.isArray(d)||d.length!==3||!d.every(Number.isInteger))return;
  if(this.request&&d[0]===this.request.id&&d[1]===this.request.curve&&d[2]===this.request.accel){this.request=null;this.setStraight?.(this.pendingStraight);}
  const curve=this.rev>=129&&d[1]===65535?'theo tốc độ thẳng':this.rev>=109&&d[1]===(this.rev>=129?65535:this.rev>=122?1500:this.rev>=121?1000:500)&&d[2]===1500?'nhanh theo bán kính':d[1]===0?'tự động theo độ cong':d[1]+' mm/s';
  if(!this.request)this.status(`Xe xác nhận: cua ${curve}, gia tốc/phanh ${d[2]} mm/s². Tốc độ thẳng xem ở ô mục tiêu PID.`);
 }
}
