import {pidPacket,PID_STORAGE_KEY} from './pid.js';
import {NavLimitsPanel} from './nav-limits.js';
export class DriveSettings{
 constructor({connected,send}){
  Object.assign(this,{connected,send});this.id=Math.floor(Date.now()/1000)%900000;this.request=null;this.car=null;this.rev=0;this.haveLocal=false;
  this.inputs=Array.from({length:6},(_,i)=>document.querySelector('#gain-'+i));this.speed=document.querySelector('#drive-speed');
  this.status=document.querySelector('#drive-setting-status');
  try{const saved=JSON.parse(localStorage.getItem(PID_STORAGE_KEY)||'null');if(saved?.version===1){pidPacket(1,saved.values);this.fill(saved.values);this.haveLocal=true;this.status.textContent='Đã khôi phục thông số trình duyệt; bấm Gửi để áp dụng và chờ xe xác nhận.';}}catch{}
  this.inputs.concat(this.speed).forEach(el=>el.addEventListener('input',()=>{this.haveLocal=true;this.request=null;this.status.textContent='Đã sửa trên web, chưa gửi xuống xe.';}));
  document.querySelector('#drive-apply').onclick=()=>this.apply();
  document.querySelector('#drive-use-car').onclick=()=>{if(this.car){this.fill(this.car);this.haveLocal=false;this.status.textContent='Đang hiển thị thông số xe đã báo.';}else this.status.textContent='Chưa nhận được thông số từ xe.';};
  const host=document.querySelector('#limits-host');this.limits=new NavLimitsPanel({after:{after:el=>host.append(el)},connected,send,setStraight:value=>{this.speed.value=value;this.apply();}});
  this.timer=setInterval(()=>this.retry(),700);
 }
 fill(values){values.slice(0,6).forEach((v,i)=>this.inputs[i].value=String(v));this.speed.value=String(values[6]);}
 apply(){
  try{
   const values=this.inputs.concat(this.speed).map(el=>el.value.trim()===''?NaN:Number(el.value));pidPacket(1,values);
   if(values[6]>65535)throw Error('Tốc độ mục tiêu tối đa trên giao diện này là 65535 mm/s.');
   try{localStorage.setItem(PID_STORAGE_KEY,JSON.stringify({version:1,values,live:false}));}catch{}this.haveLocal=true;
   if(!this.connected())throw Error('Chưa kết nối xe thật; thông số mới được lưu trên trình duyệt.');
   if(!(this.rev>=35))throw Error('Chờ firmware xác nhận trước khi gửi thông số.');
   this.id=this.id%999999+1;const packet=pidPacket(this.id,values);
   this.request={id:this.id,packet,expected:packet.slice(1,-1).split(',').map(Number),tries:0};this.retry();
  }catch(e){this.request=null;this.status.textContent=e.message;}
 }
 retry(){
  if(!this.request)return;
  if(!this.connected()){this.request=null;this.status.textContent='Đã hủy gửi: không còn kết nối xe.';return;}
  if(this.request.tries++>=4){this.request=null;this.status.textContent='Chưa được xe xác nhận. Kiểm tra kết nối rồi gửi lại.';return;}
  this.send(this.request.packet);this.status.textContent='Đang gửi #'+this.request.id+' · chờ xe xác nhận…';
 }
 accept(frame){
  if(Number.isInteger(frame.motion_rev))this.rev=frame.motion_rev;
  this.limits.accept({...frame,ctrl_mode:frame.ctrl?.[0]??frame.ctrl_mode});
  if(Array.isArray(frame.nav_avoid))document.querySelector('#avoid-speed-warning').hidden=!frame.nav_avoid[0];
  const d=frame.pid;
  if(!Array.isArray(d)||d.length!==15||!d.every(Number.isFinite))return;
  const scale=frame.gain_scale||1000000;this.car=[...d.slice(1,7).map(x=>x/scale),d[7]];
  if(!this.haveLocal&&!this.request)this.fill(this.car);
  if(this.request&&d[0]===this.request.id){
   const same=this.request.expected.every((x,i)=>x===d[i]);
   this.status.textContent=same?`Xe đã áp dụng #${d[0]} · mục tiêu ${d[7]} mm/s.`:'Xe phản hồi thông số khác giá trị đã gửi; kiểm tra lại.';
   this.request=null;
  }
 }
}
