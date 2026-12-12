// Draws the survey run saved in the car's flash.
import {MAP,FIXED_OBSTACLES} from './nav-planner.js';
import {Retry} from './retry.js';
export const SURVEY_REV=138;
export const CHECK_BLOCKS=[[85,100],[125,85],[145,45],[145,15],[175,25]];
// Same sensor model as the firmware (obstacle_geometry.h): provisional.
export const ANGLES=[-1.00356432,-.2181661565,.2181661565,1.00356432];
export const FACE_MM=60;
const MAX_DRAWN_MM=650;
export function hitPoint(step,sensor){
 const [x,y,mrad]=step,range=step[3+sensor];
 if(!range||range>MAX_DRAWN_MM)return null;
 const a=mrad/1000+ANGLES[sensor],r=FACE_MM+range;
 return {x:x+r*Math.cos(a),y:y+r*Math.sin(a)};
}
// Collects frames in order; a frame with offset 0 starts a new copy.
export class SurveyStore{
 constructor(){this.reset();}
 reset(){this.count=null;this.steps=[];this.check=null;this.complete=false;}
 accept(survey){
  if(survey.offset===0){this.reset();this.count=survey.count;}
  if(survey.count!==this.count||survey.offset!==this.steps.length){this.reset();return false;}
  this.steps.push(...survey.steps);
  if(this.steps.length===this.count){this.complete=true;this.check=survey.check||null;}
  return true;
 }
}
// Illustration for when no car data exists: ideal readings along a drawn route.
export function sampleSurvey(){
 const route=[[180,-60],[187.5,245],[150,300],[142.5,412.5],[557.5,890],[618,910],[972,803],[1315,635],[1282,479],[1282,340],[1345,290],[1540,290],[1587,232],[1587,-180]];
 const cast=(x,y,a)=>{
  const c=Math.cos(a)||1e-9,s=Math.sin(a)||1e-9;let best=Infinity;
  for(const [bx,by] of FIXED_OBSTACLES){
   const u=[(bx*10-50-x)/c,(bx*10+50-x)/c],v=[(by*10-50-y)/s,(by*10+50-y)/s];
   const near=Math.max(Math.min(...u),Math.min(...v)),far=Math.min(Math.max(...u),Math.max(...v));
   if(near<=far&&near>0&&near<best)best=near;
  }
  return best;
 };
 const steps=[];let carry=0;
 for(let i=1;i<route.length;i++){
  const [ax,ay]=route[i-1],[bx,by]=route[i],d=Math.hypot(bx-ax,by-ay),heading=Math.atan2(by-ay,bx-ax);
  for(;carry<d;carry+=62){
   const x=ax+(bx-ax)*carry/d,y=ay+(by-ay)*carry/d;
   steps.push([Math.round(x),Math.round(y),Math.round(heading*1000),...ANGLES.map(offset=>{
    const a=heading+offset,r=cast(x+FACE_MM*Math.cos(a),y+FACE_MM*Math.sin(a),a);
    return r>=30&&r<=MAX_DRAWN_MM?Math.round(r):0;
   })]);
  }
  carry-=d;
 }
 return steps.slice(0,64);
}
export class SurveyPanel{
 constructor(host,{connected,send,notify,colors}){
  this.store=new SurveyStore();this.connected=connected;this.colors=colors;this.sample=false;
  host.innerHTML=`<div class="panel-heading"><div><span class="eyebrow">LƯỢT QUÉT · LƯU TRONG FLASH</span><h2>Bản đồ đã quét <span class="source-tag" id="survey-source">CHƯA CÓ</span></h2></div><div class="map-tools"><button class="button small secondary" id="survey-sample">Xem mẫu mô phỏng</button><button class="button small primary" id="survey-load">Tải từ xe</button></div></div><div class="map-stage survey-stage"><canvas id="survey-canvas" aria-label="Đường đi và các điểm ToF của lượt quét"></canvas></div><p class="map-note" id="survey-status" role="status">Chạy lượt quét tới đích, dừng xe rồi bấm Tải từ xe.</p><table class="survey-table" hidden><thead><tr><th>Khối (cm)</th><th>Lệch X (mm)</th><th>Lần đo X</th><th>Lệch Y (mm)</th><th>Lần đo Y</th></tr></thead><tbody></tbody></table><p class="map-note">Đường đen: vị trí xe ước lượng từ encoder/IMU. Chấm màu: điểm ToF theo từng cảm biến. Sai số gồm cả vị trí xe và cảm biến; xe chưa dùng bảng này để sửa đường.</p>`;
  const q=s=>host.querySelector(s);this.canvas=q('#survey-canvas');this.status=q('#survey-status');this.source=q('#survey-source');this.table=q('table');this.rows=q('tbody');
  // The answer can be lost on the link, or the request overtaken by another one.
  this.asked=0;
  this.retry=new Retry({send:()=>{this.store.reset();send('!');}});
  this.timer=setInterval(()=>{
   if(!this.asked)return;
   if(!connected()){this.asked=0;this.retry.stop();return;}
   const done=this.store.complete;
   if(this.retry.tick(done?null:this.asked,this.store.steps.length,Date.now())){
    this.asked=0;this.retry.stop();
    this.status.textContent=`Không nhận đủ bản quét (${this.store.steps.length} bước). Kiểm tra xe đã dừng, Bluetooth còn kết nối, rồi bấm lại.`;
   }else if(done){this.asked=0;this.retry.stop();}
   else if(this.retry.tries)this.status.textContent=`Đang xin lại bản quét, lần ${this.retry.tries}/${this.retry.limit}…`;
  },500);
  this.timer.unref?.();
  const load=()=>{
   if(!connected()){notify('Kết nối xe trước khi tải bản quét.');return;}
   if(!(this.revision>=SURVEY_REV)){notify(`Tải bản quét cần firmware FW${SURVEY_REV}.`);return;}
   this.store.reset();this.sample=false;this.status.textContent='Đang yêu cầu xe gửi bản quét… Xe phải đang dừng.';send('!');
   this.asked=Date.now();this.retry.stop();
   host.scrollIntoView({behavior:'smooth'});
  };
  q('#survey-load').onclick=load;
  // The same request from the main map's toolbar, which is on screen without scrolling.
  const top=host.ownerDocument.querySelector('#survey-load-top');if(top)top.onclick=load;
  q('#survey-sample').onclick=()=>{
   const steps=sampleSurvey();this.asked=0;this.sample=true;this.store.accept({count:steps.length,offset:0,steps});this.show();
  };
  new ResizeObserver(()=>this.draw()).observe(this.canvas);
 }
 accept(frame){
  if(Number.isInteger(frame.motion_rev))this.revision=frame.motion_rev;
  if(!frame.survey)return;
  this.sample=false;
  if(!this.store.accept(frame.survey)){this.status.textContent='Gói bản quét bị thiếu; bấm Tải từ xe lần nữa.';this.draw();return;}
  this.show();
 }
 show(){
  const s=this.store;
  this.source.textContent=this.sample?'MÔ PHỎNG':s.count?'DỮ LIỆU XE':'CHƯA CÓ';
  this.status.textContent=!s.complete?`Đang nhận ${s.steps.length}/${s.count} bước…`:
   this.sample?`Mẫu minh họa ${s.count} bước, số đo lý tưởng. Không phải dữ liệu từ xe.`:
   s.count?`Đã nhận đủ ${s.count} bước từ flash của xe.`:'Xe chưa lưu bản quét nào: lượt quét phải chạy tới đích.';
  this.table.hidden=!s.check;
  this.rows.innerHTML=(s.check||[]).map(([nx,ny,dx,dy],i)=>`<tr><td>(${CHECK_BLOCKS[i].join(', ')})</td><td>${nx?dx:'—'}</td><td>${nx}</td><td>${ny?dy:'—'}</td><td>${ny}</td></tr>`).join('');
  this.draw();
 }
 draw(){
  const box=this.canvas.getBoundingClientRect();if(!box.width)return;
  const ratio=window.devicePixelRatio||1,pad=10,scale=(box.width-2*pad)/MAP.width,height=(MAP.height+260)*scale+2*pad;
  this.canvas.style.height=height+'px';this.canvas.width=Math.round(box.width*ratio);this.canvas.height=Math.round(height*ratio);
  const g=this.canvas.getContext('2d');g.setTransform(ratio,0,0,ratio,0,0);g.clearRect(0,0,box.width,height);
  const X=x=>pad+x*scale,Y=y=>pad+(MAP.height-y)*scale;
  g.strokeStyle='#d5dde8';g.strokeRect(X(0),Y(MAP.height),MAP.width*scale,MAP.height*scale);
  g.fillStyle='#a39483';g.fillRect(X(600),Y(600),600*scale,600*scale);
  for(const [x,y] of FIXED_OBSTACLES){
   g.fillStyle=CHECK_BLOCKS.some(b=>b[0]===x&&b[1]===y)?'#078a7f':'#354d60';
   g.fillRect(X(x*10-50),Y(y*10+50),100*scale,100*scale);
  }
  const steps=this.store.steps;if(!steps.length)return;
  for(const step of steps)for(let i=0;i<4;i++){
   const p=hitPoint(step,i);if(!p)continue;
   g.fillStyle=this.colors[i];g.beginPath();g.arc(X(p.x),Y(p.y),2.5,0,2*Math.PI);g.fill();
  }
  g.strokeStyle='#1d2c42';g.lineWidth=2;g.beginPath();
  steps.forEach(([x,y],i)=>i?g.lineTo(X(x),Y(y)):g.moveTo(X(x),Y(y)));g.stroke();g.lineWidth=1;
  g.fillStyle='#1d2c42';for(const [x,y] of steps){g.beginPath();g.arc(X(x),Y(y),2,0,2*Math.PI);g.fill();}
 }
}
