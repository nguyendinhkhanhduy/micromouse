import {MAP,TERMINALS,ROUTE_GUIDES,GridPlanner,reachableEndpoint,connectCell,buildRejoin,buildSmoothPath,planRejoin,NavigationSimulation,RECTANGLES} from './nav-planner.js';
export const SENSOR_ANGLES=[-57.5,-12.5,12.5,57.5].map(x=>x*Math.PI/180);
const SENSOR_FACE_MM=60; // optical face along its own ray, as in the firmware
export const SENSOR_COLORS=['#e8a344','#e47186','#22a6a5','#8877d5'];
export const PHASES=['Chờ điều khiển','Hiệu chuẩn · giữ xe yên','Đang bám đường','Đã đến đích','Đã dừng lỗi','Chờ đứng yên để quét','Đang quét ToF','Đang tìm lại đường'];
export const AVOID_STAGES=['','Đã dừng, đang đo xác nhận vật','Mẫu đầu là nhiễu · chạy tiếp','Đang tìm đường tránh','Đã dừng: vị trí xe không đủ khoảng hở 78 mm','Đã dừng: không có đoạn nối an toàn từ xe vào lưới','Đã dừng: mọi điểm nhập lại đều bị chặn','Đã dừng: hành lang bị cắt, không có đường trên lưới','Đã dừng: có đường lưới nhưng không bo cong được','Đã tạo đường vòng, nhập lại tuyến','Đã tạo đường vòng tới thẳng đích','Vật không cắt tuyến còn lại · giữ tuyến','Đã dừng: không xác nhận được vật (cảm biến lỗi hoặc mâu thuẫn)','Đã dừng: ToF báo nhiễu liên tục, kiểm tra cảm biến','Đã dừng: cảm biến báo vật xoay theo xe (sàn hoặc thân xe)','Đang đi theo đoạn A* tới điểm cuối có thể tới','Đã dừng ở cuối đoạn A* · chưa đến đích','Đã dừng khẩn: có bề mặt thứ hai khác khối đã khóa khi bề mặt đầu chưa kiểm chứng','Đã dừng: cần lùi nhưng hành lang phía sau không cho phép','Đã dừng: đã dùng hết số lần lùi cho phép','Đang lùi (tối đa 60 mm) để lấy chỗ','Đã lùi · chờ bánh đứng yên rồi tìm lại đường','Đang tìm đường: bề mặt khác khối đã khóa được thêm vào bản đồ, chưa kiểm chứng','Đang đứng yên chờ bề mặt khác khối biến mất (tối đa 2 s) · thoáng thì chạy tiếp tuyến cũ'];
/* two random blocks, one of spots 1/2 and one of spots 3/4. spots = [taken, empty, blocks]; bit k = spot k+1. */
export function spotSummary(spots){
 if(!Array.isArray(spots)||spots.length!==3)return '';
 const [taken,empty,blocks]=spots,list=m=>[0,1,2,3].filter(k=>m&(1<<k)).map(k=>k+1).join(', ');
 if(!taken&&!blocks)return 'Vật ngẫu nhiên: chưa thấy vật nào ở 4 vị trí.';
 return 'Vật ngẫu nhiên: '+blocks+'/2 vật đã ghi'+(taken?' · có vật ở vị trí '+list(taken):'')+(empty?' · trống: '+list(empty):'')+
  (blocks>(taken?[0,1,2,3].filter(k=>taken&(1<<k)).length:0)?' · có vật ngoài 4 vị trí':'');
}
export function avoidSummary(plan,phase){
 if(!plan||!plan[0])return '';
 const start=['','ô đầu trống','ô đầu bị chặn, nối ô lân cận','ô đầu bị chặn'][plan[1]]||'';
 const retrying=phase===7&&[4,5,7,8,16,18,19].includes(plan[0]);
 const stage=retrying?'Đang thử lại đường tới đích':plan[0]===15&&plan[2]===0?'Đang chạy đoạn né và kiểm tra lối ra đích':AVOID_STAGES[plan[0]];
 return stage+(start&&plan[0]>2?' · '+start:'')+
  (plan[2]?` · điểm nhập thử ${plan[2]} (chặn ${plan[3]}, không có đường ${plan[4]}, không bo được ${plan[5]})`:'')+
  (plan[0]===9||plan[0]===10?` · nhập lại X ${(plan[6]/10).toFixed(1)} / Y ${(plan[7]/10).toFixed(1)} cm`:'');
}
export const RANGE_REASONS={1:'Độ bất định cao',2:'Tín hiệu không đạt ngưỡng',3:'Ngoài giới hạn đo gần',4:'Lỗi pha phép đo',5:'Lỗi cảm biến',255:'Chưa có số đo'};
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
export function tofCardReading(r){
 if(!r)return {value:'—',label:'Chưa có dữ liệu',error:false};
 if(!r.ready){
  let label='Cảm biến chưa sẵn sàng';
  if(r.status>=225&&r.status<=232)label='Lỗi khởi tạo ToF · bước '+(r.status-224);
  else if(r.status>=128&&r.status<224){
   const reason=['Giao dịch I²C quá hạn','Lỗi truyền I²C','Phép đo quá hạn','Bus I²C bận','Không bắt đầu được giao dịch I²C','Thiếu ACK trên I²C'];
   label=reason[(r.status-128)>>4]+' · bước đo '+(r.status&15);
  }
  else if(r.initStatus<0)label='Lỗi khởi tạo · mã ST '+r.initStatus;
  else if(r.status===255&&r.sample>0)label='Cảm biến bị ngắt khi đang đo';
  else if(r.sample===0)label='Chưa sẵn sàng · chưa có lần đo';
  return {value:'—',label,error:true};
 }
 if(r.sample===0||(!r.valid&&r.status===0))
  return {value:'—',label:'Chờ phép đo mới',error:false};
 if(!r.valid)return {value:'—',label:(RANGE_REASONS[r.status]||'Số đo không hợp lệ')+' · mã '+r.status,error:true};
 const seconds=(r.age/1000).toFixed(1);
 if(!r.fresh)return {value:r.mm,label:(r.boardMs===undefined?'Lần nhận cuối':'Lần đo cuối')+' '+seconds+' giây trước',error:false};
 return {value:r.mm,label:r.boardMs===undefined?'Chưa có mốc đo để vẽ tia':'Đo '+seconds+' giây trước',error:false};
}
export const SCAN_MAX_MM=1000,SCAN_KEEP=1500;
export function referenceRoute(){
 const grid=new GridPlanner(),raw=grid.plan({x:Math.floor(TERMINALS.start.x/MAP.cell),y:5},{x:51,y:5});
 return buildSmoothPath(grid,raw.path,{guidePoints:ROUTE_GUIDES}).points||[];
}
// The live frames report hit centres, not the MCU's complete occupancy grid.
const HIT_PATCH_MM=50;
export function previewDetour(pose,obstacles){
 const planner=new GridPlanner(),cell=MAP.cell;
 for(const hit of obstacles){
  const r=hit.radiusMm??HIT_PATCH_MM,center=hit.center??hit;
  for(let y=Math.floor((center.y-r)/cell);y<=Math.floor((center.y+r)/cell);++y)
   for(let x=Math.floor((center.x-r)/cell);x<=Math.floor((center.x+r)/cell);++x){
    const dx=Math.max(x*cell-center.x,center.x-(x+1)*cell,0),dy=Math.max(y*cell-center.y,center.y-(y+1)*cell,0);
    if(dx*dx+dy*dy<=r*r)planner.setDynamic(x,y);
   }
 }
 if(obstacles.length&&obstacles.every(h=>(h.radiusMm??HIT_PATCH_MM)>=50))
  planner.modelCircles=obstacles.map(h=>({...(h.center??h),radiusMm:h.radiusMm??HIT_PATCH_MM}));
 const empty={points:[],label:'A* tham khảo · không có đoạn đi đủ khoảng hở'};
 // The same decision the firmware takes after a confirmed obstacle.
 const plan=planRejoin(planner,{x:pose.x,y:pose.y},null);
 if(plan.status==='OK'&&plan.smooth?.points?.length>1){
  const ok=plan.smooth.points.slice(1).every((p,i)=>planner.canSegment(plan.smooth.points[i],p));
  const points=plan.smooth.points.map(q=>({...q}));
  if(plan.stage!==15&&Math.abs(points.at(-1).y-TERMINALS.goal.y)<1e-6)points.at(-1).y=TERMINALS.goal.y; // float dust of the last sample
  if(ok&&plan.escape)return {points,label:'Đoạn né tham khảo · kiểm tra lối ra khi xe chạy'};
  if(ok)return {points,label:'Đường bo A* tham khảo'+(plan.stage===15?' một phần · lối tới đích bị chặn':' tới đích')};
 }
 const start=connectCell(planner,pose);
 if(!start)return empty;
 const {cell:best,reachesGoal,point}=reachableEndpoint(planner,start);
 const path=planner.plan(start.cell,best).path;
 if(!path.length)return empty;
 const points=[{x:pose.x,y:pose.y},...path.map(c=>({x:(c.x+.5)*MAP.cell,y:(c.y+.5)*MAP.cell}))];
 if(reachesGoal)points.push(point);
 const smooth=buildRejoin(planner,path,pose,points.at(-1),ROUTE_GUIDES.length);
 const curve=smooth.status==='OK' && smooth.points.slice(1).every((p,i)=>planner.canSegment(smooth.points[i],p));
 const route=curve?smooth.points:points;
 if(route.length<2||!route.slice(1).every((p,i)=>planner.canSegment(route[i],p)))return empty;
 return {points:route,label:(curve?'Đường bo A*':'Đường lưới A*')+
  (reachesGoal?' tham khảo tới đích':' tham khảo một phần · lối tới đích bị chặn')};
}
function poseBetween(a,b,t){return {x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t,yaw:wrap(a.yaw+wrap(b.yaw-a.yaw)*t)};}
export class LiveState{
 constructor(){this.reference=referenceRoute();this.reset();}
 reset(){this.preview=null;this.previewKey=null;this.mode='offline';this.lastMs=null;this.lastAt=null;this.pose=null;this.poses=[];this.trail=[];this.rays=Array(4).fill(null);this.drive=null;this.phase=0;this.error=0;this.avoid=[0,0,0,0];this.route=[];this.routeEpoch=null;this.incoming=null;this.runId=null;this.firmware=0;this.routeConflict=false;this.isNavigation=false;this.demoObstacles=[];this.avoidPlan=null;this.obstacles=[];this.scan=[];}
 setMode(mode){if(!['offline','serial','demo'].includes(mode))throw Error('Nguồn dữ liệu không hợp lệ');this.mode=mode;}
 get atPartialEnd(){return this.isNavigation&&this.phase===4&&this.error===1&&this.avoidPlan?.[0]===16;}
 get routePreview(){
  if(this.mode!=='serial'||!this.pose||this.phase!==4||!this.avoid[0]||this.route.length||
     this.incoming||!(this.avoidPlan?.[0]>=4&&this.avoidPlan[0]<=8))return null;
  const key=JSON.stringify([this.runId,this.routeEpoch,this.pose.x,this.pose.y,this.obstacles]);
  if(this.previewKey!==key){
   this.preview=previewDetour(this.pose,this.obstacles);
   this.previewKey=key;
  }
  return this.preview;
 }
 clearTrail(){this.trail=[];this.scan=[];}
 // Real returns kept for the whole run, placed like the firmware does.
 addScanPoint(sensor,ray){
  if(!ray.origin||!ray.ready||!ray.valid||ray.status!==0||ray.mm<30||ray.mm>SCAN_MAX_MM)return;
  const angle=ray.origin.yaw+SENSOR_ANGLES[sensor],reach=(this.mode==='demo'||this.firmware>=65?SENSOR_FACE_MM:0)+ray.mm;
  this.scan.push({sensor,x:ray.origin.x+reach*Math.cos(angle),y:ray.origin.y+reach*Math.sin(angle)});
  if(this.scan.length>SCAN_KEEP)this.scan.shift();
 }
 restartRoute(){this.route=[];this.routeConflict=false;this.incoming=this.incoming?{epoch:this.incoming.epoch,total:this.incoming.total,points:new Map()}:null;}
 receive(frame,at=performance.now()){
  if(!Number.isFinite(frame.ms))return;
  const stamp=frame.ms>>>0;
  if(this.lastMs!==null&&stamp<this.lastMs&&this.lastMs-stamp<0x80000000){const mode=this.mode;this.reset();this.mode=mode;}
  this.lastMs=stamp;this.lastAt=at;
  if(Number.isInteger(frame.motion_rev))this.firmware=frame.motion_rev;
  if(frame.nav_route){this.receiveRoute(frame.nav_route);return;}
  if(frame.pwm_tof===1)this.isNavigation=false;
  const nav=frame.nav,ctrl=frame.ctrl;
  if(Array.isArray(ctrl))this.isNavigation=ctrl[0]===2;
  else if(Number.isInteger(frame.ctrl_mode))this.isNavigation=frame.ctrl_mode===2;
  if(Array.isArray(frame.route_info)&&frame.route_info.length===3){
   const [epoch,total,run]=frame.route_info;
   if(LiveState.isOlder(epoch,this.routeEpoch)){
    // A late status frame must not bring back an old route; run and obstacle data still apply.
   }else if(epoch!==this.routeEpoch){this.routeEpoch=epoch;this.route=[];this.incoming={epoch,total,points:new Map()};this.routeConflict=false;}
   if(total===0&&epoch===this.routeEpoch){this.route=[];this.incoming=null;}
   if(this.runId!==null&&this.runId!==run){this.scan=[];this.trail=[];this.poses=[];this.obstacles=[];this.avoidPlan=null;}
   this.runId=run;
  }
  if(Array.isArray(frame.nav_avoid)&&frame.nav_avoid.length===4)this.avoid=frame.nav_avoid;
  if(Array.isArray(frame.avoid_plan)&&frame.avoid_plan.length===8)this.avoidPlan=frame.avoid_plan;
  // Confirmed obstacles only (1 planning, 2 detour, 3/4 rejected, 5 route kept).
  const diag=frame.avoid_diag;
  if(Array.isArray(diag)&&diag.length===8&&diag.every(Number.isFinite)&&diag[0]>=1&&diag[0]<=5&&
     !this.obstacles.some(o=>o.x===diag[2]&&o.y===diag[3])){
   this.obstacles.push({x:diag[2],y:diag[3],radiusMm:this.firmware>=127?HIT_PATCH_MM:10});
   if(this.obstacles.length>3)this.obstacles.shift();
  }
  if(Array.isArray(frame.drive)&&frame.drive.length===4)this.drive=frame.drive.map(x=>x/10);
  else if(Array.isArray(frame.nav_drive)&&frame.nav_drive.length===14)this.drive=frame.nav_drive.slice(2,6).map(x=>x/10);
  else if(Array.isArray(frame.pid)&&frame.pid.length===15&&!this.isNavigation)this.drive=[frame.pid[7],frame.pid[7],frame.pid[8]/10,frame.pid[9]/10];
  if(this.isNavigation&&Array.isArray(nav)&&nav.length===8&&nav.every(Number.isFinite)&&nav[0]>0){
   if(nav[0]===1&&this.phase!==1){this.scan=[];this.trail=[];this.poses=[];this.obstacles=[];this.avoidPlan=null;}
   this.phase=nav[0];this.error=nav[1];
   const pose={x:nav[2],y:nav[3],yaw:wrap(nav[4]*Math.PI/1800),ms:stamp,at};
   if(Number.isFinite(pose.x)&&Number.isFinite(pose.y)&&pose.x>=-100&&pose.x<=MAP.width+100&&pose.y>=-400&&pose.y<=MAP.height+100){
    const previous=this.poses.at(-1);
    if(previous&&Math.hypot(pose.x-previous.x,pose.y-previous.y)>Math.max(2000,Math.abs(this.drive?.[2]||0),Math.abs(this.drive?.[3]||0))*((stamp-previous.ms)>>>0)/1000+100)this.trail.push(null);
    this.pose=pose;this.poses.push(pose);this.poses=this.poses.filter(p=>at-p.at<15000).slice(-80);
    const last=this.trail.at(-1);if(!last||Math.hypot(last.x-pose.x,last.y-pose.y)>1)this.trail.push({x:pose.x,y:pose.y});
    if(this.trail.length>2500)this.trail.splice(0,this.trail.length-2500);
   }
  }
  if(Array.isArray(frame.vl_live)&&frame.vl_live.length===4){
   frame.vl_live.forEach((r,i)=>{
    if(!Array.isArray(r)||r.length!==6||!r.every(Number.isFinite))return;
    if(this.rays[i]?.sample===r[5]&&this.rays[i]?.boardMs!==undefined&&(!frame.pwm_tof||!this.rays[i].origin)){
     // Validity can be cleared before the next measurement finishes.
     Object.assign(this.rays[i],{ready:!!r[0],valid:!!r[1]&&r[5]>0,status:r[3],age:r[4],at});return;
    }
    const age=r[4],measurementMs=(stamp-age)>>>0,origin=this.isNavigation?(this.poseAt(measurementMs)||this.pose):null;
    const initStatus=!r[0]&&r[5]===0?this.rays[i]?.initStatus:undefined;
    this.rays[i]={ready:!!r[0],valid:!!r[1]&&r[5]>0,mm:r[2],status:r[3],initStatus,age,at,sample:r[5],origin:origin?{...origin}:null,boardMs:measurementMs};
    if(r[5]>0)this.addScanPoint(i,this.rays[i]);
   });
  }else if(Array.isArray(frame.vl)&&frame.vl.length===4){
   /* Old frames have neither a sample timestamp nor its pose. */
   frame.vl.forEach((r,i)=>{this.rays[i]={ready:!!r[0],valid:!!r[1],mm:r[2],initStatus:r[3],status:r[4],age:0,at,sample:null,origin:null};});
  }
 }
 poseAt(ms){
  let before=null,after=null;
  for(const p of this.poses){const delta=(p.ms-ms)|0;if(delta<=0)before=p;if(delta>=0){after=p;break;}}
  if(before&&after){const span=(after.ms-before.ms)>>>0;return poseBetween(before,after,span?((ms-before.ms)>>>0)/span:0);}
  return before||after||null;
 }
 // Epochs only grow (uint32 counter).
 static isOlder(epoch,current){return current!==null&&((epoch-current)|0)<0;}
 receiveRoute(route){
  if(LiveState.isOlder(route.epoch,this.routeEpoch))return;
  if(route.epoch!==this.routeEpoch){this.routeEpoch=route.epoch;this.route=[];this.incoming={epoch:route.epoch,total:route.total,points:new Map()};this.routeConflict=false;}
  if(!this.incoming||this.incoming.total!==route.total)this.incoming={epoch:route.epoch,total:route.total,points:new Map()};
  route.points.forEach((point,i)=>{const key=route.offset+i,old=this.incoming.points.get(key);if(old&&(old.x!==point[0]||old.y!==point[1]))this.routeConflict=true;this.incoming.points.set(key,{x:point[0],y:point[1]});});
  if(this.routeConflict){this.route=[];return;}
  if(this.incoming.points.size===route.total)this.route=Array.from({length:route.total},(_,i)=>this.incoming.points.get(i));
 }
 // Continuous run of points from offset 0; a gap ends it, so no chord is drawn across missing points.
 get routePrefix(){
  if(this.routeConflict||!this.incoming)return [];
  const points=this.incoming.points,prefix=[];
  for(let i=0;points.has(i);++i)prefix.push(points.get(i));
  return prefix;
 }
 sample(now=performance.now()){
  const stale=this.mode==='offline'||!this.isNavigation||!this.pose||now-this.pose.at>2000;
  const pose=this.pose; // the latest reported position, not a delayed interpolation
  return {pose,stale,age:this.lastAt===null?null:now-this.lastAt,rays:this.rays.map((r,i)=>{
   if(!r)return null;const age=r.age+Math.max(0,now-r.at),fresh=age<=(r.sample===null&&!this.isNavigation?4500:2000);
   const drawable=this.mode!=='offline'&&fresh&&r.ready&&r.valid&&r.origin&&r.mm>=30&&r.mm<=2000;
   const angle=r.origin?r.origin.yaw+SENSOR_ANGLES[i]:null;
   // measures ranges from an optical face estimated 60 mm along its ray.
   const origin=r.origin&&(this.mode==='demo'||this.firmware>=65)
    ? {...r.origin,x:r.origin.x+SENSOR_FACE_MM*Math.cos(angle),y:r.origin.y+SENSOR_FACE_MM*Math.sin(angle)}
    : r.origin;
   return {...r,age,fresh,drawable,origin,angle};
  })};
 }
}
export class DemoRun{
 constructor(){this.sim=new NavigationSimulation();this.ms=0;this.scan=0;this.sample=0;this.lastRevision=0;}
 addObstacle(){this.sim.obstacleOnRoute();}
 packets(){
  this.ms+=100;this.sim.step();const sim=this.sim,points=sim.smooth?.points||[];
  const p=points[Math.min(sim.curveCursor,points.length-1)],yaw=p?.heading??Math.PI/2;
  const packets=[],revision=sim.revision;
  const count=Math.min(65,points.length),display=Array.from({length:count},(_,i)=>points[Math.round(i*(points.length-1)/(count-1))]);
  if(revision!==this.lastRevision){for(let offset=0;offset<count;offset+=8)packets.push({v:1,ms:this.ms,nav_route:{epoch:revision,total:count,offset,points:display.slice(offset,offset+8).map(p=>[Math.round(p.x),Math.round(p.y)])}});this.lastRevision=revision;}
  const ranges=SENSOR_ANGLES.map(a=>{
   const angle=yaw+a,dx=Math.cos(angle),dy=Math.sin(angle);
   const faceX=sim.position.x+SENSOR_FACE_MM*dx,faceY=sim.position.y+SENSOR_FACE_MM*dy;
   let range=1200;
   for(let r=30;r<1200;r+=3){const x=faceX+r*dx,y=faceY+r*dy;
    if(RECTANGLES.some(([x0,y0,x1,y1])=>x>=x0&&x<=x1&&y>=y0&&y<=y1)||[...sim.planner.dynamic].some(i=>x>=i%72*25&&x<=(i%72+1)*25&&y>=Math.floor(i/72)*25&&y<=(Math.floor(i/72)+1)*25)){range=r;break;}
   }
   return [1,1,range,0,0,this.sample+1];
  });
  this.sample++;this.scan=Math.floor(this.sample/10);
  packets.push({v:1,ms:this.ms,motion_rev:55,nav_live:1,ctrl:[2,this.sample,sim.result.status==='OK'?0:1],nav:[sim.result.status!=='OK'?4:sim.finished?3:2,sim.result.status==='OK'?0:1,Math.round(sim.position.x),Math.round(sim.position.y),Math.round(yaw*1800/Math.PI),sim.curveCursor,points.length,Math.round(sim.travelled)],drive:sim.finished||sim.result.status!=='OK'?[0,0,0,0]:[1000,1000,1000,1000],nav_avoid:[1,8,this.scan,revision-1],route_info:[revision,count,1],vl_live:ranges});
  return packets;
 }
}
