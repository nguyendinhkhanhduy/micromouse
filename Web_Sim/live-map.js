import {MAP,TERMINALS,EXIT_OPEN,RECTANGLES} from './nav-planner.js';
import {SENSOR_ANGLES,SENSOR_COLORS} from './live-state.js';
export class LiveMapView{
 constructor(canvas,state){this.canvas=canvas;this.state=state;this.layers={route:true,trail:true,rays:true,scan:true};this.ctx=canvas.getContext('2d');this.resize();this.observer=new ResizeObserver(()=>this.resize());this.observer.observe(canvas);}
 resize(){const rect=this.canvas.getBoundingClientRect(),ratio=Math.min(globalThis.devicePixelRatio||1,2);this.w=rect.width;this.h=rect.height;this.canvas.width=Math.round(this.w*ratio);this.canvas.height=Math.round(this.h*ratio);this.ctx.setTransform(ratio,0,0,ratio,0,0);this.scale=Math.min((this.w-72)/MAP.width,(this.h-120)/1500);this.ox=(this.w-MAP.width*this.scale)/2;this.oy=64+Math.max(0,(this.h-120-1500*this.scale)/2);}
 point(x,y){return {x:this.ox+x*this.scale,y:this.oy+(MAP.height-y)*this.scale};}
 world(px,py){return {x:(px-this.ox)/this.scale,y:MAP.height-(py-this.oy)/this.scale};}
 polyline(points,color,width,dash=[]){const c=this.ctx;c.strokeStyle=color;c.lineWidth=width;c.lineJoin='round';c.lineCap='round';c.setLineDash(dash);c.beginPath();let connected=false;for(const p of points){if(!p){connected=false;continue;}const a=this.point(p.x,p.y);if(connected)c.lineTo(a.x,a.y);else c.moveTo(a.x,a.y);connected=true;}c.stroke();c.setLineDash([]);}
 draw(now){
  const c=this.ctx,s=this.scale,state=this.state,sample=state.sample(now),w=this.w,h=this.h;
  if(!s||s<=0)return;
  c.clearRect(0,0,w,h);c.fillStyle='#f9fbfd';c.fillRect(0,0,w,h);
  const a=this.point(0,1200),b=this.point(1800,-260);c.fillStyle='#fff';c.fillRect(a.x,a.y,b.x-a.x,b.y-a.y);
  c.lineWidth=.65;
  for(let x=0;x<=1800;x+=25){c.strokeStyle=x%100?'#f0f4f8':'#e5ecf4';const p=this.point(x,0),q=this.point(x,1200);c.beginPath();c.moveTo(p.x,p.y);c.lineTo(q.x,q.y);c.stroke();}
  for(let y=0;y<=1200;y+=25){c.strokeStyle=y%100?'#f0f4f8':'#e5ecf4';const p=this.point(0,y),q=this.point(1800,y);c.beginPath();c.moveTo(p.x,p.y);c.lineTo(q.x,q.y);c.stroke();}
  c.strokeStyle='#ccd9e6';c.lineWidth=1;const zero=this.point(0,0);c.beginPath();c.moveTo(zero.x,zero.y);c.lineTo(b.x,zero.y);c.stroke();
  RECTANGLES.forEach(([x0,y0,x1,y1],i)=>{const p=this.point(x0,y1);c.fillStyle=i?'#344e60':'#a39480';c.beginPath();c.roundRect(p.x,p.y,(x1-x0)*s,(y1-y0)*s,i?1.5:2);c.fill();if(!i){c.fillStyle='#ffffffa0';c.font='600 10px Segoe UI';c.textAlign='center';c.fillText('VÙNG CẤM',p.x+(x1-x0)*s/2,p.y+(y1-y0)*s/2);}});
  if(state.avoid[0] && state.firmware>=58){
   this.polyline((state.firmware>=80?[[600,600],[600,1200],[1800,1200],[1800,0],[1200,0],[1200,600],[600,600]]:state.firmware>=78?[[0,0],[0,1200],[1800,1200],[1800,0],[0,0]]:state.firmware>=72?[[1200,0],[1200,1200],[1800,1200],[1800,0],[1200,0]]:[[1200,0],[1130,100],[1130,600],[1060,1200],[1800,1200],[1800,0],[1200,0]]).map(([x,y])=>({x,y})),'#b87927',1.4,[5,4]);
   const label=this.point(1430,1160);c.font='11px Segoe UI';c.fillStyle='#986218';c.textAlign='center';c.fillText('Vùng quét ToF',label.x,label.y);
  }
  if(state.mode==='demo'){c.fillStyle='#d98c4b';for(const i of state.demoObstacles){const p=this.point(i%72*25,(Math.floor(i/72)+1)*25);c.fillRect(p.x,p.y,25*s,25*s);}}
  if(this.layers.route){
   if(state.route.length)this.polyline(state.route,state.mode==='demo'?'#159484':'#078a7f',2.6);
   else{
    // The part of a new route received so far, without a chord across missing points.
    const prefix=state.routePrefix;
    if(prefix.length>=2)this.polyline(prefix,'#078a7f',2.6,[7,5]);
    else if(state.routePreview)this.polyline(state.routePreview.points,'#8752ac',2.3,[7,5]);
    else if(state.routeEpoch===null)this.polyline(state.reference,'#b1c0cf',1.6,[5,5]);
   }
  }
  if(this.layers.trail)this.polyline(state.trail,'#3c7ed6',1.8);
  if(this.layers.scan)for(const hit of state.scan){
   const q=this.point(hit.x,hit.y);c.fillStyle=SENSOR_COLORS[hit.sensor];c.strokeStyle='#fff';c.lineWidth=.8;
   c.beginPath();c.arc(q.x,q.y,3.2,0,Math.PI*2);c.fill();c.stroke();
  }
  if(state.mode==='serial'){
   for(const o of state.obstacles){
    const q=this.point(o.x,o.y);
    if(o.radiusMm){
     c.fillStyle='rgba(200,72,59,.12)';c.strokeStyle='#c8483b';c.lineWidth=1;
     c.beginPath();c.arc(q.x,q.y,o.radiusMm*s,0,Math.PI*2);c.fill();c.stroke();
    }
    c.fillStyle='#c8483b';c.beginPath();c.arc(q.x,q.y,Math.max(4,10*s),0,Math.PI*2);c.fill();
   }
   const plan=state.avoidPlan;
   if(plan&&(plan[0]===9||plan[0]===10)){const q=this.point(plan[6],plan[7]);c.strokeStyle='#7a3fb0';c.lineWidth=2;c.beginPath();c.arc(q.x,q.y,6,0,Math.PI*2);c.stroke();c.fillStyle='#7a3fb0';c.font='10px Segoe UI';c.textAlign='left';c.fillText('Nhập lại tuyến',q.x+9,q.y+3);}
  }
  this.polyline([{x:EXIT_OPEN.x0,y:0},{x:EXIT_OPEN.x1,y:0}],'#ba7754',2);
  const finish=this.point(EXIT_OPEN.x1,0);c.fillStyle='#a16142';c.font='10px Segoe UI';c.textAlign='right';c.fillText('Vạch đích',finish.x-4,finish.y-5);
  const start=this.point(TERMINALS.start.x,TERMINALS.start.y);c.fillStyle='#557da6';c.beginPath();c.arc(start.x,start.y,4,0,Math.PI*2);c.fill();c.textAlign='left';c.fillText('Xuất phát',start.x+8,start.y+3);
  if(this.layers.rays)sample.rays.forEach((ray,i)=>{
   if(!ray?.drawable)return;
   const origin=this.point(ray.origin.x,ray.origin.y),len=ray.mm*s,angle=-ray.angle,half=12.5*Math.PI/180,color=SENSOR_COLORS[i];
   c.save();c.globalAlpha=Math.max(.2,1-ray.age/2500);c.beginPath();c.moveTo(origin.x,origin.y);c.arc(origin.x,origin.y,len,angle-half,angle+half);c.closePath();c.fillStyle=color+'12';c.fill();
   const end=this.point(ray.origin.x+ray.mm*Math.cos(ray.angle),ray.origin.y+ray.mm*Math.sin(ray.angle));
   c.strokeStyle=color;c.lineWidth=1.2;c.setLineDash([4,3]);c.beginPath();c.moveTo(origin.x,origin.y);c.lineTo(end.x,end.y);c.stroke();c.setLineDash([]);c.fillStyle=color;c.beginPath();c.arc(end.x,end.y,2.7,0,Math.PI*2);c.fill();c.restore();
  });
  const pose=sample.pose||{...TERMINALS.start,yaw:Math.PI/2},p=this.point(pose.x,pose.y),active=!sample.stale&&state.isNavigation;
  c.save();c.translate(p.x,p.y);c.rotate(-pose.yaw);c.scale(s,s);
  c.strokeStyle=active?'#168c7f33':'#8499ab22';c.setLineDash([7,7]);c.lineWidth=1/s;c.beginPath();c.arc(0,0,78,0,Math.PI*2);c.stroke();c.setLineDash([]);
  c.fillStyle=active?'#283d4a':'#8194a4';for(const y of [-53,38]){c.beginPath();c.roundRect(-24,y,48,15,5);c.fill();}
  c.shadowColor='#25455c35';c.shadowBlur=10;c.fillStyle=active?'#123f4b':'#8fa0b0';c.beginPath();c.roundRect(-50,-39,100,78,13);c.fill();c.shadowBlur=0;
  c.strokeStyle='#ffffffba';c.lineWidth=1.5/s;c.stroke();c.fillStyle=active?'#51c4b1':'#d7e0e9';c.beginPath();c.moveTo(30,0);c.lineTo(5,-14);c.lineTo(5,14);c.closePath();c.fill();
  c.fillStyle='#fff';c.beginPath();c.arc(0,0,3,0,Math.PI*2);c.fill();
  if(this.layers.rays)SENSOR_ANGLES.forEach((angle,i)=>{c.strokeStyle=SENSOR_COLORS[i];c.globalAlpha=.8;c.lineWidth=1/s;c.beginPath();c.moveTo(10*Math.cos(angle),-10*Math.sin(angle));c.lineTo(60*Math.cos(angle),-60*Math.sin(angle));c.stroke();});
  c.restore();
  c.font='9px Segoe UI';c.fillStyle='#879aae';c.textAlign='center';
  for(let x=0;x<=1800;x+=200){const q=this.point(x,0);c.fillText(x/10,q.x,q.y+16);}
  c.textAlign='right';for(let y=0;y<=1200;y+=200){const q=this.point(0,y);c.fillText(y/10,q.x-10,q.y+3);}
  c.fillText('−6',zero.x-10,this.point(0,-60).y+3);c.textAlign='left';c.fillText('Y (cm)',a.x,a.y-10);c.textAlign='right';c.fillText('X (cm)',b.x,zero.y+31);
 }
}
