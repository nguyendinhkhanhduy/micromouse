import {MAP,START_OPEN,EXIT_OPEN,RECTANGLES,TERMINALS,NavigationSimulation} from './nav-planner.js';
const $=s=>document.querySelector(s),canvas=$('#route-map'),ctx=canvas.getContext('2d');
let sim=new NavigationSimulation(),timer=null;
const obstacleRadius=50,obstacleModels=new Map();
let wall=false;
function updateObstacles(){
 sim.planner.modelCircles=wall?null:[...obstacleModels.values()].map(p=>({...p,radiusMm:obstacleRadius}));
 sim.planner.clearDynamic();
 for(const point of obstacleModels.values()){
  for(let y=Math.floor((point.y-obstacleRadius)/25);y<=Math.floor((point.y+obstacleRadius)/25);y++)
   for(let x=Math.floor((point.x-obstacleRadius)/25);x<=Math.floor((point.x+obstacleRadius)/25);x++){
    const dx=Math.max(x*25-point.x,point.x-(x+1)*25,0),dy=Math.max(y*25-point.y,point.y-(y+1)*25,0);
    if(dx*dx+dy*dy<=obstacleRadius**2)sim.planner.setDynamic(x,y);
   }
 }
 if(wall)for(let x=0;x<MAP.cols;x++)sim.planner.setDynamic(x,24);
}
function editModel(point,occupied){
 if(occupied&&(Math.hypot(point.x-sim.position.x,point.y-sim.position.y)<=obstacleRadius+MAP.clearance||
    Math.hypot(point.x-sim.goalPosition.x,point.y-sim.goalPosition.y)<=obstacleRadius+MAP.clearance||
    RECTANGLES.some(([l,b,r,t])=>point.x>=l&&point.x<=r&&point.y>=b&&point.y<=t)))return false;
 if(occupied)obstacleModels.set(`${point.x},${point.y}`,point);
 else for(const [key,p] of obstacleModels)if(Math.hypot(p.x-point.x,p.y-point.y)<=obstacleRadius)obstacleModels.delete(key);
 updateObstacles();sim.obstacle=occupied?point:[...obstacleModels.values()].at(-1)||null;
 sim.replan('Vật cản mô phỏng có bán kính 5 cm quanh điểm phát hiện.');return true;
}
const ox=65,oy=25,scale=.54;
const sx=x=>ox+x*scale,sy=y=>oy+(MAP.height-y)*scale;
function pause(){if(timer!==null)clearInterval(timer);timer=null;$('#route-run').textContent='Chạy mô phỏng';}
function render(){
 const path=sim.result.path,ok=sim.result.status==='OK',distance=sim.smooth?Math.max(0,sim.smooth.length-sim.travelled):0;
 const gridOnly=sim.result.status==='CURVE_UNSAFE';
 $('#route-status').classList.toggle('error',!ok&&!gridOnly);
 $('#route-status').classList.toggle('warning',gridOnly);
 const rawDistance=path.slice(1).reduce((sum,p,i)=>sum+Math.hypot(p.x-path[i].x,p.y-path[i].y)*MAP.cell,0);
 const detail=ok?(sim.finished?'Đã đến đích.':`Đường bo · ${path.length} điểm A* · còn ${(distance/10).toFixed(1)} cm · ${Math.max(0,(sim.smooth?.guides.length||2)-2)} đoạn cong`):
  gridOnly?`Đã vẽ tuyến A* mới màu cam · ${path.length} điểm · ${(rawDistance/10).toFixed(1)} cm. Chưa tìm được đường bo đủ khoảng hở; tạm dừng mô phỏng.`:
  sim.result.status==='BLOCKED'?'Vật cản chặn khoảng hở quanh ô xe hoặc đích. Đã xóa tuyến cũ và dừng mô phỏng.':
  'Không còn đường đến đích với khoảng hở thân xe 7,8 cm. Đã xóa tuyến cũ và dừng mô phỏng.';
 $('#route-status').textContent=`Đã tính lại #${sim.revision} · ${detail}`;
 $('#route-position').textContent=`Vị trí tâm xe: X=${(sim.position.x/10).toFixed(2)} cm, Y=${(sim.position.y/10).toFixed(2)} cm · Đích: X=${(sim.goalPosition.x/10).toFixed(2)}, Y=${(sim.goalPosition.y/10).toFixed(2)} cm · ${sim.planner.dynamic.size} ô vật cản mới`;
 $('#route-step').disabled=!ok||sim.finished;$('#route-run').disabled=!ok||sim.finished;
 if(!ok||sim.finished)pause();
 ctx.clearRect(0,0,canvas.width,canvas.height);ctx.fillStyle='#fafbf6';ctx.fillRect(0,0,canvas.width,canvas.height);
 for(let y=0;y<MAP.rows;y++)for(let x=0;x<MAP.cols;x++)if(sim.planner.isBlocked(x,y)){ctx.fillStyle='#e2e8da';ctx.fillRect(sx(x*25),sy((y+1)*25),25*scale,25*scale);}
 ctx.fillStyle='#fafbf6';{for(const [x0,x1] of [[START_OPEN.x0+MAP.clearance,START_OPEN.x1-MAP.clearance],[EXIT_OPEN.x0+MAP.clearance,EXIT_OPEN.x1-MAP.clearance]])ctx.fillRect(sx(x0),sy(MAP.clearance),(x1-x0)*scale,(MAP.clearance-TERMINALS.start.y)*scale);}
 ctx.strokeStyle='#d7ded1';ctx.lineWidth=.45;
 for(let x=0;x<=MAP.cols;x++){ctx.beginPath();ctx.moveTo(sx(x*25),sy(0));ctx.lineTo(sx(x*25),sy(MAP.height));ctx.stroke();}
 for(let y=0;y<=MAP.rows;y++){ctx.beginPath();ctx.moveTo(sx(0),sy(y*25));ctx.lineTo(sx(MAP.width),sy(y*25));ctx.stroke();}
 for(const rect of RECTANGLES){const [x0,y0,x1,y1]=rect;ctx.fillStyle=rect===RECTANGLES[0]?'#8c7764':'#273d36';ctx.fillRect(sx(x0),sy(y1),(x1-x0)*scale,(y1-y0)*scale);}
 ctx.fillStyle='#c96b45';for(const i of sim.planner.dynamic){const x=i%MAP.cols,y=Math.floor(i/MAP.cols);ctx.fillRect(sx(x*25),sy((y+1)*25),25*scale,25*scale);}
 for(const point of obstacleModels.values()){
  ctx.strokeStyle='#c8483b';ctx.lineWidth=2;ctx.beginPath();ctx.arc(sx(point.x),sy(point.y),obstacleRadius*scale,0,Math.PI*2);ctx.stroke();
  ctx.fillStyle='#c8483b';ctx.beginPath();ctx.arc(sx(point.x),sy(point.y),4,0,Math.PI*2);ctx.fill();
 }
 if(path.length&&(path.length>2||gridOnly)){ctx.strokeStyle=gridOnly?'#c07921':'#9aa79a';ctx.lineWidth=gridOnly?3.5:1.2;ctx.lineJoin='round';ctx.beginPath();path.forEach((p,i)=>{const x=sx((p.x+.5)*25),y=sy((p.y+.5)*25);if(i)ctx.lineTo(x,y);else ctx.moveTo(x,y);});ctx.stroke();}
 if(ok&&sim.smooth?.points.length){ctx.strokeStyle='#247e5c';ctx.lineWidth=4;ctx.beginPath();const points=[sim.position,...sim.smooth.points.slice(sim.curveCursor+1)];points.forEach((p,i)=>{if(i)ctx.lineTo(sx(p.x),sy(p.y));else ctx.moveTo(sx(p.x),sy(p.y));});ctx.stroke();}
 for(const [p,color,label] of [[sim.goalPosition,'#b45b38','Đích'],[sim.position,'#235dba','Xe']]){const x=sx(p.x),y=sy(p.y);ctx.beginPath();ctx.arc(x,y,8,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();ctx.fillStyle=color;ctx.font='bold 13px sans-serif';ctx.fillText(label,x+12,y-8);}
 ctx.fillStyle='#506450';ctx.font='12px sans-serif';
 for(let x=0;x<=180;x+=20)ctx.fillText(String(x),sx(x*10)-7,sy(0)+21);
 for(let y=0;y<=120;y+=20)ctx.fillText(String(y),sx(0)-31,sy(y*10)+4);
 ctx.fillText('-6',sx(0)-31,sy(TERMINALS.start.y)+4);
 ctx.fillText('X (cm)',sx(MAP.width)-43,sy(0)+43);ctx.fillText('Y (cm)',12,15);
 $('#route-event').textContent=sim.reason;
}
function changed(action){pause();action();render();}
canvas.addEventListener('click',e=>{
 const rect=canvas.getBoundingClientRect(),px=(e.clientX-rect.left)*canvas.width/rect.width,py=(e.clientY-rect.top)*canvas.height/rect.height;
 const cell={x:Math.floor((px-ox)/scale/25),y:Math.floor((MAP.height-(py-oy)/scale)/25)};
 if(cell.x<0||cell.x>=MAP.cols||cell.y<0||cell.y>=MAP.rows)return;
 const tool=$('#map-tool').value,wasRunning=timer!==null;
 const accepted=tool==='start'||tool==='goal'?sim.setPoint(tool,cell):editModel({x:(cell.x+.5)*25,y:(cell.y+.5)*25},tool==='add');
 if(!accepted){$('#route-event').textContent='Không thể đặt tại đây: chọn ô trống khác; không đặt vật cản ngay trên xe hoặc đích.';return;}
 if(tool==='start'||tool==='goal')pause();render();
 if(wasRunning&&sim.result.status==='OK'&&timer!==null)$('#route-event').textContent='Đã tính lại tuyến từ vị trí xe mô phỏng hiện tại.';
});
$('#route-run').onclick=()=>{if(timer!==null){pause();return;}if(sim.result.status!=='OK'||sim.finished)return;$('#route-run').textContent='Tạm dừng';timer=setInterval(()=>{sim.step();render();},180);};
$('#route-step').onclick=()=>changed(()=>sim.step());
$('#route-obstacle').onclick=()=>{
 const points=(sim.smooth?.points||[]).slice(sim.curveCursor+50,-50).filter(p=>p.x>=1200&&p.y>150);
 if(!points.some(p=>editModel({x:p.x,y:p.y},true)))sim.reason='Không còn vị trí phù hợp để chèn vật cản.';
 render();
};
$('#route-wall').onclick=()=>changed(()=>{wall=true;updateObstacles();sim.replan('Thử tường chắn ngang Y=60–62,5 cm');});
$('#route-clear').onclick=()=>changed(()=>{obstacleModels.clear();wall=false;updateObstacles();sim.clear();});
$('#route-reset').onclick=()=>changed(()=>{obstacleModels.clear();wall=false;sim=new NavigationSimulation();});
function showObstacleModel(point){changed(()=>{
 obstacleModels.clear();wall=false;sim=new NavigationSimulation();
 sim.position={x:1050,y:780};sim.start={x:42,y:31};sim.preferred=null;
 editModel(point,true);
});}
$('#route-model').onclick=()=>showObstacleModel({x:1210,y:580});
$('#route-boxes').onclick=()=>showObstacleModel({x:1250,y:350});
$('#route-export').onclick=()=>{const url=URL.createObjectURL(new Blob([JSON.stringify(sim.snapshot(),null,2)],{type:'application/json'})),a=document.createElement('a');a.href=url;a.download=`team15-route-simulation-${Date.now()}.json`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
render();
const scenario=new URLSearchParams(globalThis.location?.search||'').get('scenario');
if(scenario==='corner')$('#route-model').onclick();
else if(scenario==='two-boxes')$('#route-boxes').onclick();
