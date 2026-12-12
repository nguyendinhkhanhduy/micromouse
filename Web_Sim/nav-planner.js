// Browser simulation of App/Algorithms/grid_nav.c. No serial or motor commands.
export const MAP = Object.freeze({cols:72,rows:48,cell:25,width:1800,height:1200,clearance:78});
export const TERMINALS=Object.freeze({start:{x:180,y:-60},goal:{x:1312.5,y:-200},portalHalf:100});
export const FIXED_OBSTACLES = [[5,15],[55,25],[30,35],[55,45],[5,55],[5,75],[35,90],[45,115],[65,75],[75,65],[85,100],[95,65],[115,115],[125,85],[145,45],[145,15],[175,25]];
// Same constants as grid_nav.h/.c.
export const START_OPEN=Object.freeze({x0:80,x1:280});
export const EXIT_OPEN=Object.freeze({x0:1200,x1:MAP.width}),EXIT_CELL=Object.freeze({x:51,y:5});
// NAV_EXIT_DEFAULT_SLACK_MM: finish-line slack of the default route only.
export const EXIT_DEFAULT_SLACK=35;
const withExitSlack=planner=>{const p=Object.create(planner);p.exitSlack=EXIT_DEFAULT_SLACK;return p;};
export const ROUTE_GUIDES=[[180,-60],[187.5,245],[150,300],[142.5,412.5],[556.5,902],[629,928],[1055,768],[1112,674],[1295,647],[1272,333.5],[1248,20],[1312.5,-200]].map(([x,y])=>Object.freeze({x,y}));
export const RECTANGLES = [[600,0,1200,600],...FIXED_OBSTACLES.map(([x,y])=>[x*10-50,y*10-50,x*10+50,y*10+50])];
// Planning padding in mm. Drawing and optical rays use the physical faces.
const planningRects=[RECTANGLES[0],...FIXED_OBSTACLES.map(([x,y],i)=>{
 const pad=x===175&&y===25?34:x===125&&y===85?6:0;
 const [l,b,r,t]=RECTANGLES[i+1];
 return [l-pad,b-pad,r+pad,t+pad];
})];
// Proximity cost: a step costs extra near solid things.
export const PROXIMITY=Object.freeze({near:95,mid:112,far:130,penalty:[0,0,2,5]});
const proximityLevel=d2=>d2<PROXIMITY.near**2?3:d2<PROXIMITY.mid**2?2:d2<PROXIMITY.far**2?1:0;
const rectDistance2=(x,y,[x0,y0,x1,y1])=>{const dx=Math.max(x0-x,0,x-x1),dy=Math.max(y0-y,0,y-y1);return dx*dx+dy*dy;};
const index=(x,y)=>y*MAP.cols+x;
const inside=(x,y)=>Number.isInteger(x)&&Number.isInteger(y)&&x>=0&&y>=0&&x<MAP.cols&&y<MAP.rows;
const same=(a,b)=>a.x===b.x&&a.y===b.y;
// Exact segment-to-rectangle distance, including rounded robot clearance.
function touches(ax,ay,bx,by,[x0,y0,x1,y1],clearance=MAP.clearance){
 const r2=clearance**2;
 if(ax===bx||ay===by){
  const dx=Math.max(x0-Math.max(ax,bx),Math.min(ax,bx)-x1,0);
  const dy=Math.max(y0-Math.max(ay,by),Math.min(ay,by)-y1,0);
  return dx*dx+dy*dy<=r2;
 }
 const vx=bx-ax,vy=by-ay;
 const tx=[(x0-ax)/vx,(x1-ax)/vx].sort((a,b)=>a-b);
 const ty=[(y0-ay)/vy,(y1-ay)/vy].sort((a,b)=>a-b);
 if(Math.max(0,tx[0],ty[0])<=Math.min(1,tx[1],ty[1]))return true;
 if(touches(ax,ay,ax,ay,[x0,y0,x1,y1],clearance)||touches(bx,by,bx,by,[x0,y0,x1,y1],clearance))return true;
 for(const [cx,cy] of [[x0,y0],[x1,y0],[x0,y1],[x1,y1]]){
  const t=Math.max(0,Math.min(1,((cx-ax)*vx+(cy-ay)*vy)/(vx*vx+vy*vy)));
  if((cx-ax-t*vx)**2+(cy-ay-t*vy)**2<=r2)return true;
 }
 return false;
}
function rectMask(x,y,rect,clearance=MAP.clearance){
 const px=25*x+12.5,py=25*y+12.5;
 return [[0,0,1],[25,0,2],[0,25,4],[25,25,8],[-25,25,16]].reduce((mask,[dx,dy,bit])=>mask|(touches(px,py,px+dx,py+dy,rect,clearance)?bit:0),0);
}
export class GridPlanner {
 constructor(){
  this.fixed=new Uint8Array(MAP.cols*MAP.rows);this.fixedProx=new Uint8Array(MAP.cols*MAP.rows);this.dynamic=new Set();this.dirty=true;
  for(let y=0;y<MAP.rows;y++)for(let x=0;x<MAP.cols;x++){
   const px=25*x+12.5,py=25*y+12.5,r=MAP.clearance;
   let b=px<=r||px>=MAP.width-r||py<=r||py>=MAP.height-r?1:0;
   if((b&1)||px+25>=MAP.width-r)b|=2;
   if((b&1)||py+25>=MAP.height-r)b|=4;
   for(const [i,rect] of planningRects.entries())b|=rectMask(x,y,rect,i===0?0:MAP.clearance);
   this.fixed[index(x,y)]=b;
   const edge=Math.min(px,MAP.width-px,py,MAP.height-py);
   let d2=edge>0?edge*edge:0;
   for(const rect of planningRects)d2=Math.min(d2,rectDistance2(px,py,rect));
   this.fixedProx[index(x,y)]=proximityLevel(d2);
  }
 }
 setDynamic(x,y,occupied=true){if(!inside(x,y))return false;const i=index(x,y);if(occupied)this.dynamic.add(i);else this.dynamic.delete(i);this.dirty=true;return true;}
 clearDynamic(){this.dynamic.clear();this.dirty=true;}
 refresh(){
  if(!this.dirty)return;
  this.blocked=this.fixed.slice();this.prox=this.fixedProx.slice();
  const reach=Math.ceil(PROXIMITY.far/MAP.cell)+1;
  for(const i of this.dynamic){
   const x=i%MAP.cols,y=Math.floor(i/MAP.cols),rect=[25*x,25*y,25*(x+1),25*(y+1)];
   for(let yy=Math.max(0,y-reach);yy<=Math.min(MAP.rows-1,y+reach);yy++)
    for(let xx=Math.max(0,x-reach);xx<=Math.min(MAP.cols-1,x+reach);xx++){
     this.blocked[index(xx,yy)]|=rectMask(xx,yy,rect);
     const level=proximityLevel(rectDistance2(25*xx+12.5,25*yy+12.5,rect));
     if(level>this.prox[index(xx,yy)])this.prox[index(xx,yy)]=level;
    }
  }
  this.dirty=false;
 }
 // Nav_ProximityPenalty(): extra step cost near solid things, 0 elsewhere.
 proximityPenalty(x,y){if(!inside(x,y))return 0;this.refresh();return PROXIMITY.penalty[this.prox[index(x,y)]];}
 // StepCost(): 10 or 14 plus the mean penalty of the two cells (rounded up).
 stepCost(k,a,b){return (k<4?10:14)+((PROXIMITY.penalty[this.prox[a]]+PROXIMITY.penalty[this.prox[b]]+1)>>1);}
 isBlocked(x,y){if(!inside(x,y))return true;this.refresh();return !!(this.blocked[index(x,y)]&1);}
 canStep(x,y,nx,ny){
  if((x===nx&&y===ny)||Math.abs(nx-x)>1||Math.abs(ny-y)>1||this.isBlocked(x,y)||this.isBlocked(nx,ny))return false;
  if(nx!==x&&ny!==y)return ny>y?!(this.blocked[index(x,y)]&(nx>x?8:16)):!(this.blocked[index(nx,ny)]&(x>nx?8:16));
  if(nx>x)return !(this.blocked[index(x,y)]&2);
  if(nx<x)return !(this.blocked[index(nx,ny)]&2);
  return ny>y?!(this.blocked[index(x,y)]&4):!(this.blocked[index(nx,ny)]&4);
 }
 // Printed map only (tape and fixed blocks): Nav_SegmentClearFixed().
 canSegmentFixed(a,b,clearance=MAP.clearance){return this.canSegment(a,b,clearance,true);}
 canSegment(a,b,clearance=MAP.clearance,fixedOnly=false){
  if(![a.x,a.y,b.x,b.y,clearance].every(Number.isFinite)||clearance<0)return false;
  if(Math.min(a.x,b.x)<=clearance||Math.max(a.x,b.x)>=MAP.width-clearance||Math.max(a.y,b.y)>=MAP.height-clearance)return false;
  if(Math.min(a.y,b.y)<=clearance){
   if(clearance>=TERMINALS.portalHalf)return false;
   const low=Math.min(a.y,b.y);
   const ax=a.y>clearance?a.x+(b.x-a.x)*(a.y-clearance)/(a.y-b.y):a.x;
   const bx=b.y>clearance?b.x+(a.x-b.x)*(b.y-clearance)/(b.y-a.y):b.x;
   const inStart=Math.min(ax,bx)>=START_OPEN.x0+clearance&&Math.max(ax,bx)<=START_OPEN.x1-clearance&&low>=TERMINALS.start.y-5,inGoal=Math.min(ax,bx)>=EXIT_OPEN.x0+clearance-(this.exitSlack||0)&&Math.max(ax,bx)<=EXIT_OPEN.x1-clearance&&low>=TERMINALS.goal.y-5;
   if(!inStart&&!inGoal)return false;
  }
  for(const [i,rect] of planningRects.entries())if(touches(a.x,a.y,b.x,b.y,rect,i===0?0:clearance))return false;
  if(fixedOnly)return true;
  for(const i of this.dynamic){const x=i%MAP.cols,y=Math.floor(i/MAP.cols);if(touches(a.x,a.y,b.x,b.y,[25*x,25*y,25*(x+1),25*(y+1)],clearance))return false;}
  return true;
 }
 plan(start,goal){return this.planSeeds(start,goal,false);}
 // Exit cells (grid_nav.c ExitCell): exit row, X >= 1200 mm, swept-clear drop to the goal line.
 exitCell(x,y){
  const p={x:(x+.5)*MAP.cell,y:(y+.5)*MAP.cell};
  return y===EXIT_CELL.y&&p.x>=EXIT_OPEN.x0&&!this.isBlocked(x,y)&&this.canSegment(p,{x:p.x,y:TERMINALS.goal.y});
 }
 // Nav_PlanToExit(): shortest path to any point of the finish line; the last cell is the exit.
 planToExit(start){return this.planSeeds(start,null,true);}
 planSeeds(start,goal,exits){
  const failure=status=>({status,path:[],cost:0});
  if(!inside(start.x,start.y)||(!exits&&!inside(goal.x,goal.y)))return failure('INVALID');
  if(this.isBlocked(start.x,start.y)||(!exits&&this.isBlocked(goal.x,goal.y)))return failure('BLOCKED');
  const count=MAP.cols*MAP.rows,cost=new Float64Array(count).fill(Infinity),closed=new Uint8Array(count);
  const last=index(start.x,start.y),open=new Set(),order=[];
  if(exits){for(let x=0;x<MAP.cols;x++)if(this.exitCell(x,EXIT_CELL.y)){const i=index(x,EXIT_CELL.y);cost[i]=0;open.add(i);}
   if(!open.size)return failure('NO_PATH');}
  else{const i=index(goal.x,goal.y);cost[i]=0;open.add(i);}
  const score=i=>{const dx=Math.abs(i%MAP.cols-start.x),dy=Math.abs(Math.floor(i/MAP.cols)-start.y);return cost[i]+10*(dx+dy)-6*Math.min(dx,dy);};
  const steps=[[1,0],[0,1],[-1,0],[0,-1],[1,1],[-1,1],[-1,-1],[1,-1]];
  const axis=k=>k<4?(k&1):(k===4||k===6?2:3);
  let shortest=Infinity;
  while(open.size){
   let best=-1,bestScore=Infinity;
   for(const i of open){const f=score(i);if(f<bestScore||(f===bestScore&&i<best)){best=i;bestScore=f;}}
   if(bestScore>shortest)break;
   open.delete(best);closed[best]=1;if(best===last)shortest=cost[best];
   const x=best%MAP.cols,y=Math.floor(best/MAP.cols);
   steps.forEach(([dx,dy],k)=>{const nx=x+dx,ny=y+dy;if(!this.canStep(x,y,nx,ny))return;const next=index(nx,ny),c=cost[best]+this.stepCost(k,best,next);if(!closed[next]&&c<cost[next]){cost[next]=c;open.add(next);}});
  }
  if(!Number.isFinite(shortest))return failure('NO_PATH');
  const turns=new Uint8Array(count*4).fill(255);
  const successors=cell=>{
   const x=cell%MAP.cols,y=Math.floor(cell/MAP.cols),list=[];
   steps.forEach(([dx,dy],k)=>{const nx=x+dx,ny=y+dy;if(!this.canStep(x,y,nx,ny))return;const next=index(nx,ny);if(cost[cell]===cost[next]+this.stepCost(k,cell,next))list.push({next,k,axis:axis(k)});});
   return list;
  };
  closed.fill(0);closed[last]=1;order.push(last);
  for(let i=0;i<order.length;i++){
   for(const {next} of successors(order[i]))if(!closed[next]){closed[next]=1;order.push(next);}
  }
  order.sort((a,b)=>cost[a]-cost[b]||a-b);
  for(const cell of order){
   if(cost[cell]===0){turns.fill(0,cell*4,cell*4+4);continue;}
   for(const edge of successors(cell))for(let previous=0;previous<4;previous++){
    const value=turns[edge.next*4+edge.axis]+(previous!==edge.axis?1:0);
    if(value<turns[cell*4+previous])turns[cell*4+previous]=value;
   }
  }
  let cursor=last,previous=4;const path=[{...start}];
  while(cost[cursor]!==0&&path.length<=count){
   let chosen=null,best=Infinity;
   for(const edge of successors(cursor)){
    const value=turns[edge.next*4+edge.axis]+(previous<4&&previous!==edge.axis?1:0);
    if(!chosen||value<best||(value===best&&edge.next<chosen.next)){chosen=edge;best=value;}
   }
   if(!chosen)return failure('NO_PATH');
   cursor=chosen.next;previous=chosen.axis;path.push({x:cursor%MAP.cols,y:Math.floor(cursor/MAP.cols)});
  }
  if(cost[cursor]!==0)return failure('NO_PATH');
  let changes=0,previousStep='';
  for(let i=1;i<path.length;i++){const step=(path[i].x-path[i-1].x)+','+(path[i].y-path[i-1].y);if(previousStep&&step!==previousStep)changes++;previousStep=step;}
  return {status:'OK',path,cost:shortest,turns:changes};
 }

}
// Same collision-checked geometry as App/Algorithms/path_follow.c; units are mm.
export function buildSmoothPath(planner,path,options={}){
 if(options.guidePoints===ROUTE_GUIDES||options.exitSlack)planner=withExitSlack(planner);
 const failure=()=>({status:'CURVE_UNSAFE',points:[],guides:[],length:0,minRadius:0});
 if(!path||path.length<2||path.length>256)return failure();
 const xy=path.map((p,source)=>({x:(p.x+.5)*25,y:(p.y+.5)*25,source})),trim=[];
 if(options.startPoint){
  const {x,y}=options.startPoint;if(![x,y].every(Number.isFinite))return failure();
  xy[0]={x,y,source:0};
 }
 if(options.endPoint){const {x,y}=options.endPoint;if(![x,y].every(Number.isFinite))return failure();xy[xy.length-1]={x,y,source:xy.length-1};}
 let guides=[xy[0]];
 if(options.guidePoints)guides=options.guidePoints.map((p,i,all)=>({x:p.x,y:p.y,source:p.source??Math.floor(i*(path.length-1)/(all.length-1))}));
 else if(options.guideSources){
  const sources=options.guideSources;
  if(!Array.isArray(sources)||sources[0]!==0||sources.at(-1)!==xy.length-1||sources.some((i,k)=>!Number.isInteger(i)||i<0||i>=xy.length||(k&&i<=sources[k-1])))return failure();
  guides=sources.map(i=>xy[i]);
 }else for(let i=0;i<xy.length-1;){
  let j=xy.length-1;while(j>i+1&&!planner.canSegment(xy[i],xy[j]))j--;
  if(!planner.canSegment(xy[i],xy[j]))return failure();
  guides.push(xy[j]);i=j;
 }
 if(options.entryPoint)guides.unshift({...options.entryPoint,source:0});
 for(const p of options.exitPoints||(options.exitPoint?[options.exitPoint]:[]))guides.push({...p,source:xy.length-1});
 // Validate the emitted lines and Bezier sweep below, matching the C kernel.
 const distance=(a,b)=>Math.hypot(b.x-a.x,b.y-a.y);
 const fillet=(a,c,b,t)=>{const li=distance(a,c),lo=distance(c,b);return [{x:c.x+(a.x-c.x)*t/li,y:c.y+(a.y-c.y)*t/li},{x:c.x+(b.x-c.x)*t/lo,y:c.y+(b.y-c.y)*t/lo}];};
 const points=[];let length=0,minRadius=Infinity;
 const append=(p,heading,curvature,source)=>{
  const last=points.at(-1);
  if(last){const d=distance(last,p);if(d<1e-5&&Math.abs(Math.atan2(Math.sin(heading-last.heading),Math.cos(heading-last.heading)))<1e-5&&Math.abs(curvature-last.curvature)<1e-6)return true;length+=d;}
  if(points.length>=1024||length>6553)return false;
  points.push({...p,heading,curvature,source,s:length});return true;
 };
 // detour: 0 initial route, 1 detour, 2 detour with DETOUR_TURN_CLEARANCE from the printed map.
 const detour=options.detour||0;
 const bezier=(a,c,b,source,emit)=>{
  const dx=b.x-2*c.x+a.x,dy=b.y-2*c.y+a.y,ux=c.x-a.x,uy=c.y-a.y,dd=dx*dx+dy*dy;
  const tm=dd>1e-8?Math.max(0,Math.min(1,-(ux*dx+uy*dy)/dd)):0;
  let vx=2*(ux+dx*tm),vy=2*(uy+dy*tm),speed=Math.hypot(vx,vy);
  if(speed<.001)return false;
  const maxK=Math.abs(vx*2*dy-vy*2*dx)/speed**3;
  if(maxK>1/60)return false;
  const bend=Math.hypot(dx,dy),steps=Math.max(8,Math.ceil((distance(a,c)+distance(c,b))/4-.001)),extra=bend/(4*steps*steps)+.005;
  const wide=detour===2&&maxK>1e-6;
  const sweep=(wide?DETOUR_TURN_CLEARANCE:MAP.clearance)+bend/4+extra+.005;
  // The same build call already validated this trim before emitting it.
  const clear=emit||(Math.min(a.y,b.y)>sweep&&planner.canSegment(a,b,sweep)&&
                     !touches(a.x,a.y,b.x,b.y,RECTANGLES[0],bend/4+extra+.005));
  if(clear&&!emit)return true;
  let previous=a;
  for(let i=0;i<=steps;i++){
   const t=i/steps,p={x:a.x+2*ux*t+dx*t*t,y:a.y+2*uy*t+dy*t*t};
   if(i&&!clear&&(!planner.canSegment(previous,p,MAP.clearance+extra)||
      touches(previous.x,previous.y,p.x,p.y,RECTANGLES[0],extra)))return false;
   if(i&&!clear&&wide&&!planner.canSegmentFixed(previous,p,DETOUR_TURN_CLEARANCE+extra))return false;
   vx=2*(ux+dx*t);vy=2*(uy+dy*t);speed=Math.hypot(vx,vy);
   if(emit&&!append(p,Math.atan2(vy,vx),(vx*2*dy-vy*2*dx)/speed**3,source))return false;
   previous=p;
  }
  if(emit&&maxK>1e-6)minRadius=Math.min(minRadius,1/maxK);
  return true;
 };
 const line=(a,b,sa,sb)=>{
  if(!planner.canSegment(a,b))return false;
  const d=distance(a,b);if(d<1e-5)return true;
  const heading=Math.atan2(b.y-a.y,b.x-a.x),steps=Math.max(1,Math.ceil(d/4-.001));
  for(let i=0;i<=steps;i++){const t=i/steps;if(!append({x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t},heading,0,Math.round(sa+(sb-sa)*t)))return false;}
  return true;
 };
 for(let i=1;i<guides.length-1;i++){
  const a=guides[i-1],c=guides[i],b=guides[i+1];let t=Math.min(detour?120:90,(detour ? .49 : .45)*Math.min(distance(a,c),distance(c,b))),best=0;
  for(let attempt=0;attempt<16&&t>=1;attempt++,t*=.8){
   const [entry,exit]=fillet(a,c,b,t);
   if(bezier(entry,c,exit,c.source,false)){best=t;break;}
  }
  if(!best)return failure();
  trim[i]=best;
 }
 if(options.validateOnly)return {status:'OK',points:[],guides,length:0,minRadius:0};
 let previous=guides[0],source=0;
 for(let i=1;i<guides.length-1;i++){
  const c=guides[i],[entry,exit]=fillet(guides[i-1],c,guides[i+1],trim[i]);
  if(!line(previous,entry,source,c.source)||!bezier(entry,c,exit,c.source,true))return failure();
  previous=exit;source=c.source;
 }
 if(!line(previous,guides.at(-1),source,guides.at(-1).source))return failure();
 return {status:'OK',points,guides,length,minRadius:Number.isFinite(minRadius)?minRadius:0};
}
// Detour rules below mirror path_follow.c / nav_run.c.
export const DETOUR=Object.freeze({lines:6000,corners:240,offset:100,step:50,partialBacktrack:60});
export const DETOUR_TURN_CLEARANCE=MAP.clearance+10; // PATH_DETOUR_TURN_CLEARANCE_MM
const span=(a,b)=>Math.hypot(b.x-a.x,b.y-a.y);
const centre=c=>({x:(c.x+.5)*25,y:(c.y+.5)*25});
const roundable=(planner,a,c,b,detour=0)=>buildSmoothPath(planner,[{x:0,y:0},{x:0,y:0},{x:0,y:0}],{guidePoints:[a,c,b],validateOnly:true,cornersOnly:true,detour}).status==='OK';
// PathFollow ChooseGuides(): depth-first, farthest visible node first.
function chooseGuides(planner,nodes,tail,detour=0){
 const n=nodes.length,failed=new Uint8Array(n*n),stack=[0];let candidate=n-1,corners=0,lines=0;
 for(;;){
  const depth=stack.length-1,current=stack[depth];
  if(candidate<=current){
   if(!depth)return null;
   failed[stack[depth-1]*n+current]=1;candidate=current-1;stack.pop();continue;
  }
  let ok=!failed[current*n+candidate];
  if(ok){
   const c=nodes[current],b=nodes[candidate];
   if(++lines>DETOUR.lines)return null;
   ok=span(c,b)>=1&&planner.canSegment(c,b);
   if(!ok)failed[current*n+candidate]=1;
   if(ok&&depth){if(++corners>DETOUR.corners)return null;ok=roundable(planner,nodes[stack[depth-1]],c,b,detour);}
   if(ok&&candidate===n-1&&tail){if(++corners>DETOUR.corners)return null;ok=roundable(planner,c,b,tail,detour);}
  }
  if(!ok){candidate--;continue;}
  stack.push(candidate);
  if(candidate===n-1)return stack;
  candidate=n-1;
 }
}
// PathFollow_BuildRejoin(): next===ROUTE_GUIDES.length means rejoin is the goal.
export function buildRejoin(planner,path,start,rejoin,next,tail=ROUTE_GUIDES.slice(next)){
 if(next<ROUTE_GUIDES.length)planner=withExitSlack(planner); // as BuildDetourCurve
 const wide=buildDetourCurve(planner,path,start,rejoin,tail,2);
 return wide.status==='OK'?wide:buildDetourCurve(planner,path,start,rejoin,tail,1);
}
function buildDetourCurve(planner,path,start,rejoin,tail,detour){
 const failure={status:'CURVE_UNSAFE',points:[],guides:[],length:0,minRadius:0};
 if(!path?.length||path.length+2>256)return failure;
 const nodes=[{...start},...path.map(centre),{...rejoin}],n=nodes.length;
 const chosen=chooseGuides(planner,nodes,tail[0],detour);
 if(!chosen)return failure;
 const last=path.length-1;
 const guidePoints=[...chosen.map(i=>({...nodes[i],source:i===0?0:i===n-1?last:i-1})),...tail.map(p=>({...p,source:last}))];
 return buildSmoothPath(planner,path.length<2?[path[0],path[0]]:path,{guidePoints,detour,exitSlack:planner.exitSlack>0});
}
// Mirrors PathFollow_OuterFinish. A blocked preferred outer route is explicit.
export function buildOuterFinish(planner,start,circles,precise=true){
 if(!circles?.length||circles.length>8||![start.x,start.y].every(Number.isFinite)||
    start.x<800||start.x>=1170||start.y<760||start.y>=1010||
    circles.some(h=>![h.x,h.y,h.radiusMm].every(Number.isFinite)||h.radiusMm<0||h.radiusMm>200))return null;
 if(!circles.some(h=>h.x>=1130&&h.x<=1370&&h.y>=620&&h.y<=780&&h.y<=start.y))return null;
 const geometry=Object.create(planner);
 if(precise)geometry.canSegment=(a,b,radius=MAP.clearance)=>{
  if(!planner.canSegmentFixed(a,b,radius))return false;
  const dx=b.x-a.x,dy=b.y-a.y,d2=dx*dx+dy*dy;
  return circles.every(h=>{
   const t=d2?Math.max(0,Math.min(1,((h.x-a.x)*dx+(h.y-a.y)*dy)/d2)):0;
   return Math.hypot(a.x+t*dx-h.x,a.y+t*dy-h.y)>radius+Math.max(h.radiusMm,50);
  });
 };
 const goal={x:1585,y:TERMINALS.goal.y};
 const path=[{x:Math.floor(start.x/MAP.cell),y:Math.floor(start.y/MAP.cell)},{x:63,y:EXIT_CELL.y}];
 // lane x=1630 beside (145,45) first, lane x=1585 as fallback.
 for(const lane of [1630,1585])for(const crest of [{x:1340,y:1060},{x:1370,y:1020}]){
  const guides=[start,...(start.y<960?[{x:1080,y:960}]:[]),{x:1170,y:1010},crest,{x:lane,y:970},{x:lane,y:600},
                {x:lane,y:lane>1600?440:420},{x:1562,y:300},{x:1585,y:180},goal];
  const smooth=buildSmoothPath(geometry,path,{guidePoints:guides.map((p,i)=>({...p,source:i?1:0})),detour:1});
  if(smooth.status==='OK')return {status:'OK',path,smooth,rejoin:goal};
 }
 return {status:'CURVE_UNSAFE'};
}
// Mirrors PathFollow_UnderFinish: manual route below (125,85).
export function buildUnderFinish(planner,start,circles,precise=true){
 if(![start.x,start.y].every(Number.isFinite)||start.x<700||start.x>=1240||start.y<740||start.y>1000||
    (circles||[]).length>8||(circles||[]).some(h=>![h.x,h.y,h.radiusMm].every(Number.isFinite)||h.radiusMm<0||h.radiusMm>200))return null;
 const geometry=Object.create(planner);
 if(precise&&circles?.length)geometry.canSegment=(a,b,radius=MAP.clearance)=>{
  if(!planner.canSegment(a,b,radius))return false;
  const dx=b.x-a.x,dy=b.y-a.y,d2=dx*dx+dy*dy;
  return circles.every(h=>{
   const t=d2?Math.max(0,Math.min(1,((h.x-a.x)*dx+(h.y-a.y)*dy)/d2)):0;
   return Math.hypot(a.x+t*dx-h.x,a.y+t*dy-h.y)>radius+Math.max(h.radiusMm,50);
  });
 };
 const cross=[{x:1300,y:360},{x:1360,y:295},{x:1540,y:295},{x:1587,y:232},{x:1587,y:TERMINALS.goal.y}];
 const drop=[{x:1300,y:0},{x:1300,y:TERMINALS.goal.y}];
 for(const tail of [cross,drop])for(const y of [700,680,720]){
  const goal=tail.at(-1),path=[{x:Math.floor(start.x/MAP.cell),y:Math.floor(start.y/MAP.cell)},{x:Math.floor(goal.x/MAP.cell),y:EXIT_CELL.y}];
  const guides=[start,...(start.x<1100?[{x:1160,y}]:[]),{x:1240,y},{x:1300,y:y-70},...tail];
  const smooth=buildSmoothPath(geometry,path,{guidePoints:guides.map((p,i)=>({...p,source:i?1:0})),detour:1});
  if(smooth.status==='OK')return {status:'OK',path,smooth,rejoin:goal};
 }
 return null;
}
// Exact-circle shortcut mirrors PathFollow_DiagonalFinish.
export function buildDiagonalFinish(planner,start,yaw,circles){
 const goal={x:1585,y:TERMINALS.goal.y};
 if(!circles?.length||circles.length>8||!Number.isFinite(start.x)||!Number.isFinite(start.y)||!Number.isFinite(yaw)||
    start.x<600||start.x>=1170||start.y<=690||
    circles.some(h=>![h.x,h.y,h.radiusMm].every(Number.isFinite)||h.radiusMm<0||h.radiusMm>200))return null;
 const exact=Object.create(planner);
 exact.canSegment=(a,b,radius=MAP.clearance)=>{
  if(!planner.canSegmentFixed(a,b,radius))return false;
  const dx=b.x-a.x,dy=b.y-a.y,d2=dx*dx+dy*dy;
  return circles.every(h=>{
   const t=d2>0?Math.max(0,Math.min(1,((h.x-a.x)*dx+(h.y-a.y)*dy)/d2)):0;
   return Math.hypot(a.x+t*dx-h.x,a.y+t*dy-h.y)>radius+Math.max(h.radiusMm,50);
  });
 };
 const path=[{x:Math.floor(start.x/MAP.cell),y:Math.floor(start.y/MAP.cell)},{x:Math.floor(goal.x/MAP.cell),y:EXIT_CELL.y}];
 // corridor to x=1500 and lane x=1630 first, geometry as fallback.
 for(const [runX,lane] of [[1500,1630],[1350,1585]])for(const departure of [0,60,100,140]){
  const tangent={x:start.x+departure*Math.cos(yaw),y:start.y+departure*Math.sin(yaw)};
  if(departure&&!exact.canSegment(start,tangent,DETOUR_TURN_CLEARANCE))continue;
  for(const y of [690,710]){
   const entry={x:1170,y},heading=Math.atan2(y-start.y,entry.x-start.x);
   const error=Math.atan2(Math.sin(heading-yaw),Math.cos(heading-yaw));
   if(tangent.x>=1170||tangent.y<=y||(!departure&&Math.abs(error)>.35))continue;
   const guides=[start,...(departure?[tangent]:[]),entry,{x:runX,y},{x:lane,y:600},{x:lane,y:lane>1600?440:420},{x:1562,y:300},{x:1585,y:180},goal];
   const smooth=buildSmoothPath(exact,path,{guidePoints:guides.map((p,i)=>({...p,source:i?1:0})),detour:1});
   if(smooth.status==='OK')return {path,smooth,rejoin:goal};
  }
 }
 return null;
}
// Moving finish departure mirrors PathFollow_RollingFinish, in mm.
export function buildRollingFinish(planner,start,yaw){
 if(!Number.isFinite(yaw)||!Number.isFinite(start.x)||!Number.isFinite(start.y)||
    start.x<EXIT_OPEN.x0||start.y<=0)return null;
 for(const length of [120,180,240]){
  const tangent={x:start.x+length*Math.cos(yaw),y:start.y+length*Math.sin(yaw),source:1};
  if(!planner.canSegment(start,tangent,DETOUR_TURN_CLEARANCE))continue;
  for(let x=EXIT_OPEN.x0/MAP.cell;x<MAP.cols;x++){
   const goal={x:x*MAP.cell,y:TERMINALS.goal.y,source:1};
   const bend={x:goal.x,y:tangent.y,source:1};
   if(!planner.canSegment(tangent,bend,DETOUR_TURN_CLEARANCE)||
      !planner.canSegment(bend,goal,DETOUR_TURN_CLEARANCE)||
      !roundable(planner,start,tangent,bend,2)||!roundable(planner,tangent,bend,goal,2))continue;
   const path=[{x:Math.floor(start.x/MAP.cell),y:Math.floor(start.y/MAP.cell)},{x,y:EXIT_CELL.y}];
   const smooth=buildSmoothPath(planner,path,{guidePoints:[{...start,source:0},tangent,bend,goal],detour:2});
   return smooth.status==='OK'?{path,smooth,finish:goal}:null;
  }
 }
 return null;
}
export function routeLength(){let s=0;for(let k=1;k<ROUTE_GUIDES.length;k++)s+=span(ROUTE_GUIDES[k-1],ROUTE_GUIDES[k]);return s;}
export function routeAt(s){
 for(let k=1;k<ROUTE_GUIDES.length;k++){
  const a=ROUTE_GUIDES[k-1],b=ROUTE_GUIDES[k],d=span(a,b);
  if(s<d-1){const t=Math.max(0,s)/d;return {point:{x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t},next:k};}
  s-=d;
 }
 return {point:{...ROUTE_GUIDES.at(-1)},next:ROUTE_GUIDES.length};
}
export function routeProject(p,from=0){
 let s=0,chosen=from,best=Infinity;
 for(let k=1;k<ROUTE_GUIDES.length;k++){
  const a=ROUTE_GUIDES[k-1],b=ROUTE_GUIDES[k],d=span(a,b);
  if(s+d>=from){
   let t=((p.x-a.x)*(b.x-a.x)+(p.y-a.y)*(b.y-a.y))/(d*d);
   t=Math.min(1,Math.max(t,Math.max(0,(from-s)/d)));
   const e=(a.x+(b.x-a.x)*t-p.x)**2+(a.y+(b.y-a.y)*t-p.y)**2;
   if(e<best){best=e;chosen=s+d*t;}
  }
  s+=d;
 }
 return chosen;
}
function routeTailClear(planner,p,next){
 planner=withExitSlack(planner);
 if(!planner.canSegment(p,p))return false;
 for(;next<ROUTE_GUIDES.length;next++){
  const q=ROUTE_GUIDES[next];
  if(!planner.canSegment(p,q))return false;
  if(next+1<ROUTE_GUIDES.length&&!roundable(planner,p,q,ROUTE_GUIDES[next+1]))return false;
  p=q;
 }
 return true;
}
export function connectCell(planner,p){
 let cx=Math.floor(p.x/25),cy=Math.floor(p.y/25);
 if(p.y<MAP.clearance){if(p.x<EXIT_OPEN.x0)cx=Math.floor(TERMINALS.start.x/MAP.cell);cy=5;}
 for(const ring of [0,3]){
  let best=Infinity,cell=null;
  for(let y=cy-ring;y<=cy+ring;y++)for(let x=cx-ring;x<=cx+ring;x++){
   if(planner.isBlocked(x,y))continue;
   const q=centre({x,y}),d=(q.x-p.x)**2+(q.y-p.y)**2;
   if(d>=best||!planner.canSegment(p,q))continue;
   best=d;cell={x,y};
  }
  if(cell)return {cell,start:ring?2:1};
 }
 return null;
}
export function reachableEndpoint(planner,start){
 // Find reachable exits, including cells other than the standard portal cell.
 const cells=[start.cell],seen=new Set([start.cell.y*MAP.cols+start.cell.x]);
 let best=start.cell,bestDistance=Infinity,reachesGoal=false;
 for(let i=0;i<cells.length;i++){
  const cell=cells[i],point={x:(cell.x+.5)*MAP.cell,y:(cell.y+.5)*MAP.cell};
  const distance=Math.hypot(point.x-TERMINALS.goal.x,point.y-TERMINALS.goal.y);
  const exit=planner.canSegment(point,{x:point.x,y:TERMINALS.goal.y});
  if((exit&&!reachesGoal)||(exit===reachesGoal&&distance<bestDistance)){
   best=cell;bestDistance=distance;reachesGoal=exit;
  }
  for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++){
   const x=cell.x+dx,y=cell.y+dy,key=y*MAP.cols+x;
   if(seen.has(key)||!planner.canStep(cell.x,cell.y,x,y))continue;
   seen.add(key);cells.push({x,y});
  }
 }
 const point=centre(best);
 if(reachesGoal)point.y=TERMINALS.goal.y;
 return {cell:best,reachesGoal,point};
}
function quickFinish(planner,start,from){
 if(start.x<RECTANGLES[0][0]||start.x>=MAP.width||start.y<=TERMINALS.goal.y+5)return null;
 const first=EXIT_OPEN.x0/MAP.cell,nearest=Math.max(first,Math.floor(start.x/MAP.cell));
 for(const viaEntry of [false,true]){
  for(let d=0;d<MAP.cols-first;d++)for(const x of d?[nearest-d,nearest+d]:[nearest]){
   if(x<first||x>=MAP.cols)continue;
   const finish={x:(x+.5)*MAP.cell,y:TERMINALS.goal.y},entry={x:finish.x,y:24.5*MAP.cell};
   if(viaEntry&&(start.y<=entry.y||!planner.canSegment(entry,finish,DETOUR_TURN_CLEARANCE)))continue;
   if(!planner.canSegment(start,viaEntry?entry:finish,DETOUR_TURN_CLEARANCE))continue;
   const path=[from,{x,y:EXIT_CELL.y}];
   const guidePoints=[{...start,source:0},...(viaEntry?[{...entry,source:1}]:[]),{...finish,source:1}];
   const smooth=buildSmoothPath(planner,path,{guidePoints,detour:2});
   return smooth.status==='OK'?{path,smooth,rejoin:finish}:null;
  }
 }
 return null;
}
function escapeEntry(planner,start,from){
 if(start.x<EXIT_OPEN.x0||start.y<0||start.y>700)return null;
 let best=Infinity,result=null;
 for(const [x,y,exitX] of [[63,10,63],[62,11,67],[63,23,63],[63,28,63]]){
  const end={x,y},entry=centre(end),leg=span(start,entry),cost=leg+entry.y-TERMINALS.goal.y;
  if(leg<MAP.clearance||cost>=best||!planner.canSegment(start,entry)||
     !planner.canSegmentFixed(entry,{x:(exitX+.5)*MAP.cell,y:TERMINALS.goal.y},MAP.clearance))continue;
  best=cost;result={path:[from,end],rejoin:entry};
 }
 if(result)result.smooth=buildSmoothPath(planner,result.path,{guidePoints:[{...start,source:0},{...result.rejoin,source:1}]});
 return result;
}
function exitProbe(planner,start,probe){
 const offset=Math.floor((probe+1)/2),x=Math.floor(start.x/MAP.cell)+(probe%2?-offset:offset);
 if(x<EXIT_OPEN.x0/MAP.cell||x>=MAP.cols)return null;
 const finish={x:(x+.5)*MAP.cell,y:TERMINALS.goal.y};
 return planner.canSegment(start,finish,MAP.clearance+3)?finish:null;
}
// nav_run.c LeaveMargin(): NAV_RUN_START_CLEARANCE_MM / EXIT_STEP / EXIT_MAX.
export const PREFER_RIGHT_LANE=false;
export const START_MARGIN=Object.freeze({clearance:68,step:5,max:25});
export function leaveMargin(planner,p,yaw){
 if(!planner.canSegment(p,p,START_MARGIN.clearance))return null;
 for(let d=START_MARGIN.step;d<=START_MARGIN.max;d+=START_MARGIN.step)for(let k=0;k<9;k++){
  const a=yaw+(k&1?1:-1)*Math.floor((k+1)/2)*Math.PI/8,q={x:p.x+d*Math.cos(a),y:p.y+d*Math.sin(a)};
  if(planner.canSegment(q,q)&&planner.canSegment(p,q,START_MARGIN.clearance))return q;
 }
 return null;
}
// nav_run.c Replan(). progress: arc already travelled on the fixed route (mm).
export function planRejoin(planner,position,obstacle,progress=0,allowEscape=true){
 const r={status:'OK',stage:0,start:3,tried:0,blocked:0,noPath:0,curve:0,path:[],cost:0,smooth:null,rejoin:null};
 const fail=(status,stage)=>({...r,status,stage});
 // The preview has no heading: use the direction to the next route corner.
 if(!planner.canSegment(position,position)){
  const ahead=ROUTE_GUIDES[Math.min(routeAt(routeProject(position,progress)).next,ROUTE_GUIDES.length-1)];
  position=leaveMargin(planner,position,Math.atan2(ahead.y-position.y,ahead.x-position.x))||position;
 }
 const circles=planner.modelCircles?.length?planner.modelCircles:
  planner.dynamic.size&&obstacle?[{...obstacle,radiusMm:50}]:[];
 const under=buildUnderFinish(planner,position,circles,!!planner.modelCircles?.length);
 if(under)return {...r,...under,start:1,stage:10};
 const outer=buildOuterFinish(planner,position,circles,!!planner.modelCircles?.length);
 if(outer){
  if(outer.status==='OK')return {...r,...outer,start:1,stage:10};
  return fail('CURVE_UNSAFE',8);
 }

 if(planner.modelCircles?.length){
  const next=routeAt(routeProject(position,progress)).next,target=ROUTE_GUIDES[Math.min(next,ROUTE_GUIDES.length-1)];
  const early=buildDiagonalFinish(planner,position,Math.atan2(target.y-position.y,target.x-position.x),planner.modelCircles);
  if(early)return {...r,...early,start:1,stage:10};
 }

 if(!planner.canSegment(position,position))return fail('BLOCKED',4);
 const from=connectCell(planner,position);
 if(!from)return fail('BLOCKED',5);
 r.start=from.start;
 r.progress=routeProject(position,progress);
 const quick=quickFinish(planner,position,from.cell);
 if(quick)return {...r,...quick,stage:10};
 const escape=allowEscape&&escapeEntry(planner,position,from.cell);
 if(escape)return {...r,...escape,stage:15,escape:true};
 // the shortest A* path to any point of the finish line, then the reachable cell nearest the goal.
 const length=routeLength();
 let s=Infinity;void obstacle;
 while(Number.isFinite(s)){
  const {point,next}=routeAt(s);
  s+=DETOUR.step;
  if(next===ROUTE_GUIDES.length)s=Infinity;else if(s>length)s=length;
  r.tried++;
  const to=routeTailClear(planner,point,next)&&connectCell(planner,point);
  if(!to){r.blocked++;continue;}
  const grid=planner.plan(from.cell,to.cell);
  if(grid.status!=='OK'||grid.path.length>256){r.noPath++;continue;}
  const smooth=buildRejoin(planner,grid.path.length===1?[grid.path[0],grid.path[0]]:grid.path,position,point,next);
  if(smooth.status!=='OK'){r.curve++;continue;}
  return {...r,stage:next===ROUTE_GUIDES.length?10:9,path:grid.path,cost:grid.cost,smooth,rejoin:point};
 }
 {
  ++r.tried;
  const grid=planner.planToExit(from.cell);
  if(grid.status!=='OK'||grid.path.length>256)++r.noPath;
  else{
   const exit=grid.path.at(-1),point={x:(exit.x+.5)*MAP.cell,y:TERMINALS.goal.y};
   const laneCell=point.x<1400?{x:52,y:24}:{x:exit.x+1,y:exit.y},entry=centre(laneCell),finish={x:entry.x,y:TERMINALS.goal.y};
   // nav_run.h NAV_RUN_PREFER_RIGHT_LANE is 0.
   if(PREFER_RIGHT_LANE&&position.y>entry.y&&!planner.isBlocked(laneCell.x,laneCell.y)&&planner.canSegment(entry,finish)){
    ++r.tried;
    const lane=planner.plan(from.cell,laneCell);
    if(lane.status!=='OK'||lane.path.length>256)++r.noPath;
    else{
     const lanePath=lane.path.length===1?[lane.path[0],lane.path[0]]:lane.path;
     const smooth=buildRejoin(planner,lanePath,position,entry,ROUTE_GUIDES.length,[finish]);
     if(smooth.status==='OK')return {...r,stage:10,path:lane.path,cost:lane.cost,smooth,rejoin:finish};
     ++r.curve;
    }
    ++r.tried; // Firmware repeats the exit search to restore its shared path buffer.
   }
   const path=grid.path.length===1?[grid.path[0],grid.path[0]]:grid.path;
   const smooth=buildRejoin(planner,path,position,point,ROUTE_GUIDES.length);
   if(smooth.status==='OK')return {...r,stage:10,path:grid.path,cost:grid.cost,smooth,rejoin:point};
   ++r.curve;
   for(let x=0;x<MAP.cols;x++){
    if(x===exit.x||!planner.exitCell(x,EXIT_CELL.y))continue;
    ++r.tried;
    const other=planner.plan(from.cell,{x,y:EXIT_CELL.y});
    if(other.status!=='OK'||other.path.length>256){++r.noPath;continue;}
    const path=other.path.length===1?[other.path[0],other.path[0]]:other.path;
    const finish={x:(x+.5)*MAP.cell,y:TERMINALS.goal.y};
    const curve=buildRejoin(planner,path,position,finish,ROUTE_GUIDES.length);
    if(curve.status==='OK')return {...r,stage:10,path,cost:other.cost,smooth:curve,rejoin:finish};
    ++r.curve;
   }
  }
 }
 const endpoint=reachableEndpoint(planner,from);
 if(!endpoint.reachesGoal && same(endpoint.cell,from.cell))return fail('NO_PATH',7);
 const point=endpoint.point;
 ++r.tried;
 const grid=planner.plan(from.cell,endpoint.cell);
 if(grid.status!=='OK'||grid.path.length>256){++r.noPath;return fail('NO_PATH',7);}
 const path=grid.path.length===1?[grid.path[0],grid.path[0]]:grid.path;
 // A temporary endpoint has no proven continuation.
 if(!endpoint.reachesGoal&&path.some(cell=>(cell.x+.5)*MAP.cell<position.x-DETOUR.partialBacktrack))
  return fail('NO_PATH',7);
 const smooth=buildRejoin(planner,path,position,point,ROUTE_GUIDES.length);
 if(smooth.status==='OK')return {...r,stage:endpoint.reachesGoal?10:15,path:grid.path,cost:grid.cost,smooth,rejoin:point};
 ++r.curve;
 return r.curve?fail('CURVE_UNSAFE',8):r.noPath?fail('NO_PATH',7):fail('BLOCKED',6);
}
// Arbitrary browser destinations (no fixed route): the same guide search straight to the end point.
export function buildSmoothDetour(planner,path,options={}){
 const direct=buildSmoothPath(planner,path,options);
 if(direct.status==='OK'||!path||path.length<3||path.length>254)return direct;
 const nodes=path.map(centre);
 if(options.startPoint)nodes[0]={...options.startPoint};
 if(options.endPoint)nodes[nodes.length-1]={...options.endPoint};
 if(options.entryPoint)nodes.unshift({...options.entryPoint});
 const exits=options.exitPoints||(options.exitPoint?[options.exitPoint]:[]);
 for(const p of exits)nodes.push({...p});
 const chosen=chooseGuides(planner,nodes,null);
 if(!chosen)return direct;
 const result=buildSmoothPath(planner,path,{guidePoints:chosen.map(i=>({...nodes[i],source:Math.min(i,path.length-1)}))});
 return result.status==='OK'?{...result,alternativeGuides:true}:direct;
}
export class NavigationSimulation {
 constructor(){this.planner=new GridPlanner();this.start={x:Math.floor(TERMINALS.start.x/MAP.cell),y:5};this.goal={...EXIT_CELL};this.position={...TERMINALS.start};this.terminalGoal=true;this.revision=0;this.replan('Khởi tạo');}
 get goalPosition(){return this.terminalGoal?{...(this.rejoin?.y===TERMINALS.goal.y?this.rejoin:TERMINALS.goal)}:{x:(this.goal.x+.5)*25,y:(this.goal.y+.5)*25};}
 curveOptions(position,path){
  if(path.length===1)return {startPoint:position,endPoint:this.goalPosition};
  const options={startPoint:position,...(this.terminalGoal?{exitPoints:[this.goalPosition]}:{})};
  if(position.y<=MAP.clearance&&Math.abs(position.x-TERMINALS.start.x)<22&&path[0]?.x===Math.floor(TERMINALS.start.x/MAP.cell)&&path[0]?.y===5){delete options.startPoint;options.entryPoint=position;}
  return options;
 }
 // Remaining preferred corners ahead of the simulated robot.
 preferredGuides(position){
  if(!this.terminalGoal)return null;
  const start=ROUTE_GUIDES[0];
  if(Math.hypot(position.x-start.x,position.y-start.y)<.01)return ROUTE_GUIDES;
  if(!this.preferred||this.smooth!==this.preferred)return null;
  const source=this.preferred.points[this.curveCursor].source;
  return [{...position,source},...this.preferred.guides.slice(1).filter((p,i,all)=>i===all.length-1||p.source>source)];
 }
 useResult(result,reason,origin=this.position){
  const position=origin?{...origin}:{x:(this.start.x+.5)*25,y:(this.start.y+.5)*25};
  const destination=this.goalPosition,atGoal=Math.hypot(position.x-destination.x,position.y-destination.y)<.01;
  const curvePath=result.path.length===1&&!atGoal?[result.path[0],result.path[0]]:result.path;
  this.result=result;
  const guidePoints=result.status==='OK'&&!atGoal?this.preferredGuides(position):null;
  const preferred=guidePoints?buildSmoothPath(this.planner,curvePath,{guidePoints,exitSlack:true}):null;
  this.preferred=preferred?.status==='OK'?preferred:null;
  // On the fixed route: the firmware rule, rejoining behind the new obstacle.
  this.rejoin=atGoal&&this.terminalGoal?destination:null;
  let detour=null;
  if(!this.preferred&&this.terminalGoal&&!atGoal&&this.planner.dynamic.size&&this.obstacle){
   detour=planRejoin(this.planner,position,this.obstacle,this.progress||0);
   if(detour.status==='OK'){this.progress=detour.progress;this.rejoin=detour.rejoin;this.result={status:'OK',path:detour.path,cost:detour.cost};}
  }
  this.smooth=this.preferred||detour?.smooth||(result.status==='OK'&&!atGoal?buildSmoothDetour(this.planner,curvePath,this.curveOptions(position,result.path)):null);
  this.partial=detour?.stage===15;
  this.escape=detour?.escape?{entry:detour.rejoin,probe:0,finish:null}:null;
  if(this.smooth&&this.smooth.status!=='OK')this.result={...result,status:'CURVE_UNSAFE'};
  this.position=position;this.travelled=0;this.curveCursor=0;this.finished=result.status==='OK'&&atGoal;
  this.reason=reason;this.revision++;return this.result;
 }
 replan(reason){return this.useResult(this.planner.plan(this.start,this.goal),reason);}
 step(){
  if(this.result.status!=='OK'||!this.smooth||this.finished)return false;
  if(this.escape&&!this.escape.finish&&this.escape.probe<2*(MAP.cols-EXIT_OPEN.x0/MAP.cell))
   this.escape.finish=exitProbe(this.planner,this.escape.entry,this.escape.probe++);
  this.travelled=Math.min(this.smooth.length,this.travelled+10);
  const points=this.smooth.points;
  while(this.curveCursor+1<points.length-1&&points[this.curveCursor+1].s<=this.travelled)this.curveCursor++;
  const a=points[this.curveCursor],b=points[Math.min(points.length-1,this.curveCursor+1)],span=b.s-a.s,t=span>0?(this.travelled-a.s)/span:1;
  this.position={x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t};
  this.start={x:Math.floor(this.position.x/25),y:Math.floor(this.position.y/25)};
  if(this.position.y<=MAP.clearance)this.start.y=5;
  this.finished=this.travelled>=this.smooth.length;
  if(this.finished&&this.partial){
   if(this.escape){
    const finish=this.escape.finish;this.escape=null;
    const from={...this.start};
    if(finish&&this.planner.canSegment(this.position,finish)){
     const path=[from,{x:Math.floor(finish.x/MAP.cell),y:EXIT_CELL.y}];
     this.smooth=buildSmoothPath(this.planner,path,{guidePoints:[this.position,finish]});
     this.result={status:this.smooth.status,path,cost:0};this.rejoin=finish;this.partial=false;
    }else{
     const r=planRejoin(this.planner,this.position,this.obstacle,this.progress||0,false);
     this.result={status:r.status,path:r.path,cost:r.cost};this.rejoin=r.rejoin;this.smooth=r.smooth;this.partial=r.stage===15;
    }
    this.finished=false;this.travelled=0;this.curveCursor=0;this.revision++;return true;
   }
   this.finished=false;this.result.status='PARTIAL_END';
   this.reason='Đã dừng ở cuối đoạn A* · chưa đến đích';return true;
  }
  this.reason='Xe mô phỏng đi theo đường bo';return true;
 }
 obstacleOnRoute(){
  const ahead=(this.smooth?.points||[]).slice((this.curveCursor||0)+50,-50).filter(p=>p.y>150),candidates=[];
  for(const p of ahead){const cell={x:Math.floor(p.x/25),y:Math.floor(p.y/25)};if(!candidates.length||!same(cell,candidates.at(-1)))candidates.push(cell);}
  if(!candidates.length)return false;
  const choices=[candidates[Math.min(16,candidates.length-1)],candidates[Math.floor(candidates.length*.7)],candidates.at(-1),candidates[Math.floor(candidates.length/2)],candidates[0]];
  for(const cell of choices){
   if(this.planner.dynamic.has(index(cell.x,cell.y)))continue;
   this.planner.setDynamic(cell.x,cell.y);this.obstacle=centre(cell);
   const result=this.planner.plan(this.start,this.goal);
   if(result.status==='OK'&&buildSmoothDetour(this.planner,result.path,this.curveOptions(this.position,result.path)).status==='OK'){this.useResult(result,'Thêm vật cản trên tuyến');return true;}
   this.planner.setDynamic(cell.x,cell.y,false);
  }
  const cell=choices[0];this.planner.setDynamic(cell.x,cell.y);this.obstacle=centre(cell);this.replan('Thêm vật cản: chưa có đường bo khác');return true;
 }
 setPoint(which,cell){if(!['start','goal'].includes(which)||this.planner.isBlocked(cell.x,cell.y))return false;this[which]={...cell};if(which==='start')this.progress=0;if(which==='start')this.position={x:(cell.x+.5)*25,y:(cell.y+.5)*25};else this.terminalGoal=false;this.replan(which==='start'?'Đổi vị trí xe':'Đổi đích');return true;}
 editObstacle(cell,occupied){const vehicle={x:Math.floor(this.position.x/25),y:Math.floor(this.position.y/25)},destination={x:Math.floor(this.goalPosition.x/25),y:Math.floor(this.goalPosition.y/25)};if(!inside(cell.x,cell.y)||same(cell,this.start)||same(cell,this.goal)||same(cell,vehicle)||same(cell,destination))return false;this.planner.setDynamic(cell.x,cell.y,occupied);if(occupied)this.obstacle=centre(cell);this.replan(`${occupied?'Đã thêm':'Đã xóa'} vật cản tại X=${((cell.x+.5)*2.5).toFixed(2)}, Y=${((cell.y+.5)*2.5).toFixed(2)} cm; đã tính lại tuyến.`);return true;}
 clear(){this.planner.clearDynamic();this.obstacle=null;this.progress=0;return this.replan('Xóa vật cản mới');}
 snapshot(){return {source:'browser_simulation',units:'grid_cells',cell_mm:MAP.cell,map_units:'mm',map:MAP,revision:this.revision,start:this.start,goal:this.goal,position_mm:this.position,destination_mm:this.goalPosition,curve_units:'mm',curve:this.smooth?.points||[],travelled_mm:this.travelled,obstacles:[...this.planner.dynamic].sort((a,b)=>a-b).map(i=>({x:i%MAP.cols,y:Math.floor(i/MAP.cols)})),status:this.result.status,path:this.result.path};}
}
