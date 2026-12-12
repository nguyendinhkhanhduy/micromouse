import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {GridPlanner,NavigationSimulation,MAP} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner(),start={x:12,y:5},goal={x:52,y:5};
let baseline=planner.plan(start,goal);
assert.equal(baseline.status,'OK');assert.equal(baseline.path.length,81);assert.equal(baseline.cost,1098);assert.equal(baseline.turns,12);
const blocked=baseline.path[20];
planner.setDynamic(blocked.x,blocked.y);
const detour=planner.plan(start,goal);assert.equal(detour.status,'OK');assert.equal(detour.path.length,86);
assert(!detour.path.some(p=>p.x===blocked.x&&p.y===blocked.y));
for(let i=1;i<detour.path.length;i++)assert(planner.canStep(detour.path[i-1].x,detour.path[i-1].y,detour.path[i].x,detour.path[i].y));
planner.clearDynamic();for(let x=0;x<MAP.cols;x++)planner.setDynamic(x,24);
assert.deepEqual(planner.plan(start,goal),{status:'NO_PATH',path:[],cost:0});
planner.clearDynamic();assert.equal(planner.plan(start,goal).status,'OK');
assert.equal(planner.plan({x:-1,y:0},goal).status,'INVALID');
assert.equal(planner.plan({x:0,y:0},goal).status,'BLOCKED');
assert.deepEqual(planner.plan(start,start).path,[start]);
const sim=new NavigationSimulation();assert(sim.step());const current={...sim.start};
assert(sim.obstacleOnRoute());assert.deepEqual(sim.result.path[0],current);assert(sim.revision>=2);
assert(!sim.editObstacle(sim.start,true));assert(!sim.setPoint('goal',{x:0,y:0}));
assert.equal(sim.snapshot().source,'browser_simulation');
for(let x=0;x<MAP.cols;x++)sim.planner.setDynamic(x,24);sim.replan('wall');
assert.equal(sim.result.status,'NO_PATH');assert.equal(sim.result.path.length,0);assert.equal(sim.step(),false);
sim.clear();assert.equal(sim.result.status,'OK');
// Independent full eight-heading Dijkstra.
const stepCost=(map,k,x,y,nx,ny)=>(k<4?10:14)+((map.proximityPenalty(x,y)+map.proximityPenalty(nx,ny)+1)>>1);
function headingOracle(map,s,g){
 if(s.x===g.x&&s.y===g.y)return [0,0];
 const steps=[[1,0],[0,1],[-1,0],[0,-1],[1,1],[-1,1],[-1,-1],[1,-1]];
 const best=new Float64Array(MAP.cols*MAP.rows*8).fill(Infinity),heap=[];
 const push=item=>{heap.push(item);let i=heap.length-1;while(i){const p=(i-1)>>1;if(heap[p][0]<=item[0])break;heap[i]=heap[p];i=p;}heap[i]=item;};
 const pop=()=>{const top=heap[0],tail=heap.pop();if(heap.length){let i=0;while(i*2+1<heap.length){let c=i*2+1;if(c+1<heap.length&&heap[c+1][0]<heap[c][0])c++;if(heap[c][0]>=tail[0])break;heap[i]=heap[c];i=c;}heap[i]=tail;}return top;};
 const add=(x,y,k,value)=>{const state=(y*MAP.cols+x)*8+k;if(value<best[state]){best[state]=value;push([value,x,y,k]);}};
 steps.forEach(([dx,dy],k)=>{if(map.canStep(s.x,s.y,s.x+dx,s.y+dy))add(s.x+dx,s.y+dy,k,stepCost(map,k,s.x,s.y,s.x+dx,s.y+dy)*8192);});
 while(heap.length){
  const [value,x,y,before]=pop();if(value!==best[(y*MAP.cols+x)*8+before])continue;
  if(x===g.x&&y===g.y)return [Math.floor(value/8192),value%8192];
  steps.forEach(([dx,dy],k)=>{if(map.canStep(x,y,x+dx,y+dy))add(x+dx,y+dy,k,value+stepCost(map,k,x,y,x+dx,y+dy)*8192+(before!==k?1:0));});
 }
 return null;
}
const secondaryMap=new GridPlanner(),free=[];
for(let y=0;y<MAP.rows;y++)for(let x=0;x<MAP.cols;x++)if(!secondaryMap.isBlocked(x,y))free.push({x,y});
const pairs=[[start,goal],...Array.from({length:24},(_,i)=>[free[(i*17)%free.length],free[(i*31+7)%free.length]])];
for(const [s,g] of pairs){
 const result=secondaryMap.plan(s,g),oracle=headingOracle(secondaryMap,s,g);
 if(!oracle)assert.equal(result.status,'NO_PATH');
 else {assert.equal(result.status,'OK');assert.deepEqual([result.cost,result.turns],oracle);}
}
secondaryMap.setDynamic(blocked.x,blocked.y);
const secondaryDetour=secondaryMap.plan(start,goal);
assert.deepEqual([secondaryDetour.cost,secondaryDetour.turns],headingOracle(secondaryMap,start,goal));
console.log('PASS: shortest cost and minimum turn count agree with independent eight-heading Dijkstra for the route, 24 other pairs and a dynamic detour.');
console.log('PASS: dynamic detour, clear, no-path removes old route, current-position replanning and simulated stepping.');
// Build Docs_Test/Firmware/nav_browser_reference.c and write its JSON to this temp path first.
const reference=JSON.parse((await fs.readFile(join(tmpdir(),'robot_nav_reference.json'),'utf8')).replace(/^\uFEFF/,''));
const parity=new GridPlanner(),steps=[[1,0],[0,1],[-1,0],[0,-1],[1,1],[-1,1],[-1,-1],[1,-1]];
for(let scenario=0;scenario<reference.length;scenario++){
 if(scenario===1)parity.setDynamic(blocked.x,blocked.y);
 if(scenario===2){parity.clearDynamic();for(let x=0;x<MAP.cols;x++)parity.setDynamic(x,24);}
 for(let y=0;y<MAP.rows;y++)for(let x=0;x<MAP.cols;x++){
  let mask=parity.isBlocked(x,y)?256:0;
  steps.forEach(([dx,dy],k)=>{if(parity.canStep(x,y,x+dx,y+dy))mask|=1<<k;});
  assert.equal(mask,reference[scenario].cells[y*MAP.cols+x],`C geometry scenario ${scenario} at ${x},${y}`);
 }
 const result=parity.plan(start,goal);
 assert.equal(result.status,['OK','INVALID','BLOCKED','NO_PATH','CAPACITY'][reference[scenario].result]);
 assert.deepEqual(result.path.map(p=>[p.x,p.y]),reference[scenario].path);
}
console.log('PASS: every grid cell, all eight movement edges and complete paths match STM32 C in baseline, detour and blocked-wall scenarios.');
