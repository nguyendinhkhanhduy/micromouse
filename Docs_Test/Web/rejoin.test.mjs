// Needs os.tmpdir()/robot_rejoin_reference.jsonl from `obstacle_rejoin_test json`.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {GridPlanner,NavigationSimulation,planRejoin,RECTANGLES,MAP} from '../../Web_Sim/nav-planner.js';
import {LiveState,avoidSummary} from '../../Web_Sim/live-state.js';
import {validNavLiveFrame} from '../../Web_Sim/protocol.js';
const cases=readFileSync(join(tmpdir(),'robot_rejoin_reference.jsonl'),'utf8').trim().split('\n').map(x=>JSON.parse(x));
assert(cases.length>30);
const planner=new GridPlanner(),stages=new Set();let ok=0,laneRoutes=0;
const gap=(p,[x0,y0,x1,y1])=>Math.hypot(Math.max(x0-p.x,p.x-x1,0),Math.max(y0-p.y,p.y-y1,0));
// Approximate screenshot geometry. The upper red hit is a measured obstacle.
for(const hits of [[[1250,1055]],[[1250,1055],[1337,585]]]){
 const map=new GridPlanner();
 for(const [x,y] of hits)map.setDynamic(Math.floor(x/25),Math.floor(y/25));
 const sim=new NavigationSimulation();
 sim.planner=map;sim.obstacle={x:hits[0][0],y:hits[0][1]};sim.preferred=null;
 sim.start={x:49,y:27};sim.position={x:1227,y:693};sim.terminalGoal=true;
 sim.replan('finish detour');
 for(let i=0;i<1000&&!sim.finished;i++)assert(sim.step());
 assert(sim.finished);assert.equal(sim.position.y,-200);
}
for(const c of cases){
 planner.clearDynamic();for(const [x,y] of c.cells)planner.setDynamic(x,y);
 const r=planRejoin(planner,{x:c.x,y:c.y},{x:c.ox,y:c.oy});
 const plan=[r.stage,r.start,r.tried,r.blocked,r.noPath,r.curve,Math.round(r.rejoin?.x??0),Math.round(r.rejoin?.y??0)];
 assert.deepEqual(plan.slice(0,6),c.plan.slice(0,6),JSON.stringify(c));
 for(const i of [6,7])assert(Math.abs(plan[i]-c.plan[i])<=1); // float32 vs double rounding
 stages.add(r.stage);
 if(r.status!=='OK')continue;
 ok++;assert(Math.abs(r.smooth.length-c.length)<.5);assert(r.smooth.minRadius===0||r.smooth.minRadius>=59.99);
 const p=r.smooth.points;
 if(r.rejoin.x===1312.5&&r.tried===2){
  ++laneRoutes;
  for(const q of p)if(q.y<500)assert(Math.abs(q.x-1312.5)<.01);
 }
 const end=r.stage===9?{x:1300,y:-200}:r.rejoin;
 assert(Math.hypot(p[0].x-c.x,p[0].y-c.y)<.01&&Math.hypot(p.at(-1).x-end.x,p.at(-1).y-end.y)<.01);
 for(const q of p){
  assert(gap(q,RECTANGLES[0])>77.99);
  for(const rect of [...RECTANGLES.slice(1),...c.cells.map(([x,y])=>[25*x,25*y,25*x+25,25*y+25])])assert(gap(q,rect)>77.99);
 }
}
assert(ok>5&&ok<cases.length);
// With the proximity cost the exit is the short bottleneck between the two right blocks.
{
 const sealed=new GridPlanner();for(let x=56;x<72;x++)sealed.setDynamic(x,8);
 const r=planRejoin(sealed,{x:1300,y:700},{x:1300,y:900});
 assert.equal(r.status,'OK');assert.equal(r.rejoin.x,1312.5);assert.equal(r.tried,0);++laneRoutes;
 assert(sealed.canSegment({x:1300,y:700},r.rejoin,MAP.clearance));
}
assert(laneRoutes>0);
// Telemetry extension: schema, summary, obstacle list and stale route.
const frame=(plan,extra={})=>({v:1,ms:1000,motion_rev:72,nav_live:1,ctrl:[2,1,0],nav:[2,0,1200,700,0,1,81,20],drive:[0,0,0,0],nav_avoid:[1,8,1,1],route_info:[10,2,1],vl_live:Array.from({length:4},()=>[1,1,200,0,0,1]),avoid_diag:[2,1,1290,620,0,160,0,0],avoid_plan:plan,...extra});
assert(validNavLiveFrame(frame([9,2,4,0,0,3,1300,286])));
assert(validNavLiveFrame(frame(undefined)));
for(const bad of [[9,2,4],[24,0,0,0,0,0,0,0],[1,4,0,0,0,0,0,0],[1,0,0,0,0,0,9999,0],[1,0,0,0,0,.5,0,0]])assert(!validNavLiveFrame(frame(bad)));
const state=new LiveState();state.setMode('serial');state.receive(frame([9,2,4,0,0,3,1300,286]),0);
assert.deepEqual(state.obstacles,[{x:1290,y:620}]);assert.match(avoidSummary(state.avoidPlan),/nhập lại X 130.0 \/ Y 28.6/);
state.receive(frame([1,0,0,0,0,0,0,0],{ms:1100,avoid_diag:[0,1,1400,620,0,0,0,0]}),100);
assert.equal(state.obstacles.length,1); // unconfirmed echo is not an obstacle
state.receive(frame([7,1,5,1,4,0,0,0],{ms:1200,route_info:[11,0,1]}),200);
assert.equal(state.route.length,0);assert.match(avoidSummary(state.avoidPlan),/hành lang bị cắt.*không có đường 4/);
console.log(`PASS: C/JS rejoin decisions agree on ${cases.length} poses (${ok} routes, stages ${[...stages].sort((a,b)=>a-b)}); avoid_plan schema and dashboard state.`);
