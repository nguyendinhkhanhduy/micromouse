// dashboard: route prefix, late (old epoch) packets, missing chunks, stage labels, display-only filter.
import assert from 'node:assert/strict';
import {LiveState,AVOID_STAGES,avoidSummary} from '../../Web_Sim/live-state.js';
import {validRouteFrame,validNavLiveFrame} from '../../Web_Sim/protocol.js';
const chunk=(epoch,total,offset,length,ms=1000)=>({v:1,ms,nav_route:{epoch,total,offset,points:Array.from({length},(_,i)=>[300+epoch+offset+i,100])}});
assert(validRouteFrame(chunk(5,34,0,16))&&!validRouteFrame(chunk(5,34,0,17)));
// Prefix grows with contiguous chunks and stops at a gap.
{
 const s=new LiveState();s.setMode('serial');
 s.receive(chunk(5,34,0,16),0);assert.equal(s.routePrefix.length,16);assert.equal(s.route.length,0);
 s.receive(chunk(5,34,32,2),1);assert.equal(s.routePrefix.length,16); // gap 16..31: nothing drawn across it
 s.receive(chunk(5,34,16,16),2);assert.equal(s.route.length,34);assert.equal(s.routePrefix.length,34);
}
// A late packet of an older route never replaces the newer route or its prefix.
{
 const s=new LiveState();s.setMode('serial');
 s.receive(chunk(8,34,0,16,1000),0);s.receive(chunk(9,34,0,16,1100),1);
 assert.equal(s.routeEpoch,9);const before=s.routePrefix.map(p=>p.x).join();
 s.receive(chunk(8,34,16,16,1200),2); // late chunk of epoch 8
 assert.equal(s.routeEpoch,9);assert.equal(s.routePrefix.map(p=>p.x).join(),before);assert.equal(s.route.length,0);
 s.receive(chunk(9,34,16,16,1300),3);s.receive(chunk(9,34,32,2,1400),4);assert.equal(s.route.length,34);
 // an old status frame (route_info) cannot bring the old epoch back either
 const frame={v:1,ms:1500,motion_rev:104,nav_live:1,ctrl:[2,1,0],nav:[2,0,1200,700,0,1,81,20],drive:[0,0,0,0],nav_avoid:[1,8,1,1],
  route_info:[8,34,1],vl_live:Array.from({length:4},()=>[1,1,200,0,0,1]),nav_warning:0,avoid_diag:[0,0,0,0,0,0,0,0],avoid_plan:[0,0,0,0,0,0,0,0]};
 s.receive(frame,5);assert.equal(s.routeEpoch,9);assert.equal(s.route.length,34);
 // epoch counter wrap: 0 is newer than 0xFFFFFFFF
 assert(LiveState.isOlder(0xfffffffe,1)&&!LiveState.isOlder(1,0xfffffffe)&&!LiveState.isOlder(5,null));
}
// A replan to a new epoch starts a fresh prefix, and a changed total restarts it.
{
 const s=new LiveState();s.setMode('serial');
 s.receive(chunk(3,34,0,16),0);s.receive(chunk(4,20,0,16,1100),1);
 assert.equal(s.routeEpoch,4);assert.equal(s.routePrefix.length,16);assert.equal(s.route.length,0);
 s.receive(chunk(4,20,16,4,1200),2);assert.equal(s.route.length,20);
}
// Every stage the firmware can report has a label, and the new ones are distinct.
assert.equal(AVOID_STAGES.length,24);
for(let i=1;i<AVOID_STAGES.length;++i)assert(AVOID_STAGES[i]&&AVOID_STAGES.indexOf(AVOID_STAGES[i])===i,`stage ${i}`);
for(const [stage,text] of [[18,/hành lang phía sau/],[19,/hết số lần lùi/],[20,/Đang lùi/],[21,/chờ bánh/],[22,/chưa kiểm chứng/],[23,/đứng yên chờ/]])
 assert.match(avoidSummary([stage,0,0,0,0,0,0,0]),text);
const live=(stage)=>({v:1,ms:1,motion_rev:104,nav_live:1,ctrl:[2,1,0],nav:[2,0,1200,700,0,1,81,20],drive:[0,0,0,0],nav_avoid:[1,8,1,1],
 route_info:[10,2,1],vl_live:Array.from({length:4},()=>[1,1,200,0,0,1]),nav_warning:0,avoid_diag:[0,0,0,0,0,0,0,0],avoid_plan:[stage,0,0,0,0,0,0,0]});
for(const ok of [0,17,20,22,23])assert(validNavLiveFrame(live(ok)),`stage ${ok}`);
assert(!validNavLiveFrame(live(24)));
// Obstacles: the locked block plus an unverified surface are both kept, no more than three.
{
 const s=new LiveState();s.setMode('serial');
 for(const [i,x] of [1200,1500,1500,900,600].entries())
  s.receive({...live(0),ms:10+i,avoid_diag:[1,0,x,620,0,0,0,0]},i);
 assert.deepEqual(s.obstacles.map(o=>o.x),[1500,900,600]);
}
// confidence_samples: optional (old firmware omits it), 0-2 integer.
for(const ok of [undefined,0,1,2])assert(validNavLiveFrame({...live(0),...(ok===undefined?{}:{confidence_samples:ok})}),`confidence ${ok}`);
for(const bad of [3,-1,1.5,'1'])assert(!validNavLiveFrame({...live(0),confidence_samples:bad}),`confidence ${bad}`);
// The map pose is the latest reported one, with no delayed interpolation.
{
 const s=new LiveState();s.setMode('serial');
 const f=(ms,x)=>({...live(0),ms,nav:[2,0,x,700,0,1,81,20]});
 s.receive(f(1000,1000),0);s.receive(f(1100,1100),100);
 assert.equal(s.sample(150).pose.x,1100);
}
console.log('PASS: route prefix, late old-epoch packets, gaps, wrap, stage labels 0-23, confidence_samples, latest pose and the obstacle list.');
