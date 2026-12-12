import assert from 'node:assert/strict';
import {avoidSummary} from '../../Web_Sim/live-state.js';
import {RunTimer} from '../../Web_Sim/run-timer.js';

for(const stage of [4,5,7,8,16,18,19])
 assert.match(avoidSummary([stage,1,0,0,0,0,0,0],7),/Đang thử lại/);
const timer=new RunTimer();
const packet=(ms,phase)=>({ms,ctrl:[2,0,0],nav:[phase,0,0,0,0,0,0,0],route_info:[1,0,1]});
timer.receive(packet(1000,2));
timer.receive(packet(10000,7));
assert.equal(timer.elapsedMs,9000);
assert.equal(timer.finished,false);
timer.receive(packet(11000,2));
timer.receive(packet(12000,3));
assert.equal(timer.finished,true);
console.log('PASS: persistent retry labels and run timer continue until the goal.');
