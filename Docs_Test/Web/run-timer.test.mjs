import assert from 'node:assert/strict';
import {RunTimer} from '../../Web_Sim/run-timer.js';
const packet=(ms,phase=2,run=1,mode=2)=>({ms,ctrl:[mode,0,0],nav:[phase,0,0,0,0,0,0,0],route_info:[2,20,run]});
const timer=new RunTimer();
assert.equal(timer.display,'—');
timer.receive(packet(1000,1));timer.receive(packet(3000,1));
assert.equal(timer.display,'—');
timer.receive(packet(4000));timer.receive(packet(5200,7));timer.receive(packet(6400,6));
assert.equal(timer.display,'00:02.4'); // Includes planning and confirmation.
timer.receive({ms:6500,nav_route:{epoch:3}});
timer.receive(packet(7200));assert.equal(timer.display,'00:03.2');
timer.receive(packet(8500,3));assert.equal(timer.display,'00:04.5');
timer.receive(packet(10000,3));assert.equal(timer.display,'00:04.5');
timer.receive({ms:11000,nav_trace:{id:99,start_ms:3900,total:1,offset:0,reason:1,rows:[[99999]]}});
assert.equal(timer.display,'00:04.5');
timer.receive({ms:11500,nav_trace:{id:1,start_ms:1000,total:1,offset:0,reason:1,rows:[[99999]]}});
assert.equal(timer.display,'00:04.5');
timer.receive({ms:12000,nav_trace:{id:1,start_ms:3900,total:2,offset:1,reason:1,rows:[[4832]]}});
assert.equal(timer.display,'00:04.8');assert(timer.exact);
timer.receive(packet(13000,1));assert.equal(timer.display,'—');
timer.receive(packet(14000,2,2));timer.receive(packet(15000,2,2,0));
assert.equal(timer.display,'00:01.0');assert(timer.finished);
timer.receive(packet(100,1,0));assert.equal(timer.display,'—'); // MCU reset.
timer.receive(packet(0xffffff00));timer.receive(packet(500));
assert.equal(timer.elapsedMs,756); // Board clock rollover.
timer.reset();timer.receive(packet(100));timer.receive(packet(200,4));
assert.equal(timer.outcome,'Dừng do lỗi');
timer.reset();timer.receive({ms:100,ctrl_mode:2,nav:[2,0,0,0,0,0,0,0]});
timer.receive(packet(300));assert.equal(timer.elapsedMs,200); // First run ID preserves start.
timer.stop('Ngắt kết nối');timer.receive(packet(500));assert.equal(timer.elapsedMs,200);
console.log('PASS: run timer, planning pauses, completion, STOP, trace correction, new run, reset and rollover.');
