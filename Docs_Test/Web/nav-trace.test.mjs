import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import {join} from 'node:path';
import {tmpdir} from 'node:os';
import {NavTracePanel,navTraceCSV,navTraceSummary,NAV_TRACE_STORAGE} from '../../Web_Sim/nav-trace.js';
import {LineDecoder,validNavTraceFrame} from '../../Web_Sim/protocol.js';
const frames=(await fs.readFile(join(tmpdir(),'robot_nav_trace.jsonl'),'utf8')).replace(/^\uFEFF/,'').trim().split(/\r?\n/).map(JSON.parse);
assert(frames.length>2);frames.forEach(f=>assert(validNavTraceFrame(f)));
const saved={document:globalThis.document,localStorage:globalThis.localStorage};
const nodes=new Map(),node=id=>{if(!nodes.has(id))nodes.set(id,{textContent:'',disabled:true});return nodes.get(id);};
const section={querySelector:node};globalThis.document={createElement:()=>section};
const storage=new Map();globalThis.localStorage={getItem:k=>storage.get(k)||null,setItem:(k,v)=>storage.set(k,v)};
const sent=[],panel=new NavTracePanel({after:{after(){}},connected:()=>true,send:p=>sent.push(p)});
panel.accept({nav_trace_status:[1,1,200,100,0,0,0]});assert.match(node('#nav-trace-status').textContent,/Đang tự thu/);
node('#nav-trace-replay').onclick();assert.equal(sent.length,0);
const decoder=new LineDecoder(f=>panel.accept(f),()=>assert.fail('C trace JSON rejected'));
for(const f of [...frames].reverse()){
 const bytes=new TextEncoder().encode(JSON.stringify(f)+'\n');for(let offset=0;offset<bytes.length;offset+=17)decoder.push(bytes.slice(offset,offset+17));
}
assert.equal(panel.rows.size,frames[0].nav_trace.total);assert.equal(node('#nav-trace-export').disabled,false);
assert.match(node('#nav-trace-status').textContent,/Đã nhận đủ/);
const rows=panel.list(),csv=navTraceCSV(panel.meta,rows),lines=csv.trim().split('\n'),headers=lines[0].split(',');
assert.equal(lines.length,rows.length+1);
const first=Object.fromEntries(headers.map((k,i)=>[k,lines[1].split(',')[i]]));
assert.equal(Number(first.y_mm),-50);assert.equal(Number(first.cruise_mm_s),700);
assert.equal(Number(first.left_pwm_pct),75);assert.equal(Number(first.curvature_per_mm),.012);
assert.equal(Number(first.left_kp),.2);assert.equal(Number(first.firmware),52);assert.equal(Number(first.imu_retries),0);
const last=Object.fromEntries(headers.map((k,i)=>[k,lines.at(-1).split(',')[i]]));
assert.equal(Number(last.time_s),120.023);assert.equal(Number(last.clipped),1);assert.equal(Number(last.end_error),5);assert.equal(Number(last.imu_retries),2);assert.equal(Number(last.limited_tracking),1);
assert(navTraceSummary(panel.meta,rows).duration>120);assert(storage.has(NAV_TRACE_STORAGE));
panel.accept(frames[0]);assert.equal(panel.rows.size,rows.length); // idempotent replay
const restored=new NavTracePanel({after:{after(){}},connected:()=>true,send:p=>sent.push(p)});
assert.equal(restored.rows.size,rows.length);assert.match(node('#nav-trace-status').textContent,/khôi phục/);
const partial=new NavTracePanel({after:{after(){}},connected:()=>true,send:p=>sent.push(p)});partial.reset(1);
for(const f of frames.slice(1))partial.accept(f);
assert(node('#nav-trace-export').disabled);assert.match(node('#nav-trace-status').textContent,/Thiếu dữ liệu/);
node('#nav-trace-replay').onclick();assert.equal(sent.at(-1),'H');assert.equal(partial.rows.size,0);
frames.forEach(f=>partial.accept(f));assert.equal(node('#nav-trace-export').disabled,false);
const lostTail=new NavTracePanel({after:{after(){}},connected:()=>true,send:p=>sent.push(p)});lostTail.reset(1);
frames.slice(0,-1).forEach(f=>lostTail.accept(f));const kept=lostTail.rows.size,countSent=sent.length;
node('#nav-trace-replay').onclick();assert.equal(sent.length,countSent);assert.equal(lostTail.rows.size,kept);
lostTail.accept({nav_trace_status:[1,3,frames[0].nav_trace.total,400,3,5,0]});
node('#nav-trace-replay').onclick();assert.equal(sent.at(-1),'H');assert.equal(lostTail.rows.size,0);
// A reboot can reuse run id 1; a new recording must not merge restored rows.
partial.accept({nav_trace_status:[1,1,1,100,0,0,0]});assert.equal(partial.rows.size,0);assert(node('#nav-trace-export').disabled);
assert(!validNavTraceFrame({...frames[0],nav_trace:{...frames[0].nav_trace,rows:[[1,2]]}}));
assert.throws(()=>navTraceCSV(frames[0].nav_trace,[]));
Object.assign(globalThis,saved);
console.log('PASS: actual C chunks decode, variable timestamps/units/flags, frozen config, missing/out-of-order/replayed packets, CSV, persistence and reboot identity.');
