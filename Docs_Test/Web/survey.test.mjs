// Survey frames from the firmware formatter -> dashboard validator and store.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {LineDecoder,validSurveyFrame} from '../../Web_Sim/protocol.js';
import {SurveyStore,sampleSurvey,hitPoint} from '../../Web_Sim/survey-map.js';
const frames=[],store=new SurveyStore();let bad=0;
new LineDecoder(f=>frames.push(f),()=>bad++).push(readFileSync(join(tmpdir(),'robot_survey.jsonl')));
assert.equal(bad,0);assert.equal(frames.length,3);
for(const f of frames){assert(validSurveyFrame(f));assert(store.accept(f.survey));}
assert(store.complete&&store.steps.length===19&&store.check.length===5);
assert.deepEqual(store.check[0],[65535,10,-800,15]);
// A lost frame is noticed, an empty flash is a complete copy of nothing.
store.reset();store.accept(frames[0].survey);assert.equal(store.accept(frames[2].survey),false);
assert(store.accept({count:0,offset:0,steps:[]})&&store.complete);
assert(!validSurveyFrame({...frames[0],survey:{...frames[0].survey,count:65}}));
assert(!validSurveyFrame({...frames[0],survey:{...frames[0].survey,steps:[[1,2,3]]}}));
const sample=sampleSurvey();assert(sample.length>30&&sample.length<=64);
assert(validSurveyFrame({v:1,ms:0,survey:{count:sample.length,offset:0,steps:sample.slice(0,8)}}));
assert.equal(hitPoint([0,0,0,0,0,0,0],0),null);
// Live map: each new valid sample leaves one dot; repeats and bad samples do not.
const {LiveState}=await import('../../Web_Sim/live-state.js');
const live=new LiveState();live.setMode('serial');
const packet=(ms,sample,status=0,run=1)=>({v:1,ms,motion_rev:139,ctrl:[2,1,0],nav:[2,0,1500,300,-900,0,2,0],route_info:[1,0,run],
 vl_live:[[1,status?0:1,100,status,10,sample],[1,0,0,4,10,0],[1,0,0,4,10,0],[1,0,0,4,10,0]]});
live.receive(packet(1000,1),1000);live.receive(packet(1400,1),1400);
assert.equal(live.scan.length,1);
assert(Math.abs(live.scan[0].x-(1500+160*Math.cos(-Math.PI/2-1.00356432)))<.5);
live.receive(packet(1800,2,4),1800);assert.equal(live.scan.length,1);
live.receive(packet(2200,3),2200);assert.equal(live.scan.length,2);
live.receive(packet(2600,4,0,2),2600);assert.equal(live.scan.length,1);
live.clearTrail();assert.equal(live.scan.length,0);
// Lost answers are asked for again, a few times, and not while parts arrive.
const {Retry}=await import('../../Web_Sim/retry.js');
let asked=0;const retry=new Retry({send:()=>++asked,wait:100,limit:2});
assert(!retry.tick(1,0,0)&&!retry.tick(1,0,99)&&asked===0);
retry.tick(1,0,100);assert.equal(asked,1);
retry.tick(1,8,150);retry.tick(1,8,249);assert.equal(asked,1);
retry.tick(1,8,250);assert.equal(asked,2);
assert(retry.tick(1,8,350)&&asked===2);
assert(!retry.tick(null,0,400));retry.tick(2,0,500);retry.tick(2,0,600);assert.equal(asked,3);
console.log('survey frames OK');
