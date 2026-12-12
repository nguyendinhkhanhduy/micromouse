// Run with Node 20+: node test.mjs. No dependencies; no hardware needed.
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import vm from 'node:vm';
import {Blob} from 'node:buffer';
const read=name=>fs.readFile(new URL("../../Web_Sim/"+name,import.meta.url),'utf8');
const load=async name=>import(new URL("../../Web_Sim/"+name,import.meta.url).href);
const {validFrame,LineDecoder}=await load('protocol.js');
const frame={v:1,seq:1,ms:1000,vl:Array.from({length:4},()=>[1,1,250,0,0]),imu:[1,0,0,16384,0,0,131,-3920],ir:[1,0,0,1],enc:[65530,123],motor:[0,0,0],status:[1,0,0,0]};
assert(validFrame(frame));assert(!validFrame({...frame,v:2}));assert(!validFrame({...frame,vl:[frame.vl[0]]}));assert(!validFrame({...frame,imu:[1,NaN]}));
let frames=[],errors=0;const decoder=new LineDecoder(d=>frames.push(d),()=>errors++),text=JSON.stringify(frame)+'\r\n'+JSON.stringify({...frame,seq:2})+'\n',bytes=new TextEncoder().encode(text);
for(let i=0;i<bytes.length;i+=7)decoder.push(bytes.slice(i,i+7));
assert.equal(frames.length,2);assert.equal(frames[1].seq,2);decoder.push(new TextEncoder().encode('broken\n{"v":2}\n'));assert.equal(errors,2);decoder.push(new TextEncoder().encode('x'.repeat(17000)));assert.equal(decoder.buffer,'');assert.equal(errors,3);decoder.push(new TextEncoder().encode(JSON.stringify(frame)+'\n'));assert.equal(frames.length,3);
console.log('PASS: telemetry schema, split packets, CRLF, invalid JSON, oversized input and recovery.');

// Exercise all mesh and camera matrix paths without requiring a GPU.
let calls=0,matrices=0;const gl=new Proxy({getShaderParameter:()=>true,getProgramParameter:()=>true,createShader:()=>({}),createProgram:()=>({}),createBuffer:()=>({}),getUniformLocation:()=>({}),getAttribLocation:()=>0,uniformMatrix4fv:(_,__,m)=>{assert.equal(m.length,16);assert([...m].every(Number.isFinite));matrices++;},bufferData:(_,a)=>assert([...a].every(Number.isFinite)),drawArrays:(_,__,n)=>{assert(n>0);calls++;}},{get:(t,k)=>k in t?t[k]:typeof k==='string'&&k.toUpperCase()===k?1:()=>{}});
globalThis.devicePixelRatio=1;globalThis.ResizeObserver=class{observe(){}};
const {RobotView}=await load('robot3d.js');const robot=new RobotView({width:600,height:335,clientWidth:600,clientHeight:335,getContext:()=>gl,addEventListener:()=>{}});robot.tilt=[.2,-.3,1];robot.ranges=[120,200,null,400];robot.wheels=[1,-2];robot.render();robot.reset();assert(calls>100&&matrices>100);
console.log('PASS: 3D mesh generation, finite transforms, sensor beams and camera reset (GPU rendering not tested).');

// UI state tests use a fake DOM; this is not browser/visual QA.
const elements=new Map(),timers=[];
function element(key){if(!elements.has(key)){const children=new Map();elements.set(key,{textContent:'',innerHTML:'',className:'',style:{},value:'9600',clientWidth:400,clientHeight:150,width:400,height:150,disabled:false,classList:{toggle(){},add(){},remove(){}},querySelector:s=>{if(!children.has(s))children.set(s,{textContent:'',innerHTML:'',style:{}});return children.get(s);},replaceWith(){},getContext:()=>new Proxy({},{get:()=>()=>{}})});}return elements.get(key);}
const ctx=vm.createContext({document:{querySelector:element,createElement:()=>({click(){}})},window:{addEventListener(){}},navigator:{},RobotView:class{constructor(){this.wheels=[0,0];}render(){}reset(){}},validFrame,LineDecoder,TextDecoder,TextEncoder,URL,Blob,performance:{now:()=>1000},Date,devicePixelRatio:1,setInterval:fn=>{timers.push(fn);return timers.length;},clearInterval(){},setTimeout(){},clearTimeout(){},fixture:frame});
ctx.RemotePad=class{constructor(options){this.send=options.send;this.section={querySelector:element};}stop(){}queueTuning(){}acceptIdentification(){}};
ctx.PIDPanel=class{accept(){}};ctx.validPidFrame=(d)=>Array.isArray(d?.pid);
ctx.IdentificationPanel=class{accept(){}};ctx.validIdentFrame=(d)=>!!d?.sysid;
ctx.document.head={append(){}};
const app=(await read('app.js')).replace(/^import .*;$/mg,'');new vm.Script(app).runInContext(ctx);
await vm.runInContext("document.querySelector('#demo').onclick()",ctx);
assert.match(element('#connection').innerHTML,/MÔ PHỎNG/);assert.equal(element('#ready').textContent,'4 / 4');assert.match(element('#source').textContent,/mô phỏng/);
vm.runInContext('consume(fixture)',ctx);assert.equal(element('#az').textContent,'1.000');assert.equal(element('#gz').textContent,'1.00');assert.equal(element('#enc-left').textContent,'65530 counts');
await vm.runInContext("document.querySelector('#demo').onclick()",ctx);assert.match(element('#connection').innerHTML,/NGẮT/);
console.log('PASS: demo start/stop, source labels, telemetry rendering and MPU unit conversion.');
await vm.runInContext(`
 mode='serial';records=[];
 globalThis.txWrites=[];globalThis.txReleases=0;
 port={writable:{getWriter:()=>({write:async bytes=>txWrites.push(new TextDecoder().decode(bytes)),releaseLock:()=>++txReleases})}};
 remotePad.send('1F');
`,ctx);
const txRecord=vm.runInContext('records[0]',ctx);
assert.equal(txRecord.event,'tx');assert.equal(txRecord.command,'1F');
assert(Number.isFinite(Date.parse(txRecord.sent_at)));assert(Number.isFinite(Date.parse(txRecord.completed_at)));
assert.equal(vm.runInContext('txWrites[0]',ctx),'1F');assert.equal(vm.runInContext('txReleases',ctx),1);
vm.runInContext("port.writable.getWriter=()=>({write:async()=>{throw Error('serial failed');},releaseLock:()=>++txReleases})",ctx);
await assert.rejects(vm.runInContext("remotePad.send('S')",ctx),/serial failed/);
assert.equal(vm.runInContext('records.length',ctx),1);assert.equal(vm.runInContext('txReleases',ctx),2);
console.log('PASS: JSONL records successful serial commands and timing; failed writes release the writer without a false success.');
vm.runInContext("consume({v:1,ms:123,pid:Array(15).fill(0),enc:[65534,456]})",ctx);
assert.equal(element('#enc-left').textContent,'65534 counts');assert.equal(element('#enc-right').textContent,'456 counts');
vm.runInContext("consume({v:1,ms:124,pid:Array(15).fill(0),enc:[65535,459]})",ctx);
assert.equal(element('#enc-left').textContent,'65535 counts');assert.equal(element('#enc-right').textContent,'459 counts');
vm.runInContext("consume({v:1,ms:125,pid:Array(15).fill(0),enc:[-1,70000]});consume({v:1,ms:126,pid:Array(15).fill(0)})",ctx);
assert.equal(element('#enc-left').textContent,'65535 counts');assert.equal(element('#enc-right').textContent,'459 counts');
console.log('PASS: raw encoder counters update from PID packets without full sensor frames; missing/invalid counters do not overwrite values.');
vm.runInContext("remotePad.accept=d=>globalThis.navAck=d.ctrl;consume({v:1,ms:127,pid:Array(15).fill(0),ctrl:[2,55,0],nav:[1,0,3125,1375,900,0,87,0]})",ctx);
assert.equal(vm.runInContext('navAck[0]',ctx),2);assert.equal(vm.runInContext('navAck[1]',ctx),55);
console.log('PASS: A* control ACK in PID packets reaches RemotePad without waiting for a general sensor frame.');
