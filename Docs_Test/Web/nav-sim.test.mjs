// UI behavior test without a browser: canvas rendering calls are mocked.
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import vm from 'node:vm';
import {MAP,START_OPEN,EXIT_OPEN,RECTANGLES,TERMINALS,NavigationSimulation} from '../../Web_Sim/nav-planner.js';
const elements=new Map();let timer=null,draws=0;const strokeStyles=[],canvasState={};
const canvasContext=new Proxy({},{get:(_,name)=>()=>{if(name==='fillRect')draws++;if(name==='stroke')strokeStyles.push(canvasState.strokeStyle);},set:(_,name,value)=>{canvasState[name]=value;return true;}});
function element(id){
 if(!elements.has(id))elements.set(id,{width:1080,height:760,value:'add',textContent:'',disabled:false,classes:new Set(),classList:{toggle(){}},getContext:()=>canvasContext,getBoundingClientRect:()=>({left:0,top:0,width:1080,height:760}),addEventListener(name,handler){this[name]=handler;}});
 return elements.get(id);
}
const context=vm.createContext({URLSearchParams,MAP,START_OPEN,EXIT_OPEN,RECTANGLES,TERMINALS,NavigationSimulation,document:{querySelector:element},setInterval:fn=>{timer=fn;return 1;},clearInterval:()=>{timer=null;},console});
const code=(await fs.readFile(new URL('../../Web_Sim/nav-sim.js',import.meta.url),'utf8')).replace(/^import .*;$/mg,'');
new vm.Script(code).runInContext(context);
assert.match(element('#route-status').textContent,/\d+ điểm/);assert(draws>100);
element('#route-run').onclick();assert(timer);timer();
assert.match(element('#route-position').textContent,/X=18.0[0-9] cm, Y=-5.0[0-9] cm/);
element('#route-obstacle').onclick();assert.match(element('#route-position').textContent,/[1-9][0-9]+ ô vật cản mới/);assert(timer);
element('#route-wall').onclick();assert.equal(timer,null);
if(!element('#route-run').disabled){
 element('#route-run').onclick();
 for(let i=0;i<400&&timer;i++)timer();
}
assert(!vm.runInContext('sim.finished',context));
assert.match(element('#route-status').textContent,/Không còn đường/);assert(element('#route-run').disabled);assert(element('#route-step').disabled);
element('#route-clear').onclick();assert.match(element('#route-status').textContent,/Đường bo/);assert(!element('#route-run').disabled);
element('#route-reset').onclick();assert.match(element('#route-status').textContent,/\d+ điểm/);
element('#route-run').onclick();
for(let i=0;i<400&&timer;i++)timer();
assert.equal(timer,null);assert.match(element('#route-status').textContent,/Đã đến đích/);
assert(element('#route-run').disabled&&element('#route-step').disabled);
element('#route-reset').onclick();
// Direct canvas selection from drawn map coordinates changes the goal.
element('#map-tool').value='goal';element('#route-map').click({clientX:65+287.5*.54,clientY:25+(1200-562.5)*.54});
assert.match(element('#route-position').textContent,/Đích: X=28.75, Y=56.25 cm/);
// Exercise the operator's actual manual canvas click while the animation runs.
element('#route-reset').onclick();element('#map-tool').value='add';
element('#route-run').onclick();timer();
const oldPosition=vm.runInContext('JSON.stringify(sim.position)',context);
const oldRoute=vm.runInContext('JSON.stringify(sim.smooth.points)',context);
element('#route-map').click({clientX:65+1162.5*.54,clientY:25+(1200-712.5)*.54});
assert.match(element('#route-status').textContent,/Đã tính lại #2.*Đường bo/);
assert.match(element('#route-position').textContent,/[1-9][0-9]+ ô vật cản mới/);assert(timer);
assert.equal(vm.runInContext('JSON.stringify(sim.position)',context),oldPosition);
assert.notEqual(vm.runInContext('JSON.stringify(sim.smooth.points)',context),oldRoute);
assert(strokeStyles.includes('#247e5c'));
// If rounding still fails, draw the NEW grid route prominently, never hide it.
vm.runInContext("sim.result={...sim.result,status:'CURVE_UNSAFE'};sim.smooth={status:'CURVE_UNSAFE',points:[],guides:[],length:0};render()",context);
assert.match(element('#route-status').textContent,/Đã vẽ tuyến A\* mới màu cam/);
assert.equal(timer,null);assert(element('#route-run').disabled);
assert(strokeStyles.includes('#c07921'));
console.log('PASS: UI render, play/step, obstacle while moving, no-path stops playback and disables movement, clear/reset and map selection (visual rendering not tested).');

element('#route-model').onclick();
assert.equal(vm.runInContext('obstacleModels.size',context),1);
assert.equal(vm.runInContext('obstacleRadius',context),50);
assert(!vm.runInContext('sim.planner.canSegment({x:1312.5,y:650},{x:1312.5,y:-200})',context));
assert(vm.runInContext("sim.result.status==='OK'",context));

assert(vm.runInContext('Math.max(...sim.smooth.points.map(p=>p.y))<=780.01',context));
assert(vm.runInContext('sim.smooth.length<1400',context));

element('#route-boxes').onclick();
assert(vm.runInContext('sim.smooth.guides[1].y===690',context));
assert(vm.runInContext('sim.smooth.guides.some(p=>p.x===1575&&p.y===300)',context));
