import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {GridPlanner,buildDiagonalFinish} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner(),start={x:1050,y:780},hit={x:1210,y:580,radiusMm:50};
const result=buildDiagonalFinish(planner,start,Math.atan2(-130,290),[hit]);
assert(result);
assert(result.smooth.length<1500); // wider lane beside (145,45)
assert(result.smooth.guides.some(p=>p.x===1630));
assert(result.smooth.points.every(p=>p.y<=start.y+.01));
const reference=JSON.parse((await fs.readFile(join(tmpdir(),'robot_diagonal_reference.json'),'utf8')).replace(/^\uFEFF/,''));
assert.equal(result.smooth.points.length,reference.points.length);
assert(Math.abs(result.smooth.length-reference.length)<.03);
for(let i=0;i<reference.points.length;i++){
 const p=result.smooth.points[i],q=reference.points[i];
 assert(Math.hypot(p.x-q[0],p.y-q[1])<.003);
 assert(Math.abs(p.heading-q[2])<.0001&&Math.abs(p.curvature-q[3])<.00001);
 assert.equal(p.source,q[4]);
}
assert.equal(buildDiagonalFinish(planner,start,Math.atan2(-130,290),[hit,{x:1170,y:710,radiusMm:50}]),null);
assert.equal(buildDiagonalFinish(planner,start,NaN,[hit]),null);
console.log('PASS: early diagonal C/JS parity, no upper loop, unchanged circle and body clearance, blocked shortcut rejected.');

const lower=buildDiagonalFinish(planner,start,Math.atan2(-130,290),[{x:1250,y:350,radiusMm:50}]);
assert(lower&&lower.smooth.guides[1].y===690);
assert.equal(lower.rejoin.x,1585);
assert(lower.smooth.guides.some(p=>p.x===1562&&p.y===300));

const tangent=buildDiagonalFinish(planner,{x:900,y:820},0,[hit]);
assert(tangent);
assert(Math.abs(tangent.smooth.points[0].heading)<.0001);
assert(tangent.smooth.guides.length===9);
