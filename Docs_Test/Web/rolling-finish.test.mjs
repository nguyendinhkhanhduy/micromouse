import assert from 'node:assert/strict';
import {GridPlanner,buildRollingFinish,MAP} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner(),start={x:1575,y:775};
planner.setDynamic(63,17);
assert(!planner.canSegment(start,{x:start.x,y:-200}));
const result=buildRollingFinish(planner,start,-Math.PI/2);
assert(result);
assert.equal(result.finish.y,-200);
assert(Math.abs(result.smooth.points[0].heading+Math.PI/2)<.001);
assert(result.smooth.minRadius>=60);
for(let i=1;i<result.smooth.points.length;i++)
 assert(planner.canSegment(result.smooth.points[i-1],result.smooth.points[i],MAP.clearance));
assert.equal(buildRollingFinish(planner,{x:700,y:900},0),null);
assert.equal(buildRollingFinish(planner,start,NaN),null);
console.log(result.smooth.points.length,result.smooth.length,result.finish.x);
