import assert from 'node:assert/strict';
import {GridPlanner,buildDiagonalFinish} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner();
assert(planner.canSegmentFixed({x:1100,y:1000},{x:1200,y:1000}));
assert(!planner.canSegmentFixed({x:1150,y:1022},{x:1150,y:1022}));
assert(planner.canSegmentFixed({x:1150,y:1020},{x:1150,y:1020}));
assert(!planner.isBlocked(46,40));
const route=planner.planToExit({x:42,y:31});
assert.equal(route.status,'OK');
for(let i=1;i<route.path.length;i++){
 const a=route.path[i-1],b=route.path[i];
 assert(planner.canSegmentFixed({x:(a.x+.5)*25,y:(a.y+.5)*25},{x:(b.x+.5)*25,y:(b.y+.5)*25}));
}
const detour=buildDiagonalFinish(planner,{x:1050,y:780},Math.atan2(-130,290),[{x:1210,y:580,radiusMm:50}]);
assert(detour);
for(let i=1;i<detour.smooth.points.length;i++)
 assert(planner.canSegmentFixed(detour.smooth.points[i-1],detour.smooth.points[i]));
console.log('PASS: upper-box clearance, grid exit and smooth lower detour.');
