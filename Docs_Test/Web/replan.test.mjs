import assert from 'node:assert/strict';
import {GridPlanner,NavigationSimulation,buildSmoothPath,buildSmoothDetour,RECTANGLES} from '../../Web_Sim/nav-planner.js';
const start={x:12,y:5},goal={x:65,y:5};
const rectDistance=(x,y,[x0,y0,x1,y1])=>Math.hypot(Math.max(x0-x,x-x1,0),Math.max(y0-y,y-y1,0));
// These manual clicks previously produced a new grid path but no green curve.
for(const obstacle of [{x:46,y:28},{x:51,y:21},{x:54,y:12}]){
 const planner=new GridPlanner();planner.setDynamic(obstacle.x,obstacle.y);
 const raw=planner.plan(start,goal);assert.equal(raw.status,'OK');
 assert.equal(buildSmoothPath(planner,raw.path).status,'CURVE_UNSAFE');
 const curve=buildSmoothDetour(planner,raw.path);
 assert.equal(curve.status,'OK');assert(curve.alternativeGuides&&curve.minRadius>=60);
 const dynamicRect=[obstacle.x*25,obstacle.y*25,(obstacle.x+1)*25,(obstacle.y+1)*25];
 for(let i=1;i<curve.points.length;i++){
  const a=curve.points[i-1],b=curve.points[i];
  for(let k=0;k<=4;k++){
   const t=k/4,x=a.x+t*(b.x-a.x),y=a.y+t*(b.y-a.y);
   for(const rect of [...RECTANGLES,dynamicRect])assert(rectDistance(x,y,rect)>77.99);
  }
 }
}
const sim=new NavigationSimulation();for(let i=0;i<10;i++)sim.step();
const position={...sim.position},before=sim.revision,oldCurve=JSON.stringify(sim.smooth.points);
assert(sim.editObstacle({x:46,y:28},true));assert.equal(sim.revision,before+1);
assert.equal(sim.result.status,'OK');assert.deepEqual(sim.position,position);
assert.notEqual(JSON.stringify(sim.smooth.points),oldCurve);
assert.equal(sim.smooth.points[0].x,position.x);assert.equal(sim.smooth.points[0].y,position.y);
assert(sim.step());assert.notDeepEqual(sim.position,position);
const later={...sim.position};sim.clear();assert.deepEqual(sim.position,later);assert.equal(sim.result.status,'OK');
// A real cut across the narrow left passage must not keep a stale route.
const sealed=new NavigationSimulation();assert(sealed.editObstacle({x:6,y:13},true));
assert.equal(sealed.result.status,'NO_PATH');assert.equal(sealed.result.path.length,0);
assert.equal(sealed.smooth,null);assert.equal(sealed.step(),false);
sealed.clear();assert.equal(sealed.result.status,'OK');
// Changing only the goal also preserves the continuous current position.
const near=new NavigationSimulation();near.step();const exact={...near.position};
assert(near.setPoint('goal',{...near.start}));assert.deepEqual(near.position,exact);
assert.equal(near.result.status,'OK');assert(!near.finished);assert(near.step());
console.log('PASS: manual obstacle detours keep footprint/radius, recalculate curves automatically, preserve position and clear stale routes when blocked.');
