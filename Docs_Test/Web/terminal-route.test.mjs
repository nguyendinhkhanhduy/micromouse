import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import {join} from 'node:path';
import {tmpdir} from 'node:os';
import {GridPlanner,NavigationSimulation,buildSmoothPath,TERMINALS,RECTANGLES,ROUTE_GUIDES,EXIT_CELL,MAP} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner(),raw=planner.plan({x:Math.floor(TERMINALS.start.x/MAP.cell),y:5},EXIT_CELL);
const smooth=buildSmoothPath(planner,raw.path,{guidePoints:ROUTE_GUIDES});
assert.equal(smooth.status,'OK');
const reference=JSON.parse((await fs.readFile(join(tmpdir(),'robot_terminal_reference.json'),'utf8')).replace(/^\uFEFF/,''));
assert.equal(smooth.points.length,reference.count);assert(Math.abs(smooth.length-reference.length_mm)<.03);
for(let i=0;i<smooth.points.length;i++){
 const p=smooth.points[i],c=reference.points[i];
 assert(Math.hypot(p.x-c[0],p.y-c[1])<.003);assert(Math.abs(p.heading-c[2])<.0001&&Math.abs(p.curvature-c[3])<.00001);
 assert.equal(p.source,c[4]);assert(p.y>=TERMINALS.goal.y);
 for(const [x0,y0,x1,y1] of RECTANGLES)assert(Math.hypot(Math.max(x0-p.x,p.x-x1,0),Math.max(y0-p.y,p.y-y1,0))>83);
}
assert(planner.canSegment(TERMINALS.start,{x:180,y:137.5}));
assert(!planner.canSegment({x:450,y:0},{x:450,y:137.5}));
assert(!planner.canSegment(TERMINALS.start,TERMINALS.goal));
assert(!planner.canSegment(TERMINALS.start,{x:500,y:500}));
const sim=new NavigationSimulation();assert.deepEqual(sim.position,TERMINALS.start);
assert.deepEqual(sim.goalPosition,TERMINALS.goal);assert.equal(sim.smooth.points.at(-1).y,-200);
for(let i=0;i<400&&!sim.finished;i++)sim.step();
assert(sim.finished);assert.deepEqual(sim.position,TERMINALS.goal);
const lastLeg=new NavigationSimulation();
while(lastLeg.position.y>70||lastLeg.position.x<1200)assert(lastLeg.step());
const position={...lastLeg.position};lastLeg.replan('last-leg replan');
assert.equal(lastLeg.result.status,'OK');assert.deepEqual(lastLeg.position,position);
while(!lastLeg.finished)assert(lastLeg.step());assert(Math.hypot(lastLeg.position.x-TERMINALS.goal.x,lastLeg.position.y-TERMINALS.goal.y)<1e-6);
planner.setDynamic(Math.floor(TERMINALS.start.x/MAP.cell),0);assert.equal(buildSmoothPath(planner,raw.path,{guidePoints:ROUTE_GUIDES}).status,'CURVE_UNSAFE');
// log 1795657879521: J6 at (1329,339), planning from (1299,472).
const bypass=new NavigationSimulation();
bypass.position={x:1299,y:472};bypass.start={x:51,y:18};bypass.preferred=null;
assert(bypass.editObstacle({x:53,y:13},true));
assert.equal(bypass.result.status,'OK');
for(let i=0;i<500&&!bypass.finished;++i)assert(bypass.step());
assert(bypass.finished&&bypass.position.x>1500&&Math.abs(bypass.position.y+200)<.01);
assert(Math.hypot(bypass.goalPosition.x-bypass.position.x,bypass.goalPosition.y-bypass.position.y)<1e-6); // exact equality was float dust (-199.99999999999997)
console.log('PASS: C/web terminal curve parity, exact Y=-200 mm, bounded portals, blocked entry, simulation and last-leg replanning.');
