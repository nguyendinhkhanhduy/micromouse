import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import {join} from 'node:path';
import {tmpdir} from 'node:os';
import {GridPlanner,buildSmoothPath,RECTANGLES,MAP} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner(),raw=planner.plan({x:12,y:5},{x:52,y:5});
const smooth=buildSmoothPath(planner,raw.path);
assert.equal(smooth.status,'OK');assert.equal(smooth.guides.length,7);
assert(smooth.minRadius>=60&&smooth.points.length<=1024&&smooth.length<2553.85);
const reference=JSON.parse((await fs.readFile(join(tmpdir(),'robot_smooth_reference.json'),'utf8')).replace(/^\uFEFF/,''));
assert.equal(smooth.points.length,reference.count);
assert(Math.abs(smooth.length-reference.length_mm)<.03);
assert(Math.abs(smooth.minRadius-reference.min_radius_mm)<.03);
const rectangleDistance=(x,y,[x0,y0,x1,y1])=>Math.hypot(Math.max(x0-x,x-x1,0),Math.max(y0-y,y-y1,0));
for(let i=0;i<smooth.points.length;i++){
 const p=smooth.points[i],c=reference.points[i];
 assert(Math.hypot(p.x-c[0],p.y-c[1])<.003,`C/JS curve point ${i}`);
 assert(Math.abs(p.heading-c[2])<.0001&&Math.abs(p.curvature-c[3])<.00001);
 assert.equal(p.source,c[4]);
 if(i){
  const a=smooth.points[i-1],d=Math.hypot(p.x-a.x,p.y-a.y);
  assert(d<=4.01);
  if(d<.001)assert(Math.abs(p.heading-a.heading)<.001);
  for(let k=0;k<=8;k++){
   const t=k/8,x=a.x+t*(p.x-a.x),y=a.y+t*(p.y-a.y);
   assert(x>MAP.clearance&&x<MAP.width-MAP.clearance&&y>MAP.clearance&&y<MAP.height-MAP.clearance);
   for(const rect of RECTANGLES)assert(rectangleDistance(x,y,rect)>77.99);
  }
 }
}
assert.equal(buildSmoothPath(planner,[]).status,'CURVE_UNSAFE');
assert.equal(buildSmoothPath(planner,Array(257).fill(raw.path[0])).status,'CURVE_UNSAFE');
console.log('PASS: browser/C smooth points, heading/curvature/source, bounded storage, tangent joins and independent dense footprint clearance.');
