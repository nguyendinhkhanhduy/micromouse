import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {GridPlanner,buildSmoothPath,planRejoin} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner();
assert(planner.canSegmentFixed({x:1201,y:653},{x:1201,y:653}));
assert(planner.canSegmentFixed({x:1100,y:601},{x:1150,y:601}));
assert(!planner.canSegmentFixed({x:1100,y:599},{x:1150,y:599}));
assert(!planner.canSegmentFixed({x:1199,y:350},{x:1199,y:400}));
const reference=JSON.parse(await fs.readFile(join(tmpdir(),'robot_forbidden_reference.json'),'utf8'));
const steps=[[1,0],[0,1],[1,1],[-1,1]];
for(let y=0;y<48;y++)for(let x=0;x<72;x++){
 let mask=planner.isBlocked(x,y)?1:0;
 steps.forEach(([dx,dy],k)=>{if(!planner.canStep(x,y,x+dx,y+dy))mask|=2<<k;});
 assert.equal(mask,reference.cells[y*72+x],`cell ${x},${y}`);
}
// Even without vehicle inflation, the quadratic centreline cannot cut across the zone.
const empty={canSegment:()=>true};
const raw=[{x:32,y:28},{x:56,y:28}];
assert.equal(buildSmoothPath(empty,raw,{guidePoints:[{x:800,y:700},{x:1100,y:580},{x:1400,y:700}]}).status,'CURVE_UNSAFE');
assert.equal(buildSmoothPath(empty,raw,{guidePoints:[{x:800,y:700},{x:1100,y:620},{x:1400,y:700}]}).status,'OK');
for(let y=22;y<=26;y++)for(let x=54;x<=58;x++){
 const dx=Math.max(x*25-1405,1405-(x+1)*25,0),dy=Math.max(y*25-615,615-(y+1)*25,0);
 if(dx*dx+dy*dy<=2500)planner.setDynamic(x,y);
}
const route=planRejoin(planner,{x:1201,y:653},{x:1405,y:615},0,false);
assert.equal(route.status,'OK');assert.equal(route.stage,10);
assert.equal(route.rejoin.y,-200);
console.log('PASS: C/JS grid parity, zero zone inflation, centreline curves and screenshot finish route.');
