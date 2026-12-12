import assert from 'node:assert/strict';
import {GridPlanner,planRejoin} from '../../Web_Sim/nav-planner.js';
const planner=new GridPlanner();
// Recorded surface patch, rasterized with the firmware's 50 mm minimum radius.
for(let y=26;y<=30;y++)for(let x=48;x<=52;x++){
 const dx=Math.max(x*25-1274,1274-(x+1)*25,0);
 const dy=Math.max(y*25-717,717-(y+1)*25,0);
 if(dx*dx+dy*dy<=2500)planner.setDynamic(x,y);
}
const result=planRejoin(planner,{x:1063,y:773},{x:1274,y:717},0,false);
assert.equal(result.status,'OK');
assert.equal(result.stage,10);
assert.equal(result.rejoin.y,-200);
// Explicitly close the upper passage to retain the no-return regression.
for(let y=42;y<48;y++)for(let x=42;x<=49;x++)planner.setDynamic(x,y);
const blocked=planRejoin(planner,{x:1063,y:773},{x:1274,y:717},0,false);
assert.equal(blocked.status,'CURVE_UNSAFE');
assert.equal(blocked.stage,8);
assert.equal(blocked.rejoin,null);
assert.equal(blocked.path.length,0);
console.log('PASS: recorded partial return to 513,88 is rejected.');

const complete=planRejoin(new GridPlanner(),{x:1063,y:773},{x:1274,y:717},0,false);
assert.equal(complete.status,'OK');
assert.equal(complete.stage,10);
