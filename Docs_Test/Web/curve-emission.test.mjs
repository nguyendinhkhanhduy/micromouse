import assert from 'node:assert/strict';
import {buildSmoothPath} from '../../Web_Sim/nav-planner.js';
const path=[{x:6,y:20},{x:18,y:32}];
const options={guidePoints:[{x:150,y:500},{x:450,y:500},{x:450,y:800}]};
let probes=0;
const empty={canSegment:()=>{probes++;return true;}};
const clear=buildSmoothPath(empty,path,options);
assert.equal(clear.status,'OK');
assert.equal(probes,3); // One checked arc and the two joining straights.
assert(clear.points.length>2&&clear.minRadius>=60);
const blocked={canSegment:()=>false};
assert.equal(buildSmoothPath(blocked,path,options).status,'CURVE_UNSAFE');
console.log('PASS: validated curve emission avoids duplicate probes and rejects a blocked curve.');
