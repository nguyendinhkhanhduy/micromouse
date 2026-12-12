import assert from 'node:assert/strict';
import {IdentificationPanel} from '../../Web_Sim/sysid.js';
const nodes=new Map(),node=id=>{if(!nodes.has(id))nodes.set(id,{textContent:''});return nodes.get(id);};
const previous=globalThis.document;
globalThis.document={createElement:()=>({querySelector:node,insertAdjacentHTML(){}})};
let starts=0;
try{
 const p=new IdentificationPanel({after:{after(){}},start(){},startSpeed(){++starts;}});
 node('#speed-range-start').onclick();assert.equal(starts,1);
 p.accept({speed_range:[1,0,100,1000000,100,120,0,0,100000,200000,34000,1],ident:[1,1,100,0]});
 assert.match(node('#speed-range-result').textContent,/100\/200/);
 assert.match(node('#speed-range-result').textContent,/chưa đo xong/);
 assert.match(node('#ident-progress').textContent,/100 ms/);
 p.accept({speed_range:[2,0,200,100000000,100,120,10000,11000,100000,200000,34000,1]});
 assert.match(node('#speed-range-result').textContent,/1000.0 mm\/s/);
 assert.match(node('#speed-range-result').textContent,/vòng\/phút/);
 p.accept({speed_range:[2,0,200,100000000,10255,0,10276,0,40000000,0,34000,1]});
 assert.match(node('#speed-range-result').textContent,/không ghi nhận chuyển động encoder/);
 assert.match(node('#speed-range-result').textContent,/Tốc độ gần như không đổi/);
 assert.doesNotMatch(node('#speed-range-result').textContent,/0.0 mm\/s \(0.0 vòng\/phút\)/);
 p.accept({sysid:{id:2,offset:0,total:1,state:3,reason:1,speed_test:1,rows:[[100,1000,1,1,900,1100]]}});
 assert.match(node('#ident-progress').textContent,/không dùng tune_robot_pi/);
 p.accept({speed_range:[2,3,20,2000,0,0,0,0,0,0,34000,1]});
 assert.match(node('#speed-range-result').textContent,/dừng sớm/);
 console.log('PASS: speed-range button, incomplete/aborted result, wheel speeds/RPM and identification separation.');
}finally{globalThis.document=previous;}
