import assert from 'node:assert/strict';
import {LiveState,DemoRun,SENSOR_ANGLES,tofCardReading} from '../../Web_Sim/live-state.js';
import {validNavLiveFrame,validRouteFrame,LineDecoder} from '../../Web_Sim/protocol.js';
const frame=(ms=1000,x=313,yaw=1790)=>({v:1,ms,motion_rev:55,nav_live:1,ctrl:[2,1,0],nav:[2,0,x,200,yaw,1,81,20],drive:[300,300,290,310],nav_avoid:[1,8,1,0],route_info:[10,2,1],vl_live:Array.from({length:4},()=>[1,1,200,0,0,1])});
assert(validNavLiveFrame(frame()));
{
 const model=new LiveState();model.setMode('serial');
 model.receive({ms:10,vl:Array.from({length:4},()=>[0,0,0,-4,255])},0);
 model.receive({ms:20,pwm_tof:1,vl_live:Array.from({length:4},()=>[0,0,0,255,65535,0])},10);
 assert.match(tofCardReading(model.sample(10).rays[0]).label,/mã ST -4/);
 model.receive({ms:30,pwm_tof:1,vl_live:Array.from({length:4},()=>[0,0,0,255,0,12])},20);
 assert.match(tofCardReading(model.sample(20).rays[0]).label,/bị ngắt/);
 assert.match(tofCardReading({ready:false,status:208}).label,/Thiếu ACK.*bước đo 0/);
 assert.match(tofCardReading({ready:false,status:231}).label,/khởi tạo ToF.*bước 7/);
}
// The preview is the firmware's own replan decision: planRejoin on the stamped hit patches.
{
 const {previewDetour}=await import('../../Web_Sim/live-state.js');
 const {GridPlanner,planRejoin,MAP}=await import('../../Web_Sim/nav-planner.js');
 const pose={x:1308,y:495},hit={x:1325,y:215};
 const preview=previewDetour(pose,[hit]);
 const planner=new GridPlanner();
 for(let y=Math.floor((hit.y-50)/MAP.cell);y<=Math.floor((hit.y+50)/MAP.cell);++y)for(let x=Math.floor((hit.x-50)/MAP.cell);x<=Math.floor((hit.x+50)/MAP.cell);++x){
  const dx=Math.max(x*MAP.cell-hit.x,hit.x-(x+1)*MAP.cell,0),dy=Math.max(y*MAP.cell-hit.y,hit.y-(y+1)*MAP.cell,0);
  if(dx*dx+dy*dy<=2500)planner.setDynamic(x,y);
 }
 const plan=planRejoin(planner,pose,null);
 assert.equal(plan.status,'OK');
 assert.equal(preview.points.length,plan.smooth.points.length);
 assert(preview.label.includes('tham khảo'));
 assert(preview.points.slice(1).every((p,i)=>planner.canSegment(preview.points[i],p)));
}
// A failed firmware plan gets a separate browser preview, based on reported hits.
{
 const state=new LiveState();state.setMode('serial');
 const fault={...frame(),nav:[4,1,1308,495,-900,72,81,0],route_info:[121,0,1],
  avoid_plan:[7,1,24,2,22,0,0,0],avoid_diag:[3,2,1325,215,49299,403,0,0]};
 state.receive(fault,0);
 const partial=state.routePreview;
 assert(partial.points.length>1&&partial.label.includes('tới đích'));
 assert(partial.points.at(-1).x>1500&&partial.points.at(-1).y===-200);
 assert.equal(partial.points[0].x,1308);
 assert.equal(state.route.length,0);
 assert.equal(state.routePreview,partial);
 state.receive({...fault,nav:[2,0,1308,495,-900,72,81,0]},1);
 assert.equal(state.routePreview,null);
 const stopped={...fault,nav:[4,1,1587,90,-900,36,36,0]};
 state.receive({...stopped,avoid_plan:[16,1,24,2,22,0,1588,88]},2);
 assert.equal(state.atPartialEnd,true);
 state.receive({...stopped,avoid_plan:[8,1,24,2,22,0,0,0]},3);
 assert.equal(state.atPartialEnd,false);
}
for(const bad of [{...frame(),nav_live:2},{...frame(),nav:[2,0,NaN,0,0,0,0,0]},{...frame(),vl_live:[[1,1,0,0,0,1]]},{...frame(),route_info:[1,1000,1]}])assert(!validNavLiveFrame(bad));
const model=new LiveState();model.setMode('serial');assert(model.reference.length>100&&model.sample(0).pose===null);
model.receive(frame(),0);model.receive(frame(1400,413,-1790),400);
let view=model.sample(500);assert.equal(view.pose.x,413);assert(Math.abs(view.pose.yaw)>3); // latest pose, no display delay, across +/-180 degrees
assert(model.sample(3000).stale);assert.equal(model.sample(3000).pose.x,413); // never extrapolates after loss
const oldOrigin={...model.rays[0].origin};
model.receive({...frame(1600,450),vl_live:Array.from({length:4},()=>[1,1,200,0,600,1])},600);
assert.deepEqual(model.rays[0].origin,oldOrigin); // repeated last sample does not follow the car
model.receive({...frame(1800,470),vl_live:Array.from({length:4},()=>[1,1,200,0,200,2])},800);
assert.equal(model.rays[0].origin.x,450);assert(model.sample(900).rays[0].drawable);
model.receive({...frame(1900,480),vl_live:Array.from({length:4},()=>[1,0,200,2,0,3])},900);
assert(!model.sample(950).rays[0].drawable); // invalid retained mm never becomes a ray
// Recovering at rest must replace an old timestamped J5 error in the card.
const j5=new LiveState();j5.setMode('serial');
const failedJ5=frame(1000,313,900);failedJ5.vl_live[1]=[1,0,200,2,0,1];
j5.receive(failedJ5,0);assert(!j5.sample(0).rays[1].valid);
const legacyVl=()=>Array.from({length:4},()=>[1,1,250,0,0]);
j5.receive({v:1,ms:4000,ctrl_mode:0,vl:legacyVl()},3000);
let j5View=j5.sample(3000).rays[1];
assert(j5View.valid&&j5View.fresh);assert.equal(j5View.mm,250);assert.equal(j5View.status,0);
assert.equal(j5View.origin,null);assert(!j5View.drawable); // untimed data cannot place a map ray
const legacyError=legacyVl();legacyError[1]=[1,0,250,0,2];
j5.receive({v:1,ms:7000,ctrl_mode:0,vl:legacyError},6000);
assert(!j5.sample(6000).rays[1].valid);assert.equal(j5.sample(6000).rays[1].status,2);
const recoveredJ5=frame(7100,400,900);recoveredJ5.vl_live[1]=[1,1,250,0,0,2];
j5.receive(recoveredJ5,6100);j5View=j5.sample(6100).rays[1];
assert(j5View.drawable);assert.equal(j5View.origin.x,400);
assert(Math.abs(j5View.angle*180/Math.PI-77.5)<1e-9); // yaw 90 + J5 right 12.5 degrees
const j5Origin={...j5View.origin};
const invalidatedJ5=frame(7200,410,900);invalidatedJ5.vl_live[1]=[1,0,250,2,100,2];
j5.receive(invalidatedJ5,6200);j5View=j5.sample(6200).rays[1];
assert(!j5View.valid&&!j5View.drawable);assert.equal(j5View.status,2);
assert.deepEqual(j5View.origin,j5Origin); // invalidation does not move the sample pose
invalidatedJ5.ms=7300;invalidatedJ5.vl_live[1]=[0,1,250,0,200,2];
j5.receive(invalidatedJ5,6300);assert(!j5.sample(6300).rays[1].drawable); // not ready cannot draw
const route={v:1,ms:1900,nav_route:{epoch:10,total:2,offset:1,points:[[1300,-60]]}};
assert(validRouteFrame(route));assert(!validRouteFrame({...route,nav_route:{...route.nav_route,offset:2}}));
model.receive(route,900);assert.equal(model.route.length,0);
model.receive({...route,nav_route:{...route.nav_route,offset:0,points:[[313,-60]]}},900);assert.equal(model.route.length,2);
model.receive({...frame(2000),route_info:[11,2,1]},1000);assert.equal(model.route.length,0); // no old route after a replan
model.receive({...route,ms:2000,nav_route:{epoch:11,total:2,offset:0,points:[[313,-60],[1300,-60]]}},1000);
model.receive({...route,ms:2000,nav_route:{epoch:11,total:2,offset:0,points:[[314,-60]]}},1000);
assert(model.routeConflict&&model.route.length===0);
model.restartRoute();model.receive({...route,ms:2000,nav_route:{epoch:11,total:2,offset:0,points:[[313,-60],[1300,-60]]}},1000);assert(!model.routeConflict&&model.route.length===2);
model.receive(frame(10),1100);assert.equal(model.routeEpoch,10);assert(!model.routeConflict); // reboot clears history/routes
model.receive({v:1,ms:20,ctrl:[0,1,0],pid:[0,0,0,0,0,0,0,30,100,100,0,0,0,0,1]},1200);assert(model.sample(1200).stale);
model.receive({...frame(30),ctrl:undefined,ctrl_mode:0},1210);assert(!model.isNavigation);
model.setMode('offline');assert(model.sample(1210).stale&&!model.sample(1210).rays[0].drawable);
assert(SENSOR_ANGLES[0]<SENSOR_ANGLES[1]&&SENSOR_ANGLES[1]<0&&SENSOR_ANGLES[2]>0&&SENSOR_ANGLES[3]>SENSOR_ANGLES[2]);
const decoded=[];let errors=0;const decoder=new LineDecoder(d=>decoded.push(d),()=>errors++);
decoder.push(new TextEncoder().encode(JSON.stringify(frame())+'\n'+JSON.stringify(route)+'\n'+JSON.stringify({...frame(),drive:[]})+'\n'));
assert.equal(decoded.length,2);assert.equal(errors,1);
const demo=new DemoRun();for(let i=0;i<20;i++)for(const p of demo.packets())assert(p.nav_route?validRouteFrame(p):validNavLiveFrame(p));
demo.addObstacle();for(const p of demo.packets())assert(p.nav_route?validRouteFrame(p):validNavLiveFrame(p));
console.log('PASS: strict live/route schemas, pose interpolation and yaw wrap, stale freeze, rays at sample poses, invalid data, complete route replacement, reboot, manual-pose validity and isolated demo packets.');

const movingPwm={v:1,ms:8000,pwm_tof:1,vl_live:Array.from({length:4},()=>[1,1,260,0,50,3])};
const pwmPackets=[];let pwmErrors=0;
const pwmDecoder=new LineDecoder(p=>pwmPackets.push(p),()=>pwmErrors++);
for(const p of [movingPwm,{...movingPwm,vl_live:[]}]){
 pwmDecoder.push(new TextEncoder().encode(JSON.stringify(p)+'\n'));
}
assert.equal(pwmErrors,1);assert.equal(pwmPackets.length,1);
j5.receive(pwmPackets[0],7000);
assert(!j5.isNavigation);
assert.equal(j5.sample(7000).rays[1].mm,260);
assert(!j5.sample(7000).rays[1].drawable && !j5.sample(9000).rays[1].fresh);
const late=j5.sample(9000).rays[1];
assert.equal(tofCardReading(late).value,260);
assert.match(tofCardReading(late).label,/Lần đo cuối/);
assert.equal(tofCardReading({...late,valid:false,status:0}).error,false);
assert.equal(tofCardReading({...late,valid:false,status:2}).value,'—');
assert.equal(tofCardReading({...late,valid:false,status:2}).error,true);

const optical=new LiveState();optical.setMode('serial');
optical.receive({...frame(1000,400,900),motion_rev:65},0);
const opticalJ5=optical.sample(0).rays[1];
assert(Math.abs(opticalJ5.origin.x-(400+60*Math.cos(opticalJ5.angle)))<1e-8);
assert(Math.abs(opticalJ5.origin.y-(200+60*Math.sin(opticalJ5.angle)))<1e-8);
assert.equal(opticalJ5.mm,200);

// reports the larger planning footprint. Older cars retain their radius.
for(const [rev,radius] of [[55,10],[127,50]]){
 const state=new LiveState();state.setMode('serial');
 state.receive({...frame(),motion_rev:rev,avoid_diag:[1,1,1350,700,1000,0,0,0]},0);
 assert.equal(state.obstacles[0].radiusMm,radius);
}
