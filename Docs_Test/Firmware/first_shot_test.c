/* Real navigation code with mock HAL. Corroborate unknown returns in motion. */
#define LOCKED_REFLEX_LIB
#include "locked_reflex_test.c"
#undef main
#include "range_obstacle.h"
int main(void){
 Start();To(750);
 FollowPose p=nav_run.pose;
 uint32_t epoch=Nav_RouteEpoch();
 Place(650,950,-77.5f);Shot(1,90,1); /* known box at 650/750 */
 assert(nav_run.confidence_samples==0&&Nav_RouteEpoch()==epoch);
 Place(p.x_mm,p.y_mm,10);
 Shot(1,290,1); /* square 3 has no random obstacles */
 assert(nav_run.confidence_samples==0&&Nav_RouteEpoch()==epoch);
 assert(nav_run.phase==NAV_RUN_TRACKING&&NavRun_WantsScan());
 assert(!Obstacle_HitInField(1129,900,100));
 /* near face of a block on the line, but not inside the forbidden region. */
 assert(Obstacle_HitInField(1150,750,10)&&!Obstacle_HitInField(1150,600,10));
 assert(Obstacle_HitInField(1200,900,10));
 Place(1100,900,-20); /* car in square 3, beam hits square 4 */
 Shot(1,250,0);
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==epoch);
 Shot(1,250,1);
 /* Inside the speed-dependent stop reserve: stop before judging the echo. */
 assert(nav_run.phase==NAV_RUN_SCANNING&&!left&&!right);
 assert(Nav_RouteEpoch()==epoch);
 Settle();Shot(1,900,1);Shot(1,900,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==epoch);
 NavRun_Enable(0);assert(GPIOB->BSRR==((uint32_t)GPIO_PIN_0<<16U));
 /* Screenshot regression: the old patch allowed the 1312.5 mm finish lane. */
 Nav_Init();
 assert(RangeObstacle_Stamp(&(RangeObstacle){1210,580,OBSTACLE_HIT_RADIUS_MM}));
 assert(Nav_SegmentClear(1312.5f,650,1312.5f,-200,NAV_CLEARANCE_MM));
 Nav_ClearDynamic();
 assert(RangeObstacle_Stamp(&(RangeObstacle){1210,580,OBSTACLE_MODEL_RADIUS_MM}));
 assert(!Nav_SegmentClear(1312.5f,650,1312.5f,-200,NAV_CLEARANCE_MM));
 /* A distant candidate is rechecked while moving before changing the map. */
 Start();
 const uint32_t gains[6]={80000,200000,0,80000,200000,0};NavRun_Configure(gains,50);To(750); /* rolling hand-over needs a speed inside the new envelope */
 Place(1050,780,atan2f(-200,160)*180/ROBOT_PI+12.5f);
 float before_left=left,before_right=right;
 epoch=Nav_RouteEpoch();
 Shot(1,196,1);
 assert(nav_run.phase==NAV_RUN_TRACKING&&Nav_RouteEpoch()==epoch);
 assert(NavRun_ConfirmationSensor()==1&&left==before_left&&right==before_right);
 /* Invalid, changed and stale readings cannot corroborate a candidate. */
 Shot(1,196,0);assert(NavRun_ConfirmationSensor()==-1);
 Shot(1,196,1);tick+=OBSTACLE_MOVING_CONFIRM_MS+1;Shot(1,196,1);
 assert(Nav_RouteEpoch()==epoch);
 Shot(1,250,1);assert(Nav_RouteEpoch()==epoch);
 Shot(1,196,1);assert(Nav_RouteEpoch()==epoch);
 nav_run.pose.x_mm+=10*cosf(nav_run.pose.yaw_rad);
 nav_run.pose.y_mm+=10*sinf(nav_run.pose.yaw_rad);
 tick+=25;Shot(1,186,1); /* same surface after moving, different raw distance */
 assert(nav_run.phase==NAV_RUN_TRACKING&&nav_run.confidence_samples==2);
 assert(nav_run.replan_result==2&&nav_run.rejoin_x_mm==1585);
 assert(left==before_left&&right==before_right&&left&&right);
 uint16_t diagonal_count;const NavCurvePoint *diagonal=PathFollow_Curve(&diagonal_count);
 for(unsigned i=0;i<diagonal_count;++i)assert(diagonal[i].y_mm<=780.01f);
 /* A rolling route must remain interruptible by the control-loop watchdog. */
 tick+=150;NavRun_WatchdogTick();
 assert(mock_gpio_b.BSRR==((uint32_t)GPIO_PIN_0<<16U));
 NavRun_Task();
 assert(nav_run.phase==NAV_RUN_FAULT&&nav_run.error==NAV_RUN_LOOP_TIMEOUT&&!left&&!right);
 NavRun_Enable(0);
 puts("PASS: invalid return ignored; matching moving returns mapped; isolated samples rejected; stop still works.");
 return 0;
}
