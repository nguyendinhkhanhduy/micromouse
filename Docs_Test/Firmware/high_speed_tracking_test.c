/* Synthetic motor loads, using the production wheel PID and path follower. */
#define main ExistingPathMain
#include "path_follow_test.c"
#undef main
int main(void){
 Nav_Init();uint16_t n=0;
 assert(Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 assert(PathFollow_BuildTerminals(path,n)>2);
 assert(PathFollow_SetLimits(PATH_LIMIT_CURVE_MAX,PATH_LIMIT_ACCEL_MAX));
 /* The default route is driven by O only, which slows by room. */
 PathFollow_SetGapSpeed(1);assert(PathFollow_BuildTerminals(path,n)>2);
 terminal_test=recovery_test=run_on_test=body_clearance_test=skip_disturbance=1;
 PathFollow_SetFastZone(1);
 for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)
  SimulateClosedLoop(n,65535,(float[]){7,15,30}[i],(float[]){.08f,.16f,.3f}[j]);
 /* The detour in the reference run passes below (1250,850), then bends inward between the finish-side boxes. */
 Nav_Init();RangeObstacle obstacle={1250,350,50};NavXY finish;
 assert(RangeObstacle_Stamp(&obstacle));
 detour_tracking_start=(FollowPose){1050,780,atan2f(-130,290)};
 assert(PathFollow_DiagonalFinish(path,(NavXY){1050,780},detour_tracking_start.yaw_rad,&obstacle,1,&finish));
 assert(Nav_SmoothWorkspace()->guides[1].y_mm==690);
 detour_tracking_test=1;n=2;
 for(unsigned i=0;i<3;++i)for(unsigned j=0;j<3;++j)
  SimulateClosedLoop(n,65535,(float[]){7,15,30}[i],(float[]){.08f,.16f,.3f}[j]);
 puts("PASS: eighteen default/detour high-speed motor loads reach the goal and keep the swept body clear of fixed obstacles and the forbidden region.");
 return 0;
}
