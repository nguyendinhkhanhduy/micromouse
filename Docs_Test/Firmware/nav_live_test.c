#define main ExistingNavRunMain
#include "nav_run_test.c"
#undef main
#include "nav_live.h"
#include <string.h>
int main(int argc,char **argv){
 (void)argv;Setup();Calibrate();nav_run.pose=(FollowPose){312.5f,-60,ROBOT_PI*.5f};
 char line[1024];uint16_t count=NavLive_Total();assert(count>=2&&count<=65);
 vl53_test[0]=(VL53_TestState){.ready=1,.valid=1,.mm=231,.filtered_mm=231,.samples=10,.last_sample_ms=0xffffff9bU};
 vl53_test[1]=(VL53_TestState){.ready=1,.valid=0,.mm=500,.filtered_mm=500,.range_status=2,.samples=4,.last_sample_ms=40};
 vl53_test[2].samples=0;
 nav_run.confidence_samples=2;
 int n=NavLive_Format(line,sizeof line,50,7);assert(n>0&&(size_t)n<sizeof line&&strstr(line,"\"nav_live\":1")&&strstr(line,"[1,1,231,0,151,10]")&&strstr(line,"\"confidence_samples\":2,\"nav_warning\""));
 nav_run.replan_result=3;nav_run.obstacle_sensor=1;
 nav_run.obstacle_x_mm=1200;nav_run.obstacle_y_mm=700;nav_run.confirm_ms=160;
 nav_run.avoid_stage=7;nav_run.avoid_start=2;nav_run.avoid_tried=9;nav_run.avoid_blocked=3;nav_run.avoid_no_path=5;nav_run.avoid_curve=1;
 nav_run.rejoin_x_mm=1300;nav_run.rejoin_y_mm=286;
 n=NavLive_Format(line,sizeof line,50,7);
 assert(n>0&&strstr(line,"\"avoid_diag\":[3,1,1200,700,0,160,0,0],\"avoid_plan\":[7,2,9,3,5,1,1300,286],\"spots\":[0,0,0]}\r\n"));
 nav_run.spot_taken=9;nav_run.spot_free=6;nav_run.blocks_found=2;
 n=NavLive_Format(line,sizeof line,50,7);assert(n>0&&strstr(line,",\"spots\":[9,6,2]}\r\n")&&line[n-1]=='\n');
 if(argc>1)fputs(line,stdout);
 assert(!NavLive_Format(line,8,50,7));
 uint16_t offset=0;
 while(offset<count){
  uint16_t sent=99;n=NavLive_FormatRoute(line,sizeof line,50,offset,&sent);assert(n>0&&sent>0&&sent<=NAV_LIVE_ROUTE_CHUNK_POINTS&&offset+sent<=count);
  if(offset==0)assert(strstr(line,"[313,-60]"));
  if(offset+sent==count)assert(strstr(line,"[1313,-200]"));
  nav_run.replan_result=3;nav_run.obstacle_sensor=1;
 nav_run.obstacle_x_mm=1200;nav_run.obstacle_y_mm=700;nav_run.confirm_ms=160;
 n=NavLive_Format(line,sizeof line,50,7);
 assert(n>0&&strstr(line,"\"avoid_diag\":[3,1,1200,700,0,160,0,0]"));
 if(argc>1)fputs(line,stdout);offset+=sent;
 }
 uint16_t sent=99;assert(!NavLive_FormatRoute(line,8,50,0,&sent)&&sent==0);
 assert(!NavLive_FormatRoute(line,sizeof line,50,count,&sent)&&sent==0);
 assert(!NavLive_FormatRoute(NULL,sizeof line,50,0,&sent)&&sent==0);
 Nav_SetDynamic(30,30,1);assert(NavLive_Total()==0);
 assert(!NavLive_FormatRoute(line,sizeof line,50,0,&sent)&&sent==0);
 if(argc==1)puts("PASS: compact live snapshot, range age across timer wrap, invalid samples, bounded route chunks, exact terminal points, small buffers and curve invalidation.");
 return 0;
}
