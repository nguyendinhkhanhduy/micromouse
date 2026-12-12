#include "nav_live.h"
#include "nav_run.h"
#include "nav_trace.h"
#include "vl53_test.h"
#include <stdio.h>
#include <math.h>
static uint16_t Stride(uint16_t count){return (uint16_t)((count-2U)/(NAV_LIVE_MAX_POINTS-1U)+1U);}
uint16_t NavLive_Total(void){
 uint16_t count;PathFollow_Curve(&count);if(count<2)return 0;
 unsigned stride=Stride(count);return (uint16_t)((count-2U)/stride+2U);
}
int NavLive_Format(char *line,size_t capacity,uint32_t now,uint32_t received){
 if(!line||!capacity)return 0;
 int n=snprintf(line,capacity,"{\"v\":1,\"ms\":%lu,\"motion_rev\":%u,\"nav_live\":1,\"ctrl\":[2,%lu,%u],\"nav\":[%u,%u,%ld,%ld,%ld,%u,%u,%lu],\"drive\":[%ld,%ld,%ld,%ld],\"nav_avoid\":[%u,%u,%u,%u],\"vl_warn\":%u,\"route_info\":[%lu,%u,%lu],\"vl_live\":[",
  (unsigned long)now,(unsigned)MOTION_REV,(unsigned long)received,(unsigned)nav_run.error,
  (unsigned)nav_run.phase,(unsigned)nav_run.error,(long)lroundf(nav_run.pose.x_mm),(long)lroundf(nav_run.pose.y_mm),
  (long)lroundf(nav_run.pose.yaw_rad*572.957795f),(unsigned)nav_run.waypoint,(unsigned)nav_run.length,(unsigned long)nav_run.travel_mm,
  (long)lroundf(nav_run.left_target*10),(long)lroundf(nav_run.right_target*10),(long)lroundf(nav_run.left_speed*10),(long)lroundf(nav_run.right_speed*10),
  (unsigned)nav_run.obstacle_mode,(unsigned)nav_run.scan_index,(unsigned)nav_run.scan_count,(unsigned)nav_run.replans,
  (unsigned)nav_run.range_warning_mask,(unsigned long)Nav_RouteEpoch(),(unsigned)NavLive_Total(),(unsigned long)NavTrace_Info()->id);
 if(n<=0||(size_t)n>=capacity)return 0;
 for(unsigned i=0;i<4;++i){
  const volatile VL53_TestState *s=&vl53_test[i];uint32_t age=now-s->last_sample_ms;if(!s->samples||age>65535)age=65535;
  n+=snprintf(line+n,capacity-(size_t)n,"%s[%u,%u,%u,%u,%lu,%lu]",i?",":"",(unsigned)s->ready,(unsigned)s->valid,(unsigned)s->filtered_mm,(unsigned)s->range_status,(unsigned long)age,(unsigned long)s->samples);
  if(n<=0||(size_t)n>=capacity)return 0;
 }
 n+=snprintf(line+n,capacity-(size_t)n,"],\"confidence_samples\":%u,\"nav_warning\":%u,\"avoid_diag\":[%u,%u,%ld,%ld,%lu,%lu,%lu,%lu],\"avoid_plan\":[%u,%u,%u,%u,%u,%u,%ld,%ld]}\r\n",(unsigned)nav_run.confidence_samples,(unsigned)nav_run.warning_flags,
 (unsigned)nav_run.replan_result,(unsigned)nav_run.obstacle_sensor,
 (long)nav_run.obstacle_x_mm,(long)nav_run.obstacle_y_mm,
 (unsigned long)nav_run.obstacle_ms,(unsigned long)nav_run.confirm_ms,
 (unsigned long)nav_run.grid_plan_ms,(unsigned long)nav_run.curve_plan_ms,
 (unsigned)nav_run.avoid_stage,(unsigned)nav_run.avoid_start,(unsigned)nav_run.avoid_tried,(unsigned)nav_run.avoid_blocked,
 (unsigned)nav_run.avoid_no_path,(unsigned)nav_run.avoid_curve,(long)nav_run.rejoin_x_mm,(long)nav_run.rejoin_y_mm);
 if(n<=0||(size_t)n>=capacity)return 0;
 /* random-block spots (bit k = spot k+1): seen occupied, known empty, blocks recorded. */
 n-=3; /* reopen the object: drop the closing brace and CR LF */
 n+=snprintf(line+n,capacity-(size_t)n,",\"spots\":[%u,%u,%u]}\r\n",
  (unsigned)nav_run.spot_taken,(unsigned)nav_run.spot_free,(unsigned)nav_run.blocks_found);
 return n>0&&(size_t)n<capacity?n:0;
}
int NavLive_FormatRoute(char *line,size_t capacity,uint32_t now,uint16_t offset,uint16_t *sent){
 if(sent)*sent=0;
 if(!line||!capacity||!sent)return 0;
 uint16_t count;const NavCurvePoint *q=PathFollow_Curve(&count);
 if(count<2)return 0;
 uint16_t stride=Stride(count),total=NavLive_Total();if(offset>=total)return 0;
 int n=snprintf(line,capacity,"{\"v\":1,\"ms\":%lu,\"nav_route\":{\"epoch\":%lu,\"total\":%u,\"offset\":%u,\"points\":[",(unsigned long)now,(unsigned long)Nav_RouteEpoch(),(unsigned)total,(unsigned)offset);
 if(n<=0||(size_t)n>=capacity)return 0;
 unsigned end=offset+NAV_LIVE_ROUTE_CHUNK_POINTS;if(end>total)end=total;
 for(unsigned i=offset;i<end;++i){
  unsigned index=i*stride;if(index>=count)index=count-1U;
  n+=snprintf(line+n,capacity-(size_t)n,"%s[%ld,%ld]",i==offset?"":",",(long)lroundf(q[index].x_mm),(long)lroundf(q[index].y_mm));
  if(n<=0||(size_t)n>=capacity)return 0;
 }
 n+=snprintf(line+n,capacity-(size_t)n,"]}}\r\n");
 if(n<=0||(size_t)n>=capacity)return 0;
 *sent=(uint16_t)(end-offset);return n;
}
