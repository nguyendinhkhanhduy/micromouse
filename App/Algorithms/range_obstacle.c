/* Pure main-loop arithmetic, no data shared with interrupts. */
#pragma GCC optimize("O2","no-strict-aliasing","fp-contract=off")
#include "range_obstacle.h"
#include "obstacle_geometry.h"
#include <math.h>
#include <stdlib.h>
static const float angles[]={-1.00356432f,-.2181661565f,.2181661565f,1.00356432f};
uint8_t RangeObstacle_Project(uint8_t sensor,NavXY axle,float yaw,
                            uint16_t first,uint16_t second,RangeObstacle *out){
 if(sensor>=4||!out||!isfinite(axle.x_mm)||!isfinite(axle.y_mm)||!isfinite(yaw)||
    first<OBSTACLE_MIN_RANGE_MM||second<OBSTACLE_MIN_RANGE_MM||
    first>OBSTACLE_MAP_RANGE_MM||second>OBSTACLE_MAP_RANGE_MM||
    abs((int)first-(int)second)>OBSTACLE_CONFIRM_MM)return 0;
 float r=OBSTACLE_FACE_DISTANCE_MM+(first+second)*.5f,angle=yaw+angles[sensor];
 *out=(RangeObstacle){axle.x_mm+r*cosf(angle),axle.y_mm+r*sinf(angle),
  OBSTACLE_HIT_RADIUS_MM};
 return 1;
}
uint8_t RangeObstacle_Known(uint8_t sensor,NavXY axle,float yaw,uint16_t mm,float margin){
 if(sensor>=4)return 0;
 float angle=yaw+angles[sensor];
 float x=axle.x_mm+OBSTACLE_FACE_DISTANCE_MM*cosf(angle),y=axle.y_mm+OBSTACLE_FACE_DISTANCE_MM*sinf(angle);
 for(int k=-4;k<=4;++k){
  float a=angle+k*.25f*OBSTACLE_BEAM_HALF_RAD;
  if(Nav_NearFixed(x+mm*cosf(a),y+mm*sinf(a),margin))return 1;
 }
 return 0;
}
/* Alignment is learned earlier on the course. */
uint8_t RangeObstacle_KnownAligned(uint8_t sensor,NavXY axle,float yaw,uint16_t mm,
                                   float margin,NavXY offset){
 return RangeObstacle_Known(sensor,axle,yaw,mm,margin)||
        RangeObstacle_Known(sensor,(NavXY){axle.x_mm+offset.x_mm,axle.y_mm+offset.y_mm},yaw,mm,margin);
}
/* Nearest of the 17 blocks along a ray: distance (INFINITY when none), block and face axis. */
static float CastBlock(float x,float y,float a,int *block,int *axis){
 float c=cosf(a),s=sinf(a),best=INFINITY,half=nav_map_info.obstacle_size_cm*5.0f;
 if(fabsf(c)<1e-6f)c=1e-6f;
 if(fabsf(s)<1e-6f)s=1e-6f;
 for(unsigned i=0;i<17;++i){
  float dx=nav_fixed_obstacles[i].x_cm*10.0f-x,dy=nav_fixed_obstacles[i].y_cm*10.0f-y;
  float u0=(dx-half)/c,u1=(dx+half)/c,v0=(dy-half)/s,v1=(dy+half)/s;
  float in=fmaxf(fminf(u0,u1),fminf(v0,v1)),out=fminf(fmaxf(u0,u1),fmaxf(v0,v1));
  if(in<=out&&in>0&&in<best){best=in;*block=(int)i;*axis=fminf(v0,v1)>fminf(u0,u1);}
 }
 return best;
}
static float CastFixed(float x,float y,float a){
 int block,axis;return CastBlock(x,y,a,&block,&axis);
}
uint8_t RangeObstacle_BlockFace(uint8_t sensor,NavXY axle,float yaw,float max_mm,
                               uint8_t *block,uint8_t *axis,float *expected_mm,float *shift_per_mm){
 if(sensor>=4||!block||!axis||!expected_mm||!shift_per_mm||!isfinite(axle.x_mm)||!isfinite(axle.y_mm)||!isfinite(yaw))return 0;
 float a=yaw+angles[sensor];
 float x=axle.x_mm+OBSTACLE_FACE_DISTANCE_MM*cosf(a),y=axle.y_mm+OBSTACLE_FACE_DISTANCE_MM*sinf(a);
 int hit=-1,face=0;float mid=CastBlock(x,y,a,&hit,&face);
 if(!(mid<=max_mm))return 0;
 /* Half the beam on each side must land on the same face, or an edge answers. */
 for(int k=-2;k<=2;k+=4){
  int other=-1,other_face=0;
  float d=CastBlock(x,y,a+k*.25f*OBSTACLE_BEAM_HALF_RAD,&other,&other_face);
  if(other!=hit||other_face!=face||fabsf(d-mid)>2*OBSTACLE_ALIGN_SPREAD_MM)return 0;
 }
 *block=(uint8_t)hit;*axis=(uint8_t)face;*expected_mm=mid;*shift_per_mm=face?sinf(a):cosf(a);
 return 1;
}
uint8_t RangeObstacle_KnownDynamic(uint8_t sensor,NavXY axle,float yaw,uint16_t mm){
 if(sensor>=4||mm<OBSTACLE_MIN_RANGE_MM||mm>OBSTACLE_MAP_RANGE_MM)return 0;
 float a=yaw+angles[sensor],c=cosf(a),s=sinf(a);
 float face_x=axle.x_mm+OBSTACLE_FACE_DISTANCE_MM*c,face_y=axle.y_mm+OBSTACLE_FACE_DISTANCE_MM*s;
 float x=face_x+mm*c,y=face_y+mm*s;
 /* Arc length bounds the distance from the axis endpoint to either cone edge. */
 if(!Nav_NearDynamic(x,y,OBSTACLE_KNOWN_MARGIN_MM+mm*OBSTACLE_BEAM_HALF_RAD))return 0;
 for(int k=-4;k<=4;++k){
  float ray=a+k*.25f*OBSTACLE_BEAM_HALF_RAD;
  if(Nav_NearDynamic(face_x+mm*cosf(ray),face_y+mm*sinf(ray),OBSTACLE_KNOWN_MARGIN_MM))return 1;
 }
 return 0;
}
/* Range the fixed blocks alone should give, 0 when none is usable. */
static uint16_t ExpectedRange(uint8_t sensor,NavXY axle,float yaw,float *angle,NavXY *point){
 if(sensor>=4)return 0;
 float a=yaw+angles[sensor];
 float x=axle.x_mm+OBSTACLE_FACE_DISTANCE_MM*cosf(a),y=axle.y_mm+OBSTACLE_FACE_DISTANCE_MM*sinf(a);
 float mid=CastFixed(x,y,a),best=mid;*angle=a;
 if(mid>OBSTACLE_ALIGN_RANGE_MM)return 0;
 for(int k=-4;k<=4;++k){
  float b=a+k*.25f*OBSTACLE_BEAM_HALF_RAD,d=CastFixed(x,y,b);
  /* An edge or a second block in the cone: which surface echoes is unsure. */
  if(d<mid-OBSTACLE_ALIGN_SPREAD_MM||(k>=-2&&k<=2&&d>mid+OBSTACLE_ALIGN_SPREAD_MM))return 0;
  if(k>=-2&&k<=2&&d<best){best=d;*angle=b;}
 }
 *point=(NavXY){x+best*cosf(*angle),y+best*sinf(*angle)};
 return (uint16_t)lroundf(best);
}
uint16_t RangeObstacle_FixedAhead(uint8_t sensor,NavXY axle,float yaw){
 if(sensor>=4)return 0;
 float a=yaw+angles[sensor],best=65535;
 float x=axle.x_mm+OBSTACLE_FACE_DISTANCE_MM*cosf(a),y=axle.y_mm+OBSTACLE_FACE_DISTANCE_MM*sinf(a);
 for(int k=-4;k<=4;++k)best=fminf(best,CastFixed(x,y,a+k*.25f*OBSTACLE_BEAM_HALF_RAD));
 return (uint16_t)best;
}
uint8_t RangeObstacle_Align(uint8_t sensor,NavXY axle,float yaw,uint16_t mm,NavXY *offset){
 if(!offset)return 0;
 float angle;NavXY point,at={axle.x_mm+offset->x_mm,axle.y_mm+offset->y_mm};
 if(mm<OBSTACLE_MIN_RANGE_MM||mm>OBSTACLE_ALIGN_RANGE_MM)return 0;
 uint16_t expected=ExpectedRange(sensor,at,yaw,&angle,&point);
 if(expected<OBSTACLE_MIN_RANGE_MM||point.x_mm>=OBSTACLE_ZONE_X0_MM)return 0;
 float e=(float)mm-expected;
 if(fabsf(e)>(point.x_mm<OBSTACLE_ALIGN_X1_MM?OBSTACLE_ALIGN_GATE_MM:OBSTACLE_ALIGN_GATE3_MM))return 0;
 /* Farther than the map says: the car really stands back along the ray. */
 float x=offset->x_mm-OBSTACLE_ALIGN_GAIN*e*cosf(angle),y=offset->y_mm-OBSTACLE_ALIGN_GAIN*e*sinf(angle);
 float n=hypotf(x,y);
 if(n>OBSTACLE_ALIGN_LIMIT_MM){x*=OBSTACLE_ALIGN_LIMIT_MM/n;y*=OBSTACLE_ALIGN_LIMIT_MM/n;}
 *offset=(NavXY){x,y};return 1;
}
uint8_t RangeObstacle_Stamp(const RangeObstacle *hit){
 if(!hit||!isfinite(hit->x_mm)||!isfinite(hit->y_mm)||!isfinite(hit->radius_mm)||hit->radius_mm<0||hit->radius_mm>200)return 0;
 uint32_t before=Nav_RouteEpoch();
 int x0=(int)floorf((hit->x_mm-hit->radius_mm)/NAV_CELL_MM),x1=(int)floorf((hit->x_mm+hit->radius_mm)/NAV_CELL_MM);
 int y0=(int)floorf((hit->y_mm-hit->radius_mm)/NAV_CELL_MM),y1=(int)floorf((hit->y_mm+hit->radius_mm)/NAV_CELL_MM);
 if(x0<0)x0=0;
 if(y0<0)y0=0;
 if(x1>=NAV_COLS)x1=NAV_COLS-1;
 if(y1>=NAV_ROWS)y1=NAV_ROWS-1;
 for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x){
  float dx=fmaxf(fmaxf(x*NAV_CELL_MM-hit->x_mm,0),hit->x_mm-(x+1)*NAV_CELL_MM);
  float dy=fmaxf(fmaxf(y*NAV_CELL_MM-hit->y_mm,0),hit->y_mm-(y+1)*NAV_CELL_MM);
  if(dx*dx+dy*dy<=hit->radius_mm*hit->radius_mm)Nav_SetDynamic((uint8_t)x,(uint8_t)y,1);
 }
 return before!=Nav_RouteEpoch();
}
