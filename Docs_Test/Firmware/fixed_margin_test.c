/* A close echo that lands within 45 mm of a printed block is that block, also in squares 4-5 where the margin used to be 20 mm. */
#define LOCKED_REFLEX_LIB
#include "locked_reflex_test.c"
#undef main
#include "range_obstacle.h"
int main(void){
 unsigned band=0,stopped=0;
 const float xs[]={1190,1230,1270,1310,1350,1400,1450,1500};
 for(unsigned xi=0;xi<8;++xi)for(int ang=-180;ang<180;ang+=45)for(unsigned s=0;s<4;++s)for(unsigned mm=30;mm<=100;mm+=10){
  for(int yi=0;yi<4;++yi){
   float y=250+yi*150.0f;
   RangeObstacle h;float yaw=ang*ROBOT_PI/180;
   if(!RangeObstacle_Project(s,(NavXY){xs[xi],y},yaw,(uint16_t)mm,(uint16_t)mm,&h))continue;
   if(!Nav_NearFixed(h.x_mm,h.y_mm,45)||Nav_NearFixed(h.x_mm,h.y_mm,20))continue;
   if(!Obstacle_HitInField(h.x_mm,h.y_mm,h.radius_mm))continue;
   ++band;
   Start();To(1100);Place(xs[xi],y,(float)ang);Shot(s,mm,1);
   if(nav_run.phase==NAV_RUN_SCANNING)++stopped;
  }
 }
 printf("band cases %u, stopped %u\n",band,stopped);
 assert(band>20&&stopped==0);
 puts("PASS: echoes within 45 mm of a printed block do not stop the car.");
 return 0;
}
