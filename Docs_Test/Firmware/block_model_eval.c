/* Offline evaluation, not a pass/fail test. */
#include <stdio.h>
#include <math.h>
static float BoxDist(float x,float y,float th){
 float c=cosf(th),s=sinf(th),px=c*x+s*y,py=-s*x+c*y;
 return hypotf(fmaxf(fabsf(px)-50,0),fmaxf(fabsf(py)-50,0));
}
int main(void){
 const float radii[]={10,35,50,60,75};
 printf("r_mm  unsafe_mm  over_mm\n");
 for(unsigned m=0;m<5;++m){
  float r=radii[m],unsafe=0,over=0;
  for(float deg=0;deg<=45.1f;deg+=7.5f)for(float u=-45;u<=45.1f;u+=15){
   float th=deg*3.14159265f/180,py=0;int hit=0;
   for(float y=-400;y<400&&!hit;y+=.25f)if(BoxDist(u,y,th)<=.01f){py=y;hit=1;}
   if(!hit)continue;
   float cx=u,cy=py+r; /* centre one radius behind the measured surface */
   for(float y=-300;y<=300;y+=3)for(float x=-300;x<=300;x+=3){
    float d=BoxDist(x,y,th),inside=hypotf(x-cx,y-cy)<r+78;
    if(d<45&&!inside&&45-d>unsafe)unsafe=45-d;   /* contact zone left free */
    if(d>=78&&inside&&d-78>over)over=d-78;       /* truly free floor blocked */
   }
  }
  printf("%4.0f  %9.1f  %7.1f\n",r,unsafe,over);
 }
 return 0;
}
