/* Reference geometry/paths for the browser simulation parity test. */
#include "grid_nav.h"
#include <stdio.h>
static NavCell path[NAV_CELLS];
int main(void){
 const int dx[8]={1,0,-1,0,1,-1,-1,1},dy[8]={0,1,0,-1,1,1,-1,-1};
 Nav_Init();printf("[");
 for(int scenario=0;scenario<3;++scenario){
  if(scenario==1){Nav_SetDynamic(path[20].x,path[20].y,1);}
  if(scenario==2){Nav_ClearDynamic();for(int x=0;x<NAV_COLS;++x)Nav_SetDynamic(x,24,1);}
  printf("%s{\"cells\":[",scenario?",":"");
  for(int y=0;y<NAV_ROWS;++y)for(int x=0;x<NAV_COLS;++x){
   unsigned mask=Nav_IsBlocked(x,y)?256U:0;
   for(int k=0;k<8;++k)if(Nav_CanStep(x,y,x+dx[k],y+dy[k]))mask|=1U<<k;
   printf("%s%u",x||y?",":"",mask);
  }
  uint16_t n=0;NavResult result=Nav_Plan((NavCell){12,5},(NavCell){52,5},path,NAV_CELLS,&n);
  printf("],\"result\":%u,\"path\":[",(unsigned)result);
  for(unsigned i=0;i<n;++i)printf("%s[%u,%u]",i?",":"",path[i].x,path[i].y);
  printf("]}");
 }
 puts("]");return 0;
}
