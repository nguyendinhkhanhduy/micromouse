/* Survey block check: every watched block is measured along the survey route, and a shifted block comes out with that shift. */
#include "path_follow.h"
#include "survey_check.h"
#include "obstacle_geometry.h"
#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
static NavCell path[256];
static const float angles[]={-1.00356432f,-.2181661565f,.2181661565f,1.00356432f};
/* Drive the survey curve; every sensor reads the block moved by (dx,dy). */
static void Survey(SurveyCheck *check,float dx,float dy){
 uint16_t count;const NavCurvePoint *q=PathFollow_Curve(&count);
 memset(check,0,sizeof *check);
 for(unsigned i=0;i<count;i+=2)for(unsigned s=0;s<4;++s){
  NavXY axle={q[i].x_mm,q[i].y_mm};float yaw=q[i].heading_rad;
  uint8_t block,axis;float expected,along;
  if(!RangeObstacle_BlockFace((uint8_t)s,axle,yaw,SURVEY_CHECK_RANGE_MM,&block,&axis,&expected,&along))continue;
  assert(block<17&&axis<2&&expected>0&&expected<=SURVEY_CHECK_RANGE_MM&&fabsf(along)<=1);
  assert(fabsf(along-(axis?sinf(yaw+angles[s]):cosf(yaw+angles[s])))<1e-5f);
  float range=expected+(axis?dy:dx)/along;
  if(range>=OBSTACLE_MIN_RANGE_MM)SurveyCheck_Add(check,(uint8_t)s,axle,yaw,(uint16_t)lroundf(range));
 }
}
int main(int argc,char **argv){
 uint16_t n=0;Nav_Init();
 assert(Nav_Plan((NavCell){NAV_START_CELL_X,NAV_START_CELL_Y},(NavCell){NAV_EXIT_CELL_X,NAV_EXIT_CELL_Y},path,256,&n)==NAV_OK);
 PathFollow_SetSurveyRoute(1);assert(PathFollow_BuildTerminals(path,n)>=2);
 SurveyCheck check;
 Survey(&check,0,0);
 for(unsigned i=0;i<SURVEY_CHECK_BLOCKS;++i){
  SurveyBlock *b=&check.block[i];
  printf("block (%u,%u): x %u shots, y %u shots\n",survey_check_blocks[i][0],survey_check_blocks[i][1],b->count[0],b->count[1]);
  assert(b->count[0]+b->count[1]>=3);
  for(unsigned a=0;a<2;++a)assert(abs(b->sum[a])<=b->count[a]); /* within rounding */
 }
 Survey(&check,15,-20);
 for(unsigned i=0;i<SURVEY_CHECK_BLOCKS;++i)for(unsigned a=0;a<2;++a){
  SurveyBlock *b=&check.block[i];if(!b->count[a])continue;
  float mean=(float)b->sum[a]/b->count[a],want=a?-20:15;
  assert(fabsf(mean-want)<=1.5f&&b->low[a]<=mean&&b->high[a]>=mean);
 }
 /* No reading, a far-off echo and an empty direction add nothing. */
 SurveyCheck before=check;
 SurveyCheck_Add(&check,0,(NavXY){1585,100},-1.5707963f,0);
 SurveyCheck_Add(&check,0,(NavXY){1585,100},-1.5707963f,2000);
 assert(!memcmp(&before,&check,sizeof check));
 if(argc>1){
  uint32_t head[2]={SURVEY_CHECK_FORMAT,2166136261U};
  const uint8_t *bytes=(const uint8_t *)&check;
  for(unsigned i=0;i<sizeof check;++i)head[1]=(head[1]^bytes[i])*16777619U;
  FILE *out=fopen(argv[1],"wb");assert(out);
  fwrite(head,4,2,out);fwrite(&check,sizeof check,1,out);fclose(out);
 }
 return 0;
}
