#ifndef SURVEY_CHECK_H
#define SURVEY_CHECK_H
/* Survey run: how far each watched block appears from its map position. */
#include "range_obstacle.h"
#include <math.h>
#define SURVEY_CHECK_BASE 0x08004800UL /* same flash sector as the steps */
#define SURVEY_CHECK_FORMAT 0x4B430101UL
#define SURVEY_CHECK_BLOCKS 5U
#define SURVEY_CHECK_RANGE_MM 350.0f
#define SURVEY_CHECK_GATE_MM 80.0f /* farther off than this is another surface */
/* Block centres in cm, same order in.vscode/survey.ps1. */
static const uint8_t survey_check_blocks[SURVEY_CHECK_BLOCKS][2]={{85,100},{125,85},{145,45},{145,15},{175,25}};
/* Index [0] x, [1] y; mm, positive towards +x / +y. 20 bytes per block. */
typedef struct { int32_t sum[2];int16_t low[2],high[2];uint16_t count[2]; } SurveyBlock;
typedef struct { SurveyBlock block[SURVEY_CHECK_BLOCKS]; } SurveyCheck;
_Static_assert(sizeof(SurveyCheck)==100,"layout read by .vscode/survey.ps1");
static inline void SurveyCheck_Add(SurveyCheck *check,uint8_t sensor,NavXY axle,float yaw,uint16_t mm){
 uint8_t hit,axis;float expected,along;
 if(!check||!mm||!RangeObstacle_BlockFace(sensor,axle,yaw,SURVEY_CHECK_RANGE_MM,&hit,&axis,&expected,&along))return;
 float error=(float)mm-expected;
 if(fabsf(error)>SURVEY_CHECK_GATE_MM)return;
 for(unsigned i=0;i<SURVEY_CHECK_BLOCKS;++i){
  if(nav_fixed_obstacles[hit].x_cm!=survey_check_blocks[i][0]||nav_fixed_obstacles[hit].y_cm!=survey_check_blocks[i][1])continue;
  SurveyBlock *b=&check->block[i];int16_t shift=(int16_t)lroundf(error*along);
  if(b->count[axis]==UINT16_MAX)return;
  if(!b->count[axis]||shift<b->low[axis])b->low[axis]=shift;
  if(!b->count[axis]||shift>b->high[axis])b->high[axis]=shift;
  b->sum[axis]+=shift;++b->count[axis];
 }
}
#endif
