/* Survey median filter: stray and lone returns dropped, pose follows the shots used, the block check only sees filtered shots. */
#include "survey_filter.h"
#include <assert.h>
#include <stdlib.h>
static SurveyWindow w;
int main(void){
 SurveyStep step;
 assert(SurveyFilter_Starts(&w,0,0));
 SurveyFilter_Open(&w,100,200,1.0f);
 assert(!SurveyFilter_Starts(&w,159,200)&&SurveyFilter_Starts(&w,160,200));
 /* J4: one stray among good returns. J5: a lone return. J6: no agreement. J7: nothing usable. */
 const uint16_t j4[]={200,204,700,198,202};
 for(unsigned i=0;i<5;++i)SurveyFilter_Add(&w,0,100+5*i,200,1.0f,j4[i]);
 SurveyFilter_Add(&w,1,110,200,1.0f,300);
 SurveyFilter_Add(&w,2,100,200,1.0f,100);SurveyFilter_Add(&w,2,105,200,1.0f,300);SurveyFilter_Add(&w,2,110,200,1.0f,500);
 SurveyFilter_Add(&w,3,100,200,1.0f,0);
 SurveyFilter_Close(&w,&step,0);
 assert(step.range[0]==201&&!step.range[1]&&!step.range[2]&&!step.range[3]&&step.seen==1);
 /* mean of the four J4 shots used: x 100,105,115,120 */
 assert(step.x==110&&step.y==200&&step.angle==1000);
 /* Outside the window, after a turn, or past the buffer: ignored. */
 SurveyFilter_Open(&w,0,0,3.14f);
 SurveyFilter_Add(&w,0,61,0,3.14f,100);SurveyFilter_Add(&w,0,0,0,3.0f,100);
 assert(!w.count[0]);
 for(unsigned i=0;i<20;++i)SurveyFilter_Add(&w,0,0,0,-3.14f,100); /* wraps, same heading */
 assert(w.count[0]==SURVEY_SAMPLES);
 SurveyFilter_Close(&w,&step,0);
 assert(step.range[0]==100&&abs(abs(step.angle)-3140)<=3);
 /* Half the returns far off: not recorded. A closed window writes nothing. */
 SurveyFilter_Open(&w,0,0,0);
 SurveyFilter_Add(&w,0,0,0,0,100);SurveyFilter_Add(&w,0,0,0,0,101);
 SurveyFilter_Add(&w,0,0,0,0,400);SurveyFilter_Add(&w,0,0,0,0,600);
 SurveyFilter_Close(&w,&step,0);assert(!step.seen&&step.x==0);
 step.x=77;SurveyFilter_Close(&w,&step,0);assert(step.x==77);
 /* Block check: only the agreeing shots at a watched block count. */
 SurveyCheck check={0};uint8_t block,axis;float expected,along;
 NavXY axle={1585,150};float yaw=-1.5707963f;unsigned s=0;
 for(;s<4;++s)if(RangeObstacle_BlockFace((uint8_t)s,axle,yaw,SURVEY_CHECK_RANGE_MM,&block,&axis,&expected,&along))break;
 float by=axle.y_mm;
 while(s==4&&by<400){by+=5;axle.y_mm=by;for(s=0;s<4;++s)if(RangeObstacle_BlockFace((uint8_t)s,axle,yaw,SURVEY_CHECK_RANGE_MM,&block,&axis,&expected,&along))break;}
 assert(s<4);
 uint16_t mm=(uint16_t)lroundf(expected);
 SurveyFilter_Open(&w,axle.x_mm,axle.y_mm,yaw);
 for(unsigned i=0;i<3;++i)SurveyFilter_Add(&w,s,axle.x_mm,axle.y_mm,yaw,mm);
 SurveyFilter_Add(&w,s,axle.x_mm,axle.y_mm,yaw,(uint16_t)(mm+60));
 SurveyFilter_Close(&w,&step,&check);
 unsigned shots=0;
 for(unsigned i=0;i<SURVEY_CHECK_BLOCKS;++i)shots+=check.block[i].count[0]+check.block[i].count[1];
 assert(shots==3&&step.range[s]==mm);
 return 0;
}
