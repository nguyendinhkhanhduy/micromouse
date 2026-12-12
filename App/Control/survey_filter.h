#ifndef SURVEY_FILTER_H
#define SURVEY_FILTER_H
/* Median filter of the survey run: several shots per recorded step instead of the first one. */
#include "survey_frame.h"
#include <math.h>
#include <string.h>
#define SURVEY_STEP_MM 60.0f      /* travel between recorded steps */
#define SURVEY_WINDOW_MM 60.0f    /* the whole step: at 150 mm/s an outer sensor fires only 2-3 times */
#define SURVEY_WINDOW_RAD .08f    /* and only while the heading barely changed */
#define SURVEY_SAMPLES 7U         /* per sensor and step */
#define SURVEY_AGREE_MM 30        /* farther from the median is a stray return */
#define SURVEY_AGREE_MIN 2U       /* a lone return is not recorded */
typedef struct { int16_t x,y,angle;uint16_t mm; } SurveySample;
typedef struct {
 SurveySample sample[4][SURVEY_SAMPLES];
 float x,y,yaw; /* step start */
 uint8_t count[4],open;
} SurveyWindow;
static inline int SurveyFilter_Starts(const SurveyWindow *w,float x,float y){
 return !w->open || hypotf(x-w->x,y-w->y)>=SURVEY_STEP_MM;
}
static inline void SurveyFilter_Open(SurveyWindow *w,float x,float y,float yaw){
 w->x=x;w->y=y;w->yaw=yaw;memset(w->count,0,sizeof w->count);w->open=1;
}
/* mm 0: the shot saw nothing usable. */
static inline void SurveyFilter_Add(SurveyWindow *w,unsigned sensor,float x,float y,float yaw,uint16_t mm){
 if(!w->open||sensor>=4||!mm||w->count[sensor]>=SURVEY_SAMPLES||
    hypotf(x-w->x,y-w->y)>SURVEY_WINDOW_MM||
    fabsf(remainderf(yaw-w->yaw,6.2831853f))>SURVEY_WINDOW_RAD)return;
 w->sample[sensor][w->count[sensor]++]=(SurveySample){(int16_t)lroundf(x),(int16_t)lroundf(y),(int16_t)lroundf(1000*yaw),mm};
}
static inline uint16_t SurveyFilter_Median(const uint16_t *values,unsigned count){
 uint16_t sorted[SURVEY_SAMPLES];
 for(unsigned i=0;i<count;++i){
  unsigned j=i;
  for(;j&&sorted[j-1]>values[i];--j)sorted[j]=sorted[j-1];
  sorted[j]=values[i];
 }
 return (uint16_t)(((unsigned)sorted[(count-1)/2]+sorted[count/2]+1)/2);
}
/* Writes the step: for each sensor the median of the returns that agree, 0 when fewer than two or at most half agree. */
static inline void SurveyFilter_Close(SurveyWindow *w,SurveyStep *step,SurveyCheck *check){
 if(!w->open)return;
 w->open=0;
 float x=0,y=0,turn=0;unsigned used=0;
 *step=(SurveyStep){0};
 for(unsigned s=0;s<4;++s){
  unsigned n=w->count[s],agree=0;uint16_t values[SURVEY_SAMPLES],kept[SURVEY_SAMPLES];
  uint8_t inside[SURVEY_SAMPLES];
  if(!n)continue;
  for(unsigned i=0;i<n;++i)values[i]=w->sample[s][i].mm;
  int median=SurveyFilter_Median(values,n);
  for(unsigned i=0;i<n;++i){
   inside[i]=abs((int)values[i]-median)<=SURVEY_AGREE_MM;
   if(inside[i])kept[agree++]=values[i];
  }
  if(agree<SURVEY_AGREE_MIN||2*agree<=n)continue;
  step->range[s]=SurveyFilter_Median(kept,agree);step->seen|=(uint16_t)(1U<<s);
  for(unsigned i=0;i<n;++i){
   if(!inside[i])continue;
   const SurveySample *q=&w->sample[s][i];
   x+=q->x;y+=q->y;turn+=remainderf(q->angle*.001f-w->yaw,6.2831853f);++used;
   if(check)SurveyCheck_Add(check,(uint8_t)s,(NavXY){q->x,q->y},q->angle*.001f,q->mm);
  }
 }
 step->x=(int16_t)lroundf(used?x/used:w->x);
 step->y=(int16_t)lroundf(used?y/used:w->y);
 step->angle=(int16_t)lroundf(1000*remainderf(w->yaw+(used?turn/used:0),6.2831853f));
}
#endif
