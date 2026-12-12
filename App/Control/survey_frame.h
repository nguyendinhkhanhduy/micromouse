#ifndef SURVEY_FRAME_H
#define SURVEY_FRAME_H
/* The saved survey as JSON lines for the dashboard. */
#include "survey_check.h"
#include <stdio.h>
#define SURVEY_STEPS_MAX 64U
#define SURVEY_FRAME_ROWS 8U
typedef struct {
 int16_t x,y,angle; /* mm, mm, mrad */
 uint16_t range[4],seen;
} SurveyStep;
/* One frame from step `offset`. */
static inline int SurveyFrame_Format(char *buffer,size_t capacity,uint32_t now,const SurveyStep *steps,
                                     unsigned count,const SurveyCheck *check,unsigned offset,unsigned *next){
 if(!buffer||!next||count>SURVEY_STEPS_MAX||offset>count||(count&&!steps))return 0;
 unsigned end=offset+SURVEY_FRAME_ROWS;if(end>count)end=count;
 size_t used=0;int n;
#define SURVEY_PUT(...) do{n=snprintf(buffer+used,capacity-used,__VA_ARGS__); \
  if(n<0||(size_t)n>=capacity-used){return 0;} \
  used+=(size_t)n;}while(0)
 if(!capacity)return 0;
 SURVEY_PUT("{\"v\":1,\"ms\":%lu,\"survey\":{\"count\":%u,\"offset\":%u,\"steps\":[",(unsigned long)now,count,offset);
 for(unsigned i=offset;i<end;++i){
  const SurveyStep *s=&steps[i];
  SURVEY_PUT("%s[%d,%d,%d,%u,%u,%u,%u]",i>offset?",":"",s->x,s->y,s->angle,s->range[0],s->range[1],s->range[2],s->range[3]);
 }
 SURVEY_PUT("]");
 if(end==count&&check){
  /* Per block: x shots, y shots, mean dx, mean dy (mm). */
  SURVEY_PUT(",\"check\":[");
  for(unsigned i=0;i<SURVEY_CHECK_BLOCKS;++i){
   const SurveyBlock *b=&check->block[i];
   SURVEY_PUT("%s[%u,%u,%ld,%ld]",i?",":"",b->count[0],b->count[1],
              b->count[0]?(long)(b->sum[0]/(int32_t)b->count[0]):0L,b->count[1]?(long)(b->sum[1]/(int32_t)b->count[1]):0L);
  }
  SURVEY_PUT("]");
 }
 SURVEY_PUT("}}\r\n");
#undef SURVEY_PUT
 *next=end<count?end:0;return (int)used;
}
#endif
