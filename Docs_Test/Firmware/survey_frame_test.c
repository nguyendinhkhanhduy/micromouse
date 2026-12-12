/* The survey frames the car sends. With an argument "json", prints them for Docs_Test/Web/survey.test.mjs. */
#include "survey_frame.h"
#include <assert.h>
#include <string.h>
static SurveyStep steps[SURVEY_STEPS_MAX];
static void Send(unsigned count,const SurveyCheck *check,int print){
 char line[1280];unsigned offset=0,next=0,frames=0;
 for(;;){
  int n=SurveyFrame_Format(line,sizeof line,4294967295U,steps,count,check,offset,&next);
  assert(n>0&&(size_t)n==strlen(line)&&line[n-1]=='\n');
  assert(!next||(next==offset+SURVEY_FRAME_ROWS&&next<count));
  assert((strstr(line,"\"check\"")!=NULL)==(!next&&check!=NULL));
  assert(!count||!strstr(line,"\"steps\":[]")); /* the dashboard rejects empty rows */
  if(print)fputs(line,stdout);
  ++frames;
  if(!next)break; /* same end rule as Telemetry_SendSurvey */
  offset=next;
 }
 assert(frames==(count?(count+SURVEY_FRAME_ROWS-1)/SURVEY_FRAME_ROWS:1));
}
int main(int argc,char **argv){
 (void)argv;
 for(unsigned i=0;i<SURVEY_STEPS_MAX;++i)
  steps[i]=(SurveyStep){-32768,-32768,-32768,{65535,65535,65535,(uint16_t)i},15};
 SurveyCheck check={0};
 for(unsigned i=0;i<SURVEY_CHECK_BLOCKS;++i)
  check.block[i]=(SurveyBlock){{-800*65535,150},{0,0},{0,0},{65535,10}};
 if(argc>1){Send(19,&check,1);return 0;}
 for(unsigned count=0;count<=SURVEY_STEPS_MAX;++count){Send(count,&check,0);Send(count,NULL,0);}
 char small[40];unsigned next=0;
 assert(!SurveyFrame_Format(small,sizeof small,0,steps,8,&check,0,&next));
 assert(!SurveyFrame_Format(small,sizeof small,0,steps,65,&check,0,&next));
 return 0;
}
