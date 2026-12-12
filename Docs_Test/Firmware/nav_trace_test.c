#include "nav_trace.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(int argc,char **argv){
 (void)argv;NavTrace_Reset();const uint32_t gains[6]={200000,200000,0,200000,200000,0};
 assert(NavTrace_UseManual());drive_trace_storage.manual[199][10]=123;
 assert(NavTrace_Begin(12345,gains,700));assert(!NavTrace_UseManual());
 for(unsigned ms=0;ms<=120000;ms+=20){
  int32_t r[15]={(int32_t)ms,3125,-500,7000,7000,6990,7010,7500,7600,125,-25,12000,42,850,3};
  NavTrace_Append(r,0);
 }
 int32_t final[15]={120023,40000,-500,300,400,290,390,1200,1300,499,-80,12500,745,500,7|(2<<NAV_TRACE_RETRY_SHIFT)};
 NavTrace_Append(final,1);NavTrace_End(3,5);
 const NavTraceInfo *s=NavTrace_Info();assert(s->count<=275&&s->count>100&&s->interval_ms>=400&&s->reason==3&&s->error==5);
 assert(!NavTrace_Begin(200000,gains,700)&&!NavTrace_UseManual());
 int32_t row[15];assert(NavTrace_Row(0,row)&&row[0]==0&&row[2]==-500);
 uint32_t previous=0;
 for(unsigned i=1;i<s->count;++i){assert(NavTrace_Row(i,row));assert((uint32_t)row[0]>previous);previous=(uint32_t)row[0];}
 assert(row[0]==120023&&row[1]==32767&&(row[14]&32768));
 char buffer[1280];unsigned samples=0;
 while(s->state==2){
  uint16_t count;int n=NavTrace_Format(buffer,sizeof buffer,200000,&count);
  assert(n>0&&n<1100&&count>0&&count<=8&&strstr(buffer,"\"config\":[200000,200000,0,200000,200000,0,700]"));
  if(argc>1)puts(buffer);
  samples+=count;NavTrace_Sent(count);
 }
 assert(samples==s->count&&s->state==3);NavTrace_RequestReplay();assert(s->state==3);NavTrace_Service();assert(s->state==2&&s->sent==0);
 NavTrace_Sent(s->count);assert(NavTrace_UseManual());drive_trace_storage.manual[0][0]=999;assert(!NavTrace_Row(0,row));
 assert(NavTrace_Begin(300000,gains,700));NavTrace_Config(gains,700);assert(!s->changed);
 NavTrace_Config(gains,600);assert(s->changed&&s->config[6]==700);
 int32_t r[15]={0};NavTrace_Append(r,0);r[0]=21;NavTrace_Append(r,1);NavTrace_End(2,0);assert(s->count==2&&s->reason==2);
 if(argc==1)puts("PASS: bounded shared RAM, full-run decimation, timestamps, final fault row, overflow flag, frozen config, upload/replay and ownership.");
 return 0;
}
