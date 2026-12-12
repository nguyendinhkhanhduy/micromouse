#include "nav_trace.h"
#include <limits.h>
#include <stdio.h>
_Static_assert(sizeof(NavTraceRow)==32,"nav log row size");
_Static_assert(sizeof(DriveTraceStorage)==8800,"shared log must not grow");
DriveTraceStorage drive_trace_storage;
uint8_t drive_trace_owner;
static NavTraceInfo trace;
static volatile uint8_t replay;
void NavTrace_Reset(void){trace=(NavTraceInfo){0};replay=0;drive_trace_owner=TRACE_MANUAL;}
const NavTraceInfo *NavTrace_Info(void){return &trace;}
uint8_t NavTrace_Begin(uint32_t start,const volatile uint32_t gains[6],uint16_t target){
 if(trace.state==1||trace.state==2)return 0; /* preserve unsent run */
 uint32_t id=trace.id+1;
 trace=(NavTraceInfo){.id=id?id:1,.start_ms=start,.interval_ms=100,.state=1};
 for(unsigned i=0;i<6;++i)trace.config[i]=gains[i];
 trace.config[6]=target;
 drive_trace_owner=TRACE_NAV;return 1;
}
void NavTrace_Config(const volatile uint32_t gains[6],uint16_t target){
 if(trace.state!=1)return;
 for(unsigned i=0;i<6;++i)if(trace.config[i]!=gains[i])trace.changed=1;
 if(trace.config[6]!=target)trace.changed=1;
}
static int16_t Signed(int32_t value,uint16_t *flags){
 if(value>INT16_MAX){*flags|=32768U;return INT16_MAX;}
 if(value<INT16_MIN){*flags|=32768U;return INT16_MIN;}
 return (int16_t)value;
}
void NavTrace_Append(const int32_t v[NAV_TRACE_COLUMNS],uint8_t force){
 if(trace.state!=1||drive_trace_owner!=TRACE_NAV)return;
 uint32_t elapsed=(uint32_t)v[0];
 if(trace.count&&!force&&elapsed-trace.last_ms<trace.interval_ms)return;
 if(trace.count&&elapsed<trace.last_ms)return;
 if(trace.count&&elapsed==trace.last_ms){if(!force)return;--trace.count;}
 if(trace.count==NAV_TRACE_CAPACITY){
  unsigned kept=0;
  for(unsigned i=0;i<trace.count;i+=2)drive_trace_storage.nav[kept++]=drive_trace_storage.nav[i];
  trace.count=(uint16_t)kept;
  if(trace.interval_ms<=30000)trace.interval_ms*=2;
  if(!force&&elapsed-trace.last_ms<trace.interval_ms)return;
 }
 uint16_t flags=(uint16_t)v[14];
 NavTraceRow *r=&drive_trace_storage.nav[trace.count++];
 r->elapsed_ms=elapsed;
 r->x10=Signed(v[1],&flags);r->y10=Signed(v[2],&flags);
 r->ref_l10=Signed(v[3],&flags);r->ref_r10=Signed(v[4],&flags);
 r->speed_l10=Signed(v[5],&flags);r->speed_r10=Signed(v[6],&flags);
 r->pwm_l100=Signed(v[7],&flags);r->pwm_r100=Signed(v[8],&flags);
 r->cross100=Signed(v[9],&flags);r->heading_mrad=Signed(v[10],&flags);r->curvature_u6=Signed(v[11],&flags);
 r->curve_index=(uint16_t)v[12];r->scale1000=(uint16_t)v[13];r->flags=flags;
 trace.last_ms=elapsed;
}
void NavTrace_End(uint8_t reason,uint8_t error){
 if(trace.state!=1)return;
 trace.reason=reason;trace.error=error;trace.sent=0;trace.state=trace.count?2:3;
}
uint8_t NavTrace_Row(uint16_t index,int32_t v[NAV_TRACE_COLUMNS]){
 if(drive_trace_owner!=TRACE_NAV||trace.state<2||index>=trace.count)return 0;
 const NavTraceRow *r=&drive_trace_storage.nav[index];
 v[0]=(int32_t)r->elapsed_ms;v[1]=r->x10;v[2]=r->y10;v[3]=r->ref_l10;v[4]=r->ref_r10;
 v[5]=r->speed_l10;v[6]=r->speed_r10;v[7]=r->pwm_l100;v[8]=r->pwm_r100;
 v[9]=r->cross100;v[10]=r->heading_mrad;v[11]=r->curvature_u6;
 v[12]=r->curve_index;v[13]=r->scale1000;v[14]=r->flags;return 1;
}
void NavTrace_Sent(uint16_t rows){
 if(trace.state!=2||rows>trace.count-trace.sent)return;
 trace.sent+=rows;if(trace.sent==trace.count)trace.state=3;
}
uint8_t NavTrace_UseManual(void){
 if(trace.state==1||trace.state==2)return 0;
 drive_trace_owner=TRACE_MANUAL;return 1;
}
void NavTrace_RequestReplay(void){replay=1;}
void NavTrace_Service(void){
 if(!replay)return;
 replay=0;
 if(drive_trace_owner==TRACE_NAV&&trace.state==3&&trace.count){trace.sent=0;trace.state=2;}
}
int NavTrace_Format(char *buffer,size_t cap,uint32_t now,uint16_t *rows){
 *rows=0;if(trace.state!=2||drive_trace_owner!=TRACE_NAV||cap<600)return 0;
 int n=snprintf(buffer,cap,"{\"v\":1,\"ms\":%lu,\"motion_rev\":%u,\"nav_trace\":{\"id\":%lu,\"total\":%u,\"offset\":%u,\"interval_ms\":%u,\"start_ms\":%lu,\"reason\":%u,\"error\":%u,\"changed\":%u,\"config\":[",
  (unsigned long)now,(unsigned)MOTION_REV,(unsigned long)trace.id,trace.count,trace.sent,trace.interval_ms,(unsigned long)trace.start_ms,trace.reason,trace.error,trace.changed);
 if(n<=0||(size_t)n>=cap)return 0;
 for(unsigned i=0;i<7;++i){int add=snprintf(buffer+n,cap-(size_t)n,"%s%lu",i?",":"",(unsigned long)trace.config[i]);if(add<=0||(size_t)add>=cap-(size_t)n)return 0;n+=add;}
 int add=snprintf(buffer+n,cap-(size_t)n,"],\"rows\":[");if(add<=0||(size_t)add>=cap-(size_t)n)return 0;n+=add;
 while(*rows<8&&trace.sent+*rows<trace.count&&cap-(size_t)n>400){
  int32_t row[NAV_TRACE_COLUMNS];if(!NavTrace_Row(trace.sent+*rows,row))break;
  buffer[n++]=*rows?',':' ';buffer[n++]='[';
  for(unsigned i=0;i<NAV_TRACE_COLUMNS;++i){add=snprintf(buffer+n,cap-(size_t)n,"%s%ld",i?",":"",(long)row[i]);if(add<=0||(size_t)add>=cap-(size_t)n)return 0;n+=add;}
  buffer[n++]=']';++*rows;
 }
 if(!*rows)return 0;
 add=snprintf(buffer+n,cap-(size_t)n,"],\"state\":%u}}",trace.sent+*rows==trace.count?3U:2U);
 if(add<=0||(size_t)add>=cap-(size_t)n)return 0;
 return n+add;
}
