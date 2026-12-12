#ifndef NAV_TRACE_H
#define NAV_TRACE_H
#include <stdint.h>
#include <stddef.h>
/* Firmware revision reported to the dashboard in every frame. */
#define MOTION_REV 173
/* Row flags: bits 0-7 limits, 8-9 cumulative IMU retries, 15 clipped. */
#define NAV_TRACE_RETRY_SHIFT 8U
#define NAV_TRACE_CAPACITY 275U
#define NAV_TRACE_COLUMNS 15U
enum {TRACE_MANUAL,TRACE_NAV};
/* 32 bytes per row, sharing the existing 8800-byte manual log buffer. */
typedef struct {
 uint32_t elapsed_ms;
 int16_t x10,y10,ref_l10,ref_r10,speed_l10,speed_r10,pwm_l100,pwm_r100;
 int16_t cross100,heading_mrad,curvature_u6;
 uint16_t curve_index,scale1000,flags;
} NavTraceRow;
typedef union {int32_t manual[200][11];NavTraceRow nav[NAV_TRACE_CAPACITY];} DriveTraceStorage;
extern DriveTraceStorage drive_trace_storage;
extern uint8_t drive_trace_owner;
typedef struct {
 uint32_t id,start_ms,last_ms;
 uint32_t config[7]; /* six gains x1e6, cruise mm/s, frozen at start */
 uint16_t count,sent,interval_ms;
 uint8_t state,reason,error,changed; /* state: 0idle,1record,2send,3sent */
} NavTraceInfo;
void NavTrace_Reset(void);
uint8_t NavTrace_Begin(uint32_t start_ms,const volatile uint32_t gains[6],uint16_t target);
void NavTrace_Config(const volatile uint32_t gains[6],uint16_t target);
void NavTrace_Append(const int32_t row[NAV_TRACE_COLUMNS],uint8_t force);
void NavTrace_End(uint8_t reason,uint8_t error); /* 1goal,2STOP,3fault */
const NavTraceInfo *NavTrace_Info(void);
uint8_t NavTrace_Row(uint16_t index,int32_t row[NAV_TRACE_COLUMNS]);
void NavTrace_Sent(uint16_t rows);
uint8_t NavTrace_UseManual(void);
/* ISR only requests replay; Service executes it in the main loop. */
void NavTrace_RequestReplay(void);
void NavTrace_Service(void);
/* Complete JSON object, no newline; caller may append control ACK fields. */
int NavTrace_Format(char *buffer,size_t capacity,uint32_t now,uint16_t *rows);
#endif
