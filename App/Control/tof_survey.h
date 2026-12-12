#ifndef TOF_SURVEY_H
#define TOF_SURVEY_H
#include "path_follow.h"
#include "survey_filter.h"
#ifdef STM32F401xC
#include "stm32f4xx_hal.h"
#include <math.h>
#include <string.h>

/* Sector 1 is excluded from both executable regions in the linker script. */
#define SURVEY_BASE 0x08004000UL
#define SURVEY_FORMAT 0x53560101UL
static SurveyStep survey_steps[64];
static unsigned survey_count;
static uint8_t survey_full;
static const uint32_t *const survey_header=(const uint32_t *)SURVEY_BASE;
static const SurveyStep *const saved_steps=(const SurveyStep *)(SURVEY_BASE+12);
static SurveyCheck survey_check;
static SurveyWindow survey_window; /* shots of the step being recorded */
static uint32_t SurveyBytesHash(const void *data,unsigned length){
 const uint8_t *bytes=(const uint8_t *)data;
 uint32_t hash=2166136261U;
 for(unsigned i=0;i<length;++i)hash=(hash^bytes[i])*16777619U;
 return hash;
}
static uint32_t SurveyHash(const SurveyStep *steps,unsigned count){
 return SurveyBytesHash(steps,count*sizeof(*steps));
}
static void SurveyBegin(void){
 survey_count=0;survey_full=0;memset(&survey_check,0,sizeof survey_check);survey_window.open=0;
}
static int SurveyRecording(void){return 1;}
static void SurveyClose(void){
 if(survey_window.open&&survey_count)
  SurveyFilter_Close(&survey_window,&survey_steps[survey_count-1],&survey_check);
}
/* One step every SURVEY_STEP_MM; its ranges are written when it closes. */
static void SurveyRecord(unsigned sensor,FollowPose pose,uint16_t mm){
 if(SurveyFilter_Starts(&survey_window,pose.x_mm,pose.y_mm)){
  SurveyClose();
  if(survey_count==64){survey_full=1;return;}
  ++survey_count;
  SurveyFilter_Open(&survey_window,pose.x_mm,pose.y_mm,pose.yaw_rad);
 }
 SurveyFilter_Add(&survey_window,sensor,pose.x_mm,pose.y_mm,pose.yaw_rad,mm);
}
static void SurveyFinish(void){
 SurveyClose();
 unsigned valid_mask=0;
 for(unsigned i=0;i<survey_count;++i){
  for(unsigned j=0;j<4;++j)if(survey_steps[i].range[j])valid_mask|=1U<<j;
 }
 if(valid_mask!=15 || survey_full || HAL_FLASH_Unlock()!=HAL_OK)return;
 FLASH_EraseInitTypeDef erase={.TypeErase=FLASH_TYPEERASE_SECTORS,.Sector=FLASH_SECTOR_1,.NbSectors=1,.VoltageRange=FLASH_VOLTAGE_RANGE_3};
 uint32_t error;
 HAL_StatusTypeDef status=HAL_FLASHEx_Erase(&erase,&error);
 const uint8_t *bytes=(const uint8_t *)survey_steps;
 for(unsigned i=0;status==HAL_OK && i<survey_count*sizeof(SurveyStep);i+=4){
  uint32_t word;
  memcpy(&word,bytes+i,4);
  status=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,SURVEY_BASE+12+i,word);
 }
 if(status==HAL_OK)status=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,SURVEY_BASE+4,survey_count);
 if(status==HAL_OK)status=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,SURVEY_BASE+8,SurveyHash(survey_steps,survey_count));
 if(status==HAL_OK)status=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,SURVEY_BASE,SURVEY_FORMAT);
 /* Block check: magic written last. Read with.vscode/survey.ps1. */
 const uint8_t *table=(const uint8_t *)&survey_check;
 for(unsigned i=0;status==HAL_OK && i<sizeof survey_check;i+=4){
  uint32_t word;
  memcpy(&word,table+i,4);
  status=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,SURVEY_CHECK_BASE+8+i,word);
 }
 if(status==HAL_OK)status=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,SURVEY_CHECK_BASE+4,SurveyBytesHash(&survey_check,sizeof survey_check));
 if(status==HAL_OK)HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,SURVEY_CHECK_BASE,SURVEY_CHECK_FORMAT);
 HAL_FLASH_Lock();
}
/* The copy in flash, as dashboard frames. count 0: nothing saved. */
static int SurveyReport(char *buffer,size_t capacity,uint32_t now,unsigned offset,unsigned *next){
 unsigned count=survey_header[1];
 if(survey_header[0]!=SURVEY_FORMAT || count==0 || count>64 ||
    SurveyHash(saved_steps,count)!=survey_header[2])count=0;
 const uint32_t *head=(const uint32_t *)SURVEY_CHECK_BASE;
 const SurveyCheck *check=(const SurveyCheck *)(SURVEY_CHECK_BASE+8);
 if(!count || head[0]!=SURVEY_CHECK_FORMAT || head[1]!=SurveyBytesHash(check,sizeof *check))check=0;
 return SurveyFrame_Format(buffer,capacity,now,saved_steps,count,check,offset>count?count:offset,next);
}
#else
#define SurveyBegin() ((void)0)
#define SurveyRecording() 0
#define SurveyRecord(i,p,m) ((void)(m))
#define SurveyFinish() ((void)0)
#include "survey_frame.h"
static inline int SurveyReport(char *buffer,size_t capacity,uint32_t now,unsigned offset,unsigned *next){
 (void)offset;return SurveyFrame_Format(buffer,capacity,now,0,0,0,0,next);
}
#endif
#endif
