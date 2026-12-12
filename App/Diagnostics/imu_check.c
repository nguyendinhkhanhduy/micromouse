#include "imu_check.h"
#include "mpu_test.h"
#include "vl53_test.h"
#include "telemetry_test.h"
#include "main.h"
#include <math.h>
volatile ImuCheckState imu_check;
static uint32_t last_sample,last_report,settle_started,cal_started;
static float sum_x,sum_y,sum_z,sum_z2,previous_z;
static uint32_t angle_tick;static uint8_t angle_seeded;
static void Reject(uint8_t reason){
 imu_check.reject_reason=reason;++imu_check.rejected;imu_check.samples=0;
 sum_x=sum_y=sum_z=sum_z2=0;
}
void ImuCheck_Init(void){
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_RESET);
 imu_check=(ImuCheckState){0};sum_x=sum_y=sum_z=sum_z2=0;angle_seeded=0;
 /* All four modules are addressed, but no ranging during IMU diagnosis. */
 VL53_Test_InitSelected(0x0F);MPU_Test_Init();
 if(mpu_test.ready&&mpu_test.config_ok)imu_check.phase=4;
 last_sample=last_report=settle_started=HAL_GetTick();cal_started=0;
 HAL_NVIC_SetPriority(USART1_IRQn,5,0);HAL_NVIC_EnableIRQ(USART1_IRQn);
}
void ImuCheck_Task(void){
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_RESET);
 uint32_t now=HAL_GetTick(),gap=now-last_sample;
 if(imu_check.phase==4&&now-settle_started>=2000){imu_check.phase=1;cal_started=now;}
 if(imu_check.phase==1&&now-cal_started>=20000)imu_check.phase=3;
 if(imu_check.phase&&gap>=10){
  last_sample=now;
  if(gap>imu_check.max_gap_ms)imu_check.max_gap_ms=gap;
  if(MPU_Test_ReadNow(10)!=HAL_OK||!mpu_test.valid){++imu_check.errors;if(imu_check.phase==1)Reject(5);
   if(imu_check.phase==2){imu_check.yaw_valid=0;++imu_check.yaw_gaps;angle_seeded=0;}}
  else{
   float ax=mpu_test.ax_g,ay=mpu_test.ay_g,az=mpu_test.az_g;
   float z=mpu_test.gz_dps;
   imu_check.accel_norm_g=sqrtf(ax*ax+ay*ay+az*az);
   if(mpu_test.read_ms>imu_check.max_read_ms)imu_check.max_read_ms=mpu_test.read_ms;
   if(fabsf(z)>imu_check.max_abs_z_dps)imu_check.max_abs_z_dps=fabsf(z);
   if(fabsf(z)>MPU_GYRO_CLIP_DPS)++imu_check.saturated;
   if(imu_check.phase==1){
    if(!isfinite(z)||!isfinite(mpu_test.gx_dps)||!isfinite(mpu_test.gy_dps)||!isfinite(imu_check.accel_norm_g))Reject(1);
    else if(fabsf(mpu_test.gx_dps)>5||fabsf(mpu_test.gy_dps)>5||fabsf(z)>5)Reject(2);
    else if(imu_check.accel_norm_g<.9f||imu_check.accel_norm_g>1.1f)Reject(3);
    else{
     sum_x+=mpu_test.gx_dps;sum_y+=mpu_test.gy_dps;sum_z+=z;sum_z2+=z*z;
     if(++imu_check.samples>=200){
      imu_check.bias_x=sum_x/200;imu_check.bias_y=sum_y/200;imu_check.bias_z=sum_z/200;
      imu_check.noise_z_dps=sqrtf(fmaxf(0,sum_z2/200-imu_check.bias_z*imu_check.bias_z));
      if(imu_check.noise_z_dps>1.5f)Reject(4);else{imu_check.phase=2;imu_check.yaw_deg=0;imu_check.yaw_valid=1;imu_check.yaw_gaps=0;angle_seeded=0;}
     }
    }
   }else if(imu_check.phase==2){
    imu_check.corrected_z_dps=z-imu_check.bias_z;
    float corrected=imu_check.corrected_z_dps;
    if(corrected<imu_check.min_z_dps)imu_check.min_z_dps=corrected;
    if(corrected>imu_check.max_z_dps)imu_check.max_z_dps=corrected;
    if(fabsf(z)<=MPU_GYRO_CLIP_DPS){
     if(corrected>5)++imu_check.positive_samples;
     if(corrected< -5)++imu_check.negative_samples;
    }
    /* Integrate on MCU sample timestamps, never on browser frame cadence. */
    uint32_t stamp=HAL_GetTick(),dt=stamp-angle_tick;
    if(!isfinite(corrected)||fabsf(z)>MPU_GYRO_CLIP_DPS){
     imu_check.yaw_valid=0;++imu_check.yaw_gaps;angle_seeded=0;
    }else{
     if(angle_seeded){
      if(dt<=40)imu_check.yaw_deg+=(previous_z+corrected)*.5f*(dt/1000.0f);
      else{imu_check.yaw_valid=0;++imu_check.yaw_gaps;}
     }
     previous_z=corrected;angle_tick=stamp;angle_seeded=1;
    }
   }
  }
 }
 if(now-last_report>=1000){last_report=now;Telemetry_SendFrame();}
}