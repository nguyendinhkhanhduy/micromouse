#include "mpu_test.h"
#include "imu_check.h"
#include "vl53_test.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
I2C_HandleTypeDef hi2c1;
static uint8_t regs[256];static uint32_t tick;static int corrupt,read_error,reports;
void HAL_NVIC_SetPriority(int i,int p,int s){(void)i;(void)p;(void)s;}
void HAL_NVIC_EnableIRQ(int i){assert(i==USART1_IRQn);}
uint32_t HAL_GetTick(void){return tick;}
void HAL_Delay(uint32_t ms){tick+=ms;}
void HAL_GPIO_WritePin(void*p,uint16_t pin,int state){(void)p;assert(pin==GPIO_PIN_0&&state==GPIO_PIN_RESET);}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef*u,uint16_t addr,uint16_t reg,uint16_t size,uint8_t*p,uint16_t n,uint32_t timeout){
 (void)u;(void)size;assert(timeout<=100);if(addr!=0xD0)return HAL_ERROR;
 ++tick;if(read_error&&reg==0x3B)return HAL_TIMEOUT;
 memcpy(p,regs+reg,n);if(corrupt&&reg==0x1B)*p=8;return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef*u,uint16_t addr,uint16_t reg,uint16_t size,uint8_t*p,uint16_t n,uint32_t timeout){
 (void)u;(void)size;(void)timeout;assert(addr==0xD0);memcpy(regs+reg,p,n);return HAL_OK;
}
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef*u){(void)u;return read_error?32:0;}
void VL53_Test_InitSelected(uint8_t mask){assert(mask==15);}
void Telemetry_SendFrame(void){++reports;}
static void Put(uint8_t reg,int16_t v){regs[reg]=(uint16_t)v>>8;regs[reg+1]=(uint16_t)v&255;}
static void Clear(void){memset(regs,0,sizeof regs);regs[0x75]=0x68;corrupt=read_error=0;Put(0x3F,16384);}
int main(void){
 Clear();MPU_Test_Init();assert(mpu_test.ready&&mpu_test.config_ok);
 Put(0x43,164);Put(0x45,-164);Put(0x47,328);
 assert(MPU_Test_ReadNow(10)==HAL_OK&&mpu_test.valid);
 assert(fabsf(mpu_test.ax_g)<.001f&&fabsf(mpu_test.az_g-1)<.001f);
 assert(fabsf(mpu_test.gx_dps-5)<.001f&&fabsf(mpu_test.gy_dps+5)<.001f&&fabsf(mpu_test.gz_dps-10)<.001f);
 Put(0x47,-32768);MPU_Test_ReadNow(10);assert(mpu_test.gz==-32768&&mpu_test.gz_dps< -990);
 read_error=1;assert(MPU_Test_ReadNow(10)==HAL_TIMEOUT&&!mpu_test.valid&&mpu_test.i2c_error==32);
 Clear();corrupt=1;MPU_Test_Init();assert(!mpu_test.ready&&!mpu_test.config_ok&&mpu_test.failed_reg==0x1B&&mpu_test.observed_reg==8);
 Clear();ImuCheck_Init();assert(imu_check.phase==4);
 Put(0x47,33);
 tick+=2000;ImuCheck_Task();assert(imu_check.phase==1&&imu_check.samples==1);
 for(int i=0;i<199;++i){tick+=20;ImuCheck_Task();}
 assert(imu_check.phase==2&&imu_check.samples==200&&fabsf(imu_check.bias_z-(33/MPU_GYRO_LSB_PER_DPS))<.001f&&imu_check.noise_z_dps<.001f);
 Put(0x47,361);tick+=20;ImuCheck_Task();assert(fabsf(imu_check.corrected_z_dps-10)<.001f);
 Put(0x47,-328);tick+=20;ImuCheck_Task();assert(imu_check.min_z_dps< -10&&imu_check.negative_samples==1&&imu_check.positive_samples==1);
 Put(0x47,33);tick+=20;ImuCheck_Task();assert(imu_check.min_z_dps< -10&&imu_check.max_z_dps>9.999f&&fabsf(imu_check.corrected_z_dps)<.001f);
 Put(0x47,32767);tick+=20;ImuCheck_Task();assert(imu_check.saturated==1);
  Clear();ImuCheck_Init();Put(0x47,328);tick+=2000;ImuCheck_Task();
 assert(imu_check.phase==1&&imu_check.samples==0&&imu_check.rejected==1&&imu_check.reject_reason==2);
 Put(0x47,0);for(int i=0;i<200;++i){tick+=20;ImuCheck_Task();}assert(imu_check.phase==2);
 Clear();ImuCheck_Init();Put(0x3F,0);tick+=2000;ImuCheck_Task();assert(imu_check.reject_reason==3&&imu_check.samples==0);
 for(int i=0;i<1001;++i){tick+=20;ImuCheck_Task();}assert(imu_check.phase==3);
 assert(reports>0);
 assert(VL53_Test_CorrectedMm(0,100)==100&&VL53_Test_CorrectedMm(1,100)==110);
 assert(VL53_Test_CorrectedMm(2,100)==100&&VL53_Test_CorrectedMm(3,100)==100);
 assert(VL53_Test_CorrectedMm(1,65530)==65535);
 Clear();ImuCheck_Init();Put(0x47,33);tick+=2000;ImuCheck_Task();
 for(int i=0;i<199;++i){tick+=20;ImuCheck_Task();}
 assert(imu_check.phase==2&&imu_check.yaw_valid);
 Put(0x47,1017); /* Difference from bias is 984 raw counts = +30 dps. */
 for(int i=0;i<151;++i){tick+=19;ImuCheck_Task();}
 assert(fabsf(imu_check.yaw_deg-90)<.02f&&imu_check.yaw_valid&&imu_check.yaw_gaps==0);
 Put(0x47,-951); /* Difference from bias is -984 raw counts = -30 dps. */
 for(int i=0;i<151;++i){tick+=19;ImuCheck_Task();}
 assert(fabsf(imu_check.yaw_deg)<.02f);
 tick+=200;ImuCheck_Task();assert(!imu_check.yaw_valid&&imu_check.yaw_gaps==1);
 read_error=1;tick+=20;ImuCheck_Task();assert(!imu_check.yaw_valid&&imu_check.yaw_gaps==2);
 read_error=0;Put(0x47,33);tick+=20;ImuCheck_Task();assert(!imu_check.yaw_valid);
 Clear();ImuCheck_Init();tick+=2000;ImuCheck_Task();
 for(int i=0;i<199;++i){tick+=20;ImuCheck_Task();}
 Put(0x47,16400); /* 500 deg/s: valid in +/-1000 range. */
 for(int i=0;i<19;++i){tick+=9;ImuCheck_Task();}
 assert(fabsf(imu_check.yaw_deg-90)<.05f&&imu_check.yaw_valid&&imu_check.saturated==0);
 Put(0x47,32767);tick+=9;ImuCheck_Task();assert(!imu_check.yaw_valid&&imu_check.saturated==1);
 puts("PASS: MPU config readback, signed raw conversion, g/dps scales, I2C failure, stationary bias/noise, rotation, saturation, moving during calibration; J5 +10 mm only.");
}