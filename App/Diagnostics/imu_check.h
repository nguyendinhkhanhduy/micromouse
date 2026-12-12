#ifndef IMU_CHECK_H
#define IMU_CHECK_H
#include <stdint.h>
typedef struct {
 uint8_t phase; /* 0=init failure,1=stationary calibration,2=measuring,3=calibration timeout,4=settling */
 uint8_t reject_reason;uint32_t rejected; /* 1=invalid,2=gyro high,3=gravity,4=noise,5=I2C */
 uint8_t yaw_valid;uint32_t yaw_gaps;
 uint16_t samples;uint32_t errors,saturated,max_read_ms,max_gap_ms;
 float min_z_dps,max_z_dps;uint32_t positive_samples,negative_samples;
 float bias_x,bias_y,bias_z,noise_z_dps,max_abs_z_dps,corrected_z_dps,yaw_deg,accel_norm_g;
} ImuCheckState;
extern volatile ImuCheckState imu_check;
void ImuCheck_Init(void);
void ImuCheck_Task(void);
#endif