#pragma once

#define HW_TEST_VL53      0
#define HW_TEST_N20       1
#define HW_TEST_MPU       2
#define HW_TEST_BLUETOOTH 3
#define HW_TEST_IR        4
#define HW_TEST_I2C_SCAN  5
#define HW_TEST_TELEMETRY 6
#define HW_TEST_AVOID     7
#define HW_TEST_REMOTE    8
#define HW_TEST_ENCODER_CAL 9
#define HW_TEST_STRAIGHT 10
#define HW_TEST_IMU_CHECK 12 /* Motor off, raw gyro and stationary statistics. */
#define HW_TEST_NAV      11 /* A* diagnostics only; motors stay disabled. */
#define HW_TEST_PWM_PROBE 13 /* Fixed PA8/PB10 PWM, motor bridge disabled. */

/* Select ONE test, rebuild, then flash. VL53 ports are selected in vl53_test.h. */
#ifndef HARDWARE_TEST_MODE
#define HARDWARE_TEST_MODE HW_TEST_REMOTE
#endif
#if HARDWARE_TEST_MODE < 0 || HARDWARE_TEST_MODE > 13
#error Invalid HARDWARE_TEST_MODE
#endif
