#include "hardware_test.h"
#include "main.h"
#include "n20_test.h"
#include "mpu_test.h"
#include "bluetooth_test.h"
#include "ir_test.h"
#include "vl53_test.h"
#include "i2c_scan_test.h"
#include "telemetry_test.h"
#include "avoid_test.h"
#include "remote_control.h"
#include "encoder_cal.h"
#include "straight_test.h"
#include "nav_test.h"
#include "nav_run.h"
#include "imu_check.h"

void HardwareTest_Init(void)
{
    /* Disable motor driver and VL53 modules during standalone tests. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7,
                      GPIO_PIN_RESET);
    switch (HARDWARE_TEST_MODE) {
    case HW_TEST_VL53: VL53_Test_Init(); break;
    case HW_TEST_N20: N20_Test_Init(); break;
    case HW_TEST_PWM_PROBE: N20_PWMProbe_Init(); break;
    case HW_TEST_MPU: MPU_Test_Init(); break;
    case HW_TEST_IMU_CHECK: ImuCheck_Init(); break;
    case HW_TEST_BLUETOOTH: Bluetooth_Test_Init(); break;
    case HW_TEST_IR: IR_Test_Init(); break;
    case HW_TEST_I2C_SCAN: I2C_Scan_Test_Init(); break;
    case HW_TEST_TELEMETRY: Telemetry_Test_Init(); break;
    case HW_TEST_AVOID: Avoid_Test_Init(); break;
    case HW_TEST_REMOTE: RemoteControl_Init(); break;
    case HW_TEST_ENCODER_CAL: EncoderCal_Init(); break;
    case HW_TEST_STRAIGHT: StraightTest_Init(); break;
    case HW_TEST_NAV: NavTest_Init(); break;
    default: break;
    }
}

void HardwareTest_Task(void)
{
    switch (HARDWARE_TEST_MODE) {
    case HW_TEST_VL53: VL53_Test_Task(); break;
    case HW_TEST_N20: N20_Test_Task(); break;
    case HW_TEST_PWM_PROBE: N20_PWMProbe_Task(); break;
    case HW_TEST_MPU: MPU_Test_Task(); break;
    case HW_TEST_IMU_CHECK: ImuCheck_Task(); break;
    case HW_TEST_BLUETOOTH: Bluetooth_Test_Task(); break;
    case HW_TEST_IR: IR_Test_Task(); break;
    case HW_TEST_I2C_SCAN: I2C_Scan_Test_Task(); break;
    case HW_TEST_TELEMETRY: Telemetry_Test_Task(); break;
    case HW_TEST_AVOID: Avoid_Test_Task(); break;
    case HW_TEST_REMOTE: {
        uint8_t command=remote_control.command;
        uint8_t moving=command=='F'||command=='B'||command=='L'||command=='R';
        /* Range along both navigation routes: O avoids obstacles, P records the survey. */
        uint8_t navigation=remote_control.mode==2;
        int before=VL53_ActiveShot();
        int emitting=VL53_EmittingShot();
        uint8_t idle=RemoteControl_IdleRangeScan();
        if(idle && before<0 && vl53_ready_count<VL53_TEST_COUNT)VL53_RecoverIdlePort();
        /* While a surface is confirmed at rest only its own sensor is measured. */
        int preferred=navigation?NavRun_ConfirmationSensor():-1;
        uint8_t nav_scan=navigation && NavRun_WantsScan() && !NavRun_Planning() &&
                         (nav_run.phase!=NAV_RUN_SCANNING || preferred>=0);
        uint8_t bus_busy=VL53_PWM_Service(
            nav_scan || idle || (remote_control.manual_pwm && remote_control.mode==0 && moving),preferred);
        int after=VL53_ActiveShot();
        /* The pose is taken when the optical shot starts, not when the scan slot opens. */
        if(navigation && emitting<0 && VL53_EmittingShot()>=0)NavRun_ShotStarted((unsigned)after);
        if(before>=0 && after<0)NavRun_ShotEnded((unsigned)before);
        if(!bus_busy)RemoteControl_Task();
        break;
    }
    case HW_TEST_ENCODER_CAL: EncoderCal_Task(); break;
    case HW_TEST_STRAIGHT: StraightTest_Task(); break;
    case HW_TEST_NAV: NavTest_Task(); break;
    default: break;
    }
}
