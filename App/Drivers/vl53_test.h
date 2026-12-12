#ifndef VL53_TEST_H
#define VL53_TEST_H
#include "main.h"

#define VL53_TEST_COUNT 4U
/* ST's high-speed profile: shorter shots refresh each sensor sooner at the cost of a little more range noise. */
#define VL53_TIMING_BUDGET_US 20000U
#define VL53_FIRST_POLL_MS 18U
/* Additive measurement calibration not a mounting transform. */
#define VL53_J5_OFFSET_MM 0
/* Bit mask: J4=0x01, J5=0x02, J6=0x04, J7=0x08, all four=0x0F. */
#ifndef VL53_TEST_PORT_MASK
#define VL53_TEST_PORT_MASK 0x0FU /* J4 + J5 + J6 + J7 */
#endif
#if VL53_TEST_PORT_MASK == 0 || (VL53_TEST_PORT_MASK & ~0x0FU) != 0
#error Invalid VL53_TEST_PORT_MASK
#endif
/* init_step: 1=probe, 2=model ID, 3=DataInit, 4=StaticInit, 5=SPAD, 6=calibration, 7=address change/verify, 8=mode, 9=ready. */
typedef struct {
    uint8_t connector, address7, model_id, init_step, ready, valid, range_status;
    HAL_StatusTypeDef i2c_status;
    int32_t init_status, api_status;
    uint16_t mm, raw_mm; /* Last good measurement; use only when valid=1. */
    uint16_t filtered_mm; /* Low-pass distance for display and telemetry only; control uses mm. */
    uint32_t samples, errors, last_sample_ms;
} VL53_TestState;

/* Index 0=J4/PA4, 1=J5/PA5, 2=J6/PA6, 3=J7/PA7. */
extern volatile VL53_TestState vl53_test[VL53_TEST_COUNT];
extern volatile uint8_t vl53_ready_count;
static inline uint16_t VL53_Test_CorrectedMm(uint8_t index,uint16_t raw){
    uint32_t mm=(uint32_t)raw+(index==1?VL53_J5_OFFSET_MM:0);
    return (uint16_t)(mm>65535U?65535U:mm);
}
void VL53_Test_Init(void);
void VL53_Test_InitSelected(uint8_t port_mask);
void VL53_Test_ReadOne(uint8_t index);
void VL53_Test_Task(void);
int VL53_ActiveShot(void);
int VL53_EmittingShot(void); /* active sensor once optical ranging starts */
uint8_t VL53_PWM_Service(uint8_t requested,int preferred_sensor); /* -1 uses the normal rotation */
void VL53_RecoverIdlePort(void);
#endif
