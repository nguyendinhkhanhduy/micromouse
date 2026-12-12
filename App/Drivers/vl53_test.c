#include "vl53_test.h"
#include "vl53l0x_api.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;
volatile VL53_TestState vl53_test[VL53_TEST_COUNT];
volatile uint8_t vl53_ready_count;
static VL53L0X_Dev_t devices[VL53_TEST_COUNT];
static const uint16_t xshut[] = {GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_6, GPIO_PIN_7};
static uint8_t next_sensor;
static uint32_t last_cycle;
static uint8_t recovery_attempts[VL53_TEST_COUNT];
static uint32_t recovery_due;

static VL53L0X_Error InitOne(unsigned index)
{
    VL53L0X_DEV dev = &devices[index];
    volatile VL53_TestState *s = &vl53_test[index];
    uint8_t id = 0, aperture = 0, vhv = 0, phase = 0;
    uint32_t spads = 0;
    VL53L0X_Error status;

    dev->I2cDevAddr = 0x29U << 1;
    dev->comms_type = 1;
    dev->comms_speed_khz = 100;
    HAL_GPIO_WritePin(GPIOA, xshut[index], GPIO_PIN_SET);
    HAL_Delay(20);

    s->init_step = 1;
    s->i2c_status = HAL_I2C_IsDeviceReady(&hi2c1, dev->I2cDevAddr, 3, 100);
    if (s->i2c_status != HAL_OK) return VL53L0X_ERROR_CONTROL_INTERFACE;
    s->init_step = 2;
    s->i2c_status = HAL_I2C_Mem_Read(&hi2c1, dev->I2cDevAddr, 0xC0,
                                     I2C_MEMADD_SIZE_8BIT, &id, 1, 100);
    s->model_id = id;
    if (s->i2c_status != HAL_OK) return VL53L0X_ERROR_CONTROL_INTERFACE;
    if (id != 0xEEU) return VL53L0X_ERROR_NOT_SUPPORTED;

    s->init_step = 3;
    status = VL53L0X_DataInit(dev);
    if (status != VL53L0X_ERROR_NONE) return status;
    s->init_step = 4;
    status = VL53L0X_StaticInit(dev);
    if (status != VL53L0X_ERROR_NONE) return status;
    s->init_step = 5;
    status = VL53L0X_PerformRefSpadManagement(dev, &spads, &aperture);
    if (status != VL53L0X_ERROR_NONE) return status;
    s->init_step = 6;
    status = VL53L0X_PerformRefCalibration(dev, &vhv, &phase);
    if (status != VL53L0X_ERROR_NONE) return status;

    s->init_step = 7;
    /* This ST API takes a shifted address (0x60, 0x62, 0x64, 0x66). */
    status = VL53L0X_SetDeviceAddress(dev, (uint8_t)(s->address7 << 1));
    if (status != VL53L0X_ERROR_NONE) return status;
    dev->I2cDevAddr = (uint8_t)(s->address7 << 1);
    s->i2c_status = HAL_I2C_Mem_Read(&hi2c1, dev->I2cDevAddr, 0xC0,
                                     I2C_MEMADD_SIZE_8BIT, &id, 1, 100);
    if (s->i2c_status != HAL_OK) return VL53L0X_ERROR_CONTROL_INTERFACE;
    if (id != s->model_id) return VL53L0X_ERROR_CONTROL_INTERFACE;
    s->init_step = 8;
    status = VL53L0X_SetDeviceMode(dev, VL53L0X_DEVICEMODE_SINGLE_RANGING);
    if (status != VL53L0X_ERROR_NONE) return status;
    /* The async reader polls the ready flag independently of this optical timing. */
    status = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(dev, VL53_TIMING_BUDGET_US);
    if (status != VL53L0X_ERROR_NONE) return status;
    s->init_step = 9;
    s->ready = 1;
    return VL53L0X_ERROR_NONE;
}

void VL53_Test_Init(void)
{
    VL53_Test_InitSelected(VL53_TEST_PORT_MASK);
}

static void InitPort(unsigned i)
{
    VL53L0X_Error status=InitOne(i);
    vl53_test[i].init_status=vl53_test[i].api_status=status;
    if(status==VL53L0X_ERROR_NONE){++vl53_ready_count;return;}
    HAL_GPIO_WritePin(GPIOA,xshut[i],GPIO_PIN_RESET);
    vl53_test[i].range_status=(uint8_t)(224U+vl53_test[i].init_step);
    ++vl53_test[i].errors;
    HAL_Delay(10);
}

void VL53_Test_InitSelected(uint8_t port_mask)
{
    /* Reset ALL addresses to 0x29 by XSHUT before assigning them sequentially. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7,
                      GPIO_PIN_RESET);
    HAL_Delay(10);
    memset(devices, 0, sizeof(devices));
    memset(recovery_attempts,0,sizeof(recovery_attempts));
    vl53_ready_count = 0;
    for (unsigned i = 0; i < VL53_TEST_COUNT; ++i) {
        vl53_test[i] = (VL53_TestState){
            .connector = (uint8_t)(4U + i), .address7 = (uint8_t)(0x30U + i),
            .range_status = 255, .i2c_status = HAL_ERROR,
            .init_status = VL53L0X_ERROR_CONTROL_INTERFACE,
            .api_status = VL53L0X_ERROR_CONTROL_INTERFACE
        };
        /* Unselected ports stay in XSHUT with ready=0 and init_step=0. */
        if ((port_mask & (1U << i)) == 0U) continue;
        InitPort(i);
    }
    next_sensor = 0;
    last_cycle = HAL_GetTick();
    recovery_due=last_cycle+1500U;
}

/* Main loop only, with the bridge disabled. */
void VL53_RecoverIdlePort(void)
{
    if((GPIOB->ODR&GPIO_PIN_0) || VL53_ActiveShot()>=0 ||
       (int32_t)(HAL_GetTick()-recovery_due)<0)return;
    for(unsigned i=0;i<VL53_TEST_COUNT;++i){
        volatile VL53_TestState *s=&vl53_test[i];
        if(s->ready || !s->init_step || recovery_attempts[i]>=2U)continue;
        /* XSHUT must have stayed low long enough to restore address 0x29. */
        if(s->samples && HAL_GetTick()-s->last_sample_ms<100U)continue;
        ++recovery_attempts[i];
        /* A device already answering at the default address could otherwise be re-addressed together with the isolated module. */
        if(HAL_I2C_IsDeviceReady(&hi2c1,0x29U<<1,1,10)==HAL_ERROR &&
           HAL_I2C_GetError(&hi2c1)==HAL_I2C_ERROR_NONE &&
           !__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)){
            memset(&devices[i],0,sizeof(devices[i]));
            s->valid=0;s->range_status=255;
            InitPort(i);
        }
        recovery_due=HAL_GetTick()+1500U;
        return;
    }
}

void VL53_Test_Task(void)
{
    uint32_t now = HAL_GetTick();
    if (next_sensor == 0 && now - last_cycle < 100U) return;
    if (next_sensor == 0) last_cycle = now;
    unsigned i = next_sensor;
    next_sensor = (uint8_t)((next_sensor + 1U) % VL53_TEST_COUNT);
    VL53_Test_ReadOne((uint8_t)i);
}

/* Display filter. Navigation and obstacle logic read mm, the instantaneous corrected range. */
static void StoreRange(uint8_t index,uint16_t raw,uint32_t sample_ms,uint8_t was_valid)
{
    enum { FILTER_TAU_MS=100, FILTER_RESET_MS=400, FILTER_STEP_MM=35 };
    volatile VL53_TestState *s=&vl53_test[index];
    uint16_t mm=VL53_Test_CorrectedMm(index,raw),previous=s->filtered_mm;
    uint32_t dt=sample_ms-s->last_sample_ms;
    int change=(int)mm-previous;
    s->raw_mm=raw;
    s->mm=mm;
    /* Smooth small fluctuations with the real sample spacing. */
    if(!was_valid||dt>=FILTER_RESET_MS||change>FILTER_STEP_MM||change<-FILTER_STEP_MM)
        s->filtered_mm=mm;
    else{
        uint32_t weight=FILTER_TAU_MS+dt;
        s->filtered_mm=(uint16_t)((FILTER_TAU_MS*previous+dt*mm+weight/2)/weight);
    }
    s->valid=1;
}

void VL53_Test_ReadOne(uint8_t index)
{
    if (index >= VL53_TEST_COUNT) return;
    unsigned i = index;
    volatile VL53_TestState *s = &vl53_test[i];
    if (!s->ready) return;
    VL53L0X_RangingMeasurementData_t result = {0};
    /* Single shots finish before the next sensor emits light. */
    uint8_t was_valid=s->valid;
    s->valid = 0;
    /* Retain the last good distance while ranging, and after failed reads. */
    VL53L0X_Error status = VL53L0X_PerformSingleRangingMeasurement(&devices[i], &result);
    s->api_status = status;
    s->range_status = status == VL53L0X_ERROR_NONE ? result.RangeStatus : 255;
    uint32_t now=HAL_GetTick();
    ++s->samples;
    if (status == VL53L0X_ERROR_NONE && result.RangeStatus == 0) {
        StoreRange(index,result.RangeMilliMeter,now,was_valid);
    } else ++s->errors;
    s->last_sample_ms = now;
}

#include "vl53_pwm.inc"
