#include "i2c_scan_test.h"

extern I2C_HandleTypeDef hi2c1;
volatile I2C_ScanResult i2c_scan[I2C_SCAN_PASSES];
volatile uint8_t i2c_scan_pass, i2c_scan_done;
static uint8_t address;
static const uint16_t xshut[] = {GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_6, GPIO_PIN_7};

static void BeginPass(void)
{
    /* Never enable two default-address VL53 modules together. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7,
                      GPIO_PIN_RESET);
    HAL_Delay(10);
    if (i2c_scan_pass != 0U) {
        HAL_GPIO_WritePin(GPIOA, xshut[i2c_scan_pass - 1U], GPIO_PIN_SET);
        HAL_Delay(20);
    }
    address = 0x08;
    i2c_scan[i2c_scan_pass].scl_before = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    i2c_scan[i2c_scan_pass].sda_before = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9);
}

void I2C_Scan_Test_Init(void)
{
    i2c_scan_done = 0;
    i2c_scan_pass = 0;
    for (unsigned p = 0; p < I2C_SCAN_PASSES; ++p) {
        i2c_scan[p] = (I2C_ScanResult){.connector = p == 0U ? 0U : (uint8_t)(p + 3U)};
        for (unsigned a = 0; a < 128U; ++a) i2c_scan[p].status[a] = 255;
    }
    BeginPass();
}

void I2C_Scan_Test_Task(void)
{
    if (i2c_scan_done) return;
    volatile I2C_ScanResult *result = &i2c_scan[i2c_scan_pass];
    result->current_address = address;
    /* Scan usable 7-bit addresses 0x08..0x77. HAL requires address << 1. */
    HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(address << 1), 1, 10);
    result->status[address] = (uint8_t)status;
    if (status == HAL_OK) {
        result->ack[address] = 1;
        result->addresses[result->count++] = address;
    } else {
        uint32_t error = HAL_I2C_GetError(&hi2c1);
        result->last_hal_error = error;
        if (status == HAL_TIMEOUT || (error & HAL_I2C_ERROR_TIMEOUT) != 0U)
            ++result->timeouts;
        else if (status == HAL_BUSY) ++result->busy;
        else if (error != HAL_I2C_ERROR_AF) ++result->other_errors;
        /* AF/NACK is normal when there is no device at the scanned address. */
    }
    if (++address <= 0x77U) return;
    result->done = 1;
    if (i2c_scan_pass + 1U < I2C_SCAN_PASSES) {
        ++i2c_scan_pass;
        BeginPass();
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7,
                          GPIO_PIN_RESET);
        i2c_scan_done = 1; /* Keep all results stable for debugger inspection. */
    }
}
