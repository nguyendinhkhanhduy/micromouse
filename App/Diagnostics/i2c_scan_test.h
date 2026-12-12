#ifndef I2C_SCAN_TEST_H
#define I2C_SCAN_TEST_H
#include "main.h"

#define I2C_SCAN_PASSES 5U
typedef struct {
    uint8_t connector; /* 0=all VL53 off, 4..7=only that connector enabled. */
    uint8_t done, count, current_address, scl_before, sda_before;
    uint8_t addresses[112]; /* Found 7-bit addresses, only first count entries valid. */
    uint8_t ack[128];       /* ack[0x29] == 1 means a device replied. */
    uint8_t status[128];    /* HAL status per address; 255 = not scanned. */
    uint16_t timeouts, busy, other_errors;
    uint32_t last_hal_error;
} I2C_ScanResult;

extern volatile I2C_ScanResult i2c_scan[I2C_SCAN_PASSES];
extern volatile uint8_t i2c_scan_pass, i2c_scan_done;
void I2C_Scan_Test_Init(void);
void I2C_Scan_Test_Task(void);
#endif
