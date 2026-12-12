#ifndef BLUETOOTH_TEST_H
#define BLUETOOTH_TEST_H
#include "main.h"
typedef struct {
    HAL_StatusTypeDef rx_status, tx_status;
    uint32_t rx_count, tx_count, errors, uart_error;
    uint8_t last_rx, ready;
} Bluetooth_TestState;
extern volatile Bluetooth_TestState bluetooth_test;
void Bluetooth_Test_Init(void);
void Bluetooth_Test_Task(void);
#endif
