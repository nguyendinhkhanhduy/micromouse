#ifndef IR_TEST_H
#define IR_TEST_H
#include "main.h"
/* Change to GPIO_PIN_SET if your module asserts HIGH when detecting. */
#define IR_TEST_ACTIVE_LEVEL GPIO_PIN_RESET
typedef struct {
    uint8_t left_raw, right_raw, left_detected, right_detected;
    uint32_t samples, left_changes, right_changes;
} IR_TestState;
extern volatile IR_TestState ir_test;
void IR_Test_Init(void);
void IR_Test_Task(void);
#endif
