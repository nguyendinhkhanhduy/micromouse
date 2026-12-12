#include "ir_test.h"
volatile IR_TestState ir_test;
static uint32_t last_read;

static void Sample(void)
{
    uint8_t left = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13);
    uint8_t right = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14);
    if (ir_test.samples != 0U) {
        if (left != ir_test.left_raw) ++ir_test.left_changes;
        if (right != ir_test.right_raw) ++ir_test.right_changes;
    }
    ir_test.left_raw = left; ir_test.right_raw = right;
    ir_test.left_detected = (left == IR_TEST_ACTIVE_LEVEL);
    ir_test.right_detected = (right == IR_TEST_ACTIVE_LEVEL);
    ++ir_test.samples;
}

void IR_Test_Init(void)
{
    ir_test = (IR_TestState){0};
    last_read = HAL_GetTick();
    Sample();
}

void IR_Test_Task(void)
{
    uint32_t now = HAL_GetTick();
    if (now - last_read < 10U) return;
    last_read = now;
    Sample();
}
