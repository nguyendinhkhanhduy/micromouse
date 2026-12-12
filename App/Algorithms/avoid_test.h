#ifndef AVOID_TEST_H
#define AVOID_TEST_H
#include "main.h"

#define AVOID_TRIGGER_MM 60U
#define AVOID_CLEAR_MM 85U
#define AVOID_DUTY_PERCENT 25
#define AVOID_FORWARD_MS 40U
#define AVOID_REVERSE_MS 180U
#define AVOID_TURN_MS 140U
/* A=LEFT, B=RIGHT. Inverted after physical Bluetooth forward/reverse test. */
#define AVOID_LEFT_POLARITY (-1)
#define AVOID_RIGHT_POLARITY (-1)

typedef enum {
    AVOID_STARTUP, AVOID_SCAN, AVOID_FORWARD, AVOID_REVERSE,
    AVOID_SETTLE, AVOID_SCAN_TURN, AVOID_TURN, AVOID_BLOCKED, AVOID_FAULT
} AvoidState;
typedef struct {
    AvoidState state;
    uint16_t right_mm, left_mm;
    int8_t turn; /* +1=right (J5), -1=left (J6). */
    uint8_t error, attempts;
    uint32_t maneuvers;
} Avoid_TestState;
extern volatile Avoid_TestState avoid_test;
void Avoid_Test_Init(void);
void Avoid_Test_Task(void);
/* Begin using already initialized motors/sensors. Caller enables under IRQ lock. */
void Avoid_Test_Prepare(void);
void Avoid_Test_Enable(uint8_t enabled);
#endif
