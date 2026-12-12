#ifndef ENCODER_CAL_H
#define ENCODER_CAL_H
#include "main.h"
typedef struct {
    uint8_t ready, error;
    HAL_StatusTypeDef left_status, right_status;
    uint16_t left_raw, right_raw;
    int32_t left_counts, right_counts;
    uint32_t samples;
    /* Debugger controls: command=1 zero; command=2 capture. */
    uint8_t command, revolutions, captured;
    float left_counts_per_rev, right_counts_per_rev;
    int8_t left_sign, right_sign;
} EncoderCalibration;
extern volatile EncoderCalibration encoder_cal;
void EncoderCal_Init(void);
void EncoderCal_Task(void);
#endif