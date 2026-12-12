#include "encoder_cal.h"
#include <limits.h>
extern TIM_HandleTypeDef htim3, htim4;
volatile EncoderCalibration encoder_cal;
static uint16_t previous_left, previous_right;
static uint32_t last_tick;
static int32_t Delta(uint16_t now, uint16_t before)
{
    uint16_t delta=(uint16_t)(now-before);
    return delta<32768U ? (int32_t)delta : (int32_t)delta-65536;
}
static uint8_t Add(volatile int32_t *total, int32_t delta)
{
    if((delta>0 && *total>INT32_MAX-delta) ||
       (delta<0 && *total<INT32_MIN-delta)) return 0;
    *total+=delta;
    return 1;
}
static void Zero(void)
{
    previous_left=encoder_cal.left_raw=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    previous_right=encoder_cal.right_raw=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    encoder_cal.left_counts=encoder_cal.right_counts=0;
    encoder_cal.left_counts_per_rev=encoder_cal.right_counts_per_rev=0;
    encoder_cal.left_sign=encoder_cal.right_sign=0;
    encoder_cal.samples=0;
    encoder_cal.captured=0;
    encoder_cal.error=0;
}
void EncoderCal_Init(void)
{
    /* Never enable PWM or STBY in this mode. Encoder power must stay on. */
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_RESET);
    encoder_cal=(EncoderCalibration){.revolutions=1};
    encoder_cal.left_status=HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);
    encoder_cal.right_status=HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_ALL);
    if(encoder_cal.left_status!=HAL_OK || encoder_cal.right_status!=HAL_OK) {
        encoder_cal.error=1;
        return;
    }
    Zero();
    last_tick=HAL_GetTick();
    encoder_cal.ready=1;
}
void EncoderCal_Task(void)
{
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_RESET);
    if(!encoder_cal.ready) return;
    uint32_t now=HAL_GetTick();
    if(now-last_tick<1U) return;
    last_tick=now;
    uint8_t cmd=encoder_cal.command;
    encoder_cal.command=0;
    if(cmd==1) { Zero(); return; }
    if(encoder_cal.error==2) return; /* Overflow: reset measurement first. */
    uint16_t l=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t r=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    if(!Add(&encoder_cal.left_counts,Delta(l,previous_left)) ||
       !Add(&encoder_cal.right_counts,Delta(r,previous_right))) {
        encoder_cal.error=2; encoder_cal.captured=0; return;
    }
    previous_left=encoder_cal.left_raw=l;
    previous_right=encoder_cal.right_raw=r;
    ++encoder_cal.samples;
    if(cmd==2) {
        if(encoder_cal.revolutions==0) { encoder_cal.error=3; encoder_cal.captured=0; return; }
        int32_t lc=encoder_cal.left_counts, rc=encoder_cal.right_counts;
        encoder_cal.left_sign=(lc>0)-(lc<0);
        encoder_cal.right_sign=(rc>0)-(rc<0);
        float lf=(float)lc, rf=(float)rc;
        encoder_cal.left_counts_per_rev=(lf<0?-lf:lf)/encoder_cal.revolutions;
        encoder_cal.right_counts_per_rev=(rf<0?-rf:rf)/encoder_cal.revolutions;
        encoder_cal.error=0;
        encoder_cal.captured=1;
    }
}