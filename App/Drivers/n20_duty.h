#ifndef N20_DUTY_H
#define N20_DUTY_H
#include <stdint.h>
#include <math.h>
#define N20_PWM_Q_BITS 12U
#define N20_PWM_Q_ONE (1U<<N20_PWM_Q_BITS)
/* Fractional timer ticks, Q20.12. TIM1 period <=65536 fits uint32_t. */
static inline uint32_t N20_CompareQ(uint32_t period,float percent){
    if(!isfinite(percent))return 0;
    float magnitude=fabsf(percent);if(magnitude>100)magnitude=100;
    return (uint32_t)(period*magnitude*(N20_PWM_Q_ONE/100.0f)+0.5f);
}
static inline uint32_t N20_DitherNext(uint32_t target_q,uint32_t *phase){
    uint32_t sum=*phase+(target_q&(N20_PWM_Q_ONE-1U));
    *phase=sum&(N20_PWM_Q_ONE-1U);
    return (target_q>>N20_PWM_Q_BITS)+(sum>>N20_PWM_Q_BITS);
}
/* Pulse-area accumulation with a minimum physical pulse width. */
static inline uint32_t N20_DitherPulseNext(uint32_t target_q,uint32_t *phase,uint32_t minimum,uint32_t period){
    uint32_t sum=*phase+target_q;
    uint32_t compare=sum>>N20_PWM_Q_BITS;
    if(compare<minimum){*phase=sum;return 0;}
    if(compare>period)compare=period;
    *phase=sum-(compare<<N20_PWM_Q_BITS);
    return compare;
}
/* TIM1 period <=65536; duty is signed tenths of one percent. */
static inline uint32_t N20_DutyCompare(uint32_t period,int duty10) {
    unsigned magnitude=(unsigned)(duty10<0?-duty10:duty10);
    if(magnitude>1000U)magnitude=1000U;
    return (period*magnitude+500U)/1000U;
}
#endif
