#ifndef SPEED_GUARD_H
#define SPEED_GUARD_H
#include <math.h>
#include <stdint.h>
typedef struct {uint32_t high_ms;} SpeedGuard;
/* Manual/20 cm policy: 0=normal, 1=speed warning, 2=invalid measurement. */
static inline uint8_t SpeedGuard_Step(SpeedGuard *s,float raw_left,float raw_right,
        float filtered_left,float filtered_right,float target,uint32_t dt_ms){
    float soft=fmaxf(10,1.25f*target);
    float raw=fmaxf(fabsf(raw_left),fabsf(raw_right));
    float filtered=fmaxf(fabsf(filtered_left),fabsf(filtered_right));
    if(!isfinite(raw_left)||!isfinite(raw_right)||!isfinite(filtered_left)||
       !isfinite(filtered_right))return 2;
    if(filtered>soft){s->high_ms+=dt_ms;}
    else s->high_ms=0;
    return (raw>soft||filtered>soft)?1:0;
}
#endif
