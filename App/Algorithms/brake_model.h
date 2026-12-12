#ifndef BRAKE_MODEL_H
#define BRAKE_MODEL_H
#include <math.h>
/* Encoder data: about 40 mm extra at 900 mm/s -> 45 ms equivalent coast. */
typedef struct {float seconds;} BrakeModel;
static inline float BrakeModel_Lead(const BrakeModel *m,float speed){
    return fminf(80,fmaxf(0,speed)*m->seconds);
}
static inline void BrakeModel_Learn(BrakeModel *m,float speed,float coast){
    if(!isfinite(speed)||!isfinite(coast)||speed<20||coast<0)return;
    float observed=fminf(.12f,fmaxf(.005f,coast/speed));
    m->seconds=.5f*(m->seconds+observed);
}
#endif
