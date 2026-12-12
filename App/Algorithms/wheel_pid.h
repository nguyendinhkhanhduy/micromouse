#ifndef WHEEL_PID_H
#define WHEEL_PID_H
#include <math.h>
#define WHEEL_PID_RISE_PERCENT_PER_S 20.0f

/* Units: speed mm/s, output PWM percent, dt seconds. */
typedef struct { float integral, previous_speed, derivative, output; } WheelPID;
static inline float WheelPID_Clamp(float x,float low,float high) {
    return x<low?low:x>high?high:x;
}
/* A curve can lower one wheel reference much faster than ordinary Ki can release the drive learned on the straight. */
static inline void WheelPID_UnwindOverspeed(WheelPID *p,float target,float speed,float dt,float kp){
    float excess=speed-target;
    if(excess>fmaxf(5,.25f*target)){
        float tracked=fmaxf(0,p->integral-kp*excess);
        p->integral+=(tracked-p->integral)*fminf(1,dt/.2f);
    }
}
/* Track a temporary actuator ceiling without throwing away the controller. */
static inline float WheelPID_LimitOutput(WheelPID *p,float limit){
    p->output=fminf(p->output,fmaxf(0,limit));
    p->integral=fminf(p->integral,p->output);
    return p->output;
}
/* Continuous per-wheel ceiling follows the current speed request. */
static inline float WheelPID_LimitSpeed(WheelPID *p,float target,float measured,float previous_output){
    float ceiling=fmaxf(10,1.25f*target);
    if(measured>ceiling)
        return WheelPID_LimitOutput(p,fabsf(previous_output)*ceiling/measured);
    return p->output;
}
static inline float WheelPID_StepRamp(WheelPID *p,float target,float speed,float dt,
                                  float kp,float ki,float kd,float limit,float rise_rate) {
    float error=target-speed;
    p->derivative+=0.25f*((speed-p->previous_speed)/dt-p->derivative);
    p->previous_speed=speed;
    /* Wheel magnitude is unidirectional. */
    float candidate=WheelPID_Clamp(p->integral+ki*error*dt,0,limit);
    /* Start from zero and let feedback find the required duty. */
    float raw=kp*error+candidate-kd*p->derivative;
    float rise_limit=fminf(limit,p->output+rise_rate*dt);
    /* Integrate against the absolute actuator ceiling, not the rise step. */
    if(raw<=limit||error<0)p->integral=candidate;
    p->output=WheelPID_Clamp(kp*error+p->integral-kd*p->derivative,0,rise_limit);
    return p->output;
}
static inline float WheelPID_Step(WheelPID *p,float target,float speed,float dt,
                                  float kp,float ki,float kd,float limit) {
    return WheelPID_StepRamp(p,target,speed,dt,kp,ki,kd,limit,WHEEL_PID_RISE_PERCENT_PER_S);
}
/* A* wheels: feed-forward carries most of the duty and PI corrects the rest. ff is non-negative duty percent. */
static inline float WheelPID_StepFeedForward(WheelPID *p,float target,float speed,float dt,
                                  float kp,float ki,float kd,float limit,float rise_rate,float ff) {
    float error=target-speed;
    p->derivative+=0.25f*((speed-p->previous_speed)/dt-p->derivative);
    p->previous_speed=speed;
    float candidate=WheelPID_Clamp(p->integral+ki*error*dt,-ff,limit);
    float raw=ff+kp*error+candidate-kd*p->derivative;
    float rise_limit=fminf(limit,p->output+rise_rate*dt);
    /* Do not integrate while the rise limiter, not the controller, decides. */
    if((raw<=rise_limit||error<0)&&(raw>=0||error>0))p->integral=candidate;
    p->output=WheelPID_Clamp(ff+kp*error+p->integral-kd*p->derivative,0,rise_limit);
    return p->output;
}
#endif
