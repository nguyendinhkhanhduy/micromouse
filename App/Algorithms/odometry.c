#include "odometry.h"
#include "robot_geometry.h"
#include <math.h>
#include <stddef.h>
static int32_t Delta(uint16_t now, uint16_t old)
{
    uint16_t d=(uint16_t)(now-old);
    return d<32768U ? (int32_t)d : (int32_t)d-65536;
}
uint8_t Odometry_Reset(Odometry *o, uint16_t left, uint16_t right)
{
    if(o==NULL) return 0;
    *o=(Odometry){.previous_left=left,.previous_right=right};
    if(!ROBOT_ENCODERS_CALIBRATED || ROBOT_TRACK_WIDTH_MM<=0 ||
       ROBOT_WHEEL_DIAMETER_MM<=0) return 0;
    o->ready=1;
    return 1;
}
void Odometry_Update(Odometry *o, uint16_t left, uint16_t right)
{
    if(o==NULL || !o->ready) return;
    float dl=Delta(left,o->previous_left)*ROBOT_LEFT_ENCODER_SIGN*
        ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV;
    float dr=Delta(right,o->previous_right)*ROBOT_RIGHT_ENCODER_SIGN*
        ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV;
    o->previous_left=left; o->previous_right=right;
    float da=(dr-dl)/ROBOT_TRACK_WIDTH_MM, half=da*0.5f;
    float ds=(dl+dr)*0.5f;
    /* Exact constant-curvature arc, with stable straight-line limit. */
    float sinc=fabsf(half)<0.0001f ? 1.0f-half*half/6.0f : sinf(half)/half;
    o->x_mm+=ds*sinc*cosf(o->heading_rad+half);
    o->y_mm+=ds*sinc*sinf(o->heading_rad+half);
    o->heading_rad=remainderf(o->heading_rad+da,2.0f*ROBOT_PI);
    o->left_mm+=dl; o->right_mm+=dr;
}