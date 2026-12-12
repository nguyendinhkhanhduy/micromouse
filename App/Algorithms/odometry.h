#ifndef ODOMETRY_H
#define ODOMETRY_H
#include <stdint.h>
typedef struct {
    float x_mm, y_mm, heading_rad;
    float left_mm, right_mm;
    uint16_t previous_left, previous_right;
    uint8_t ready;
} Odometry;
/* Local frame: +X initial forward, +Y initial left, heading CCW positive. */
uint8_t Odometry_Reset(Odometry *o, uint16_t left, uint16_t right);
void Odometry_Update(Odometry *o, uint16_t left, uint16_t right);
#endif