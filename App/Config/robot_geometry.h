#ifndef ROBOT_GEOMETRY_H
#define ROBOT_GEOMETRY_H

/* Physical dimensions measured. All lengths in millimeters. */
#define ROBOT_BODY_LENGTH_MM       100.0f
#define ROBOT_BODY_WIDTH_MM          90.0f
/* Physical wheel is 34 mm. */
#define ROBOT_WHEEL_DIAMETER_MM      32.7f
#define ROBOT_TRACK_WIDTH_MM         85.0f
#define ROBOT_PI                     3.14159265358979323846f
#define ROBOT_WHEEL_CIRCUMFERENCE_MM (ROBOT_PI * ROBOT_WHEEL_DIAMETER_MM)

/* Actual TIM3/TIM4 counts per revolution of the OUTPUT WHEEL. */
#define ROBOT_LEFT_COUNTS_PER_WHEEL_REV   810.3f
#define ROBOT_RIGHT_COUNTS_PER_WHEEL_REV  815.1f
/* Effective rolling values: the hand-turned 816.4/809.0 below made encoder yaw drift 16-27 deg per A* run against the gyro in three logs. */
/* Five forward wheel revolutions: left=-4082, right=4045 counts. */
#define ROBOT_LEFT_ENCODER_SIGN          (-1)
#define ROBOT_RIGHT_ENCODER_SIGN         (+1)
/* C expression (floating point); do not use in preprocessor #if. */
#define ROBOT_ENCODERS_CALIBRATED \
    (ROBOT_LEFT_COUNTS_PER_WHEEL_REV > 0.0f && \
     ROBOT_RIGHT_COUNTS_PER_WHEEL_REV > 0.0f && \
     (ROBOT_LEFT_ENCODER_SIGN == 1 || ROBOT_LEFT_ENCODER_SIGN == -1) && \
     (ROBOT_RIGHT_ENCODER_SIGN == 1 || ROBOT_RIGHT_ENCODER_SIGN == -1))

/* Future odometry: dl = left_counts * left_sign * circumference / left_counts_per_rev dr = right_counts * right_sign * circumference / right_counts_per_rev ds = (dl + dr) / 2; d_heading_rad = (dr - dl) / track_width Refuse odometry initialization until ROBOT_ENCODERS_CALIBRATED is true. */
#endif