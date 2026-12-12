#ifndef RANGE_OBSTACLE_H
#define RANGE_OBSTACLE_H
#include "grid_nav.h"
typedef struct {float x_mm,y_mm,radius_mm;} RangeObstacle;
/* Project a paired range from the estimated optical face pose. */
uint8_t RangeObstacle_Project(uint8_t sensor,NavXY axle,float yaw,
                            uint16_t first,uint16_t second,RangeObstacle *out);
/* Could this range come from a printed-map surface anywhere in the beam? */
uint8_t RangeObstacle_Known(uint8_t sensor,NavXY axle,float yaw,uint16_t mm,float margin);
/* Accept a fixed return explained by the original or map-aligned pose. */
uint8_t RangeObstacle_KnownAligned(uint8_t sensor,NavXY axle,float yaw,uint16_t mm,
                                   float margin,NavXY offset);
/* Match returns at the measured depth across the beam to previously stamped cells. */
uint8_t RangeObstacle_KnownDynamic(uint8_t sensor,NavXY axle,float yaw,uint16_t mm);
/* Learn how far the estimated pose is off from one echo of a fixed block. */
uint8_t RangeObstacle_Align(uint8_t sensor,NavXY axle,float yaw,uint16_t mm,NavXY *offset);
/* Survey check. The fixed block this beam sees squarely within max_mm. */
uint8_t RangeObstacle_BlockFace(uint8_t sensor,NavXY axle,float yaw,float max_mm,
                               uint8_t *block,uint8_t *axis,float *expected_mm,float *shift_per_mm);
/* Nearest fixed block anywhere in the beam, 65535 when none. */
uint16_t RangeObstacle_FixedAhead(uint8_t sensor,NavXY axle,float yaw);
uint8_t RangeObstacle_Stamp(const RangeObstacle *hit);
#endif
