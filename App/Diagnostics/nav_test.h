#ifndef NAV_TEST_H
#define NAV_TEST_H
#include "grid_nav.h"
#define NAV_TEST_PATH_CAPACITY 256U
/* Algorithm-only test: does not read sensors or command motors. */
typedef struct {
    uint8_t ready, stage, done, passed;
    NavResult arena_result, baseline_result, replan_result, wall_result;
    uint16_t baseline_length, replan_length, wall_length;
    NavCell start, goal, obstacle;
} NavTestState;
extern volatile NavTestState nav_test;
extern NavCell nav_test_path[NAV_TEST_PATH_CAPACITY];
extern NavCell nav_test_replanned[NAV_TEST_PATH_CAPACITY];
void NavTest_Init(void);
void NavTest_Task(void);
#endif