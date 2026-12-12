#include "nav_test.h"
volatile NavTestState nav_test;
NavCell nav_test_path[NAV_TEST_PATH_CAPACITY];
NavCell nav_test_replanned[NAV_TEST_PATH_CAPACITY];
void NavTest_Init(void)
{
    Nav_Init();
    nav_test=(NavTestState){.ready=1,.start={12,5},.goal={65,5},
        .arena_result=NAV_INVALID,.baseline_result=NAV_INVALID,
        .replan_result=NAV_INVALID,.wall_result=NAV_INVALID};
}
void NavTest_Task(void)
{
    if(!nav_test.ready || nav_test.done) return;
    uint16_t n=0;
    NavCell s=nav_test.start, g=nav_test.goal;
    switch(nav_test.stage) {
    case 0:
        /* Full arena route between free staging points. */
        nav_test.arena_result=Nav_Plan(s,g,
                                     nav_test_path,NAV_TEST_PATH_CAPACITY,&n);
        break;
    case 1:
        nav_test.baseline_result=Nav_Plan(s,g,nav_test_path,NAV_TEST_PATH_CAPACITY,&n);
        nav_test.baseline_length=n;
        break;
    case 2:
        if(nav_test.baseline_result!=NAV_OK || nav_test.baseline_length<=18) {
            nav_test.done=1; return;
        }
        nav_test.obstacle=nav_test_path[18];
        Nav_SetDynamic(nav_test.obstacle.x,nav_test.obstacle.y,1);
        nav_test.replan_result=Nav_Plan(s,g,nav_test_replanned,NAV_TEST_PATH_CAPACITY,&n);
        nav_test.replan_length=n;
        break;
    case 3: {
        /* Block an entire row. On failure length must be zero, so callers cannot continue to follow a stale route. */
        NavCell unused;
        Nav_ClearDynamic();
        for(uint8_t x=0;x<NAV_COLS;++x) Nav_SetDynamic(x,24,1);
        nav_test.wall_result=Nav_Plan(s,g,&unused,1,&n);
        nav_test.wall_length=n;
        nav_test.passed=(nav_test.arena_result==NAV_OK &&
            nav_test.baseline_result==NAV_OK && nav_test.replan_result==NAV_OK &&
            nav_test.replan_length!=0 &&
            nav_test.wall_result==NAV_NO_PATH && n==0);
        Nav_ClearDynamic();
        nav_test.done=1;
        break;
    }
    default: nav_test.done=1; break;
    }
    ++nav_test.stage;
}