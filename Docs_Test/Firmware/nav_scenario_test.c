#include "nav_test.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
static void Check(const NavCell *p,uint16_t n,NavCell s,NavCell g)
{
    assert(n>0 && p[0].x==s.x && p[0].y==s.y);
    assert(p[n-1].x==g.x && p[n-1].y==g.y);
    for(uint16_t i=0;i<n;++i){
        assert(!Nav_IsBlocked(p[i].x,p[i].y));
        if(i) assert(Nav_CanStep(p[i-1].x,p[i-1].y,p[i].x,p[i].y));
    }
}
int main(void)
{
    NavTest_Init();
    assert(nav_test.ready && !nav_test.done);
    NavTest_Task();assert(nav_test.arena_result==NAV_OK);
    NavTest_Task();assert(nav_test.baseline_result==NAV_OK);
    Check(nav_test_path,nav_test.baseline_length,nav_test.start,nav_test.goal);
    NavTest_Task();assert(nav_test.replan_result==NAV_OK);
    Check(nav_test_replanned,nav_test.replan_length,nav_test.start,nav_test.goal);
    assert(Nav_IsBlocked(nav_test.obstacle.x,nav_test.obstacle.y));
    NavTest_Task();assert(nav_test.done && nav_test.passed);
    assert(nav_test.wall_length==0);
    NavTest_Task();assert(nav_test.stage==4);
    printf("PASS: full arena %u points; replan %u points; obstacle (%u,%u); wall NO_PATH.\n",nav_test.baseline_length,nav_test.replan_length,nav_test.obstacle.x,nav_test.obstacle.y);
    return 0;
}