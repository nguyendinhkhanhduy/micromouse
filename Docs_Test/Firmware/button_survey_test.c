#include "remote_fixture.h"
#include <assert.h>
static void Button(unsigned pressed,unsigned ms){
    while(ms--)RemoteControl_ButtonTick(pressed);
}
int main(void){
    RemoteControl_Init();
    for(unsigned survey=0;survey<2;++survey){
        Button(0,30);
        Button(1,survey?1500:100);
        RemoteControl_Task();assert(!nav_enabled);
        Button(0,1500);
        RemoteControl_Task();assert(nav_enabled && nav_run.obstacle_mode==!survey);
        Button(1,25);
        RemoteControl_Task();assert(!nav_enabled);
        Feed('S');RemoteControl_Task();
    }
    return 0;
}
