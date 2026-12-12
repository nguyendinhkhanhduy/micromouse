#pragma once
#include "remote_control.h"
#include "motor_ident.h"
#include "nav_run.h"

static inline uint8_t TraceAtRest(void){
    return !remote_control.pid_active&&!remote_control.brake_active&&motor_ident.state!=1&&
        ((remote_control.mode==0&&remote_control.command=='S')||
         (remote_control.mode==2&&(nav_run.phase==NAV_RUN_DONE||nav_run.phase==NAV_RUN_FAULT)));
}

