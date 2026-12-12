/* Builds the actual avoid_test.c against a minimal simulated HAL. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "avoid_test.h"
#include "n20_test.h"
#include "vl53_test.h"

volatile N20_TestState n20_test;
volatile VL53_TestState vl53_test[4];
volatile uint8_t vl53_ready_count;
static uint32_t tick;
static int left, right, motor_fail, sensor_fail, valid;
static uint16_t r_mm, l_mm;
uint32_t HAL_GetTick(void) { return tick; }
void N20_Test_Init(void) { n20_test.ready = !motor_fail; n20_test.status = motor_fail ? HAL_ERROR : HAL_OK; }
void N20_Test_Stop(void) { left = right = 0; }
void N20_SetDrive(int8_t l, int8_t r) { left = l; right = r; }
void VL53_Test_InitSelected(uint8_t mask) {
    assert(mask == 6);
    memset((void *)vl53_test, 0, sizeof(vl53_test));
    vl53_test[1].ready = vl53_test[2].ready = !sensor_fail;
}
void VL53_Test_ReadOne(uint8_t i) {
    assert(left == 0 && right == 0); /* No driving during blocking I2C. */
    assert(i == 1 || i == 2);
    tick += 50;
    vl53_test[i].valid = valid;
    vl53_test[i].api_status = valid ? 0 : -1;
    vl53_test[i].mm = i == 1 ? r_mm : l_mm;
}
static void Init(uint16_t r, uint16_t l) {
    tick = 0; motor_fail = sensor_fail = 0; valid = 1; r_mm = r; l_mm = l;
    Avoid_Test_Init(); assert(avoid_test.state == AVOID_STARTUP);
    tick += 2999; Avoid_Test_Task(); assert(left == 0 && right == 0);
    ++tick; Avoid_Test_Task(); assert(avoid_test.state == AVOID_SCAN);
}
static void AfterBackup(void) {
    tick += AVOID_REVERSE_MS; Avoid_Test_Task();
    assert(avoid_test.state == AVOID_SETTLE && left == 0 && right == 0);
    tick += 150; Avoid_Test_Task(); assert(avoid_test.state == AVOID_SCAN_TURN);
    Avoid_Test_Task();
}
int main(void) {
    Init(200,200); Avoid_Test_Task(); assert(avoid_test.state == AVOID_FORWARD && left>0 && right>0);
    tick += AVOID_FORWARD_MS; Avoid_Test_Task(); assert(left == 0 && right == 0);
    Init(60,60); Avoid_Test_Task(); assert(avoid_test.state == AVOID_FORWARD);
    Init(200,40); Avoid_Test_Task(); assert(avoid_test.state == AVOID_REVERSE && left<0 && right<0);
    l_mm=80; AfterBackup(); assert(avoid_test.state == AVOID_TURN && avoid_test.turn==1 && left>0 && right<0);
    tick += AVOID_TURN_MS; Avoid_Test_Task(); assert(left==0 && right==0);
    Init(40,200); Avoid_Test_Task(); r_mm=80; AfterBackup();
    assert(avoid_test.turn==-1 && left<0 && right>0);
    Init(40,45); Avoid_Test_Task(); AfterBackup(); assert(avoid_test.state==AVOID_BLOCKED && left==0 && right==0);
    r_mm=l_mm=90; tick+=300; Avoid_Test_Task(); assert(avoid_test.state==AVOID_SCAN);
    Init(200,200); valid=0; Avoid_Test_Task(); assert(avoid_test.state==AVOID_FAULT && avoid_test.error==3);
    valid=1; tick+=5000; Avoid_Test_Task(); assert(left==0 && right==0 && avoid_test.state==AVOID_FAULT);
    motor_fail=1; Avoid_Test_Init(); assert(avoid_test.error==1 && avoid_test.state==AVOID_FAULT);
    motor_fail=0; sensor_fail=1; Avoid_Test_Init(); assert(avoid_test.error==2 && avoid_test.state==AVOID_FAULT);
    puts("PASS: startup, threshold, forward timeout, backup, right/left turns, blocked recovery, invalid data and init failures.");
    return 0;
}
