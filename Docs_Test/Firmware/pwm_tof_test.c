#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "vl53_test.h"
#include "vl53l0x_api.h"

static unsigned tick,events,pend,ptr,echo=11,address,conversion_yields,raw_mock=259;
static unsigned result_ready_at,early_polls,bus_busy;
typedef struct {unsigned state;} I2C_HandleTypeDef;
I2C_HandleTypeDef hi2c1;
static struct {unsigned ODR;} bridge;
#undef GPIOB
#define GPIOB (&bridge)
static unsigned default_present,woken,port_resets;
#define I2C1_EV_IRQn 1
#define I2C1_ER_IRQn 2
#define HAL_I2C_STATE_READY 0
#define HAL_I2C_ERROR_NONE 0
#define HAL_I2C_ERROR_AF 4
#define GPIO_PIN_4 16
#define GPIO_PIN_5 32
#define GPIO_PIN_6 64
#define GPIO_PIN_7 128
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define GPIOA 0
#define I2C_FLAG_BUSY 1
#define HAL_GetTick() tick
#define HAL_GPIO_WritePin(a,b,c) do {if(c){woken|=(b);default_present=1;}else port_resets|=(b);}while(0)
#define HAL_Delay(ms) (tick+=(ms))
#define HAL_I2C_IsDeviceReady(h,a,n,t) (default_present?HAL_OK:HAL_ERROR)
#define HAL_I2C_Mem_Read(h,a,reg,size,out,n,t) (*(out)=0xee,HAL_OK)
#define VL53L0X_DataInit(d) 0
#define VL53L0X_StaticInit(d) 0
#define VL53L0X_PerformRefSpadManagement(d,s,a) 0
#define VL53L0X_PerformRefCalibration(d,v,p) 0
#define VL53L0X_SetDeviceAddress(d,a) (default_present=0,0)
#define VL53L0X_SetDeviceMode(d,m) 0
#define VL53L0X_PerformSingleRangingMeasurement(d,r) 0
#define HAL_I2C_GetState(h) ((h)->state)
#define HAL_I2C_GetError(h) 0
#define HAL_I2C_DeInit(h) ((h)->state=0)
#define HAL_I2C_Init(h) ((h)->state=0)
#define __HAL_RCC_I2C1_FORCE_RESET() ((void)0)
#define __HAL_RCC_I2C1_RELEASE_RESET() ((void)0)
#define __HAL_I2C_GET_FLAG(h,f) bus_busy
#define NVIC_GetPendingIRQ(i) (pend==(i))
#define NVIC_ClearPendingIRQ(i) ((void)0)
#define HAL_NVIC_ClearPendingIRQ(i) ((void)0)
#define HAL_I2C_ER_IRQHandler(h) ((void)0)
#define HAL_I2C_EV_IRQHandler(h) ((h)->state=0,pend=0,events++)
static int tx(unsigned addr,uint8_t *data,unsigned n){
    assert(n==1||n==2);assert(!hi2c1.state);address=addr;ptr=data[0];
    if(n==2 && ptr==0 && data[1]==1)result_ready_at=tick+34;
    pend=1;hi2c1.state=1;return HAL_OK;
}
static int rx(unsigned addr,uint8_t *data,unsigned n){
    assert(!hi2c1.state && addr==address);
    if(n==1){
        assert(ptr==0x13);data[0]=tick>=result_ready_at?4:0;
        if(!data[0])++early_polls;
    }else{
        assert(n==12&&ptr==0x14&&tick>=result_ready_at);
        data[0]=echo<<3;data[10]=(uint8_t)(raw_mock>>8);data[11]=(uint8_t)(raw_mock&255);
    }
    pend=1;hi2c1.state=1;return HAL_OK;
}
#define HAL_I2C_Master_Transmit_IT(h,a,d,n) tx(a,d,n)
#define HAL_I2C_Master_Receive_IT(h,a,d,n) rx(a,d,n)
#define VL53L0X_SetMeasurementTimingBudgetMicroSeconds(d,u) 0
#include "../../App/Drivers/vl53_test.c"
int main(void){
    unsigned completed=0,last_seen[4]={0,0,0,0};
    VL53_Test_InitSelected(15);
    for(tick=0;tick<600;++tick){
        for(unsigned call=0;call<8;++call){
            int sensor=VL53_ActiveShot();
            if(!VL53_PWM_Service(1,-1)&&scan.active)++conversion_yields;
            if(sensor>=0 && !scan.active){
                ++completed;
                unsigned *last=&last_seen[sensor];
                if(*last)assert(completed-*last==((sensor==1||sensor==2)?3:6));
                *last=completed;
            }
        }
    }
    for(unsigned i=0;i<4;++i){assert(vl53_test[i].samples>=2&&vl53_test[i].valid);assert(vl53_test[i].mm==259);}
    assert(vl53_test[1].samples>vl53_test[0].samples);
    assert(vl53_test[2].samples>vl53_test[3].samples);
    assert(early_polls&&events&&conversion_yields);
    printf("600 ms mock samples J4..J7: %u %u %u %u\n",(unsigned)vl53_test[0].samples,
           (unsigned)vl53_test[1].samples,(unsigned)vl53_test[2].samples,(unsigned)vl53_test[3].samples);
    /* Brief bus contention at the first poll must not isolate this port. */
    while(scan.active){VL53_PWM_Service(1,-1);++tick;}
    while(!scan.active||scan.step!=WAIT_RESULT){VL53_PWM_Service(1,-1);++tick;}
    unsigned port=scan.sensor;
    tick=scan.due;bus_busy=1;
    assert(VL53_PWM_Service(1,-1)&&scan.active&&vl53_test[port].ready);
    ++tick;bus_busy=0;
    while(scan.active){VL53_PWM_Service(1,-1);++tick;}
    assert(vl53_test[port].ready&&vl53_test[port].valid);
    echo=4;
    for(;tick<1000;++tick)for(unsigned call=0;call<8;++call)VL53_PWM_Service(1,-1);
    for(unsigned i=0;i<4;++i)assert(vl53_test[i].errors&&!vl53_test[i].valid&&vl53_test[i].range_status==2);
    for(;tick<1200;++tick)for(unsigned call=0;call<8;++call)VL53_PWM_Service(0,-1);
    assert(!scan.active&&!pend);
    /* A main-loop block (route planning) must come after the shot has drained. */
    echo=11;
    for(;!scan.active;++tick)VL53_PWM_Service(1,-1);
    while(scan.active){assert(VL53_PWM_Service(0,-1)||!scan.active);++tick;}
    tick+=5000;
    for(unsigned end=tick+400;tick<end;++tick)for(unsigned call=0;call<8;++call)VL53_PWM_Service(1,-1);
    for(unsigned i=0;i<4;++i)assert(vl53_test[i].ready&&vl53_test[i].valid);
    /* Counter-example: blocking with a shot in flight isolates the sensor. */
    while(!scan.active||scan.step<WAIT_RESULT){VL53_PWM_Service(1,-1);++tick;}
    unsigned lost=scan.sensor;tick+=5000;VL53_PWM_Service(1,-1);assert(!vl53_test[lost].ready);
    assert((vl53_test[lost].range_status-128)/16==SHOT_TIMEOUT);
    /* Recreate the captured J4-only state. */
    VL53_Test_InitSelected(15);
    for(unsigned port=1;port<4;++port){scan.sensor=port;Failed(tick,NO_ACK);}
    assert(vl53_ready_count==1);woken=port_resets=0;
    tick+=2000;bridge.ODR=1;VL53_RecoverIdlePort();assert(!woken);
    bridge.ODR=0;scan.active=1;VL53_RecoverIdlePort();assert(!woken);
    scan.active=0;default_present=1;VL53_RecoverIdlePort();assert(!woken);
    default_present=0;
    for(unsigned i=0;i<3;++i){tick+=2000;VL53_RecoverIdlePort();assert(vl53_ready_count==2+i);}
    assert(woken==(GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7)&&!port_resets);
    for(unsigned end=tick+1000;tick<end;++tick)for(unsigned c=0;c<8;++c)VL53_PWM_Service(1,-1); /* outer ports are visited once in six slots */
    for(unsigned i=0;i<4;++i)assert(vl53_test[i].ready&&vl53_test[i].valid&&vl53_test[i].samples>1);
    /* the sample is stamped when the optical shot starts, which is also when the pose is taken. */
    for(unsigned i=0;i<4;++i)vl53_test[i].ready=1;
    while(scan.active){VL53_PWM_Service(1,-1);++tick;}
    for(unsigned guard=0;guard<2000&&!(scan.active&&VL53_EmittingShot()>=0);++guard){
        VL53_PWM_Service(1,-1);++tick;
        if(scan.active&&scan.step<WAIT_RESULT)assert(VL53_EmittingShot()<0&&VL53_ActiveShot()>=0);
    }
    assert(scan.active&&VL53_EmittingShot()==VL53_ActiveShot());
    {
        unsigned port=(unsigned)VL53_EmittingShot(),at=scan.emitted;
        assert(at<=tick);
        while(scan.active){assert(VL53_EmittingShot()==(int)port);VL53_PWM_Service(1,-1);++tick;}
        assert(vl53_test[port].last_sample_ms==at&&tick>at&&VL53_EmittingShot()<0);
    }
    /* A confirming shot uses its own sensor, back to back, and none is started while that sensor is not ready. */
    for(unsigned k=0;k<6;++k){
        for(unsigned guard=0;guard<500&&!scan.active;++guard){VL53_PWM_Service(1,2);++tick;}
        assert(scan.active&&VL53_ActiveShot()==2);
        while(scan.active){VL53_PWM_Service(1,2);++tick;}
    }
    vl53_test[2].ready=0;
    for(unsigned k=0;k<200;++k){VL53_PWM_Service(1,2);++tick;assert(!scan.active);}
    vl53_test[2].ready=1;
    /* Without a preferred sensor the rotation resumes and still covers all four. */
    {
        unsigned seen=0;
        for(unsigned end=tick+800;tick<end;++tick){VL53_PWM_Service(1,-1);if(scan.active)seen|=1U<<VL53_ActiveShot();}
        assert(seen==15);
    }
    /* filtered_mm is for display and telemetry. mm stays the instantaneous corrected range that navigation reads. */
    {
        echo=11;vl53_test[2].ready=1;raw_mock=259;
        for(unsigned k=0;k<4;++k){
            for(unsigned g=0;g<500&&!scan.active;++g){VL53_PWM_Service(1,2);++tick;}
            while(scan.active){VL53_PWM_Service(1,2);++tick;}
        }
        assert(vl53_test[2].mm==259&&vl53_test[2].filtered_mm==259);
        raw_mock=280; /* +21 mm: inside the filter step */
        for(unsigned g=0;g<500&&!scan.active;++g){VL53_PWM_Service(1,2);++tick;}
        while(scan.active){VL53_PWM_Service(1,2);++tick;}
        assert(vl53_test[2].mm==280);
        assert(vl53_test[2].filtered_mm>259&&vl53_test[2].filtered_mm<280);
        raw_mock=400; /* a different target: the filter restarts at once */
        for(unsigned g=0;g<500&&!scan.active;++g){VL53_PWM_Service(1,2);++tick;}
        while(scan.active){VL53_PWM_Service(1,2);++tick;}
        assert(vl53_test[2].mm==400&&vl53_test[2].filtered_mm==400);
        raw_mock=259;
    }
    puts("PASS: sequential PWM ToF, control between shots, J5 offset, invalid echoes and exit");
}
