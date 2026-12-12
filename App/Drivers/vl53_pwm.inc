/* Sequential single shots for live monitoring and obstacle navigation. */

static struct {
    uint8_t sensor, step, active, pending, resume_sensor, tx[2], data[12];
    uint32_t started, due, issued, emitted;
} scan;
enum { START_SHOT=7, WAIT_RESULT, STATUS_POINTER, STATUS_READ,
       RESULT_POINTER, RESULT_READ, ACK_RESULT, FINISH };
static const uint8_t setup[][2] = {
    {0x80,1},{0xff,1},{0x00,0},{0x91,0},{0x00,1},{0xff,0},{0x80,0},{0x00,1}
};

int VL53_ActiveShot(void){return scan.active?(int)scan.sensor:-1;}
/* The sensor once its optical shot has started: from then on a pose belongs to this measurement. */
int VL53_EmittingShot(void){return scan.active&&scan.step>=WAIT_RESULT?(int)scan.sensor:-1;}

static void NextSensor(uint32_t now)
{
    /* Two forward shots per side and one outer shot in every six: J5/J6 come back at most three slots apart. */
    static const uint8_t order[]={0,1,2,3,1,2};
    static uint8_t slot;
    if(scan.resume_sensor){
        scan.sensor=scan.resume_sensor-1U;
        scan.resume_sensor=0;
    }else{
        slot=(uint8_t)((slot+1U)%sizeof(order));
        scan.sensor=order[slot];
    }
    scan.pending=scan.active=scan.step=0;
    scan.due=now;
}

/* Offline-only vl_live status: 128 + 16 * failure class + scan step. */
enum { TRANSFER_TIMEOUT, TRANSFER_ERROR, SHOT_TIMEOUT, BUS_BUSY, START_ERROR, NO_ACK };
static void Failed(uint32_t now,unsigned reason)
{
    volatile VL53_TestState *s=&vl53_test[scan.sensor];
    /* An unfinished page selection is unsafe to reuse in a later PAL read. */
    HAL_GPIO_WritePin(GPIOA,(uint16_t)(GPIO_PIN_4<<scan.sensor),GPIO_PIN_RESET);
    if(s->ready && vl53_ready_count) --vl53_ready_count;
    s->ready=s->valid=0; s->api_status=VL53L0X_ERROR_CONTROL_INTERFACE;
    s->range_status=(uint8_t)(128U+16U*reason+scan.step);
    s->last_sample_ms=now; ++s->errors; ++s->samples;
    NextSensor(now);
}

static void Publish(void)
{
    volatile VL53_TestState *s=&vl53_test[scan.sensor];
    unsigned status=(scan.data[0]>>3)&15;
    static const uint8_t range_code[16]={255,5,5,5,2,255,4,255,3,4,3,0,255,255,255,255};
    s->api_status=0; s->range_status=range_code[status];
    if(status==11){
        uint16_t raw=((uint16_t)scan.data[10]<<8)|scan.data[11];
        StoreRange(scan.sensor,raw,scan.emitted,s->valid);
    }else{
        s->valid=0;
        ++s->errors;
    }
    s->last_sample_ms=scan.emitted; ++s->samples; /* stamped at emission, like the pose */
}

/* Return true only while the foreground must leave I2C1 to this transaction. */
uint8_t VL53_PWM_Service(uint8_t requested,int preferred_sensor)
{
    uint32_t now=HAL_GetTick();
    if(!scan.active){
        if(!requested || (int32_t)(now-scan.due)<0)return 0;
        /* Recheck the chosen sensor, then resume any displaced rotation slot. */
        if(preferred_sensor>=0&&preferred_sensor<(int)VL53_TEST_COUNT){
            if(!vl53_test[preferred_sensor].ready)return 0;
            if(scan.sensor!=(unsigned)preferred_sensor)scan.resume_sensor=scan.sensor+1U;
            scan.sensor=(uint8_t)preferred_sensor;
        }
        if(!vl53_test[scan.sensor].ready){NextSensor(now);return 0;}
        scan.active=1; scan.started=scan.issued=now;

    }
    volatile VL53_TestState *s=&vl53_test[scan.sensor];
    if(scan.pending){
        /* I2C1 IRQs stay masked in the NVIC. */
        if(NVIC_GetPendingIRQ(I2C1_ER_IRQn)){
            HAL_I2C_ER_IRQHandler(&hi2c1);
            NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
        }else if(NVIC_GetPendingIRQ(I2C1_EV_IRQn)){
            HAL_I2C_EV_IRQHandler(&hi2c1);
            NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
        }
        if(HAL_I2C_GetState(&hi2c1)!=HAL_I2C_STATE_READY){
            if(now-scan.issued<5U)return 1;
            HAL_I2C_DeInit(&hi2c1);
            __HAL_RCC_I2C1_FORCE_RESET(); __HAL_RCC_I2C1_RELEASE_RESET();
            HAL_I2C_Init(&hi2c1);
            HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn); HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
            Failed(now,TRANSFER_TIMEOUT);return 0;
        }
        scan.pending=0;
        uint32_t error=HAL_I2C_GetError(&hi2c1);
        if(error!=HAL_I2C_ERROR_NONE){Failed(now,(error&HAL_I2C_ERROR_AF)?NO_ACK:TRANSFER_ERROR);return 0;}
        if(scan.step==START_SHOT){scan.emitted=now;scan.due=now+VL53_FIRST_POLL_MS;}
        if(scan.step==STATUS_READ && (scan.data[0]&7)!=4U){
            scan.step=WAIT_RESULT;scan.due=now+2;
        }else ++scan.step;
    }
    if(scan.step==FINISH){Publish();NextSensor(now);return 0;}
    if(now-scan.started>120U){Failed(now,SHOT_TIMEOUT);return 0;}
    if(scan.step==WAIT_RESULT){
        if((int32_t)(now-scan.due)<0)return !requested;
        scan.step=STATUS_POINTER;
        /* Start the bus-acquisition timeout now. */
        scan.issued=now;
    }
    if(__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)){
        if(now-scan.issued>5U){Failed(now,BUS_BUSY);return 0;}
        return 1;
    }
    uint16_t addr=(uint16_t)s->address7<<1;
    HAL_StatusTypeDef result;
    if(scan.step==STATUS_READ || scan.step==RESULT_READ){
        result=HAL_I2C_Master_Receive_IT(&hi2c1,addr,scan.data,scan.step==STATUS_READ?1:12);
    }else{
        unsigned size=2;
        if(scan.step<=START_SHOT){
            scan.tx[0]=setup[scan.step][0];scan.tx[1]=setup[scan.step][1];
            if(scan.step==3)scan.tx[1]=devices[scan.sensor].Data.StopVariable;
        }else if(scan.step==ACK_RESULT){scan.tx[0]=0x0b;scan.tx[1]=1;}
        else{scan.tx[0]=scan.step==STATUS_POINTER?0x13:0x14;size=1;}
        result=HAL_I2C_Master_Transmit_IT(&hi2c1,addr,scan.tx,size);
    }
    if(result!=HAL_OK){Failed(now,START_ERROR);return 0;}
    scan.issued=now;scan.pending=1;return 1;
}
