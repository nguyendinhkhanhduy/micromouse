#include "remote_fixture.h"
#include "remote_drive_cases.h"

static void IdentStop(void){MotorIdent_Stop(1);}
static void IdentLeaseExpiry(void){tick+=1000;RemoteControl_WatchdogTick();}

int main(void)
{
    DriveCases();
    RemoteControl_Init();
    for(unsigned i=0;i<30;++i)RemoteControl_ButtonTick(1);
    RemoteControl_Task();assert(!nav_enabled);
    for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(0);
    /* Cancelled while waiting: STOP, second press, web mode. */
    for(int c=0;c<3;++c){
        for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(1);
        for(unsigned i=0;i<500;++i)RemoteControl_ButtonTick(0);
        if(c==0)Feed('S');
        if(c==1)for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(1);
        if(c==2){Feed('P');RemoteControl_Task();}
        for(unsigned i=0;i<2000;++i)RemoteControl_ButtonTick(0);
        RemoteControl_Task();
        assert(nav_enabled==(c==2) && (c!=2||!nav_run.obstacle_mode));
        Feed('S');RemoteControl_Task();assert(!nav_enabled);
    }
    /* The button stops every kind of motion, and the repeated web command cannot restart it until the web sends S (or M). */
    for(const char *c="OPNFBLREIJKTG";*c;++c){
        Feed('S');Feed('M');RemoteControl_Task();tick+=200;RemoteControl_Task();
        Feed(*c);RemoteControl_Task();tick+=20;RemoteControl_Task();
        assert(remote_control.command!='S'||nav_enabled||motion_enabled||motor_ident.requested||motor_ident.state==1||*c=='N');
        for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(1);
        assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16)&&remote_control.command=='S'&&!nav_enabled&&!motion_enabled);
        for(unsigned i=0;i<20;++i){Feed(*c);RemoteControl_Task();RemoteControl_ButtonTick(0);tick+=20;RemoteControl_WatchdogTick();}
        for(unsigned i=0;i<1500;++i)RemoteControl_ButtonTick(0);
        RemoteControl_Task();
        assert(remote_control.command=='S'&&!nav_enabled&&!motion_enabled&&!motor_ident.requested&&motor_ident.state!=1&&l==0&&r==0);
    }
    motor_ident.state=0;
    /* A press during the local route also blocks a page still sending O. */
    Feed('S');RemoteControl_Task();tick+=200;RemoteControl_Task();
    Feed('O');RemoteControl_Task();assert(nav_enabled);
    for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(1);
    Feed('O');RemoteControl_Task();assert(!nav_enabled);
    Feed('S');Feed('O');RemoteControl_Task();assert(nav_enabled);
    Feed('S');Feed('M');RemoteControl_Task();tick+=200;RemoteControl_Task();
    for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(0);
    /* Holding never starts; counting begins after a stable release. */
    for(unsigned i=0;i<3000;++i)RemoteControl_ButtonTick(1);
    RemoteControl_Task();assert(!nav_enabled);
    for(unsigned i=0;i<1000;++i)RemoteControl_ButtonTick(0);
    RemoteControl_Task();assert(!nav_enabled);
    for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(0);
    tick+=3500;RemoteControl_Task();RemoteControl_WatchdogTick();
    assert(nav_enabled && !nav_run.obstacle_mode);
    assert(nav_gain==200000&&nav_target==65535&&nav_limit_curve==65535&&nav_limit_accel==1500);
    for(unsigned i=0;i<50;++i)RemoteControl_ButtonTick(0);
    assert(nav_enabled);
    for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(0);
    for(unsigned i=0;i<25;++i)RemoteControl_ButtonTick(1);
    assert(!nav_enabled);
    RemoteControl_Task();
 RemoteControl_Init();Feed('P');RemoteControl_Task();tick+=400;Feed('?');tick+=100;RemoteControl_WatchdogTick();
 assert(!nav_enabled);RemoteControl_Task();assert(remote_control.mode==0); /* route query never extends motion lease */
 RemoteControl_Init();unsigned prepared_before=nav_prepared;
 Feed('O');RemoteControl_Task();assert(remote_control.mode==2&&nav_enabled&&nav_run.obstacle_mode&&nav_prepared==prepared_before+1);
 Feed('O');RemoteControl_Task();assert(nav_prepared==prepared_before+1); /* heartbeat cannot restart pose/calibration */
 tick+=500;RemoteControl_WatchdogTick();assert(!nav_enabled);RemoteControl_Task();assert(remote_control.mode==0);
 Feed('O');RemoteControl_Task();Feed('S');assert(!nav_enabled);RemoteControl_Task();
 Feed('P');RemoteControl_Task();assert(remote_control.mode==2&&!nav_run.obstacle_mode);Feed('S');RemoteControl_Task();
 /* Normal-drive recording: fixed dt/encoder rows. */
 RemoteControl_Init();
 int32_t speed_meta[18],speed_row[11];
 Feed('W');RemoteControl_SpeedTraceInfo(speed_meta);
 assert(speed_meta[3]==4&&remote_control.command=='S'&&l==0&&r==0);
 tick+=100;Feed('F');RemoteControl_Task();
 assert(!RemoteControl_SpeedTraceRow(0,speed_row));
 for(int i=0;i<6;++i){tick+=20;htim3.counter-=1;htim4.counter+=1;Feed('F');RemoteControl_Task();}
 RemoteControl_SpeedTraceInfo(speed_meta);assert(speed_meta[0]==1&&speed_meta[1]==6&&speed_meta[3]==1);
 Tune("~91,80000,200000,0,80000,200000,0,35;");RemoteControl_Task();
 Feed('S');RemoteControl_Task();RemoteControl_SpeedTraceInfo(speed_meta);
 assert(speed_meta[3]==2&&speed_meta[4]==1&&speed_meta[14]==30&&speed_meta[16]==1);
 assert(RemoteControl_SpeedTraceRow(0,speed_row)&&speed_row[0]==20&&speed_row[1]==-1&&speed_row[2]==1);
 assert(!RemoteControl_SpeedTraceRow(6,speed_row));
 tick+=100;Feed('F');RemoteControl_Task();tick+=20;Feed('F');RemoteControl_Task();
 Feed('S');RemoteControl_Task();RemoteControl_SpeedTraceInfo(speed_meta);
 assert(speed_meta[0]==1&&speed_meta[1]==6&&speed_meta[3]==2);
 RemoteControl_SpeedTraceSent(99);RemoteControl_SpeedTraceInfo(speed_meta);assert(speed_meta[2]==0);
 RemoteControl_SpeedTraceSent(3);RemoteControl_SpeedTraceInfo(speed_meta);assert(speed_meta[2]==3&&speed_meta[3]==2);
 RemoteControl_SpeedTraceSent(3);RemoteControl_SpeedTraceInfo(speed_meta);assert(speed_meta[3]==3);
 tick+=100;Feed('F');RemoteControl_Task();
 float output_before_capture=l;Feed('Z');RemoteControl_Task();assert(l==output_before_capture&&remote_control.command=='F');
 for(int i=0;i<210;++i){tick+=20;htim3.counter-=2;htim4.counter+=2;Feed('F');RemoteControl_Task();}
 assert(remote_control.pid_active&&remote_control.command=='F'); /* Full buffer never stops the motor. */
 Feed('S');RemoteControl_Task();RemoteControl_SpeedTraceInfo(speed_meta);
 assert(speed_meta[0]==2&&speed_meta[1]==200&&speed_meta[5]==0&&speed_meta[14]==35);
 for(unsigned j=0;j<3;++j){
  RemoteControl_Init();Feed((char[]){'W','X','Y'}[j]);
  unsigned limit=(unsigned[]){25,50,100}[j];assert(RemoteControl_SpeedTraceLimit()==limit);
  tick+=100;Feed('F');RemoteControl_Task();
  for(unsigned i=0;i<limit+2;++i){tick+=20;htim3.counter-=2;htim4.counter+=2;Feed('F');RemoteControl_Task();}
  RemoteControl_SpeedTraceInfo(speed_meta);
  assert(speed_meta[1]==(int32_t)limit&&speed_meta[3]==2&&remote_control.pid_active);
  Feed('S');RemoteControl_Task();
 }
 puts("PASS: micro-gains, gain bounds, high-speed manual continuity and 20 cm endpoint without a speed stop.");
 /* Main-loop and SysTick entry must not execute encoder accumulation together. */
 RemoteControl_Init();tick+=100;Feed('T');RemoteControl_Task();
 htim3.counter-=10;htim4.counter+=10;++tick;
 counter_reads=0;interrupt_on_counter_read=1;RemoteControl_WatchdogTick();
 assert(!interrupt_on_counter_read&&counter_reads==2);
 assert(fabsf(remote_control.trial_left_mm-10*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV)<.001f);
 assert(fabsf(remote_control.trial_right_mm-10*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_RIGHT_COUNTS_PER_WHEEL_REV)<.001f);
 float before_left=remote_control.trial_left_mm,before_right=remote_control.trial_right_mm;
 RemoteControl_WatchdogTick();
 assert(remote_control.trial_left_mm==before_left&&remote_control.trial_right_mm==before_right);
 Feed('S');RemoteControl_Task();
 puts("PASS: SysTick preemption cannot re-enter encoder accumulation; stationary counters do not add distance.");
 RemoteControl_Init();tick+=100;Feed('G');RemoteControl_Task();
 assert(motor_ident.speed_test&&motor_ident.state==1&&!remote_control.pid_active);
 for(unsigned i=0;i<200;++i){
  float pwm=fabsf(l);int counts=pwm>=.1f?(int)(pwm*10)+10:0;
  htim3.counter-=counts;htim4.counter+=(counts*6)/5;
  tick+=100;Feed('G');RemoteControl_Task();
 }
 assert(motor_ident.state==2&&motor_ident.reason==0&&motor_ident.count==200&&l==0&&r==0);
 assert(motor_ident.min_pwm_u6[0]==100000&&motor_ident.min_pwm_u6[1]==100000);
 assert(motor_ident.min_mm_s[0]>0&&motor_ident.max_mm_s[0]>motor_ident.min_mm_s[0]);
 assert(motor_ident.max_mm_s[1]>motor_ident.max_mm_s[0]&&motor_ident.speed_warnings>0);
 for(unsigned i=0;i<200;++i)assert(motor_ident_samples[i].dt_ms==100);
 assert(motor_ident_samples[190].pwm_u6==100000000);
 RemoteControl_Init();tick+=100;Feed('G');RemoteControl_Task();Feed('S');RemoteControl_Task();
 assert(motor_ident.state==2&&motor_ident.reason==1&&l==0&&r==0);
 RemoteControl_Init();tick+=100;Feed('G');RemoteControl_Task();
 for(unsigned i=0;i<5;++i){tick+=100;RemoteControl_Task();}
 assert(motor_ident.state==2&&motor_ident.reason==3&&l==0&&r==0);
 RemoteControl_Init();tick+=100;Feed('G');RemoteControl_Task();
 l=.1f;r=.2f;tick+=100;Feed('G');RemoteControl_Task();
 assert(motor_ident_samples[0].pwm_u6==100000&&motor_ident_samples[0].right_pwm_u6==200000);
 Feed('S');RemoteControl_Task();
 puts("PASS: unloaded 0-100% range, independent PWM logging/wheel results, full-speed plateau, STOP and lost lease.");
 /* Identification start window. */
 for(int k=0;k<2;++k){
  RemoteControl_Init();MotorIdent_Rearm();tick+=100;
  assert(MotorIdent_Request()&&motor_ident.requested);
  counter_read_hook=k?IdentLeaseExpiry:IdentStop;
  MotorIdent_Task();
  assert(!counter_read_hook&&motor_ident.state==2&&!motor_ident.requested);
  assert(l==0&&r==0&&mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
  MotorIdent_Task();assert(motor_ident.state==2&&l==0&&r==0);
  MotorIdent_Rearm();
 }
 puts("PASS: motor identification start cannot overwrite STOP or lease expiry.");
 RemoteControl_Init();htim3.counter=3;htim4.counter=65530;
 tick+=100;Feed('F');RemoteControl_Task();int32_t distance[8];
 for(unsigned i=0;i<12;++i){htim3.counter-=10;htim4.counter+=10;tick+=20;Feed('F');RemoteControl_Task();}
 RemoteControl_ManualDistance(distance);assert(distance[0]==1&&distance[1]==1&&distance[7]==0);
 assert(abs(distance[3]-(int)lroundf(120*ROBOT_WHEEL_CIRCUMFERENCE_MM/ROBOT_LEFT_COUNTS_PER_WHEEL_REV*10))<=1);
 Feed('S');RemoteControl_Task();htim3.counter-=5;htim4.counter+=5;tick+=20;RemoteControl_WatchdogTick();
 RemoteControl_ManualDistance(distance);assert(distance[1]==2);
 int32_t coast_left=distance[3];tick+=250;RemoteControl_WatchdogTick();
 RemoteControl_ManualDistance(distance);assert(distance[1]==3&&distance[3]==coast_left);
 htim3.counter-=10;htim4.counter+=10;RemoteControl_WatchdogTick();
 RemoteControl_ManualDistance(distance);assert(distance[3]==coast_left);
 tick+=100;Feed('B');RemoteControl_Task();RemoteControl_ManualDistance(distance);
 assert(distance[0]==2&&distance[1]==1&&distance[3]==0&&distance[4]==0);
 htim3.counter+=8;htim4.counter-=8;tick+=20;RemoteControl_Task();
 RemoteControl_ManualDistance(distance);assert(distance[2]=='B'&&distance[3]>0&&distance[4]>0);
 RemoteControl_Init();tick+=100;Feed('F');RemoteControl_Task();
 for(unsigned i=0;i<12;++i){htim3.counter-=10;tick+=20;Feed('F');RemoteControl_Task();}
 RemoteControl_ManualDistance(distance);assert(distance[7]&8);
 Feed('S');RemoteControl_Task();
 puts("PASS: manual distance rollover, heartbeat continuity, coasting, frozen result, reverse/new origin and missing-wheel warning.");
 fail_motor_init=1;RemoteControl_Init();assert(remote_control.ready&&remote_control.pid_fault==6);
 Feed('S');Feed('F');assert(remote_control.pid_fault==6&&remote_control.command=='S');
 Feed('T');assert(remote_control.command=='S'&&l==0&&r==0);
 fail_motor_init=0;RemoteControl_Init();
 /* A motor requiring >5% must get a chance to start before the stall latch. */
 tick+=100;Feed('F');RemoteControl_Task();assert(l==0&&r==0);
 float startup_peak=0,previous_startup_pwm=0;
 for(unsigned i=0;i<130;++i){
  tick+=20;Feed('F');RemoteControl_Task();
  assert(remote_control.pid_active&&!remote_control.pid_fault);
  assert(l>=0&&l<=20&&r>=0&&r<=20&&l-previous_startup_pwm<=.4001f);
  startup_peak=fmaxf(startup_peak,l);previous_startup_pwm=l;
 }
 assert(startup_peak>12);
 for(unsigned i=0;i<50;++i){
  htim3.counter-=2;htim4.counter+=2;tick+=20;Feed('F');RemoteControl_Task();
  assert(remote_control.pid_active&&!remote_control.pid_fault);
 }
 /* After starting, an actual stalled wheel still stops after 700 ms. */
 for(unsigned i=0;i<REMOTE_PROGRESS_TIMEOUT_MS/20;++i){tick+=20;Feed('F');RemoteControl_Task();}
 assert(remote_control.pid_fault==3&&l==0&&r==0);
 Feed('S');RemoteControl_Task();assert(!remote_control.pid_fault&&l==0&&r==0);
 /* With I-only control, an above-target sample must unwind I once, not apply an additional speed-ratio clamp to the same output. */
 RemoteControl_Init();Tune("~98,0,1000000,0,0,1000000,0,30;");RemoteControl_Task();
 tick+=100;Feed('F');RemoteControl_Task();
 for(unsigned i=0;i<70;++i){tick+=20;Feed('F');RemoteControl_Task();}
 float i_before=l;assert(fabsf(i_before-20)<.001f);
 htim3.counter-=20;htim4.counter+=20;tick+=20;Feed('F');RemoteControl_Task();
 assert(remote_control.left_mm_s>37.5f&&remote_control.speed_guard_action==1);
 float target_l=30-fmaxf(-10,fminf(10,remote_control.straight_skew_mm));
 assert(fabsf(l-(i_before+(target_l-remote_control.left_mm_s)*.02f))<.001f);
 assert(remote_control.pid_active&&!remote_control.pid_fault);
 Feed('S');RemoteControl_Task();assert(l==0&&r==0);
 puts("PASS: overspeed unwinds the wheel PI once without a second clamp/reset; STOP remains immediate.");
 puts("PASS: default PI crosses 12% during bounded startup, continuous encoder progress keeps driving, later stall and STOP still stop both motors.");
 /* Direct manual mode must work even with zero PI gains and no encoder feedback, yet remain bounded by STOP, lease, loop and raw jump guards. */
 RemoteControl_Init();Tune("~99,0,0,0,0,0,0,10;");RemoteControl_Task();
 tick+=100;Feed('2');Feed('E');RemoteControl_Task();assert(remote_control.manual_pwm&&l==0);
 for(unsigned i=0;i<250;++i){tick+=20;Feed('E');RemoteControl_Task();assert(!remote_control.pid_fault&&l>=0&&l<=20&&r>=0&&r<=20);}
 assert(fabsf(l-20)<.01f&&fabsf(r-20)<.01f&&remote_control.pid_active);
 Feed('B');assert(remote_control.command=='F'&&remote_control.manual_pwm); /* No live control-law switch. */
 Feed('S');RemoteControl_Task();assert(l==0&&r==0);
 tick+=100;Feed('5');Feed('D');RemoteControl_Task();
 float reverse_previous=0;
 for(unsigned i=0;i<150;++i){tick+=20;Feed('D');RemoteControl_Task();assert(l>=-50&&r>=-50&&fabsf(l)-reverse_previous<=.4001f);reverse_previous=fabsf(l);}
 assert(remote_control.command=='B'&&l< -49.9f&&r< -49.9f);
 for(unsigned i=0;i<25;++i){tick+=20;RemoteControl_Task();}
 assert(l==0&&r==0&&remote_control.timed_out);
 RemoteControl_Init();tick+=100;Feed('E');RemoteControl_Task();tick+=20;Feed('E');RemoteControl_Task();
 tick+=100;RemoteControl_WatchdogTick();RemoteControl_Task();assert(remote_control.pid_fault==1&&l==0&&r==0);
 Feed('S');RemoteControl_Task();tick+=100;Feed('E');RemoteControl_Task();
 htim3.counter+=250;tick+=20;Feed('E');RemoteControl_Task();assert(remote_control.pid_fault==2&&l==0&&r==0);
 Feed('S');RemoteControl_Task();Feed('T');assert(!remote_control.manual_pwm&&remote_control.trial_state==1);
 Feed('S');RemoteControl_Task();
 puts("PASS: direct PWM forward 20% / reverse 50%, bounded ramp, raw jump/loop/lease/STOP guards and separate PID distance trials.");
 RemoteControl_Init();tick+=100;Feed('5');Feed('A');RemoteControl_Task();
 assert(remote_control.manual_pwm&&remote_control.command=='L'&&l==0&&r==0);
 float turn_previous=0;
 for(unsigned i=0;i<150;++i){tick+=10;Feed('A');RemoteControl_Task();
  assert(remote_control.command=='L'&&l<=0&&r>=0&&fabsf(l)-turn_previous<=.2001f&&fabsf(l)<=50);
  turn_previous=fabsf(l);
 }
 assert(fabsf(l)>29.9f); /* No old 4% / 750 ms cut-off in direct turns. */
 gyro_rate=100;
 for(unsigned i=0;i<10;++i){tick+=10;Feed('A');RemoteControl_Task();}
 float angle_before_power_change=remote_control.turn_deg;
 Feed('2');tick+=10;Feed('A');RemoteControl_Task();
 assert(remote_control.turn_deg>angle_before_power_change&&fabsf(l)<=20.01f);
 for(unsigned i=0;i<25;++i){tick+=10;Feed('A');RemoteControl_Task();}
 assert(remote_control.command=='S'&&remote_control.turn_deg>=30&&l==0&&r==0);
 Feed('A');tick+=100;RemoteControl_Task();assert(remote_control.command=='S'&&l==0&&r==0);
 gyro_rate=0;Feed('S');RemoteControl_Task();tick+=100;Feed('5');Feed('C');RemoteControl_Task();
 assert(remote_control.command=='R'&&remote_control.manual_pwm&&l==0&&r==0);
 for(unsigned i=0;i<100;++i){tick+=10;Feed('C');RemoteControl_Task();}
 assert(l>19.9f&&r< -19.9f);
 htim3.counter=(uint16_t)(htim3.counter-177);htim4.counter=(uint16_t)(htim4.counter-177);
 RemoteControl_WatchdogTick();RemoteControl_Task();assert(remote_control.command=='S'&&l==0&&r==0);
 Feed('S');RemoteControl_Task();tick+=100;Feed('A');RemoteControl_Task();
 for(unsigned i=0;i<349;++i){tick+=10;Feed('A');RemoteControl_Task();assert(remote_control.command=='L');}
 tick+=10;Feed('A');RemoteControl_Task();assert(remote_control.command=='S'&&l==0&&r==0);
 Feed('S');RemoteControl_Task();gyro_status=HAL_ERROR;tick+=100;Feed('C');RemoteControl_Task();
 assert(remote_control.command=='S'&&l==0&&r==0);gyro_status=HAL_OK;
 puts("PASS: direct left/right ramps above 4%, gyro/encoder 30-degree endpoints, power changes preserve angle origin, held-turn latch, 3.5-second cap and bad-IMU refusal.");
 SimulatedPidTurn('L');SimulatedPidTurn('R');
 /* Zero feedback still allows the PID to cross the obsolete 4% cap. */
 RemoteControl_Init();gyro_rate=0;Tune("~102,200000,200000,0,200000,200000,0,30;");RemoteControl_Task();
 tick+=100;Feed('L');RemoteControl_Task();
 for(unsigned i=0;i<150;++i){tick+=10;Feed('L');RemoteControl_Task();assert(!remote_control.pid_fault&&remote_control.command=='L');}
 assert(l< -8&&r>8&&fabsf(l)<=20&&r<=20);
 Feed('S');RemoteControl_Task();assert(l==0&&r==0&&remote_control.turn_result==6);
 /* Independent stale-loop protection must never re-enable a PID turn. */
 tick+=100;Feed('R');RemoteControl_Task();tick+=100;Feed('R');RemoteControl_Task();
 assert(remote_control.pid_fault==1&&remote_control.command=='S'&&l==0&&r==0);
 Feed('S');RemoteControl_Task();
 /* A held, stalled turn terminates after the new PID timeout, not 750 ms. */
 tick+=100;Feed('R');RemoteControl_Task();
 for(unsigned i=0;i<REMOTE_PID_TURN_MAX_MS/10;++i){tick+=10;Feed('R');RemoteControl_Task();}
 assert(remote_control.turn_result==3&&remote_control.command=='S'&&l==0&&r==0);
 Feed('S');RemoteControl_Task();
 /* No gyro/encoder endpoint may revive after a left-button release. */
 tick+=100;Feed('L');RemoteControl_Task();
 htim3.counter-=200;tick+=20;Feed('L');RemoteControl_Task();
 assert(remote_control.pid_fault==2&&remote_control.turn_result==5&&l==0&&r==0);
 Feed('S');RemoteControl_Task();
 puts("PASS: PID left/right turns use tuned gains above 4%, synthetic load reaches 30 degrees, held-turn latch, STOP, stale-loop, timeout and invalid encoder remain bounded.");
 RemoteControl_Init();NavTrace_Reset();const uint32_t trace_gains[6]={200000,200000,0,200000,200000,0};
 assert(NavTrace_Begin(tick,trace_gains,700));int32_t trace_sample[15]={0};NavTrace_Append(trace_sample,1);NavTrace_End(2,0);NavTrace_Sent(1);
 uint32_t before_replay=remote_control.received;Feed('H');RemoteControl_Task();
 assert(NavTrace_Info()->state==2&&remote_control.received==before_replay&&remote_control.command=='S'&&l==0&&r==0);
 NavTrace_Sent(1);tick+=100;Feed('F');RemoteControl_Task();before_replay=remote_control.received;
 Feed('H');RemoteControl_Task();assert(NavTrace_Info()->state==3&&remote_control.received==before_replay&&remote_control.command=='F');
 Feed('S');RemoteControl_Task();
 puts("PASS: frozen A* replay is motion-free, does not renew the lease and is ignored while manually driving.");
 puts("PASS: normal-drive 20 ms recording, fixed buffer, frozen gain metadata and upload commits.");
 puts("PASS: 1 ms endpoint brake, encoder wraparound and encoder travel recorded during braking.");
 puts("PASS: 200 timed identification samples, interval PWM alignment, stop, lease, watchdog and encoder bounds.");
 puts("PASS: 20 cm endpoint, one-shot latch, manual cancel, heartbeat timeout and 30-second trial limit.");
 puts("PASS: five sub-250ms pulses retained with counts/peaks; release preserves fault reason.");
 puts("PASS: PID atomic tuning, invalid/expired packets, emergency stop, stall and encoder fault latch.");
 puts("PASS: runtime modes, stop during I2C, auto lease timeout, missing sensor fault.");
 puts("PASS: startup stop, heartbeat, 500 ms timeout, speed, direction interlock, emergency stop, UART errors and watchdog during blocked TX.");
 return 0;
}
