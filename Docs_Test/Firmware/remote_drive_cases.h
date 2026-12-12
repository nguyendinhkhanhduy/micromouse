#pragma once

static void DriveCases(void)
{
 RemoteControl_Init();assert(remote_control.ready&&l==0&&r==0);
 Feed('F');tick+=100;RemoteControl_Task();assert(l==0&&r==0&&remote_control.pid_active);assert(raw_l==0&&raw_r==0);
 tick+=20;RemoteControl_Task();assert(remote_control.left_pwm10==1&&remote_control.right_pwm10==1&&l>0&&l<1);
 for(int i=0;i<4;i++){tick+=20;Feed('F');RemoteControl_Task();assert(l>=0&&r>=0);}
 tick+=100;RemoteControl_WatchdogTick();assert(remote_control.pid_fault==1);
 Feed('F');assert(remote_control.command=='S');
 Feed('S');RemoteControl_Task();tick+=100;Feed('F');RemoteControl_Task();
 for(int i=0;i<24;++i){tick+=20;RemoteControl_Task();}
 tick+=19;RemoteControl_Task();assert(remote_control.command=='F');
 ++tick;RemoteControl_WatchdogTick();assert(remote_control.timed_out&&remote_control.command=='S'&&mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 RemoteControl_Task();assert(l==0&&r==0);
 Feed('5');Feed('F');tick+=100;RemoteControl_Task();assert(l==0&&r==0&&remote_control.pid_active);
 /* Change duty without releasing motion: down and up, all five levels. */
 for(int speed=5;speed>=1;--speed){
  Feed((char)('0'+speed));Feed('F');RemoteControl_Task();
  unsigned requested=(unsigned)speed*10U;
  assert(remote_control.duty==requested && l>=0 && l<=REMOTE_MAX_DUTY_PERCENT && r>=0 && r<=REMOTE_MAX_DUTY_PERCENT);
 }
 for(int speed=1;speed<=5;++speed){
  Feed((char)('0'+speed));Feed('F');RemoteControl_Task();
  assert(l>=0 && l<=REMOTE_MAX_DUTY_PERCENT && r>=0 && r<=REMOTE_MAX_DUTY_PERCENT);
 }
 Feed('9');assert(remote_control.duty==REMOTE_DIRECT_MAX_DUTY_PERCENT);
 Feed('B');RemoteControl_Task();assert(l==0&&r==0);tick+=100;RemoteControl_Task();assert(l==0&&r==0&&remote_control.pid_active);
 Feed('S');assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));RemoteControl_Task();assert(l==0&&r==0);
 tick+=100;Feed('l');RemoteControl_Task();assert(l==0&&r==0&&remote_control.pid_active);
 /* 175 counts per wheel is just below 30 degrees; 177 exceeds it. */
 htim3.counter=175;htim4.counter=175;RemoteControl_WatchdogTick();assert(remote_control.command=='L');
 htim3.counter=177;htim4.counter=177;RemoteControl_WatchdogTick();assert(remote_control.command=='S');
 RemoteControl_Task();assert(l==0&&r==0);
 Feed('L');tick+=100;RemoteControl_Task();assert(l==0&&r==0);
 Feed('R');RemoteControl_Task();assert(l==0&&r==0); /* Release required. */
 Feed('S');RemoteControl_Task();tick+=100;
 htim3.counter=10;htim4.counter=10;Feed('R');RemoteControl_Task();assert(l==0&&r==0&&remote_control.pid_active);
 /* Right turn crosses the 16-bit counter wrap. */
 htim3.counter=(uint16_t)(10-177);htim4.counter=(uint16_t)(10-177);
 RemoteControl_WatchdogTick();assert(remote_control.command=='S');RemoteControl_Task();assert(l==0&&r==0);
 Feed('S');RemoteControl_Task();tick+=100;Feed('R');RemoteControl_Task();
 for(int i=0;i<70;++i){tick+=10;Feed('R');RemoteControl_Task();assert(remote_control.command=='R');}
 tick+=60;Feed('R');RemoteControl_WatchdogTick();assert(remote_control.command=='S');RemoteControl_Task();assert(l==0&&r==0);
 Feed('S');RemoteControl_Task();tick+=100;Feed('R');RemoteControl_Task();
 Feed('S');RemoteControl_Task();tick+=100;Feed('F');RemoteControl_Task();
 block_report=1;tick+=800;Feed('F');RemoteControl_Task();assert(remote_control.pid_fault==1&&mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 block_report=0;RemoteControl_Task();assert(l==0&&r==0);
 /* Physical yaw stops a turn even if encoder counts under-report motion. */
 Feed('S');RemoteControl_Task();tick+=100;Feed('L');RemoteControl_Task();
 gyro_rate=100;
 for(int i=0;i<30;++i){tick+=10;Feed('L');RemoteControl_Task();}
 assert(remote_control.command=='L');
 tick+=10;RemoteControl_Task();assert(remote_control.command=='S'&&l==0&&r==0);
 assert(remote_control.turn_deg>=30&&remote_control.encoder_turn_deg==0);
 gyro_rate=0;Feed('S');RemoteControl_Task();tick+=100;
 gyro_status=HAL_ERROR;Feed('R');RemoteControl_Task();assert(l==0&&r==0&&remote_control.command=='S');
 gyro_status=HAL_OK;Feed('S');RemoteControl_Task();tick+=100;
 /* Reverse: left wheel travels farther; slow LEFT, preserve RIGHT duty. */
 Feed('B');RemoteControl_Task();
 htim3.counter+=12;htim4.counter-=3;tick+=20;RemoteControl_Task();
 assert(remote_control.straight_skew_mm>0&&remote_control.left_mm_s>remote_control.right_mm_s&&l>=r&&r<=0);
 Feed('S');RemoteControl_Task();tick+=100;
 /* Forward: right wheel travels farther; slow RIGHT. */
 Feed('F');RemoteControl_Task();
 htim3.counter-=3;htim4.counter+=12;tick+=20;RemoteControl_Task();
 assert(remote_control.straight_skew_mm<0&&remote_control.right_mm_s>remote_control.left_mm_s&&l>=r&&l>=0);
 Feed('S');RemoteControl_Task();tick+=100;
 tick+=100;Feed('F');RemoteControl_Task();assert(remote_control.pid_active);HAL_UART_ErrorCallback(&huart1);assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));RemoteControl_Task();assert(l==0&&r==0);
 Feed('N');RemoteControl_Task();assert(remote_control.mode==1 && l==0 && r==0);
 for(int i=0;i<31;++i){tick+=100;Feed('N');RemoteControl_Task();}
 Feed('F');assert(remote_control.command=='S'); /* manual cannot override auto */
 Feed('M');RemoteControl_Task();assert(remote_control.mode==0 && l==0 && r==0);
 Feed('N');RemoteControl_Task();
 for(int i=0;i<30;++i){tick+=100;Feed('N');RemoteControl_Task();}
 cancel_read=1;RemoteControl_Task();
 assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16) && l==0 && r==0);
 RemoteControl_Task();assert(remote_control.mode==0);
 Feed('N');RemoteControl_Task();tick+=500;RemoteControl_WatchdogTick();
 assert(remote_control.timed_out && mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 RemoteControl_Task();assert(remote_control.mode==0 && l==0);
 vl53_test[1].ready=0;Feed('N');RemoteControl_Task();assert(avoid_test.error==2 && l==0);
 Feed('N');RemoteControl_Task();assert(avoid_test.error==2 && l==0);
 Feed('S');RemoteControl_Task();
 Feed('P');RemoteControl_Task();assert(remote_control.mode==2&&nav_enabled&&nav_prepared==1);
 Feed('P');RemoteControl_Task();assert(nav_prepared==1);
 nav_fake_motion=1;tick+=800;Feed('P');RemoteControl_Task();assert(l==7&&r==7&&nav_report_stops==0);nav_fake_motion=0;
 Feed('S');assert(!nav_enabled);RemoteControl_Task();assert(remote_control.mode==0);
 Feed('P');RemoteControl_Task();tick+=500;RemoteControl_WatchdogTick();assert(!nav_enabled);RemoteControl_Task();assert(remote_control.mode==0);
 for(int t=0;t<3;++t){
  int before=motion_prepared;Feed((char)('I'+t));RemoteControl_Task();
  assert(remote_control.mode==3&&motion_enabled&&motion_trial==t&&motion_prepared==before+1);
  Feed((char)('I'+t));RemoteControl_Task();assert(motion_prepared==before+1);
  Feed('S');assert(!motion_enabled);RemoteControl_Task();assert(remote_control.mode==0);
 }
 Feed('I');RemoteControl_Task();tick+=500;RemoteControl_WatchdogTick();assert(!motion_enabled);RemoteControl_Task();assert(remote_control.mode==0);
 /* Configuration is atomic, bounded, does not arm or extend motion lease. */
 assert(remote_control.limit_seq==0&&remote_control.limit_curve>=30);
 {uint8_t duty_before=remote_control.duty;uint32_t motion_rx=remote_control.received;
 Tune("^7,150,600;");assert(remote_control.limit_seq==7&&remote_control.limit_curve==150&&remote_control.limit_accel==600);
 Tune("^8,501,600;");Tune("^9,150,49;");Tune("^10,150;");Tune("^11,150,600,1;");Tune("^0,150,600;");assert(remote_control.limit_seq==7);
 assert(remote_control.duty==duty_before&&remote_control.received==motion_rx&&remote_control.pid_seq==0&&remote_control.command=='S');}
 Tune("@42,80,200,5,90,250,6,35;");assert(remote_control.pid_seq==0);
 RemoteControl_Task();assert(remote_control.pid_seq==42&&remote_control.target_mm_s==35);
 assert(remote_control.pid_gains[3]==90000&&l==0&&r==0);
 Tune("@43,80,200,5,90,250,101,35;");RemoteControl_Task();assert(remote_control.pid_seq==42);
 Tune("@44,80,200,5,90,250,6,35,0;");RemoteControl_Task();assert(remote_control.pid_seq==42);
 Tune("@45,80,200,");tick+=201;Tune("5,90,250,6,35;");RemoteControl_Task();assert(remote_control.pid_seq==42);
 Tune("@46,80,200,S");RemoteControl_Task();assert(remote_control.command=='S');
 Tune("@47,9999999,0,0,0,0,0,35;");RemoteControl_Task();assert(remote_control.pid_seq==42);
 tick+=100;Feed('F');RemoteControl_Task();
 for(unsigned i=0;i<REMOTE_STARTUP_TIMEOUT_MS/20;i++){tick+=20;Feed('F');RemoteControl_Task();}
 assert(remote_control.pid_fault==3&&l==0&&r==0);
 Feed('F');RemoteControl_Task();assert(l==0&&r==0);Feed('S');RemoteControl_Task();
 tick+=100;Feed('B');RemoteControl_Task();
 htim3.counter+=250;tick+=20;RemoteControl_Task();assert(remote_control.pid_fault==2&&l==0&&r==0);
 Feed('S');RemoteControl_Task();
 tick+=100;Feed('F');RemoteControl_Task();
 for(int i=0;i<24;i++){
  tick+=20;htim3.counter-=2;htim4.counter+=2;
  Tune("@48,80,200,0,85,220,0,30;");RemoteControl_Task();
  assert(remote_control.command=='F'&&remote_control.pid_seq==48);
 }
 tick+=20;Tune("@49,80,200,0,85,220,0,30;");RemoteControl_Task();
 assert(remote_control.command=='S'&&remote_control.timed_out&&l==0&&r==0);
 Feed('S');RemoteControl_Task();tick+=100;Feed('F');RemoteControl_Task();assert(remote_control.pid_active);
 Feed('N');assert(!remote_control.pid_active);RemoteControl_Task();Feed('S');RemoteControl_Task();
 RemoteControl_Init();
 for(int i=0;i<5;++i){
  tick+=100;Feed('F');RemoteControl_Task();
  htim3.counter-=10;htim4.counter+=8;tick+=20;RemoteControl_Task();
  Feed('S');RemoteControl_Task();
 }
 int32_t record[13];unsigned seen=0;
 for(int i=0;i<5;++i){assert(RemoteControl_RunRecord(record));seen|=1U<<(record[0]-1);
  assert(record[2]==20&&record[4]==1&&record[5]==-10&&record[6]==8&&record[7]>0&&record[8]>0);}
 assert(seen==31);
 tick+=100;Feed('F');RemoteControl_Task();htim3.counter-=250;tick+=20;RemoteControl_Task();
 Feed('S');RemoteControl_Task(); /* Release must not erase the fault in history. */
 int found=0;for(int i=0;i<6;++i){RemoteControl_RunRecord(record);if(record[0]==6){assert(record[4]==5);found=1;}}assert(found);
 RemoteControl_Init();tick+=100;Feed('T');RemoteControl_Task();assert(remote_control.trial_state==1);
 for(int i=0;i<400&&remote_control.trial_state==1;i++){
  tick+=20;htim3.counter-=4;htim4.counter+=4;Feed('T');RemoteControl_Task();
 }
 assert(remote_control.trial_state==2&&remote_control.trial_reason==9&&l==0&&r==0);
 assert(brakes>0&&mock_gpio_b.BSRR==GPIO_PIN_0);
 assert(hold_calls>0);
 assert((remote_control.trial_left_mm+remote_control.trial_right_mm)*.5f>=198);
 assert((remote_control.trial_left_mm+remote_control.trial_right_mm)*.5f<202);
 tick+=300;RemoteControl_WatchdogTick();RemoteControl_Task();
 assert(RemoteControl_RunRecord(record)&&record[4]==9);
 for(int i=0;i<10;i++){tick+=100;Feed('T');RemoteControl_Task();assert(l==0&&r==0&&remote_control.trial_state==2);}
 Feed('S');RemoteControl_Task();tick+=100;Feed('T');RemoteControl_Task();Feed('S');RemoteControl_Task();
 assert(remote_control.trial_state==3&&remote_control.trial_reason==1);
 tick+=100;Feed('T');RemoteControl_Task();
 for(int i=0;i<25;i++){tick+=20;htim3.counter-=1;htim4.counter+=1;RemoteControl_Task();}
 assert(remote_control.trial_state==4&&remote_control.trial_reason==3&&l==0&&r==0);
 Feed('S');RemoteControl_Task();tick+=100;Feed('T');RemoteControl_Task();
 for(int i=0;i<1500&&remote_control.trial_state==1;i++){
  tick+=20;htim3.counter-=1;htim4.counter+=1;Feed('T');RemoteControl_Task();
 }
 assert(remote_control.trial_state==4&&remote_control.trial_reason==10&&l==0&&r==0);
 RemoteControl_Init();tick+=100;Feed('Q');RemoteControl_Task();assert(motor_ident.state==1);
 for(unsigned i=0;i<200;i++){
  /* 1800 counts per wheel exceeds 20 cm: identification must still finish. */
  int u=l>0?9:0;htim3.counter=(uint16_t)(htim3.counter-u);htim4.counter=(uint16_t)(htim4.counter+u);
  tick+=20;Feed('Q');RemoteControl_Task();
 }
 assert(motor_ident.state==2&&motor_ident.reason==0&&motor_ident.count==200&&l==0&&r==0);
 assert(motor_ident_samples[0].pwm_u6==2000&&motor_ident_samples[39].pwm_u6==2000);
 assert(motor_ident_samples[40].pwm_u6==4000&&motor_ident_samples[80].pwm_u6==3000);
 assert(motor_ident_samples[120].pwm_u6==5000&&motor_ident_samples[160].pwm_u6==2500);
 assert(motor_ident_samples[199].pwm_u6==2500);
 unsigned energized=0;for(unsigned i=0;i<200;i++)if(motor_ident_samples[i].pwm_u6)++energized;
 assert(energized==200);
 for(unsigned i=0;i<200;i++)assert(motor_ident_samples[i].dt_ms==20);
 Feed('Q');RemoteControl_Task();assert(motor_ident.count==200&&l==0&&r==0);
 RemoteControl_Init();tick+=100;Feed('Q');RemoteControl_Task();tick+=100;RemoteControl_WatchdogTick();
 assert(motor_ident.state==2&&motor_ident.reason==4);
 RemoteControl_Init();tick+=100;Feed('Q');RemoteControl_Task();
 for(int i=0;i<25;i++){tick+=20;RemoteControl_Task();}
 assert(motor_ident.state==2&&motor_ident.reason==3);
 RemoteControl_Init();tick+=100;Feed('Q');RemoteControl_Task();Feed('S');RemoteControl_Task();
 assert(motor_ident.state==2&&motor_ident.reason==1&&l==0&&r==0);
 RemoteControl_Init();tick+=100;Feed('Q');RemoteControl_Task();htim3.counter-=200;htim4.counter+=200;tick+=20;Feed('Q');RemoteControl_Task();
 assert(motor_ident.state==2&&motor_ident.reason==8&&motor_ident.speed_warnings==1&&l==0&&r==0);
 assert(motor_ident_diag[0]==20&&motor_ident_diag[1]==-200&&motor_ident_diag[2]==200);
 RemoteControl_Init();tick+=100;Feed('Q');RemoteControl_Task();
 htim3.counter-=201;htim4.counter+=201;tick+=20;Feed('Q');RemoteControl_Task();
 assert(motor_ident.state==2&&motor_ident.reason==6&&l==0&&r==0);
 RemoteControl_Init();tick+=100;Feed('Q');RemoteControl_Task();
 for(unsigned i=0;i<200;i++){
  htim3.counter-=4;htim4.counter+=4;tick+=20;Feed('Q');RemoteControl_Task();
 }
 assert(motor_ident.state==2&&motor_ident.reason==0&&motor_ident.count==200);
 assert(motor_ident.speed_warnings==0&&l==0&&r==0);
 Tune("~51,13,221,0,17,230,0,30;");RemoteControl_Task();
 assert(remote_control.pid_seq==51&&remote_control.pid_gains[0]==13&&remote_control.pid_gains[1]==221);
 Tune("~52,2000001,1,0,1,1,0,30;");RemoteControl_Task();assert(remote_control.pid_seq==51);
 Tune("~53,2000000,5000000,100000,2000000,5000000,100000,30;");RemoteControl_Task();assert(remote_control.pid_seq==53);
 Tune("~54,10000000,1,0,1,1,0,30;");RemoteControl_Task();assert(remote_control.pid_seq==53);
 Tune("~55,200000,200000,0,200000,200000,0,300;");RemoteControl_Task();
 assert(remote_control.pid_seq==55&&remote_control.target_mm_s==300);
 Tune("~56,200000,200000,0,200000,200000,0,65536;");RemoteControl_Task();
 assert(remote_control.pid_seq==55&&remote_control.target_mm_s==300);
 RemoteControl_Init();tick+=100;Feed('F');RemoteControl_Task();
 tick+=20;RemoteControl_Task();assert(l>0&&r>0);
 htim3.counter-=30;tick+=20;RemoteControl_Task();
 assert(remote_control.pid_fault==0&&remote_control.command=='F'&&l==0&&r>0);
 assert(remote_control.speed_guard_action==1&&remote_control.speed_cuts==1);
 int32_t trace[19];assert(RemoteControl_GuardTrace(trace));
 assert(trace[0]==1&&trace[2]==20&&trace[3]==-30&&trace[4]==0&&trace[7]==800);
 assert(trace[5]>0&&trace[6]>0&&trace[10]>0&&trace[11]>0);
 RemoteControl_GuardTraceSent();assert(!RemoteControl_GuardTrace(trace));
 tick+=20;RemoteControl_Task();assert(remote_control.pid_fault==0&&remote_control.pid_active);
 for(int i=0;i<10&&!remote_control.pid_fault;i++){
  htim3.counter-=30;htim4.counter+=30;tick+=20;Feed('F');RemoteControl_Task();
 }
 assert(remote_control.pid_fault==0&&remote_control.command=='F'&&remote_control.pid_active);
 Feed('S');RemoteControl_Task();assert(l==0&&r==0);
 RemoteControl_Init();tick+=100;Feed('F');RemoteControl_Task();
 htim3.counter-=60;htim4.counter+=60;tick+=20;RemoteControl_Task();
 assert(remote_control.pid_fault==0&&remote_control.pid_active&&remote_control.speed_guard_action==1);
 Feed('S');RemoteControl_Task();tick+=100;Feed('T');RemoteControl_Task();
 for(int i=0;i<100&&remote_control.trial_state==1;i++){
  htim3.counter-=80;htim4.counter+=80;tick+=20;Feed('T');RemoteControl_Task();
 }
 assert(remote_control.trial_state==2&&remote_control.trial_reason==9&&remote_control.pid_fault==0);
 assert(l==0&&r==0);
 RemoteControl_Init();Tune("~60,0,1000,0,0,1000,0,30;");RemoteControl_Task();
 tick+=100;Feed('F');RemoteControl_Task();
 for(int i=0;i<5;++i){tick+=20;Feed('F');RemoteControl_Task();}
 float before_speed_edit=l;assert(before_speed_edit>0);
 Tune("~61,0,1000,0,0,1000,0,40;");RemoteControl_Task();
 tick+=20;Feed('F');RemoteControl_Task();
 assert(remote_control.target_mm_s==40&&l>before_speed_edit);
 Feed('S');RemoteControl_Task();
 /* Both 16-bit encoder counters wrap. */
 RemoteControl_Init();htim3.counter=5;htim4.counter=65530;
 tick+=100;Feed('T');RemoteControl_Task();unsigned brakes_before=brakes;
 for(int i=0;i<1000&&remote_control.trial_state==1;++i){
  htim3.counter-=2;htim4.counter+=2;++tick;
  if(i%100==0)Feed('T');
  RemoteControl_WatchdogTick();
  if(i%20==0&&remote_control.trial_state==1)RemoteControl_Task();
 }
 assert(remote_control.trial_state==2&&brakes==brakes_before+1);
 float endpoint=(remote_control.trial_left_mm+remote_control.trial_right_mm)*.5f;
 assert(endpoint>=188&&endpoint<189); /* Lead is about 12 mm at 263 mm/s. */
 int32_t brake_left=-(int32_t)(uint16_t)(5-htim3.counter);
 int32_t brake_right=(uint16_t)(htim4.counter-65530);
 Feed('S');assert(mock_gpio_b.BSRR==GPIO_PIN_0); /* Browser completion ACK. */
 htim3.counter-=15;htim4.counter+=15;++tick;RemoteControl_WatchdogTick();
 assert((remote_control.trial_left_mm+remote_control.trial_right_mm)*.5f>endpoint+1.85f);
 RemoteControl_Task();assert(mock_gpio_b.BSRR==GPIO_PIN_0);
 assert(!RemoteControl_RunRecord(record)); /* No premature endpoint row. */
 tick+=300;RemoteControl_WatchdogTick();RemoteControl_Task();
 assert(mock_gpio_b.BSRR==(GPIO_PIN_0<<16));
 assert(RemoteControl_RunRecord(record)&&record[4]==9);
 assert(record[5]==brake_left-15&&record[6]==brake_right+15);
 RemoteControl_Init();tick+=100;Feed('T');RemoteControl_Task();
 htim3.counter-=3000;htim4.counter+=3000;++tick;RemoteControl_WatchdogTick();
 assert(remote_control.pid_fault==2&&remote_control.trial_state==4&&remote_control.trial_reason==5);
 for(unsigned i=0;i<3;++i){
  RemoteControl_Init();float end=SimulatedDistanceTrial((float[]){50,300,900}[i],.045f);
  printf("Brake model: %.0f mm/s -> %.2f mm final\n",(double[]){50,300,900}[i],end);
  assert(fabsf(end-200)<3);
 }
 RemoteControl_Init();float first_error=0,last_error=0;
 for(unsigned i=0;i<5;++i){
  float end=SimulatedDistanceTrial(900,.060f);
  if(i==0){first_error=fabsf(end-200);}
  last_error=fabsf(end-200);
 }
 assert(first_error>8&&last_error<3);
 for(unsigned i=0;i<2;++i){
  RemoteControl_Init();char command=i?'V':'U';float target=i?500:300;
  float end=SimulatedTrialAtDistance(900,.045f,command);
  assert(remote_control.trial_target_mm==(unsigned)target&&fabsf(end-target)<3);
  assert(RemoteControl_RunRecord(record)&&record[3]==command);
  printf("Distance trial: %.0f mm -> %.2f mm final\n",(double)target,end);
 }
 RemoteControl_Init();Tune("~80,0,1000,0,0,1000,0,10;");RemoteControl_Task();
 assert(fabsf(SimulatedTrialAtDistance(10,.045f,'V')-500)<3);
 RemoteControl_Init();tick+=100;Feed('U');RemoteControl_Task();
 assert(remote_control.trial_target_mm==300);
 Feed('V');assert(remote_control.trial_target_mm==300); /* Heartbeat cannot switch a running trial. */
 Feed('S');RemoteControl_Task();
}
