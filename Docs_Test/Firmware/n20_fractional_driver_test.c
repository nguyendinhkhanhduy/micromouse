#include <assert.h>
#include <stdio.h>
#include "n20_test.h"
MockGPIO mock_a,mock_b;MockRCC mock_rcc;
static MockTIM t1,t2,t3,t4;
static uint8_t fail_config;
static uint32_t clock_left=16000000,clock_right=16000000;
TIM_HandleTypeDef htim1={&t1},htim2={&t2},htim3={&t3},htim4={&t4};
uint32_t HAL_GetTick(void){return 0;}
void HAL_Delay(uint32_t ms){(void)ms;assert(!(mock_b.bits&GPIO_PIN_0));}
uint32_t HAL_RCC_GetPCLK2Freq(void){return clock_left;}
uint32_t HAL_RCC_GetPCLK1Freq(void){return clock_right;}
void HAL_GPIO_WritePin(MockGPIO *g,uint32_t pin,uint32_t state){if(state){g->bits|=pin;++g->set_calls;}else g->bits&=~pin;g->ODR=g->bits;g->IDR=(g->IDR&~pin)|(g->bits&pin);}
void HAL_GPIO_Init(MockGPIO *g,GPIO_InitTypeDef *i){
 for(unsigned p=0;p<16;++p)if(i->Pin&(1U<<p)){
  g->MODER=(g->MODER&~(3U<<(2*p)))|(i->Mode<<(2*p));
  if(i->Mode==GPIO_MODE_AF_PP){unsigned index=p/8,shift=(p%8)*4;
   g->AFR[index]=(g->AFR[index]&~(15U<<shift))|(i->Alternate<<shift);}
 }
}
void MockTIM1Reset(void){assert(!(mock_b.bits&GPIO_PIN_0));t1=(MockTIM){0};}
HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *t){assert(t==&htim1);return HAL_OK;}
void HAL_NVIC_SetPriority(int irq,int p,int sub){assert(irq==TIM1_UP_TIM10_IRQn&&p==6&&sub==0);}
void HAL_NVIC_EnableIRQ(int irq){assert(irq==TIM1_UP_TIM10_IRQn);}
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *t,TIM_OC_InitTypeDef *p,uint32_t c){
 if(fail_config)return HAL_ERROR;
 if(c==TIM_CHANNEL_1)t->Instance->CCER&=~TIM_CCER_CC1P;
 if(c==TIM_CHANNEL_3){if(p->OCNPolarity==TIM_OCNPOLARITY_LOW)t->Instance->CCER|=TIM_CCER_CC3NP;else t->Instance->CCER&=~TIM_CCER_CC3NP;}
 return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,uint32_t c){assert((t==&htim1&&c==TIM_CHANNEL_1)||(t==&htim2&&c==TIM_CHANNEL_3));t->Instance->CR1|=1;return HAL_OK;}
HAL_StatusTypeDef HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef *t,uint32_t c){(void)t;(void)c;assert(0);return HAL_ERROR;}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t,uint32_t c){(void)t;(void)c;return HAL_OK;}
static void cycle(void){t1.SR|=TIM_FLAG_UPDATE;N20_PWMUpdateIRQ();}
int main(void){
 N20_Test_Init();assert(n20_test.ready&&t1.ARR==799);
 mock_a.MODER=(2U<<16)|0x55U;mock_b.MODER=2U<<20;
 mock_a.AFR[1]=1;mock_b.AFR[1]=1U<<8;
 N20_SetDriveClosedLoop(5,40);
 for(unsigned i=0;i<20;++i){cycle();assert(t1.CCR1==40&&t2.CCR3==320);}
 N20PWMReport unequal=N20_PWMReport();
 assert(unequal.clock_hz==16000000&&unequal.average_left_u6==5000000&&unequal.average_right_u6==40000000);
 N20_Test_Stop();
 N20_SetDriveClosedLoop(100,100);
 for(unsigned i=0;i<20;++i){cycle();assert(t1.CCR1==800&&t2.CCR3==800);}
 N20PWMReport full=N20_PWMReport();
 assert(full.average_left_u6==100000000&&full.average_right_u6==100000000);
 N20_Test_Stop();
 /* Repeated captures must not inherit fractional phase or previous duty. */
 for(int run=0;run<2;++run){
  N20_SetDriveClosedLoop(.002f,.002f);
  for(int i=0;i<400;++i){cycle();assert(t1.CCR1==0&&t2.CCR3==0);}
  for(int i=0;i<500;++i)cycle();
  assert(N20_PWMReport().average_left_u6>0);
  N20_Test_Stop();assert(t1.CCR1==0&&t2.CCR3==0);
 }
 N20_SetDriveClosedLoop(.0033f,.0048f);assert(t1.DIER&TIM_IT_UPDATE);
 for(int i=0;i<32768;i++){cycle();assert(t1.CCR1==0||t1.CCR1>=8);assert(t2.CCR3==0||t2.CCR3>=8);}
 N20PWMReport peek=N20_PWMReportPeek();assert(peek.samples==32768);
 assert(N20_PWMReportPeek().samples==32768);
 N20PWMReport report=N20_PWMReport();assert(report.fractional&&report.period==800);
 assert(report.samples==peek.samples&&report.average_left_u6==peek.average_left_u6);
 assert(N20_PWMReportPeek().samples==0);
 assert(report.average_left_u6>3260&&report.average_left_u6<3340);
 assert(report.average_right_u6>4750&&report.average_right_u6<4850);
 /* A watchdog's direct STBY reset must not be undone by PWM interrupts. */
 mock_b.BSRR=GPIO_PIN_0<<16U;mock_b.bits&=~GPIO_PIN_0;
 unsigned calls=mock_b.set_calls;for(int i=0;i<100;i++)cycle();
 assert(mock_b.set_calls==calls&&!(mock_b.bits&GPIO_PIN_0));
 N20_Test_Stop();assert(!(t1.DIER&TIM_IT_UPDATE)&&t1.CCR1==0&&t2.CCR3==0);
 for(int i=0;i<100;i++)cycle();
 assert(t1.CCR1==0&&t2.CCR3==0);
 N20_SetDriveClosedLoop(.0033f,.0048f);N20_SetDriveClosedLoop(0,.0048f);
 uint32_t right=0;for(int i=0;i<4096;i++){cycle();assert(t1.CCR1==0);right+=t2.CCR3;}assert(right>0);
 N20_SetDriveClosedLoop(-.0033f,-.0048f);assert((mock_a.bits&15U)==(GPIO_PIN_1|GPIO_PIN_3));
 N20_SetDriveFine(1,1);assert(!(t1.DIER&TIM_IT_UPDATE)&&t1.CCR1==1&&t2.CCR3==1);
 N20_SetDriveClosedLoopHold(.0033f,.0048f);
 unsigned direction_sets=mock_a.set_calls;
 for(int i=0;i<10;++i){
  N20_SetDriveClosedLoopHold(0,0);
  assert((mock_a.bits&15U)==(GPIO_PIN_0|GPIO_PIN_2));
  N20PWMReport zero=N20_PWMReportPeek();
  assert(zero.gpio_modes==10&&zero.gpio_alts==17&&zero.gpio_levels==0);
  assert(zero.dir_levels==0x5555U);
  assert(n20_test.running&&(mock_b.bits&GPIO_PIN_0)&&(t1.DIER&TIM_IT_UPDATE));
  for(int k=0;k<400;++k){cycle();assert(t1.CCR1==0&&t2.CCR3==0);}
  N20_SetDriveClosedLoopHold(.0033f,.0048f);
  assert((mock_a.bits&15U)==(GPIO_PIN_0|GPIO_PIN_2));
 }
 assert(mock_a.set_calls==direction_sets); /* No periodic IN brake/release while logging. */
 N20_SetDriveClosedLoopHold(0,.0048f);
 assert((mock_a.bits&15U)==(GPIO_PIN_0|GPIO_PIN_2));
 N20_SetDriveClosedLoopHold(.0033f,0);
 assert((mock_a.bits&15U)==(GPIO_PIN_0|GPIO_PIN_2));
 N20_Test_Stop();assert(!n20_test.running&&!(mock_b.bits&GPIO_PIN_0));
 N20_SetDriveClosedLoopHold(0,0);assert(!n20_test.running&&!(t1.DIER&TIM_IT_UPDATE));
 N20_SetDriveClosedLoop(.1f,.1f);N20_Brake();
 assert((mock_a.bits&15U)==15U&&(mock_b.bits&GPIO_PIN_0));
 assert(!(t1.DIER&TIM_IT_UPDATE)&&t1.CCR1==0&&t2.CCR3==0);
 for(int i=0;i<400;++i){cycle();}
 assert((mock_a.bits&15U)==15U);
 N20_Test_Stop();assert(!(mock_b.bits&GPIO_PIN_0));
 /* Legacy continuous-drive startup does not gate motion on GPIO readback. */
 mock_a.IDR|=GPIO_PIN_8;mock_b.IDR|=GPIO_PIN_1;N20_Test_Init();
 assert(n20_test.ready&&!(mock_b.bits&GPIO_PIN_0));
 fail_config=1;N20_Test_Init();
 assert(!n20_test.ready&&n20_test.status==HAL_ERROR&&!(mock_b.bits&GPIO_PIN_0));
 N20_SetDriveClosedLoop(1,1);assert(!(mock_b.bits&GPIO_PIN_0));
 fail_config=0;N20_Test_Init();assert(n20_test.ready);
 clock_right=32000000;N20_Test_Init();assert(t2.ARR==1599);
 N20_SetDriveClosedLoop(5,40);
 for(unsigned i=0;i<20;++i){cycle();assert(t1.CCR1==40&&t2.CCR3==640);}
 N20PWMReport split=N20_PWMReport();
 assert(split.right_clock_hz==32000000&&split.right_period==1600);
 assert(split.average_left_u6==5000000&&split.average_right_u6==40000000);
 N20_Test_Stop();assert(t1.CCR1==0&&t2.CCR3==0);
 clock_right=16000000;mock_rcc.CFGR=RCC_CFGR_PPRE1;N20_Test_Init();
 assert(t1.ARR==799&&t2.ARR==1599);
 t1.CCR3=123;N20_SetDriveClosedLoop(5,40);
 for(unsigned i=0;i<20;++i){cycle();assert(t1.CCR1==40&&t2.CCR3==640&&t1.CCR3==123);}
 split=N20_PWMReport();assert(split.right_clock_hz==32000000&&split.average_right_u6==40000000);
 N20_Test_Stop();assert(t1.CCR3==123); /* The old TIM1 CH3 path is unused. */
 puts("PASS: independent TIM1/TIM2 clocks, channels, percentages and STOP.");
 unsigned bridge_enables=mock_b.set_calls;
 N20_PWMProbe_Init();assert(n20_pwm_probe.ready);
 assert(!(mock_b.bits&GPIO_PIN_0)&&(mock_a.bits&15U)==0&&!(t1.DIER&TIM_IT_UPDATE));
 assert(t1.CCR1==400&&t2.CCR3==800);
 assert(n20_pwm_probe.left_high_ns==25000&&n20_pwm_probe.right_high_ns==25000);
 for(unsigned i=0;i<2000;++i){N20_PWMProbe_Task();cycle();assert(t1.CCR1==400&&t2.CCR3==800);}
 t1.EGR=t2.EGR=0;
 n20_pwm_probe.left_duty10=50;n20_pwm_probe.right_duty10=250;N20_PWMProbe_Task();
 assert(t1.EGR==0&&t2.EGR==0); /* Duty changes do not force timer updates. */
 assert(t1.CCR1==40&&t2.CCR3==400);
 assert(n20_pwm_probe.left_high_ns==2500&&n20_pwm_probe.right_high_ns==12500);
 n20_pwm_probe.left_duty10=0;n20_pwm_probe.right_duty10=1000;N20_PWMProbe_Task();
 assert(t1.EGR==0&&t2.EGR==0);
 assert(t1.CCR1==0&&t2.CCR3==1600&&mock_b.set_calls==bridge_enables);
 assert(!n20_test.running&&!(mock_b.bits&GPIO_PIN_0)&&(mock_a.bits&15U)==0);
 puts("PASS: fixed 0/5/25/50/100% probe, no fractional updates, STBY/IN remain LOW.");
 /* 84 MHz SYSCLK: APB2 /1 = 84 MHz, APB1 /2 = 42 MHz (timer clock x2 = 84 MHz): 20 kHz => ARR 4199. */
 clock_left=84000000;clock_right=42000000;mock_rcc.CFGR=RCC_CFGR_PPRE1;N20_Test_Init();
 assert(t1.ARR==4199&&t2.ARR==4199);{N20PWMReport r=N20_PWMReport();assert(r.period==4200&&r.right_period==4200&&r.clock_hz==84000000&&r.right_clock_hz==84000000);}
 clock_left=16000000;
 clock_right=16000000;mock_rcc.CFGR=0;N20_PWMProbe_Init();
 for(unsigned i=0;i<3;++i){
  unsigned setting=(unsigned[]){0,500,1000}[i],expected=(unsigned[]){0,400,800}[i];
  n20_pwm_probe.left_duty10=setting;n20_pwm_probe.right_duty10=setting;N20_PWMProbe_Task();
  assert(t1.ARR==799&&t2.ARR==799&&t1.CCR1==expected&&t2.CCR3==expected);
  assert(!(mock_b.bits&GPIO_PIN_0)&&(mock_a.bits&15U)==0&&!(t1.DIER&TIM_IT_UPDATE));
 }
 puts("PASS: duty10 0/500/1000 maps to raw CCR 0/400/800 on both 16 MHz timers.");
 puts("PASS: continuous PWM without periodic IN braking, STOP, endpoint brake, watchdog, reversal and HAL init failure.");
}
