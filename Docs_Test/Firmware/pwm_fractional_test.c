#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "n20_duty.h"
#include "wheel_pid.h"

static void simulate(unsigned period,float modelK,float tau,float ki){
    const float h=.00005f,Ts=.02f,mmPerCount=.1308f;
    WheelPID pid={0};uint32_t phase=0,q=0;
    float speed=0,position=0,previous_position=0,filtered=0,target=0;
    float sum=0,peak=0,first_mm=-1;unsigned settled=0;
    for(unsigned k=0;k<160000;k++){
        if(k%400==0){
            float encoder=floorf(position/mmPerCount)*mmPerCount;
            filtered+=.35f*((encoder-previous_position)/Ts-filtered);previous_position=encoder;
            target=fminf(30,target+60*Ts);
            float duty=WheelPID_Step(&pid,target,filtered,Ts,0,ki,0,10);
            q=N20_CompareQ(period,duty);
        }
        unsigned minimum=(period+99U)/100U; /* 500 ns at 20 kHz carrier. */
        unsigned compare=N20_DitherPulseNext(q,&phase,minimum,period);assert(compare<=period);
        assert(compare==0||compare>=minimum);
        float u=100.0f*compare/period;
        float a=expf(-h/tau),next=a*speed+(1-a)*modelK*u;
        position+=(speed+next)*.5f*h;speed=next;
        if(first_mm<0&&position>=1)first_mm=(k+1)*h;
        if(speed>peak)peak=speed;
        if(k>=140000){sum+=speed;++settled;}
    }
    float mean=sum/settled;
    printf("period=%u Ki=%.6f: first 1mm %.3fs, settled %.2fmm/s, peak %.2fmm/s\n",period,ki,first_mm,mean,peak);
    assert(first_mm>0&&first_mm<1.0f);assert(fabsf(mean-30)<2);assert(peak<60);
}
int main(void){
    for(unsigned period=800;period<=4200;period+=3400){
        uint32_t q=N20_CompareQ(period,.0033f),phase=0;uint64_t sum=0;
        for(unsigned k=0;k<N20_PWM_Q_ONE;k++)sum+=N20_DitherNext(q,&phase);
        assert(sum==q);assert(phase==0); /* Exact fractional tick area. */
    }
    WheelPID frozen={.integral=.0001f,.output=.0001f};
    assert(WheelPID_Step(&frozen,30,400,.02f,0,.000223f,0,10)==0);
    assert(frozen.integral==0);
    /* The old 0.1% rounding cannot produce a pulse within the startup guard. */
    WheelPID old={0};float target=0;
    for(int i=0;i<50;i++){
        target=fminf(30,target+1.2f);
        assert(lroundf(WheelPID_Step(&old,target,0,.02f,0,.000223f,0,10)*10)==0);
    }
    simulate(800,9052,.06085f,.000223f);
    simulate(800,9458,.06378f,.000214f);
    simulate(4200,9052,.06085f,.000223f);
    puts("PASS: fractional area, I unwind, old rounding stall and modelled startup/settling.");
}
