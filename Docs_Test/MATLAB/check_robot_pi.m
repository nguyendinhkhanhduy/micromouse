function summary=check_robot_pi(result,periods)
% CHECK_ROBOT_PI Simulate the identified plant with firmware constraints.
if nargin<2
    if isfield(result,'pwmPeriod')&&isfinite(result.pwmPeriod)
        periods=result.pwmPeriod;
    else
        periods=[800 4200];
        warning('MotorTune:AssumedPeriods','No actual timer period in the old file. Checking assumed periods 800 and 4200; confirm the period shown by new firmware.');
    end
end
assert(all(periods>=1&periods<=65536&periods==floor(periods)),'Invalid timer period.');
Ts=.02;h=1/20000;cycles=round(6/h);controlCycles=round(Ts/h);
names={'Left','Right'};report={};
for period=periods(:)'
 for wheel=1:2
    K=result.models{wheel}.K;tau=result.models{wheel}.tau;
    kp=result.gains.Kp(wheel);ki=result.gains.Ki(wheel);kd=result.gains.Kd(wheel);
    g=result.geometry;mmPerCount=pi*(g(1)/1000)/(g(1+wheel)/1000);
    delayCycles=round(result.models{wheel}.delaySamples*Ts/h);
    delayed=zeros(max(1,delayCycles),1);delayIndex=1;
    velocity=0;position=0;lastEncoder=0;filtered=0;target=0;
    integral=0;previousSpeed=0;derivative=0;output=0;
    phase=0;q=0;compare=0;firstMillimetre=NaN;
    minimumCompare=ceil(period*.01); % 500 ns minimum at a 20 kHz carrier.
    progress=0;progressTime=0;fault=0;peak=0;sumVelocity=0;meanCount=0;highTime=0;
    trace=nan(round(cycles/controlCycles),4);traceIndex=0;
    a=exp(-h/tau);
    for k=1:cycles
        time=(k-1)*h;
        if mod(k-1,controlCycles)==0&&k>1
            encoder=floor(position/mmPerCount)*mmPerCount;
            rawSpeed=(encoder-lastEncoder)/Ts;lastEncoder=encoder;
            filtered=filtered+.35*(rawSpeed-filtered);
            target=min(30,target+60*Ts);
            error=target-filtered;
            derivative=derivative+.25*((filtered-previousSpeed)/Ts-derivative);
            previousSpeed=filtered;
            candidate=min(10,max(0,integral+ki*error*Ts));
            raw=kp*error+candidate-kd*derivative;
            rise=min(10,output+20*Ts);
            if raw<=rise||error<0,integral=candidate;end
            output=min(rise,max(0,kp*error+integral-kd*derivative));
            if abs(filtered)>150,highTime=highTime+Ts;else,highTime=0;end
            if abs(rawSpeed)>350||highTime>=.06,fault=4;break;end
            if abs(rawSpeed)>150||abs(filtered)>150,integral=0;output=0;end
            q=round(period*output*4096/100);
            if encoder-progress>=1,progress=encoder;progressTime=time;end
            timeout=.7;if progress<1,timeout=1;end
            if time-progressTime>=timeout,fault=3;break;end
            traceIndex=traceIndex+1;trace(traceIndex,:)=[time,filtered,target,output];
        end
        % CCR preload applies one PWM cycle after the calculated value.
        input=100*compare/period;
        sumPhase=phase+q;
        compare=floor(sumPhase/4096);
        if compare<minimumCompare,compare=0;end
        compare=min(period,compare);phase=sumPhase-compare*4096;
        if delayCycles>0
            plantInput=delayed(delayIndex);delayed(delayIndex)=input;
            delayIndex=mod(delayIndex,delayCycles)+1;
        else,plantInput=input;
        end
        next=a*velocity+(1-a)*K*plantInput;
        position=position+(velocity+next)*h/2;velocity=next;
        peak=max(peak,velocity);
        if isnan(firstMillimetre)&&position>=1,firstMillimetre=time+h;end
        if time>=5,sumVelocity=sumVelocity+velocity;meanCount=meanCount+1;end
    end
    average=NaN;if meanCount>0,average=sumVelocity/meanCount;end
    passed=fault==0&&isfinite(average)&&abs(average-30)<=3;
    report(end+1,:)={names{wheel},period,firstMillimetre,average,peak,fault,passed}; %#ok<AGROW>
    figure('Name',sprintf('%s firmware model, period %d',names{wheel},period));
    tr=trace(1:traceIndex,:);
    subplot(2,1,1);plot(tr(:,1),tr(:,2:3));grid on;ylabel('mm/s');legend('Filtered speed','Target');
    title('Identified-plant model only; physical brake/friction not validated');
    subplot(2,1,2);plot(tr(:,1),tr(:,4));grid on;ylabel('Requested PWM (%)');xlabel('Time (s)');
 end
end
summary=cell2table(report,'VariableNames',{'Wheel','TimerPeriod','FirstMillimetre_s','MeanSpeed_mm_s','PeakSpeed_mm_s','Fault','ModelPass'});
disp(summary);
if any(~summary.ModelPass)
 warning('MotorTune:FirmwareModel','A firmware-constrained model failed startup or tracking. Do not treat linear pidtune plots as a validated controller.');
end
fprintf('Model check only. Verify actual timer duty, motor movement and safety on the physical car.\n');
end
