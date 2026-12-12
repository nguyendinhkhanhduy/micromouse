function result = tune_robot_pi(filename, experimentId)
% TUNE_ROBOT_PI Fit each motor without System Identification Toolbox.
if nargin<1 || isempty(filename)
    [f,p]=uigetfile('*.jsonl');
    if isequal(f,0), result=[]; return; end
    filename=fullfile(p,f);
end
assert(exist('pid','file')~=0,'Control System Toolbox is required.');
lines=splitlines(string(fileread(filename))); chunks={}; ids=[];
for i=1:numel(lines)
    if strlength(strtrim(lines(i)))==0, continue; end
    try, frame=jsondecode(lines(i)); catch, continue; end
    if isfield(frame,'sysid')
        assert(~isfield(frame.sysid,'speed_test')||~frame.sysid.speed_test,'This is a 0-100%% speed-range test, not a 20 ms PI identification experiment.');
        chunks{end+1}=frame.sysid; %#ok<AGROW>
        ids(end+1)=double(frame.sysid.id); %#ok<AGROW>
    end
end
assert(~isempty(ids),'No 20 ms sysid data. The normal 250 ms PID log cannot replace this experiment.');
if nargin<2, experimentId=max(ids); end
chunks=chunks(ids==experimentId);
assert(~isempty(chunks),'Requested experiment was not found.');
total=double(chunks{1}.total); geom=double(chunks{1}.geom(:));
reasons={'complete','STOP/cancel','200 mm distance limit','Bluetooth lease timeout','sampling watchdog','initialization','encoder jump (legacy: direction/skew/speed)','UART error','speed >350 mm/s','wrong encoder direction','wheel distance skew >20 mm'};
reason=double(chunks{1}.reason);
label='unknown';if reason>=0&&reason<numel(reasons),label=reasons{reason+1};end
assert(total==200,'Experiment #%d stopped at %d/200 samples: reason %d (%s). Collect a valid experiment; do not remove this check.',experimentId,total,reason,label);
rows=nan(total,4); complete=false;
for i=1:numel(chunks)
    c=chunks{i};
    assert(c.total==total && isequal(double(c.geom(:)),geom),'Inconsistent experiment metadata.');
    assert(c.reason==0,'Experiment was aborted (reason %d); do not tune from it.',c.reason);
    r=double(c.rows); if isempty(r), continue; end
    assert(size(r,2)==4,'Invalid sample columns.');
    indices=double(c.offset)+(1:size(r,1));
    assert(all(indices>=1&indices<=total),'Invalid chunk offset.');
    old=rows(indices,:); existing=all(isfinite(old),2);
    assert(~any(any(old(existing,:)~=r(existing,:))),'Conflicting duplicate samples.');
    rows(indices,:)=r;
    complete=complete || c.state==3;
end
assert(complete && all(isfinite(rows(:))),'Missing samples. Wait for 200/200 in the web before exporting.');
dt=rows(:,1)/1000; u=rows(:,2)/10; % seconds, PWM percent (not fraction 0..1)
fractional=isfield(chunks{1},'pwm_scale')&&chunks{1}.pwm_scale==1000000;
if fractional
    for i=1:numel(chunks)
        assert(isfield(chunks{i},'pwm_scale')&&chunks{i}.pwm_scale==1000000&&...
            isfield(chunks{i},'pwm_mode')&&strcmp(chunks{i}.pwm_mode,'fractional_average'),'Inconsistent PWM format.');
    end
    u=rows(:,2)/1000000; % Timer compare average measured during each interval.
end
pwmPeriod=NaN;
if isfield(chunks{1},'pwm_period')
    pwmPeriod=double(chunks{1}.pwm_period);
    assert(pwmPeriod>=1&&pwmPeriod<=65536&&pwmPeriod==floor(pwmPeriod),'Invalid PWM timer period.');
    for i=1:numel(chunks)
        assert(isfield(chunks{i},'pwm_period')&&chunks{i}.pwm_period==pwmPeriod,'PWM period changed during identification.');
    end
    % These capture pulses use the legacy fixed-compare path.
    if ~fractional,u=round(pwmPeriod*rows(:,2)/1000)/pwmPeriod*100;end
else
    warning('MotorTune:UnknownPWM','Old capture has no timer period. Input is commanded PWM, not calibrated actual duty; verify with a new capture.');
end
assert(all(dt>=.020 & dt<=.030),'Invalid sampling intervals.');
if fractional
    assert(all(u>=0)&&nnz(u>0)>=100&&max(u)>min(u),'Need continuous multilevel PWM excitation.');
else
    assert(all(u>=0)&&nnz(diff([0;u>0])==1)>=4,'Need at least four separated positive PWM pulses.');
end
assert(all(geom(1:3)>0) && all(abs(geom(4:5))==1),'Invalid encoder geometry.');
mmPerCount=pi*(geom(1)/1000)./(geom(2:3)/1000);
y=[rows(:,3)*geom(4)*mmPerCount(1)./dt,rows(:,4)*geom(5)*mmPerCount(2)./dt];
t=cumsum(dt); cut=140;
result=struct('experimentId',experimentId,'sampleTime',.02,'geometry',geom,'time',t,'inputPWM',u,'speed',y,'pwmPeriod',pwmPeriod);
names={'Left','Right'}; gains=zeros(2,3); models=cell(1,2);
for wheel=1:2
    measured=y(:,wheel);
    assert(max(measured)>5,'Wheel %s did not move enough.',names{wheel});
    K0=max(measured)/max(u); best=inf;
    % Fit positive gain/time constant and search a short input delay.
    for delay=0:5
        for tau0=[.04,.15,.5]
            objective=@(p)fitCost(p,delay,u(1:cut),dt(1:cut),measured(1:cut));
            [p,cost]=fminsearch(objective,log([K0,tau0]),optimset('Display','off','MaxIter',800,'MaxFunEvals',2000));
            if cost<best, best=cost; bestP=p; bestDelay=delay; end
        end
    end
    K=exp(bestP(1)); tau=exp(bestP(2));
    predicted=predict(K,tau,bestDelay,u,dt);
    validation=cut+1:total;
    denominator=norm(measured(validation)-mean(measured(validation)));
    assert(denominator>1,'Validation data has insufficient variation.');
    fitPercent=100*(1-norm(measured(validation)-predicted(validation))/denominator);
    fprintf('%s: K=%.4g (mm/s)/%%PWM, tau=%.4g s, delay=%d samples, validation=%.1f%%\n',names{wheel},K,tau,bestDelay,fitPercent);
    figure('Name',[names{wheel},' identification']);
    subplot(2,1,1);stairs(t,u);ylabel('PWM (%)');grid on;
    subplot(2,1,2);plot(t,measured,t,predicted);xline(t(cut),'--');grid on;
    ylabel('Speed (mm/s)');xlabel('Time (s)');legend('Measured','Model','Training / validation split');
    assert(fitPercent>=60,'Model for %s is unreliable (%.1f%%). Inspect friction/coast behaviour; no gains exported.',names{wheel},fitPercent);
    Ts=.02;
    plant=tf(K,[tau 1],'InputDelay',bestDelay*Ts);
    discrete=c2d(plant,Ts,'zoh');
    % Same speed measurement LPF as the STM32: y=.35*x+.65*y_previous.
    measurementFilter=tf([.35 0],[1 -.65],Ts);
    template=pid(1,1,0,0,Ts,'IFormula','BackwardEuler');
    bandwidth=min(2,1/(3*tau));
    [controller,info]=pidtune(discrete*measurementFilter,template,bandwidth);
    fprintf('%s raw PI: Kp=%.9g, Ki=%.9g\n',names{wheel},controller.Kp,controller.Ki);
    rawController=controller;
    controllerType='PI';
    if controller.Kp<0
        % Backward Euler PI can legitimately contain a negative proportional term (see MathWorks pidtune example).
        template=pid(0,1,0,0,Ts,'IFormula','BackwardEuler');
        [controller,info]=pidtune(discrete*measurementFilter,template,bandwidth);
        controllerType='I-only';
        fprintf('%s redesigned I-only: Kp=%.9g, Ki=%.9g\n',names{wheel},controller.Kp,controller.Ki);
    end
    % Updated web/firmware protocol represents gains with resolution 0.000001.
    kp=round(controller.Kp*1e6)/1e6;ki=round(controller.Ki*1e6)/1e6;
    assert(kp>=0&&kp<=2&&ki>=0&&ki<=5&&(kp>0||ki>0),'Proposed gains cannot be represented by the web protocol.');
    quantized=pid(kp,ki,0,0,Ts,'IFormula','BackwardEuler');
    loop=feedback(discrete*measurementFilter*quantized,1);
    assert(isstable(loop),'Rounded controller is not stable in the identified linear model.');
    nominalDutyAt30=30/K;
    if nominalDutyAt30<.1
        warning('MotorTune:ActuatorResolution','%s model needs %.6f %%PWM at 30 mm/s. This is below old 0.1%% PWM. Requires fractional-PWM firmware and nonlinear validation; a linear step plot alone does not validate the car.',names{wheel},nominalDutyAt30);
    end
    fprintf('%s web candidate: Kp=%.6f, Ki=%.6f, Kd=0\n',names{wheel},kp,ki);
    figure('Name',[names{wheel},' linear closed-loop prediction']);step(loop);grid on;
    title([names{wheel},' prediction (does not include friction/PWM quantization/saturation)']);
    gains(wheel,:)=[kp,ki,0];
    models{wheel}=struct('K',K,'tau',tau,'delaySamples',bestDelay,'validationPercent',fitPercent,'plant',plant,'controller',quantized,'rawController',rawController,'controllerType',controllerType,'nominalDutyAt30',nominalDutyAt30,'belowPWMResolution',nominalDutyAt30<.1,'tuningInfo',info);
end
result.models=models;result.gains=array2table(gains,'VariableNames',{'Kp','Ki','Kd'},'RowNames',names);
disp(result.gains);
if exist('check_robot_pi','file')==2
    result.firmwareCheck=check_robot_pi(result);
else
    warning('MotorTune:MissingValidation','Upload check_robot_pi.m to run the fractional PWM/encoder/watchdog model check.');
end
fprintf('Candidate only: enter these gains on the web, verify the car ACK, then test on the same floor/load.\n');
fprintf('No controller was sent to the car. Save this result before changing gains.\n');
[folder,base]=fileparts(filename);
save(fullfile(folder,[base,'_matlab_pi.mat']),'result');
writetable(result.gains,fullfile(folder,[base,'_pi.csv']),'WriteRowNames',true);
end

function cost=fitCost(p,delay,u,dt,y)
if any(~isfinite(p))||p(1)<log(.1)||p(1)>log(1e6)||p(2)<log(.005)||p(2)>log(5)
    cost=1e30;return;
end
prediction=predict(exp(p(1)),exp(p(2)),delay,u,dt);
cost=mean((prediction-y).^2);
end

function output=predict(K,tau,delay,u,dt)
output=zeros(size(u));velocity=0;
for k=1:numel(u)
    input=0;if k>delay,input=u(k-delay);end
    a=exp(-dt(k)/tau);steady=K*input;
    output(k)=steady+(velocity-steady)*tau/dt(k)*(1-a);
    velocity=steady+(velocity-steady)*a;
end
end
