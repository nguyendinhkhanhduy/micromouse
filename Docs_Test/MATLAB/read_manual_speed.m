function result = read_manual_speed(filename)
% READ_MANUAL_SPEED Plot CSV exported by "Xuat CSV cho MATLAB".
if nargin<1 || isempty(filename)
    [f,p]=uigetfile('*.csv','Select manual-drive speed CSV');
    if isequal(f,0),result=[];return;end
    filename=fullfile(p,f);
end
data=readtable(filename);
needed={'time_s','dt_s','target_left_mm_s','target_right_mm_s',...
    'left_mm_s','right_mm_s','left_raw_mm_s','right_raw_mm_s',...
    'left_pwm_requested_pct','right_pwm_requested_pct',...
    'left_pwm_timer_pct','right_pwm_timer_pct',...
    'left_distance_mm','right_distance_mm'};
assert(all(ismember(needed,data.Properties.VariableNames)),'Wrong CSV format. Export the manual-drive CSV from the PID panel.');
assert(height(data)>=2,'Not enough recorded samples.');
values=data{:,needed};
assert(all(isfinite(values(:)))&&all(data.dt_s>0)&&all(diff(data.time_s)>0),'Invalid samples or timestamps.');
figure('Name','Manual-drive encoder / PWM');
subplot(3,1,1);
plot(data.time_s,[data.left_mm_s,data.right_mm_s]);hold on;
plot(data.time_s,[data.target_left_mm_s,data.target_right_mm_s],'--');
grid on;ylabel('mm/s');legend('Left measured','Right measured','Left target','Right target');
title('Encoder-based speed; physical scale depends on distance calibration');
subplot(3,1,2);
plot(data.time_s,[data.left_pwm_timer_pct,data.right_pwm_timer_pct]);hold on;
plot(data.time_s,abs([data.left_pwm_requested_pct,data.right_pwm_requested_pct]),'--');
grid on;ylabel('PWM (%)');legend('Left timer average','Right timer average','Left requested','Right requested');
subplot(3,1,3);
plot(data.time_s,[data.left_distance_mm,data.right_distance_mm]);
grid on;ylabel('Distance (mm)');xlabel('Time (s)');legend('Left','Right');
tail=max(1,floor(height(data)*.75)):height(data);
summary=table([mean(data.target_left_mm_s(tail));mean(data.target_right_mm_s(tail))],...
    [mean(data.left_mm_s(tail));mean(data.right_mm_s(tail))],...
    [max(data.left_raw_mm_s);max(data.right_raw_mm_s)],...
    [mean(data.left_pwm_timer_pct);mean(data.right_pwm_timer_pct)],...
    'VariableNames',{'TailTarget_mm_s','TailMeasured_mm_s','PeakRaw_mm_s','MeanTimerPWM_pct'},...
    'RowNames',{'Left','Right'});
disp(summary);
zeroHighL=abs(data.left_pwm_requested_pct)<1e-8 & abs(data.left_pwm_timer_pct)<1e-8 & data.left_mm_s>max(50,3*data.target_left_mm_s);
zeroHighR=abs(data.right_pwm_requested_pct)<1e-8 & abs(data.right_pwm_timer_pct)<1e-8 & data.right_mm_s>max(50,3*data.target_right_mm_s);
stuckL=nnz(zeroHighL(tail))>=max(3,ceil(numel(tail)*.8)) && data.left_mm_s(end)>=.9*data.left_mm_s(tail(1));
stuckR=nnz(zeroHighR(tail))>=max(3,ceil(numel(tail)*.8)) && data.right_mm_s(end)>=.9*data.right_mm_s(tail(1));
if stuckL||stuckR
    warning('ManualSpeed:ZeroPWMHighSpeed','Recorded command/timer PWM is zero while encoder speed stays high. Check actuation and speed measurement before fitting PID; timer statistics are not a pin waveform measurement.');
end
if ismember('settings_changed',data.Properties.VariableNames)&&any(data.settings_changed)
    warning('ManualSpeed:ChangedSettings','PID or speed settings changed during recording. Start-gain columns are not the gains for every sample.');
end
result=struct('data',data,'summary',summary,'filename',filename);
fprintf('Analysis only: no PID was changed or sent to the car.\n');
end
