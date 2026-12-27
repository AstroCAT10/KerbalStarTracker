%% KST attitude controller: calibration, slew/hold and optional truth comparison
% Select one or several .control.csv files from the same flight.
clear; clc; close all
[f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select KST control logs','MultiSelect','on');
if isequal(f,0),return;end
if ischar(f),f={f};end
T=table;
for k=1:numel(f)
    A=readtable(fullfile(p,f{k}),'TextType','string');
    if isempty(T),T=A;else,T=[T;A];end %#ok<AGROW>
end
T=sortrows(T,'UT_s'); t0=T.UT_s(1); t=T.UT_s-t0;
cal=T.Event=="CAL"; holdrow=T.Event=="HOLD"; stop=T.Event=="STOP"; caldone=T.Event=="CAL_DONE";
rates=T{:,{'RateX_deg_s','RateY_deg_s','RateZ_deg_s'}};
cmd=T{:,{'PitchCmd','YawCmd','RollCmd'}};
if any(stop)
    fprintf('Disengagements:\n');disp(T(stop,{'UT_s','Mode','Reason'}));
end
if any(caldone)
    d=T(find(caldone,1,'last'),:);
    B=[d.BPitchX_deg_s2 d.BYawX_deg_s2 d.BRollX_deg_s2;...
       d.BPitchY_deg_s2 d.BYawY_deg_s2 d.BRollY_deg_s2;...
       d.BPitchZ_deg_s2 d.BYawZ_deg_s2 d.BRollZ_deg_s2];
    fprintf('Calibrated B, gyro deg/s^2 per [pitch yaw roll] command:\n');disp(B);
    fprintf('Recorded condition metric (Frobenius): %.3f\n',d.BCondition);
end
if any(cal)
    figure('Color','w','Name','Sensor-based wheel calibration');tiledlayout(3,1,'TileSpacing','compact');
    nexttile;plot(t(cal),cmd(cal,:));legend('Pitch','Yaw','Roll');ylabel('Normalized command');grid on
    nexttile;plot(t(cal),rates(cal,:));legend('Gyro X','Gyro Y','Gyro Z');ylabel('Corrected rate (deg/s)');grid on
    nexttile;stairs(t(cal),T.CalAxis(cal));hold on;stairs(t(cal),T.CalPhase(cal));legend('Axis 0/1/2','Phase 0/1/2');
    ylabel('Calibration state');xlabel('Simulation time (s)');grid on
end
if ~any(holdrow),return;end
H=T(holdrow,:);th=t(holdrow);error=H.Error_deg;
estimate=H{:,{'EstimateQw','EstimateQx','EstimateQy','EstimateQz'}};
target=H{:,{'TargetQw','TargetQx','TargetQy','TargetQz'}};
fprintf('Closed-loop rows: %d | median prediction: %.2f ms | max %.2f ms\n',...
    height(H),1000*median(H.Extrap_s,'omitnan'),1000*max(H.Extrap_s));
fprintf('Median/max predicted 3sigma %.2f / %.2f arcsec\n',median(H.Predicted3Sigma_arcsec),max(H.Predicted3Sigma_arcsec));
fprintf('Command-limited rows %.1f %% | rate-limited rows %.1f %%\n',100*mean(H.CommandLimited==1),100*mean(H.RateLimited==1));
fprintf('Last estimated target error %.5f deg; final 1 s RMS %.5f deg\n',error(end),sqrt(mean(error(th>=th(end)-1).^2,'omitnan')));
% Optional truth validation: not consumed by the controller. Exact slerp at
% controller UT, no truth extrapolation; avoid interpolating across epochs.
truthTarget=nan(height(H),1);truthNav=truthTarget;
[g,gp]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.gyro.csv','Optional: select gyro truth log (Cancel to skip)');
if ~isequal(g,0)
    G=readtable(fullfile(gp,g),'TextType','string');G=sortrows(G,'UT_s');
    qg=G{:,{'TrueQw','TrueQx','TrueQy','TrueQz'}};
    for i=1:height(H)
        idx=find(G.UT_s<=H.UT_s(i)+1e-9,1,'last');
        if isempty(idx),continue;end
        if G.Epoch(idx)~=H.SensorEpoch(i),continue;end
        if abs(G.UT_s(idx)-H.UT_s(i))<1e-8,q=qg(idx,:);
        else
            if idx==height(G)||G.Epoch(idx+1)~=G.Epoch(idx),continue;end
            dt=G.UT_s(idx+1)-G.UT_s(idx);
            if dt<=0||dt>.1,continue;end
            a=(H.UT_s(i)-G.UT_s(idx))/dt;
            if a<0||a>1,continue;end
            q=slerpWxyz(qg(idx,:),qg(idx+1,:),a);
        end
        truthTarget(i)=qDistanceDeg(q,target(i,:));
        truthNav(i)=qDistanceDeg(q,estimate(i,:))*3600;
    end
    good=isfinite(truthNav);
    if any(good),fprintf('Controller-epoch attitude truth RMS %.3f arcsec (%d samples)\n',sqrt(mean(truthNav(good).^2)),nnz(good));end
end
figure('Color','w','Name','Sensor-based inertial attitude control');tiledlayout(4,1,'TileSpacing','compact');
nexttile;hold on;plot(th,error,'DisplayName','Estimated target error');
if any(isfinite(truthTarget)),plot(th,truthTarget,'--','DisplayName','True target error');end
ylabel('Angle (deg)');legend('Location','best');grid on
nexttile;hold on;plot(th,H{:,{'RateX_deg_s','RateY_deg_s','RateZ_deg_s'}});plot(th,H{:,{'DesiredRateX_deg_s','DesiredRateY_deg_s','DesiredRateZ_deg_s'}},':');
legend('X measured','Y measured','Z measured','X desired','Y desired','Z desired','Location','best');ylabel('Rate (deg/s)');grid on
nexttile;plot(th,H{:,{'PitchCmd','YawCmd','RollCmd'}});legend('Pitch','Yaw','Roll');ylabel('Normalized command');grid on
nexttile;hold on;plot(th,H.Sample3Sigma_arcsec,'DisplayName','Sample 3sigma');plot(th,H.Predicted3Sigma_arcsec,'DisplayName','Predicted 3sigma');
if any(isfinite(truthNav)),plot(th,truthNav,':','DisplayName','Navigation truth error');end
ylabel('Arcsec');xlabel('Simulation time (s)');legend('Location','best');grid on

function q=slerpWxyz(a,b,t)
a=a/norm(a);b=b/norm(b);c=dot(a,b);
if c<0,b=-b;c=-c;end
c=max(-1,min(1,c));
if c>.999999999,q=(1-t)*a+t*b;q=q/norm(q);return;end
w=acos(c);q=(sin((1-t)*w)*a+sin(t*w)*b)/sin(w);q=q/norm(q);
end
function d=qDistanceDeg(a,b)
% Stable near zero: relative quaternion vector via Hamilton product.
a=a/norm(a);b=b/norm(b);av=-a(2:4);bv=b(2:4);
w=a(1)*b(1)-dot(av,bv);
v=a(1)*bv+b(1)*av+cross(av,bv);
d=2*atan2d(norm(v),abs(w));
end
