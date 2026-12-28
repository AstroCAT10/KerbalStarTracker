function KST_plot_disturbance_rejection(controlFile)
% Disturbance estimates and candidate/applied wheel commands; no truth needed.
% Pass a new .control.csv file or use the interactive picker.
if nargin<1 || isempty(controlFile)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select disturbance rejection controller log');
    if isequal(f,0),return;end
    controlFile=fullfile(p,f);
end
C=readtable(controlFile,'TextType','string');
assert(ismember('DisturbanceValid',C.Properties.VariableNames), ...
    'Use a controller CSV produced by the disturbance rejection update.');
C=C(C.Event=="HOLD",:);
assert(~isempty(C),'No controller hold ticks in this log.');
ign=C.BurnStartUT_s(isfinite(C.BurnStartUT_s));
ign=ign(ign>0);
if isempty(ign)
    t=C.UT_s-C.UT_s(1); xtext='Simulation time from first hold (s)';
else
    t=C.UT_s-ign(1); xtext='Simulation time from ignition (s)';
end
xyz=@(prefix) C{:,cellstr(prefix+["X","Y","Z"]+"_deg_s2")};
raw=xyz("DistRaw");est=xyz("DistEstimate");applied=xyz("DistApplied");
meas=xyz("DistMeasuredAccel");wheel=xyz("DistWheelAccel");
req=xyz("DistRequestedWheel");candidate=xyz("DistCandidateWheel");
actual=xyz("DistActualWheel");
net=C{:,{'DesiredAccelX_deg_s2','DesiredAccelY_deg_s2','DesiredAccelZ_deg_s2'}};
mode=unique(C.DisturbanceMode,'stable');
figure('Name','KST angular disturbance observer','Color','w');
tl=tiledlayout(4,1,'TileSpacing','compact');
for k=1:3
    nexttile;plot(t,raw(:,k),'Color',[.75 .75 .75]);hold on;
    plot(t,est(:,k),'LineWidth',1.3);plot(t,applied(:,k),'--','LineWidth',1.1);
    ylabel(sprintf('%c (deg/s²)','X'+k-1));grid on
    if k==1,legend('Raw residual','Filtered estimate','Selected compensation','Location','best');end
end
nexttile;yyaxis left;
stairs(t,C.BurnThrottleCmd,'LineWidth',1.1);ylabel('Throttle');ylim([-.05 1.05]);
yyaxis right;
stairs(t,C.DisturbanceValid);hold on;stairs(t,C.DisturbanceApplied,'--');ylim([-.05 1.05]);
ylabel('Flag');legend('Throttle','Estimate valid','Compensation applied','Location','best');grid on
xlabel(xtext);title(tl,'Gyro disturbance estimate: '+join(mode,", "));

figure('Name','KST disturbance rejection and actuator demand','Color','w');
tiledlayout(5,1,'TileSpacing','compact');
nexttile;plot(t,C.NodeNoseError_deg,t,C.NodeFullGoalError_deg,'--',t,C.Error_deg,':');
ylabel('Error (deg)');legend('Node nose','Node full goal','Controller target','Location','best');grid on
nexttile;plot(t,C.NodeRate_deg_s);hold on;plot(t,vecnorm(C{:,{'RateX_deg_s','RateY_deg_s','RateZ_deg_s'}},2,2),'--');
ylabel('Rate (deg/s)');legend('Node rate','Gyro bias-corrected norm','Location','best');grid on
nexttile;plot(t,vecnorm(net,2,2),t,vecnorm(req,2,2),'--',t,vecnorm(candidate,2,2),':',t,vecnorm(actual,2,2));
ylabel('Accel (deg/s²)');legend('Desired net','Requested wheel','Limited candidate wheel','Actual wheel','Location','best');grid on
nexttile;plot(t,C{:,{'PitchCmd','YawCmd','RollCmd'}});hold on;
plot(t,C{:,{'DistCandidatePitch','DistCandidateYaw','DistCandidateRoll'}},'--');
ylabel('Wheel cmd');legend('Pitch','Yaw','Roll','Candidate pitch','Candidate yaw','Candidate roll','Location','best');grid on
nexttile;stairs(t,C.DistCandidateAccelLimited);hold on;stairs(t,C.DistCandidateCommandLimited,'--');
stairs(t,C.AccelLimited,':');stairs(t,C.CommandLimited,'-.');ylabel('Limit flag');ylim([-.05 1.05]);
legend('Candidate acceleration','Candidate command','Selected acceleration','Selected command','Location','best');grid on
xlabel(xtext)

% Use only fresh estimates, not repeated held values, in observer statistics.
fresh=C.DisturbanceValid==1 & C.DisturbanceUpdated==1;
burn=C.BurnPhase=="Burning";coast=C.BurnPhase=="Waiting";
fprintf('Mode(s): %s\n',join(mode,", "));
fprintf('Valid on %.1f%% of hold ticks | compensation applied on %.1f%%\n', ...
    100*mean(C.DisturbanceValid==1),100*mean(C.DisturbanceApplied==1));
if any(fresh&coast)
    fprintf('Waiting raw residual RMS [X Y Z] (deg/s²): %.3f %.3f %.3f\n',sqrt(mean(raw(fresh&coast,:).^2,1)));
end
if any(fresh&burn)
    fprintf('Burn mean filtered disturbance [X Y Z] (deg/s²): %.3f %.3f %.3f\n',mean(est(fresh&burn,:),1));
    fprintf('Burn peak nose error (deg): %.4f\n',max(C.NodeNoseError_deg(burn),[],'omitnan'));
    fprintf('Burn candidate acceleration/command limited: %.1f%% / %.1f%%\n', ...
        100*mean(C.DistCandidateAccelLimited(burn)==1),100*mean(C.DistCandidateCommandLimited(burn)==1));
end
fprintf('Max observer identity residual norm (deg/s²): %.3g\n',max(vecnorm(meas-wheel-raw,2,2),[],'omitnan'));
end
