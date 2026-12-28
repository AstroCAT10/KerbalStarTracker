function KST_plot_net_prediction(controlFile)
% Compare legacy wheel-only and net disturbance-aware predictions.
% The logged quaternions/rates are estimates, not game-truth validation.
if nargin<1 || isempty(controlFile)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select net prediction controller log');
    if isequal(f,0),return;end
    controlFile=fullfile(p,f);
end
C=readtable(controlFile,'TextType','string');
assert(ismember('NetPredictionValid',C.Properties.VariableNames), ...
    'Use a CSV from the disturbance-aware prediction update.');
C=C(C.Event=="HOLD",:);
assert(~isempty(C),'No hold rows in log.');
start=C.BurnStartUT_s(isfinite(C.BurnStartUT_s));
if isempty(start)
    t=C.UT_s-C.UT_s(1);xtext='Simulation time from first hold (s)';
else
    t=C.UT_s-start(1);xtext='Simulation time from ignition (s)';
end
wheel=C{:,{'WheelOnlyRateCorrectionX_deg_s','WheelOnlyRateCorrectionY_deg_s','WheelOnlyRateCorrectionZ_deg_s'}};
net=C{:,{'NetRateCorrectionX_deg_s','NetRateCorrectionY_deg_s','NetRateCorrectionZ_deg_s'}};
raw=C{:,{'RateX_deg_s','RateY_deg_s','RateZ_deg_s'}};
feedback=C{:,{'FeedbackRateX_deg_s','FeedbackRateY_deg_s','FeedbackRateZ_deg_s'}};
scope=C.NetPredictionInScope==1;
valid=C.NetPredictionValid==1;
% Outside scope the old predictor is intentionally retained; hide those
% rows in the first comparison plots to emphasize the powered burn.
wp=wheel;wp(~scope,:)=NaN;
figure('Name','KST disturbance-aware rate prediction','Color','w');
tiledlayout(4,1,'TileSpacing','compact');
for j=1:3
    nexttile;plot(t,wp(:,j),t,net(:,j),'LineWidth',1);
    grid on;ylabel(sprintf('%c (deg/s)','X'+j-1));
    if j==1,legend('Wheel-only correction','Net correction','Location','best');end
end
nexttile;yyaxis left;stairs(t,C.BurnThrottleCmd);ylim([-.05 1.05]);ylabel('Throttle');
yyaxis right;stairs(t,C.NetPredictionApplied);hold on;stairs(t,C.NetRatePredictionApplied,'--');
ylim([-.05 1.05]);ylabel('Applied flag');grid on
legend('Throttle','Net attitude applied','Net rate applied','Location','best');xlabel(xtext)

figure('Name','KST net model and control outcomes','Color','w');
tiledlayout(5,1,'TileSpacing','compact');
nexttile;plot(t,vecnorm(wp,2,2),t,vecnorm(net,2,2),'LineWidth',1.1);
ylabel('Rate corr. (deg/s)');legend('Wheel-only','Net','Location','best');grid on
nexttile;plot(t,C.WheelOnlyCorrection_arcsec,t,C.NetCorrection_arcsec);
ylabel('Attitude corr. (arcsec)');legend('Wheel-only','Net','Location','best');grid on
nexttile;plot(t,vecnorm(raw,2,2),t,vecnorm(feedback,2,2),'--');
ylabel('Rate (deg/s)');legend('Gyro mean','Selected feedback','Location','best');grid on
nexttile;plot(t,C.NodeNoseError_deg);ylabel('Nose error (deg)');grid on
nexttile;plot(t,C.BurnCrossError_m_s,t,C.BurnRemainingAlong_m_s,'--');
ylabel('Residual (m/s)');legend('Transverse','Along','Location','best');grid on;xlabel(xtext)

figure('Name','KST net model validity','Color','w');
tiledlayout(4,1,'TileSpacing','compact');
nexttile;plot(t,C.WheelOnlyPeakAccel_deg_s2,t,C.NetPeakAccel_deg_s2);
ylabel('Peak acceleration (deg/s²)');legend('Wheel-only','Net','Location','best');grid on
nexttile;plot(t,C.NetEstimateAge_s,t,C.NetGuardRemaining_s,'--');
ylabel('Time (s)');legend('Estimate age','Time until gyro interval clears guard','Location','best');grid on
nexttile;plot(t,C.NetEstimateMismatch_deg_s2);ylabel('Raw-estimate norm (deg/s²)');grid on
nexttile;stairs(t,C.NetPredictionInScope);hold on;stairs(t,C.NetPredictionValid,'--');stairs(t,C.NetPredictionGuarded,':');
ylim([-.05 1.05]);ylabel('Flag');legend('In scope','Candidate valid','Throttle transient','Location','best');grid on;xlabel(xtext)

burn=C.BurnPhase=="Burning"&scope;
steady=burn & C.BurnThrottleCmd>=.98*max(C.BurnThrottleCmd,[],'omitnan') & t>1;
take=steady & valid & C.WheelOnlyPredictionValid==1;
if any(scope)
    fprintf('Net candidate coverage in scope: %.2f%%\n',100*mean(valid(scope)));
    fprintf('Net quaternion/rate applied in scope: %.2f%% / %.2f%%\n', ...
        100*mean(C.NetPredictionApplied(scope)==1),100*mean(C.NetRatePredictionApplied(scope)==1));
    disp(groupsummary(C(scope,:),"NetPredictionStatus"))
end
if any(take)
    fprintf('Full-throttle mean wheel-only correction XYZ (deg/s): %.6f %.6f %.6f\n',mean(wheel(take,:),1));
    fprintf('Full-throttle mean net correction XYZ (deg/s): %.6f %.6f %.6f\n',mean(net(take,:),1));
    fprintf('RMS correction norm (wheel / net) (deg/s): %.6f / %.6f\n', ...
        sqrt(mean(sum(wheel(take,:).^2,2))),sqrt(mean(sum(net(take,:).^2,2))));
end
if any(burn)
    fprintf('Peak measured node nose error (deg): %.5f\n',max(C.NodeNoseError_deg(burn),[],'omitnan'));
    fprintf('Final logged transverse residual (m/s): %.5f\n',C.BurnCrossError_m_s(find(isfinite(C.BurnCrossError_m_s),1,'last')));
end
end
