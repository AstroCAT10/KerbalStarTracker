function KST_plot_autonomous_orbit(file)
% Visualize autonomous orbit execution. Run once per controller log/leg:
% KST_plot_autonomous_orbit('path/to/controller.csv')
% Altitudes/plane errors come from the coherent KSP orbital state, not
% truth attitude or the delivered burn-vector error.
if nargin==0
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Choose autonomous controller log');
    if isequal(f,0), return; end
    file=fullfile(p,f);
end
T=readtable(file,'VariableNamingRule','preserve');
need={'AutoActive','AutoGoalPe_m','AutoGoalAp_m','AutoGoalIncl_deg','AutoBodyRadius_m',...
      'AutoMeasuredPe_m','AutoMeasuredAp_m','AutoMeasuredIncl_deg','AutoPeError_m',...
      'AutoApError_m','AutoInclError_deg','AutoRadiusTolerance_m','AutoInclTolerance_deg',...
      'AutoLegVerified','AutoGoalAchieved','UT_s','BurnThrottleCmd','FiniteOrbitMeasuredError_m_s'};
assert(all(ismember(need,T.Properties.VariableNames)), 'Missing autonomous controller columns');
T=T(T.AutoActive==1 & isfinite(T.UT_s),:);
assert(~isempty(T),'No armed autonomous samples in this log');
t=T.UT_s-T.UT_s(1);
figure('Name','KST autonomous orbital maneuver validation','Color','w');
tl=tiledlayout(5,1,'TileSpacing','compact','Padding','compact');
nexttile;
plot(t,(T.AutoMeasuredPe_m-T.AutoBodyRadius_m)/1000,'b',t,(T.AutoGoalPe_m-T.AutoBodyRadius_m)/1000,'b--',...
     t,(T.AutoMeasuredAp_m-T.AutoBodyRadius_m)/1000,'r',t,(T.AutoGoalAp_m-T.AutoBodyRadius_m)/1000,'r--');
grid on; ylabel('Altitude (km)'); legend('Pe','Goal Pe','Ap','Goal Ap','Location','best');
title('Final mission target versus measured osculating orbit');
nexttile;
plot(t,T.AutoPeError_m,t,T.AutoApError_m);hold on;
plot(t,T.AutoRadiusTolerance_m,'k--',t,-T.AutoRadiusTolerance_m,'k--','HandleVisibility','off');
grid on; ylabel('Error (m)'); legend('Pe','Ap','Tolerance','Location','best');
nexttile;
plot(t,T.AutoMeasuredIncl_deg,t,T.AutoGoalIncl_deg,'--');grid on;ylabel('Inclination (deg)');
legend('Measured','Goal','Location','best');
nexttile;
yyaxis left;plot(t,T.AutoInclError_deg);hold on;
plot(t,T.AutoInclTolerance_deg,'k--',t,-T.AutoInclTolerance_deg,'k--','HandleVisibility','off');
ylabel('Incl. error (deg)');yyaxis right;plot(t,T.FiniteOrbitMeasuredError_m_s);ylabel('Leg residual (m/s equiv.)');grid on;
nexttile;
plot(t,T.BurnThrottleCmd);hold on;stairs(t,T.AutoLegVerified,'--');stairs(t,T.AutoGoalAchieved,':','LineWidth',1.5);
grid on;ylim([-.05,1.05]);ylabel('Throttle / flag');legend('Throttle','Leg verified','Final goal met','Location','best');xlabel('Simulation time (s)');
title(tl,'Autonomous burn and independent final orbit verification');
fprintf('Final sample: Pe error %.3f m; Ap error %.3f m; inclination error %.6f deg\n',...
    T.AutoPeError_m(end),T.AutoApError_m(end),T.AutoInclError_deg(end));
fprintf('Leg verified: %d; final goal achieved: %d\n',T.AutoLegVerified(end),T.AutoGoalAchieved(end));
end
