function KST_plot_orbit_mission(file)
% Plot the whole mission across coast, warp, navigation reacquisition and burns.
% Individual .control.csv files still contain the existing detailed per-burn data.
if nargin==0
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.mission.csv','Select KST orbital mission log');
    if isequal(f,0),return;end
    file=fullfile(p,f);
end
T=readtable(file,'VariableNamingRule','preserve');
assert(height(T)>0,'Empty mission log');
need={'UT_s','MissionPhase','MissionDVUsed_m_s','MissionDVLive_m_s','MissionDVLimit_m_s',...
    'MissionPropellantUsed_kg','MissionPropellantLive_kg','MissionPropellantLimit_kg',...
    'MissionLegsStarted','MissionLegsVerified','MissionGoalAchieved','MissionAccountingValid',...
    'WarpRate','AnchorPe_m','AnchorAp_m','GoalPe_m','GoalAp_m','BodyRadius_m','AnchorIncl_deg',...
    'GoalIncl_deg','FreshFixes','RequiredFixes','Packed'};
assert(all(ismember(need,T.Properties.VariableNames)),'Missing mission log columns');
t=T.UT_s-T.UT_s(1);
phases=["Planning","Coasting","Returning","Reacquiring","Arming","Executing","Complete","Suspended","Aborted"];
[~,phase]=ismember(string(T.MissionPhase),phases);
figure('Name','KST autonomous orbital mission','Color','w');
tl=tiledlayout(6,1,'TileSpacing','compact','Padding','compact');
ax=gobjects(6,1);
ax(1)=nexttile;stairs(t,phase,'LineWidth',1.1);ylim([.5 9.5]);yticks(1:9);yticklabels(phases);grid on;
ax(2)=nexttile;yyaxis left;stairs(t,T.WarpRate);ylabel('Warp (x)');yyaxis right;stairs(t,T.Packed);ylabel('Packed');ylim([-.1 1.1]);grid on;
ax(3)=nexttile;plot(t,T.MissionDVUsed_m_s+T.MissionDVLive_m_s,t,T.MissionDVLimit_m_s,'--');ylabel('DV (m/s)');grid on;legend('Used','Budget','Location','best');
ax(4)=nexttile;plot(t,T.MissionPropellantUsed_kg+T.MissionPropellantLive_kg,t,T.MissionPropellantLimit_kg,'--');ylabel('Mass (kg)');grid on;legend('Used','Budget','Location','best');
ax(5)=nexttile;stairs(t,(T.AnchorPe_m-T.BodyRadius_m)/1000,'b');hold on;stairs(t,(T.AnchorAp_m-T.BodyRadius_m)/1000,'r');
plot(t,(T.GoalPe_m-T.BodyRadius_m)/1000,'b--',t,(T.GoalAp_m-T.BodyRadius_m)/1000,'r--');
ylabel('Altitude (km)');grid on;legend('Verified Pe','Verified Ap','Goal Pe','Goal Ap','Location','best');
ax(6)=nexttile;stairs(t,T.FreshFixes);hold on;plot(t,T.RequiredFixes,'--');stairs(t,T.MissionLegsStarted,':');stairs(t,T.MissionLegsVerified,'-.');
ylabel('Count');grid on;legend('Fresh fixes','Required fixes','Legs started','Legs verified','Location','best');xlabel('Simulation time (s)');
linkaxes(ax,'x');title(tl,'KST mission sequencing and expenditure');
fprintf('Final state: %s\n',string(T.MissionPhase(end)));
fprintf('Legs verified / started: %d / %d\n',T.MissionLegsVerified(end),T.MissionLegsStarted(end));
fprintf('Measured/accounted DV: %.6f m/s; vessel mass loss %.6f kg\n',T.MissionDVUsed_m_s(end)+T.MissionDVLive_m_s(end),T.MissionPropellantUsed_kg(end)+T.MissionPropellantLive_kg(end));
fprintf('Goal flag %d | accounting valid %d\n',T.MissionGoalAchieved(end),T.MissionAccountingValid(end));
fprintf('Last verified orbit: Pe error %.3f m; Ap error %.3f m; inc error %.6f deg\n',...
    T.AnchorPe_m(end)-T.GoalPe_m(end),T.AnchorAp_m(end)-T.GoalAp_m(end),T.AnchorIncl_deg(end)-T.GoalIncl_deg(end));
end
