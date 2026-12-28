function KST_plot_vector_burn(controlFile)
% Compare measured residual, shadow candidate, applied steering and safety.
if nargin<1 || isempty(controlFile)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select vector burn log');
    if isequal(f,0),return;end
    controlFile=fullfile(p,f);
end
C=readtable(controlFile,'TextType','string');
assert(ismember('VectorBurnCandidateValid',C.Properties.VariableNames),'Use new vector burn CSV.');
H=C(C.Event=="HOLD",:);
assert(~isempty(H),'No HOLD rows.');
start=H.BurnStartUT_s(isfinite(H.BurnStartUT_s));
assert(~isempty(start),'No ignition in this log.');
t=H.UT_s-start(1);
valid=H.VectorBurnCandidateValid==1;
selected=H.VectorBurnApplied==1;
burn=H.BurnPhase=="Burning";
assert(all(valid(selected)),'Selected steering without valid candidate.');
assert(all(H.VectorBurnMode(selected)=="ACTIVE"),'Shadow/off applied steering.');
assert(all(H.VectorBurnCandidate_deg(valid)<=H.VectorBurnMaxOffset_deg(valid)+1e-6),'Cone exceeded.');
assert(all(H.VectorBurnRate_deg_s(valid)<=H.VectorBurnEffectiveMaxRate_deg_s(valid)+1e-6),'Slew budget exceeded.');
assert(all(abs(H.VectorBurnAppliedOffset_deg(selected)-H.VectorBurnCandidate_deg(selected))<1e-6),'Selected offset mismatch.');
% BurnTarget and BurnDelivered already share fixed inertial galaxy axes.
rem=H{:,{'BurnTargetX_m_s','BurnTargetY_m_s','BurnTargetZ_m_s'}}-...
    H{:,{'BurnDeliveredX_m_s','BurnDeliveredY_m_s','BurnDeliveredZ_m_s'}};
axis=H{find(isfinite(H.NodeDeltaV_m_s),1),{'BurnTargetX_m_s','BurnTargetY_m_s','BurnTargetZ_m_s'}};
axis=axis/norm(axis);
along=rem*axis(:);
cross=rem-along*axis;
loggedCross=H{:,{'VectorBurnCrossX_m_s','VectorBurnCrossY_m_s','VectorBurnCrossZ_m_s'}};
assert(all(vecnorm(cross(valid,:)-loggedCross(valid,:),2,2)<1e-6),'Residual epoch mismatch.');
assert(all(abs(along(valid)-H.VectorBurnAlong_m_s(valid))<1e-6),'Along residual mismatch.');
fprintf('Mode %s | valid candidate rows %d | selected rows %d\n',H.VectorBurnMode(end),nnz(valid),nnz(selected));
fprintf('Target magnitude %.6f m/s | final along %.6f | transverse %.6f | total %.6f m/s\n',...
    H.NodeDeltaV_m_s(find(isfinite(H.NodeDeltaV_m_s),1)),H.BurnRemainingAlong_m_s(end),H.BurnCrossError_m_s(end),H.BurnResidualNorm_m_s(end));
if any(valid)
    fprintf('Peak candidate angle %.5f deg | peak selected angle %.5f deg | peak slew %.5f deg/s\n',...
        max(H.VectorBurnCandidate_deg(valid)),max(H.VectorBurnAppliedOffset_deg(valid)),max(H.VectorBurnRate_deg_s(valid)));
end
fprintf('Final phase: %s | %s\n',H.BurnPhase(end),H.Reason(end));
disp(groupsummary(H(burn,:),'VectorBurnStatus'));

figure('Color','w','Name','KST vector delta-v guidance');
tiledlayout(5,1,'TileSpacing','compact')
nexttile;plot(t,H.BurnRemainingAlong_m_s,t,H.BurnResidualNorm_m_s,'--');ylabel('m/s');legend('Forward remaining','Vector residual');grid on
nexttile;plot(t,cross,t,H.BurnCrossError_m_s,'k','LineWidth',1);ylabel('Transverse (m/s)');legend('Galaxy X','Galaxy Y','Galaxy Z','Norm','Location','best');grid on
nexttile;plot(t,H.VectorBurnRequested_deg,t,H.VectorBurnCandidate_deg,t,H.VectorBurnAppliedOffset_deg,'--');
ylabel('Steering (deg)');legend('Requested','Bounded candidate','Applied','Location','best');grid on
nexttile;plot(t,H.NodeNoseError_deg,t,H.VectorBurnLiveNoseError_deg,t,H.VectorBurnLiveAttitudeError_deg,'--');
ylabel('Error (deg)');legend('Frozen-node nose','Live reference nose','Live full attitude','Location','best');grid on
nexttile;yyaxis left;stairs(t,H.BurnThrottleCmd);ylabel('Throttle');ylim([-.05 1.05])
yyaxis right;stairs(t,valid);hold on;stairs(t,selected,'--');stairs(t,H.VectorBurnFrozen,':');ylim([-.05 1.05]);ylabel('Flags');
legend('Throttle','Candidate valid','Applied','Frozen','Location','best');xlabel('Simulation time from ignition (s)');grid on

figure('Color','w','Name','KST vector steering bounds');tiledlayout(3,1,'TileSpacing','compact')
nexttile;plot(t,H.VectorBurnCandidate_deg,t,H.VectorBurnMaxOffset_deg,'--');ylabel('Offset (deg)');legend('Candidate','Cone limit');grid on
nexttile;plot(t,H.VectorBurnRate_deg_s,t,H.VectorBurnEffectiveMaxRate_deg_s,'--');ylabel('deg/s');legend('Candidate rate bound','Effective limit');grid on
nexttile;plot(t,H.Predicted3Sigma_arcsec,t,H.NetCovarianceLimit_arcsec,'--');
ylabel('Attitude 3sigma (arcsec)');legend('Selected gate','Validity cap');xlabel('Simulation time from ignition (s)');grid on
end
