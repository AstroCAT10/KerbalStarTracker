function KST_plot_finite_orbit(controlFile)
% Finite orbital targeting: target h/e, preflight and online forecasts,
% measured osculating orbit, actual versus forecast error, and validity.
% A velocity-equivalent h/e norm is NOT the measured remaining delta-v.
if nargin<1 || isempty(controlFile)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select finite orbit control log');
    if isequal(f,0),return;end
    controlFile=fullfile(p,f);
end
C=readtable(controlFile,'TextType','string');
assert(ismember('FiniteOrbitMeasuredError_m_s',C.Properties.VariableNames),'Requires finite orbit log.');
H=C(C.Event=="HOLD",:); assert(~isempty(H),'No HOLD data.');
T=H.BurnStartUT_s(isfinite(H.BurnStartUT_s));
if isempty(T),t=H.UT_s-H.UT_s(1);xtext='Simulation time from first hold (s)';
else,t=H.UT_s-T(1);xtext='Simulation time from ignition (s)';end
iv=find(H.FiniteOrbitPlanValid==1,1);
if isempty(iv),warning('No valid finite orbit plan. Inspect status and preview.');disp(unique(H.FiniteOrbitStatus));return;end
ih=find(isfinite(H.FiniteOrbitMeasuredError_m_s),1,'last');
assert(~isempty(ih),'No measured orbital state.');
V=@(n) H{:,n};
h0=V({'FiniteOrbitTargetHX_m2_s','FiniteOrbitTargetHY_m2_s','FiniteOrbitTargetHZ_m2_s'});
e0=V({'FiniteOrbitTargetEX','FiniteOrbitTargetEY','FiniteOrbitTargetEZ'});
h=V({'FiniteOrbitMeasuredHX_m2_s','FiniteOrbitMeasuredHY_m2_s','FiniteOrbitMeasuredHZ_m2_s'});
e=V({'FiniteOrbitMeasuredEX','FiniteOrbitMeasuredEY','FiniteOrbitMeasuredEZ'});
dh=(h-h0)./H.FiniteOrbitRadiusScale_m;
de=(e-e0).*H.FiniteOrbitSpeedScale_m_s;
err=sqrt(sum(dh.^2+de.^2,2));
valid=isfinite(H.FiniteOrbitMeasuredError_m_s);
assert(all(abs(err(valid)-H.FiniteOrbitMeasuredError_m_s(valid))<1e-6),'h/e residual mismatch');
node=V({'FiniteOrbitNodeDVX_m_s','FiniteOrbitNodeDVY_m_s','FiniteOrbitNodeDVZ_m_s'});
plan=V({'FiniteOrbitCandidateDVX_m_s','FiniteOrbitCandidateDVY_m_s','FiniteOrbitCandidateDVZ_m_s'});
armed=V({'FiniteOrbitArmedDVX_m_s','FiniteOrbitArmedDVY_m_s','FiniteOrbitArmedDVZ_m_s'});
active=V({'BurnTargetX_m_s','BurnTargetY_m_s','BurnTargetZ_m_s'});
udv=V({'FiniteOrbitUpdateDVX_m_s','FiniteOrbitUpdateDVY_m_s','FiniteOrbitUpdateDVZ_m_s'});
correction=vecnorm(active-armed,2,2);
selected=H.FiniteOrbitUpdateApplied==1;
assert(all(H.FiniteOrbitMode(selected)=="ACTIVE"),'Target applied in non-active mode');
assert(all(H.FiniteOrbitUpdateValid(selected)==1),'Applied without valid online forecast');
assert(all(H.BurnPhase(selected)=="Burning"|H.BurnPhase(selected)=="Aborted"),'Target update outside burn phase');
assert(all(abs(H.FiniteOrbitUpdateUT_s(selected)-H.UT_s(selected))<1e-6),'Applied stale prediction');
assert(all(vecnorm(active(selected,:)-udv(selected,:),2,2)<1e-6),'Online selected target mismatch');
shadow=H.FiniteOrbitMode=="SHADOW";
assert(all(correction(shadow)<1e-8),'Shadow changed armed target');
assert(all(vecnorm(armed(shadow,:)-node(shadow,:),2,2)<1e-8),'Shadow changed node target');
settle=H.BurnPhase=="Settling";
if nnz(settle)>1
    a=active(settle,:);assert(all(vecnorm(a-a(1,:),2,2)<1e-8),'Target changed after cutoff');
end
% One row per new forecast; the status and timestamp otherwise persist.
u=H.FiniteOrbitUpdateUT_s;
fresh=H.FiniteOrbitUpdateValid==1 & [true;diff(u)~=0];
pe=H.FiniteOrbitMeasuredPe_m-H.FiniteOrbitTargetPe_m;
ap=H.FiniteOrbitMeasuredAp_m-H.FiniteOrbitTargetAp_m;
plane=atan2d(vecnorm(cross(h0,h,2),2,2),sum(h0.*h,2));
fprintf('Mode %s | plan baseline %.6f | candidate %.6f m/s equivalent\n',...
    H.FiniteOrbitMode(iv),H.FiniteOrbitPlanBaselineError_m_s(iv),H.FiniteOrbitPlanCandidateError_m_s(iv));
fprintf('Original %.6f | optimized %.6f | armed %.6f m/s | planning correction %.6f m/s | ignition shift %.3f s\n',...
    norm(node(iv,:)),norm(plan(iv,:)),norm(armed(iv,:)),norm(plan(iv,:)-node(iv,:)),H.FiniteOrbitIgnitionShift_s(iv));
fprintf('Final measured orbit residual %.6f m/s equivalent | Pe error %.3f m | Ap error %.3f m | plane %.6f deg\n',...
    err(ih),pe(ih),ap(ih),plane(ih));
fprintf('Final delivered-vector residual %.6f m/s | accepted online updates %d | total live target correction %.6f m/s\n',...
    H.BurnResidualNorm_m_s(ih),H.FiniteOrbitAcceptedUpdates(ih),correction(ih));
fprintf('Plan solver wall time %.4f s | max online solver wall time %.4f s\n',H.FiniteOrbitPlanWall_s(iv),max(H.FiniteOrbitUpdateWall_s,[],'omitnan'));
fprintf('Final verified %d | target achieved %d | %s\n',...
    H.FiniteOrbitFinalVerified(ih),H.FiniteOrbitTargetAchieved(ih),H.FiniteOrbitStatus(ih));

figure('Color','w','Name','KST finite-duration orbital targeting');
tiledlayout(5,1,'TileSpacing','compact');
nexttile;semilogy(t,max(err,1e-9),'k');hold on
semilogy(t(fresh),max(H.FiniteOrbitUpdateBaselineError_m_s(fresh),1e-9),'o');
semilogy(t(fresh),max(H.FiniteOrbitUpdateCandidateError_m_s(fresh),1e-9),'.','MarkerSize',12);
semilogy(t,H.FiniteOrbitSuccessTolerance_m_s,'--');
ylabel('m/s equivalent');legend('Measured current orbit','Forecast, current target','Forecast, candidate','Goal tolerance');grid on
nexttile;plot(t,pe,t,ap);ylabel('Radius error (m)');legend('Periapsis','Apoapsis');grid on
nexttile;plot(t,dh,t,de,'--');ylabel('m/s equivalent');legend('h_x','h_y','h_z','e_x','e_y','e_z');grid on
nexttile;yyaxis left;plot(t,correction);ylabel('Online target shift (m/s)');
yyaxis right;stairs(t,H.FiniteOrbitAcceptedUpdates);ylabel('Accepted updates');grid on
nexttile;yyaxis left;stairs(t,H.BurnThrottleCmd);ylabel('Throttle');ylim([-.05 1.05]);
yyaxis right;plot(t,H.BurnResidualNorm_m_s);ylabel('Measured remaining Δv (m/s)');grid on;xlabel(xtext)

figure('Color','w','Name','KST finite orbital targeting burn and attitude');
tiledlayout(3,1,'TileSpacing','compact');
nexttile;plot(t,plane*3600);ylabel('Orbit plane error (arcsec)');grid on
nexttile;plot(t,H.VectorBurnAppliedOffset_deg,t,H.VectorBurnLiveNoseError_deg);
ylabel('Degrees');legend('Vector steering','Live nose error');grid on
nexttile;plot(t,H.Predicted3Sigma_arcsec,t,H.NetCovarianceLimit_arcsec,'--');
ylabel('Attitude 3sigma (arcsec)');legend('Selected gate','Limit');grid on;xlabel(xtext)
end
