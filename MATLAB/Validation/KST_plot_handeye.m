function KST_plot_handeye(file)
% Analyze a sensor-only hand-eye fit log (including failed fit attempts).
% Residuals are relative-rotation consistency, NOT absolute mounting truth.
if nargin<1 || isempty(file)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.handeye.csv','Select gyro mount calibration fit');
    if isequal(f,0),return;end
    file=fullfile(p,f);
end
T=readtable(file,'TextType','string');
if height(T)==0,error('No calibration intervals.');end
fit=~logical(T.Validation);test=logical(T.Validation);
q=[T.OpticalDeltaW,T.OpticalDeltaX,T.OpticalDeltaY,T.OpticalDeltaZ];
theta=2*atan2(vecnorm(q(:,2:4),2,2),abs(q(:,1)))*180/pi;
ax=vecnorm(q(:,2:4),2,2);axis=sign(q(:,1));axis(axis==0)=1;
v=(q(:,2:4)./max(ax,eps)).*(axis.*theta./T.Duration_s);
fprintf('Status: %s\n',T.FitStatus(1));
fprintf('Train/validation intervals: %d / %d\n',nnz(fit),nnz(test));
fprintf('Reference-frame independent mount quaternion [w x y z]: %.12f %.12f %.12f %.12f\n',T.MountQw(1),T.MountQx(1),T.MountQy(1),T.MountQz(1));
if ismember('BiasBlock',T.Properties.VariableNames)
    fprintf('Fitted bias blocks: %d\n',T.BiasBlockCount(1));
    for k=unique(T.BiasBlock(:))'
        idx=find(T.BiasBlock==k,1);
        fprintf('  Block %d bias [deg/h]: %.3f %.3f %.3f\n',k,T.BiasX_deg_h(idx),T.BiasY_deg_h(idx),T.BiasZ_deg_h(idx));
    end
else
    fprintf('Fitted gyro bias [deg/h]: %.3f %.3f %.3f\n',T.BiasX_deg_h(1),T.BiasY_deg_h(1),T.BiasZ_deg_h(1));
end
fprintf('Median net rotation rate: %.2f deg/s; mounting-only 3sigma floor: %.2f arcsec\n',median(theta./T.Duration_s),3*T.MountSigma_arcsec(1));
fprintf('Training RMS: %.2f arcsec; held-out RMS: %.2f arcsec\n',T.TrainingRMS_arcsec(1),T.ValidationRMS_arcsec(1));
fprintf('Formal/inflated mount sigma: %.2f / %.2f arcsec (not truth error)\n',T.FormalMountSigma_arcsec(1),T.MountSigma_arcsec(1));
fprintf('Motion RMS: %.2f deg/s; training/validation axis ratios: %.3f / %.3f\n',T.Motion_deg_s(1),T.AxisRatio(1),T.ValidationAxisRatio(1));
figure('Name','KST automatic gyro mounting');tiledlayout(4,1,'TileSpacing','compact');
t=T.EndUT_s-T.StartUT_s(1);
nexttile;plot(t,v,'o-');grid on;ylabel('Rotation vector rate (deg/s)');legend('Camera X','Camera Y','Camera Z');title('Optical interval-average rotation-vector excitation');
nexttile;hold on;grid on;plot(t(fit),T.ResidualNorm_arcsec(fit),'o','DisplayName','Fit intervals');
plot(t(test),T.ResidualNorm_arcsec(test),'s','DisplayName','Held-out validation intervals');
ylabel('Residual (arcsec)');legend('Location','best');title('Hand-eye rotation consistency (not truth error)');
nexttile;plot(t,[T.ResidualX_arcsec,T.ResidualY_arcsec,T.ResidualZ_arcsec],'o-');grid on;
ylabel('Residual (arcsec)');legend('Camera X','Camera Y','Camera Z');title('Residual components');
nexttile;stairs(t,[T.BiasX_deg_h,T.BiasY_deg_h,T.BiasZ_deg_h],'LineWidth',1.1);grid on;
ylabel('Bias (deg/h)');xlabel('Simulation time (s)');legend('Gyro X','Gyro Y','Gyro Z');title('Fitted gyro bias by interval');
end
