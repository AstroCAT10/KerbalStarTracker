%% Gyro / MEKF validation. Truth is stored only in the gyro diagnostic log.
clear;clc;close all;
[gf,gp]=uigetfile('*.gyro.csv','Select gyro diagnostic CSV');if isequal(gf,0),return;end
[mf,mp]=uigetfile('*.mekf.csv','Select corresponding MEKF CSV');if isequal(mf,0),return;end
G=readtable(fullfile(gp,gf),'TextType','string');F=readtable(fullfile(mp,mf),'TextType','string');
% Repeated UT within an epoch: prefer the last (possibly corrected) estimate.
[~,i]=unique([F.Epoch F.UT_s],'rows','last');F=F(sort(i),:);
[~,i]=unique([G.Epoch G.UT_s],'rows','last');G=G(sort(i),:);
T=innerjoin(F,G,'Keys',{'Epoch','UT_s'});
assert(height(T)>0,'No identical gyro sample times. Select logs from the same flight.');
T=sortrows(T,{'Epoch','UT_s'});t=T.UT_s-T.UT_s(1);
est=[T.Qw T.Qx T.Qy T.Qz];truth=[T.TrueQw T.TrueQx T.TrueQy T.TrueQz];
est=est./vecnorm(est,2,2);truth=truth./vecnorm(truth,2,2);
v=est(:,1).*truth(:,2:4)-truth(:,1).*est(:,2:4)-cross(est(:,2:4),truth(:,2:4),2);
w=sum(truth.*est,2);err=2*atan2d(vecnorm(v,2,2),abs(w))*3600;
% Right-error axes, signed, using quaternion log (canonical short arc).
signw=ones(size(w));signw(w<0)=-1;v=v.*signw;
n=vecnorm(v,2,2);scale=2*atan2d(n,abs(w))./max(n,eps)*3600;
e=v.*scale;
valid=T.Valid==1;
if any(valid)
    fprintf('Matched %d output epochs, valid %d, RMS %.3f arcsec, max %.3f arcsec (valid only)\n',height(T),nnz(valid),sqrt(mean(err(valid).^2)),max(err(valid),[],'omitnan'));
else
    warning('No valid fused outputs; plotting the internal estimate for diagnostics.');
end
haveUncertainty=all(ismember({'Attitude3SigmaMax_arcsec','Attitude3SigmaLimit_arcsec','ValidityReason'},T.Properties.VariableNames));
figure('Color','w');tiledlayout(3+haveUncertainty,1);
nexttile;plot(t,err);hold on;plot(t(~valid),err(~valid),'rx');ylabel('Attitude error (arcsec)');grid on;
nexttile;plot(t,T.OpticalAge_s);ylabel('Optical age (s)');grid on;
nexttile;plot(t,[T.NIS]);hold on;yline(16.27,'--');ylabel('Last NIS');grid on;
if haveUncertainty
    nexttile;
    plot(t,T.Attitude3SigmaMax_arcsec,'LineWidth',1.1);hold on;
    plot(t,T.Attitude3SigmaLimit_arcsec,'k--');
    over=string(T.ValidityReason)=="UNCERTAINTY_EXCEEDED";
    plot(t(over),T.Attitude3SigmaMax_arcsec(over),'rx');
    ylabel('Max 3\sigma (arcsec)');grid on;
    legend('Principal-axis uncertainty','Validity limit','Above limit','Location','best');
    title('Uncertainty-based attitude validity');
    fprintf('Uncertainty invalid: %d samples; valid fraction: %.2f%%\n',nnz(over),100*mean(valid));
    if any(over)
        fprintf('First uncertainty invalidation at %.2f s, optical age %.2f s\n',t(find(over,1)),T.OpticalAge_s(find(over,1)));
    end
end
xlabel('Simulation time (s)');
figure('Color','w');tiledlayout(3,1);
labels={'X','Y','Z'};sigma=[T.SigmaX_arcsec T.SigmaY_arcsec T.SigmaZ_arcsec];
for k=1:3
    nexttile;plot(t,e(:,k));hold on;plot(t,3*sigma(:,k),'--',t,-3*sigma(:,k),'--');ylabel([labels{k} ' error (arcsec)']);grid on;
end
xlabel('Simulation time (s)');
figure('Color','w');tiledlayout(3,1);
B=[T.BiasX_deg_h T.BiasY_deg_h T.BiasZ_deg_h];Btrue=[T.TrueBiasX_deg_h T.TrueBiasY_deg_h T.TrueBiasZ_deg_h];
for k=1:3
    nexttile;plot(t,B(:,k),t,Btrue(:,k),'--');ylabel([labels{k} ' bias (deg/h)']);grid on;legend('Estimated','Simulated truth');
end
xlabel('Simulation time (s)');
