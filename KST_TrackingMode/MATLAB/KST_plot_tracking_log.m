%% Tracking mode performance; use the .tracking.csv session log from KSP
clear;clc;close all;
[f,p]=uigetfile('*.tracking.csv','Select a KST live tracking log');
if isequal(f,0),return;end
T=readtable(fullfile(p,f),'TextType','string');
if isempty(T),error('Empty log');end
t=T.WorkerStartRealtime_s-T.WorkerStartRealtime_s(1);
ok=T.Solved==1; track=T.Mode=="TRACKING" & ok;
acq=T.Mode=="ACQUISITION" & ok; reacq=T.Mode=="REACQUISITION" & ok;
fprintf('Completed frames: %d; solved %d; tracking %d; acquisition %d; reacquisition %d; failed %d\n',...
    height(T),nnz(ok),nnz(track),nnz(acq),nnz(reacq),nnz(~ok));
if nnz(track)>0,fprintf('Tracking median solver time: %.4f s\n',median(T.Solver_s(track),'omitnan'));end
if nnz(acq|reacq)>0,fprintf('Acquisition/reacquisition median solver time: %.4f s\n',median(T.Solver_s(acq|reacq),'omitnan'));end
fprintf('Median detection time: %.4f s; worker-to-publish: %.4f s\n',...
    median(T.Detection_s,'omitnan'),median(T.WorkerToPublish_s,'omitnan'));
if height(T)>1
    dt=diff(T.WorkerStartRealtime_s);dt=dt(dt>0);
    fprintf('Median start-to-start rate: %.2f Hz (wall clock)\n',1/median(dt,'omitnan'));
end
figure('Color','w','Name','KST tracking performance');
tl=tiledlayout(3,1,'TileSpacing','compact');
nexttile;hold on;plot(t,T.Detection_s,'-','DisplayName','Centroid detection');
plot(t,T.Solver_s,'-','DisplayName','Attitude solver');
plot(t,T.WorkerToPublish_s,':','DisplayName','Worker-to-publish');
ylabel('Time (s)');legend('Location','best');grid on;
nexttile;hold on;
plot(t, T.Matched,'-','DisplayName','Final matched IDs');
plot(t, T.PriorMatches,'-','DisplayName','Inherited IDs');
plot(t(~ok),zeros(nnz(~ok),1),'rx','DisplayName','Failed');ylabel('Stars');legend('Location','best');grid on;
nexttile;hold on;
scatter(t(track),T.RMS_arcsec(track),30,'filled','DisplayName','Tracking');
scatter(t(acq),T.RMS_arcsec(acq),30,'filled','DisplayName','Acquisition');
scatter(t(reacq),T.RMS_arcsec(reacq),40,'d','filled','DisplayName','Reacquisition');
ylabel('Fit RMS (arcsec)');xlabel('Elapsed wall time (s)');legend('Location','best');grid on;
title(tl,'KST live optical tracker (residual is not ground-truth error)');
