%% Tracking mode performance; use the .tracking.csv session log from KSP
clear;clc;close all;
[f,p]=uigetfile('*.tracking.csv','Select a KST live tracking log');
if isequal(f,0),return;end
T=readtable(fullfile(p,f),'TextType','string');
if isempty(T),error('Empty log');end
t=T.WorkerStartRealtime_s-T.WorkerStartRealtime_s(1);
ok=T.Solved==1; track=T.Mode=="TRACKING" & ok;
acq=T.Mode=="ACQUISITION" & ok; reacq=T.Mode=="REACQUISITION" & ok;
assisted=T.Mode=="MEKF_TRACKING" & ok;
haveMekf=all(ismember({'MekfStatus','MekfPrior3Sigma_arcsec','MekfExtrap_s','MekfMaxGate_px','MekfTentative','MekfConfirmed','Mekf_s'},T.Properties.VariableNames));
fprintf('Completed frames: %d; solved %d; optical tracking %d; MEKF tracking %d; acquisition %d; reacquisition %d; failed %d\n',...
    height(T),nnz(ok),nnz(track),nnz(assisted),nnz(acq),nnz(reacq),nnz(~ok));
if nnz(assisted)>0,fprintf('MEKF tracking median solver time: %.4f s\n',median(T.Solver_s(assisted),'omitnan'));end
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
if haveMekf,plot(t,T.MekfConfirmed,'-','DisplayName','MEKF IDs confirmed');end
plot(t(~ok),zeros(nnz(~ok),1),'rx','DisplayName','Failed');ylabel('Stars');legend('Location','best');grid on;
nexttile;hold on;
scatter(t(track),T.RMS_arcsec(track),30,'filled','DisplayName','Optical tracking');
scatter(t(assisted),T.RMS_arcsec(assisted),30,'filled','DisplayName','MEKF tracking');
scatter(t(acq),T.RMS_arcsec(acq),30,'filled','DisplayName','Acquisition');
scatter(t(reacq),T.RMS_arcsec(reacq),40,'d','filled','DisplayName','Reacquisition');
ylabel('Fit RMS (arcsec)');xlabel('Elapsed wall time (s)');legend('Location','best');grid on;
title(tl,'KST live optical tracker (residual is not ground-truth error)');

if haveMekf
    fprintf('MEKF prior outcomes (including fallbacks):\n');
    [labels,~,idx]=unique(string(T.MekfStatus));disp(table(labels,accumarray(idx,1),'VariableNames',{'MekfStatus','Count'}));
    figure('Color','w','Name','MEKF assisted matching');tiledlayout(4,1,'TileSpacing','compact');
    nexttile;plot(t,T.MekfPrior3Sigma_arcsec);ylabel('Prior 3-sigma (arcsec)');grid on;
    nexttile;plot(t,T.MekfMaxGate_px);ylabel('Max ellipse radius (px)');grid on;
    nexttile;plot(t,T.MekfTentative,t,T.MekfConfirmed);grid on;ylabel('IDs');legend('Tentative','Verified');
    nexttile;plot(t,T.MekfExtrap_s);hold on;plot(t,T.Mekf_s);legend('Prediction extrapolation (sim s)','MEKF matching (wall s)');
    ylabel('Time (s)');xlabel('Elapsed wall time (s)');grid on;
end

%% Predictive ROI detector diagnostics (new logs; old logs still work)
if all(ismember({'DetectorMode','RoiStatus','RoiWindows','RoiWorkPixels','RoiDetection_s',...
        'RoiAttempt_s','FullDetection_s','RoiMatched','RoiCompareAngle_arcsec',...
        'RoiCompareCentroidRMS_px','RoiSharedIds','RoiCompareStatus'},T.Properties.VariableNames))
    roi=T.DetectorMode=="ROI" & ok;
    fallback=T.DetectorMode=="FULL_FALLBACK";
    full=T.DetectorMode=="FULL";
    compare=roi & T.RoiCompareStatus=="SOLVED";
    attempted=roi|fallback;
    fprintf('\nPredictive ROI: %d accepted, %d fallback, %d full-only frames\n',nnz(roi),nnz(fallback),nnz(full));
    if nnz(attempted)>0
        fprintf('ROI acceptance among attempts: %.2f %%\n',100*nnz(roi)/nnz(attempted));
    end
    if nnz(roi)>0
        fprintf('Accepted ROI median detector time: %.4f s; median complete attempt: %.4f s\n',...
            median(T.RoiDetection_s(roi),'omitnan'),median(T.RoiAttempt_s(roi),'omitnan'));
    end
    fd=T.FullDetection_s>0;
    if nnz(fd)>0
        fprintf('Median full-frame detection time: %.4f s\n',median(T.FullDetection_s(fd),'omitnan'));
    end
    if nnz(roi)>0 && nnz(fd)>0
        fprintf('Median full/ROI detector time ratio: %.2fx\n',...
            median(T.FullDetection_s(fd),'omitnan')/median(T.RoiDetection_s(roi),'omitnan'));
    end
    if nnz(compare)>0
        fprintf('Same-image shadow comparisons: %d; quaternion difference RMS %.3f arcsec; median shared centroid RMS %.5f px\n',...
            nnz(compare),sqrt(mean(T.RoiCompareAngle_arcsec(compare).^2,'omitnan')),...
            median(T.RoiCompareCentroidRMS_px(compare),'omitnan'));
        fprintf('Same-image median shared IDs: %.0f\n',median(T.RoiSharedIds(compare),'omitnan'));
        fprintf('Shadow comparison performs both detectors; do NOT use it for live frame-rate benchmarking.\n');
    end
    [labels,~,idx]=unique(string(T.RoiStatus));disp(table(labels,accumarray(idx,1),'VariableNames',{'RoiStatus','Count'}));
    figure('Color','w','Name','Predictive ROI diagnostics');tlr=tiledlayout(4,1,'TileSpacing','compact');
    nexttile;hold on
    scatter(t(roi),T.RoiDetection_s(roi),18,'filled','DisplayName','ROI accepted');
    scatter(t(fallback),T.RoiDetection_s(fallback),24,'x','DisplayName','Rejected ROI attempt');
    scatter(t(fd),T.FullDetection_s(fd),18,'filled','DisplayName','Full-frame detection (incl. shadow)');
    plot(t,T.WorkerToPublish_s,':','DisplayName','Worker-to-publish');
    ylabel('Wall time (s)');legend('Location','best');grid on
    nexttile;hold on
    plot(t,T.RoiWindows,'DisplayName','Projected windows');
    plot(t,T.RoiMatched,'DisplayName','ROI solution matches');
    plot(t,T.Matched,'DisplayName','Published matches');ylabel('Stars');legend('Location','best');grid on
    nexttile;hold on
    scatter(t(roi),100*T.RoiWorkPixels(roi)./(T.Width(roi).*T.Height(roi)),18,'filled','DisplayName','Accepted');
    scatter(t(fallback),100*T.RoiWorkPixels(fallback)./(T.Width(fallback).*T.Height(fallback)),24,'x','DisplayName','Fallback');
    ylabel('Planned residual work (%)');legend('Location','best');grid on
    nexttile;hold on
    if nnz(compare)>0
        yyaxis left;scatter(t(compare),T.RoiCompareAngle_arcsec(compare),18,'filled');ylabel('ROI/full angle (arcsec)');
        yyaxis right;scatter(t(compare),T.RoiCompareCentroidRMS_px(compare),18,'filled');ylabel('Shared centroid RMS (px)');
    else
        text(.5,.5,'Enable shadow comparison for same-frame accuracy diagnostics','Units','normalized','HorizontalAlignment','center');
    end
    xlabel('Elapsed wall time (s)');grid on
    title(tlr,'Predictive ROI performance (shadow difference is not truth error)');
end
