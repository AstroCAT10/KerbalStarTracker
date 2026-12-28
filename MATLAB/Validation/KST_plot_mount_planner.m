function T = KST_plot_mount_planner(filename, targetSigma)
% Plot a single .mountplanner.csv file from KST prior-aware driven calibration.
% KST_plot_mount_planner('KST_....mountplanner.csv', 7)
% With no filename, select a file interactively. No toolboxes required.
if nargin < 1 || isempty(filename)
    [f,p] = uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.mountplanner.csv','Select mount planner log');
    if isequal(f,0), T = table(); return; end
    filename = fullfile(p,f);
end
if nargin < 2 || isempty(targetSigma), targetSigma = 7; end
T = readtable(filename);
required = {'Event','Mode','BlockStart','AcquisitionCount','PredictedSigma_arcsec', ...
    'ObservedSigma_arcsec','FitSigma_arcsec','RateX_deg_s','RateY_deg_s','RateZ_deg_s', ...
    'PredictedBlock_s','ObservedBlock_s','IndependentFraction','IndependentFeasible', ...
    'TargetFeasible','PrecisionGainPerSecond','DataOnlySigma_arcsec'};
assert(all(ismember(required,T.Properties.VariableNames)), 'Not a current KST mount planner log.');
event = string(T.Event);
B = T(event=="BASELINE",:);
R = T(event=="RECOMMENDED",:);
E = T(event=="EXECUTED",:);
O = T(event=="OBSERVED",:);
F = T(event=="CHECKPOINT",:);
C = T(event=="CANDIDATE",:);
figure('Name','KST prior-aware mounting planner','Color','w');
tiledlayout(3,1,'TileSpacing','compact');
nexttile; hold on; grid on;
plot(B.BlockStart+12,B.PredictedSigma_arcsec,'o--','DisplayName','Baseline forecast');
plot(R.BlockStart+12,R.PredictedSigma_arcsec,'d--','DisplayName','Recommended forecast');
plot(E.BlockStart+12,E.PredictedSigma_arcsec,'s-','DisplayName','Executed forecast');
plot(O.AcquisitionCount,O.ObservedSigma_arcsec,'x-','DisplayName','Measured gyro-slice model');
plot(F.AcquisitionCount,F.FitSigma_arcsec,'p-','LineWidth',1.5,'DisplayName','Actual nonlinear fit');
plot(F.AcquisitionCount,F.DataOnlySigma_arcsec,'^:','DisplayName','Actual data-only fit');
yline(targetSigma,':','DisplayName','Fit target');
ylabel('Mount 1\sigma (arcsec)'); title('Predicted information versus accepted sensor data');
legend('Location','best');
nexttile; hold on; grid on;
if ~isempty(E)
    stairs(E.BlockStart+1,E.RateX_deg_s,'-o','DisplayName','Executed X');
    stairs(E.BlockStart+1,E.RateY_deg_s,'-s','DisplayName','Executed Y');
    stairs(E.BlockStart+1,E.RateZ_deg_s,'-d','DisplayName','Executed Z');
end
if ~isempty(R)
    plot(R.BlockStart+1,R.RateX_deg_s,'o','MarkerFaceColor','none','DisplayName','Recommended X');
    plot(R.BlockStart+1,R.RateY_deg_s,'s','MarkerFaceColor','none','DisplayName','Recommended Y');
    plot(R.BlockStart+1,R.RateZ_deg_s,'d','MarkerFaceColor','none','DisplayName','Recommended Z');
end
ylabel('Plateau rate (deg/s)'); legend('Location','best');
nexttile; hold on; grid on;
plot(B.BlockStart+12,B.PredictedBlock_s,'o--','DisplayName','Baseline time model');
plot(R.BlockStart+12,R.PredictedBlock_s,'d--','DisplayName','Recommended time model');
plot(E.BlockStart+12,E.PredictedBlock_s,'s-','DisplayName','Executed time model');
plot(O.AcquisitionCount,O.ObservedBlock_s,'^-','DisplayName','Observed elapsed simulation time');
xlabel('Accepted intervals'); ylabel('Block time (s)'); legend('Location','best');
title('Predicted time includes final brake allowance; observed ends at last accepted pair');

if ~isempty(C)
    blocks = unique(C.BlockStart);
    figure('Name','KST candidate maneuver tradeoffs','Color','w');
    tiledlayout('flow','TileSpacing','compact');
    for k = 1:length(blocks)
        nexttile; hold on; grid on;
        X=C(C.BlockStart==blocks(k),:);
        ok=aslogical(X.IndependentFeasible);
        goal=aslogical(X.TargetFeasible);
        scatter(X.PredictedBlock_s(~ok),X.PredictedSigma_arcsec(~ok),18,[.6 .6 .6],'DisplayName','Below independent information floor');
        scatter(X.PredictedBlock_s(ok & ~goal),X.PredictedSigma_arcsec(ok & ~goal),20,'filled','DisplayName','Eligible');
        scatter(X.PredictedBlock_s(ok & goal),X.PredictedSigma_arcsec(ok & goal),20,'filled','DisplayName','Meets forecast target');
        d=R(R.BlockStart==blocks(k),:);
        plot(d.PredictedBlock_s,d.PredictedSigma_arcsec,'kp','MarkerSize',12,'LineWidth',1.5,'DisplayName','Recommended');
        d=B(B.BlockStart==blocks(k),:);
        plot(d.PredictedBlock_s,d.PredictedSigma_arcsec,'ks','MarkerSize',8,'LineWidth',1.5,'DisplayName','Baseline');
        title(sprintf('Block %d–%d',blocks(k)+1,blocks(k)+12));
        xlabel('Predicted seconds'); ylabel('Predicted mount 1\sigma (arcsec)');
        if k==1, legend('Location','best'); end
    end
end
fprintf('\nPlanner run: %s\n',filename);
if ~isempty(F)
    disp(F(:,{'AcquisitionCount','FitSigma_arcsec','DataOnlySigma_arcsec','FitStatus','PriorStatus','CheckpointAction'}));
end
end

function b=aslogical(x)
if isnumeric(x) || islogical(x), b=logical(x); else, b=string(x)=="1" | lower(string(x))=="true"; end
end
