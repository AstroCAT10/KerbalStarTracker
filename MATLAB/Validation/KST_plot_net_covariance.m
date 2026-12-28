function KST_plot_net_covariance(controlFile,gyroFile)
% Disturbance-aware controller covariance diagnostics.
% Optional gyro truth is ONLY for validation, never used in flight control.
% Call with (controlFile,'') to skip the optional gyro file picker.
if nargin<1 || isempty(controlFile)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Net covariance control log');
    if isequal(f,0),return;end
    controlFile=fullfile(p,f);
end
if nargin<2
    [g,gp]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.gyro.csv','Matching gyro truth log (optional)');
    if isequal(g,0),gyroFile='';else,gyroFile=fullfile(gp,g);end
end
C=readtable(controlFile,'TextType','string');
assert(ismember('NetCovarianceValid',C.Properties.VariableNames),'Requires new net covariance CSV.');
H=C(ismember(C.Event,["HOLD","PRED_REJECT","RATE_REJECT"]),:);
assert(~isempty(H),'No control evaluation rows.');
start=H.BurnStartUT_s(isfinite(H.BurnStartUT_s));
if isempty(start)
    t=H.UT_s-H.UT_s(1);xtext='Simulation time from first hold (s)';
else
    t=H.UT_s-start(1);xtext='Simulation time from ignition (s)';
end
scope=H.NetPredictionInScope==1;
valid=scope&H.NetCovarianceValid==1&isfinite(H.NetCovariance3Sigma_arcsec);
selected=scope&H.NetCovarianceApplied==1;
net=H.NetCovariance3Sigma_arcsec;net(~valid)=NaN;
legacy=H.ConstantRate3Sigma_arcsec;legacy(~scope)=NaN;
gate=H.Predicted3Sigma_arcsec;gate(~scope)=NaN;
assert(all(H.NetPredictionApplied(selected)==1),'Net gate selected without matching quaternion.');
assert(all(valid(selected)),'Net gate selected without valid covariance.');
assert(all(abs(gate(selected)-net(selected))<1e-6),'Gate does not match net candidate.');
fallback=scope&~selected&isfinite(gate)&isfinite(legacy);
assert(all(abs(gate(fallback)-legacy(fallback))<1e-6),'In-scope fallback does not match legacy gate.');
err=nan(height(H),1);nees=err;sampleErr=err;sampleNees=err;
if ~isempty(gyroFile)
    G=sortrows(readtable(gyroFile,'TextType','string'),'UT_s');
    qg=G{:,{'TrueQw','TrueQx','TrueQy','TrueQz'}};
    qa=H{:,{'NetQw','NetQx','NetQy','NetQz'}};
    qs=H{:,{'SampleQw','SampleQx','SampleQy','SampleQz'}};
    pa=H{:,{'AssistedPxx_arcsec2','AssistedPxy_arcsec2','AssistedPxz_arcsec2','AssistedPyy_arcsec2','AssistedPyz_arcsec2','AssistedPzz_arcsec2'}};
    ps=H{:,{'SamplePxx_arcsec2','SamplePxy_arcsec2','SamplePxz_arcsec2','SamplePyy_arcsec2','SamplePyz_arcsec2','SamplePzz_arcsec2'}};
    for i=1:height(H)
        if ~scope(i),continue;end
        qt=truthAt(G,qg,H.UT_s(i),H.SensorEpoch(i));
        if valid(i)&&all(isfinite(qt))&&all(isfinite(qa(i,:)))
            v=rightErrorArcsec(qa(i,:),qt);err(i)=norm(v);nees(i)=stat(v,pa(i,:));
        end
        qt=truthAt(G,qg,H.SampleUT_s(i),H.SensorEpoch(i));
        if all(isfinite(qt))&&all(isfinite(qs(i,:)))
            v=rightErrorArcsec(qs(i,:),qt);sampleErr(i)=norm(v);sampleNees(i)=stat(v,ps(i,:));
        end
    end
    if ~any(isfinite(err)),warning('No matching gyro truth at candidate epochs. Check file and sensor epoch.');end
end
fprintf('In-scope evaluations %d | valid net covariance %d | gate selected %d\n',nnz(scope),nnz(valid),nnz(selected));
if any(valid)
    fprintf('Median legacy/net 3sigma %.3f / %.3f arcsec; max net %.3f\n',...
        median(legacy(valid)),median(net(valid)),max(net(valid)));
    fprintf('Median acceleration model sigma %.4f deg/s^2; median rate 3sigma bound %.4f deg/s\n',...
        median(H.NetCovarianceResidual_deg_s2(valid)),median(H.NetCovarianceRate3Sigma_deg_s(valid)));
end
report('Sample attitude (sample epoch)',sampleNees);report('Net attitude (control epoch)',nees);
% Single-sample chi-square intervals; rows are temporally correlated.
disp(groupsummary(H(scope,:),'NetCovarianceStatus'));
stops=C(ismember(C.Event,["STOP","PRED_REJECT","RATE_REJECT"]),{'Event','UT_s','Reason'});
if ~isempty(stops),disp(stops);end
figure('Color','w','Name','KST net covariance validity');
tiledlayout(4,1,'TileSpacing','compact');
nexttile;sample=H.Sample3Sigma_arcsec;sample(~scope)=NaN;
plot(t,sample,t,legacy,t,net,t,gate,':','LineWidth',1.1);hold on
plot(t,err,'k');plot(t,H.NetCovarianceLimit_arcsec,'--r');
legend('Sample 3sigma','Legacy 3sigma','Net 3sigma','Selected gate','Net truth error','Control limit','Location','best');
ylabel('Arcsec');grid on
nexttile;parts=H{:,{'StateSigma_arcsec','GyroSigma_arcsec','ModelSigma_arcsec','BiasWalkSigma_arcsec'}};
parts(~valid,:)=NaN;plot(t,parts);
legend('Sample state','Reused gyro','Net acceleration model','Future bias walk','Location','best');ylabel('Principal 1sigma (arcsec)');grid on
nexttile;yyaxis left;stairs(t,H.BurnThrottleCmd);ylabel('Throttle');ylim([-.05 1.05]);
yyaxis right;stairs(t,valid);hold on;stairs(t,selected,'--');stairs(t,H.NetPredictionGuarded,':');
ylim([-.05 1.05]);ylabel('Flags');legend('Throttle','Net covariance valid','Gate selected','Throttle guard','Location','best');grid on
nexttile;plot(t,sampleNees,t,nees);hold on;yline(7.814728,'--','95%');yline(11.344867,':','99%');
legend('Sample NEES','Net NEES','Location','best');ylabel('Attitude NEES');xlabel(xtext);grid on

figure('Color','w','Name','KST disturbance covariance budget');
tiledlayout(4,1,'TileSpacing','compact');
nexttile;plot(t,H.NetCovariancePeakWheel_deg_s2,t,H.NetPeakAccel_deg_s2,t,H.NetCovarianceFilteredWheel_deg_s2);
legend('Prediction wheel peak','Net peak','Filtered observer wheel norm','Location','best');ylabel('deg/s^2');grid on
nexttile;plot(t,H{:,{'NetCovarianceWhite_deg_s2','NetCovarianceQuantization_deg_s2','NetCovarianceObserverBiasWalk_deg_s2',...
    'NetCovarianceInitialization_deg_s2','NetCovarianceWheel_deg_s2','NetCovarianceVariation_deg_s2','NetCovarianceMismatch_deg_s2','NetCovarianceFloor_deg_s2'}});
hold on;plot(t,H.NetCovarianceResidual_deg_s2,'k','LineWidth',1.4);
legend('Observer white','Quantization','Observer bias walk','Initialization','Wheel','Variation','Mismatch','Floor','Total (correlated sum)','Location','best');
ylabel('Acceleration sigma (deg/s^2)');grid on
nexttile;yyaxis left;plot(t,H.NetCovarianceObserverLag_s,t,H.NetEstimateAge_s);ylabel('Seconds');
yyaxis right;plot(t,H.NetCovarianceInitialWeight);ylabel('Initial weight');
legend('Observer lag bound','Estimate age','Startup weight','Location','best');grid on
nexttile;plot(t,H.NetCovarianceRate3Sigma_deg_s);ylabel('Rate 3sigma bound (deg/s)');grid on;xlabel(xtext)
% Gyro CSV IdealX/Y/Z are interval-average rates, so they are not
% instantaneous endpoint truth for the rate-feedback prediction.
end

function report(name,x)
x=x(isfinite(x));if isempty(x),return;end
fprintf('%s: mean NEES %.3f; median %.3f; <=95%% %.2f%%; <=99%% %.2f%% (N=%d, correlated rows)\n',...
    name,mean(x),median(x),100*mean(x<=7.814728),100*mean(x<=11.344867),numel(x));
end
function out=stat(v,p)
out=NaN;if any(~isfinite(p)),return;end
P=[p(1) p(2) p(3);p(2) p(4) p(5);p(3) p(5) p(6)];
[L,k]=chol(P,'lower');if k~=0,return;end
u=L\v(:);out=dot(u,u);
end
function v=rightErrorArcsec(a,b)
a=a/norm(a);b=b/norm(b);av=-a(2:4);bv=b(2:4);
w=a(1)*b(1)-dot(av,bv);v=a(1)*bv+b(1)*av+cross(av,bv);
if w<0,w=-w;v=-v;end
n=norm(v);if n<1e-15,v=2*v*(180/pi)*3600;else,v=v/n*(2*atan2d(n,w)*3600);end
end
function q=truthAt(G,qg,ut,epoch)
q=nan(1,4);j=find(G.UT_s<=ut+1e-9,1,'last');
if isempty(j)||G.Epoch(j)~=epoch||G.Saturated(j)~=0,return;end
if abs(ut-G.UT_s(j))<1e-8,q=qg(j,:);return;end
if j==height(G)||G.Epoch(j+1)~=epoch||G.Saturated(j+1)~=0,return;end
dt=G.UT_s(j+1)-G.UT_s(j);a=(ut-G.UT_s(j))/dt;
if dt<=0||dt>.05||a<0||a>1,return;end
x=qg(j,:)/norm(qg(j,:));y=qg(j+1,:)/norm(qg(j+1,:));c=dot(x,y);
if c<0,c=-c;y=-y;end
if c>.999999999,q=(1-a)*x+a*y;else,w=acos(max(-1,min(1,c)));q=(sin((1-a)*w)*x+sin(a*w)*y)/sin(w);end
q=q/norm(q);
end
