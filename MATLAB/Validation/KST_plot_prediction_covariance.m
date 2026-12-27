%% KST acceleration-assisted covariance diagnostics (new-schema CSV)
clear;clc;close all
[f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select covariance-enabled control log');
if isequal(f,0),return;end
C=readtable(fullfile(p,f),'TextType','string');
assert(ismember('Assisted3Sigma_arcsec',C.Properties.VariableNames),'Use new covariance log.');
[g,gp]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.gyro.csv','Select matching gyro truth log (optional)');
H=C(C.Event=="HOLD",:);assert(~isempty(H),'No hold data');
t=H.UT_s-H.UT_s(1);
valid=H.CovarianceStatus=="VALID"&isfinite(H.Assisted3Sigma_arcsec);
err=nan(height(H),1);nees=err;sampleErr=err;sampleNees=err;
if ~isequal(g,0)
    G=sortrows(readtable(fullfile(gp,g),'TextType','string'),'UT_s');
    qg=G{:,{'TrueQw','TrueQx','TrueQy','TrueQz'}};
    qa=H{:,{'AssistedQw','AssistedQx','AssistedQy','AssistedQz'}};
    qs=H{:,{'SampleQw','SampleQx','SampleQy','SampleQz'}};
    pa=H{:,{'AssistedPxx_arcsec2','AssistedPxy_arcsec2','AssistedPxz_arcsec2','AssistedPyy_arcsec2','AssistedPyz_arcsec2','AssistedPzz_arcsec2'}};
    ps=H{:,{'SamplePxx_arcsec2','SamplePxy_arcsec2','SamplePxz_arcsec2','SamplePyy_arcsec2','SamplePyz_arcsec2','SamplePzz_arcsec2'}};
    for i=1:height(H)
        qt=truthAt(G,qg,H.UT_s(i),H.SensorEpoch(i));
        if valid(i)&&all(isfinite(qt))&&all(isfinite(qa(i,:)))
            v=rightErrorArcsec(qa(i,:),qt);err(i)=norm(v);nees(i)=stat(v,pa(i,:));
        end
        qt=truthAt(G,qg,H.SampleUT_s(i),H.SensorEpoch(i));
        if all(isfinite(qt))&&all(isfinite(qs(i,:)))
            v=rightErrorArcsec(qs(i,:),qt);sampleErr(i)=norm(v);sampleNees(i)=stat(v,ps(i,:));
        end
    end
end
fprintf('Candidate covariance valid: %d/%d | used for gate: %d\n',nnz(valid),height(H),nnz(H.CovarianceApplied));
if any(valid)
    fprintf('Median legacy/assisted 3sigma %.3f / %.3f arcsec\n',median(H.ConstantRate3Sigma_arcsec(valid)),median(H.Assisted3Sigma_arcsec(valid)));
    fprintf('Maximum assisted 3sigma %.3f arcsec\n',max(H.Assisted3Sigma_arcsec(valid)));
end
report('Sample attitude',sampleNees);report('Assisted attitude',nees)
disp(groupsummary(H,'CovarianceStatus'));
stops=C(C.Event=="STOP"|C.Event=="PRED_REJECT",{'Event','UT_s','Reason'});
if ~isempty(stops),disp(stops);end
figure('Color','w','Name','Acceleration-assisted covariance validation');tiledlayout(4,1,'TileSpacing','compact')
nexttile;plot(t,H.Sample3Sigma_arcsec,t,H.ConstantRate3Sigma_arcsec,t,H.Assisted3Sigma_arcsec,t,H.Predicted3Sigma_arcsec,':');hold on
plot(t,err,'k');legend('Sample 3sigma','Legacy 3sigma','Assisted 3sigma','Gate selected 3sigma','Assisted truth error');ylabel('Arcsec');grid on
nexttile;plot(t,H{:,{'StateSigma_arcsec','GyroSigma_arcsec','ModelSigma_arcsec','BiasWalkSigma_arcsec'}});legend('State','Reused gyro','Acceleration model','Future bias walk');ylabel('Principal 1sigma (arcsec)');grid on
nexttile;plot(t,H.ResidualAccelerationSigma_deg_s2,t,H.PeakModelAcceleration_deg_s2);hold on;stairs(t,H.OnsetGuard,':');legend('Residual sigma','Model peak','Target onset guard');ylabel('deg/s² / flag');grid on
nexttile;plot(t,sampleNees,t,nees);hold on;yline(7.814728,'--','95%');yline(11.344867,':','99%');legend('Sample NEES','Assisted NEES','Location','best');ylabel('Attitude NEES');xlabel('Simulation time (s)');grid on
function report(name,x)
x=x(isfinite(x));if isempty(x),return;end
fprintf('%s: mean NEES %.3f; median %.3f; %% <= 95%% ellipsoid %.2f; %% <= 99%% ellipsoid %.2f (N=%d)\n',...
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
