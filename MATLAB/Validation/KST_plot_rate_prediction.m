%% KST angular velocity prediction and moving reference validation
% Use the new control CSV with matching gyro truth log. Truth is OFFLINE only.
clear;clc;close all
[f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select rate-prediction-enabled control log');
if isequal(f,0),return;end
C=readtable(fullfile(p,f),'TextType','string');
assert(ismember('RatePredictionMode',C.Properties.VariableNames),'Use the new rate prediction log.');
H=C(C.Event=="HOLD",:);assert(~isempty(H),'No HOLD rows.');
[g,gp]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.gyro.csv','Select matching gyro truth log (optional)');
t=H.UT_s-H.UT_s(1);age=H.UT_s-H.LastOpticalUT_s;
raw=H{:,{'RateX_deg_s','RateY_deg_s','RateZ_deg_s'}};
candidate=H{:,{'AssistedRateX_deg_s','AssistedRateY_deg_s','AssistedRateZ_deg_s'}};
used=H{:,{'FeedbackRateX_deg_s','FeedbackRateY_deg_s','FeedbackRateZ_deg_s'}};
cor=H{:,{'ControlRateCorrectionX_deg_s','ControlRateCorrectionY_deg_s','ControlRateCorrectionZ_deg_s'}};
endcor=H{:,{'EndRateCorrectionX_deg_s','EndRateCorrectionY_deg_s','EndRateCorrectionZ_deg_s'}};
future=H{:,{'FutureRateCorrectionX_deg_s','FutureRateCorrectionY_deg_s','FutureRateCorrectionZ_deg_s'}};
wr=H{:,{'ReferenceRateX_deg_s','ReferenceRateY_deg_s','ReferenceRateZ_deg_s'}};
ar=H{:,{'ReferenceAccelX_deg_s2','ReferenceAccelY_deg_s2','ReferenceAccelZ_deg_s2'}};
wd=H{:,{'DesiredRateX_deg_s','DesiredRateY_deg_s','DesiredRateZ_deg_s'}};
valid=H.RatePredictionCandidateValid==1&all(isfinite(candidate),2);
applied=H.RatePredictionApplied==1;
qref=H{:,{'TargetQw','TargetQx','TargetQy','TargetQz'}};
qe=H{:,{'EstimateQw','EstimateQx','EstimateQy','EstimateQz'}};
goal=H{:,{'GoalQw','GoalQx','GoalQy','GoalQz'}};
trueRate=nan(height(H),3);trueTrack=nan(height(H),1);trueGoal=trueTrack;nav=trueTrack;
if ~isequal(g,0)
    G=sortrows(readtable(fullfile(gp,g),'TextType','string'),'UT_s');
    qg=G{:,{'TrueQw','TrueQx','TrueQy','TrueQz'}};
    % Symmetric quaternion difference in the TRUE center-body tangent;
    % a 20ms centered window approximates instantaneous angular rate.
    % Reject missing truth, mismatched sensor epochs, saturation or gaps.
    dt=.01;
    for i=1:height(H)
        qt=truthAt(G,qg,H.UT_s(i),H.SensorEpoch(i));
        qm=truthAt(G,qg,H.UT_s(i)-dt,H.SensorEpoch(i));
        qp=truthAt(G,qg,H.UT_s(i)+dt,H.SensorEpoch(i));
        if all(isfinite(qt))
            trueTrack(i)=norm(rightErrorDeg(qref(i,:),qt))*3600;
            trueGoal(i)=norm(rightErrorDeg(goal(i,:),qt))*3600;
            nav(i)=norm(rightErrorDeg(qe(i,:),qt))*3600;
            if all(isfinite([qm,qp]))
                trueRate(i,:)=(rightErrorDeg(qt,qp)-rightErrorDeg(qt,qm))/(2*dt);
            end
        end
    end
end
match=valid&all(isfinite(trueRate),2)&all(isfinite(raw),2);
rawerr=raw-trueRate;assistErr=candidate-trueRate;usedErr=used-trueRate;
mask=H.GuidanceMode=="QUINTIC"&H.GuidanceComplete==0;
fprintf('Candidate valid %d/%d; applied %d/%d; midpoint age median %.3f ms\n',...
    nnz(valid),height(H),nnz(applied),height(H),1000*median(H.RateMidpointAge_s,'omitnan'));
disp(groupsummary(H,'RatePredictionStatus'));
if any(valid)
    fprintf('Median / peak correction %.6f / %.6f deg/s\n',median(vecnorm(cor(valid,:),2,2)),max(vecnorm(cor(valid,:),2,2)));
    fprintf('Max candidate consistency residual %.3g deg/s\n',max(vecnorm((raw(valid,:)+cor(valid,:))-candidate(valid,:),2,2)));
    fprintf('Max integral consistency residual %.3g deg/s\n',max(vecnorm(endcor(valid,:)+future(valid,:)-cor(valid,:),2,2)));
end
if any(applied)
    fprintf('Max active feedback residual %.3g deg/s\n',max(vecnorm(used(applied,:)-candidate(applied,:),2,2)));
end
if any(~applied)
    fprintf('Max non-active feedback residual %.3g deg/s\n',max(vecnorm(used(~applied,:)-raw(~applied,:),2,2)));
end
reportRates('All matched candidate rows',match,rawerr,assistErr,usedErr);
reportRates('Moving reference, optical age <= 2s',match&mask&age<=2,rawerr,assistErr,usedErr);
reportRates('Endpoint / fixed hold, optical age <= 2s',match&~mask&age<=2,rawerr,assistErr,usedErr);
plans=unique(H.GuidanceStartUT_s(H.GuidanceMode=="QUINTIC"),'stable');
for j=1:numel(plans)
    zm=H.GuidanceMode=="QUINTIC"&H.GuidanceStartUT_s==plans(j);
    m=zm&mask;z=m&match&age<=2;
    fprintf('\nPlan %d: duration %.3f s; moving rows %d; endpoint logged %d\n',j,H.GuidanceDuration_s(find(zm,1)),nnz(m),any(zm&H.GuidanceComplete==1));
    reportRates('Healthy optical moving rows',z,rawerr,assistErr,usedErr);
    reportScalar('True moving attitude tracking (arcsec)',trueTrack(m));
    reportScalar('True moving attitude tracking, age <= 2s (arcsec)',trueTrack(m&age<=2));
    reportScalar('True endpoint hold (arcsec)',trueGoal(zm&H.GuidanceComplete==1));
    % For a single fixed-axis quintic with small tracking errors, the desired
    % gyro axes and actual gyro axes are nearly coincident. Fit the along-axis
    % rate error to prescribed acceleration; slope has units of seconds.
    % A positive delay corresponds to a NEGATIVE slope of (estimated-true).
    if nnz(z)>10
        ax=mean(wr(z,:),1);if norm(ax)>1e-9
            ax=ax/norm(ax);a=ar(z,:)*ax(:);A=[a ones(nnz(z),1)];
            if max(a)-min(a)>1e-6
                b0=A\(rawerr(z,:)*ax(:));b1=A\(assistErr(z,:)*ax(:));
                fprintf('Approx. acceleration-correlated delay raw / candidate: %.3f / %.3f ms\n',-1000*b0(1),-1000*b1(1));
            end
        end
    end
    fprintf('Rate / accel / command limited rows: %d / %d / %d\n',nnz(H.RateLimited(zm)),nnz(H.AccelLimited(zm)),nnz(H.CommandLimited(zm)));
end
stops=C(C.Event=="STOP"|C.Event=="PRED_REJECT"|C.Event=="RATE_REJECT",{'Event','UT_s','Reason'});
if ~isempty(stops),disp(stops);end

figure('Color','w','Name','Acceleration-assisted angular velocity prediction');tiledlayout(5,1,'TileSpacing','compact')
nexttile;plot(t,vecnorm(rawerr,2,2),t,vecnorm(assistErr,2,2),t,vecnorm(usedErr,2,2),':');legend('Raw gyro rate error','Candidate rate error','Feedback rate error');ylabel('deg/s');grid on
nexttile;plot(t,cor);legend('X','Y','Z');ylabel('Control rate correction (deg/s)');grid on
nexttile;plot(t,vecnorm(endcor,2,2),t,vecnorm(future,2,2),t,vecnorm(cor,2,2),'--');legend('Mean to sample end','End to control','Total');ylabel('deg/s');grid on
nexttile;plot(t,H.RateMidpointAge_s*1000);ylabel('Midpoint age (ms)');grid on
nexttile;stairs(t,valid);hold on;stairs(t,applied,':');legend('Candidate valid','Used for control');ylabel('Flag');ylim([-.1 1.1]);xlabel('Simulation time (s)');grid on

figure('Color','w','Name','Guidance validation with rate prediction');tiledlayout(4,1,'TileSpacing','compact')
nexttile;plot(t,H.Error_deg*3600,t,trueTrack,'--');legend('Estimated target tracking error','True target tracking error');ylabel('Arcsec');grid on
nexttile;plot(t,vecnorm(wr,2,2),t,vecnorm(wd,2,2),'--',t,vecnorm(raw,2,2),':',t,vecnorm(used,2,2));legend('Reference','Desired','Raw gyro','Selected feedback');ylabel('Rate norm (deg/s)');grid on
nexttile;plot(t,H{:,{'PitchCmd','YawCmd','RollCmd'}});legend('Pitch','Yaw','Roll');ylabel('Normalized command');grid on
nexttile;plot(t,H.Sample3Sigma_arcsec,t,H.Predicted3Sigma_arcsec,t,nav,':');legend('Sample 3sigma','Selected predicted 3sigma','Navigation truth error');ylabel('Arcsec');xlabel('Simulation time (s)');grid on

function reportRates(name,z,raw,cand,used)
if ~any(z),return;end
fprintf('%s, N=%d, vector rate RMS raw / candidate / selected: %.6f / %.6f / %.6f deg/s\n',...
    name,nnz(z),sqrt(mean(sum(raw(z,:).^2,2))),sqrt(mean(sum(cand(z,:).^2,2))),sqrt(mean(sum(used(z,:).^2,2))));
end
function reportScalar(name,x)
x=x(isfinite(x));if isempty(x),return;end
fprintf('%s: RMS %.3f, median %.3f, max %.3f (N=%d)\n',name,sqrt(mean(x.^2)),median(x),max(x),numel(x));
end
function v=rightErrorDeg(a,b)
v=nan(1,3);if any(~isfinite([a,b]))||norm(a)==0||norm(b)==0,return;end
a=a/norm(a);b=b/norm(b);av=-a(2:4);bv=b(2:4);
w=a(1)*b(1)-dot(av,bv);v=a(1)*bv+b(1)*av+cross(av,bv);
if w<0,w=-w;v=-v;end
n=norm(v);if n<1e-15,v=2*v*180/pi;else,v=v/n*(2*atan2d(n,w));end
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
