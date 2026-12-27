%% Time-varying attitude reference validation (guidance schema)
clear;clc;close all
[f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select guidance-enabled control log');
if isequal(f,0),return;end
C=readtable(fullfile(p,f),'TextType','string');
assert(ismember('GuidanceMode',C.Properties.VariableNames),'Use a guidance-enabled log.');
H=C(C.Event=="HOLD",:);assert(~isempty(H),'No controller HOLD rows.');
[g,gp]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.gyro.csv','Select matching gyro truth log (optional)');
t=H.UT_s-H.UT_s(1);
qref=H{:,{'TargetQw','TargetQx','TargetQy','TargetQz'}};
qe=H{:,{'EstimateQw','EstimateQx','EstimateQy','EstimateQz'}};
goal=H{:,{'GoalQw','GoalQx','GoalQy','GoalQz'}};
trueTrack=nan(height(H),1);nav= trueTrack;trueGoal=trueTrack;
estTrack=trueTrack;estGoal=trueTrack;remain=trueTrack;
for i=1:height(H)
    estTrack(i)=distance(qe(i,:),qref(i,:));
    estGoal(i)=distance(qe(i,:),goal(i,:));
    remain(i)=distance(qref(i,:),goal(i,:));
end
if ~isequal(g,0)
    G=sortrows(readtable(fullfile(gp,g),'TextType','string'),'UT_s');
    qg=G{:,{'TrueQw','TrueQx','TrueQy','TrueQz'}};
    for i=1:height(H)
        qt=truthAt(G,qg,H.UT_s(i),H.SensorEpoch(i));
        trueTrack(i)=distance(qt,qref(i,:));
        trueGoal(i)=distance(qt,goal(i,:));
        nav(i)=distance(qe(i,:),qt)*3600;
    end
end
r=H{:,{'ReferenceRateX_deg_s','ReferenceRateY_deg_s','ReferenceRateZ_deg_s'}};
a=H{:,{'ReferenceAccelX_deg_s2','ReferenceAccelY_deg_s2','ReferenceAccelZ_deg_s2'}};
w=H{:,{'RateX_deg_s','RateY_deg_s','RateZ_deg_s'}};
wd=H{:,{'DesiredRateX_deg_s','DesiredRateY_deg_s','DesiredRateZ_deg_s'}};
ac=H{:,{'DesiredAccelX_deg_s2','DesiredAccelY_deg_s2','DesiredAccelZ_deg_s2'}};
active=H.GuidanceMode=="QUINTIC"&H.GuidanceComplete==0;
% Reference rates are in desired body axes, measured rates in actual axes.
% Show the actual and desired rates used by the controller (common gyro axes).
figure('Color','w','Name','KST attitude trajectory validation');tiledlayout(5,1,'TileSpacing','compact')
nexttile;plot(t,remain,t,estGoal,t,trueGoal,'--');ylabel('Angle to goal (deg)');legend('Reference','Estimated vehicle','True vehicle');grid on
nexttile;plot(t,estTrack*3600,t,trueTrack*3600,'--');ylabel('Tracking error (arcsec)');legend('Estimated vs reference','Truth vs reference');grid on
nexttile;plot(t,vecnorm(r,2,2),'k',t,vecnorm(wd,2,2),'--',t,vecnorm(w,2,2));ylabel('Rate norm (deg/s)');legend('Reference','Desired','Measured');grid on
nexttile;plot(t,vecnorm(a,2,2),'k',t,vecnorm(ac,2,2));ylabel('Accel norm (deg/s²)');legend('Reference','Commanded');grid on
nexttile;plot(t,H.Sample3Sigma_arcsec,t,H.Predicted3Sigma_arcsec,t,nav,':');ylabel('Arcsec');legend('Sample 3sigma','Selected predicted 3sigma','Navigation truth error');grid on;xlabel('Simulation time (s)')
figure('Color','w','Name','KST axis tracking and command');tiledlayout(3,1,'TileSpacing','compact')
nexttile;hold on;colors=lines(3);
for k=1:3,plot(t,w(:,k),'Color',colors(k,:));end
for k=1:3,plot(t,wd(:,k),'--','Color',colors(k,:));end
legend('X measured','Y measured','Z measured','X desired','Y desired','Z desired');ylabel('Rate (deg/s)');grid on
nexttile;plot(t,H{:,{'PitchCmd','YawCmd','RollCmd'}});legend('Pitch','Yaw','Roll');ylabel('Normalized command');grid on
nexttile;plot(t,H.GuidanceProgress);hold on;stairs(t,H.RateLimited,':');stairs(t,H.AccelLimited,'--');stairs(t,H.CommandLimited,'-.');ylabel('Progress / flag');legend('Progress','Rate limited','Accel limited','Command limited');xlabel('Simulation time (s)');grid on
% Report each separately issued quintic segment, not fixed hold or pauses.
plans=unique(H.GuidanceStartUT_s(H.GuidanceMode=="QUINTIC"),'stable');
for j=1:numel(plans)
    mask=H.GuidanceMode=="QUINTIC"&H.GuidanceStartUT_s==plans(j);
    moving=mask&active;done=mask&H.GuidanceComplete==1;
    first=find(mask,1);last=find(mask,1,'last');
    fprintf('\nPlan %d: UT %.6f, duration %.3f s, FF %d\n',j,plans(j),H.GuidanceDuration_s(first),H.GuidanceFeedforward(first));
    fprintf('Peak ref rate %.4f deg/s; peak ref accel %.4f deg/s²\n',max(vecnorm(r(mask,:),2,2)),max(vecnorm(a(mask,:),2,2)));
    stats('Estimated moving tracking error',estTrack(moving)*3600);
    stats('True moving tracking error',trueTrack(moving)*3600);
    stats('True endpoint hold error',trueGoal(done)*3600);
    fprintf('Final planned-goal error estimated %.3f arcsec; true %.3f arcsec; endpoint reached in reference %d\n',estGoal(last)*3600,trueGoal(last)*3600,any(done));
    fprintf('Rate / acceleration / command limited rows: %d / %d / %d\n',nnz(H.RateLimited(mask)),nnz(H.AccelLimited(mask)),nnz(H.CommandLimited(mask)));
end
stops=C(C.Event=="STOP"|C.Event=="PRED_REJECT",{'Event','UT_s','Reason'});
if ~isempty(stops),disp(stops);end

function stats(name,x)
x=x(isfinite(x));if isempty(x),return;end
fprintf('%s: RMS %.3f, median %.3f, max %.3f arcsec (N=%d)\n',name,sqrt(mean(x.^2)),median(x),max(x),numel(x));
end
function v=distance(a,b)
v=NaN;if any(~isfinite([a,b]))||norm(a)==0||norm(b)==0,return;end
a=a/norm(a);b=b/norm(b);av=-a(2:4);bv=b(2:4);
w=a(1)*b(1)-dot(av,bv);xyz=a(1)*bv+b(1)*av+cross(av,bv);
v=2*atan2d(norm(xyz),abs(w));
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
