function KST_plot_orbital_guidance(controlFile,gyroFile)
% Analyze orbital capture and continued frame following. Optional gyro truth
% is used OFFLINE only; the flight controller never consumes it.
if nargin<1||isempty(controlFile)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select orbital guidance controller log');
    if isequal(f,0),return;end
    controlFile=fullfile(p,f);
end
if nargin<2
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.gyro.csv','Select matching gyro truth log (Cancel to skip)');
    if isequal(f,0),gyroFile='';else,gyroFile=fullfile(p,f);end
end
C=readtable(controlFile,'TextType','string');
assert(ismember('OrbitBody',C.Properties.VariableNames),'Use the new orbital-guidance controller CSV.');
H=C(C.Event=="HOLD"&startsWith(C.GuidanceMode,"ORBITAL_"),:);
assert(~isempty(H),'No orbital HOLD rows.');
t=H.UT_s-H.UT_s(1); n=height(H);
R=H{:,{'OrbitRX_m','OrbitRY_m','OrbitRZ_m'}};
V=H{:,{'OrbitVX_m_s','OrbitVY_m_s','OrbitVZ_m_s'}};
mount=H{:,{'OrbitMountQw','OrbitMountQx','OrbitMountQy','OrbitMountQz'}};
Q=H{:,{'EstimateQw','EstimateQx','EstimateQy','EstimateQz'}};
ref=H{:,{'TargetQw','TargetQx','TargetQy','TargetQz'}};
goal=H{:,{'OrbitGoalQw','OrbitGoalQx','OrbitGoalQy','OrbitGoalQz'}};
wr=H{:,{'ReferenceRateX_deg_s','ReferenceRateY_deg_s','ReferenceRateZ_deg_s'}};
wg=H{:,{'OrbitGoalRateX_deg_s','OrbitGoalRateY_deg_s','OrbitGoalRateZ_deg_s'}};
wd=H{:,{'DesiredRateX_deg_s','DesiredRateY_deg_s','DesiredRateZ_deg_s'}};
w=H{:,{'FeedbackRateX_deg_s','FeedbackRateY_deg_s','FeedbackRateZ_deg_s'}};
acc=H{:,{'ReferenceAccelX_deg_s2','ReferenceAccelY_deg_s2','ReferenceAccelZ_deg_s2'}};
ag=H{:,{'OrbitGoalAccelX_deg_s2','OrbitGoalAccelY_deg_s2','OrbitGoalAccelZ_deg_s2'}};
tracking=nan(n,1); actualGoal=tracking; remaining=tracking; nose=tracking; geom=tracking;
trueTrack=tracking; trueGoal=tracking; trueNose=tracking; nav=tracking;
qt=nan(n,4);
if ~isempty(gyroFile)
    G=sortrows(readtable(gyroFile,'TextType','string'),'UT_s');
    assert(all(ismember({'TrueQw','TrueQx','TrueQy','TrueQz','Epoch','Saturated'},G.Properties.VariableNames)), ...
        'Select the matching gyro validation (truth) CSV.');
    qg=G{:,{'TrueQw','TrueQx','TrueQy','TrueQz'}};
    % Previous-sample interpolation uses monotonic UT. Do not bridge a gap,
    % saturation or sensor epoch. Handle duplicate rows by keeping last.
    [~,ix]=unique(G.UT_s,'last');G=G(ix,:);qg=qg(ix,:);
    if height(G)>=2
        j=interp1(G.UT_s,(1:height(G))',H.UT_s,'previous',NaN);
        for k=1:n
            if ~isfinite(j(k)),continue;end
            z=j(k);
            if G.Epoch(z)~=H.SensorEpoch(k)||G.Saturated(z)~=0,continue;end
            if abs(H.UT_s(k)-G.UT_s(z))<1e-7,qt(k,:)=qg(z,:);continue;end
            if z>=height(G)||G.Epoch(z+1)~=H.SensorEpoch(k)||G.Saturated(z+1)~=0,continue;end
            d=G.UT_s(z+1)-G.UT_s(z);a=(H.UT_s(k)-G.UT_s(z))/d;
            if d<=0||d>.05||a<0||a>1,continue;end
            qt(k,:)=slerp(qg(z,:),qg(z+1,:),a);
        end
    end
end
for k=1:n
    tracking(k)=distance(Q(k,:),ref(k,:));
    actualGoal(k)=distance(Q(k,:),goal(k,:));
    remaining(k)=distance(ref(k,:),goal(k,:));
    noseG=qrotate(qinv(mount(k,:)),[0,0,1]);
    direction=orbitalNose(R(k,:),V(k,:),H.OrbitMode(k));
    geom(k)=angle(qrotate(goal(k,:),noseG),direction);
    nose(k)=angle(qrotate(Q(k,:),noseG),direction);
    if all(isfinite(qt(k,:)))
        trueTrack(k)=distance(qt(k,:),ref(k,:));
        trueGoal(k)=distance(qt(k,:),goal(k,:));
        trueNose(k)=angle(qrotate(qt(k,:),noseG),direction);
        nav(k)=distance(Q(k,:),qt(k,:))*3600;
    end
end
done=H.GuidanceComplete==1;
figure('Color','w','Name','KST orbital guidance');tiledlayout(5,1,'TileSpacing','compact');
nexttile;plot(t,remaining,t,actualGoal,t,trueGoal,'--');ylabel('Goal error (deg)');legend('Ref to moving goal','Estimated','Truth (optional)');grid on
nexttile;plot(t,tracking*3600,t,trueTrack*3600,'--');ylabel('Tracking (arcsec)');legend('Estimated vs ref','Truth vs ref');grid on
nexttile;plot(t,nose*3600,t,trueNose*3600,'--');ylabel('Nose error (arcsec)');legend('Estimated vs orbit direction','Truth vs orbit direction');grid on
nexttile;plot(t,vecnorm(wg,2,2),'k:',t,vecnorm(wr,2,2),t,vecnorm(wd,2,2),'--',t,vecnorm(w,2,2));ylabel('Rate (deg/s)');legend('Natural orbit','Reference','Desired','Feedback');grid on
nexttile;plot(t,H.Sample3Sigma_arcsec,t,H.Predicted3Sigma_arcsec,t,nav,':');ylabel('Arcsec');legend('Sample 3sigma','Selected predicted 3sigma','Nav truth error');xlabel('Simulation time (s)');grid on
figure('Color','w','Name','KST orbital derivatives and constraints');tiledlayout(4,1,'TileSpacing','compact');
nexttile;plot(t,vecnorm(acc,2,2),t,vecnorm(ag,2,2),'--');ylabel('Accel (deg/s²)');legend('Reference','Natural orbit');grid on
nexttile;plot(t,H{:,{'PitchCmd','YawCmd','RollCmd'}});ylabel('Command');legend('Pitch','Yaw','Roll');grid on
nexttile;plot(t,H.GuidanceProgress);hold on;stairs(t,H.RateLimited,':');stairs(t,H.AccelLimited,'--');stairs(t,H.CommandLimited,'-.');ylabel('Progress / limit');legend('Capture','Rate','Accel','Command');grid on
nexttile;plot(t,geom*3600,t,(nose-H.OrbitNoseError_deg)*3600,'--');ylabel('Geometry check (arcsec)');legend('Goal nose vs independent orbital direction','Recomputed minus logged nose error');xlabel('Simulation time (s)');grid on
for s=unique(H.GuidanceStartUT_s,'stable')'
    mask=H.GuidanceStartUT_s==s; idx=find(mask,1); settled=mask&done;
    fprintf('\n%s around %s | capture duration %.2f s | FF %d\n',H.OrbitMode(idx),H.OrbitBody(idx),H.GuidanceDuration_s(idx),H.GuidanceFeedforward(idx));
    fprintf('Completed capture: %d | peak reference rate %.5f deg/s | mean orbit rate %.5f deg/s\n',any(settled),max(vecnorm(wr(mask,:),2,2)),mean(vecnorm(wg(mask,:),2,2)));
    stats('Independent orbital geometry error',geom(mask)*3600);
    stats('Reference tracking, estimated after capture',tracking(settled)*3600);
    stats('Reference tracking, truth after capture',trueTrack(settled)*3600);
    stats('Nose error, truth after capture',trueNose(settled)*3600);
    stats('Navigation truth error after capture',nav(settled));
    fprintf('Rate/acceleration/command limited rows: %d / %d / %d\n',nnz(H.RateLimited(mask)),nnz(H.AccelLimited(mask)),nnz(H.CommandLimited(mask)));
end
stops=C(C.Event=="STOP"|C.Event=="PRED_REJECT"|C.Event=="RATE_REJECT",{'Event','UT_s','Reason'});
if ~isempty(stops),disp(stops);end
end
function u=unit(v)
u=v/norm(v);
end
function z=orbitalNose(r,v,mode)
R=unit(r);P=unit(v);h=unit(cross(r,v));T=unit(cross(h,R));rad=unit(R-dot(R,P)*P);
switch string(mode)
case "Prograde",z=P;
case "Retrograde",z=-P;
case "Normal",z=-h;
case "AntiNormal",z=h;
case "RadialOut",z=rad;
case "RadialIn",z=-rad;
case "Nadir",z=-R;
case "Zenith",z=R;
case "Transverse",z=T;
case "AntiTransverse",z=-T;
otherwise,z=[NaN NaN NaN];
end
end
function a=angle(x,y)
a=atan2d(norm(cross(x,y)),dot(x,y));
end
function q=qinv(q)
q=q/norm(q);q(2:4)=-q(2:4);
end
function x=qrotate(q,x)
q=q/norm(q);v=q(2:4);t=2*cross(v,x);x=x+q(1)*t+cross(v,t);
end
function a=distance(q,p)
if any(~isfinite([q,p]))||norm(q)==0||norm(p)==0,a=NaN;return;end
q=qinv(q);p=p/norm(p);u=q(2:4);v=p(2:4);
a=2*atan2d(norm(q(1)*v+p(1)*u+cross(u,v)),abs(q(1)*p(1)-dot(u,v)));
end
function q=slerp(x,y,a)
x=x/norm(x);y=y/norm(y);c=dot(x,y);
if c<0,c=-c;y=-y;end
if c>.999999999,q=(1-a)*x+a*y;else,w=acos(max(-1,min(1,c)));q=(sin((1-a)*w)*x+sin(a*w)*y)/sin(w);end
q=q/norm(q);
end
function stats(name,x)
x=x(isfinite(x));if isempty(x),return;end
fprintf('%s: RMS %.4f, median %.4f, max %.4f arcsec (N=%d)\n',name,sqrt(mean(x.^2)),median(x),max(x),numel(x));
end
