function KST_plot_maneuver_guidance(controlFile,gyroFile)
% Node pointing diagnostics; optional matching gyro truth for offline use only.
if nargin<1||isempty(controlFile)
    [f,p]=uigetfile('*.control.csv','Select maneuver guidance controller log');
    if isequal(f,0),return;end
    controlFile=fullfile(p,f);
end
if nargin<2
    [f,p]=uigetfile('*.gyro.csv','Select matching gyro truth log (Cancel to skip)');
    if isequal(f,0),gyroFile='';else,gyroFile=fullfile(p,f);end
end
C=readtable(controlFile,'TextType','string');
assert(ismember('NodeUT_s',C.Properties.VariableNames),'Use the maneuver-guidance controller CSV.');
H=C(C.Event=="HOLD"&C.GuidanceMode=="MANEUVER_NODE",:);
assert(~isempty(H),'No maneuver guidance HOLD rows.');
t=H.UT_s-H.UT_s(1); n=height(H);
Q=H{:,{'EstimateQw','EstimateQx','EstimateQy','EstimateQz'}};
ref=H{:,{'TargetQw','TargetQx','TargetQy','TargetQz'}};
goal=H{:,{'GoalQw','GoalQx','GoalQy','GoalQz'}};
mount=H{:,{'NodeMountQw','NodeMountQx','NodeMountQy','NodeMountQz'}};
burn=H{:,{'NodeBurnX_galaxy_m_s','NodeBurnY_galaxy_m_s','NodeBurnZ_galaxy_m_s'}};
wr=H{:,{'ReferenceRateX_deg_s','ReferenceRateY_deg_s','ReferenceRateZ_deg_s'}};
wd=H{:,{'DesiredRateX_deg_s','DesiredRateY_deg_s','DesiredRateZ_deg_s'}};
w=H{:,{'FeedbackRateX_deg_s','FeedbackRateY_deg_s','FeedbackRateZ_deg_s'}};
acc=H{:,{'ReferenceAccelX_deg_s2','ReferenceAccelY_deg_s2','ReferenceAccelZ_deg_s2'}};
tracking=nan(n,1); goalErr=tracking; remaining=tracking; nose=tracking; geom=tracking;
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
    goalErr(k)=distance(Q(k,:),goal(k,:));
    remaining(k)=distance(ref(k,:),goal(k,:));
    noseG=qrotate(qinv(mount(k,:)),[0,0,1]);
    direction=burn(k,:)/norm(burn(k,:));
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
figure('Color','w','Name','KST maneuver guidance');tiledlayout(5,1,'TileSpacing','compact');
nexttile;plot(t,remaining,t,goalErr,t,nose,t,trueNose,'--');ylabel('Angle (deg)');legend('Ref to goal','Estimated full goal','Estimated nose','Truth nose (optional)');grid on
nexttile;plot(t,tracking*3600,t,trueTrack*3600,'--');ylabel('Tracking (arcsec)');legend('Estimated vs ref','Truth vs ref');grid on
nexttile;plot(t,vecnorm(wr,2,2),t,vecnorm(wd,2,2),'--',t,vecnorm(w,2,2));ylabel('Rate (deg/s)');legend('Reference','Desired','Feedback');grid on
nexttile;plot(t,H.Sample3Sigma_arcsec,t,H.Predicted3Sigma_arcsec,t,nav,':');ylabel('Arcsec');legend('Sample 3sigma','Selected predicted 3sigma','Nav truth error');grid on
nexttile;yyaxis left;plot(t,H.NodeETA_s);ylabel('Time to node (s)');yyaxis right;stairs(t,H.GuidanceComplete);hold on;stairs(t,H.NodeReady,'--');ylim([0 1.1]);ylabel('Complete / ready');legend('Time to node','Profile complete','Aligned');xlabel('Simulation time (s)');grid on
figure('Color','w','Name','KST maneuver guidance diagnostics');tiledlayout(4,1,'TileSpacing','compact');
nexttile;plot(t,vecnorm(acc,2,2));ylabel('Ref accel (deg/s²)');grid on
nexttile;plot(t,H{:,{'PitchCmd','YawCmd','RollCmd'}});ylabel('Command');legend('Pitch','Yaw','Roll');grid on
nexttile;yyaxis left;plot(t,H.NodeDirectionDrift_deg);ylabel('Direction drift (deg)');yyaxis right;plot(t,H.NodeMagnitudeDrift_m_s);ylabel('Magnitude drift (m/s)');grid on
nexttile;plot(t,geom*3600,t,(nose-H.NodeNoseError_deg)*3600,'--');ylabel('Geometry (arcsec)');legend('Goal nose vs logged burn','Recomputed minus logged nose error');xlabel('Simulation time (s)');grid on
for s=unique(H.GuidanceStartUT_s,'stable')'
    mask=H.GuidanceStartUT_s==s; idx=find(mask,1); settled=mask&done;
    fprintf('\n%s | planned delta-v %.3f m/s | capture %.2f s | FF %d\n',H.NodeBody(idx),H.NodeDeltaV_m_s(idx),H.GuidanceDuration_s(idx),H.GuidanceFeedforward(idx));
    j=find(mask&H.NodeReady==1,1);
    if isempty(j),fprintf('No sustained aligned state reached.\n');
    else,fprintf('First ready at %.2f s after start, %.2f s before node.\n',H.UT_s(j)-s,H.NodeETA_s(j));end
    fprintf('Profile complete: %d | peak ref rate %.4f deg/s | peak ref accel %.4f deg/s²\n',any(settled),max(vecnorm(wr(mask,:),2,2)),max(vecnorm(acc(mask,:),2,2)));
    stats('Goal nose geometry vs logged burn',geom(mask)*3600);
    stats('Estimated full goal error after capture',goalErr(settled)*3600);
    stats('Estimated nose error after capture',nose(settled)*3600);
    stats('Truth full goal error after capture',trueGoal(settled)*3600);
    stats('Truth nose error after capture',trueNose(settled)*3600);
    stats('Navigation truth error after capture',nav(settled));
    fprintf('Rate/accel/command limited rows: %d / %d / %d\n',nnz(H.RateLimited(mask)),nnz(H.AccelLimited(mask)),nnz(H.CommandLimited(mask)));
end
stops=C(C.Event=="STOP"|C.Event=="PRED_REJECT"|C.Event=="RATE_REJECT",{'Event','UT_s','Reason'});
if ~isempty(stops),disp(stops);end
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
