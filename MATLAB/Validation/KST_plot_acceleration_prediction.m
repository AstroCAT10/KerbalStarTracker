%% KST controller acceleration-prediction comparison (new-schema logs)
% Truth is optional for the controller itself, mandatory for this validation.
clear;clc;close all
[f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.control.csv','Select a NEW-schema control log');
if isequal(f,0),return;end
C=readtable(fullfile(p,f),'TextType','string');
assert(ismember('ConstantRateQw',C.Properties.VariableNames),'Select an acceleration prediction log.');
[g,gp]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.gyro.csv','Select truth gyro log from SAME test');
if isequal(g,0),return;end
G=sortrows(readtable(fullfile(gp,g),'TextType','string'),'UT_s');
H=C(C.Event=="HOLD",:);
assert(~isempty(H),'No hold data');
t=H.UT_s-H.UT_s(1);
qb=H{:,{'ConstantRateQw','ConstantRateQx','ConstantRateQy','ConstantRateQz'}};
qa=H{:,{'AssistedQw','AssistedQx','AssistedQy','AssistedQz'}};
qu=H{:,{'EstimateQw','EstimateQx','EstimateQy','EstimateQz'}};
qg=G{:,{'TrueQw','TrueQx','TrueQy','TrueQz'}};
eb=nan(height(H),1);ea=eb;eu=eb;
for i=1:height(H)
    j=find(G.UT_s<=H.UT_s(i)+1e-9,1,'last');
    if isempty(j)||G.Epoch(j)~=H.SensorEpoch(i)||G.Saturated(j)~=0,continue;end
    if abs(H.UT_s(i)-G.UT_s(j))<1e-8,qt=qg(j,:);
    else
        if j==height(G)||G.Epoch(j+1)~=H.SensorEpoch(i)||G.Saturated(j+1)~=0,continue;end
        dt=G.UT_s(j+1)-G.UT_s(j);
        if dt<=0||dt>.05,continue;end
        r=(H.UT_s(i)-G.UT_s(j))/dt;
        if r<0||r>1,continue;end
        qt=slerp(qg(j,:),qg(j+1,:),r);
    end
    eb(i)=dist(qt,qb(i,:));eu(i)=dist(qt,qu(i,:));
    if H.PredictionStatus(i)=="VALID",ea(i)=dist(qt,qa(i,:));end
end
good=isfinite(eb)&isfinite(ea);
fprintf('Paired truth-valid rows: %d/%d | applied: %d\n',nnz(good),height(H),nnz(H.PredictionApplied==1));
if any(good)
    fprintf('Constant-rate vs assisted RMS: %.3f / %.3f arcsec\n',sqrt(mean(eb(good).^2)),sqrt(mean(ea(good).^2)));
    fprintf('Constant-rate vs assisted max: %.3f / %.3f arcsec\n',max(eb(good)),max(ea(good)));
end
% Compute magnitude of commanded B*u; transients selected without truth.
a=[H.BPitchX_deg_s2 H.BPitchY_deg_s2 H.BPitchZ_deg_s2].*H.PitchCmd+...
    [H.BYawX_deg_s2 H.BYawY_deg_s2 H.BYawZ_deg_s2].*H.YawCmd+...
    [H.BRollX_deg_s2 H.BRollY_deg_s2 H.BRollZ_deg_s2].*H.RollCmd;
aNorm=vecnorm(a,2,2);transient=movmax(aNorm>.15,[7 7])>0;
k=good&transient;
if any(k)
    fprintf('Transient RMS (threshold 0.15 deg/s², ±7 rows): %.3f / %.3f arcsec\n',...
        sqrt(mean(eb(k).^2)),sqrt(mean(ea(k).^2)));
end
disp(groupsummary(H,'PredictionStatus'));
figure('Color','w','Name','KST acceleration prediction paired truth');tiledlayout(4,1,'TileSpacing','compact');
nexttile;plot(t,eb,t,ea,t,eu,':');legend('Constant rate','Acceleration assisted','Used for control');ylabel('Truth error (arcsec)');grid on
nexttile;plot(t,H.PredictionCorrection_arcsec);ylabel('Correction (arcsec)');grid on
nexttile;plot(t,H{:,{'EndRateCorrectionX_deg_s','EndRateCorrectionY_deg_s','EndRateCorrectionZ_deg_s'}});legend('X','Y','Z');ylabel('Endpoint rate correction (deg/s)');grid on
nexttile;yyaxis left;plot(t,aNorm);ylabel('|B u| (deg/s²)');yyaxis right;stairs(t,H.PredictionApplied);ylim([-.1 1.1]);ylabel('Applied');xlabel('Simulation time (s)');grid on
function q=slerp(a,b,t)
a=a/norm(a);b=b/norm(b);c=dot(a,b);
if c<0,b=-b;c=-c;end
c=max(-1,min(1,c));
if c>.999999999,q=(1-t)*a+t*b;q=q/norm(q);return;end
w=acos(c);q=(sin((1-t)*w)*a+sin(t*w)*b)/sin(w);q=q/norm(q);
end
function d=dist(a,b)
d=NaN;if any(~isfinite(a))||any(~isfinite(b)),return;end
a=a/norm(a);b=b/norm(b);av=-a(2:4);bv=b(2:4);
w=a(1)*b(1)-dot(av,bv);v=a(1)*bv+b(1)*av+cross(av,bv);
d=7200*atan2d(norm(v),abs(w));
end
