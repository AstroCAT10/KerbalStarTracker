function [sol,matches]=KST_solve_attitude(stars,index,userCfg)
% Lost-in-space sensor-only solver: observed star table or Nx3 camera rays.
% index: struct from KST_build_pattern_index.m, or path to that MAT file.
% Output R maps camera column vectors to galaxy column vectors: r = R*b.
% Quaternion_wxyz is scalar-first; Quaternion_xyzw_Unity is Unity ordering.
% No orientation, spacecraft position or calibration manifest is an input.
if nargin<3, userCfg=struct(); end
cfg=defaults();
fields=fieldnames(userCfg);
for k=1:numel(fields)
    assert(isfield(cfg,fields{k}),'Unknown solver setting: %s',fields{k});
    cfg.(fields{k})=userCfg.(fields{k});
end
if ischar(index) || isstring(index)
    s=load(index,'index'); index=s.index;
end
assert(index.SchemaVersion==1,'Unsupported pattern index schema.');
assert(cfg.pairAngleTolerance_deg>0 && cfg.finalGate_deg>0 && ...
    cfg.seedGate_deg>=cfg.finalGate_deg && cfg.minAnchorAngle_deg>0, ...
    'Invalid angular settings.');
assert(cfg.probeHitsRequired<=cfg.probeCount && cfg.probeHitsRequired>=1 && ...
    cfg.maxAnchorPairs>=1 && cfg.maxRefinePerPair>=1 && cfg.minInliers>=3, ...
    'Invalid search settings.');
t0=tic;
sol=emptySolution(); matches=table();
sol.Settings=cfg;
[B,sourceRows,starID] = selectObservations(stars,cfg);
n=size(B,1); sol.NumObserved=n;
if n<max(4,cfg.minInliers)
    sol.Status='INSUFFICIENT_OBSERVATIONS'; sol.Elapsed_s=toc(t0); return;
end
Rcat=index.Vectors;
% Use fast nearest-neighbour search when Statistics Toolbox is available.
tree=[];
if cfg.useKDTree && (exist('KDTreeSearcher','class')==8 || exist('KDTreeSearcher','file')~=0) && license('test','Statistics_Toolbox')
    try, tree=KDTreeSearcher(Rcat); catch, tree=[]; end
end
sol.UsedKDTree=~isempty(tree);
% Generate well-separated pairs among brightest candidates; rank by brightness
% ranks, not exact photometric matching. Candidate observations need not all be
% in the seed catalog: only one true seed pair is needed.
na=min(n,cfg.maxAnchorStars);
pairs=nchoosek(1:na,2);
angles=acosd(max(-1,min(1,sum(B(pairs(:,1),:).*B(pairs(:,2),:),2))));
mask=angles>=max(index.MinPairAngle_deg+cfg.pairAngleTolerance_deg,cfg.minAnchorAngle_deg) & ...
    angles<=index.MaxPairAngle_deg-cfg.pairAngleTolerance_deg;
pairs=pairs(mask,:); angles=angles(mask);
if isempty(pairs), sol.Status='NO_WELL_SEPARATED_SEEDS'; sol.Elapsed_s=toc(t0); return; end
% Prefer bright pairs, use baseline as a secondary preference.
[~,o]=sortrows([max(pairs,[],2) sum(pairs,2) -angles],[1 2 3]);
pairs=pairs(o,:); angles=angles(o);
best=[]; runner=[]; strongAt=Inf;
attempted=0; totalHyp=0; skipped=0; refined=0;
for p=1:min(size(pairs,1),cfg.maxAnchorPairs)
    if p>strongAt+cfg.extraPairsAfterStrong, break; end
    a=pairs(p,1); b=pairs(p,2); ang=angles(p);
    lo=lowerBound(index.PairAngle_deg,ang-cfg.pairAngleTolerance_deg);
    hi=upperBound(index.PairAngle_deg,ang+cfg.pairAngleTolerance_deg);
    if hi<lo, continue; end
    % Never silently truncate a distance bin; skip it and report the bound.
    if hi-lo+1>cfg.maxIndexedPairsPerQuery
        skipped=skipped+1; continue;
    end
    attempted=attempted+1;
    ia=double(index.PairA(lo:hi)); ib=double(index.PairB(lo:hi));
    % Both permutations of the 2 reference IDs must be considered.
    ai=[ia;ib]; bi=[ib;ia];
    F1=Rcat(ai,:); F2=Rcat(bi,:);
    F2=F2-sum(F1.*F2,2).*F1;
    F2=F2./sqrt(sum(F2.^2,2));
    F3=cross(F1,F2,2);
    E=triadBasis(B(a,:)',B(b,:)');
    totalHyp=totalHyp+numel(ai);
    % Additional bright observations test invariants WITHOUT using brightness
    % ratios, since the KSP galaxy brightness can change.
    probes=setdiff(1:min(n,max(cfg.maxAnchorStars,cfg.probeCount+2)),[a b],'stable');
    probes=probes(1:min(numel(probes),cfg.probeCount));
    required=min(cfg.probeHitsRequired,numel(probes));
    if required<1, continue; end
    hits=zeros(numel(ai),1); costs=zeros(numel(ai),1);
    alive=(1:numel(ai))';
    for j=1:numel(probes)
        if isempty(alive), break; end
        u=B(probes(j),:)*E;
        P=u(1)*F1(alive,:)+u(2)*F2(alive,:)+u(3)*F3(alive,:);
        [~,dist]=nearestInGate(P,index,tree,cfg.seedGate_deg);
        hit=isfinite(dist);
        hits(alive)=hits(alive)+hit;
        costs(alive(hit))=costs(alive(hit))+dist(hit).^2;
        alive=alive(hits(alive)+numel(probes)-j>=required);
    end
    alive=alive(hits(alive)>=required);
    if isempty(alive), continue; end
    [~,o]=sortrows([-hits(alive),costs(alive)],[1 2]);
    alive=alive(o(1:min(numel(o),cfg.maxRefinePerPair)));
    for j=1:numel(alive)
        ii=alive(j);
        R0=[F1(ii,:)' F2(ii,:)' F3(ii,:)']*E';
        cand=refineCandidate(B,R0,index,tree,cfg);
        refined=refined+1;
        if ~cand.Qualified, continue; end
        if isempty(best)
            best=cand;
        elseif rotationDistance(cand.R,best.R)<=cfg.distinctAttitude_deg
            if better(cand,best), best=cand; end
        elseif better(cand,best)
            old=best; best=cand;
            if isempty(runner) || rotationDistance(runner.R,best.R)<=cfg.distinctAttitude_deg || better(old,runner)
                runner=old;
            end
        elseif isempty(runner) || better(cand,runner)
            runner=cand;
        end
    end
    if ~isempty(best) && isinf(strongAt) && ...
            best.Count>=max(cfg.strongInliers,ceil(cfg.strongFraction*n))
        strongAt=p;  % bounded search: a few additional seed pairs after strong lock
    end
end
sol.SeedPairsAttempted=attempted;
sol.SeedPairsSkippedLargeBin=skipped;
sol.PairHypotheses=totalHyp; sol.RefinedHypotheses=refined;
sol.Elapsed_s=toc(t0);
sol.StoppedAfterStrongLock=isfinite(strongAt) && p>strongAt+cfg.extraPairsAfterStrong;
if isempty(best)
    sol.Status='NO_SOLUTION'; return;
end
sol.BestInlierCount=best.Count; sol.BestRMS_arcsec=best.RMS_deg*3600;
if ~isempty(runner)
    sol.RunnerUpInliers=runner.Count;
    sol.RunnerUpRMS_arcsec=runner.RMS_deg*3600;
    sol.RunnerUpSeparation_deg=rotationDistance(best.R,runner.R);
    % Reject similarly supported distinct solutions.
    if runner.Count>=best.Count-cfg.ambiguityCountMargin
        sol.Status='AMBIGUOUS'; return;
    end
end
sol.Status='SOLVED'; sol.Solved=true;
sol.R_CameraToGalaxy=best.R;
sol.R_GalaxyToCamera=best.R';
q=rotationQuaternion(best.R);
sol.Quaternion_wxyz=q;
sol.Quaternion_xyzw_Unity=q([2 3 4 1]);
sol.Boresight_Galaxy=best.R(:,3)';
sol.PointingLongitude_deg=mod(atan2d(best.R(1,3),best.R(3,3)),360);
sol.PointingLatitude_deg=asind(max(-1,min(1,best.R(2,3))));
sol.NumMatched=best.Count; sol.MatchFraction=best.Count/n;
sol.RMS_arcsec=best.RMS_deg*3600;
sol.Median_arcsec=median(best.Err_deg)*3600;
sol.Max_arcsec=max(best.Err_deg)*3600;
% Independent observability from small-angle least-squares geometry.
% This is a geometry condition number, not an absolute error bar.
Q=B(best.Obs,:);
G=size(Q,1)*eye(3)-Q'*Q;
sol.AttitudeGeometryCondition=cond(G);
idx=best.Ref;
matches=table(sourceRows(best.Obs),starID(best.Obs),index.CatalogID(idx), ...
    best.Err_deg*3600, B(best.Obs,1),B(best.Obs,2),B(best.Obs,3), ...
    Rcat(idx,1),Rcat(idx,2),Rcat(idx,3), ...
    'VariableNames',{'ObservationRow','ImageStarID','CatalogID','Residual_arcsec', ...
    'CameraX','CameraY','CameraZ','GalaxyX','GalaxyY','GalaxyZ'});
sol.Elapsed_s=toc(t0);
end

function cfg=defaults()
cfg.maxObservedStars=80;       % selected brightest clean detections for verification
cfg.maxAnchorStars=20;         % candidate seed pairs among these
cfg.maxAnchorPairs=45;         % bounded search budget
cfg.minAnchorAngle_deg=6;
cfg.pairAngleTolerance_deg=0.020;
cfg.seedGate_deg=0.060;        % coarse gate handles two-vector seed error
cfg.finalGate_deg=0.015;       % 54 arcsec final match gate
cfg.probeCount=6;
cfg.probeHitsRequired=3;
cfg.maxIndexedPairsPerQuery=12000;
cfg.maxRefinePerPair=30;
cfg.minInliers=12;
cfg.minInlierFraction=0.25;
cfg.maxFinalRMS_deg=0.008;
cfg.strongInliers=25;
cfg.strongFraction=0.55;
cfg.extraPairsAfterStrong=3;
cfg.distinctAttitude_deg=0.25;
cfg.ambiguityCountMargin=3;
cfg.minContrastSNR=8;
cfg.useKDTree=true;
end

function s=emptySolution()
s=struct('Solved',false,'Status','NOT_RUN','R_CameraToGalaxy',nan(3), ...
    'R_GalaxyToCamera',nan(3),'Quaternion_wxyz',nan(1,4), ...
    'Quaternion_xyzw_Unity',nan(1,4),'Boresight_Galaxy',nan(1,3), ...
    'PointingLongitude_deg',NaN,'PointingLatitude_deg',NaN,'NumObserved',0, ...
    'NumMatched',0,'MatchFraction',0,'RMS_arcsec',NaN,'Median_arcsec',NaN, ...
    'Max_arcsec',NaN,'BestInlierCount',0,'BestRMS_arcsec',NaN, ...
    'RunnerUpInliers',0,'RunnerUpRMS_arcsec',NaN,'RunnerUpSeparation_deg',NaN, ...
    'SeedPairsAttempted',0,'SeedPairsSkippedLargeBin',0,'PairHypotheses',0, ...
    'RefinedHypotheses',0,'StoppedAfterStrongLock',false,'UsedKDTree',false, ...
    'AttitudeGeometryCondition',NaN,'Elapsed_s',NaN,'Settings',struct());
end

function [B,rows,ids]=selectObservations(stars,cfg)
if istable(stars)
    need={'CameraX','CameraY','CameraZ'};
    assert(all(ismember(need,stars.Properties.VariableNames)),'Star table missing camera rays.');
    B=[stars.CameraX stars.CameraY stars.CameraZ];
    valid=all(isfinite(B),2) & B(:,3)>0;
    if ismember('UsableForTracking',stars.Properties.VariableNames), valid=valid & stars.UsableForTracking; end
    if ismember('ContrastSNR',stars.Properties.VariableNames), valid=valid & stars.ContrastSNR>=cfg.minContrastSNR; end
    if ismember('Flux_DN',stars.Properties.VariableNames)
        valid=valid & isfinite(stars.Flux_DN) & stars.Flux_DN>0;
        [~,ord]=sort(stars.Flux_DN,'descend');
    else, ord=(1:height(stars))'; end
    if ismember('StarID',stars.Properties.VariableNames), ids=stars.StarID; else, ids=(1:height(stars))'; end
else
    assert(isnumeric(stars) && size(stars,2)==3,'Expected star table or Nx3 rays.');
    B=double(stars); valid=all(isfinite(B),2) & B(:,3)>0;
    ord=(1:size(B,1))'; ids=ord;
end
rows=ord(valid(ord)); rows=rows(1:min(numel(rows),cfg.maxObservedStars));
ids=ids(rows); B=B(rows,:);
B=B./sqrt(sum(B.^2,2));
end

function E=triadBasis(a,b)
a=a/norm(a);
b=b-a*(a'*b); b=b/norm(b);
E=[a b cross(a,b)];
end

function c=refineCandidate(B,R,index,tree,cfg)
c=struct('Qualified',false,'R',R,'Count',0,'RMS_deg',Inf,'Obs',[],'Ref',[],'Err_deg',[]);
% Progressively tighten and refit. Each association is one-to-one.
gates=[cfg.seedGate_deg, max(cfg.finalGate_deg,0.5*cfg.seedGate_deg), ...
    cfg.finalGate_deg,cfg.finalGate_deg];
for t=1:numel(gates)
    [i,j,~]=associate(B,R,index,tree,gates(t));
    if numel(i)<3, return; end
    R=wahba(B(i,:),index.Vectors(j,:));
end
[i,j,e]=associate(B,R,index,tree,cfg.finalGate_deg);
if numel(i)<max(cfg.minInliers,ceil(cfg.minInlierFraction*size(B,1))), return; end
R=wahba(B(i,:),index.Vectors(j,:));
[i,j,e]=associate(B,R,index,tree,cfg.finalGate_deg);
if numel(i)<max(cfg.minInliers,ceil(cfg.minInlierFraction*size(B,1))), return; end
% Reject pathological narrow-star geometry.
Q=B(i,:); G=size(Q,1)*eye(3)-Q'*Q;
if rcond(G)<1e-5, return; end
rms=sqrt(mean(e.^2));
if rms>cfg.maxFinalRMS_deg, return; end
c=struct('Qualified',true,'R',R,'Count',numel(i),'RMS_deg',rms,'Obs',i,'Ref',j,'Err_deg',e);
end

function R=wahba(B,A)
% Unweighted least-squares rotation mapping camera B to galaxy A.
% Rows: A ~= B*R'. Proper rotation is enforced even in the reflection case.
H=A'*B;
[U,~,V]=svd(H);
D=eye(3); D(3,3)=sign(det(U*V'));
R=U*D*V';
end

function [oi,ri,err]=associate(B,R,index,tree,gate)
P=B*R';
P=P./sqrt(sum(P.^2,2));
[id,d]=nearestInGate(P,index,tree,gate);
good=find(isfinite(d));
[~,o]=sort(d(good),'ascend');
good=good(o);
[~,u]=unique(id(good),'stable');
oi=good(u); ri=id(oi);
err=2*asind(min(1,d(oi)/2));
end

function [idx,dist]=nearestInGate(P,index,tree,gate)
% Unit-vector Euclidean chord distance is monotonically related to angle.
chord=2*sind(gate/2);
idx=zeros(size(P,1),1); dist=inf(size(P,1),1);
if isempty(P), return; end
if ~isempty(tree)
    [i,d]=knnsearch(tree,P);
    good=d<=chord;
    idx(good)=i(good); dist(good)=d(good);
    return;
end
% Base-MATLAB fallback, bounded spherical search using sorted X coordinates.
% Only a tiny fraction of the entire catalog falls within each X gate.
for k=1:size(P,1)
    lo=lowerBound(index.XSorted,P(k,1)-chord);
    hi=upperBound(index.XSorted,P(k,1)+chord);
    if hi<lo, continue; end
    cand=double(index.XOrder(lo:hi));
    d2=sum((index.Vectors(cand,:)-P(k,:)).^2,2);
    [v,j]=min(d2);
    if v<=chord^2, idx(k)=cand(j); dist(k)=sqrt(v); end
end
end

function tf=better(a,b)
tf=a.Count>b.Count || (a.Count==b.Count && a.RMS_deg<b.RMS_deg);
end
function angle=rotationDistance(A,B)
angle=acosd(max(-1,min(1,(trace(A'*B)-1)/2)));
end
function q=rotationQuaternion(R)
% Stable trace / largest-diagonal branches, no Aerospace or Robotics Toolbox.
tr=trace(R);
if tr>0
    s=2*sqrt(1+tr); q=[s/4,(R(3,2)-R(2,3))/s,(R(1,3)-R(3,1))/s,(R(2,1)-R(1,2))/s];
elseif R(1,1)>R(2,2) && R(1,1)>R(3,3)
    s=2*sqrt(1+R(1,1)-R(2,2)-R(3,3)); q=[(R(3,2)-R(2,3))/s,s/4,(R(1,2)+R(2,1))/s,(R(1,3)+R(3,1))/s];
elseif R(2,2)>R(3,3)
    s=2*sqrt(1+R(2,2)-R(1,1)-R(3,3)); q=[(R(1,3)-R(3,1))/s,(R(1,2)+R(2,1))/s,s/4,(R(2,3)+R(3,2))/s];
else
    s=2*sqrt(1+R(3,3)-R(1,1)-R(2,2)); q=[(R(2,1)-R(1,2))/s,(R(1,3)+R(3,1))/s,(R(2,3)+R(3,2))/s,s/4];
end
q=q/norm(q); if q(1)<0, q=-q; end
end

function i=lowerBound(a,x)
lo=1; hi=numel(a)+1;
while lo<hi
    m=floor((lo+hi)/2);
    if m<=numel(a) && a(m)<x, lo=m+1; else, hi=m; end
end
i=lo;
end
function i=upperBound(a,x)
lo=1; hi=numel(a)+1;
while lo<hi
    m=floor((lo+hi)/2);
    if m<=numel(a) && a(m)<=x, lo=m+1; else, hi=m; end
end
i=lo-1;
end
