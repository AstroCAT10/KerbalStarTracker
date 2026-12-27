%% KST Phase 4: create a celestial catalog from calibration images
% Run KST_detect_stars.m on the exact calibration PNGs first, with saveMAT=true.
% This script joins the image detections to manifest.csv, transforms optical
% rays to the GalaxyCubeControl local frame, and merges repeat observations.
% No additional toolbox is required beyond the earlier detector's toolbox.
clear; clc; close all;

%% SETTINGS
calibrationFolder = 'D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\Calibration\fullSky1';  % Folder containing manifest.csv and frame_*.png; blank prompts
detectionMAT = 'D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\Calibration\fullSky1\detections\KST_all_frames.mat';       % KST_all_frames.mat from the earlier detector; blank prompts
cfg.mergeAngle_deg = 0.035; % Initial angular gate, about 1.8 central pixels at 20 deg/1024
cfg.minIndependentViews = 2;
cfg.minEdgeMargin_px = 24;
cfg.minContrastSNR = 8;
cfg.rejectAmbiguous = true;
cfg.allowPartial = false;     % true ONLY for an incomplete/short TEST calibration
cfg.showFigures = true;
cfg.outputFolder = '';       % blank -> catalog subfolder of calibration folder

if isempty(calibrationFolder)
    calibrationFolder=uigetdir(pwd,'Select catalog calibration session');
    if isequal(calibrationFolder,0), return; end
end
if isempty(detectionMAT)
    [file,folder]=uigetfile('*.mat','Select KST_all_frames.mat');
    if isequal(file,0), return; end
    detectionMAT=fullfile(folder,file);
end
if isempty(cfg.outputFolder), cfg.outputFolder=fullfile(calibrationFolder,'catalog'); end
assert(cfg.mergeAngle_deg>0 && cfg.mergeAngle_deg<1,'Invalid angular merge gate.');
assert(cfg.minIndependentViews>=1,'Minimum independent views must be >= 1.');
completePath=fullfile(calibrationFolder,'COMPLETE.txt');
isComplete=exist(completePath,'file')==2;
if ~isComplete && ~cfg.allowPartial
    error('No COMPLETE.txt found. For a short test only, set cfg.allowPartial=true.');
end
if ~isComplete
    warning('Processing partial/test scan: NOT a usable full-sky catalog.');
end
M=readtable(fullfile(calibrationFolder,'manifest.csv'),'TextType','string');
req={'FrameID','ImageFile','Kind','Width','Height','VerticalFOV_deg','R11','R12','R13', ...
    'R21','R22','R23','R31','R32','R33'};
assert(all(ismember(req,M.Properties.VariableNames)),'Manifest columns are missing.');
assert(~isempty(M),'Empty manifest.');
assert(numel(unique(M.FrameID))==height(M) && numel(unique(M.ImageFile))==height(M), ...
    'Manifest contains duplicate frame IDs or filenames.');
assert(all(M.Kind=="SCAN" | M.Kind=="REPEAT"),'Invalid manifest Kind.');
if isComplete
    tok=regexp(fileread(completePath),'^\s*(\d+)','tokens','once');
    assert(~isempty(tok) && str2double(tok{1})==height(M),'Completion marker/frame count mismatch.');
    assert(nnz(M.Kind=="REPEAT")==1,'Expected exactly one closure frame.');
end
loaded=load(detectionMAT,'results');
assert(isfield(loaded,'results'),'Expected results variable from KST_detect_stars.m.');
results=loaded.results;
names=strings(numel(results),1);
for j=1:numel(results)
    [~,stem,ext]=fileparts(char(results(j).ImagePath));
    names(j)=string([stem ext]);
end
assert(numel(unique(names))==numel(names),'Duplicate filenames in detector results.');
[found,idx]=ismember(M.ImageFile,names);
if any(~found)
    error('%d manifest images have no detector result. Process all session PNGs first.',nnz(~found));
end
if numel(names)~=height(M)
    warning('Extra detection results are ignored. Confirm this MAT file belongs to this session.');
end

%% ROTATE MEASURED CAMERA RAYS TO THE FIXED GALAXY FRAME
% Use actual frame manifest FOV/dimensions; recompute rays from centroids.
vectors=cell(height(M),1); fluxes=vectors; snrs=vectors; frames=vectors;
pixelCenters=vectors; counts=zeros(height(M),1);
for j=1:height(M)
    row=M(j,:);
    data=results(idx(j));
    assert(isequal(double(data.ImageSize(:))',[double(row.Height) double(row.Width)]), ...
        'Image size mismatch for %s.',char(row.ImageFile));
    R=[row.R11 row.R12 row.R13; row.R21 row.R22 row.R23; row.R31 row.R32 row.R33];
    assert(all(isfinite(R(:))) && norm(R'*R-eye(3),'fro')<1e-3 && abs(det(R)-1)<1e-3, ...
        'Invalid camera-to-galaxy rotation in frame %d.',row.FrameID);
    assert(row.VerticalFOV_deg>0 && row.VerticalFOV_deg<180,'Invalid FOV.');
    s=data.Stars;
    x=s.X_px; y=s.Y_px;
    good=s.UsableForTracking & isfinite(x) & isfinite(y) & ...
        isfinite(s.Flux_DN) & s.Flux_DN>0 & isfinite(s.ContrastSNR) & ...
        s.ContrastSNR>=cfg.minContrastSNR & ...
        x>cfg.minEdgeMargin_px & x<=row.Width-cfg.minEdgeMargin_px & ...
        y>cfg.minEdgeMargin_px & y<=row.Height-cfg.minEdgeMargin_px;
    s=s(good,:);
    x=s.X_px; y=s.Y_px;
    f=row.Height/(2*tand(row.VerticalFOV_deg/2));
    b=[(x-(row.Width+1)/2)/f, -(y-(row.Height+1)/2)/f, ones(height(s),1)];
    b=b./sqrt(sum(b.^2,2));
    v=b*R';                         % row-vector equivalent of r = R*b
    v=v./sqrt(sum(v.^2,2));
    vectors{j}=v;
    fluxes{j}=s.Flux_DN;
    snrs{j}=s.ContrastSNR;
    frames{j}=repmat(row.FrameID,height(s),1);
    pixelCenters{j}=[x y];
    counts(j)=height(s);
end
fprintf('Frames: %d | clean observations: %d\n',height(M),sum(counts));

%% CLOSURE TEST: first pose vs repeated pose
first=find(M.Kind=="SCAN",1);
repeat=find(M.Kind=="REPEAT",1,'last');
closure=struct('Matched',0,'MedianError_px',NaN,'RMS_Error_px',NaN,'MatchFraction',NaN);
if ~isempty(first) && ~isempty(repeat)
    A=pixelCenters{first}; B=pixelCenters{repeat};
    if ~isempty(A) && ~isempty(B)
        % Mutual nearest neighbours prevent several first-frame stars matching one repeat.
        D2=(A(:,1)-B(:,1)').^2 + (A(:,2)-B(:,2)').^2;
        [d2,ab]=min(D2,[],2);
        [~,ba]=min(D2,[],1);
        reverse=reshape(ba(ab),[],1);
        matches=reverse==(1:size(A,1))' & d2<=4;  % 2 px closure gate
        d=sqrt(d2(matches));
        closure.Matched=numel(d);
        closure.MatchFraction=numel(d)/max(size(A,1),size(B,1));
        if ~isempty(d)
            closure.MedianError_px=median(d);
            closure.RMS_Error_px=sqrt(mean(d.^2));
        end
        fprintf('Closure: %d matches (%.1f%%), median %.3f px, RMS %.3f px\n', ...
            closure.Matched,100*closure.MatchFraction,closure.MedianError_px,closure.RMS_Error_px);
        if closure.MatchFraction<0.8 || closure.RMS_Error_px>0.5
            warning('Closure is weak. Inspect source frames/skybox brightness before trusting the catalog.');
        end
    end
end

%% MERGE OVERLAPPING OBSERVATIONS
% REPEAT is used for validation, not independent-view counting.
use=M.Kind=="SCAN";
V=vertcat(vectors{use}); Flux=vertcat(fluxes{use});
SNR=vertcat(snrs{use}); Frame=vertcat(frames{use});
assert(~isempty(V),'No clean observations. Check images and detector settings.');
assert(size(V,2)==3 && all(isfinite(V(:))),'Invalid unit vectors.');
[Vx,xOrder]=sort(V(:,1));
% Strong detections seed clusters first. Use squared chord distance, exactly
% equivalent to the angular gate for unit vectors, avoiding acos roundoff.
[~,seedOrder]=sort(SNR,'descend');
chord=2*sind(cfg.mergeAngle_deg/2);
used=false(size(V,1),1);
cluster=zeros(size(V,1),1,'uint32');
% Per row: direction xyz, observation count, flux, RMS/max scatter arcsec,
% ambiguous-frame count, seed frame ID and seed observation index.
rows=zeros(size(V,1),10);
n=0;
for k=1:numel(seedOrder)
    seed=seedOrder(k);
    if used(seed), continue; end
    % Spatial lookup: only observations within the X coordinate gate.
    lo=lowerBound(Vx,V(seed,1)-chord);
    hi=upperBound(Vx,V(seed,1)+chord);
    cand=xOrder(lo:hi);
    cand=cand(~used(cand));
    d2=sum((V(cand,:)-V(seed,:)).^2,2);
    in=d2<=chord^2;
    cand=cand(in); d2=d2(in);
    [~,ord]=sort(d2,'ascend'); cand=cand(ord);
    % At most one detection from each frame. Seed is at distance zero.
    [~,onePerFrame]=unique(Frame(cand),'stable');
    members=cand(onePerFrame);
    assert(~isempty(members),'Internal grouping error.');
    if ~any(members==seed)
        % Coincident detections in the seed image: keep the seed itself.
        same=find(Frame(members)==Frame(seed),1);
        members(same)=seed;
    end
    distinctFrames=Frame(cand);
    [~,~,ic]=unique(distinctFrames);
    ambiguousFrames=nnz(accumarray(ic,1)>1);
    used(members)=true;
    n=n+1; cluster(members)=uint32(n);
    % Equal-weight spherical mean avoids arbitrary photometric weighting.
    center=sum(V(members,:),1);
    center=center/norm(center);
    delta=2*asind(min(1,sqrt(sum((V(members,:)-center).^2,2))/2))*3600;
    rows(n,:)=[center numel(members) median(Flux(members)) ...
        sqrt(mean(delta.^2)) max(delta) ambiguousFrames Frame(seed) seed];
end
rows=rows(1:n,:);
allClusters=array2table(rows,'VariableNames',{'X','Y','Z','IndependentViews', ...
    'MedianFlux_DN','RMSScatter_arcsec','MaxScatter_arcsec','AmbiguousFrames', ...
    'SeedFrameID','SeedObservation'});
allClusters.ClusterID=(1:n)';
eligible=allClusters.IndependentViews>=cfg.minIndependentViews & ...
    allClusters.MaxScatter_arcsec<=cfg.mergeAngle_deg*3600;
if cfg.rejectAmbiguous
    eligible=eligible & allClusters.AmbiguousFrames==0;
end
catalog=allClusters(eligible,:);
[~,order]=sort(catalog.MedianFlux_DN,'descend');
catalog=catalog(order,:);
catalog.CatalogID=(1:height(catalog))';
catalog=movevars(catalog,'CatalogID','Before',1);
catalog.Longitude_deg=mod(atan2d(catalog.X,catalog.Z),360);
catalog.Latitude_deg=asind(max(-1,min(1,catalog.Y)));
catalog=removevars(catalog,'SeedObservation');
% Map raw observation IDs to retained bright-sorted catalog IDs; zero=discarded.
map=zeros(n,1,'uint32'); map(catalog.ClusterID)=uint32(catalog.CatalogID);
observationMap=table(Frame,V(:,1),V(:,2),V(:,3),Flux,SNR,cluster,map(double(cluster)), ...
    'VariableNames',{'FrameID','X','Y','Z','Flux_DN','ContrastSNR','ClusterID','CatalogID'});
fprintf('Clusters: %d | retained catalog stars: %d\n',n,height(catalog));
if ~isempty(catalog)
    fprintf('Median RMS repeat scatter: %.2f arcsec\n',median(catalog.RMSScatter_arcsec));
else
    warning('No clusters passed. Inspect overlap, closure, and merge angle.');
end

%% SAVE AND VISUALIZE
if ~exist(cfg.outputFolder,'dir'), mkdir(cfg.outputFolder); end
metadata=struct('ReferenceFrame','GalaxyCubeControl local axes', ...
    'LongitudeConvention','atan2d(X,Z), 0 to 360','LatitudeConvention','asind(Y)', ...
    'Session',calibrationFolder,'FullScanComplete',isComplete,'Closure',closure);
writetable(catalog,fullfile(cfg.outputFolder,'KST_star_catalog.csv'));
writetable(allClusters,fullfile(cfg.outputFolder,'KST_all_clusters.csv'));
save(fullfile(cfg.outputFolder,'KST_star_catalog.mat'), ...
    'catalog','allClusters','observationMap','metadata','cfg','M','counts','-v7.3');
fprintf('Catalog output: %s\n',cfg.outputFolder);
if cfg.showFigures
    figure('Color','w','Name','KST full-sky catalog');
    subplot(2,1,1);
    scatter(catalog.Longitude_deg,catalog.Latitude_deg,7,log10(catalog.MedianFlux_DN),'filled');
    xlim([0 360]); ylim([-90 90]); grid on;
    xlabel('Galaxy-frame longitude (deg)'); ylabel('Galaxy-frame latitude (deg)');
    title(sprintf('%d retained stars | full scan: %d',height(catalog),isComplete));
    cb=colorbar; ylabel(cb,'log10 median flux (DN)');
    subplot(2,1,2);
    histogram(catalog.RMSScatter_arcsec,40);
    xlabel('Within-cluster RMS angular scatter (arcsec)');
    ylabel('Catalog stars'); grid on;
    title('Repeat-measurement consistency (not absolute attitude accuracy)');
    figure('Color','w','Name','KST catalog coverage');
    if ~isempty(catalog)
        scatter3(catalog.X,catalog.Y,catalog.Z,6,log10(catalog.MedianFlux_DN),'filled');
    end
    axis equal; axis vis3d; grid on;
    xlabel('Galaxy X'); ylabel('Galaxy Y'); zlabel('Galaxy Z'); colorbar;
    title('Unit-vector catalog');
end

%% LOCAL FUNCTIONS
function i=lowerBound(a,x)
    % First index a(i)>=x (n+1 if none).
    lo=1; hi=numel(a)+1;
    while lo<hi
        m=floor((lo+hi)/2);
        if m<=numel(a) && a(m)<x, lo=m+1; else, hi=m; end
    end
    i=lo;
end
function i=upperBound(a,x)
    % Last index a(i)<=x (0 if none).
    lo=1; hi=numel(a)+1;
    while lo<hi
        m=floor((lo+hi)/2);
        if m<=numel(a) && a(m)<=x, lo=m+1; else, hi=m; end
    end
    i=lo-1;
end
