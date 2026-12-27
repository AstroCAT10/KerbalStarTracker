%% KST Phase 5: one-time lost-in-space pair index
% Base MATLAB; Statistics Toolbox is optional for the separate solver.
clear; clc;
catalogCSV='D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\Calibration\fullSky1\catalog\KST_star_catalog.csv';  % KST_star_catalog.csv; blank prompts
outputMAT='';   % blank -> KST_pattern_index.mat beside catalog CSV
cfg.navigationStars=8000;           % bright seed subset; full catalog retained for confirmation
cfg.navigationMaxScatter_arcsec=30;
cfg.minIndependentViews=2;
cfg.fullMaxScatter_arcsec=60;
cfg.verticalFOV_deg=20;
cfg.horizontalFOV_deg=20;
cfg.minPairAngle_deg=6;
cfg.maxPairMargin_deg=0.10;         % tolerance beyond physical diagonal
cfg.blockSize=256;

if isempty(catalogCSV)
    [f,p]=uigetfile('*.csv','Select KST_star_catalog.csv');
    if isequal(f,0), return; end
    catalogCSV=fullfile(p,f);
end
if isempty(outputMAT)
    outputMAT=fullfile(fileparts(catalogCSV),'KST_pattern_index.mat');
end
T=readtable(catalogCSV);
need={'CatalogID','X','Y','Z','IndependentViews','MedianFlux_DN','RMSScatter_arcsec'};
assert(all(ismember(need,T.Properties.VariableNames)),'Missing catalog columns.');
valid=all(isfinite([T.X T.Y T.Z]),2) & isfinite(T.MedianFlux_DN) & T.MedianFlux_DN>0 & ...
    isfinite(T.RMSScatter_arcsec) & T.RMSScatter_arcsec<=cfg.fullMaxScatter_arcsec & ...
    T.IndependentViews>=cfg.minIndependentViews;
if ismember('AmbiguousFrames',T.Properties.VariableNames)
    valid=valid & T.AmbiguousFrames==0;
end
T=T(valid,:);
assert(height(T)>=8,'Insufficient catalog stars.');
assert(numel(unique(T.CatalogID))==height(T),'Duplicate catalog IDs.');
V=[T.X T.Y T.Z];
norms=sqrt(sum(V.^2,2));
assert(all(abs(norms-1)<1e-3),'Catalog vectors are not unit vectors.');
V=V./norms;
eligible=find(T.RMSScatter_arcsec<=cfg.navigationMaxScatter_arcsec);
[~,o]=sort(T.MedianFlux_DN(eligible),'descend');
nav=eligible(o(1:min(numel(o),cfg.navigationStars)));
assert(numel(nav)>=8,'Insufficient navigation stars.');
N=V(nav,:); n=size(N,1);
maxPair=2*atand(hypot(tand(cfg.verticalFOV_deg/2),tand(cfg.horizontalFOV_deg/2)))+cfg.maxPairMargin_deg;
assert(cfg.minPairAngle_deg>0 && cfg.minPairAngle_deg<maxPair && maxPair<180,'Invalid index angular range.');
loCos=cosd(maxPair); hiCos=cosd(cfg.minPairAngle_deg);
nBlocks=ceil(n/cfg.blockSize);
A=cell(nBlocks,1); B=A; D=A;
fprintf('Catalog: %d verification stars; %d navigation seeds.\n',height(T),n);
for k=1:nBlocks
    ii=(k-1)*cfg.blockSize+1:min(k*cfg.blockSize,n);
    dots=N(ii,:)*N';
    good=dots>=loCos & dots<=hiCos;
    % Store each unordered pair only once.
    good=good & ((1:n)>ii');
    [i,j]=find(good);
    [aa,bb]=deal(nav(ii(i)),nav(j));
    A{k}=uint32(aa(:)); B{k}=uint32(bb(:));
    D{k}=acosd(max(-1,min(1,dots(sub2ind(size(dots),i,j)))));
    if mod(k,10)==0 || k==nBlocks
        fprintf('  pair index block %d/%d\n',k,nBlocks);
    end
end
pairA=vertcat(A{:}); pairB=vertcat(B{:}); angles=vertcat(D{:});
[angles,order]=sort(angles);
pairA=pairA(order); pairB=pairB(order);
[xSorted,xOrder]=sort(V(:,1));
index=struct('SchemaVersion',1,'ReferenceFrame','GalaxyCubeControl local axes', ...
    'Vectors',V,'CatalogID',T.CatalogID,'Flux',T.MedianFlux_DN, ...
    'Scatter_arcsec',T.RMSScatter_arcsec,'IndependentViews',T.IndependentViews, ...
    'NavRows',uint32(nav),'PairA',pairA,'PairB',pairB,'PairAngle_deg',angles, ...
    'XSorted',xSorted,'XOrder',uint32(xOrder), ...
    'MinPairAngle_deg',cfg.minPairAngle_deg,'MaxPairAngle_deg',maxPair,'Settings',cfg);
fprintf('Indexed %d unordered pairs (%.2f–%.2f deg).\n',numel(angles),cfg.minPairAngle_deg,maxPair);
save(outputMAT,'index','-v7.3');
fprintf('Saved: %s\n',outputMAT);
