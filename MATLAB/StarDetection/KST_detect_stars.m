%% KST Phase 2/3 — star detection, subpixel centroids, camera rays
% Kerbal Space Program optical star tracker
% Requires MATLAB R2018b+ and Image Processing Toolbox.
% Edit the user settings, then Run. Empty imageFiles opens a file picker.
% Original lossless PNG captures are preferable to compressed WebP/JPEG.
% No spacecraft orientation or ground-truth information is used.
clear; clc; close all;

%% USER SETTINGS -----------------------------------------------------------
%calibrationFolder = 'D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\Calibration\fullSky1';
%files = dir(fullfile(calibrationFolder, 'frame_*.png'));
%imageFiles = fullfile(calibrationFolder, {files.name});

path = "D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\";

files = dir(fullfile(path, 'KST_*.png'));
imageFiles = fullfile(path, {files.name});

%imageFiles = {path + "prograde1.png", path + "prograde2.png", path + "retrograde1.png", path + "retrograde2.png"};  % e.g. {'C:\KSP\Screenshots\prograde.png','retrograde.png'}
cfg.verticalFOV_deg = 20;        % Match the Unity CAMERA vertical FOV
cfg.backgroundWindow = 21;       % Odd, larger than the stellar PSF (pixels)
cfg.noiseWindow = 25;            % Odd, local robust noise window (pixels)
cfg.smoothingSigma_px = 0.65;    % Detection only; NOT used for centroiding
cfg.minPeakDN = 5;               % Minimum smoothed peak above background (8-bit-equivalent DN)
cfg.detectionSigma = 5;          % Detection threshold relative to local MAD scale
cfg.noiseFloorDN = 0.75;         % Prevent zero threshold in quantized dark sky
cfg.minSeparation_px = 4;        % Suppress duplicate nearby maxima
cfg.apertureRadius_px = 4;       % Nominal centroid aperture radius
cfg.minApertureRadius_px = 2.5;  % Small aperture for nearby stars
cfg.annulusInner_px = 6;         % Annulus for fine local background correction
cfg.annulusOuter_px = 9;
cfg.weightSigma = 0.5;          % Ignore positive residuals below this noise multiplier
cfg.minSupportPixels = 3;        % Pixels above 1.5 local noise in aperture
cfg.minContrastSNR = 6;         % Heuristic contrast SNR, not photon-noise SNR
cfg.minFWHM_px = 0.8;            % Moment-equivalent FWHM limits
cfg.maxFWHM_px = 7;
cfg.maxAxisRatio = 2.7;
cfg.maxCentroidShift_px = 1.75;  % Reject centroids migrating far from original peak
cfg.rejectCrowded = false;      % If false, retain but flag close neighbors
cfg.rejectSaturated = false;    % If false, retain but flag saturated pixels
cfg.maxCandidates = 5000;       % Guard against pathological input/noise
cfg.centroidIterations = 3;     % Recenter circular aperture on subpixel result
cfg.showFigures = false;
cfg.showBrightestZoom = false;
cfg.maxLabels = 25;             % Label the brightest N stars
cfg.saveCSV = true;
cfg.saveMAT = true;
%cfg.outputFolder = fullfile(pwd,'KST_star_detection');
cfg.runSyntheticTest = true;

%cfg.outputFolder = fullfile(calibrationFolder, 'detections');
cfg.outputFolder = 'D:\KSP\KerbalStarTracker\KST_star_detection';

%% INPUT CHECKS ------------------------------------------------------------
assert(license('test','image_toolbox'), ...
    'The Image Processing Toolbox is required.');
assert(mod(cfg.backgroundWindow,2)==1 && cfg.backgroundWindow>=3, ...
    'backgroundWindow must be an odd integer >= 3.');
assert(mod(cfg.noiseWindow,2)==1 && cfg.noiseWindow>=3, ...
    'noiseWindow must be an odd integer >= 3.');
assert(cfg.annulusOuter_px>cfg.annulusInner_px && ...
    cfg.annulusInner_px>cfg.apertureRadius_px && ...
    cfg.apertureRadius_px>=cfg.minApertureRadius_px, ...
    'Require outer annulus > inner annulus > aperture >= minimum aperture.');
assert(cfg.verticalFOV_deg>0 && cfg.verticalFOV_deg<180, ...
    'Vertical field of view must be between 0 and 180 degrees.');
assert(cfg.smoothingSigma_px>0 && cfg.minSeparation_px>0 && ...
    cfg.noiseFloorDN>0 && cfg.maxCandidates>=1 && ...
    cfg.centroidIterations>=1, 'Invalid detection settings.');

if cfg.runSyntheticTest
    syntheticCentroidTest(cfg);
end
if isempty(imageFiles)
    [names,folder] = uigetfile( ...
        {'*.png;*.webp;*.jpg;*.jpeg;*.tif;*.tiff;*.bmp','Image files'; ...
         '*.*','All files'}, 'Select KST detector images', 'MultiSelect','on');
    if isequal(names,0)
        disp('No images selected.'); return;
    end
    if ischar(names), names = {names}; end
    imageFiles = cellfun(@(name) fullfile(folder,name),names,'UniformOutput',false);
elseif ischar(imageFiles) || isstring(imageFiles)
    imageFiles = cellstr(imageFiles);
end

if cfg.saveCSV || cfg.saveMAT
    if ~exist(cfg.outputFolder,'dir'), mkdir(cfg.outputFolder); end
end
results = struct([]);

%% PROCESS EACH IMAGE ------------------------------------------------------
for k = 1:numel(imageFiles)
    file = imageFiles{k};
    fprintf('\nProcessing: %s\n',file);
    [I,saturationMask] = readDetectorImage(file);
    [stars,diag] = detectStars(I,saturationMask,cfg);
    [H,W] = size(I);
    % Pixel-centre convention: MATLAB 1-based X right, Y down.
    % Unity camera-local axes: +X right, +Y up, +Z forward.
    f = H/(2*tand(cfg.verticalFOV_deg/2));
    cx = (W+1)/2; cy = (H+1)/2;
    rays = [(stars.X_px-cx)/f, -(stars.Y_px-cy)/f, ones(height(stars),1)];
    rays = rays./sqrt(sum(rays.^2,2));
    stars.CameraX = rays(:,1);
    stars.CameraY = rays(:,2);
    stars.CameraZ = rays(:,3);
    % Optional central plate scale; not a measured centroid uncertainty.
    plateScale_arcsec_per_px = (180/pi)*3600/f;

    results(k).ImagePath = file;
    results(k).ImageSize = [H W];
    results(k).Stars = stars;
    results(k).Camera = struct('FocalLength_px',f,'PrincipalPoint_px',[cx cy], ...
        'VerticalFOV_deg',cfg.verticalFOV_deg, ...
        'HorizontalFOV_deg',2*atand(W/(2*f)), ...
        'CentralPlateScale_arcsec_per_px',plateScale_arcsec_per_px, ...
        'RayAxes','+X right, +Y up, +Z forward; MATLAB X/Y are 1-based');
    results(k).Settings = cfg;
    results(k).Diagnostics = diag.Counts;

    fprintf('  Image: %d x %d | central plate scale %.2f arcsec/pixel\n',W,H,plateScale_arcsec_per_px);
    fprintf('  Candidates: %d | separated: %d | accepted: %d | tracking quality: %d\n', ...
        diag.Counts.RawPeaks,diag.Counts.SeparatedPeaks,height(stars),sum(stars.UsableForTracking));
    if isempty(stars)
        warning('No accepted stars. Try reducing minPeakDN or detectionSigma.');
    else
        fprintf('  Brightest accepted stars (intensity-sorted):\n');
        disp(stars(1:min(10,height(stars)), ...
            {'StarID','X_px','Y_px','Flux_DN','ContrastSNR','FWHM_px','UsableForTracking'}));
    end
    [~,stem] = fileparts(file);
    outStem = sprintf('%02d_%s',k,stem);
    if cfg.saveCSV
        writetable(stars,fullfile(cfg.outputFolder,[outStem '_stars.csv']));
    end
    if cfg.saveMAT
        frameResult = results(k); %#ok<NASGU>
        save(fullfile(cfg.outputFolder,[outStem '_stars.mat']),'frameResult');
    end
    if cfg.showFigures
        displayDiagnostics(I,stars,diag,stem,cfg);
    end
end
if cfg.saveMAT
    save(fullfile(cfg.outputFolder,'KST_all_frames.mat'),'results','cfg');
end
if cfg.saveCSV || cfg.saveMAT
    fprintf('\nOutput directory: %s\n',cfg.outputFolder);
end
fprintf('Done. Centroids and camera rays are in results(k).Stars.\n');

%% LOCAL FUNCTIONS ---------------------------------------------------------
function [I,saturationMask] = readDetectorImage(file)
    [A,map] = imread(file);
    if ~isempty(map), A = ind2rgb(A,map); end
    % Scale to 8-bit-equivalent digital numbers without quantizing again.
    A = 255*im2double(A);
    if ndims(A)==3 && size(A,3)>=3
        RGB = A(:,:,1:3);
        I = 0.2126*RGB(:,:,1)+0.7152*RGB(:,:,2)+0.0722*RGB(:,:,3);
        saturationMask = any(RGB>=254.5,3);
    elseif ismatrix(A)
        I = A;
        saturationMask = I>=254.5;
    else
        error('Unsupported image dimensions: %s',file);
    end
    if any(~isfinite(I(:))), error('Image contains nonfinite values.'); end
end

function [stars,diag] = detectStars(I,sat,cfg)
    [H,W] = size(I);
    B = medfilt2(I,[cfg.backgroundWindow cfg.backgroundWindow],'symmetric');
    R = I-B;
    % Robust local residual scale about zero; conservative on structured sky.
    noise = max(cfg.noiseFloorDN,1.4826*medfilt2(abs(R), ...
        [cfg.noiseWindow cfg.noiseWindow],'symmetric'));
    S = imgaussfilt(R,cfg.smoothingSigma_px,'Padding','symmetric');
    T = max(cfg.minPeakDN,cfg.detectionSigma*noise);
    M = imregionalmax(S,8) & S>=T;
    margin = ceil(cfg.annulusOuter_px+cfg.maxCentroidShift_px);
    if H<=2*margin || W<=2*margin
        error('Image is too small for the configured aperture and annulus.');
    end
    M(1:margin,:) = false; M(end-margin+1:end,:) = false;
    M(:,1:margin) = false; M(:,end-margin+1:end) = false;
    [yy,xx] = find(M);
    if isempty(xx)
        peak = zeros(0,1);
    else
        peak = S(sub2ind([H W],yy,xx));
    end
    [peak,order] = sort(peak,'descend');
    xx=xx(order); yy=yy(order);
    nRaw = numel(xx);
    nUse = min(nRaw,cfg.maxCandidates);
    xx=xx(1:nUse); yy=yy(1:nUse); peak=peak(1:nUse);
    if nRaw>nUse, warning('Candidate limit reached; only strongest peaks used.'); end
    % Nonmaximum suppression: retain strongest local maximum.
    keep = false(nUse,1);
    excluded = false(nUse,1);
    for j = 1:nUse
        if excluded(j), continue; end
        keep(j)=true;
        excluded = excluded | ((xx-xx(j)).^2+(yy-yy(j)).^2 < cfg.minSeparation_px^2);
    end
    xx=xx(keep); yy=yy(keep); peak=peak(keep);
    n = numel(xx);

    % Every row: X,Y,seedX,seedY,flux,peak,background,noise,SNR,nPixels,
    % FWHM major/minor/geometric,axis ratio,aperture,nearest separation,
    % centroid displacement,saturation,crowding,tracking quality.
    data = zeros(n,20);
    accepted = false(n,1);
    fail = struct('NoSignal',0,'Shape',0,'Contrast',0,'Shift',0,'Flagged',0);
    for j = 1:n
        x0=xx(j); y0=yy(j);
        distance = hypot(xx-x0,yy-y0);
        distance(j)=Inf;
        nearest = min(distance);
        if isempty(nearest), nearest=Inf; end
        radius = min(cfg.apertureRadius_px, ...
            max(cfg.minApertureRadius_px,0.45*nearest));
        crowded = nearest < 2*cfg.apertureRadius_px;
        pad = ceil(cfg.annulusOuter_px+cfg.maxCentroidShift_px);
        rows = y0-pad:y0+pad; cols = x0-pad:x0+pad;
        [X,Y] = meshgrid(cols,rows);
        patch = R(rows,cols);
        noise0 = noise(y0,x0);
        [fit,ok,reason] = centroidAperture(patch,X,Y,x0,y0,radius,noise0,cfg);
        if ~ok
            fail.(reason)=fail.(reason)+1; continue;
        end
        isSat = any(sat(rows,cols) & fit.Mask,'all');
        if (cfg.rejectCrowded && crowded) || (cfg.rejectSaturated && isSat)
            fail.Flagged=fail.Flagged+1; continue;
        end
        accepted(j)=true;
        clean = ~crowded && ~isSat;
        data(j,:) = [fit.X fit.Y x0 y0 fit.Flux peak(j) ...
            B(y0,x0)+fit.Offset fit.Noise fit.SNR fit.Support ...
            fit.FWHMmajor fit.FWHMminor fit.FWHM fit.AxisRatio radius nearest ...
            fit.Shift double(isSat) double(crowded) double(clean)];
    end
    data=data(accepted,:);
    [~,o]=sort(data(:,5),'descend');
    data=data(o,:);
    stars=array2table(data,'VariableNames',{'X_px','Y_px','PeakX_px','PeakY_px', ...
        'Flux_DN','DetectionPeak_DN','Background_DN','NoiseScale_DN','ContrastSNR', ...
        'SupportPixels','FWHMmajor_px','FWHMminor_px','FWHM_px','AxisRatio', ...
        'ApertureRadius_px','NearestCandidate_px','CentroidShift_px', ...
        'Saturated','Crowded','UsableForTracking'});
    stars.Saturated=logical(stars.Saturated);
    stars.Crowded=logical(stars.Crowded);
    stars.UsableForTracking=logical(stars.UsableForTracking);
    stars=addvars(stars,(1:height(stars))','Before',1,'NewVariableNames','StarID');
    diag.Background=B; diag.Residual=R; diag.Smoothed=S;
    diag.Threshold=T; diag.Seeds=[xx yy];
    diag.Counts=struct('RawPeaks',nRaw,'SeparatedPeaks',n, ...
        'Accepted',height(stars),'Usable',sum(stars.UsableForTracking),'Rejected',fail);
end

function [fit,ok,reason] = centroidAperture(R,X,Y,x0,y0,radius,noise0,cfg)
    % Compute intensity-weighted moments from UNSMOOTHED residual samples.
    % A local annulus estimates remaining sky offset after the median filter.
    fit=struct(); ok=false; reason='NoSignal';
    x=x0; y=y0;
    for it = 1:cfg.centroidIterations
        [w,mask,offset,noiseLocal] = apertureWeights(R,X,Y,x,y,radius,noise0,cfg);
        flux=sum(w(:));
        if flux<=0, return; end
        xn=sum(X(:).*w(:))/flux;
        yn=sum(Y(:).*w(:))/flux;
        if hypot(xn-x0,yn-y0)>cfg.maxCentroidShift_px
            reason='Shift'; return;
        end
        delta=hypot(xn-x,yn-y);
        x=xn; y=yn;
        if delta<1e-3, break; end
    end
    % Reevaluate at final aperture, then report moments of exactly these weights.
    [w,mask,offset,noiseLocal] = apertureWeights(R,X,Y,x,y,radius,noise0,cfg);
    flux=sum(w(:));
    if flux<=0, return; end
    x=sum(X(:).*w(:))/flux; y=sum(Y(:).*w(:))/flux;
    shift=hypot(x-x0,y-y0);
    if shift>cfg.maxCentroidShift_px, reason='Shift'; return; end
    support=nnz(mask & (R-offset>1.5*noiseLocal));
    snr=flux/(noiseLocal*sqrt(nnz(mask)));
    if support<cfg.minSupportPixels || snr<cfg.minContrastSNR
        reason='Contrast'; return;
    end
    dx=X-x; dy=Y-y;
    cxx=sum(w(:).*dx(:).^2)/flux;
    cyy=sum(w(:).*dy(:).^2)/flux;
    cxy=sum(w(:).*dx(:).*dy(:))/flux;
    eigenvalues=sort(max(eig([cxx cxy;cxy cyy]),0),'descend');
    widths=2*sqrt(2*log(2))*sqrt(eigenvalues);
    fwhm=sqrt(widths(1)*widths(2));
    axisRatio=widths(1)/max(widths(2),eps);
    if fwhm<cfg.minFWHM_px || widths(1)>cfg.maxFWHM_px || ...
            axisRatio>cfg.maxAxisRatio
        reason='Shape'; return;
    end
    fit=struct('X',x,'Y',y,'Flux',flux,'Mask',mask,'Offset',offset, ...
        'Noise',noiseLocal,'SNR',snr,'Support',support, ...
        'FWHMmajor',widths(1),'FWHMminor',widths(2),'FWHM',fwhm, ...
        'AxisRatio',axisRatio,'Shift',shift);
    ok=true; reason='';
end

function [w,mask,offset,noiseLocal] = apertureWeights(R,X,Y,x,y,radius,noise0,cfg)
    d2=(X-x).^2+(Y-y).^2;
    ann=d2>=cfg.annulusInner_px^2 & d2<=cfg.annulusOuter_px^2;
    a=R(ann);
    offset=median(a);
    noiseLocal=max([cfg.noiseFloorDN,noise0,1.4826*median(abs(a-offset))]);
    signal=R-offset;
    mask=d2<=radius^2;
    % Threshold selects pixels; don't subtract the threshold from weights.
    w=zeros(size(R));
    use=mask & signal>cfg.weightSigma*noiseLocal;
    w(use)=signal(use);
end

function displayDiagnostics(I,stars,d,name,cfg)
    figure('Name',['KST detection | ' name],'Color','w','NumberTitle','off');
    subplot(2,2,1);
    imshow(I,[]); title('Original intensity (display stretched)');
    subplot(2,2,2);
    imagesc(d.Background); axis image ij; colorbar; colormap(gca,gray);
    title('Local median sky background (DN)');
    subplot(2,2,3);
    R=d.Residual;
    % Positive residual displayed with robust scale so faint stars are visible.
    s=sort(max(R(:),0)); hi=max(1,s(max(1,ceil(0.999*numel(s)))));
    imshow(max(R,0),[0 hi]); title('Background-subtracted intensity');
    subplot(2,2,4);
    imshow(I,[]); hold on;
    good=stars.UsableForTracking; bad=~good;
    plot(stars.X_px(good),stars.Y_px(good),'go','MarkerSize',6,'LineWidth',0.8);
    plot(stars.X_px(bad),stars.Y_px(bad),'yo','MarkerSize',6,'LineWidth',0.8);
    for j=1:min(cfg.maxLabels,height(stars))
        text(stars.X_px(j)+5,stars.Y_px(j)-5,num2str(stars.StarID(j)), ...
            'Color','cyan','FontSize',7,'Clipping','on');
    end
    title(sprintf('%d accepted; %d tracking-quality',height(stars),sum(good)));
    hold off;
    sgtitle(strrep(name,'_','\_'));
    if cfg.showBrightestZoom && ~isempty(stars)
        j=find(good,1); if isempty(j), j=1; end
        sx=stars.X_px(j); sy=stars.Y_px(j);
        x0=stars.PeakX_px(j); y0=stars.PeakY_px(j);
        p=ceil(cfg.annulusOuter_px);
        cols=x0-p:x0+p; rows=y0-p:y0+p;
        figure('Name',['Brightest clean centroid | ' name],'Color','w','NumberTitle','off');
        imagesc(cols,rows,d.Residual(rows,cols)); axis image ij; colorbar;
        colormap(gca,parula); hold on;
        th=linspace(0,2*pi,181);
        plot(sx+stars.ApertureRadius_px(j)*cos(th), ...
             sy+stars.ApertureRadius_px(j)*sin(th),'w--','LineWidth',1.2);
        plot(x0,y0,'wx','MarkerSize',12,'LineWidth',1.6);
        plot(sx,sy,'r+','MarkerSize',14,'LineWidth',1.7);
        xlabel('X (column, px)'); ylabel('Y (row, px)');
        title(sprintf('Star %d: centroid (%.3f, %.3f) px',stars.StarID(j),sx,sy));
        legend('Centroid aperture (approx.)','Integer peak','Subpixel centroid','Location','best');
        hold off;
    end
end

function syntheticCentroidTest(cfg)
    % Isolated, noiseless Gaussian at a known noninteger position; validates
    % the complete detection/centroid code, not real KSP measurement accuracy.
    [X,Y]=meshgrid(1:96,1:96);
    truth=[47.37 51.68];
    I=12+0.015*X+0.01*Y+100*exp(-((X-truth(1)).^2+(Y-truth(2)).^2)/(2*1.1^2));
    [s,~]=detectStars(I,false(size(I)),cfg);
    if isempty(s)
        warning('Synthetic test: no star detected under current settings.'); return;
    end
    [err,j]=min(hypot(s.X_px-truth(1),s.Y_px-truth(2)));
    fprintf('Synthetic Gaussian: true (%.3f, %.3f), measured (%.3f, %.3f), error %.4f px\n', ...
        truth(1),truth(2),s.X_px(j),s.Y_px(j),err);
    if err>0.1
        warning('Synthetic test error exceeds 0.1 px under current settings.');
    end
end
