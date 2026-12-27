%% KST lost-in-space demo: synthetic verification and real captured images
% Run KST_build_pattern_index.m once, and KST_detect_stars.m on fresh camera
% images. Select their resulting .mat files below. No truth for real images.
clear; clc; close all;
indexMAT='D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\Calibration\fullSky1\catalog\KST_pattern_index.mat';
detectionMAT='D:\KSP\KerbalStarTracker\KST_star_detection\KST_all_frames.mat';
outputFolder='D:\KSP\KerbalStarTracker\KST_star_detection';
runSyntheticTests=false;
numSyntheticTests=5;
syntheticNoise_arcsec=7; % per tangent-like component of injected ray error
syntheticFalseStars=10;
runRealImages=true;
showFigures=true;
solverCfg=struct();
% Examples:
% solverCfg.useKDTree=false;          % force base-MATLAB fallback
% solverCfg.maxAnchorPairs=80;        % larger bounded acquisition search
% solverCfg.pairAngleTolerance_deg=0.03; % widen only if needed
% solverCfg.finalGate_deg=0.02;

if isempty(indexMAT)
    [f,p]=uigetfile('*.mat','Select KST_pattern_index.mat');
    if isequal(f,0), return; end
    indexMAT=fullfile(p,f);
end
s=load(indexMAT,'index'); index=s.index;
if runSyntheticTests
    fprintf('\n=== Synthetic tests using catalog geometry ===\n');
    rng(2026);
    err=nan(numSyntheticTests,1); success=false(numSyntheticTests,1);
    tx=tand(index.Settings.horizontalFOV_deg/2);
    ty=tand(index.Settings.verticalFOV_deg/2);
    for k=1:numSyntheticTests
        q=randn(1,4); q=q/norm(q);
        Rtrue=quatMatrix(q);
        B=index.Vectors*Rtrue; z=B(:,3);
        rows=find(z>0 & abs(B(:,1))<=z*tx & abs(B(:,2))<=z*ty);
        [~,order]=sort(index.Flux(rows),'descend');
        rows=rows(order(1:min(70,numel(order))));
        B=B(rows,:);
        B=B+randn(size(B))*deg2rad(syntheticNoise_arcsec/3600);
        B=B./sqrt(sum(B.^2,2));
        junk=[(2*rand(syntheticFalseStars,1)-1)*tx*0.95, ...
              (2*rand(syntheticFalseStars,1)-1)*ty*0.95, ...
              ones(syntheticFalseStars,1)];
        junk=junk./sqrt(sum(junk.^2,2));
        % Interleave false observations among the true bright-ranked stars.
        NN=size(B,1)+syntheticFalseStars;
        spurious=sort(randperm(NN,syntheticFalseStars));
        real=setdiff(1:NN,spurious,'stable');
        input=zeros(NN,3);input(real,:)=B;input(spurious,:)=junk;
        [sol,m]=KST_solve_attitude(input,index,solverCfg); %#ok<ASGLU>
        if sol.Solved
            err(k)=3600*acosd(max(-1,min(1,(trace(Rtrue'*sol.R_CameraToGalaxy)-1)/2)));
            success(k)=err(k)<60; % synthetic pass criterion, not a real-world requirement
            % Independently verify quaternion conversion.
            assert(norm(quatMatrix(sol.Quaternion_wxyz)-sol.R_CameraToGalaxy,'fro')<1e-8, ...
                'Quaternion/matrix inconsistency');
            fprintf('Trial %d: %d/%d matches | residual %.2f arcsec | true error %.2f arcsec | %.2f s\n', ...
                k,sol.NumMatched,sol.NumObserved,sol.RMS_arcsec,err(k),sol.Elapsed_s);
        else
            fprintf('Trial %d: %s\n',k,sol.Status);
        end
    end
    fprintf('Synthetic tests: %d/%d true-error passes.\n',sum(success),numSyntheticTests);
    fprintf('A same-catalog synthetic test is not an independent validation of the KSP reference frame.\n');
end

if ~runRealImages, return; end
if isempty(detectionMAT)
    [f,p]=uigetfile('*.mat','Select KST_all_frames.mat from independent camera images');
    if isequal(f,0), return; end
    detectionMAT=fullfile(p,f);
end
D=load(detectionMAT,'results');
assert(isfield(D,'results'),'Expected results from KST_detect_stars.m.');
results=D.results;
if isempty(outputFolder), outputFolder=fullfile(fileparts(detectionMAT),'attitude'); end
if ~exist(outputFolder,'dir'), mkdir(outputFolder); end
solutions=cell(numel(results),1); allMatches=cell(numel(results),1);
summary=table();
for k=1:numel(results)
    frame=results(k);
    fprintf('\n=== Frame %d: %s ===\n',k,frame.ImagePath);
    [sol,matched]=KST_solve_attitude(frame.Stars,index,solverCfg);
    solutions{k}=sol; allMatches{k}=matched;
    fprintf('Status %s | %d/%d matches | RMS %.3f arcsec | %.3f s\n', ...
        sol.Status,sol.NumMatched,sol.NumObserved,sol.RMS_arcsec,sol.Elapsed_s);
    if sol.Solved
        fprintf('Camera -> galaxy quaternion [w x y z]: [%.10f %.10f %.10f %.10f]\n',sol.Quaternion_wxyz);
        fprintf('Pointing lon/lat: %.6f deg, %.6f deg\n',sol.PointingLongitude_deg,sol.PointingLatitude_deg);
        disp(sol.R_CameraToGalaxy);
    end
    q=sol.Quaternion_wxyz;
    row=table(string(frame.ImagePath),string(sol.Status),sol.Solved, ...
        sol.NumObserved,sol.NumMatched,sol.MatchFraction,sol.RMS_arcsec, ...
        q(1),q(2),q(3),q(4),sol.PointingLongitude_deg,sol.PointingLatitude_deg, ...
        sol.Elapsed_s,'VariableNames',{'ImageFile','Status','Solved','Observed','Matched', ...
        'MatchFraction','RMS_arcsec','qw','qx','qy','qz','PointingLongitude_deg', ...
        'PointingLatitude_deg','Elapsed_s'});
    if k==1, summary=row; else, summary=[summary;row]; end %#ok<AGROW>
    [~,stem]=fileparts(char(frame.ImagePath));
    if sol.Solved
        writetable(matched,fullfile(outputFolder,sprintf('%03d_%s_matches.csv',k,stem)));
    end
    if showFigures && sol.Solved
        figure('Color','w','Name',['KST attitude | ' stem]);
        subplot(1,2,1);
        if exist(frame.ImagePath,'file')==2
            im=imread(frame.ImagePath);
            if ndims(im)==3, image(im); else, imagesc(im); colormap(gca,gray); end
        else
            xlim([1 frame.ImageSize(2)]);ylim([1 frame.ImageSize(1)]);
        end
        axis image ij; hold on;
        x=frame.Stars.X_px(matched.ObservationRow); y=frame.Stars.Y_px(matched.ObservationRow);
        plot(x,y,'co','MarkerSize',8,'LineWidth',1.0);
        for jj=1:min(12,height(matched))
            text(x(jj)+5,y(jj),num2str(matched.CatalogID(jj)),'Color','yellow','FontSize',8);
        end
        title(sprintf('%d matched stars',sol.NumMatched)); xlabel('X pixel'); ylabel('Y pixel');
        subplot(1,2,2);
        histogram(matched.Residual_arcsec,20);
        xlabel('Angular residual (arcsec)'); ylabel('Matches'); grid on;
        title(sprintf('RMS %.2f arcsec (fit residual)',sol.RMS_arcsec));
    end
end
writetable(summary,fullfile(outputFolder,'KST_attitude_summary.csv'));
save(fullfile(outputFolder,'KST_attitude_results.mat'),'solutions','allMatches','summary','solverCfg');
fprintf('\nSaved attitude outputs in %s\n',outputFolder);

function R=quatMatrix(q)
% Active rotation, scalar-first quaternion. Normalized on entry.
q=q/norm(q); w=q(1); x=q(2); y=q(3); z=q(4);
R=[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y); ...
   2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x); ...
   2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
end
