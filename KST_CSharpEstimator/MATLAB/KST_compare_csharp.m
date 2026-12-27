%% Validate C# results against independent truth and optional MATLAB estimates
% Use the exact PNG produced by "Save PNG + solve", with Save ground truth
% enabled. Existing MATLAB results are optional, but must use those PNGs.
clear; clc; close all;
captureFolder='D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker'; % blank -> choose folder with .truth.csv and .estimate.csv
matlabSummaryCSV='D:\KSP\KerbalStarTracker\KST_star_detection\KST_attitude_summary.csv'; % optional: KST_attitude_summary.csv for same PNGs
if isempty(captureFolder)
    captureFolder=uigetdir(pwd,'Select KST capture directory'); if isequal(captureFolder,0),return;end
end
files=dir(fullfile(captureFolder,'*.estimate.csv'));
assert(~isempty(files),'No estimate CSVs found.');
[~,order]=sort({files.name});files=files(order);
M=table();
if ~isempty(matlabSummaryCSV),M=readtable(matlabSummaryCSV,'TextType','string');end
n=numel(files);
image=strings(n,1); status=strings(n,1); fullErr=nan(n,1); boreErr=nan(n,1);
fit=nan(n,1); matDiff=nan(n,1); matTruth=nan(n,1); elapsed=nan(n,1);
matches=zeros(n,1); observed=zeros(n,1); truthAvailable=false(n,1); solved=false(n,1);
for k=1:n
    E=readtable(fullfile(files(k).folder,files(k).name),'TextType','string');
    image(k)=string(E.ImageFile);status(k)=string(E.Status);
    solved(k)=logical(E.Solved);elapsed(k)=E.Processing_s;matches(k)=E.Matched;observed(k)=E.Observed;
    if ~solved(k),continue;end
    q=normalize([E.qw E.qx E.qy E.qz]);fit(k)=E.RMS_arcsec;
    [~,stem]=fileparts(char(image(k)));
    tf=fullfile(captureFolder,[stem '.truth.csv']);
    if isfile(tf)
        T=readtable(tf,'TextType','string');
        assert(height(T)==1 && height(E)==1,'Expected a single row in each sidecar');
        assert(string(T.ImageFile)==image(k) && T.FrameID==E.FrameID && abs(T.UT_s-E.UT_s)<1e-6 && T.Width==E.Width && T.Height==E.Height && abs(T.VerticalFOV_deg-E.VerticalFOV_deg)<1e-6,'Mismatched frame metadata');
        truth=normalize([T.CameraQw T.CameraQx T.CameraQy T.CameraQz]);truthAvailable(k)=true;
        fullErr(k)=qdistance(q,truth);
        a=boresight(q);b=boresight(truth);
        boreErr(k)=atan2d(norm(cross(a,b)),dot(a,b))*3600;
    end
    if ~isempty(M)
        names=strings(height(M),1);
        for j=1:height(M),[~,name,ext]=fileparts(char(M.ImageFile(j)));names(j)=string([name ext]);end
        rows=find(names==image(k) & logical(M.Solved));
        if numel(rows)==1
            j=rows(1);
            qm=normalize([M.qw(j) M.qx(j) M.qy(j) M.qz(j)]);
            matDiff(k)=qdistance(q,qm);
            if truthAvailable(k),matTruth(k)=qdistance(qm,truth);end
        end
    end
end
out=table(image,status,solved,truthAvailable,matches,observed,fullErr,boreErr,fit,matDiff,matTruth,elapsed,...
    'VariableNames',{'ImageFile','Status','Solved','TruthAvailable','Matched','Observed','FullError_arcsec','BoresightError_arcsec','FitRMS_arcsec','CSharpVsMatlab_arcsec','MatlabTruthError_arcsec','Processing_s'});
disp(out);writetable(out,fullfile(captureFolder,'KST_csharp_validation.csv'));
fprintf('Solved %d/%d; independent truth available for %d solved frames\n',nnz(solved),n,nnz(truthAvailable));
fprintf('Full truth RMS %.3f arcsec; boresight RMS %.3f arcsec\n',rmsFinite(fullErr),rmsFinite(boreErr));
fprintf('C# vs MATLAB RMS %.3f arcsec; median processing %.3f s\n',rmsFinite(matDiff),median(elapsed,'omitnan'));
figure('Color','w');plot(fullErr,'-o','LineWidth',1.5);hold on;plot(boreErr,'-s','LineWidth',1.5);plot(fit,'--d','LineWidth',1.5);
legend('Full truth error','Boresight truth error','Fit RMS (not truth error)','Location','best');
xlabel('Frame');ylabel('Angle (arcsec)');grid on;title('C# optical attitude validation');
if any(isfinite(matDiff))
    figure('Color','w');plot(matDiff,'-o');hold on;plot(matTruth,'-s');plot(fullErr,'-d');
    legend('C# vs MATLAB','MATLAB vs truth','C# vs truth','Location','best');grid on;xlabel('Frame');ylabel('Angle (arcsec)');
end
function q=normalize(q)
q=q/norm(q);
end
function d=qdistance(a,b)
% Stable even at subarcsecond errors, insensitive to q vs -q.
v=a(1)*b(2:4)-b(1)*a(2:4)-cross(a(2:4),b(2:4));
w=dot(a,b);
d=2*atan2d(norm(v),abs(w))*3600;
end
function p=boresight(q)
w=q(1);x=q(2);y=q(3);z=q(4);p=[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)];p=p/norm(p);
end
function x=rmsFinite(a)
a=a(isfinite(a));if isempty(a),x=NaN;else,x=sqrt(mean(a.^2));end
end
