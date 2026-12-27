%% Compare sensor-only KST attitude solutions against independent capture truth
% Run KST_detect_stars.m and KST_run_attitude.m on the new PNG captures
% FIRST. This script consumes their already-computed attitude results and
% only then reads the optional .truth.csv validation sidecar for each image.
% No ground-truth value is provided to the solver.
clear; clc; close all;

attitudeMAT = 'D:\KSP\KerbalStarTracker\KST_star_detection\KST_attitude_results.mat';    % KST_attitude_results.mat; blank prompts
truthFolder = 'D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\';    % blank: use each PNG's original directory
outputFolder = '';   % blank: directory containing attitudeMAT
showFigures = true;

if isempty(attitudeMAT)
    [file,folder] = uigetfile('*.mat','Select KST_attitude_results.mat');
    if isequal(file,0), return; end
    attitudeMAT=fullfile(folder,file);
end
if isempty(outputFolder), outputFolder=fileparts(attitudeMAT); end
if isempty(outputFolder), outputFolder=pwd; end
if ~exist(outputFolder,'dir'), mkdir(outputFolder); end

S=load(attitudeMAT,'solutions','summary');
assert(isfield(S,'solutions') && isfield(S,'summary'), ...
    'Expected solutions and summary from KST_run_attitude.m.');
n=height(S.summary);
assert(numel(S.solutions)==n,'Solution count does not match image count.');
ImageFile=string(S.summary.ImageFile);
SolverStatus=string(S.summary.Status);
ValidationStatus=repmat("NOT_EVALUATED",n,1);
NumMatched=zeros(n,1);
FitRMS_arcsec=nan(n,1);
TruthUT_s=nan(n,1);
EstimatedQ=nan(n,4); TrueQ=nan(n,4); ErrorQ=nan(n,4);
AttitudeError_arcsec=nan(n,1);
BoresightError_arcsec=nan(n,1);

for k=1:n
    sol=S.solutions{k};
    NumMatched(k)=sol.NumMatched;
    FitRMS_arcsec(k)=sol.RMS_arcsec;
    fprintf('\n%s | %s\n',char(ImageFile(k)),sol.Status);
    [folder,stem,ext]=fileparts(char(ImageFile(k)));
    if ~isempty(truthFolder), folder=truthFolder; end
    truthPath=fullfile(folder,[stem '.truth.csv']);
    if exist(truthPath,'file')~=2
        ValidationStatus(k)="NO_TRUTH_FILE"; continue;
    end
    try
        T=readtable(truthPath,'TextType','string');
        needed={'ImageFile','UT_s','ReferenceFrame','CameraQw','CameraQx','CameraQy','CameraQz'};
        assert(height(T)==1 && all(ismember(needed,T.Properties.VariableNames)), ...
            'Unexpected truth CSV format.');
        assert(strcmpi(char(T.ImageFile),[stem ext]),'Image/sidecar filename mismatch.');
        assert(strcmp(char(T.ReferenceFrame),'GalaxyCubeControl local axes'), ...
            'Truth reference frame differs from the catalog.');
        qTrue=normalized([T.CameraQw T.CameraQx T.CameraQy T.CameraQz]);
        TrueQ(k,:)=qTrue;
        TruthUT_s(k)=T.UT_s;
        if ~sol.Solved
            ValidationStatus(k)="UNSOLVED"; continue;
        end
        qEst=normalized(sol.Quaternion_wxyz);
        EstimatedQ(k,:)=qEst;
        % Relative rotation q_true^-1 * q_est is sign invariant once canonicalized.
        % Quaternion order throughout: [w x y z]. No Aerospace Toolbox required.
        qErr=normalized(qmultiply([qTrue(1),-qTrue(2:4)],qEst));
        ErrorQ(k,:)=qErr;
        % atan2 is stable for very small errors (unlike acos(dot) near dot=1).
        AttitudeError_arcsec(k)=3600*2*atan2d(norm(qErr(2:4)),abs(qErr(1)));
        RTrue=qmatrix(qTrue); REst=qmatrix(qEst);
        u=RTrue(:,3); v=REst(:,3);
        BoresightError_arcsec(k)=3600*atan2d(norm(cross(u,v)),max(-1,min(1,u'*v)));
        ValidationStatus(k)="COMPARED";
        fprintf('  True q [w x y z]:      [%.10f %.10f %.10f %.10f]\n',qTrue);
        fprintf('  Estimated q [w x y z]: [%.10f %.10f %.10f %.10f]\n',qEst);
        fprintf('  Full attitude error: %.4f arcsec | boresight: %.4f arcsec | fit RMS: %.4f arcsec\n', ...
            AttitudeError_arcsec(k),BoresightError_arcsec(k),FitRMS_arcsec(k));
    catch error
        ValidationStatus(k)="INVALID_TRUTH_OR_SOLUTION";
        warning('Could not compare frame %d: %s',k,error.message);
    end
end

validation=table(ImageFile,SolverStatus,ValidationStatus,TruthUT_s,NumMatched,FitRMS_arcsec, ...
    TrueQ(:,1),TrueQ(:,2),TrueQ(:,3),TrueQ(:,4), ...
    EstimatedQ(:,1),EstimatedQ(:,2),EstimatedQ(:,3),EstimatedQ(:,4), ...
    ErrorQ(:,1),ErrorQ(:,2),ErrorQ(:,3),ErrorQ(:,4), ...
    AttitudeError_arcsec,BoresightError_arcsec, ...
    'VariableNames',{'ImageFile','SolverStatus','ValidationStatus','TruthUT_s','NumMatched', ...
    'FitRMS_arcsec','TrueQw','TrueQx','TrueQy','TrueQz','EstimatedQw','EstimatedQx', ...
    'EstimatedQy','EstimatedQz','ErrorQw','ErrorQx','ErrorQy','ErrorQz', ...
    'AttitudeError_arcsec','BoresightError_arcsec'});
good=ValidationStatus=="COMPARED";
fprintf('\nCompared %d/%d images.\n',nnz(good),n);
if any(good)
    a=AttitudeError_arcsec(good);
    fprintf('Full attitude error: median %.4f | RMS %.4f | max %.4f arcsec\n', ...
        median(a),sqrt(mean(a.^2)),max(a));
    if showFigures
        figure('Color','w','Name','KST ground truth validation');
        plot(find(good),AttitudeError_arcsec(good),'o-','LineWidth',1.5); hold on;
        plot(find(good),BoresightError_arcsec(good),'s-','LineWidth',1.5);
        plot(find(good),FitRMS_arcsec(good),'d--','LineWidth',1.5); grid on;
        xlabel('Frame index'); ylabel('Angular error (arcsec)');
        legend('Full attitude error vs truth','Boresight error vs truth', ...
            'Star fit residual (not truth error)','Location','best');
        title('Independent star tracker attitude validation');
    end
end
writetable(validation,fullfile(outputFolder,'KST_ground_truth_comparison.csv'));
save(fullfile(outputFolder,'KST_ground_truth_comparison.mat'),'validation');
disp(validation(:,{'SolverStatus','ValidationStatus','NumMatched','FitRMS_arcsec', ...
    'AttitudeError_arcsec','BoresightError_arcsec'}));

function q=normalized(q)
q=double(q(:)');
assert(numel(q)==4 && all(isfinite(q)) && norm(q)>0,'Invalid quaternion.');
q=q/norm(q);
if q(1)<0, q=-q; end
end

function q=qmultiply(a,b)
q=[a(1)*b(1)-dot(a(2:4),b(2:4)), ...
    a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end

function R=qmatrix(q)
q=normalized(q); w=q(1);x=q(2);y=q(3);z=q(4);
R=[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y); ...
   2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x); ...
   2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
end
