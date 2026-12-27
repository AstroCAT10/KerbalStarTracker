function KST_plot_multitracker(eventFile,mekfFile)
% KST_plot_multitracker(eventFile,mekfFile)
% Choose the .multitracker.csv and optional .mekf.csv from the SAME run.
% Rejected/invalid source frames not solved by the optical worker never enter
% the fusion queue; missing markers therefore also indicate optical blackout.
% The MEKF 3-sigma is principal-axis uncertainty, not true attitude error.
if nargin<1 || isempty(eventFile)
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.multitracker.csv','Select multi-tracker event log');
    if isequal(f,0), return; end
    eventFile=fullfile(p,f);
end
if nargin<2
    [f,p]=uigetfile('D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\*.mekf.csv','Select matching MEKF log (Cancel to skip)',fileparts(eventFile));
    if isequal(f,0), mekfFile=''; else, mekfFile=fullfile(p,f); end
end
T=readtable(eventFile,'TextType','string');
if isempty(T), error('No source events in this log.'); end
accepted=ismember(T.Result,["INITIALIZED","OPTICAL_ACCEPTED"]);
ids=unique(T.PartFlightID,'stable'); n=numel(ids);
t0=min(T.AcquisitionUT_s);
M=[];
if ~isempty(mekfFile)
    M=readtable(mekfFile,'TextType','string');
    if ~isempty(M), t0=min(t0,min(M.UT_s)); end
end
t=T.AcquisitionUT_s-t0; a=T.ArrivalUT_s-t0;
colors=lines(n);
fprintf('Source ID (part flight ID) | accepted | rejected | median age (s) | replayed later frames | median accepted NIS\n');
figure('Name','KST multi-tracker fusion'); L=tiledlayout(5,1,'TileSpacing','compact','Padding','compact');
ax(1)=nexttile;hold on;grid on;
for j=1:n
    s=T.PartFlightID==ids(j);good=s&accepted;bad=s&~accepted;
    plot(t(good),j*ones(nnz(good),1),'.','Color',colors(j,:),'MarkerSize',12,'DisplayName',sprintf('Part %u',ids(j)));
    plot(t(bad),j*ones(nnz(bad),1),'x','Color',colors(j,:),'HandleVisibility','off');
    fprintf('%u | %d | %d | %.3f | %d | %.3f\n',ids(j),nnz(good),nnz(bad),median(T.Age_s(good),'omitnan'),sum(T.Replayed(s)),median(T.NIS(good),'omitnan'));
end
yticks(1:n);yticklabels(string(ids));ylim([.5 n+.5]);ylabel('Part flight ID');title('Optical acquisition epochs: dots accepted, crosses rejected');
ax(2)=nexttile;hold on;grid on;
for j=1:n
    s=T.PartFlightID==ids(j);
    scatter(a(s),T.Age_s(s),10,colors(j,:),'filled','DisplayName',sprintf('Part %u',ids(j)));
end
ylabel('Age (s)');title('Acquisition to fusion processing latency');legend('Location','best');
ax(3)=nexttile;hold on;grid on;
for j=1:n
    s=T.PartFlightID==ids(j);
    scatter(a(s),T.NIS(s),10,colors(j,:),'filled');
end
yline(16.27,'--','Default gate');ylabel('NIS');title('Pre-update innovation (first initialization has no NIS)');
ax(4)=nexttile;hold on;grid on;
stem(a(accepted),T.Replayed(accepted),'.');ylabel('Later updates');title('Accepted optical corrections replayed');
ax(5)=nexttile;hold on;grid on;
if ~isempty(M)
    plot(M.UT_s-t0,M.Attitude3SigmaMax_arcsec,'DisplayName','MEKF principal 3\sigma');
    plot(M.UT_s-t0,M.Attitude3SigmaLimit_arcsec,'--','DisplayName','Validity limit');
    bad=~logical(M.Valid);
    plot(M.UT_s(bad)-t0,M.Attitude3SigmaMax_arcsec(bad),'rx','DisplayName','Invalid');ylabel('Arcsec');legend('Location','best');
    title('MEKF uncertainty/validity (not truth error)');
else
    plot(a,T.ArrivalUT_s-T.LastOpticalUT_s);ylabel('Seconds');title('Age of newest accepted optical measurement');
end
xlabel(L,'Simulation time (s)');linkaxes(ax,'x');
fprintf('Accepted %d / %d attempted updates (%.1f%%); replayed insertions: %d\n',nnz(accepted),height(T),100*mean(accepted),nnz(accepted&T.Replayed>0));
fprintf('Use KST_compare_mekf / existing control plots with gyro truth log for accuracy.\n');
end
