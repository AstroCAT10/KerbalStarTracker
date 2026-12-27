function KST_export_index(indexMAT, outputBIN)
% Export the existing validated KST_pattern_index.mat, no recalibration.
% Schema 1, little-endian; doubles; pair rows converted to C# zero-based.
if nargin<1 || isempty(indexMAT)
    [f,p]=uigetfile('*.mat','Select KST_pattern_index.mat');
    if isequal(f,0), return; end
    indexMAT=fullfile(p,f);
end
if nargin<2 || isempty(outputBIN)
    outputBIN=fullfile(fileparts(indexMAT),'KST_pattern_index.bin');
end
s=load(indexMAT,'index'); index=s.index;
assert(index.SchemaVersion==1,'Unexpected source schema');
V=double(index.Vectors); n=size(V,1); m=numel(index.PairAngle_deg);
assert(size(V,2)==3 && n>=8 && n<=2e6 && m>=1 && m<=3e7);
assert(all(isfinite(V(:))) && all(abs(sum(V.^2,2)-1)<1e-6));
id=double(index.CatalogID(:)); a=double(index.PairA(:)); b=double(index.PairB(:));
ang=double(index.PairAngle_deg(:)); 
assert(numel(id)==n && all(isfinite(id)) && all(id==fix(id)) && all(abs(id)<=double(intmax('int32'))) && numel(unique(id))==n);
assert(numel(a)==m && numel(b)==m && all(a>=1 & a<=n & a==fix(a) & b>=1 & b<=n & b==fix(b) & a~=b));
assert(all(isfinite(ang)) && issorted(ang) && all(ang>=index.MinPairAngle_deg-1e-8 & ang<=index.MaxPairAngle_deg+1e-8));
tmp=[char(outputBIN) '.tmp'];
fid=fopen(tmp,'w','ieee-le'); assert(fid>=0,'Cannot open destination');
closer=onCleanup(@() fclose(fid));
assert(fwrite(fid,uint8('KSTIDX01'),'uint8')==8);
assert(fwrite(fid,int32([n m]),'int32')==2);
assert(fwrite(fid,[index.Settings.verticalFOV_deg index.Settings.horizontalFOV_deg index.MinPairAngle_deg index.MaxPairAngle_deg],'double')==4);
assert(fwrite(fid,V.','double')==3*n);
assert(fwrite(fid,int32(id),'int32')==n);
assert(fwrite(fid,ang,'double')==m);
assert(fwrite(fid,int32(a-1),'int32')==m);
assert(fwrite(fid,int32(b-1),'int32')==m);
assert(ftell(fid)==48+28*n+16*m,'Wrong byte count');
clear closer;
[ok,msg]=movefile(tmp,outputBIN,'f'); assert(ok,msg);
fprintf('Exported %d stars, %d pairs, %.1f MiB to:\n%s\n',n,m,(48+28*n+16*m)/2^20,outputBIN);
end
