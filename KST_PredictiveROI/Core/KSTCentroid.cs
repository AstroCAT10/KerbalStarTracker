using System;
using System.Collections.Generic;
using System.Threading;

namespace KerbalStarTracker.Core
{
    public sealed class Observation
    {
        // Exported image coordinates use MATLAB's one-based pixel centers.
        public double Xpx, Ypx, FluxDN, ContrastSNR, Fwhm, AxisRatio;
        public bool Crowded, Saturated;
        public V3 Ray;
        public bool Usable { get { return !Crowded && !Saturated && ContrastSNR>=8; } }
        public Observation() {}
        public Observation(V3 ray,double flux) { Ray=ray; FluxDN=flux; ContrastSNR=100; Xpx=Ypx=double.NaN; }
    }
    public sealed class Detection
    {
        public readonly List<Observation> Stars=new List<Observation>();
        public int RawPeaks, SeparatedPeaks;
    }
    public static partial class KSTCentroid
    {
        private const double Scale=10000.0;
        private const int Margin=11;
        private struct Peak
        {
            public int X,Y; public double Value;
            public Peak(int x,int y,double val) { X=x;Y=y;Value=val; }
        }
        // Input row zero is TOP, RGBRGB... no gamma transform. 8-bit detector DN.
        public static Detection Detect(byte[] rgb,int w,int h,double vfov,CancellationToken ct)
        {
            if(w<=2*Margin || h<=2*Margin || w>4096 || h>4096 || rgb.Length!=3*w*h || !(vfov>0 && vfov<180))
                throw new ArgumentException("Invalid detector dimensions or field of view");
            int n=w*h;
            var lum=new int[n]; var sat=new bool[n];
            for(int i=0,k=0;i<n;i++,k+=3)
            {
                int r=rgb[k],g=rgb[k+1],b=rgb[k+2];
                // Exact integer numerators of the same linear combination as MATLAB.
                lum[i]=2126*r+7152*g+722*b; sat[i]=r==255 || g==255 || b==255;
            }
            // Median filtering operates on integer numerators so there is no
            // grayscale rounding; linear conversion to DN happens after filtering.
            int[] bg=MedianFilter(lum,w,h,10,ct); var abs=new int[n];
            var residual=new double[n];
            for(int i=0;i<n;i++) { int r=lum[i]-bg[i]; abs[i]=Math.Abs(r); residual[i]=r/Scale; }
            int[] mad=MedianFilter(abs,w,h,12,ct);
            var noise=new double[n]; for(int i=0;i<n;i++) noise[i]=Math.Max(0.75,1.4826*mad[i]/Scale);
            var smooth=Gaussian(residual,w,h,ct);
            var peaks=new List<Peak>();
            for(int y=Margin;y<h-Margin;y++)
            {
                ct.ThrowIfCancellationRequested();
                for(int x=Margin;x<w-Margin;x++)
                {
                    int k=y*w+x; double v=smooth[k];
                    if(v<Math.Max(5,5*noise[k])) continue;
                    bool local=true;
                    for(int dy=-1;dy<=1 && local;dy++) for(int dx=-1;dx<=1;dx++)
                    {
                        if(dx==0 && dy==0) continue;
                        double z=smooth[k+dy*w+dx];
                        // Local plateau ties prefer earlier column-major coordinates.
                        if(z>v || (z==v && (dx<0 || (dx==0 && dy<0)))) { local=false;break; }
                    }
                    if(local) peaks.Add(new Peak(x,y,v));
                }
            }
            var result=new Detection {RawPeaks=peaks.Count};
            peaks.Sort((a,b)=>{int c=b.Value.CompareTo(a.Value); if(c!=0)return c; c=a.X.CompareTo(b.X);return c!=0?c:a.Y.CompareTo(b.Y);});
            if(peaks.Count>5000) peaks.RemoveRange(5000,peaks.Count-5000);
            var selected=new List<Peak>();
            foreach(Peak p in peaks)
            {
                bool keep=true;
                foreach(Peak q in selected) { int dx=p.X-q.X,dy=p.Y-q.Y; if(dx*dx+dy*dy<16){keep=false;break;} }
                if(keep) selected.Add(p);
            }
            result.SeparatedPeaks=selected.Count;
            // All separated candidates influence crowding, even failed centroid fits.
            var annulus=new double[(2*Margin+1)*(2*Margin+1)];
            var weights=new double[annulus.Length];
            for(int j=0;j<selected.Count;j++)
            {
                ct.ThrowIfCancellationRequested();
                Peak p=selected[j]; double near2=double.PositiveInfinity;
                for(int k=0;k<selected.Count;k++) if(k!=j)
                {
                    int dx=p.X-selected[k].X,dy=p.Y-selected[k].Y;
                    near2=Math.Min(near2,dx*dx+dy*dy);
                }
                double radius=Math.Min(4,Math.Max(2.5,0.45*Math.Sqrt(near2)));
                Observation star=Fit(p,radius,near2<64,residual,noise[p.Y*w+p.X],sat,w,h,vfov,annulus,weights);
                if(star!=null) result.Stars.Add(star);
            }
            result.Stars.Sort((a,b)=>b.FluxDN.CompareTo(a.FluxDN));
            return result;
        }
        private static int Reflect(int x,int length)
        {
            while(x<0 || x>=length) x=x<0?-x-1:2*length-x-1;
            return x;
        }
        // Exact running median via compressed-value two-level histogram.
        // Rank compression retains all distinct input values, not DN buckets.
        private static int[] MedianFilter(int[] image,int w,int h,int radius,CancellationToken ct)
        {
            int max=0; foreach(int v in image) max=Math.Max(max,v);
            var map=new int[max+1];
            foreach(int v in image) map[v]=1;
            int count=0;
            for(int i=0;i<map.Length;i++) if(map[i]!=0) count++;
            var value=new int[count]; int next=0;
            for(int i=0;i<map.Length;i++) if(map[i]!=0) {value[next]=i;map[i]=next++;}
            var ranks=new int[image.Length]; for(int i=0;i<image.Length;i++) ranks[i]=map[image[i]];
            const int shift=6; const int groupSize=1<<shift;
            int groups=(count+groupSize-1)/groupSize;
            var hist=new int[count]; var coarse=new int[groups]; var output=new int[image.Length];
            int side=2*radius+1, target=(side*side)/2+1;
            var xpad=new int[w+2*radius]; var yindex=new int[side];
            for(int i=0;i<xpad.Length;i++) xpad[i]=Reflect(i-radius,w);
            for(int y=0;y<h;y++)
            {
                ct.ThrowIfCancellationRequested();
                Array.Clear(hist,0,hist.Length); Array.Clear(coarse,0,coarse.Length);
                for(int j=0;j<side;j++)
                {
                    int row=Reflect(y+j-radius,h)*w; yindex[j]=row;
                    for(int k=0;k<side;k++) {int r=ranks[row+xpad[k]];hist[r]++;coarse[r>>shift]++;}
                }
                int group=0,less=0;
                for(int x=0;x<w;x++)
                {
                    while(less>=target) { group--;less-=coarse[group]; }
                    while(less+coarse[group]<target) { less+=coarse[group];group++; }
                    int k0=group<<shift,med=k0,acc=less;
                    while(acc+hist[med]<target) {acc+=hist[med];med++;}
                    output[y*w+x]=value[med];
                    if(x==w-1) break;
                    int remove=xpad[x],add=xpad[x+side];
                    for(int j=0;j<side;j++)
                    {
                        int r=ranks[yindex[j]+remove],a=ranks[yindex[j]+add]; if(r==a)continue;
                        hist[r]--;hist[a]++;
                        int rg=r>>shift,ag=a>>shift;
                        coarse[rg]--;coarse[ag]++;
                        if(rg<group)less--; if(ag<group)less++;
                    }
                }
            }
            return output;
        }
        private static double[] Gaussian(double[] r,int w,int h,CancellationToken ct)
        {
            double[] g=new double[5]; double sum=0;
            for(int i=-2;i<=2;i++){g[i+2]=Math.Exp(-i*i/(2*0.65*0.65));sum+=g[i+2];}
            for(int i=0;i<5;i++)g[i]/=sum;
            var temp=new double[r.Length]; var s=new double[r.Length];
            for(int y=0;y<h;y++)
            {
                ct.ThrowIfCancellationRequested();
                for(int x=0;x<w;x++) { double v=0;for(int k=-2;k<=2;k++)v+=g[k+2]*r[y*w+Reflect(x+k,w)];temp[y*w+x]=v; }
            }
            for(int y=0;y<h;y++)
            {
                ct.ThrowIfCancellationRequested();
                for(int x=0;x<w;x++) { double v=0;for(int k=-2;k<=2;k++)v+=g[k+2]*temp[Reflect(y+k,h)*w+x];s[y*w+x]=v; }
            }
            return s;
        }
        private static double Median(double[] a,int n)
        {
            Array.Sort(a,0,n);
            return n%2==1?a[n/2]:0.5*(a[n/2-1]+a[n/2]);
        }
        private static Observation Fit(Peak p,double radius,bool crowded,double[] r,double noise0,bool[] sat,int w,int h,double vfov,double[] ann,double[] weights)
        {
            double x=p.X,y=p.Y,flux=0,noise=0,offset=0;
            int npix=0,support=0; bool saturated=false;
            // Three recentering passes, plus final evaluation. Early convergence mirrors MATLAB.
            for(int it=0;it<=3;it++)
            {
                bool final=it==3;
                int n=0;
                for(int dy=-Margin;dy<=Margin;dy++) for(int dx=-Margin;dx<=Margin;dx++)
                {
                    int xx=p.X+dx,yy=p.Y+dy; double d2=(xx-x)*(xx-x)+(yy-y)*(yy-y);
                    if(d2>=36 && d2<=81)ann[n++]=r[yy*w+xx];
                }
                if(n==0)return null;
                offset=Median(ann,n);for(int k=0;k<n;k++)ann[k]=Math.Abs(ann[k]-offset);
                noise=Math.Max(noise0,Math.Max(0.75,1.4826*Median(ann,n)));
                flux=0;double sx=0,sy=0;npix=0;support=0;saturated=false;
                int j=0;
                for(int dy=-Margin;dy<=Margin;dy++)for(int dx=-Margin;dx<=Margin;dx++,j++)
                {
                    int xx=p.X+dx,yy=p.Y+dy;double d2=(xx-x)*(xx-x)+(yy-y)*(yy-y);
                    weights[j]=0; if(d2>radius*radius)continue;
                    npix++;int k=yy*w+xx;if(sat[k])saturated=true;
                    double sig=r[k]-offset;if(sig>1.5*noise)support++;
                    if(sig<=0.5*noise)continue;
                    weights[j]=sig;flux+=sig;sx+=xx*sig;sy+=yy*sig;
                }
                if(!(flux>0))return null;
                double xn=sx/flux,yn=sy/flux;
                if((xn-p.X)*(xn-p.X)+(yn-p.Y)*(yn-p.Y)>1.75*1.75)return null;
                double d=(xn-x)*(xn-x)+(yn-y)*(yn-y);x=xn;y=yn;
                if(!final && d<1e-6)it=2; // next pass is final
            }
            double snr=flux/(noise*Math.Sqrt(npix));
            if(support<3 || snr<6)return null;
            double cxx=0,cyy=0,cxy=0;int index=0;
            for(int dy=-Margin;dy<=Margin;dy++)for(int dx=-Margin;dx<=Margin;dx++,index++)
            {
                double xx=p.X+dx-x,yy=p.Y+dy-y,weight=weights[index];
                cxx+=weight*xx*xx;cyy+=weight*yy*yy;cxy+=weight*xx*yy;
            }
            cxx/=flux;cyy/=flux;cxy/=flux;
            double tr=cxx+cyy,delta=Math.Sqrt((cxx-cyy)*(cxx-cyy)+4*cxy*cxy);
            double major=2.354820045*Math.Sqrt(Math.Max(0,(tr+delta)/2)),minor=2.354820045*Math.Sqrt(Math.Max(0,(tr-delta)/2));
            double fwhm=Math.Sqrt(major*minor),ratio=major/Math.Max(minor,2.22e-16);
            if(fwhm<0.8 || major>7 || ratio>2.7)return null;
            return new Observation {Xpx=x+1,Ypx=y+1,FluxDN=flux,ContrastSNR=snr,Fwhm=fwhm,AxisRatio=ratio,Crowded=crowded,Saturated=saturated,Ray=AttitudeMath.PixelRay(x,y,w,h,vfov)};
        }
    }
}
