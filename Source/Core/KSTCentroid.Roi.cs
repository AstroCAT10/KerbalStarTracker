using System;
using System.Collections.Generic;
using System.Threading;

namespace KerbalStarTracker.Core
{
    // One-based projected pixel ellipse; it supplies locations, never measurements.
    public sealed class RoiDetection
    {
        public readonly Detection Detection=new Detection();
        public int Windows,WorkPixels,SearchPixels;
        public string Status="NOT_ATTEMPTED";
    }

    public static partial class KSTCentroid
    {
        // Full-frame suppression uses 4 px and crowding uses 8 px. Give ROI
        // peaks an additional context halo so neighbors outside the search box
        // can veto a centroid. Long suppression chains beyond the halo may
        // still differ from the full detector; diagnostic replay measures this.
        private const int RoiContext=12;
        private const int RoiResidualPad=12; // MAD radius, also covers Fit and Gaussian
        private sealed class RoiWindow
        {
            public int X0,X1,Y0,Y1, SX0,SX1,SY0,SY1;
        }
        private sealed class RoiPatch
        {
            public int X,Y,W,H;
            public double[] Residual;
            public bool[] Saturated;
        }
        private sealed class RoiPeak
        {
            public Peak Global;
            public RoiPatch Patch;
            public double Noise;
            public bool Target;
        }
        private static bool InTarget(int x,int y,RoiWindow r)
        {return x>=r.X0&&x<=r.X1&&y>=r.Y0&&y<=r.Y1;}

        // Compute the SAME exact integer medians as the full detector but only
        // in local residual patches. Rank-compress once per image, then use a
        // sliding two-level histogram along a serpentine patch traversal.
        private sealed class RoiBackground
        {
            private readonly int w,h;
            private readonly int[] lum,ranks,values,hist,coarse;
            private readonly byte[] rgb;
            private const int Shift=6, Radius=10, Target=221;
            private int group,less;
            public RoiBackground(byte[] rgb,int w,int h,CancellationToken ct)
            {
                this.rgb=rgb;this.w=w;this.h=h;
                lum=new int[w*h];ranks=new int[lum.Length];int max=0;
                for(int i=0,k=0;i<lum.Length;i++,k+=3)
                {
                    if(i%w==0)ct.ThrowIfCancellationRequested();
                    int z=2126*rgb[k]+7152*rgb[k+1]+722*rgb[k+2];lum[i]=z;max=Math.Max(max,z);
                }
                var map=new int[max+1];foreach(int z in lum)map[z]=1;
                int n=0;foreach(int v in map)if(v!=0)n++;
                values=new int[n];int j=0;
                for(int i=0;i<map.Length;i++)if(map[i]!=0){values[j]=i;map[i]=j++;}
                for(int i=0;i<lum.Length;i++)ranks[i]=map[lum[i]];
                hist=new int[n];coarse=new int[(n+63)/64];
            }
            private int Index(int x,int y){return Reflect(y,h)*w+Reflect(x,w);}
            private void AddRank(int r,int delta)
            {
                int g=r>>Shift;
                hist[r]+=delta;coarse[g]+=delta;if(g<group)less+=delta;
            }
            private int MedianValue()
            {
                while(less>=Target){group--;less-=coarse[group];}
                while(less+coarse[group]<Target){less+=coarse[group];group++;}
                int r=group<<Shift,c=less;
                while(c+hist[r]<Target){c+=hist[r];r++;}
                return values[r];
            }
            public RoiPatch Compute(RoiWindow a,CancellationToken ct)
            {
                int x0=a.SX0-RoiResidualPad,y0=a.SY0-RoiResidualPad;
                int pw=a.SX1-a.SX0+1+2*RoiResidualPad,ph=a.SY1-a.SY0+1+2*RoiResidualPad;
                var p=new RoiPatch{X=x0,Y=y0,W=pw,H=ph,Residual=new double[pw*ph],Saturated=new bool[pw*ph]};
                Array.Clear(hist,0,hist.Length);Array.Clear(coarse,0,coarse.Length);group=less=0;
                // Precompute the reflected rank halo once. The inner sliding
                // loop then accesses contiguous local arrays, not global image coordinates.
                int rw=pw+2*Radius,rh=ph+2*Radius;var local=new int[rw*rh];
                for(int j=0;j<rh;j++)for(int i=0;i<rw;i++)
                    local[j*rw+i]=ranks[Index(x0-Radius+i,y0-Radius+j)];
                for(int dy=0;dy<=2*Radius;dy++)for(int dx=0;dx<=2*Radius;dx++)AddRank(local[dy*rw+dx],1);
                int x=x0;
                for(int j=0;j<ph;j++)
                {
                    ct.ThrowIfCancellationRequested();
                    int y=y0+j,dir=(j&1)==0?1:-1;
                    for(int i=0;i<pw;i++)
                    {
                        int src=Index(x,y),dst=j*pw+x-x0,k=3*src;
                        p.Residual[dst]=(lum[src]-MedianValue())/Scale;
                        p.Saturated[dst]=rgb[k]==255||rgb[k+1]==255||rgb[k+2]==255;
                        if(i==pw-1)break;
                        int lx=x-x0,remove=lx+(dir==1?0:2*Radius),add=lx+(dir==1?2*Radius+1:-1);
                        for(int dy=0;dy<=2*Radius;dy++)
                        {
                            int pos=(j+dy)*rw,r=local[pos+remove],z=local[pos+add];
                            if(r!=z){AddRank(r,-1);AddRank(z,1);}
                        }
                        x+=dir;
                    }
                    if(j+1<ph)for(int dx=0;dx<=2*Radius;dx++)
                    {
                        int col=x-x0+dx,r=local[j*rw+col],z=local[(j+2*Radius+1)*rw+col];
                        if(r!=z){AddRank(r,-1);AddRank(z,1);}
                    }
                }
                return p;
            }
        }
        private static double[] RoiSmooth(RoiPatch p,RoiWindow a)
        {
            // Identical separable 5x5 kernel and summation order. Only calculate
            // the search+context rectangle with a one-pixel peak-test border.
            int sw=a.SX1-a.SX0+3,sh=a.SY1-a.SY0+3;
            int x0=a.SX0-1-p.X,y0=a.SY0-1-p.Y;
            double[] g=new double[5];double sum=0;
            for(int i=-2;i<=2;i++){g[i+2]=Math.Exp(-i*i/(2*.65*.65));sum+=g[i+2];}
            for(int i=0;i<5;i++)g[i]/=sum;
            var tmp=new double[sw*(sh+4)];var smooth=new double[sw*sh];
            for(int y=-2;y<sh+2;y++)for(int x=0;x<sw;x++)
            {
                double v=0;for(int k=-2;k<=2;k++)v+=g[k+2]*p.Residual[(y0+y)*p.W+x0+x+k];
                tmp[(y+2)*sw+x]=v;
            }
            for(int y=0;y<sh;y++)for(int x=0;x<sw;x++)
            {
                double v=0;for(int k=-2;k<=2;k++)v+=g[k+2]*tmp[(y+2+k)*sw+x];
                smooth[y*sw+x]=v;
            }
            return smooth;
        }

        public static RoiDetection DetectRoi(byte[] rgb,int w,int h,double vfov,IList<PixelGate> gates,
            int minWindows,double maxWorkFraction,CancellationToken ct)
        {
            if(w<=2*Margin||h<=2*Margin||w>4096||h>4096||rgb==null||rgb.Length!=3*w*h||
                !(vfov>0&&vfov<180)||gates==null||minWindows<1||!(maxWorkFraction>0&&maxWorkFraction<=1))
                throw new ArgumentException("Invalid ROI detector input");
            var report=new RoiDetection();var windows=new List<RoiWindow>();
            foreach(PixelGate g in gates)
            {
                ct.ThrowIfCancellationRequested();
                if(!(NavMath.Finite(g.U)&&NavMath.Finite(g.V)&&g.Radius>0&&g.Radius<=64))continue;
                // Peak-to-centroid displacement can be up to 1.75 pixels.
                double radius=g.Radius+2,u=g.U-1,v=g.V-1;
                if(u+radius<Margin||u-radius>w-1-Margin||v+radius<Margin||v-radius>h-1-Margin)continue;
                var a=new RoiWindow{X0=Math.Max(Margin,(int)Math.Floor(u-radius)),X1=Math.Min(w-1-Margin,(int)Math.Ceiling(u+radius)),
                    Y0=Math.Max(Margin,(int)Math.Floor(v-radius)),Y1=Math.Min(h-1-Margin,(int)Math.Ceiling(v+radius))};
                if(a.X1<a.X0||a.Y1<a.Y0)continue;
                a.SX0=Math.Max(Margin,a.X0-RoiContext);a.SX1=Math.Min(w-1-Margin,a.X1+RoiContext);
                a.SY0=Math.Max(Margin,a.Y0-RoiContext);a.SY1=Math.Min(h-1-Margin,a.Y1+RoiContext);
                report.SearchPixels+=(a.X1-a.X0+1)*(a.Y1-a.Y0+1);
                report.WorkPixels+=(a.SX1-a.SX0+1+2*RoiResidualPad)*(a.SY1-a.SY0+1+2*RoiResidualPad);
                windows.Add(a);
            }
            report.Windows=windows.Count;
            if(windows.Count<minWindows){report.Status="TOO_FEW_WINDOWS";return report;}
            if(report.WorkPixels>maxWorkFraction*w*h){report.Status="WORK_BUDGET";return report;}

            var background=new RoiBackground(rgb,w,h,ct);
            var unique=new Dictionary<int,RoiPeak>();
            var scratch=new double[625];
            foreach(RoiWindow a in windows)
            {
                ct.ThrowIfCancellationRequested();
                RoiPatch p=background.Compute(a,ct);
                double[] smooth=RoiSmooth(p,a);int sw=a.SX1-a.SX0+3;
                for(int y=a.SY0;y<=a.SY1;y++)for(int x=a.SX0;x<=a.SX1;x++)
                {
                    int index=(y-a.SY0+1)*sw+x-a.SX0+1;
                    double v=smooth[index];if(v<5)continue;
                    bool peak=true;
                    for(int dy=-1;dy<=1&&peak;dy++)for(int dx=-1;dx<=1;dx++)
                    {
                        if(dx==0&&dy==0)continue;
                        double z=smooth[index+dy*sw+dx];
                        if(z>v||(z==v&&(dx<0||(dx==0&&dy<0)))){peak=false;break;}
                    }
                    if(!peak)continue;
                    int key=y*w+x;RoiPeak prior;
                    if(unique.TryGetValue(key,out prior)){prior.Target|=InTarget(x,y,a);continue;}
                    // The full detector takes median(abs(residual)) over a 25x25
                    // square. Only evaluate this at candidate local maxima.
                    int k=0,px=x-p.X,py=y-p.Y;
                    for(int dy=-12;dy<=12;dy++)for(int dx=-12;dx<=12;dx++)
                        scratch[k++]=Math.Abs(p.Residual[(py+dy)*p.W+px+dx]);
                    double noise=Math.Max(.75,1.4826*Median(scratch,k));
                    if(v<Math.Max(5,5*noise))continue;
                    unique.Add(key,new RoiPeak{Global=new Peak(x,y,v),Patch=p,Noise=noise,Target=InTarget(x,y,a)});
                }
            }
            var peaks=new List<RoiPeak>(unique.Values);report.Detection.RawPeaks=peaks.Count;
            peaks.Sort((a,b)=>{int c=b.Global.Value.CompareTo(a.Global.Value);if(c!=0)return c;c=a.Global.X.CompareTo(b.Global.X);return c!=0?c:a.Global.Y.CompareTo(b.Global.Y);});
            var selected=new List<RoiPeak>();
            foreach(RoiPeak a in peaks)
            {
                bool keep=true;
                foreach(RoiPeak b in selected)
                {int dx=a.Global.X-b.Global.X,dy=a.Global.Y-b.Global.Y;if(dx*dx+dy*dy<16){keep=false;break;}}
                if(keep)selected.Add(a);
            }
            report.Detection.SeparatedPeaks=selected.Count;
            var ann=new double[(2*Margin+1)*(2*Margin+1)];var weights=new double[ann.Length];
            foreach(RoiPeak a in selected)
            {
                ct.ThrowIfCancellationRequested();
                if(!a.Target)continue; // context peaks affect crowding but are not observations
                double near2=double.PositiveInfinity;
                foreach(RoiPeak b in selected)if(!ReferenceEquals(a,b))
                {int dx=a.Global.X-b.Global.X,dy=a.Global.Y-b.Global.Y;near2=Math.Min(near2,dx*dx+dy*dy);}
                double radius=Math.Min(4,Math.Max(2.5,.45*Math.Sqrt(near2)));
                RoiPatch p=a.Patch;
                Observation o=Fit(new Peak(a.Global.X-p.X,a.Global.Y-p.Y,a.Global.Value),radius,near2<64,
                    p.Residual,a.Noise,p.Saturated,p.W,p.H,vfov,ann,weights);
                if(o==null)continue;
                o.Xpx+=p.X;o.Ypx+=p.Y;
                o.Ray=AttitudeMath.PixelRay(o.Xpx-1,o.Ypx-1,w,h,vfov);
                report.Detection.Stars.Add(o);
            }
            report.Detection.Stars.Sort((a,b)=>b.FluxDN.CompareTo(a.FluxDN));
            report.Status="DETECTED";return report;
        }
    }
}
