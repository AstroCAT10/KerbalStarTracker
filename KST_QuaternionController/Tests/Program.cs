using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Threading;
using KerbalStarTracker.Core;

internal static partial class Program
{
    private static readonly CancellationToken Token=CancellationToken.None;
    private static readonly CultureInfo IC=CultureInfo.InvariantCulture;
    private static void Require(bool condition,string text){if(!condition)throw new Exception(text);}
    private static string Num(double x){return x.ToString("R",IC);}
    private static Q4 AxisAngle(V3 a,double deg){a=a.Unit();double t=deg*Math.PI/360;return new Q4(Math.Cos(t),a.X*Math.Sin(t),a.Y*Math.Sin(t),a.Z*Math.Sin(t)).Unit();}
    private static int Main(string[] args)
    {
        CultureInfo.CurrentCulture=IC;
        try
        {
            TestMath();TestCentroid();TestRoiDetector();TestController();TestControlNavigation();TestTimestampedPrediction();TestTrackingFixture();
            if(args.Length==0) {Console.WriteLine("Core unit tests passed. Supply a catalog .bin for acquisition testing.");return 0;}
            KSTCatalog c=KSTCatalog.Load(args[0]);
            Console.WriteLine("Loaded {0} stars, {1} indexed pairs",c.Count,c.PairCount);
            TestNearest(c); 
            if(args.Length==1)return TestSynthetic(c)?0:2;
            if(args.Length==2 && args[1]=="--tracking"){TestTrackingSequence(c,false);return 0;}
            if(args.Length!=3)throw new ArgumentException("Usage: KST.CoreTests.exe INDEX.bin [--tracking | --png IMAGE.png | --rays MATLAB_stars.csv]");
            IList<Observation> obs;
            if(args[1]=="--png")
            {
                using(var bmp=new Bitmap(args[2]))
                {
                    byte[] rgb=new byte[3*bmp.Width*bmp.Height];
                    for(int y=0;y<bmp.Height;y++)for(int x=0;x<bmp.Width;x++)
                    {
                        Color col=bmp.GetPixel(x,y);int k=3*(y*bmp.Width+x);rgb[k]=col.R;rgb[k+1]=col.G;rgb[k+2]=col.B;
                    }
                    double hf=2*Math.Atan((double)bmp.Width/bmp.Height*Math.Tan(c.VerticalFov*Math.PI/360))*180/Math.PI;
                    Require(Math.Abs(hf-c.HorizontalFov)<1e-3,"PNG aspect disagrees with index");
                    var d=KSTCentroid.Detect(rgb,bmp.Width,bmp.Height,c.VerticalFov,Token);
                    Console.WriteLine("Detected {0} stars; {1} peaks; {2} separated",d.Stars.Count,d.RawPeaks,d.SeparatedPeaks);
                    obs=d.Stars;
                }
            }
            else if(args[1]=="--rays")obs=ReadMatlabRays(args[2]);
            else throw new ArgumentException("Use --png or --rays");
            Solution s=new KSTSolver(c).Solve(obs,Token);Print(s);
            string file=Path.ChangeExtension(args[2],".csharp_replay.csv");
            using(var wr=new StreamWriter(file))
            {
                wr.WriteLine("StarID,X_px,Y_px,Flux_DN,ContrastSNR,CameraX,CameraY,CameraZ,Usable,CatalogID,Residual_arcsec");
                var matches=new Dictionary<int,Match>();foreach(Match m in s.Matches)matches.Add(m.ObservationIndex,m);
                for(int i=0;i<obs.Count;i++){var o=obs[i];Match m;matches.TryGetValue(i,out m);wr.WriteLine(string.Join(",",new[]{(i+1).ToString(),Num(o.Xpx),Num(o.Ypx),Num(o.FluxDN),Num(o.ContrastSNR),Num(o.Ray.X),Num(o.Ray.Y),Num(o.Ray.Z),o.Usable?"1":"0",m==null?"":m.CatalogID.ToString(),m==null?"":Num(m.ErrorArcsec)}));}
            }
            Console.WriteLine("Replay observations/matches: "+file);
            return s.Solved?0:2;
        }
        catch(Exception ex){Console.Error.WriteLine(ex);return 1;}
    }
    private static void TestMath()
    {
        V3[] b={new V3(.04,.12,1).Unit(),new V3(-.14,.11,1).Unit(),new V3(.16,-.13,1).Unit(),new V3(-.15,-.14,1).Unit()};
        foreach(double deg in new[]{0d,13d,120d,179.999d,180d,250d})
        {
            Q4 truth=AxisAngle(new V3(1,2,-3),deg);var r=new V3[b.Length];for(int i=0;i<b.Length;i++)r[i]=truth.Rotate(b[i]);
            Q4 fit=AttitudeMath.Wahba(b,r);
            Q4 triad=(Q4.Basis(r[0],r[1])*Q4.Basis(b[0],b[1]).Inverse()).Unit();
            Require(Q4.DistanceDeg(fit,truth)*3600<0.001,"Wahba convention / convergence");
            Require(Q4.DistanceDeg(triad,truth)*3600<0.001,"TRIAD convention");
        }
        Require(AttitudeMath.PixelRay(511.5,511.5,1024,1024,20).Z==1,"Principal point");
        V3 top=AttitudeMath.PixelRay(600,400,1024,1024,20);Require(top.X>0 && top.Y>0 && top.Z>0,"Pixel axis convention");
        Console.WriteLine("PASS: Wahba, TRIAD, 180-degree branches, pixel axes");
    }
    private static void TestCentroid()
    {
        int w=96,h=96;double tx=47.37,ty=51.68;var rgb=new byte[w*h*3];
        for(int y=0;y<h;y++)for(int x=0;x<w;x++)
        {
            double xx=x+1,yy=y+1;
            byte z=(byte)Math.Round(12+.015*xx+.01*yy+100*Math.Exp(-((xx-tx)*(xx-tx)+(yy-ty)*(yy-ty))/(2*1.1*1.1)));
            int i=3*(y*w+x);rgb[i]=rgb[i+1]=rgb[i+2]=z;
        }
        Detection d=KSTCentroid.Detect(rgb,w,h,20,Token);Require(d.Stars.Count==1,"Expected one isolated star");
        Observation o=d.Stars[0];double err=Math.Sqrt(Math.Pow(o.Xpx-tx,2)+Math.Pow(o.Ypx-ty,2));
        Console.WriteLine("Synthetic centroid: ({0:F5}, {1:F5}), error {2:F5} px",o.Xpx,o.Ypx,err);
        Require(o.Usable && err<0.1,"Centroid quality");
        Array.Clear(rgb,0,rgb.Length);Require(KSTCentroid.Detect(rgb,w,h,20,Token).Stars.Count==0,"Dark frame must have no detections");
        Console.WriteLine("PASS: centroid and blank-frame rejection");
    }
    private static void TestNearest(KSTCatalog c)
    {
        var rng=new Random(52);
        for(int k=0;k<20;k++)
        {
            V3 p=(c.Vector(rng.Next(c.Count))+new V3(.0001,-.0002,.0003)).Unit();
            double val;int row=c.Nearest(p,.01,out val),expected=-1;double best=.0001;
            for(int i=0;i<c.Count;i++){double d=(p-c.Vector(i)).Norm2;if(d<best){best=d;expected=i;}}
            Require(row==expected && Math.Abs(val-best)<1e-14,"KD nearest disagrees with brute force");
        }
        Console.WriteLine("PASS: KD-tree nearest neighbor against brute force");
    }
    private static double Normal(Random rng){return Math.Sqrt(-2*Math.Log(1-rng.NextDouble()))*Math.Cos(2*Math.PI*rng.NextDouble());}
    private static bool TestSynthetic(KSTCatalog c)
    {
        // Draw test rays from bright seed membership (not the same as independent sky validation).
        var nav=new HashSet<int>();for(int k=0;k<c.PairCount;k++){nav.Add(c.PairA(k));nav.Add(c.PairB(k));}
        var rng=new Random(2026);int pass=0,tested=0;
        double tx=Math.Tan(c.HorizontalFov*Math.PI/360),ty=Math.Tan(c.VerticalFov*Math.PI/360);
        for(int trial=0;trial<12 && tested<5;trial++)
        {
            Q4 q=new Q4(Normal(rng),Normal(rng),Normal(rng),Normal(rng)).Unit();var inv=q.Inverse();
            var available=new List<V3>(); var other=new List<V3>();
            for(int i=0;i<c.Count;i++)
            {
                V3 p=inv.Rotate(c.Vector(i));
                if(p.Z>0 && Math.Abs(p.X)<p.Z*tx*.98 && Math.Abs(p.Y)<p.Z*ty*.98)
                {if(nav.Contains(i))available.Add(p);else other.Add(p);}
            }
            if(available.Count<15)continue;
            tested++;var obs=new List<Observation>();
            for(int j=0;j<70 && available.Count+other.Count>0;j++)
            {
                var pool=j<20 && available.Count>0?available:other.Count>0?other:available;
                int n=rng.Next(pool.Count);V3 p=pool[n];pool.RemoveAt(n);
                double sigma=7*Math.PI/(180*3600);
                p=(p+new V3(Normal(rng),Normal(rng),Normal(rng))*sigma).Unit();
                obs.Add(new Observation(p,80-j));
            }
            for(int j=0;j<10;j++)
            {
                var clutter=new Observation(new V3((rng.NextDouble()*2-1)*tx,(rng.NextDouble()*2-1)*ty,1).Unit(),rng.Next(1,81));
                obs.Add(clutter);
            }
            Solution s=new KSTSolver(c).Solve(obs,Token);Print(s);
            double err=s.Solved?Q4.DistanceDeg(s.CameraToGalaxy,q)*3600:double.NaN;
            Console.WriteLine("Synthetic truth error: {0:F3} arcsec",err);
            if(s.Solved && err<60)pass++;
        }
        Console.WriteLine("Synthetic acquisitions: {0}/{1}; target 5/5 with <60 arcsec error",pass,tested);
        return tested==5 && pass==tested;
    }
    private static IList<Observation> ReadMatlabRays(string file)
    {
        var obs=new List<Observation>();using(var r=new StreamReader(file))
        {
            string[] h=r.ReadLine().Split(','); var col=new Dictionary<string,int>();for(int i=0;i<h.Length;i++)col.Add(h[i].Trim('"','\uFEFF'),i);
            string line;while((line=r.ReadLine())!=null)
            {
                if(string.IsNullOrWhiteSpace(line))continue;
                string[] v=line.Split(',');
                Func<string,double> number=k=>double.Parse(v[col[k]],IC);
                Func<string,bool> flag=k=>v[col[k]].Trim().Equals("true",StringComparison.OrdinalIgnoreCase) || v[col[k]].Trim()=="1";
                var o=new Observation {Xpx=number("X_px"),Ypx=number("Y_px"),FluxDN=number("Flux_DN"),ContrastSNR=number("ContrastSNR"),
                    Ray=new V3(number("CameraX"),number("CameraY"),number("CameraZ")),Crowded=flag("Crowded"),Saturated=flag("Saturated")};
                if(col.ContainsKey("UsableForTracking")&&!flag("UsableForTracking"))o.Crowded=true;
                obs.Add(o);
            }
        }return obs;
    }
    private static void Print(Solution s)
    {
        Q4 q=s.CameraToGalaxy;
        Console.WriteLine("{0}: {1}/{2} matches, RMS {3:F3} arcsec, solver {4:F3} s",s.Status,s.Matched,s.Observed,s.RMSArcsec,s.ElapsedSeconds);
        Console.WriteLine("q [w x y z] = [{0:R}, {1:R}, {2:R}, {3:R}]",q.W,q.X,q.Y,q.Z);
        Console.WriteLine("Seeds {0}, skipped {1}, hypotheses {2}, refined {3}",s.SeedPairsAttempted,s.SkippedLargeBins,s.Hypotheses,s.Refined);
    }
}
