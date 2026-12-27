using System;
using System.Collections.Generic;
using System.Diagnostics;
using KerbalStarTracker.Core;

internal static partial class Program
{
    // Subpixel, nonuniform colored background, two overlapping gates, real
    // detector-edge reflection, clutter, saturation and a blank region.
    private static void TestRoiDetector()
    {
        const int w=256,h=256;const double fov=20;
        double[,] stars={{13.45,22.81,110},{67.37,81.68,140},{139.91,151.56,80},{235.7,236.15,90},
            {147.1,153.1,100},{203.61,47.14,300}};
        var rgb=new byte[w*h*3];
        for(int y=0;y<h;y++)for(int x=0;x<w;x++)
        {
            double b=12+.017*x+.027*y+2*Math.Sin(.09*x)*Math.Cos(.13*y);
            for(int j=0;j<stars.GetLength(0);j++)
            {double dx=x+1-stars[j,0],dy=y+1-stars[j,1];b+=stars[j,2]*Math.Exp(-(dx*dx+dy*dy)/(2*1.1*1.1));}
            int i=3*(y*w+x);
            rgb[i]=(byte)Math.Min(255,Math.Max(0,Math.Round(b+1)));
            rgb[i+1]=(byte)Math.Min(255,Math.Max(0,Math.Round(b)));
            rgb[i+2]=(byte)Math.Min(255,Math.Max(0,Math.Round(b-1)));
        }
        var gates=new List<PixelGate>();
        for(int j=0;j<stars.GetLength(0);j++)gates.Add(new PixelGate{U=stars[j,0]+1.1,V=stars[j,1]-.8,Radius=3.2});
        gates.Add(gates[1]);gates.Add(new PixelGate{U=99,V=199,Radius=3.2});
        Detection full=KSTCentroid.Detect(rgb,w,h,fov,Token);
        RoiDetection roi=KSTCentroid.DetectRoi(rgb,w,h,fov,gates,1,1,Token);
        Require(roi.Status=="DETECTED","ROI detector runs");
        Require(roi.Detection.Stars.Count==full.Stars.Count&&full.Stars.Count>=4,"No duplicate/missing fixture detections");
        foreach(Observation o in roi.Detection.Stars)
        {
            Observation match=null;double best=1;
            foreach(Observation p in full.Stars)
            {double d=Math.Pow(p.Xpx-o.Xpx,2)+Math.Pow(p.Ypx-o.Ypx,2);if(d<best){best=d;match=p;}}
            Require(match!=null&&best<1e-16,"Exact ROI/full centroid equivalence");
            Require(match.Usable==o.Usable&&match.Crowded==o.Crowded&&match.Saturated==o.Saturated,
                "ROI quality flags identical");
            Require((match.Ray-o.Ray).Norm2<1e-18,"Global pixel ray, not cropped ray");
        }
        Require(KSTCentroid.DetectRoi(rgb,w,h,fov,gates,10,1,Token).Status=="TOO_FEW_WINDOWS","Window count guard");
        Require(KSTCentroid.DetectRoi(rgb,w,h,fov,gates,1,.01,Token).Status=="WORK_BUDGET","Work guard");
        Array.Clear(rgb,0,rgb.Length);
        Require(KSTCentroid.DetectRoi(rgb,w,h,fov,gates,1,1,Token).Detection.Stars.Count==0,"Blank ROIs do not create stars");
        Console.WriteLine("PASS: ROI/full centroid equivalence, edge handling, overlapping gates, crowding, saturation, budget and blank field");
    }

    private static void TestRoiTracking(KSTCatalog cat)
    {
        const int w=1024,h=1024;const double fov=20;
        var solver=new KSTSolver(cat);var settings=new TrackingSettings();var assist=new MekfTrackingSettings();
        var config=new PredictiveRoiSettings();
        Q4 truth=AxisAngle(new V3(1,2,-.4),.4);
        double f=h/(2*Math.Tan(fov*Math.PI/360));
        var rgb=new byte[w*h*3];var lum=new double[w*h];
        for(int y=0;y<h;y++)for(int x=0;x<w;x++)lum[y*w+x]=10+3*Math.Sin(x*.013)+2*Math.Cos(y*.018);
        var positions=new List<Tuple<double,double>>();
        for(int row=0;row<120;row++)
        {
            V3 b=truth.Inverse().Rotate(cat.Vector(row));
            double u=(w+1)*.5+f*b.X/b.Z,v=(h+1)*.5-f*b.Y/b.Z;
            if(u<24||u>w-24||v<24||v>h-24)continue;
            bool isolated=true;
            foreach(var p in positions)if(Math.Pow(p.Item1-u,2)+Math.Pow(p.Item2-v,2)<20*20){isolated=false;break;}
            if(!isolated)continue;positions.Add(Tuple.Create(u,v));
            for(int y2=(int)v-6;y2<=(int)v+6;y2++)for(int x2=(int)u-6;x2<=(int)u+6;x2++)
                lum[y2*w+x2]+=110*Math.Exp(-(Math.Pow(x2+1-u,2)+Math.Pow(y2+1-v,2))/(2*1.1*1.1));
        }
        for(int i=0;i<lum.Length;i++)rgb[3*i]=rgb[3*i+1]=rgb[3*i+2]=(byte)Math.Min(255,Math.Max(0,Math.Round(lum[i])));
        var sw=Stopwatch.StartNew();Detection full=KSTCentroid.Detect(rgb,w,h,fov,Token);
        double fullTime=sw.Elapsed.TotalSeconds;
        var prior=FixturePrior((truth*AxisAngle(new V3(.4,1,.2),50.0/3600)).Unit(),2,30);
        Solution check=solver.TrackMekf(full.Stars,prior,2,w,h,fov,settings,assist,Token);
        Require(check.Solved&&check.Matched>=45,"Full fixture track");
        // Simulated accepted history, one interval earlier; no truth passed to detector.
        TrackingPrior history=TrackingPrior.Accept(check,1);
        RoiAttempt roi=solver.TryPredictiveRoi(rgb,history,prior,2,w,h,fov,settings,assist,config,Token);
        Require(roi.Accepted,"ROI tracking fixture: "+roi.Status);
        Require(Q4.DistanceDeg(roi.Solution.CameraToGalaxy,truth)*3600<10,"ROI optical attitude accuracy");
        Require(Q4.DistanceDeg(roi.Solution.CameraToGalaxy,prior.CameraToGalaxy)*3600>20,"ROI result cannot copy the prior");
        Require(Q4.DistanceDeg(roi.Solution.CameraToGalaxy,check.CameraToGalaxy)*3600<5,"ROI/full attitude agreement");
        RoiAttempt stale=solver.TryPredictiveRoi(rgb,history,prior,3,w,h,fov,settings,assist,config,Token);
        Require(!stale.Accepted,"Stale prior rejected");
        RoiAttempt wrong=solver.TryPredictiveRoi(rgb,history,FixturePrior(AxisAngle(new V3(0,1,0),90),2,30),2,w,h,fov,settings,assist,config,Token);
        Require(!wrong.Accepted,"Unrelated field rejected");
        Array.Clear(rgb,0,rgb.Length);
        RoiAttempt blank=solver.TryPredictiveRoi(rgb,history,prior,2,w,h,fov,settings,assist,config,Token);
        Require(!blank.Accepted,"Missing stars cannot be replaced by prediction");
        Console.WriteLine("PASS: ROI optical fit, stale/wrong prior and blank rejection; full {0:F4}s, ROI {1:F4}s ({2} IDs)",
            fullTime,roi.TotalSeconds,roi.Solution.Matched);
    }
}
