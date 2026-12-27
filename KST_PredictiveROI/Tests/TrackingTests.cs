using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using KerbalStarTracker.Core;

internal static partial class Program
{
    // Test fixture covers two disjoint sky fields. Both are indexed, so the
    // adaptive test can really reacquire a new field rather than mock success.
    private static void TestTrackingFixture()
    {
        string path=Path.Combine(Path.GetTempPath(),"KST_TRACK_TEST_"+Guid.NewGuid().ToString("N")+".bin");
        try
        {
            var r=new Random(173);var stars=new List<V3>();
            Q4 other=AxisAngle(new V3(0,1,0),90);
            for(int field=0;field<2;field++)
                for(int k=0;k<120;k++)
                {
                    var ray=new V3((r.NextDouble()-.5)*.32,(r.NextDouble()-.5)*.32,1).Unit();
                    stars.Add(field==0?ray:other.Rotate(ray));
                }
            var pairs=new List<Tuple<double,int,int>>();
            for(int i=0;i<stars.Count;i++)for(int j=i+1;j<stars.Count;j++)
            {
                double angle=V3.AngleDeg(stars[i],stars[j]);
                if(angle>=6 && angle<=28.5)pairs.Add(Tuple.Create(angle,i,j));
            }
            pairs.Sort((a,b)=>a.Item1.CompareTo(b.Item1));
            using(var writer=new BinaryWriter(File.Create(path)))
            {
                writer.Write(Encoding.ASCII.GetBytes("KSTIDX01"));writer.Write(stars.Count);writer.Write(pairs.Count);
                writer.Write(20.0);writer.Write(20.0);writer.Write(6.0);writer.Write(28.5);
                foreach(V3 star in stars){writer.Write(star.X);writer.Write(star.Y);writer.Write(star.Z);}
                for(int i=0;i<stars.Count;i++)writer.Write(i+1000);
                foreach(var pair in pairs)writer.Write(pair.Item1);
                foreach(var pair in pairs)writer.Write(pair.Item2);
                foreach(var pair in pairs)writer.Write(pair.Item3);
            }
            KSTCatalog fixture=KSTCatalog.Load(path);
            TestTrackingSequence(fixture,true);TestMekfTracking(fixture);TestRoiTracking(fixture);
        }
        finally{if(File.Exists(path))File.Delete(path);}
    }
    private static List<Observation> TrackingFrame(KSTCatalog catalog,Q4 q,Random rng)
    {
        double tx=Math.Tan(catalog.HorizontalFov*Math.PI/360),ty=Math.Tan(catalog.VerticalFov*Math.PI/360);
        var result=new List<Observation>();Q4 inv=q.Inverse();
        for(int i=0;i<catalog.Count && result.Count<70;i++)
        {
            V3 p=inv.Rotate(catalog.Vector(i));
            if(p.Z<=0 || Math.Abs(p.X)>p.Z*tx*.97 || Math.Abs(p.Y)>p.Z*ty*.97)continue;
            if(rng.NextDouble()<.06)continue; // intermittent observations
            double sig=5*Math.PI/(180*3600);
            p=(p+new V3(Normal(rng),Normal(rng),Normal(rng))*sig).Unit();
            result.Add(new Observation(p,100-result.Count));
        }
        Require(result.Count>=45,"Synthetic field has too few stars");
        for(int j=0;j<10;j++)
            result.Add(new Observation(new V3((2*rng.NextDouble()-1)*tx,(2*rng.NextDouble()-1)*ty,1).Unit(),5+rng.Next(1,95)));
        return result;
    }
    private static void TestTrackingSequence(KSTCatalog catalog,bool fixture)
    {
        var solver=new KSTSolver(catalog);var cfg=new TrackingSettings();var rng=new Random(881);
        Q4 start=new Q4(1,0,0,0);TrackingPrior prior=null;
        int tracks=0;
        for(int k=0;k<8;k++)
        {
            Q4 truth=(start*AxisAngle(new V3(1,.5,.3),.18*k)).Unit();
            Solution s=solver.SolveAdaptive(TrackingFrame(catalog,truth,rng),prior,k+50,cfg,Token);
            double error=s.Solved?Q4.DistanceDeg(s.CameraToGalaxy,truth)*3600:double.NaN;
            Console.WriteLine("Tracking sequence {0}: {1} {2}, {3} matches, error {4:F2} arcsec; solver {5:F4} s",k,s.Mode,s.TrackingStatus,s.Matched,error,s.ElapsedSeconds);
            Require(s.Solved && error<30,"Adaptive tracking accuracy");
            if(s.Mode=="TRACKING")tracks++;
            prior=TrackingPrior.Accept(s,k+50,prior);
        }
        Require(tracks>=6,"Expected at least six tracking-only frames of seven");
        // Rejected track must really fall back to acquisition on the current frame.
        Q4 jump=AxisAngle(new V3(0,1,0),90);
        var newFrame=TrackingFrame(catalog,jump,rng);
        Solution failedTrack=solver.Track(newFrame,prior,58,cfg,Token);
        Require(!failedTrack.Solved,"False tracking lock after a 90 degree field change");
        Solution recovered=solver.SolveAdaptive(newFrame,prior,58,cfg,Token);
        Require(recovered.Mode=="REACQUISITION" && recovered.Solved && Q4.DistanceDeg(recovered.CameraToGalaxy,jump)*3600<30,
            "Automatic reacquisition on an unrelated field");
        prior=TrackingPrior.Accept(recovered,58,prior);
        Solution stale=solver.Track(newFrame,prior,64,cfg,Token);
        Require(!stale.Solved && stale.TrackingStatus=="STALE_OR_NONMONOTONIC_PRIOR","Stale prior rejection");
        Solution duplicate=solver.Track(newFrame,prior,58,cfg,Token);
        Require(!duplicate.Solved,"Repeated timestamp rejection");
        Solution blank=solver.SolveAdaptive(new List<Observation>(),prior,59,cfg,Token);
        Require(!blank.Solved && TrackingPrior.Accept(blank,59,prior)==null,"Blank observation must clear history");
        Console.WriteLine("PASS: tracking, abrupt slew, reacquisition, stale/duplicate epoch and blank-field rejection ({0})",fixture?"fixture":"catalog");

        // Roll sequence: first step can use last attitude, remaining frames can
        // use the optical angular-rate estimate. Cross the q.w=0 sign boundary.
        var q0=AxisAngle(new V3(0,0,1),179);
        prior=null;tracks=0;
        for(int k=0;k<5;k++)
        {
            Q4 truth=(q0*AxisAngle(new V3(0,0,1),1.2*k)).Unit();
            Solution s=solver.SolveAdaptive(TrackingFrame(catalog,truth,rng),prior,100+k,cfg,Token);
            Require(s.Solved && Q4.DistanceDeg(s.CameraToGalaxy,truth)*3600<30,"Roll tracking / sign boundary");
            if(s.Mode=="TRACKING")tracks++;
            prior=TrackingPrior.Accept(s,100+k,prior);
        }
        Require(tracks>=3,"Expected >=3 roll tracking frames");
        Console.WriteLine("PASS: roll tracking across the 180-degree quaternion sign boundary");
    }
}
