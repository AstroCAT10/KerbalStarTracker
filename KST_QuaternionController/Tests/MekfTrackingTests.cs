using System;
using System.Collections.Generic;
using KerbalStarTracker.Core;

internal static partial class Program
{
    private static void TestTimestampedPrediction()
    {
        var g=new GyroSettings(0,0,0,250,0);
        var filter=new DelayedMekf(new MekfSettings(g,20,.25,30,16.27)); // control limit is deliberately strict
        Q4 id=new Q4(1,0,0,0);V3 omega=new V3(.03,.2,1.2);
        var r=KSTMekf.OpticalCovariance(id,1,3);
        filter.Push(new GyroSample(1,0,.02,omega,false));
        Require(filter.Measure(NavMath.Exp(omega*.02),.02,r)=="INITIALIZED","Prediction initialization");
        for(int i=1;i<50;i++)filter.Push(new GyroSample(i+1,i*.02,(i+1)*.02,omega,false));
        MekfState saved=filter.Current,predicted;double extrap;
        Require(filter.TryPredictAt(.51,.05,10*NavMath.RadPerDeg,out predicted,out extrap)&&extrap==0,
            "Causal prediction inside a previous gyro sample");
        Require(Q4.DistanceDeg(predicted.Q,NavMath.Exp(omega*.51))*3600<.001,"Historical epoch prediction");
        Require(filter.TryPredictAt(1.01,.05,10*NavMath.RadPerDeg,out predicted,out extrap)&&Math.Abs(extrap-.01)<1e-9,
            "Bounded rate hold to acquisition time");
        Require(Q4.DistanceDeg(predicted.Q,NavMath.Exp(omega*1.01))*3600<.001,"Held-rate attitude prediction");
        Require(predicted.Attitude3SigmaMaxArcsec()>saved.Attitude3SigmaMaxArcsec(),"Rate hold uncertainty inflation");
        Require(filter.Current.UT==saved.UT&&Q4.DistanceDeg(filter.Current.Q,saved.Q)<1e-12,"Prediction must not mutate filter");
        Require(!filter.TryPredictAt(1.06,.05,0,out predicted,out extrap),"Excessive extrapolation rejected");
        Require(filter.Measure(NavMath.Exp(omega*.8),.8,r)=="OPTICAL_ACCEPTED","Delayed correction");
        Require(!filter.TryPredictAt(.79,.05,0,out predicted,out extrap),"Do not use future optical correction");
        Require(!filter.TryPredictAt(.8,.05,0,out predicted,out extrap),"Do not reuse same optical image");
        Require(filter.TryPredictAt(.95,.05,0,out predicted,out extrap),"Replay after latest accepted optical correction");
        Require(Q4.DistanceDeg(predicted.Q,NavMath.Exp(omega*.95))*3600<.001,"Post-correction causal estimate");

        Q4 mount=AxisAngle(new V3(0,0,1),90);
        double a=Math.Pow(NavMath.RadPerDeg/3600,2);
        var covariance=new double[,]{{a,.2*a,0},{.2*a,4*a,0},{0,0,9*a}};
        MekfState x=KSTMekf.Initialize(mount,2,covariance,g);
        MekfTrackingPrior p=MekfTrackingPrior.FromGyroState(x,mount,1,0);
        Require(p!=null&&Q4.DistanceDeg(p.CameraToGalaxy,id)<1e-10,"Gyro-to-camera mounting convention");
        double[,] pc=p.CameraCovariance();
        Require(Math.Abs(pc[0,0]/a-4)<1e-9&&Math.Abs(pc[1,1]/a-1)<1e-9&&Math.Abs(pc[0,1]/a+.2)<1e-9,
            "Mounting transforms full right-error covariance");
        PixelGate gate;
        double f=512/Math.Tan(10*NavMath.RadPerDeg);
        Require(p.TryProject(new V3(0,0,1),f,1024,1024,.8,3.5,out gate),"Projection");
        Require(Math.Abs(gate.U-512.5)<1e-10&&Math.Abs(gate.V-512.5)<1e-10,
            "One-based pixel coordinates");
        Require(Math.Abs(gate.Cxx-(.64+f*f*a))<1e-9&&Math.Abs(gate.Cyy-(.64+4*f*f*a))<1e-9,
            "Pinhole Jacobian covariance");
        Require(gate.Distance2(gate.U,gate.V)==0,"Mahalanobis center");
        Console.WriteLine("PASS: acquisition-time replay, bounded extrapolation, immutable filter, mounting and projection");
    }

    private static MekfTrackingPrior FixturePrior(Q4 camera,double ut,double sigmaArcsec)
    {
        Q4 id=new Q4(1,0,0,0);
        var g=new GyroSettings();
        var x=KSTMekf.Initialize(camera,ut,KSTMekf.OpticalCovariance(id,sigmaArcsec,sigmaArcsec),g);
        return MekfTrackingPrior.FromGyroState(x,id,ut-1,0);
    }

    private static void TestMekfTracking(KSTCatalog catalog)
    {
        var solver=new KSTSolver(catalog);var cfg=new TrackingSettings();var assist=new MekfTrackingSettings();
        var rng=new Random(877);
        Q4 start=new Q4(1,0,0,0),jump=AxisAngle(new V3(0,1,0),90);
        Solution acquired=solver.Solve(TrackingFrame(catalog,start,rng),Token);
        Require(acquired.Solved,"Fixture optical acquisition");
        TrackingPrior oldHistory=TrackingPrior.Accept(acquired,1);
        var observations=TrackingFrame(catalog,jump,rng);
        Q4 noisyPrior=(jump*AxisAngle(new V3(1,.4,.3),50.0/3600)).Unit();
        var prior=FixturePrior(noisyPrior,2,30);
        // New field without overlap with previous optical IDs. Good MEKF prior
        // must solve without requiring old IDs or copying the biased prior.
        Solution s=solver.SolveAssisted(observations,oldHistory,prior,2,1024,1024,20,cfg,assist,Token);
        Require(s.Mode=="MEKF_TRACKING"&&s.Solved&&s.MekfConfirmed>=12,"Assisted match in completely new field");
        Require(Q4.DistanceDeg(s.CameraToGalaxy,jump)*3600<30,"Optical-only final fit accuracy");
        Require(Q4.DistanceDeg(s.CameraToGalaxy,noisyPrior)*3600>10,"Do not publish the prior");
        foreach(Match m in s.Matches)Require(m.CatalogRow>=120,"All fitted IDs come from new fixture field");
        // Compare every bounded KD result with brute force.
        var rows=new List<int>();V3 p=catalog.Vector(120);
        Require(catalog.Within(p,.01,1000,rows),"Complete KD radius query");
        var actual=new HashSet<int>(rows);
        for(int i=0;i<catalog.Count;i++)Require(actual.Contains(i)==((p-catalog.Vector(i)).Norm2<=.0001),"Radius query completeness");
        Require(!catalog.Within(p,2,1,rows),"KD overflow is reported");
        Solution uncertain=solver.TrackMekf(observations,FixturePrior(jump,2,120),2,1024,1024,20,cfg,assist,Token);
        Require(!uncertain.Solved&&uncertain.MekfStatus=="PRIOR_UNCERTAIN","High uncertainty rejects association");
        Solution stale=solver.TrackMekf(observations,prior,3,1024,1024,20,cfg,assist,Token);
        Require(!stale.Solved&&stale.MekfStatus=="BAD_PREDICTION_EPOCH","Stamp mismatch rejected");
        Solution fallback=solver.SolveAssisted(observations,oldHistory,FixturePrior(start,2,10),
            2,1024,1024,20,cfg,assist,Token);
        Require(fallback.Mode=="REACQUISITION"&&fallback.Solved&&fallback.MekfStatus!="ACCEPTED"&&
            Q4.DistanceDeg(fallback.CameraToGalaxy,jump)*3600<30,"Bad MEKF prediction falls back to optical acquisition");
        Solution empty=solver.SolveAssisted(new List<Observation>(),null,prior,2,1024,1024,20,cfg,assist,Token);
        Require(!empty.Solved,"Prediction is not a substitute for optical observations");
        Console.WriteLine("PASS: unknown/new IDs, optical-only fit, radius completeness, oversized/stale prior rejection and fallback");
    }
}
