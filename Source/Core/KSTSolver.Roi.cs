using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace KerbalStarTracker.Core
{
    public sealed class PredictiveRoiSettings
    {
        public readonly int MinMatches;
        public readonly double MinConfirmedFraction, MaxWorkFraction, MaxRmsArcsec, MaxGeometryCondition;
        public PredictiveRoiSettings(int minMatches=30,double minConfirmedFraction=.6,
            double maxWorkFraction=.40,double maxRmsArcsec=10,double maxGeometryCondition=250)
        {
            if(minMatches<12||minMatches>80||!(minConfirmedFraction>=.25&&minConfirmedFraction<=1&&
                maxWorkFraction>=.05&&maxWorkFraction<=1&&maxRmsArcsec>0&&maxRmsArcsec<=28.8&&
                maxGeometryCondition>=1&&maxGeometryCondition<=1e5))
                throw new ArgumentException("Invalid predictive ROI settings");
            MinMatches=minMatches;MinConfirmedFraction=minConfirmedFraction;
            MaxWorkFraction=maxWorkFraction;MaxRmsArcsec=maxRmsArcsec;MaxGeometryCondition=maxGeometryCondition;
        }
    }
    public sealed class RoiAttempt
    {
        public string Status="NOT_ATTEMPTED";
        public RoiDetection Detection;
        public Solution Solution;
        public double DetectionSeconds,SolverSeconds,TotalSeconds;
        public int Usable;
        public bool Accepted {get{return Status=="ACCEPTED";}}
    }
    public sealed partial class KSTSolver
    {
        // This method deliberately NEVER invokes lost-in-space on cropped
        // observations. A rejected ROI requires a new full-frame detection.
        public RoiAttempt TryPredictiveRoi(byte[] rgb,TrackingPrior history,MekfTrackingPrior prior,
            double ut,int width,int height,double vfov,TrackingSettings tracking,MekfTrackingSettings assist,
            PredictiveRoiSettings cfg,CancellationToken ct)
        {
            var a=new RoiAttempt();var sw=Stopwatch.StartNew();
            try
            {
                ct.ThrowIfCancellationRequested();
                if(prior==null){a.Status="NO_MEKF_PRIOR";return a;}
                if(history==null){a.Status="NO_STAR_HISTORY";return a;}
                if(!(ut>history.LastUT&&ut-history.LastUT<=tracking.MaxAgeSeconds&&
                    Math.Abs(prior.UT-ut)<=1e-6&&ut>prior.LastOpticalUT&&
                    prior.Max3SigmaArcsec<=assist.MaxPrior3SigmaArcsec))
                {a.Status="STALE_OR_UNCERTAIN_PRIOR";return a;}
                if(!(width>0&&height>0&&vfov>0&&vfov<180))
                {a.Status="INVALID_CAMERA";return a;}
                double f=height/(2*Math.Tan(vfov*Math.PI/360));
                var gates=new List<PixelGate>();Q4 inv=prior.CameraToGalaxy.Inverse();
                for(int i=0;i<history.Count;i++)
                {
                    ct.ThrowIfCancellationRequested();
                    int row=history.Row(i);if(row<0||row>=cat.Count)continue;
                    PixelGate gate;
                    if(!prior.TryProject(inv.Rotate(cat.Vector(row)),f,width,height,assist.PixelSigma,assist.GateSigma,out gate))continue;
                    if(gate.Radius>assist.MaxWindowPx)continue; // don't truncate uncertainty
                    if(gate.U<.5||gate.U>width+.5||gate.V<.5||gate.V>height+.5)continue;
                    gates.Add(gate);if(gates.Count==80)break;
                }
                a.Detection=KSTCentroid.DetectRoi(rgb,width,height,vfov,gates,cfg.MinMatches,cfg.MaxWorkFraction,ct);
                a.DetectionSeconds=sw.Elapsed.TotalSeconds;
                if(a.Detection.Status!="DETECTED"){a.Status=a.Detection.Status;return a;}
                foreach(Observation o in a.Detection.Detection.Stars)if(o.Usable)a.Usable++;
                int needed=Math.Max(cfg.MinMatches,(int)Math.Ceiling(cfg.MinConfirmedFraction*a.Detection.Windows));
                if(a.Usable<needed){a.Status="TOO_FEW_USABLE";return a;}
                Solution s=TrackMekf(a.Detection.Detection.Stars,prior,ut,width,height,vfov,tracking,assist,ct);
                a.Solution=s;a.SolverSeconds=s.ElapsedSeconds;
                if(!s.Solved){a.Status="SOLVER_"+s.MekfStatus;return a;}
                if(s.Matched<needed||s.MekfConfirmed<needed){a.Status="TOO_FEW_CONFIRMED";return a;}
                if(!(s.RMSArcsec<=cfg.MaxRmsArcsec&&s.GeometryCondition<=cfg.MaxGeometryCondition))
                {a.Status="FIT_QUALITY";return a;}
                a.Status="ACCEPTED";return a;
            }
            finally{a.TotalSeconds=sw.Elapsed.TotalSeconds;}
        }
    }
}
