using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace KerbalStarTracker.Core
{
    // Immutable snapshot passed to the optical worker. No Unity or truth state.
    public sealed class MekfTrackingPrior
    {
        public readonly Q4 CameraToGalaxy;
        public readonly double UT,LastOpticalUT,ExtrapolatedSeconds,Max3SigmaArcsec;
        private readonly double[,] covariance;
        private MekfTrackingPrior(Q4 q,double ut,double lastOptical,double extrap,double max3Sigma,double[,] p)
        {CameraToGalaxy=q;UT=ut;LastOpticalUT=lastOptical;ExtrapolatedSeconds=extrap;Max3SigmaArcsec=max3Sigma;covariance=p;}

        // q_galaxy<-camera = q_galaxy<-gyro * inverse(q_camera<-gyro).
        // Right-error covariance transforms from gyro coordinates to camera.
        public static MekfTrackingPrior FromGyroState(MekfState state,Q4 gyroToCamera,double lastOpticalUT,double extrapolatedSeconds)
        {
            if(state==null||!NavMath.Finite(state.UT)||!NavMath.Finite(lastOpticalUT)||state.UT<=lastOpticalUT||
                !(extrapolatedSeconds>=0&&NavMath.Finite(extrapolatedSeconds)))return null;
            double max3=state.Attitude3SigmaMaxArcsec();
            if(!NavMath.Finite(max3))return null;
            Q4 mount=gyroToCamera.Unit();
            var x=mount.Rotate(new V3(1,0,0));var y=mount.Rotate(new V3(0,1,0));var z=mount.Rotate(new V3(0,0,1));
            var r=new double[,]{{x.X,y.X,z.X},{x.Y,y.Y,z.Y},{x.Z,y.Z,z.Z}};
            var p=new double[3,3];var full=state.Covariance();
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)p[i,j]=full[i,j];
            return new MekfTrackingPrior((state.Q*mount.Inverse()).Unit(),state.UT,lastOpticalUT,
                extrapolatedSeconds,max3,M.Sym(M.Sandwich(r,p)));
        }
        public double[,] CameraCovariance(){return (double[,])covariance.Clone();}
        private double Bilinear(V3 a,V3 b)
        {
            double sum=0;
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)sum+=a[i]*covariance[i,j]*b[j];
            return sum;
        }
        // d b / d theta = [b]_x for right multiplicative camera attitude error.
        // MATLAB's one-based pixel centers; +camera Y points toward top of image.
        public bool TryProject(V3 b,double f,int width,int height,double pixelSigma,double gateSigma,out PixelGate gate)
        {
            gate=new PixelGate();
            if(!(b.Z>0&&f>0&&width>0&&height>0&&pixelSigma>0&&gateSigma>0))return false;
            double x=b.X/b.Z,y=b.Y/b.Z;
            var ju=new V3(f*x*y,-f*(1+x*x),f*y);
            var jv=new V3(-f*(1+y*y),f*x*y,f*x);
            double a=Bilinear(ju,ju)+pixelSigma*pixelSigma;
            double d=Bilinear(jv,jv)+pixelSigma*pixelSigma;
            double c=Bilinear(ju,jv);
            double det=a*d-c*c;
            if(!(a>0&&d>0&&det>0&&NavMath.Finite(det)))return false;
            double largest=.5*(a+d+Math.Sqrt((a-d)*(a-d)+4*c*c));
            double radius=gateSigma*Math.Sqrt(largest);
            double u=(width+1)*.5+f*x,v=(height+1)*.5-f*y;
            if(!NavMath.Finite(radius)||!NavMath.Finite(u)||!NavMath.Finite(v))return false;
            gate=new PixelGate{U=u,V=v,Cxx=a,Cxy=c,Cyy=d,Radius=radius};
            return true;
        }
    }

    public struct PixelGate
    {
        public double U,V,Cxx,Cxy,Cyy,Radius;
        public double Distance2(double u,double v)
        {
            double x=u-U,y=v-V,det=Cxx*Cyy-Cxy*Cxy;
            return (Cyy*x*x-2*Cxy*x*y+Cxx*y*y)/det;
        }
    }

    public sealed class MekfTrackingSettings
    {
        public readonly double MaxPrior3SigmaArcsec,GateSigma,PixelSigma,MaxWindowPx;
        public MekfTrackingSettings(double maxPrior3SigmaArcsec=300,double gateSigma=3.5,double pixelSigma=.8,double maxWindowPx=12)
        {
            if(!(maxPrior3SigmaArcsec>=1&&maxPrior3SigmaArcsec<=3600&&gateSigma>=2&&gateSigma<=6&&
                pixelSigma>=.05&&pixelSigma<=5&&maxWindowPx>=2&&maxWindowPx<=64))
                throw new ArgumentException("Invalid MEKF tracking settings");
            MaxPrior3SigmaArcsec=maxPrior3SigmaArcsec;GateSigma=gateSigma;PixelSigma=pixelSigma;MaxWindowPx=maxWindowPx;
        }
    }

    public sealed partial class KSTSolver
    {
        private sealed class MekfEdge
        {
            public Match Match;
            public double Score;
        }

        // Does not require inherited star IDs: all catalog rows in the bounded
        // cone around an observed ray are eligible, including previously unseen stars.
        public Solution TrackMekf(IList<Observation> input,MekfTrackingPrior prior,double ut,int width,int height,
            double vfov,TrackingSettings tracking,MekfTrackingSettings cfg,CancellationToken ct)
        {
            var result=new Solution{Mode="MEKF_TRACKING",TrackingStatus="MEKF_REJECTED",MekfStatus="NO_PRIOR"};
            var sw=Stopwatch.StartNew();
            try
            {
                ct.ThrowIfCancellationRequested();
                if(prior==null){result.Status="NO_MEKF_PRIOR";return result;}
                result.MekfPrior3SigmaArcsec=prior.Max3SigmaArcsec;
                result.MekfExtrapSeconds=prior.ExtrapolatedSeconds;
                result.MekfOpticalAgeSeconds=ut-prior.LastOpticalUT;
                if(!(NavMath.Finite(ut)&&Math.Abs(ut-prior.UT)<=1e-6&&ut>prior.LastOpticalUT))
                {result.Status=result.MekfStatus="BAD_PREDICTION_EPOCH";return result;}
                if(prior.Max3SigmaArcsec>cfg.MaxPrior3SigmaArcsec)
                {result.Status=result.MekfStatus="PRIOR_UNCERTAIN";return result;}
                if(!(width>0&&height>0&&vfov>0&&vfov<180))
                {result.Status=result.MekfStatus="INVALID_CAMERA";return result;}
                double f=height/(2*Math.Tan(vfov*Math.PI/360));
                var order=new List<int>();
                for(int i=0;i<input.Count;i++)
                {
                    Observation o=input[i];
                    if(o.Usable&&o.Ray.Z>0&&o.Ray.Norm2>0&&NavMath.Finite(o.Ray.Norm2)&&o.FluxDN>0&&NavMath.Finite(o.FluxDN))order.Add(i);
                }
                order.Sort((a,b)=>{int c=input[b].FluxDN.CompareTo(input[a].FluxDN);return c!=0?c:a.CompareTo(b);});
                if(order.Count>80)order.RemoveRange(80,order.Count-80);
                result.Observed=order.Count;
                if(order.Count<12){result.Status=result.MekfStatus="INSUFFICIENT_OBSERVATIONS";return result;}
                var rays=new V3[order.Count];
                var edges=new List<MekfEdge>();
                var rows=new List<int>(64);
                Q4 predicted=prior.CameraToGalaxy,inverse=predicted.Inverse();
                // The inverse pinhole map is Lipschitz <= 1/f rad/pixel.
                // Query the full permitted ellipse radius, then exact-test
                // the individual projected ellipses; no nearest-only shortcut.
                double coneChord=2*Math.Sin(Math.Min(Math.PI,cfg.MaxWindowPx/f)/2);
                for(int i=0;i<rays.Length;i++)
                {
                    ct.ThrowIfCancellationRequested();
                    V3 b=rays[i]=input[order[i]].Ray.Unit();
                    double u=(width+1)*.5+f*b.X/b.Z,v=(height+1)*.5-f*b.Y/b.Z;
                    if(u<.5||u>width+.5||v<.5||v>height+.5)continue;
                    if(!cat.Within(predicted.Rotate(b),coneChord,64,rows)){result.MekfRadiusOverflows++;continue;}
                    MekfEdge best=null,second=null;
                    foreach(int row in rows)
                    {
                        V3 r=inverse.Rotate(cat.Vector(row));PixelGate gate;
                        if(!prior.TryProject(r,f,width,height,cfg.PixelSigma,cfg.GateSigma,out gate))continue;
                        if(gate.Radius>cfg.MaxWindowPx)continue; // never shrink an overwide ellipse
                        result.MekfMaxGatePx=double.IsNaN(result.MekfMaxGatePx)?gate.Radius:Math.Max(result.MekfMaxGatePx,gate.Radius);
                        double score=gate.Distance2(u,v);
                        if(!(score>=0&&score<=cfg.GateSigma*cfg.GateSigma))continue;
                        var edge=new MekfEdge{Match=new Match{ObservationIndex=i,CatalogRow=row,CatalogID=cat.ID(row),
                            Chord2=(r-b).Norm2},Score=score};
                        if(best==null||score<best.Score){second=best;best=edge;}
                        else if(second==null||score<second.Score)second=edge;
                    }
                    if(best==null)continue;
                    // Conservative near-tie rejection instead of arbitrary IDs.
                    if(second!=null&&second.Score-best.Score<=1){result.MekfAmbiguousObservations++;continue;}
                    edges.Add(best);
                }
                edges.Sort((a,b)=>{int c=a.Score.CompareTo(b.Score);return c!=0?c:a.Match.ObservationIndex.CompareTo(b.Match.ObservationIndex);});
                var usedRows=new HashSet<int>();var tentative=new List<Match>();
                foreach(MekfEdge e in edges)if(usedRows.Add(e.Match.CatalogRow))tentative.Add(e.Match);
                result.MekfTentative=result.TentativeMatches=tentative.Count;
                if(tentative.Count<12){result.Status=result.MekfStatus="TOO_FEW_ELLIPSE_MATCHES";return result;}
                // Bounded correction (initial search only). The fit never adds a
                // quaternion prior or weights individual rays by the MEKF covariance.
                double correctionLimit=Math.Min(tracking.MaxCorrectionDegrees,
                    Math.Max(.02,cfg.GateSigma/3*prior.Max3SigmaArcsec/3600+
                    cfg.GateSigma*cfg.PixelSigma/f/NavMath.RadPerDeg));
                int need=Math.Max(8,(int)Math.Ceiling(.5*tentative.Count));
                var seeds=new List<TrackSeed>();V3[] ignored;
                ScoreMekfSeed(predicted,predicted,rays,tentative,need,correctionLimit,seeds,result);
                ScoreMekfSeed(Fit(rays,tentative,out ignored),predicted,rays,tentative,need,correctionLimit,seeds,result);
                int attempts=0,anchors=Math.Min(24,tentative.Count);
                for(int j=1;j<anchors&&attempts<64;j++)for(int i=0;i<j&&attempts<64;i++)
                {
                    ct.ThrowIfCancellationRequested();
                    Match a=tentative[i],b=tentative[j];
                    V3 u=rays[a.ObservationIndex],v=rays[b.ObservationIndex],r=cat.Vector(a.CatalogRow),s=cat.Vector(b.CatalogRow);
                    double angle=V3.AngleDeg(u,v);
                    if(angle<6||Math.Abs(angle-V3.AngleDeg(r,s))>.060)continue;
                    attempts++;
                    ScoreMekfSeed((Q4.Basis(r,s)*Q4.Basis(u,v).Inverse()).Unit(),predicted,rays,tentative,need,correctionLimit,seeds,result);
                }
                seeds.Sort((a,b)=>{int c=b.Hits.CompareTo(a.Hits);return c!=0?c:a.Cost.CompareTo(b.Cost);});
                var tested=new List<Q4>();var winners=new List<TrackWinner>();
                var identities=new Dictionary<int,int>();
                foreach(Match m in tentative)identities[m.ObservationIndex]=m.CatalogRow;
                foreach(TrackSeed seed in seeds)
                {
                    ct.ThrowIfCancellationRequested();
                    if(tested.Count>=6)break;
                    List<Match> support=PriorInliers(seed.Q,rays,tentative,SeedGate);
                    if(support.Count<need)continue;
                    Q4 q=Fit(rays,support,out ignored);
                    if(Q4.DistanceDeg(q,predicted)>correctionLimit)continue;
                    bool duplicate=false;foreach(Q4 old in tested)if(Q4.DistanceDeg(old,q)<.005){duplicate=true;break;}
                    if(duplicate)continue;tested.Add(q);
                    // Identical final full-catalog optical refinement and geometry
                    // validation to the original star tracker; no MEKF measurement.
                    Candidate fit=Refine(rays,q,ct);
                    if(fit==null||fit.Matches.Count<Math.Max(12,(int)Math.Ceiling(.35*rays.Length)))continue;
                    double correction=Q4.DistanceDeg(fit.Q,predicted);
                    if(correction>correctionLimit)continue;
                    int overlap=0;
                    foreach(Match m in fit.Matches){int row;if(identities.TryGetValue(m.ObservationIndex,out row)&&row==m.CatalogRow)overlap++;}
                    if(overlap<need)continue;
                    winners.Add(new TrackWinner{Fit=fit,PriorHits=overlap,Tentative=tentative.Count,Prediction="MEKF",Correction=correction});
                }
                if(winners.Count==0){result.Status=result.MekfStatus="OPTICAL_VERIFICATION_FAILED";return result;}
                winners.Sort((a,b)=>CompareFit(a.Fit,b.Fit));
                TrackWinner bestFit=winners[0];
                foreach(TrackWinner w in winners)
                    if(Q4.DistanceDeg(w.Fit.Q,bestFit.Fit.Q)>.02)
                        result.RunnerUpInliers=Math.Max(result.RunnerUpInliers,w.Fit.Matches.Count);
                if(result.RunnerUpInliers>=bestFit.Fit.Matches.Count-3)
                {result.Status=result.MekfStatus="AMBIGUOUS_FIT";return result;}
                result.Status="SOLVED";result.TrackingStatus=result.MekfStatus="ACCEPTED";result.Prediction="MEKF";
                result.MekfConfirmed=bestFit.PriorHits;result.PredictionCorrectionDeg=bestFit.Correction;
                result.CameraToGalaxy=bestFit.Fit.Q;result.Matched=bestFit.Fit.Matches.Count;
                result.RMSArcsec=bestFit.Fit.RMS;result.GeometryCondition=bestFit.Fit.Condition;
                result.Matches=bestFit.Fit.Matches.ToArray();
                foreach(Match m in result.Matches)m.ObservationIndex=order[m.ObservationIndex];
                return result;
            }
            finally{result.ElapsedSeconds=result.TrackingSeconds=result.MekfSeconds=sw.Elapsed.TotalSeconds;}
        }

        private void ScoreMekfSeed(Q4 q,Q4 predicted,V3[] rays,List<Match> tentative,int need,double limit,
            List<TrackSeed> seeds,Solution metrics)
        {
            metrics.TrackingHypotheses++;
            if(Q4.DistanceDeg(q,predicted)>limit)return;
            double gate=Chord(SeedGate);gate*=gate;int hits=0;double cost=0;
            foreach(Match m in tentative)
            {
                double d=(q.Rotate(rays[m.ObservationIndex])-cat.Vector(m.CatalogRow)).Norm2;
                if(d<=gate){hits++;cost+=d;}
            }
            if(hits>=need)seeds.Add(new TrackSeed{Q=q,Hits=hits,Cost=cost});
        }

        public Solution SolveAssisted(IList<Observation> input,TrackingPrior opticalPrior,MekfTrackingPrior mekfPrior,
            double ut,int width,int height,double vfov,TrackingSettings tracking,MekfTrackingSettings cfg,CancellationToken ct)
        {
            if(mekfPrior==null)return SolveAdaptive(input,opticalPrior,ut,tracking,ct);
            var sw=Stopwatch.StartNew();
            Solution first=TrackMekf(input,mekfPrior,ut,width,height,vfov,tracking,cfg,ct);
            if(first.Solved)return first;
            ct.ThrowIfCancellationRequested();
            Solution fallback=SolveAdaptive(input,opticalPrior,ut,tracking,ct);
            if(fallback.Mode=="ACQUISITION")fallback.Mode="REACQUISITION";
            fallback.MekfStatus=first.MekfStatus;
            fallback.MekfPrior3SigmaArcsec=first.MekfPrior3SigmaArcsec;
            fallback.MekfExtrapSeconds=first.MekfExtrapSeconds;
            fallback.MekfOpticalAgeSeconds=first.MekfOpticalAgeSeconds;
            fallback.MekfMaxGatePx=first.MekfMaxGatePx;
            fallback.MekfSeconds=first.MekfSeconds;
            fallback.MekfTentative=first.MekfTentative;
            fallback.MekfConfirmed=first.MekfConfirmed;
            fallback.MekfRadiusOverflows=first.MekfRadiusOverflows;
            fallback.MekfAmbiguousObservations=first.MekfAmbiguousObservations;
            fallback.ElapsedSeconds=sw.Elapsed.TotalSeconds;
            return fallback;
        }
    }
}
