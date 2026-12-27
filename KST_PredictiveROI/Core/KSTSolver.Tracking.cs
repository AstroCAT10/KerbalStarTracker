using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace KerbalStarTracker.Core
{
    // Immutable optical history. Only solutions accepted by the estimator are supplied.
    // Prior quaternions and rows must refer to the same camera/catalog/reference frame.
    public sealed class TrackingPrior
    {
        public readonly Q4 Last, Older;
        public readonly double LastUT, OlderUT;
        private readonly int[] rows;
        public int Count { get { return rows.Length; } }
        public int Row(int i) { return rows[i]; }
        public readonly bool HasOlder;
        private TrackingPrior(Q4 last,double ut,int[] rows,TrackingPrior earlier)
        {
            Last=last.Unit();LastUT=ut;this.rows=rows;
            HasOlder=earlier!=null && ut>earlier.LastUT;
            Older=HasOlder?earlier.Last:Last;
            OlderUT=HasOlder?earlier.LastUT:ut;
        }
        // Failed solutions clear the history, rather than silently reusing stale IDs.
        public static TrackingPrior Accept(Solution solution,double ut,TrackingPrior earlier=null)
        {
            if(solution==null || !solution.Solved || double.IsNaN(ut) || double.IsInfinity(ut))return null;
            var unique=new HashSet<int>();
            foreach(Match m in solution.Matches)if(m!=null && m.CatalogRow>=0)unique.Add(m.CatalogRow);
            if(unique.Count<12)return null;
            var rows=new int[unique.Count];unique.CopyTo(rows);Array.Sort(rows);
            return new TrackingPrior(solution.CameraToGalaxy,ut,rows,earlier);
        }
        // Constant-camera-frame angular velocity over two optical measurements.
        // No gyro or true attitude is used. Canonicalizing delta handles q vs -q.
        public bool TryPredict(double ut,double maxAge,out Q4 predicted,out double rateDegPerSecond)
        {
            predicted=Last;rateDegPerSecond=double.NaN;
            if(!HasOlder)return false;
            double dt=ut-LastUT,span=LastUT-OlderUT;
            if(!(dt>0 && dt<=maxAge && span>=0.001 && span<=maxAge && dt/span<=3.0))return false;
            Q4 delta=(Older.Inverse()*Last).Unit();
            double sin=Math.Sqrt(delta.X*delta.X+delta.Y*delta.Y+delta.Z*delta.Z);
            double half=Math.Atan2(sin,delta.W),step=half*dt/span;
            rateDegPerSecond=2*half*180/Math.PI/span;
            // Bound extrapolation: large slews and time gaps must reacquire.
            if(!(2*step*180/Math.PI<=30))return false;
            if(sin<1e-15)return true;
            double s=Math.Sin(step)/sin;
            predicted=(Last*new Q4(Math.Cos(step),delta.X*s,delta.Y*s,delta.Z*s)).Unit();
            return true;
        }
    }
    public sealed class TrackingSettings
    {
        public readonly double GateDegrees, MaxAgeSeconds, MaxCorrectionDegrees;
        public TrackingSettings(double gateDegrees=0.35,double maxAgeSeconds=5.0,double maxCorrectionDegrees=3.0)
        {
            if(!(gateDegrees>=0.05 && gateDegrees<=1.0 && maxAgeSeconds>=0.1 && maxAgeSeconds<=60 &&
                 maxCorrectionDegrees>=0.25 && maxCorrectionDegrees<=10))
                throw new ArgumentOutOfRangeException("Invalid tracking settings");
            GateDegrees=gateDegrees;MaxAgeSeconds=maxAgeSeconds;MaxCorrectionDegrees=maxCorrectionDegrees;
        }
    }
    public sealed partial class KSTSolver
    {
        private class TrackSeed
        {
            public Q4 Q;public int Hits;public double Cost;
        }
        private class TrackWinner
        {
            public Candidate Fit;public int PriorHits,Tentative;public string Prediction;public double Correction;
        }
        // Standalone tracking-only entry point: rejection returns no attitude.
        // The normal in-game caller uses SolveAdaptive instead.
        public Solution Track(IList<Observation> input,TrackingPrior prior,double ut,TrackingSettings settings,CancellationToken ct)
        {
            var result=new Solution {Mode="TRACKING", TrackingStatus="NO_PRIOR"};
            var timer=Stopwatch.StartNew();
            try
            {
                if(prior==null){result.Status="NO_PRIOR";return result;}
                double dt=ut-prior.LastUT;result.PriorAgeSeconds=dt;
                if(!(dt>0 && dt<=settings.MaxAgeSeconds))
                {result.Status=result.TrackingStatus="STALE_OR_NONMONOTONIC_PRIOR";return result;}
                var order=new List<int>();
                for(int k=0;k<input.Count;k++)
                {
                    var o=input[k];double norm=o.Ray.Norm2;
                    if(o.Usable && o.Ray.Z>0 && norm>0 && !double.IsInfinity(norm) && o.FluxDN>0 && !double.IsInfinity(o.FluxDN))order.Add(k);
                }
                order.Sort((a,b)=>{int c=input[b].FluxDN.CompareTo(input[a].FluxDN);return c!=0?c:a.CompareTo(b);});
                if(order.Count>80)order.RemoveRange(80,order.Count-80);
                result.Observed=order.Count;
                if(order.Count<12){result.Status=result.TrackingStatus="INSUFFICIENT_OBSERVATIONS";return result;}
                var rays=new V3[order.Count];for(int k=0;k<rays.Length;k++)rays[k]=input[order[k]].Ray.Unit();
                var priorRows=new HashSet<int>();
                for(int k=0;k<prior.Count;k++)
                {
                    int row=prior.Row(k);
                    if(row<0 || row>=cat.Count){result.Status=result.TrackingStatus="INVALID_PRIOR_ROWS";return result;}
                    priorRows.Add(row);
                }
                if(priorRows.Count<12){result.Status=result.TrackingStatus="INSUFFICIENT_PRIOR_IDS";return result;}

                var winners=new List<TrackWinner>();
                Q4 predicted;double rate;
                bool hasRate=prior.TryPredict(ut,settings.MaxAgeSeconds,out predicted,out rate);
                result.PredictionRateDegPerSecond=rate;
                if(hasRate)
                    TryPrediction(rays,priorRows,predicted,"CONSTANT_RATE",settings,winners,result,ct);
                // If an extrapolation failed (e.g. the slew stopped), try the last pose.
                // An alternate successful prediction is also checked for ambiguity.
                if(!hasRate || Q4.DistanceDeg(predicted,prior.Last)>0.001)
                    TryPrediction(rays,priorRows,prior.Last,"LAST_ATTITUDE",settings,winners,result,ct);
                if(winners.Count==0){result.Status=result.TrackingStatus="TRACK_REJECTED";return result;}
                winners.Sort((a,b)=>CompareFit(a.Fit,b.Fit));
                var best=winners[0];int runner=0;
                for(int i=1;i<winners.Count;i++)
                {
                    var w=winners[i];
                    if(Q4.DistanceDeg(w.Fit.Q,best.Fit.Q)>Distinct)
                        runner=Math.Max(runner,w.Fit.Matches.Count);
                }
                result.RunnerUpInliers=runner;
                if(runner>=best.Fit.Matches.Count-3)
                {result.Status=result.TrackingStatus="TRACK_AMBIGUOUS";return result;}
                result.Status="SOLVED";result.TrackingStatus="ACCEPTED";
                result.Prediction=best.Prediction;result.PredictionCorrectionDeg=best.Correction;
                result.PriorMatches=best.PriorHits;result.TentativeMatches=best.Tentative;
                result.CameraToGalaxy=best.Fit.Q;result.Matched=best.Fit.Matches.Count;
                result.RMSArcsec=best.Fit.RMS;result.GeometryCondition=best.Fit.Condition;
                result.Matches=best.Fit.Matches.ToArray();
                foreach(Match m in result.Matches)m.ObservationIndex=order[m.ObservationIndex];
                return result;
            }
            finally{result.ElapsedSeconds=result.TrackingSeconds=timer.Elapsed.TotalSeconds;}
        }
        private static int CompareFit(Candidate a,Candidate b)
        {
            int c=b.Matches.Count.CompareTo(a.Matches.Count);
            return c!=0?c:a.RMS.CompareTo(b.RMS);
        }
        // Normal estimator entry point. A rejected track reacquires from the SAME
        // observation array; the expensive centroid detector does not run again.
        public Solution SolveAdaptive(IList<Observation> input,TrackingPrior prior,double ut,TrackingSettings settings,CancellationToken ct)
        {
            if(prior==null)
            {
                Solution a=Solve(input,ct);a.TrackingStatus="NO_PRIOR";return a;
            }
            var sw=Stopwatch.StartNew();
            Solution t=Track(input,prior,ut,settings,ct);
            if(t.Solved)return t;
            ct.ThrowIfCancellationRequested();
            Solution s=Solve(input,ct);
            s.Mode="REACQUISITION";s.TrackingStatus=t.TrackingStatus;s.TrackingSeconds=t.TrackingSeconds;
            s.PriorAgeSeconds=t.PriorAgeSeconds;s.PredictionRateDegPerSecond=t.PredictionRateDegPerSecond;
            s.TentativeMatches=t.TentativeMatches;s.PriorMatches=t.PriorMatches;
            s.TrackingHypotheses=t.TrackingHypotheses;s.ElapsedSeconds=sw.Elapsed.TotalSeconds;
            return s;
        }
        private void TryPrediction(V3[] b,HashSet<int> priorRows,Q4 predicted,string source,TrackingSettings cfg,
            List<TrackWinner> winners,Solution metrics,CancellationToken ct)
        {
            ct.ThrowIfCancellationRequested();
            var edges=new List<Match>();Q4 inverse=predicted.Inverse();
            double gate=Chord(cfg.GateDegrees);gate*=gate;
            // Compare measured camera rays to previously identified catalog stars
            // projected into the predicted camera axes. This is an angular gate,
            // equivalent to a local image-position gate but valid across the FOV.
            foreach(int row in priorRows)
            {
                V3 r=inverse.Rotate(cat.Vector(row));if(r.Z<=0)continue;
                for(int i=0;i<b.Length;i++)
                {
                    double dist=(r-b[i]).Norm2;
                    if(dist<=gate)edges.Add(new Match {ObservationIndex=i,CatalogRow=row,CatalogID=cat.ID(row),Chord2=dist});
                }
            }
            edges.Sort((a,c)=>{int k=a.Chord2.CompareTo(c.Chord2);if(k!=0)return k;k=a.ObservationIndex.CompareTo(c.ObservationIndex);return k!=0?k:a.CatalogRow.CompareTo(c.CatalogRow);});
            var usedRows=new HashSet<int>();var usedObs=new HashSet<int>();var tentative=new List<Match>();
            foreach(Match m in edges)
            {
                if(usedRows.Contains(m.CatalogRow)||usedObs.Contains(m.ObservationIndex))continue;
                usedRows.Add(m.CatalogRow);usedObs.Add(m.ObservationIndex);tentative.Add(m);
            }
            metrics.TentativeMatches=Math.Max(metrics.TentativeMatches,tentative.Count);
            if(tentative.Count<8)return;
            int need=Math.Max(8,(int)Math.Ceiling(0.35*tentative.Count));
            var seeds=new List<TrackSeed>();
            V3[] ignored;
            ScoreSeed(predicted,predicted,b,tentative,need,cfg,seeds,metrics);
            // Fast direct fit, then bounded two-vector hypotheses protect against
            // incorrect nearest associations under modest pointing error or clutter.
            ScoreSeed(Fit(b,tentative,out ignored),predicted,b,tentative,need,cfg,seeds,metrics);
            int attempts=0,anchors=Math.Min(24,tentative.Count);
            for(int j=1;j<anchors && attempts<64;j++)
            {
                for(int i=0;i<j && attempts<64;i++)
                {
                    ct.ThrowIfCancellationRequested();
                    Match a=tentative[i],c=tentative[j];V3 u=b[a.ObservationIndex],v=b[c.ObservationIndex];
                    V3 r=cat.Vector(a.CatalogRow),s=cat.Vector(c.CatalogRow);
                    double angle=V3.AngleDeg(u,v);
                    if(angle<6 || Math.Abs(angle-V3.AngleDeg(r,s))>0.060)continue;
                    attempts++;
                    Q4 q=(Q4.Basis(r,s)*Q4.Basis(u,v).Inverse()).Unit();
                    ScoreSeed(q,predicted,b,tentative,need,cfg,seeds,metrics);
                }
            }
            seeds.Sort((a,c)=>{int k=c.Hits.CompareTo(a.Hits);return k!=0?k:a.Cost.CompareTo(c.Cost);});
            var refinedSeeds=new List<Q4>();
            foreach(TrackSeed candidate in seeds)
            {
                ct.ThrowIfCancellationRequested();
                if(refinedSeeds.Count>=6)break;
                // Refit using only mutually unique prior matches consistent with
                // this hypothesis before looking into the dense full catalog.
                List<Match> support=PriorInliers(candidate.Q,b,tentative,SeedGate);
                if(support.Count<need)continue;
                Q4 q=Fit(b,support,out ignored);
                if(Q4.DistanceDeg(q,predicted)>cfg.MaxCorrectionDegrees)continue;
                bool duplicate=false;
                foreach(Q4 tested in refinedSeeds)if(Q4.DistanceDeg(tested,q)<0.005){duplicate=true;break;}
                if(duplicate)continue;
                refinedSeeds.Add(q);
                // Reuse the EXACT lost-in-space full-catalog refit and final gates.
                Candidate fit=Refine(b,q,ct);
                if(fit==null || fit.Matches.Count<Math.Max(12,(int)Math.Ceiling(.35*b.Length)))continue;
                double correction=Q4.DistanceDeg(fit.Q,predicted);
                if(correction>cfg.MaxCorrectionDegrees)continue;
                int overlap=0;foreach(Match m in fit.Matches)if(priorRows.Contains(m.CatalogRow))overlap++;
                // Confirm inherited identities also survive the tight final gate.
                if(overlap<need)continue;
                winners.Add(new TrackWinner {Fit=fit,PriorHits=overlap,Tentative=tentative.Count,Prediction=source,Correction=correction});
            }
        }
        private List<Match> PriorInliers(Q4 q,V3[] b,List<Match> tentative,double gateDeg)
        {
            double limit=Chord(gateDeg);limit*=limit;var list=new List<Match>();
            foreach(Match m in tentative)
                if((q.Rotate(b[m.ObservationIndex])-cat.Vector(m.CatalogRow)).Norm2<=limit)list.Add(m);
            return list;
        }
        private void ScoreSeed(Q4 q,Q4 predicted,V3[] b,List<Match> tentative,int need,TrackingSettings cfg,List<TrackSeed> seeds,Solution metrics)
        {
            metrics.TrackingHypotheses++;
            if(Q4.DistanceDeg(q,predicted)>cfg.MaxCorrectionDegrees)return;
            double gate=Chord(SeedGate);gate*=gate;int hits=0;double cost=0;
            foreach(Match m in tentative)
            {
                double d=(q.Rotate(b[m.ObservationIndex])-cat.Vector(m.CatalogRow)).Norm2;
                if(d<=gate){hits++;cost+=d;}
            }
            if(hits>=need)seeds.Add(new TrackSeed {Q=q,Hits=hits,Cost=cost});
        }
    }
}
