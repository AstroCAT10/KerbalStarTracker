using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace KerbalStarTracker.Core
{
    public sealed class Match
    {
        public int ObservationIndex, CatalogRow, CatalogID;
        public double ErrorArcsec;
        internal double Chord2;
    }
    public sealed class Solution
    {
        public string Status="NOT_RUN";
        public bool Solved { get { return Status=="SOLVED"; } }
        // Valid only when Solved. Failed acquisition must never command actuators.
        public Q4 CameraToGalaxy=new Q4(double.NaN,double.NaN,double.NaN,double.NaN);
        public int Observed, Matched, SeedPairsAttempted, SkippedLargeBins, Hypotheses, Refined, RunnerUpInliers;
        public double RMSArcsec=double.NaN, GeometryCondition=double.NaN, ElapsedSeconds;
        // Additional diagnostics; the original lost-in-space algorithm is unchanged.
        public string Mode="ACQUISITION", TrackingStatus="NOT_ATTEMPTED", Prediction="NONE";
        public int PriorMatches, TentativeMatches, TrackingHypotheses;
        public double PriorAgeSeconds=double.NaN, PredictionRateDegPerSecond=double.NaN,
            PredictionCorrectionDeg=double.NaN, TrackingSeconds;
        public string MekfStatus="NOT_ATTEMPTED";
        public double MekfPrior3SigmaArcsec=double.NaN,MekfExtrapSeconds=double.NaN,
            MekfOpticalAgeSeconds=double.NaN,MekfMaxGatePx=double.NaN,MekfSeconds;
        public int MekfTentative,MekfConfirmed,MekfRadiusOverflows,MekfAmbiguousObservations;
        public Match[] Matches=new Match[0];
    }
    public sealed partial class KSTSolver
    {
        private readonly KSTCatalog cat;
        public KSTSolver(KSTCatalog catalog) {cat=catalog;}
        private class Seed { public int A,B;public double Angle; }
        private class Hyp { public Q4 Q;public int Hits;public double Cost; }
        private class Candidate { public Q4 Q;public List<Match> Matches;public double RMS,Condition; }
        private const double PairTolerance=0.020, SeedGate=0.060, FinalGate=0.015, Distinct=0.25;
        private static double Chord(double deg) {return 2*Math.Sin(deg*Math.PI/360);}
        private static double Error(double d2) {return 2*Math.Asin(Math.Min(1,Math.Sqrt(d2)/2))*180/Math.PI*3600;}
        private static bool Better(Candidate a,Candidate b) {return a.Matches.Count>b.Matches.Count || (a.Matches.Count==b.Matches.Count && a.RMS<b.RMS);}
        public Solution Solve(IList<Observation> input,CancellationToken ct)
        {
            var result=new Solution(); var sw=Stopwatch.StartNew();
            try
            {
                var order=new List<int>();
                for(int k=0;k<input.Count;k++)
                {
                    var o=input[k];double norm=o.Ray.Norm2;
                    if(o.Usable && o.Ray.Z>0 && norm>0 && !double.IsInfinity(norm) && o.FluxDN>0 && !double.IsInfinity(o.FluxDN)) order.Add(k);
                }
                order.Sort((a,b)=>{int c=input[b].FluxDN.CompareTo(input[a].FluxDN);return c!=0?c:a.CompareTo(b);});
                if(order.Count>80)order.RemoveRange(80,order.Count-80);
                var bvec=new V3[order.Count];for(int i=0;i<order.Count;i++)bvec[i]=input[order[i]].Ray.Unit();
                int n=bvec.Length;result.Observed=n;
                if(n<12){result.Status="INSUFFICIENT_OBSERVATIONS";return result;}
                var seeds=new List<Seed>();
                for(int a=0;a<Math.Min(n,20);a++)for(int b=a+1;b<Math.Min(n,20);b++)
                {
                    double angle=V3.AngleDeg(bvec[a],bvec[b]);
                    if(angle>=Math.Max(cat.MinPair+PairTolerance,6) && angle<=cat.MaxPair-PairTolerance)seeds.Add(new Seed {A=a,B=b,Angle=angle});
                }
                seeds.Sort((a,b)=>{int c=a.B.CompareTo(b.B);if(c!=0)return c;c=(a.A+a.B).CompareTo(b.A+b.B);return c!=0?c:b.Angle.CompareTo(a.Angle);});
                if(seeds.Count==0){result.Status="NO_WELL_SEPARATED_SEEDS";return result;}
                // Keep distinct clusters of qualified solutions. The search is
                // bounded; ambiguity rejection covers visited candidates, not all SO(3).
                var candidates=new List<Candidate>(); Candidate best=null;
                int strongAt=int.MaxValue;
                for(int p=0;p<Math.Min(45,seeds.Count);p++)
                {
                    ct.ThrowIfCancellationRequested();
                    if(strongAt!=int.MaxValue && p>strongAt+3)break;
                    Seed seed=seeds[p];
                    int lo=cat.LowerBound(seed.Angle-PairTolerance),hi=cat.UpperBound(seed.Angle+PairTolerance);
                    if(hi<=lo)continue;
                    if(hi-lo>12000){result.SkippedLargeBins++;continue;}
                    result.SeedPairsAttempted++;
                    Q4 invBasis=Q4.Basis(bvec[seed.A],bvec[seed.B]).Inverse();
                    var probes=new List<int>();
                    for(int i=0;i<n && probes.Count<6;i++)if(i!=seed.A && i!=seed.B)probes.Add(i);
                    var hyps=new List<Hyp>();
                    double chord=Chord(SeedGate);
                    for(int k=lo;k<hi;k++)
                    {
                        if((k&127)==0)ct.ThrowIfCancellationRequested();
                        int ia=cat.PairA(k),ib=cat.PairB(k);
                        for(int flip=0;flip<2;flip++)
                        {
                            Q4 q=(Q4.Basis(cat.Vector(ia),cat.Vector(ib))*invBasis).Unit();
                            result.Hypotheses++;int hits=0;double cost=0;
                            for(int j=0;j<probes.Count;j++)
                            {
                                double d2;int row=cat.Nearest(q.Rotate(bvec[probes[j]]),chord,out d2);
                                if(row>=0){hits++;cost+=d2;}
                                if(hits+probes.Count-j-1<3)break;
                            }
                            if(hits>=3)hyps.Add(new Hyp {Q=q,Hits=hits,Cost=cost});
                            int tmp=ia;ia=ib;ib=tmp;
                        }
                    }
                    hyps.Sort((a,b)=>{int c=b.Hits.CompareTo(a.Hits);return c!=0?c:a.Cost.CompareTo(b.Cost);});
                    for(int j=0;j<Math.Min(30,hyps.Count);j++)
                    {
                        ct.ThrowIfCancellationRequested();result.Refined++;
                        Candidate c=Refine(bvec,hyps[j].Q,ct);
                        if(c==null)continue;
                        int cluster=-1;for(int i=0;i<candidates.Count;i++)if(Q4.DistanceDeg(c.Q,candidates[i].Q)<=Distinct){cluster=i;break;}
                        if(cluster<0)candidates.Add(c);
                        else if(Better(c,candidates[cluster]))candidates[cluster]=c;
                        if(best==null || Better(c,best))best=c;
                    }
                    if(best!=null && strongAt==int.MaxValue && best.Matches.Count>=Math.Max(25,(int)Math.Ceiling(.55*n)))strongAt=p;
                }
                if(best==null){result.Status="NO_SOLUTION";return result;}
                foreach(Candidate c in candidates)
                    if(Q4.DistanceDeg(c.Q,best.Q)>Distinct)result.RunnerUpInliers=Math.Max(result.RunnerUpInliers,c.Matches.Count);
                if(result.RunnerUpInliers>=best.Matches.Count-3){result.Status="AMBIGUOUS";return result;}
                result.Status="SOLVED";result.CameraToGalaxy=best.Q;result.Matched=best.Matches.Count;result.RMSArcsec=best.RMS;result.GeometryCondition=best.Condition;
                result.Matches=best.Matches.ToArray();
                foreach(Match m in result.Matches)m.ObservationIndex=order[m.ObservationIndex];
                return result;
            }
            finally {result.ElapsedSeconds=sw.Elapsed.TotalSeconds;}
        }
        private List<Match> Associate(V3[] b,Q4 q,double gate)
        {
            var list=new List<Match>();double chord=Chord(gate);
            for(int i=0;i<b.Length;i++)
            {
                double d2;int row=cat.Nearest(q.Rotate(b[i]),chord,out d2);
                if(row>=0)list.Add(new Match {ObservationIndex=i,CatalogRow=row,CatalogID=cat.ID(row),Chord2=d2,ErrorArcsec=Error(d2)});
            }
            list.Sort((a,bm)=>{int c=a.Chord2.CompareTo(bm.Chord2);return c!=0?c:a.ObservationIndex.CompareTo(bm.ObservationIndex);});
            var used=new HashSet<int>(); var unique=new List<Match>();
            foreach(Match m in list)if(used.Add(m.CatalogRow))unique.Add(m);
            return unique;
        }
        private Q4 Fit(V3[] b,List<Match> list,out V3[] obs)
        {
            obs=new V3[list.Count];var refs=new V3[list.Count];
            for(int i=0;i<list.Count;i++){obs[i]=b[list[i].ObservationIndex];refs[i]=cat.Vector(list[i].CatalogRow);}
            return AttitudeMath.Wahba(obs,refs);
        }
        private Candidate Refine(V3[] b,Q4 q,CancellationToken ct)
        {
            V3[] obs;List<Match> m;
            foreach(double gate in new[]{SeedGate,0.030,FinalGate,FinalGate})
            {
                ct.ThrowIfCancellationRequested();m=Associate(b,q,gate);
                if(m.Count<3)return null;
                q=Fit(b,m,out obs);
            }
            int min=Math.Max(12,(int)Math.Ceiling(.25*b.Length));
            m=Associate(b,q,FinalGate);if(m.Count<min)return null;
            q=Fit(b,m,out obs);m=Associate(b,q,FinalGate);if(m.Count<min)return null;
            obs=new V3[m.Count];double sum=0;
            for(int i=0;i<m.Count;i++){obs[i]=b[m[i].ObservationIndex];sum+=m[i].ErrorArcsec*m[i].ErrorArcsec;}
            double rms=Math.Sqrt(sum/m.Count),ratio=AttitudeMath.GeometryRatio(obs);
            if(!(rms<=0.008*3600 && ratio>=1e-5))return null;
            return new Candidate {Q=q,Matches=m,RMS=rms,Condition=1/ratio};
        }
    }
}
