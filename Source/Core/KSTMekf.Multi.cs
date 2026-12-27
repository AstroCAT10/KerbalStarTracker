using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    public sealed partial class DelayedMekf
    {
        // Immutable accepted measurement/checkpoint in chronological order
        // (arrival order breaks exact timestamp ties). Bound memory separately
        // from gyro history. Keep the latest checkpoint even through a blackout.
        private sealed class OpticalEvent
        {
            public int Source;
            public double UT;
            public Q4 Measured;
            public double[,] R;
            public MekfState After;
        }
        private readonly List<OpticalEvent> opticalHistory=new List<OpticalEvent>();
        private readonly Dictionary<int,double> lastSourceUT=new Dictionary<int,double>();
        private const int MaxOpticalEvents=256;
        public int LastReplayCount {get;private set;}
        private void ClearOpticalHistory()
        {opticalHistory.Clear();lastSourceUT.Clear();LastReplayCount=0;}

        private void TrimOpticalHistory()
        {
            if(opticalHistory.Count==0||samples.Count==0)return;
            double start=samples[0].StartUT;
            int remove=0;
            // Keep at least the last checkpoint. If all measurements are
            // older than retained gyro history, the main anchor has already
            // been propagated through the removed samples by Push.
            while(remove<opticalHistory.Count-1&&opticalHistory[remove].After.UT<start)remove++;
            if(remove>0)opticalHistory.RemoveRange(0,remove);
            if(opticalHistory.Count==1&&opticalHistory[0].After.UT<start&&anchor!=null)
                opticalHistory[0].After=anchor.Clone();
        }

        // Separate source identities allow equal acquisition epochs, and an
        // older frame from one source may arrive AFTER a newer frame from
        // another. Source IDs are stable for one filter session, not star IDs.
        public string MeasureFromTracker(int source,Q4 measured,double ut,double[,] covariance,double maxReorderSeconds=3)
        {
            if(source==0){Status="BAD_OPTICAL_SOURCE";return Status;}
            return MeasureOptical(source,measured,ut,covariance,maxReorderSeconds);
        }

        private string MeasureOptical(int source,Q4 measured,double ut,double[,] covariance,double maxReorderSeconds)
        {
            LastReplayCount=0;LastNis=double.NaN;
            if(!NavMath.Finite(ut)||!NavMath.Finite(maxReorderSeconds)||
                maxReorderSeconds<0||maxReorderSeconds>cfg.HistorySeconds)
            {Status="BAD_OPTICAL_TIME";return Status;}
            double previous;
            if(lastSourceUT.TryGetValue(source,out previous)&&ut<=previous+Eps)
            {Status="DUPLICATE_OR_OLD";return Status;}
            if(samples.Count==0||ut>samples[samples.Count-1].EndUT)
            {Status="WAIT_GYRO";return Status;}
            double newest=samples[samples.Count-1].EndUT;
            if(ut<samples[0].StartUT){Status="OPTICAL_TOO_OLD";return Status;}
            bool fresh=anchor==null;
            bool late=!fresh&&ut<LastOpticalUT;
            if(late&&LastOpticalUT-ut>maxReorderSeconds+Eps)
            {Status="OPTICAL_REORDER_LIMIT";return Status;}
            // Validate input separately; malformed frames are not filter resets.
            try
            {
                measured=measured.Unit();
                if(covariance==null||covariance.GetLength(0)!=3||covariance.GetLength(1)!=3)
                    throw new ArgumentException("Bad optical covariance");
                for(int i=0;i<3;i++)for(int j=0;j<3;j++)
                    if(!NavMath.Finite(covariance[i,j])||
                        Math.Abs(covariance[i,j]-covariance[j,i])>1e-10*Math.Max(1e-24,Math.Abs(covariance[i,i])+Math.Abs(covariance[j,j])))
                        throw new ArgumentException("Bad optical covariance");
                M.InvSPD3(covariance);
            }
            catch(Exception){Status="BAD_OPTICAL_INPUT";return Status;}

            int at=opticalHistory.Count;
            while(at>0&&opticalHistory[at-1].UT>ut)at--;
            MekfState updated;
            if(fresh)updated=KSTMekf.Initialize(measured,ut,covariance,cfg.Gyro);
            else
            {
                // Normal and exact-tie updates start at current optical anchor.
                // Out-of-order correction starts at the latest earlier accepted
                // checkpoint. No future measurement is used in its own gate.
                if(at==opticalHistory.Count)updated=anchor.Clone();
                else
                {
                    if(at==0){Status="OPTICAL_BEFORE_CHECKPOINT";return Status;}
                    updated=opticalHistory[at-1].After.Clone();
                }
                if(ut<updated.UT){Status="OPTICAL_BEFORE_CHECKPOINT";return Status;}
                if(!Replay(updated,ut)){Status="OPTICAL_HISTORY_GAP";return Status;}
                double nis;bool accepted=KSTMekf.Correct(updated,measured,covariance,cfg.NisGate,out nis);LastNis=nis;
                if(!accepted){Status="OPTICAL_REJECTED_NIS";return Status;}
            }
            var item=new OpticalEvent{Source=source,UT=ut,Measured=measured,R=(double[,])covariance.Clone(),After=updated.Clone()};
            // Replay all already accepted later measurements, re-gating each.
            // Commit only on complete success. A late frame cannot erase an
            // accepted later observation or move the navigation state backwards.
            var revised=new List<MekfState>();
            for(int i=at;i<opticalHistory.Count;i++)
            {
                OpticalEvent next=opticalHistory[i];double laterNis;
                if(!Replay(updated,next.UT)||!KSTMekf.Correct(updated,next.Measured,next.R,cfg.NisGate,out laterNis))
                {Status="OPTICAL_REPLAY_CONFLICT";return Status;}
                revised.Add(updated.Clone());
            }
            var replayed=updated.Clone();
            if(!Replay(replayed,newest)){Status="OPTICAL_HISTORY_GAP";return Status;}
            if(!NavMath.Finite(replayed.Attitude3SigmaMaxArcsec()))
            {Status="OPTICAL_INVALID_COVARIANCE";return Status;}

            for(int i=0;i<revised.Count;i++)opticalHistory[at+i].After=revised[i];
            opticalHistory.Insert(at,item);
            LastReplayCount=revised.Count;
            if(opticalHistory.Count>MaxOpticalEvents)opticalHistory.RemoveRange(0,opticalHistory.Count-MaxOpticalEvents);
            anchor=updated;current=replayed;
            LastOpticalUT=fresh?ut:Math.Max(LastOpticalUT,ut);
            lastSourceUT[source]=ut;AcceptedOptical++;
            Status=fresh?"INITIALIZED":"OPTICAL_ACCEPTED";return Status;
        }
    }
}
