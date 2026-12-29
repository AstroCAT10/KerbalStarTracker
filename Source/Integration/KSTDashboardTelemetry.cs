using System;

namespace KerbalStarTracker
{
    internal struct KSTDashboardSample
    {
        public double UT,Error,SampleSigma,PredictedSigma,SigmaLimit,OpticalAge,RateX,RateY,RateZ,Pitch,Yaw,Roll,Delivered,Remaining,Cross,Throttle;
        public int Session,Epoch,Reset;
    }
    // Time-bounded rendering plus fixed storage. Samples are actual simulation
    // timestamps; no interpolated points through time warp or navigation resets.
    internal sealed class KSTDashboardHistory
    {
        private readonly KSTDashboardSample[] points=new KSTDashboardSample[601];
        private int start,count;
        public bool Recording;
        public int Count{get{return count;}}
        public KSTDashboardSample At(int i){return points[(start+i)%points.Length];}
        public void Clear(){start=count=0;}
        public void Add(KSTDashboardSample s)
        {
            if(!Recording||double.IsNaN(s.UT)||double.IsInfinity(s.UT))return;
            if(count>0)
            {
                var last=At(count-1);
                if(s.UT<last.UT||s.Session!=last.Session||s.Epoch!=last.Epoch||s.Reset!=last.Reset)Clear();
                else if(s.UT-last.UT<.199)return;
            }
            if(count==points.Length){start=(start+1)%points.Length;count--;}
            points[(start+count)%points.Length]=s;count++;
        }
    }
}
