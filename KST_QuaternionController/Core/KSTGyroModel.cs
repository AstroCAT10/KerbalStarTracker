using System;

namespace KerbalStarTracker.Core
{
    // All internal quantities are radians and simulation seconds.
    public static class NavMath
    {
        public const double RadPerDeg=Math.PI/180.0;
        public static bool Finite(double x){return !double.IsNaN(x)&&!double.IsInfinity(x);}
        public static bool Finite(V3 v){return Finite(v.X)&&Finite(v.Y)&&Finite(v.Z);}
        public static Q4 Exp(V3 rotation)
        {
            double a=Math.Sqrt(rotation.Norm2),s=a<1e-10?0.5-a*a/48:Math.Sin(a/2)/a;
            return new Q4(Math.Cos(a/2),rotation.X*s,rotation.Y*s,rotation.Z*s).Unit();
        }
        public static V3 Log(Q4 q)
        {
            q=q.Unit();double s=Math.Sqrt(q.X*q.X+q.Y*q.Y+q.Z*q.Z);
            double scale=s<1e-12?2:2*Math.Atan2(s,q.W)/s;
            return new V3(q.X*scale,q.Y*scale,q.Z*scale);
        }
        // q_start and q_end map sensor to the same inertial reference.
        // Equivalent constant-body rate over the interval, NOT an attitude output.
        public static V3 IntervalRate(Q4 start,Q4 end,double dt)
        {
            if(!(dt>0&&Finite(dt)))throw new ArgumentException("Invalid gyro interval");
            return Log(start.Unit().Inverse()*end.Unit())*(1/dt);
        }
    }
    public sealed class GyroSettings
    {
        public readonly double InitialBiasStd,ARW,BiasWalk,Range,LSB;
        // Units: deg/hour, deg/sqrt(hour), (deg/hour)/sqrt(hour), deg/s, deg/s.
        public GyroSettings(double initialBiasDegH=30,double arwDegSqrtH=.05,
            double biasWalkDegHPerSqrtH=10,double rangeDegS=250,double lsbDegS=.0001)
        {
            if(!(initialBiasDegH>=0&&arwDegSqrtH>=0&&biasWalkDegHPerSqrtH>=0&&rangeDegS>0&&lsbDegS>=0) ||
                !NavMath.Finite(initialBiasDegH+arwDegSqrtH+biasWalkDegHPerSqrtH+rangeDegS+lsbDegS))
                throw new ArgumentException("Invalid gyro model");
            InitialBiasStd=initialBiasDegH*NavMath.RadPerDeg/3600;
            ARW=arwDegSqrtH*NavMath.RadPerDeg/60;
            BiasWalk=biasWalkDegHPerSqrtH*NavMath.RadPerDeg/(3600*60);
            Range=rangeDegS*NavMath.RadPerDeg;LSB=lsbDegS*NavMath.RadPerDeg;
        }
    }
    public struct GyroSample
    {
        public readonly long Sequence;
        public readonly double StartUT,EndUT;
        public readonly V3 Rate;
        public readonly bool Saturated;
        public double Dt {get{return EndUT-StartUT;}}
        public GyroSample(long sequence,double start,double end,V3 rate,bool saturated)
        {Sequence=sequence;StartUT=start;EndUT=end;Rate=rate;Saturated=saturated;}
    }
    public sealed class GyroEmulator
    {
        private readonly Random rng;
        public readonly GyroSettings Settings;
        private V3 bias;
        public V3 DiagnosticBias {get{return bias;}} // private sensor logging only
        public GyroEmulator(GyroSettings settings,int seed)
        {Settings=settings;rng=new Random(seed);bias=Normal3()*settings.InitialBiasStd;}
        private double Normal()
        {return Math.Sqrt(-2*Math.Log(1-rng.NextDouble()))*Math.Cos(2*Math.PI*rng.NextDouble());}
        private V3 Normal3(){return new V3(Normal(),Normal(),Normal());}
        private double Channel(double x,ref bool saturated)
        {
            if(Math.Abs(x)>Settings.Range)saturated=true;
            if(Settings.LSB>0)x=Math.Round(x/Settings.LSB)*Settings.LSB;
            if(Math.Abs(x)>Settings.Range)saturated=true;
            return Math.Max(-Settings.Range,Math.Min(Settings.Range,x));
        }
        public GyroSample Measure(long sequence,double start,double end,V3 idealRate)
        {
            double dt=end-start;
            if(!(dt>0&&NavMath.Finite(dt)&&NavMath.Finite(idealRate)))throw new ArgumentException("Invalid ideal sample");
            V3 previous=bias;bias=bias+Normal3()*(Settings.BiasWalk*Math.Sqrt(dt));
            V3 avg=(previous+bias)*.5;
            V3 m=idealRate+avg+Normal3()*(Settings.ARW/Math.Sqrt(dt));
            bool sat=false;
            return new GyroSample(sequence,start,end,new V3(Channel(m.X,ref sat),Channel(m.Y,ref sat),Channel(m.Z,ref sat)),sat);
        }
    }
}
