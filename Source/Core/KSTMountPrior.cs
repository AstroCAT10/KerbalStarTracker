using System;

namespace KerbalStarTracker.Core
{
    // An independent, one-time preflight metrology result. Right tangent in
    // gyro coordinates; internal angular units are rad, covariance rad^2.
    public sealed class MountPrior
    {
        public readonly Q4 Mount;
        public readonly double SigmaArcsec;
        public readonly string Id;
        public double SigmaRad { get { return SigmaArcsec * NavMath.RadPerDeg / 3600; } }
        public MountPrior(Q4 mount,double sigmaArcsec,string id)
        {
            if(!NavMath.Finite(sigmaArcsec)||sigmaArcsec<=0||sigmaArcsec>3600)
                throw new ArgumentException("Invalid independent mounting sigma");
            Mount=mount.Unit();SigmaArcsec=sigmaArcsec;Id=id??"";
        }
        public V3 Residual(Q4 candidate){return NavMath.Log(Mount.Inverse()*candidate);}
        private static double Gaussian(Random rng)
        {return Math.Sqrt(-2*Math.Log(1-rng.NextDouble()))*Math.Cos(2*Math.PI*rng.NextDouble());}
        public static MountPrior Simulate(Q4 nominal,double sigmaArcsec,Random rng,string id)
        {
            if(rng==null)throw new ArgumentNullException("rng");
            var p=new MountPrior(nominal,sigmaArcsec,id);
            var e=new V3(Gaussian(rng),Gaussian(rng),Gaussian(rng))*p.SigmaRad;
            return new MountPrior((p.Mount*NavMath.Exp(e)).Unit(),sigmaArcsec,id);
        }
    }
}
