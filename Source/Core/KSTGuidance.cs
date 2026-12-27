using System;

namespace KerbalStarTracker.Core
{
    // All attitudes map gyro axes to the inertial galaxy/catalog frame.
    // Rate and its time derivative are expressed in the DESIRED gyro axes.
    // Time is KSP universal time in simulation seconds, not wall time.
    public struct AttitudeReference
    {
        public readonly double UT, Progress;
        public readonly Q4 Attitude;
        public readonly V3 Rate, Acceleration;
        public readonly bool Complete;
        public AttitudeReference(double ut,Q4 attitude,V3 rate,V3 acceleration,double progress,bool complete)
        {
            if(!NavMath.Finite(ut)||!NavMath.Finite(rate)||!NavMath.Finite(acceleration)||
                !NavMath.Finite(progress)||progress<0||progress>1)
                throw new ArgumentException("Invalid attitude reference");
            UT=ut;Attitude=attitude.Unit();Rate=rate;Acceleration=acceleration;
            Progress=progress;Complete=complete;
        }

        // Check provider output at the exact control epoch. Do not permit
        // missing/zero-initialized samples or guidance exceeding configured bounds.
        public void Validate(double ut,ControlSettings cfg)
        {
            double norm=Attitude.W*Attitude.W+Attitude.X*Attitude.X+
                Attitude.Y*Attitude.Y+Attitude.Z*Attitude.Z;
            if(cfg==null||!NavMath.Finite(UT)||!NavMath.Finite(ut)||Math.Abs(UT-ut)>1e-6||
                Math.Abs(norm-1)>1e-9||!NavMath.Finite(norm)||
                !NavMath.Finite(Rate)||!NavMath.Finite(Acceleration)||
                !NavMath.Finite(Progress)||Progress<0||Progress>1||
                Math.Sqrt(Rate.Norm2)>cfg.MaxRate*(1+1e-9)||
                Math.Sqrt(Acceleration.Norm2)>cfg.MaxAcceleration*(1+1e-9))
                throw new ArgumentException("Invalid or out-of-bounds reference");
        }
    }

    // A source of references, not a controller. Evaluate must be deterministic
    // at a given UT for a fixed plan, and throw if a reference is unavailable.
    // Future orbit/docking providers must use time-tagged navigation data,
    // with their own freshness/uncertainty checks before returning a sample.
    public interface IAttitudeGuidance
    {
        string Kind {get;}
        double StartUT {get;}
        AttitudeReference Evaluate(double ut);
    }

    public sealed class FixedAttitudeGuidance : IAttitudeGuidance
    {
        private readonly Q4 q;
        public string Kind {get{return "FIXED";}}
        public double StartUT {get;private set;}
        public FixedAttitudeGuidance(double startUT,Q4 attitude)
        {
            if(!NavMath.Finite(startUT))throw new ArgumentException("Invalid start UT");
            StartUT=startUT;q=attitude.Unit();
        }
        public AttitudeReference Evaluate(double ut)
        {
            if(!NavMath.Finite(ut)||ut<StartUT-1e-6)throw new ArgumentException("Reference time before start");
            return new AttitudeReference(ut,q,new V3(),new V3(),1,true);
        }
    }

    // Rest-to-rest shortest-arc SO(3) slew, using quintic time scaling.
    // Start and end rate and acceleration exactly zero. After end UT the
    // same provider holds its endpoint; no target reset or attitude jump.
    public sealed class QuinticAttitudeSlew : IAttitudeGuidance
    {
        private readonly Q4 q0,q1;
        private readonly V3 phi;
        public string Kind {get{return "QUINTIC";}}
        public double StartUT {get;private set;}
        public double Duration {get;private set;}
        public Q4 Goal {get{return q1;}}
        public double AngleRad {get{return Math.Sqrt(phi.Norm2);}}
        public double PeakRate {get{return 1.875*AngleRad/Duration;}}
        public double PeakAcceleration {get{return (10/Math.Sqrt(3))*AngleRad/(Duration*Duration);}}

        public QuinticAttitudeSlew(double startUT,Q4 initial,Q4 goal,double minDuration,
            double rateLimit,double accelerationLimit)
        {
            if(!NavMath.Finite(startUT)||!NavMath.Finite(minDuration)||!NavMath.Finite(rateLimit)||
                !NavMath.Finite(accelerationLimit)||!(minDuration>0&&rateLimit>0&&accelerationLimit>0))
                throw new ArgumentException("Invalid slew constraints");
            StartUT=startUT;q0=initial.Unit();q1=goal.Unit();
            phi=NavMath.Log(q0.Inverse()*q1);
            // The exact extrema of the quintic's first and second derivatives.
            Duration=Math.Max(minDuration,Math.Max(1.875*AngleRad/rateLimit,
                Math.Sqrt((10/Math.Sqrt(3))*AngleRad/accelerationLimit)));
            if(!NavMath.Finite(Duration)||!NavMath.Finite(startUT+Duration)||!(startUT+Duration>startUT))
                throw new ArgumentException("Invalid slew duration");
        }

        public AttitudeReference Evaluate(double ut)
        {
            if(!NavMath.Finite(ut)||ut<StartUT-1e-6)throw new ArgumentException("Reference time before start");
            double u=(ut-StartUT)/Duration;
            if(u<=0)return new AttitudeReference(ut,q0,new V3(),new V3(),0,false);
            if(ut>=StartUT+Duration||u>=1)return new AttitudeReference(ut,q1,new V3(),new V3(),1,true);
            double s=u*u*u*(10+u*(-15+6*u));
            double sd=30*u*u*(1-u)*(1-u)/Duration;
            double sdd=60*u*(1-u)*(1-2*u)/(Duration*Duration);
            return new AttitudeReference(ut,(q0*NavMath.Exp(phi*s)).Unit(),phi*sd,phi*sdd,
                Math.Max(0,Math.Min(1,s)),false);
        }
    }
}
