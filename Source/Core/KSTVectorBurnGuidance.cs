using System;

namespace KerbalStarTracker.Core
{
    public sealed class VectorBurnSettings
    {
        public readonly double Gain,MaxAngleRad,MaxRateRadS,FilterSeconds,LookAheadSeconds,MinAlongMS,DeadbandMS;
        public VectorBurnSettings(double gain=1,double maxAngleDeg=2,double maxRateDegS=.25,
            double filterSeconds=.35,double lookAheadSeconds=.75,double minAlongMS=.5,double deadbandMS=.0005)
        {
            if(!(gain>0&&gain<=5&&maxAngleDeg>0&&maxAngleDeg<=10&&maxRateDegS>0&&maxRateDegS<=5&&
                filterSeconds>=.05&&filterSeconds<=5&&lookAheadSeconds>=.1&&lookAheadSeconds<=10&&
                minAlongMS>=.05&&minAlongMS<=20&&deadbandMS>=0&&deadbandMS<=.05))
                throw new ArgumentException("Invalid vector burn guidance settings");
            Gain=gain;MaxAngleRad=maxAngleDeg*NavMath.RadPerDeg;MaxRateRadS=maxRateDegS*NavMath.RadPerDeg;
            FilterSeconds=filterSeconds;LookAheadSeconds=lookAheadSeconds;MinAlongMS=minAlongMS;DeadbandMS=deadbandMS;
        }
    }

    public sealed class VectorBurnSample
    {
        public double UT,Along,LookAhead,RequestedAngleDeg,SteeringAngleDeg,SteeringRateDegS;
        public V3 Remaining,Cross,CommandNose;
        public Q4 Candidate;
        public bool ConeLimited,RateLimited,Frozen;
    }

    // Same-epoch remaining inertial delta-v determines a small correction
    // to the FIXED planned nose. No engine pose or vessel truth is used.
    // Control receives a position-only quaternion reference; no noisy finite
    // differences of translational velocity enter angular feedforward.
    public sealed class VectorBurnGuidance
    {
        public readonly VectorBurnSettings Settings;
        public readonly Q4 FrozenGoal,Mount;
        public readonly V3 Axis;
        private V3 tilt; // rotation vector in the galaxy frame, perpendicular to Axis
        private double lastUT=double.NaN;
        private bool frozen;
        public VectorBurnSample Last {get;private set;}

        public VectorBurnGuidance(Q4 frozenGoal,Q4 gyroToPointing,V3 plannedDirection,VectorBurnSettings settings)
        {
            if(settings==null||!NavMath.Finite(plannedDirection))
                throw new ArgumentException("Invalid vector burn plan");
            Settings=settings;FrozenGoal=frozenGoal.Unit();Mount=gyroToPointing.Unit();Axis=plannedDirection.Unit();
            if(V3.AngleDeg(Nose(FrozenGoal),Axis)>1e-6)
                throw new ArgumentException("Frozen burn quaternion does not align with planned axis");
        }
        public V3 Nose(Q4 gyroToGalaxy)
        {return gyroToGalaxy.Unit().Rotate(Mount.Inverse().Rotate(new V3(0,0,1))).Unit();}

        public VectorBurnSample Evaluate(double ut,double ignitionUT,V3 remaining,double availableAcceleration,
            double alongTolerance,bool settling)
        {
            if(!NavMath.Finite(ut)||!NavMath.Finite(ignitionUT)||!NavMath.Finite(remaining)||
                !NavMath.Finite(remaining.Norm2)||!NavMath.Finite(availableAcceleration)||
                !(availableAcceleration>0&&alongTolerance>0&&NavMath.Finite(alongTolerance)))
                throw new ArgumentException("Invalid vector burn sample");
            if(!NavMath.Finite(lastUT))lastUT=ignitionUT;
            double dt=ut-lastUT;
            if(dt< -1e-7||dt>.15)throw new ArgumentException("Vector burn reference timing discontinuity");
            if(dt<=1e-7&&Last!=null)return Last;
            if(dt<0)dt=0;

            double along=V3.Dot(remaining,Axis);
            V3 cross=remaining-Axis*along;
            double crossNorm=Math.Sqrt(cross.Norm2);
            // Constant vector gain far from cutoff; denominator floor bounds
            // angle sensitivity when along residual approaches zero.
            double lookAhead=Math.Max(along,Math.Max(Settings.MinAlongMS,
                availableAcceleration*Settings.LookAheadSeconds));
            if(!NavMath.Finite(lookAhead)||!NavMath.Finite(crossNorm))
                throw new ArgumentException("Invalid vector burn residual");
            frozen|=settling||along<=alongTolerance;
            double requested=double.NaN,actualRate=0;
            bool coneLimited=false,rateLimited=false;
            if(!frozen)
            {
                double magnitude=Settings.Gain*Math.Max(0,crossNorm-Settings.DeadbandMS);
                requested=Math.Atan2(magnitude,lookAhead);
                coneLimited=requested>Settings.MaxAngleRad;
                V3 raw=crossNorm>1e-15?V3.Cross(Axis,cross)*(Math.Min(requested,Settings.MaxAngleRad)/crossNorm):new V3();
                // Convex interpolation keeps tilt within the original fixed
                // cone even during changes in cross direction. Limit vector
                // step size; SO(3) angle between exponentials cannot exceed
                // the Euclidean rotation-vector step in this small cone.
                V3 step=(raw-tilt)*(1-Math.Exp(-dt/Settings.FilterSeconds));
                double stepNorm=Math.Sqrt(step.Norm2);
                double maxStep=Settings.MaxRateRadS*dt;
                if(stepNorm>maxStep&&stepNorm>0){step=step*(maxStep/stepNorm);rateLimited=true;}
                tilt=tilt+step;
                if(dt>0)actualRate=Math.Sqrt(step.Norm2)/dt;
            }

            Q4 candidate=(NavMath.Exp(tilt)*FrozenGoal).Unit();
            double angle=Q4.DistanceDeg(FrozenGoal,candidate);
            if(!NavMath.Finite(angle)||angle>Settings.MaxAngleRad/NavMath.RadPerDeg+1e-7||
                (Last!=null&&Q4.DistanceDeg(Last.Candidate,candidate)>Settings.MaxRateRadS*dt/NavMath.RadPerDeg+1e-7))
                throw new ArgumentException("Vector burn steering budget exceeded");

            Last=new VectorBurnSample{UT=ut,Along=along,Remaining=remaining,Cross=cross,LookAhead=lookAhead,
                RequestedAngleDeg=requested/NavMath.RadPerDeg,SteeringAngleDeg=angle,SteeringRateDegS=actualRate/NavMath.RadPerDeg,
                Candidate=candidate,CommandNose=Nose(candidate),ConeLimited=coneLimited,RateLimited=rateLimited,Frozen=frozen};
            lastUT=ut;
            return Last;
        }
    }
}
