using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    // Sensor-only state at the controller execution epoch. Gyro axes -> galaxy.
    public sealed class ControlNavigation
    {
        public Q4 Attitude,SampleAttitude;
        public V3 MeasuredRate,Bias,Rate;
        public double UT,SampleStartUT,SampleUT,LastOpticalUT,Sample3SigmaArcsec,Predicted3SigmaArcsec;
        public long Sequence;
        public int FilterResetSerial,SensorEpoch,ComputerSession;
        public double ExtrapolatedSeconds {get{return UT-SampleUT;}}
        // Deep copy of the full sample-epoch right-error state covariance.
        // Sensor noise parameters from the active gyro model, in SI angular units.
        public double[,] SampleCovariance;
        public double GyroArwRadSqrtS,GyroLsbRadS,GyroBiasWalkRadSPerSqrtS;
    }

    // B maps normalized [pitch,yaw,roll] commands to angular acceleration in
    // gyro coordinates (rad/s²). Columns come from measured bipolar pulses.
    // A signed/full matrix handles mounting and modest cross-axis coupling.
    public sealed class ControlEffectiveness
    {
        public readonly V3 Pitch,Yaw,Roll;
        public readonly double Condition;
        private readonly V3 ip,iy,ir;
        public ControlEffectiveness(V3 pitch,V3 yaw,V3 roll)
        {
            if(!NavMath.Finite(pitch)||!NavMath.Finite(yaw)||!NavMath.Finite(roll))throw new ArgumentException("Nonfinite response");
            double scale=Math.Sqrt(pitch.Norm2*yaw.Norm2*roll.Norm2);
            double det=V3.Dot(pitch,V3.Cross(yaw,roll));
            if(!(scale>0&&NavMath.Finite(scale)&&Math.Abs(det)/scale>.15))throw new ArgumentException("Singular or nearly parallel response axes");
            ip=V3.Cross(yaw,roll)*(1/det);iy=V3.Cross(roll,pitch)*(1/det);ir=V3.Cross(pitch,yaw)*(1/det);
            Condition=Math.Sqrt((pitch.Norm2+yaw.Norm2+roll.Norm2)*(ip.Norm2+iy.Norm2+ir.Norm2));
            if(!(Condition<=40))throw new ArgumentException("Ill-conditioned response matrix");
            Pitch=pitch;Yaw=yaw;Roll=roll;
        }
        public V3 Apply(V3 command){return Pitch*command.X+Yaw*command.Y+Roll*command.Z;}
        public V3 Invert(V3 acceleration){return new V3(V3.Dot(ip,acceleration),V3.Dot(iy,acceleration),V3.Dot(ir,acceleration));}
    }

    public sealed class ControlSettings
    {
        public readonly double AttitudeGain,RateGain,MaxRate,MaxAcceleration,MaxCommand;
        public ControlSettings(double attitudeGain=.8,double rateGain=2.5,double maxRateDegS=2,
            double maxAccelerationDegS2=4,double maxCommand=.35)
        {
            if(!(attitudeGain>0&&attitudeGain<=10&&rateGain>0&&rateGain<=30&&maxRateDegS>0&&maxRateDegS<=30&&
                maxAccelerationDegS2>0&&maxAccelerationDegS2<=100&&maxCommand>0&&maxCommand<=1))
                throw new ArgumentException("Invalid controller tuning");
            AttitudeGain=attitudeGain;RateGain=rateGain;MaxRate=maxRateDegS*NavMath.RadPerDeg;
            MaxAcceleration=maxAccelerationDegS2*NavMath.RadPerDeg;MaxCommand=maxCommand;
        }
    }
    public sealed class ControlOutput
    {
        public V3 RotationError,DesiredRate,DesiredAcceleration,RawCommand,Command;
        public V3 ReferenceRateCurrent,ReferenceAccelerationCurrent;
        public bool AccelerationFeedforwardApplied;
        public bool RateLimited,AccelerationLimited,CommandLimited;
        public double ErrorDeg {get{return Math.Sqrt(RotationError.Norm2)/NavMath.RadPerDeg;}}
    }
    public static class KSTQuaternionController
    {
        private static V3 LimitNorm(V3 x,double bound,out bool limited)
        {
            double n=Math.Sqrt(x.Norm2);limited=n>bound;return limited?x*(bound/n):x;
        }
        public static V3 RotationError(Q4 current,Q4 target)
        {
            // Right error, expressed in current gyro axes. Unit() chooses the
            // shorter quaternion branch. No Euler-angle subtraction.
            return NavMath.Log(current.Unit().Inverse()*target.Unit());
        }
        public static ControlOutput Compute(Q4 current,Q4 target,V3 rate,ControlEffectiveness b,ControlSettings cfg)
        {
            // Preserve the original fixed-target API and numerical behavior.
            return Compute(current,target,rate,new V3(),new V3(),b,cfg);
        }
        public static ControlOutput Compute(Q4 current,Q4 target,V3 rate,V3 referenceRate,
            V3 referenceAcceleration,ControlEffectiveness b,ControlSettings cfg)
        {
            if(b==null||cfg==null||!NavMath.Finite(rate)||!NavMath.Finite(referenceRate)||
                !NavMath.Finite(referenceAcceleration))throw new ArgumentException("Invalid control input");
            var o=new ControlOutput();
            Q4 qe=(current.Unit().Inverse()*target.Unit()).Unit();
            o.RotationError=NavMath.Log(qe);
            // Transport desired-body derivatives to the actual gyro frame.
            o.ReferenceRateCurrent=qe.Rotate(referenceRate);
            o.ReferenceAccelerationCurrent=qe.Rotate(referenceAcceleration)-
                V3.Cross(rate,o.ReferenceRateCurrent);
            o.DesiredRate=LimitNorm(o.ReferenceRateCurrent+o.RotationError*cfg.AttitudeGain,cfg.MaxRate,out o.RateLimited);
            // Suppress acceleration feedforward if the combined rate target
            // was clipped: its unbounded derivative is no longer appropriate.
            o.AccelerationFeedforwardApplied=!o.RateLimited&&o.ReferenceAccelerationCurrent.Norm2>0;
            V3 ff=o.AccelerationFeedforwardApplied?o.ReferenceAccelerationCurrent:new V3();
            o.DesiredAcceleration=LimitNorm((o.DesiredRate-rate)*cfg.RateGain+ff,cfg.MaxAcceleration,out o.AccelerationLimited);
            o.RawCommand=b.Invert(o.DesiredAcceleration);
            if(!NavMath.Finite(o.RawCommand))throw new ArgumentException("Nonfinite control output");
            // Uniform scaling keeps the requested acceleration direction.
            double largest=Math.Max(Math.Abs(o.RawCommand.X),Math.Max(Math.Abs(o.RawCommand.Y),Math.Abs(o.RawCommand.Z)));
            o.CommandLimited=largest>cfg.MaxCommand;
            o.Command=o.RawCommand*(o.CommandLimited?cfg.MaxCommand/largest:1);
            return o;
        }
    }

    // A regression on time-tagged gyro rates, not game angular velocity.
    // Time is relative to a pulse's start to avoid loss of precision in UT.
    public sealed class PulseRateFit
    {
        private int n;
        private double st,stt,min=double.PositiveInfinity,max=double.NegativeInfinity;
        private V3 sv,stv;
        public int Count {get{return n;}}
        public void Add(double t,V3 rate)
        {
            if(!NavMath.Finite(t)||!NavMath.Finite(rate))return;
            n++;st+=t;stt+=t*t;sv=sv+rate;stv=stv+rate*t;
            min=Math.Min(min,t);max=Math.Max(max,t);
        }
        public bool TrySlope(out V3 slope)
        {
            slope=new V3();
            if(n<5||max-min<.08)return false;
            double den=stt-st*st/n;
            if(!(den>1e-10))return false;
            slope=(stv-sv*(st/n))*(1/den);
            return NavMath.Finite(slope);
        }
        public static bool TryColumn(V3 plus,V3 minus,double command,double duration,out V3 column)
        {
            column=new V3();
            if(!(command>0&&duration>0&&NavMath.Finite(plus)&&NavMath.Finite(minus)))return false;
            double p=Math.Sqrt(plus.Norm2),m=Math.Sqrt(minus.Norm2);
            // Require resolvable, opposed responses of comparable magnitude.
            // Constant external acceleration cancels from the bipolar fit.
            if(!(Math.Min(p,m)*duration>=.06*NavMath.RadPerDeg&&p/m>=.4&&p/m<=2.5&&V3.Dot(plus,minus)/(p*m)<-.75))return false;
            column=(plus-minus)*(1/(2*command));
            return NavMath.Finite(column);
        }
    }
}
