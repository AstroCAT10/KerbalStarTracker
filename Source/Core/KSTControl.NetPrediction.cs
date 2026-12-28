using System;

namespace KerbalStarTracker.Core
{
    // Settings and gating for the optional locally constant disturbance model.
    public sealed class NetPredictionSettings
    {
        public readonly double MaxAge,MaxMismatch,ThrottleStep,TransientSeconds;
        public NetPredictionSettings(double maxAge=.12,double maxMismatchDegS2=1.5,
            double throttleStep=.10,double transientSeconds=.30)
        {
            if(!(maxAge>=.04&&maxAge<=.15&&maxMismatchDegS2>0&&maxMismatchDegS2<=100&&
                throttleStep>0&&throttleStep<=1&&transientSeconds>=.05&&transientSeconds<=2))
                throw new ArgumentException("Invalid net prediction settings");
            MaxAge=maxAge;MaxMismatch=maxMismatchDegS2*NavMath.RadPerDeg;
            ThrottleStep=throttleStep;TransientSeconds=transientSeconds;
        }
    }

    // Observe only actually issued throttle/phase, never a future throttle
    // or engine torque. Detect cumulative changes (not only one-tick steps).
    // Fall back through ignition, taper and cutoff until the whole measured
    // gyro interval lies beyond the guard window.
    public sealed class NetPredictionTransitionGuard
    {
        private int phase=int.MinValue;
        private double referenceThrottle,lastUT=double.NaN,guardUntil=double.NegativeInfinity;
        private const double Eps=1e-7;
        public void Clear()
        {phase=int.MinValue;referenceThrottle=0;lastUT=double.NaN;guardUntil=double.NegativeInfinity;}
        public double Until {get{return guardUntil;}}
        public void Record(double ut,double throttle,int newPhase,NetPredictionSettings cfg)
        {
            if(cfg==null||!NavMath.Finite(ut)||!NavMath.Finite(throttle)||throttle<0||throttle>1)
            {Clear();return;}
            if(NavMath.Finite(lastUT)&&(ut<lastUT-Eps||ut-lastUT>.05+Eps))
            {Clear();guardUntil=ut+cfg.TransientSeconds;}
            if(phase==int.MinValue)
            {
                if(throttle>0||newPhase!=0)guardUntil=ut+cfg.TransientSeconds;
                phase=newPhase;referenceThrottle=throttle;
            }
            else if(newPhase!=phase||Math.Abs(throttle-referenceThrottle)>=cfg.ThrottleStep-Eps)
            {
                guardUntil=ut+cfg.TransientSeconds;
                phase=newPhase;referenceThrottle=throttle;
            }
            lastUT=ut;
        }
        public bool Guarded(double sampleStartUT)
        {return !NavMath.Finite(sampleStartUT)||sampleStartUT<guardUntil-Eps;}
    }

    public static class KSTNetPrediction
    {
        // Fresh estimate is available at this callback BEFORE predicting
        // attitude and rate and BEFORE recording the current wheel command.
        // The observer uses raw gyro interval means, not its own predictions.
        public static bool TryPredict(ControlAccelerationHistory history,ControlNavigation n,
            DisturbanceEstimate estimate,DisturbanceSettings observer,NetPredictionSettings cfg,
            double wheelBound,double netBound,bool transitionGuard,
            out AccelerationPrediction result,out string reason)
        {
            result=null;reason="NET_BAD_INPUT";
            if(history==null||n==null||observer==null||cfg==null)return false;
            if(transitionGuard){reason="NET_THROTTLE_TRANSIENT";return false;}
            if(estimate==null||!estimate.Valid)
            {reason="NET_OBSERVER_UNAVAILABLE";return false;}
            if(!NavMath.Finite(estimate.SampleUT)||!NavMath.Finite(n.UT)||
                estimate.SampleUT>n.SampleUT+1e-7||
                n.UT-estimate.SampleUT< -1e-7||n.UT-estimate.SampleUT>cfg.MaxAge+1e-7)
            {reason="NET_OBSERVER_STALE";return false;}
            if(!NavMath.Finite(estimate.Estimate)||!NavMath.Finite(estimate.Residual)||
                Math.Sqrt(estimate.Estimate.Norm2)>observer.MaxEstimate+1e-9)
            {reason="NET_BAD_ESTIMATE";return false;}
            if(estimate.Limited)
            {reason="NET_OBSERVER_LIMITED";return false;}
            if(Math.Sqrt((estimate.Residual-estimate.Estimate).Norm2)>cfg.MaxMismatch)
            {reason="NET_RESIDUAL_TRANSIENT";return false;}
            // Essential: use exactly the wheel convention under which d_hat
            // was estimated. The original wheel-only scale (e.g. .95) must
            // not be mixed with the disturbance observer's scale (e.g. 1).
            string modelReason;
            bool ok=history.TryPredictWithDisturbance(n,observer.Alignment,observer.Scale,wheelBound,
                netBound,estimate.Estimate,out result,out modelReason);
            reason=ok?"NET_VALID":"NET_"+modelReason;
            return ok;
        }
    }
}
