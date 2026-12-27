using System;

namespace KerbalStarTracker.Core
{
    public sealed partial class DelayedMekf
    {
        // Separate control API, unlike association prediction: equal optical
        // epochs are allowed, but the persistent MEKF validity gate MUST pass.
        // No mutation of the persistent state or sample buffer.
        public bool TryControlNavigation(double ut,double maxExtrapolationSeconds,double accelerationSigmaRadS2,
            double maxPredicted3SigmaArcsec,out ControlNavigation nav,out string reason)
        {
            return TryControlNavigation(ut,maxExtrapolationSeconds,accelerationSigmaRadS2,
                maxPredicted3SigmaArcsec,false,out nav,out reason);
        }

        // Explicit opt-in snapshot for the controller's candidate-covariance
        // selection. Sample validity and finiteness NEVER deferred; caller
        // MUST gate the selected prediction BEFORE issuing a command.
        public bool TryControlNavigation(double ut,double maxExtrapolationSeconds,double accelerationSigmaRadS2,
            double maxPredicted3SigmaArcsec,bool deferPredictionGate,out ControlNavigation nav,out string reason)
        {
            nav=null;reason="BAD_CONTROL_SETTINGS";
            if(!(maxExtrapolationSeconds>0&&maxExtrapolationSeconds<=.25&&accelerationSigmaRadS2>=0&&
                NavMath.Finite(accelerationSigmaRadS2)&&maxPredicted3SigmaArcsec>0&&NavMath.Finite(maxPredicted3SigmaArcsec)))return false;
            double sample3;
            MekfValidity valid=GetValidity(ut,maxExtrapolationSeconds,out sample3);
            if(valid!=MekfValidity.VALID){reason=valid.ToString();return false;}
            if(samples.Count==0){reason="NO_GYRO_SAMPLE";return false;}
            GyroSample last=samples[samples.Count-1];
            if(last.Saturated||Math.Abs(last.EndUT-current.UT)>Eps||!(last.Dt>0))
            {reason="GYRO_SAMPLE_MISMATCH";return false;}
            double dt=Math.Max(0,ut-current.UT);
            if(dt>maxExtrapolationSeconds){reason="GYRO_STALE";return false;}
            MekfState predicted=current.Clone();
            if(dt>0)
            {
                KSTMekf.Propagate(predicted,last,ut,cfg.Gyro);
                // Same conservative held-rate model as tracking, but checked
                // against a SEPARATE controller prediction budget. Heuristic.
                double extra=cfg.Gyro.ARW*dt/Math.Sqrt(last.Dt)+.5*accelerationSigmaRadS2*dt*dt+
                    cfg.Gyro.LSB*dt/Math.Sqrt(12);
                for(int i=0;i<3;i++)predicted.P[i,i]+=extra*extra;
            }
            double sigma=predicted.Attitude3SigmaMaxArcsec();
            if(!NavMath.Finite(sigma)||(!deferPredictionGate&&sigma>maxPredicted3SigmaArcsec))
            {reason="CONTROL_PREDICTION_UNCERTAIN";return false;}
            V3 rate=last.Rate-current.Bias;
            if(!NavMath.Finite(rate)){reason="BAD_RATE";return false;}
            nav=new ControlNavigation{Attitude=predicted.Q,SampleAttitude=current.Q,UT=ut,
                SampleUT=last.EndUT,SampleStartUT=last.StartUT,Sequence=last.Sequence,
                MeasuredRate=last.Rate,Bias=current.Bias,Rate=rate,LastOpticalUT=LastOpticalUT,
                Sample3SigmaArcsec=sample3,Predicted3SigmaArcsec=sigma,FilterResetSerial=ResetSerial,
                SampleCovariance=current.Covariance(),GyroArwRadSqrtS=cfg.Gyro.ARW,
                GyroLsbRadS=cfg.Gyro.LSB,GyroBiasWalkRadSPerSqrtS=cfg.Gyro.BiasWalk};
            reason="VALID";return true;
        }
    }
}
