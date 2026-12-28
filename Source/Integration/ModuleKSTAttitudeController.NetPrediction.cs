using System;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField] public bool disturbancePredictionEnabled=true;
        [KSPField] public bool disturbancePredictionCompareOnly=true;
        [KSPField] public float disturbancePredictionMaxAgeSeconds=.12f;
        [KSPField] public float disturbancePredictionMaxMismatch_deg_s2=1.5f;
        [KSPField] public float disturbancePredictionThrottleStep=.10f;
        [KSPField] public float disturbancePredictionTransientSeconds=.30f;
        [KSPField(guiActive=true,guiName="Disturbance-aware prediction")]
        public string netPredictionDisplay="SHADOW / waiting";
        [KSPField(guiActive=true,guiName="Net rate correction [deg/s]")]
        public string netPredictionRateDisplay="--";
        private NetPredictionSettings netSettings;
        private readonly NetPredictionTransitionGuard netTransitionGuard=new NetPredictionTransitionGuard();
        private AccelerationPrediction wheelPredictionCandidate,netPredictionCandidate;
        private double netPredictionUT=double.NaN,netGuardRemaining=double.NaN;
        private bool netPredictionScope,netPredictionGuarded;
        private string netPredictionStatus="NOT_EVALUATED",wheelPredictionStatus="NOT_EVALUATED";

        [KSPEvent(guiActive=true,guiName="Cycle net prediction: shadow / active / off (disarmed)",active=true)]
        public void CycleNetPrediction()
        {
            if(mode!=Mode.Off){netPredictionDisplay="Disengage before changing mode";return;}
            if(!disturbancePredictionEnabled){disturbancePredictionEnabled=true;disturbancePredictionCompareOnly=true;}
            else if(disturbancePredictionCompareOnly)disturbancePredictionCompareOnly=false;
            else disturbancePredictionEnabled=false;
            ResetNetPrediction();
        }

        private string NetPredictionMode()
        {return !disturbancePredictionEnabled?"OFF":disturbancePredictionCompareOnly?"SHADOW":"ACTIVE";}

        // Reuse the configured scope of disturbance rejection. Powered
        // burn + tail are always in scope, even if the observer is disabled.
        // Off or missing net model in scope NEVER selects wheel-only
        // acceleration, avoiding the known false rate during compensation.
        private bool NetPredictionInScope()
        {return !disturbanceBurnOnly||(burnExecution!=null&&
            (burnExecution.Phase==BurnPhase.Burning||burnExecution.Phase==BurnPhase.Settling));}

        private void ResetNetPrediction()
        {
            netSettings=null;netTransitionGuard.Clear();
            netPredictionUT=netGuardRemaining=double.NaN;netPredictionScope=netPredictionGuarded=false;
            wheelPredictionCandidate=netPredictionCandidate=null;
            netPredictionStatus=wheelPredictionStatus="NOT_EVALUATED";
            netPredictionDisplay=NetPredictionMode()+" / waiting";netPredictionRateDisplay="--";
        }

        private bool EnsureNetSettings()
        {
            if(netSettings!=null)return true;
            try
            {
                netSettings=new NetPredictionSettings(disturbancePredictionMaxAgeSeconds,
                    disturbancePredictionMaxMismatch_deg_s2,disturbancePredictionThrottleStep,
                    disturbancePredictionTransientSeconds);
                return true;
            }
            catch(ArgumentException){return false;}
        }

        private void RecordNetThrottle(double ut,double throttle)
        {
            if(burnExecution==null||!EnsureNetSettings())return;
            netTransitionGuard.Record(ut,throttle,(int)burnExecution.Phase,netSettings);
        }

        private void BeginNetPredictionRow(ControlNavigation n)
        {
            netPredictionUT=n.UT;netPredictionScope=NetPredictionInScope();
            netPredictionGuarded=netPredictionScope&&netTransitionGuard.Guarded(n.SampleStartUT);
            netGuardRemaining=Math.Max(0,netTransitionGuard.Until-n.SampleStartUT);
            wheelPredictionCandidate=netPredictionCandidate=null;
            wheelPredictionStatus="NOT_EVALUATED";
            netPredictionStatus=netPredictionScope?"NET_MASTER_OFF":"OUTSIDE_SCOPE";
            netPredictionRateDisplay="--";
        }

        private bool SelectPredictionCandidate(ControlNavigation n,bool newTarget,double wheelBound,
            out AccelerationPrediction selected,out string reason)
        {
            // The legacy wheel candidate always remains available for comparison,
            // with its original alignment/scale. It is not used in scope.
            accelerationHistory.TryPredict(n,accelerationCommandAlignmentSeconds,
                accelerationModelScale,wheelBound,out wheelPredictionCandidate,out wheelPredictionStatus);
            selected=null;
            if(!netPredictionScope)
            {
                selected=wheelPredictionCandidate;reason=wheelPredictionStatus;
                netPredictionStatus="OUTSIDE_SCOPE";return selected!=null;
            }
            if(!disturbancePredictionEnabled)netPredictionStatus="NET_OFF_CONSTANT_RATE";
            else if(newTarget)netPredictionStatus="NET_TARGET_TRANSIENT";
            else if(!EnsureNetSettings())netPredictionStatus="NET_BAD_SETTINGS";
            else if(Math.Abs(n.UT-disturbanceUT)>1e-6||!NavMath.Finite(disturbanceUT))
                netPredictionStatus="NET_OBSERVER_NOT_EVALUATED";
            else if(disturbanceSettings==null)netPredictionStatus="NET_OBSERVER_UNAVAILABLE";
            else
            {
                // Use the *observer* wheel model, rather than mixing .95
                // prediction scale with a 1.0-scale residual.
                double netBound=maxAcceleration_deg_s2*NavMath.RadPerDeg*1.05;
                double obsWheelBound=netBound*Math.Max(1.0,disturbanceSettings.Scale);
                if(KSTNetPrediction.TryPredict(accelerationHistory,n,disturbanceResult,disturbanceSettings,
                    netSettings,obsWheelBound,netBound,netPredictionGuarded,
                    out netPredictionCandidate,out netPredictionStatus))
                {
                    selected=netPredictionCandidate;
                    netPredictionRateDisplay=VText(netPredictionCandidate.ControlRateCorrection*(1/NavMath.RadPerDeg));
                }
            }
            reason=netPredictionStatus;return selected!=null;
        }

        private bool NetCandidateMayApply()
        {return !netPredictionScope||(!disturbancePredictionCompareOnly&&disturbancePredictionEnabled);}

        private void ShowNetPrediction()
        {
            if(netPredictionScope&&netPredictionCandidate!=null)
                netPredictionDisplay=NetPredictionMode()+" / "+(predictionApplied?"APPLIED":"CANDIDATE ONLY");
            else netPredictionDisplay=NetPredictionMode()+" / "+netPredictionStatus;
        }

        // Preserve the old named prediction columns for the selected model.
        // Add independent wheel-only and net comparison columns.
        private const string NetPredictionLogHeader=",NetPredictionMode,NetPredictionStatus,NetPredictionInScope,NetPredictionValid,NetPredictionApplied,NetRatePredictionApplied,NetPredictionGuarded,NetGuardRemaining_s,NetEstimateAge_s,NetEstimateMismatch_deg_s2,NetObserverWheelScale,NetObserverAlignment_s,WheelOnlyPredictionStatus,WheelOnlyPredictionValid,WheelOnlyPeakAccel_deg_s2,WheelOnlyCorrection_arcsec,WheelOnlyRateCorrectionX_deg_s,WheelOnlyRateCorrectionY_deg_s,WheelOnlyRateCorrectionZ_deg_s,WheelOnlyQw,WheelOnlyQx,WheelOnlyQy,WheelOnlyQz,NetPeakAccel_deg_s2,NetCorrection_arcsec,NetRateCorrectionX_deg_s,NetRateCorrectionY_deg_s,NetRateCorrectionZ_deg_s,NetQw,NetQx,NetQy,NetQz,NetUsedDisturbanceX_deg_s2,NetUsedDisturbanceY_deg_s2,NetUsedDisturbanceZ_deg_s2";
        private string NetPredictionLogCsv(ControlNavigation n,bool predictionRow)
        {
            bool row=predictionRow&&n!=null&&Math.Abs(n.UT-netPredictionUT)<=1e-6;
            var net=row?netPredictionCandidate:null;
            var wheel=row?wheelPredictionCandidate:null;
            bool applied=net!=null&&predictionApplied&&object.ReferenceEquals(assisted,net);
            bool rateApplied=applied&&rateSelection!=null&&Math.Abs(rateSelectionUT-n.UT)<=1e-6&&rateSelection.Applied;
            var obs=row&&Math.Abs(n.UT-disturbanceUT)<=1e-6?disturbanceResult:null;
            bool hasObs=obs!=null&&obs.Valid;
            double d=1/NavMath.RadPerDeg;
            return string.Join(",",new[]{
                Txt(NetPredictionMode()),Txt(row?netPredictionStatus:"NOT_EVALUATED"),
                row&&netPredictionScope?"1":"0",net!=null?"1":"0",applied?"1":"0",rateApplied?"1":"0",
                row&&netPredictionGuarded?"1":"0",
                Num(row?netGuardRemaining:double.NaN),
                Num(hasObs?n.UT-obs.SampleUT:double.NaN),
                Num(hasObs?Math.Sqrt((obs.Residual-obs.Estimate).Norm2)*d:double.NaN),
                Num(disturbanceSettings==null?double.NaN:disturbanceSettings.Scale),
                Num(disturbanceSettings==null?double.NaN:disturbanceSettings.Alignment),
                Txt(row?wheelPredictionStatus:"NOT_EVALUATED"),wheel!=null?"1":"0",
                Num(wheel==null?double.NaN:wheel.PeakAccelerationRadS2*d),
                Num(wheel==null?double.NaN:wheel.CorrectionArcsec),
                VCsv(wheel==null?Nan3:wheel.ControlRateCorrection*d),QCsv(wheel==null?Nan4:wheel.Attitude),
                Num(net==null?double.NaN:net.PeakAccelerationRadS2*d),
                Num(net==null?double.NaN:net.CorrectionArcsec),
                VCsv(net==null?Nan3:net.ControlRateCorrection*d),QCsv(net==null?Nan4:net.Attitude),
                VCsv(net==null||!hasObs?Nan3:obs.Estimate*d)});
        }
    }
}
