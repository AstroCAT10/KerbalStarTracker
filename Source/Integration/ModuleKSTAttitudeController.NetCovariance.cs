using System;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField] public bool disturbanceCovarianceEnabled=true;
        [KSPField] public bool disturbanceCovarianceCompareOnly=true;
        [KSPField] public float disturbanceCovarianceFloor_deg_s2=.2f;
        [KSPField] public float disturbanceCovarianceWheelFraction=.10f;
        [KSPField] public float disturbanceCovarianceJerkSigma_deg_s3=1f;
        [KSPField] public float disturbanceCovarianceMismatchScale=1f;
        [KSPField(guiActive=true,guiName="Net covariance gate")]
        public string netCovarianceDisplay="SHADOW / waiting";
        private NetCovarianceResult netCovariance;
        private string netCovarianceStatus="NOT_EVALUATED";
        private double netCovarianceUT=double.NaN;

        [KSPEvent(guiActive=true,guiName="Cycle net covariance: shadow / active / off (disarmed)",active=true)]
        public void CycleNetCovariance()
        {
            if(mode!=Mode.Off){netCovarianceDisplay="Disengage before changing gate";return;}
            if(!disturbanceCovarianceEnabled)
            {disturbanceCovarianceEnabled=true;disturbanceCovarianceCompareOnly=true;}
            else if(disturbanceCovarianceCompareOnly)disturbanceCovarianceCompareOnly=false;
            else disturbanceCovarianceEnabled=false;
            ResetNetCovariance();
        }

        private string NetCovarianceMode()
        {return !disturbanceCovarianceEnabled?"OFF":disturbanceCovarianceCompareOnly?"SHADOW":"ACTIVE";}

        private bool WantsNetCovarianceGate()
        {
            // The selected covariance must describe the selected mean. Net
            // covariance cannot authorize a shadow/off quaternion predictor.
            return disturbanceCovarianceEnabled&&!disturbanceCovarianceCompareOnly&&
                disturbancePredictionEnabled&&!disturbancePredictionCompareOnly&&
                accelerationPredictionEnabled&&!accelerationPredictionCompareOnly&&NetPredictionInScope();
        }

        private void ResetNetCovariance()
        {
            netCovariance=null;netCovarianceUT=double.NaN;netCovarianceStatus="NOT_EVALUATED";
            netCovarianceDisplay=NetCovarianceMode()+" / waiting";
        }
        private void BeginNetCovarianceRow(ControlNavigation n)
        {
            netCovariance=null;netCovarianceUT=n.UT;
            netCovarianceStatus=!netPredictionScope?"OUTSIDE_SCOPE":
                !disturbanceCovarianceEnabled?"DISABLED":"NO_NET_CANDIDATE";
        }

        private void PrepareNetCovariance(ControlNavigation n,bool validOnsetSettings)
        {
            if(!disturbanceCovarianceEnabled){netCovarianceStatus="DISABLED";return;}
            if(!validOnsetSettings){netCovarianceStatus="NET_COV_BAD_SETTINGS";return;}
            if(netPredictionCandidate==null||!object.ReferenceEquals(assisted,netPredictionCandidate))
            {netCovarianceStatus="NO_NET_CANDIDATE";return;}
            NetCovarianceSettings cfg;
            try
            {
                cfg=new NetCovarianceSettings(disturbanceCovarianceFloor_deg_s2,
                    disturbanceCovarianceWheelFraction,disturbanceCovarianceJerkSigma_deg_s3,
                    disturbanceCovarianceMismatchScale);
            }
            catch(ArgumentException){netCovarianceStatus="NET_COV_BAD_SETTINGS";return;}
            if(KSTNetCovariance.TryCompute(n,netPredictionCandidate,disturbanceResult,
                disturbanceSettings,netSettings,cfg,maneuverOnsetSigma_deg_s2*NavMath.RadPerDeg,onsetGuard,
                out netCovariance,out netCovarianceStatus))
                assistedCovariance=netCovariance.Attitude;
        }

        private void ShowNetCovariance()
        {
            bool selected=netPredictionScope&&covarianceApplied&&netCovariance!=null;
            netCovarianceDisplay=NetCovarianceMode()+" / "+
                (selected?"SELECTED":netCovarianceStatus)+
                (netCovariance==null?"":" / "+netCovariance.Attitude.ThreeSigmaArcsec.ToString("F1",IC)+" arcsec");
        }

        // Existing AssistedP* / Assisted3Sigma columns contain the matching
        // candidate covariance in either scope. Dedicated diagnostics below
        // distinguish what generated the model uncertainty.
        private const string NetCovarianceLogHeader=",NetCovarianceMode,NetCovarianceStatus,NetCovarianceValid,NetCovarianceApplied,NetCovariance3Sigma_arcsec,NetCovarianceRate3Sigma_deg_s,NetCovariancePeakWheel_deg_s2,NetCovarianceFilteredWheel_deg_s2,NetCovarianceObserverLag_s,NetCovarianceInitialWeight,NetCovarianceWhite_deg_s2,NetCovarianceQuantization_deg_s2,NetCovarianceObserverBiasWalk_deg_s2,NetCovarianceInitialization_deg_s2,NetCovarianceWheel_deg_s2,NetCovarianceVariation_deg_s2,NetCovarianceMismatch_deg_s2,NetCovarianceFloor_deg_s2,NetCovarianceResidual_deg_s2,NetCovarianceAttitudeGain_s2,NetCovarianceRateGain_s,NetCovarianceLimit_arcsec";
        private string NetCovarianceLogCsv(ControlNavigation n,bool predictionRow)
        {
            bool row=predictionRow&&n!=null&&Math.Abs(n.UT-netCovarianceUT)<=1e-6;
            var r=row?netCovariance:null;
            var u=row&&netPredictionScope&&disturbanceResult!=null&&disturbanceResult.Valid&&
                Math.Abs(n.UT-disturbanceUT)<=1e-6?disturbanceResult.Uncertainty:null;
            if(u!=null&&!u.Valid)u=null;
            double d=1/NavMath.RadPerDeg,z=double.NaN;
            return string.Join(",",new[]{
                Txt(NetCovarianceMode()),Txt(row?netCovarianceStatus:"NOT_EVALUATED"),
                r!=null?"1":"0",r!=null&&covarianceApplied&&netPredictionScope?"1":"0",
                Num(r==null?z:r.Attitude.ThreeSigmaArcsec),Num(r==null?z:r.RateThreeSigmaRadS*d),
                Num(row&&netPredictionCandidate!=null?netPredictionCandidate.PeakWheelAccelerationRadS2*d:z),
                Num(u==null?z:u.FilteredWheelNorm*d),Num(u==null?z:u.WeightedLagSeconds),Num(u==null?z:u.InitialWeight),
                Num(r==null?z:r.White*d),Num(r==null?z:r.Quantization*d),Num(r==null?z:r.ObserverBiasWalk*d),
                Num(r==null?z:r.Initialization*d),Num(r==null?z:r.Wheel*d),Num(r==null?z:r.Variation*d),
                Num(r==null?z:r.Mismatch*d),Num(r==null?z:r.Floor*d),Num(r==null?z:r.ResidualSigma*d),
                Num(r==null?z:r.AttitudeGain),Num(r==null?z:r.RateGain),Num(maxPredicted3Sigma_arcsec)});
        }
    }
}
