using System;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField] public bool disturbanceRejectionEnabled=true;
        [KSPField] public bool disturbanceRejectionCompareOnly=true;
        [KSPField] public bool disturbanceBurnOnly=true;
        [KSPField] public float disturbanceCommandAlignmentSeconds=-.03f;
        [KSPField] public float disturbanceWheelModelScale=1f;
        [KSPField] public float disturbanceDifferencingSeconds=.04f;
        [KSPField] public float disturbanceFilterSeconds=.10f;
        [KSPField] public float disturbanceMaxEstimate_deg_s2=10f;
        [KSPField] public float disturbanceMaxSlew_deg_s3=50f;
        [KSPField(guiActive=true,guiName="Disturbance rejection")]
        public string disturbanceDisplay="SHADOW / waiting";
        [KSPField(guiActive=true,guiName="Disturbance [gyro X Y Z, deg/s²]")]
        public string disturbanceEstimateDisplay="--";
        [KSPField(guiActive=true,guiName="Disturbance compensation [deg/s²]")]
        public string disturbanceCompensationDisplay="--";

        private readonly DisturbanceObserver disturbanceObserver=new DisturbanceObserver();
        private DisturbanceSettings disturbanceSettings;
        private DisturbanceEstimate disturbanceResult;
        private DisturbanceCommand disturbanceCandidate;
        private double disturbanceUT=double.NaN;
        private bool disturbanceSelected,disturbanceIssued;
        private string disturbanceStatus="NOT_HOLDING";

        [KSPEvent(guiActive=true,guiName="Cycle disturbance rejection: shadow / active / off (disarmed)",active=true)]
        public void CycleDisturbanceRejection()
        {
            if(mode!=Mode.Off){disturbanceDisplay="Disengage before changing mode";return;}
            if(!disturbanceRejectionEnabled){disturbanceRejectionEnabled=true;disturbanceRejectionCompareOnly=true;}
            else if(disturbanceRejectionCompareOnly)disturbanceRejectionCompareOnly=false;
            else disturbanceRejectionEnabled=false;
            ResetDisturbance();
        }

        private string DisturbanceMode()
        {return !disturbanceRejectionEnabled?"OFF":disturbanceRejectionCompareOnly?"SHADOW":"ACTIVE";}

        private void ResetDisturbance()
        {
            ResetNetPrediction();disturbanceObserver.Clear();disturbanceSettings=null;disturbanceResult=null;disturbanceCandidate=null;
            disturbanceUT=double.NaN;disturbanceSelected=disturbanceIssued=false;
            disturbanceStatus="NOT_HOLDING";disturbanceDisplay=DisturbanceMode()+" / waiting";
            disturbanceEstimateDisplay=disturbanceCompensationDisplay="--";
        }

        // Update exactly once before prediction, from the raw sensor interval
        // and previous actual wheel commands. The selected attitude/rate and
        // the current control command cannot enter this observer update.
        private void ObserveDisturbance(ControlNavigation n)
        {
            disturbanceUT=n.UT;disturbanceSelected=disturbanceIssued=false;
            disturbanceResult=null;disturbanceCandidate=null;
            disturbanceStatus="DISABLED";
            disturbanceEstimateDisplay=disturbanceCompensationDisplay="--";
            if(disturbanceRejectionEnabled)
            {
                if(disturbanceSettings==null)
                    disturbanceSettings=new DisturbanceSettings(disturbanceCommandAlignmentSeconds,
                        disturbanceWheelModelScale,disturbanceDifferencingSeconds,disturbanceFilterSeconds,
                        disturbanceMaxEstimate_deg_s2,disturbanceMaxSlew_deg_s3);
                disturbanceResult=disturbanceObserver.Update(n,disturbanceSettings);
                disturbanceStatus=disturbanceResult.Status;
                if(disturbanceResult.Valid)
                    disturbanceEstimateDisplay=VText(disturbanceResult.Estimate*(1/NavMath.RadPerDeg));
            }
            disturbanceDisplay=DisturbanceMode()+" / "+disturbanceStatus;
        }

        // Reuse that same estimate after the navigation/rate gates. No second
        // observer update and no recording of the proposed compensation.
        private void PrepareDisturbance(ControlNavigation n,ControlOutput output)
        {
            if(disturbanceRejectionEnabled&&disturbanceResult!=null&&
                Math.Abs(n.UT-disturbanceUT)<=1e-6)
            {
                if(disturbanceResult.Valid)
                {
                    // Candidate runs even in Shadow and even while coasting.
                    disturbanceCandidate=KSTDisturbanceRejection.Compute(output,disturbanceResult.Estimate,effectiveness,tuning);
                    // Once ignition has occurred, keep observing/compensating
                    // through cutoff settling so the estimate can decay.
                    bool eligible=!disturbanceBurnOnly||(burnExecution!=null&&
                        (burnExecution.Phase==BurnPhase.Burning||burnExecution.Phase==BurnPhase.Settling));
                    disturbanceSelected=!disturbanceRejectionCompareOnly&&eligible;
                    if(disturbanceSelected)
                    {
                        output.RawCommand=disturbanceCandidate.RawCommand;
                        output.Command=disturbanceCandidate.Command;
                        output.AccelerationLimited|=disturbanceCandidate.AccelerationLimited;
                        // Preserve any existing nominal command-limit warning,
                        // and add the actual compensated command-limit result.
                        output.CommandLimited|=disturbanceCandidate.CommandLimited;
                        disturbanceStatus=disturbanceResult.Updated?"COMPENSATING":"COMPENSATING_HELD";
                    }
                    else disturbanceStatus=disturbanceRejectionCompareOnly?"SHADOW_VALID":"COAST_GATED";
                    if(disturbanceCandidate.AccelerationLimited||disturbanceCandidate.CommandLimited)
                        disturbanceStatus+=" / CANDIDATE_LIMITED";
                }
            }
            disturbanceDisplay=DisturbanceMode()+" / "+disturbanceStatus;
        }

        private void RecordDisturbanceCommand(double ut,V3 appliedAcceleration)
        {
            if(!disturbanceRejectionEnabled)return;
            disturbanceObserver.Record(ut,appliedAcceleration);
            disturbanceIssued=disturbanceSelected;
            if(disturbanceIssued)
                disturbanceCompensationDisplay=VText(disturbanceCandidate.Compensation*(1/NavMath.RadPerDeg));
        }

        private const string DisturbanceLogHeader=",DisturbanceMode,DisturbanceStatus,DisturbanceValid,DisturbanceUpdated,DisturbanceApplied,DisturbanceEstimateLimited,DisturbanceAge_s,DisturbanceWindow_s,DisturbanceAlignment_s,DisturbanceModelScale,DistMeasuredAccelX_deg_s2,DistMeasuredAccelY_deg_s2,DistMeasuredAccelZ_deg_s2,DistWheelAccelX_deg_s2,DistWheelAccelY_deg_s2,DistWheelAccelZ_deg_s2,DistRawX_deg_s2,DistRawY_deg_s2,DistRawZ_deg_s2,DistEstimateX_deg_s2,DistEstimateY_deg_s2,DistEstimateZ_deg_s2,DistAppliedX_deg_s2,DistAppliedY_deg_s2,DistAppliedZ_deg_s2,DistRequestedWheelX_deg_s2,DistRequestedWheelY_deg_s2,DistRequestedWheelZ_deg_s2,DistCandidateWheelX_deg_s2,DistCandidateWheelY_deg_s2,DistCandidateWheelZ_deg_s2,DistCandidatePitch,DistCandidateYaw,DistCandidateRoll,DistCandidateAccelLimited,DistCandidateCommandLimited,DistActualWheelX_deg_s2,DistActualWheelY_deg_s2,DistActualWheelZ_deg_s2";
        private string DisturbanceLogCsv(ControlNavigation n,ControlOutput o,V3 command)
        {
            bool row=n!=null&&o!=null&&Math.Abs(n.UT-disturbanceUT)<=1e-6;
            var r=row?disturbanceResult:null;
            bool valid=r!=null&&r.Valid;
            var c=valid?disturbanceCandidate:null;
            bool applied=row&&disturbanceIssued;
            double d=1/NavMath.RadPerDeg;
            return string.Join(",",new[]{
                Txt(DisturbanceMode()),Txt(row?disturbanceStatus:"NOT_EVALUATED"),
                valid?"1":"0",valid&&r.Updated?"1":"0",applied?"1":"0",valid&&r.Limited?"1":"0",
                Num(valid?n.UT-r.SampleUT:double.NaN),Num(valid?r.Window:double.NaN),
                Num(disturbanceCommandAlignmentSeconds),Num(disturbanceWheelModelScale),
                VCsv(valid?r.MeasuredAcceleration*d:Nan3),VCsv(valid?r.WheelAcceleration*d:Nan3),
                VCsv(valid?r.Residual*d:Nan3),VCsv(valid?r.Estimate*d:Nan3),
                VCsv(row?(applied?c.Compensation*d:new V3()):Nan3),
                VCsv(c!=null?c.RequestedWheelAcceleration*d:Nan3),
                VCsv(c!=null?c.CommandedWheelAcceleration*d:Nan3),VCsv(c!=null?c.Command:Nan3),
                c!=null&&c.AccelerationLimited?"1":"0",c!=null&&c.CommandLimited?"1":"0",
                VCsv(row&&effectiveness!=null?effectiveness.Apply(command)*d:Nan3)});
        }
    }
}
