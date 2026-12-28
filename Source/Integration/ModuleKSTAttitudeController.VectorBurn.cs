using System;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField] public bool vectorBurnGuidanceEnabled=true;
        [KSPField] public bool vectorBurnGuidanceCompareOnly=true;
        [KSPField] public float vectorBurnGain=1f;
        [KSPField] public float vectorBurnMaxSteering_deg=2f;
        [KSPField] public float vectorBurnMaxSteeringRate_deg_s=.25f;
        [KSPField] public float vectorBurnFilterSeconds=.35f;
        [KSPField] public float vectorBurnLookAheadSeconds=.75f;
        [KSPField] public float vectorBurnMinAlong_m_s=.5f;
        [KSPField] public float vectorBurnCrossDeadband_m_s=.0005f;

        [KSPField(guiActive=true,guiName="Vector Δv guidance")]
        public string vectorBurnDisplay="SHADOW / waiting";
        [KSPField(guiActive=true,guiName="Vector steering offset (deg)")]
        public string vectorBurnSteeringDisplay="--";
        [KSPField(guiActive=true,guiName="Live thrust-pointing error (deg)")]
        public string vectorBurnTrackingDisplay="--";

        private VectorBurnGuidance vectorBurn;
        private VectorBurnSample vectorBurnSample;
        private string vectorBurnArmedMode="",vectorBurnStatus="NOT_ARMED";
        private bool vectorBurnSelected;
        private double vectorBurnRowUT=double.NaN;

        [KSPEvent(guiActive=true,guiName="Cycle vector burn: shadow / active / off (disarmed)",active=true)]
        public void CycleVectorBurnGuidance()
        {
            if(mode!=Mode.Off){vectorBurnDisplay="Disengage before changing mode";return;}
            if(!vectorBurnGuidanceEnabled){vectorBurnGuidanceEnabled=true;vectorBurnGuidanceCompareOnly=true;}
            else if(vectorBurnGuidanceCompareOnly)vectorBurnGuidanceCompareOnly=false;
            else vectorBurnGuidanceEnabled=false;
            ClearVectorBurn();
        }
        private string VectorBurnMode()
        {return !vectorBurnGuidanceEnabled?"OFF":vectorBurnGuidanceCompareOnly?"SHADOW":"ACTIVE";}

        private VectorBurnGuidance BuildVectorBurn(ManeuverNodeGuidance plan,BurnExecution e,ControlSettings cfg)
        {
            if(!vectorBurnGuidanceEnabled)return null;
            // Validate the requested setting before applying the additional
            // safety budget. Never hide a malformed input via Math.Min.
            var requested=new VectorBurnSettings(vectorBurnGain,vectorBurnMaxSteering_deg,vectorBurnMaxSteeringRate_deg_s,
                vectorBurnFilterSeconds,vectorBurnLookAheadSeconds,vectorBurnMinAlong_m_s,vectorBurnCrossDeadband_m_s);
            // Position-only guidance: reserve tracking-error and controller
            // rate headroom. Nominal steady lag ~ reference rate / attitude gain.
            double effectiveRate=Math.Min(requested.MaxRateRadS/NavMath.RadPerDeg,
                Math.Min(.5*cfg.MaxRate/NavMath.RadPerDeg,
                    .5*cfg.AttitudeGain*Math.Min(burnAbortNoseError_deg,burnAbortFullError_deg)));
            var safe=new VectorBurnSettings(vectorBurnGain,vectorBurnMaxSteering_deg,effectiveRate,
                vectorBurnFilterSeconds,vectorBurnLookAheadSeconds,vectorBurnMinAlong_m_s,vectorBurnCrossDeadband_m_s);
            return new VectorBurnGuidance(plan.Goal,plan.GyroToPointing,e.Schedule.Direction,safe);
        }

        private void ArmVectorBurn(VectorBurnGuidance next)
        {
            vectorBurn=next;vectorBurnArmedMode=VectorBurnMode();vectorBurnSample=null;vectorBurnSelected=false;
            vectorBurnRowUT=double.NaN;vectorBurnStatus="WAITING";
            vectorBurnDisplay=vectorBurnArmedMode+" / waiting for ignition";
            vectorBurnSteeringDisplay=vectorBurnTrackingDisplay="--";
        }
        private void ClearVectorBurn()
        {
            vectorBurn=null;vectorBurnSample=null;vectorBurnArmedMode="";vectorBurnStatus="NOT_ARMED";
            vectorBurnRowUT=double.NaN;vectorBurnSelected=false;
            vectorBurnDisplay=VectorBurnMode()+" / waiting";vectorBurnSteeringDisplay=vectorBurnTrackingDisplay="--";
        }
        private void BeginVectorBurnRow(double ut)
        {
            vectorBurnRowUT=ut;vectorBurnSample=null;vectorBurnSelected=false;
            vectorBurnStatus=burnExecution==null?"NOT_ARMED":
                vectorBurnArmedMode=="OFF"?"DISABLED":"WAITING";
        }

        // Must run before computing the guidance reference and controller
        // command. No throttle is applied here; same-epoch authorization
        // happens after the existing attitude/rate/covariance guards.
        private bool ObserveAutomaticBurn(double ut,out string why)
        {
            why="OK";BeginVectorBurnRow(ut);
            if(burnExecution==null)return true;
            burnEngineSource.Validate();
            burnMassKg=burnEngineSource.MassKg;burnActualThrustN=burnEngineSource.ActualThrustN;
            if(!burnExecution.Observe(burnOrbitSource.Read(ut),burnMassKg,burnActualThrustN))
            {why=burnExecution.Reason;vectorBurnStatus="OBSERVATION_REJECTED";ShowBurn(burnExecution,ut);return false;}
            ObserveFiniteOrbit(ut);
            return true;
        }

        private AttitudeReference VectorBurnReference(double ut,ManeuverNodeGuidance plan)
        {
            if(vectorBurn==null)
                return new AttitudeReference(ut,plan.Goal,new V3(),new V3(),1,true);
            if(Math.Abs(burnExecution.LastUT-ut)>1e-6)
                throw new ArgumentException("Vector burn residual epoch mismatch");
            double aAvailable=Math.Min(burnExecution.Limits.MaxAcceleration,
                burnExecution.Schedule.FullThrust*burnExecution.Schedule.MaxThrottle/burnMassKg);
            vectorBurnSample=vectorBurn.Evaluate(ut,burnExecution.StartUT,burnExecution.Remaining,aAvailable,
                burnExecution.Limits.AlongTolerance,burnExecution.Phase==BurnPhase.Settling);
            vectorBurnSelected=vectorBurnArmedMode=="ACTIVE";
            vectorBurnStatus=vectorBurnSample.Frozen?"FROZEN_AT_CUTOFF":"TRACKING";
            vectorBurnDisplay=vectorBurnArmedMode+" / "+vectorBurnStatus;
            vectorBurnSteeringDisplay=vectorBurnSample.SteeringAngleDeg.ToString("F4",IC)+
                (vectorBurnSelected?"":" (candidate)");
            // No finite-difference rate or acceleration feedforward from the
            // noisy integrated translational residual. The reference rotates
            // gradually; the existing feedback loop tracks its quaternion.
            return new AttitudeReference(ut,vectorBurnSelected?vectorBurnSample.Candidate:plan.Goal,
                new V3(),new V3(),1,true);
        }

        private double BurnReferenceNoseError(ManeuverNodeGuidance plan,Q4 attitude,Q4 qRef)
        {
            V3 noseG=plan.GyroToPointing.Inverse().Rotate(new V3(0,0,1));
            return V3.AngleDeg(attitude.Unit().Rotate(noseG),qRef.Unit().Rotate(noseG));
        }
        private bool BurnReferenceAttitudeSafe(ManeuverNodeGuidance plan,ControlNavigation n)
        {
            Q4 qRef=burnExecution.Committed?reference.Attitude:plan.Goal;
            double offset=Q4.DistanceDeg(plan.Goal,qRef);
            double cone=vectorBurnSelected&&vectorBurn!=null?vectorBurn.Settings.MaxAngleRad/NavMath.RadPerDeg:0;
            // Independent original-plan envelope as well as tracking of
            // current reference. No arbitrary large turn can be authorized.
            return reference.Complete&&NavMath.Finite(offset)&&offset<=cone+1e-7&&
                BurnReferenceNoseError(plan,n.Attitude,qRef)<=burnNoseLimit&&
                Q4.DistanceDeg(n.Attitude,qRef)<=burnFullLimit&&
                plan.NoseErrorDeg(n.Attitude)<=cone+burnNoseLimit+1e-7&&
                Q4.DistanceDeg(n.Attitude,plan.Goal)<=cone+burnFullLimit+1e-7;
        }

        private void UpdateVectorBurnDiagnostics(ControlNavigation n)
        {
            if(burnExecution==null||!burnExecution.Committed)return;
            var plan=guidance as ManeuverNodeGuidance;
            if(plan==null)return;
            vectorBurnTrackingDisplay=BurnReferenceNoseError(plan,n.Attitude,reference.Attitude).ToString("F4",IC);
            nodeStatus=vectorBurnSelected?"Tracking bounded residual Δv vector":
                vectorBurnArmedMode=="SHADOW"?"Frozen burn attitude (vector shadow)":"Holding frozen burn attitude";
        }

        // Candidate remains distinct from selected target. NodeNoseError and
        // NodeFullGoalError retain their historical FROZEN-plan meanings.
        private const string VectorBurnLogHeader=",VectorBurnMode,VectorBurnStatus,VectorBurnCandidateValid,VectorBurnApplied,VectorBurnAlong_m_s,VectorBurnCrossX_m_s,VectorBurnCrossY_m_s,VectorBurnCrossZ_m_s,VectorBurnLookAhead_m_s,VectorBurnRequested_deg,VectorBurnCandidate_deg,VectorBurnRate_deg_s,VectorBurnConeLimited,VectorBurnRateLimited,VectorBurnFrozen,VectorBurnCandidateQw,VectorBurnCandidateQx,VectorBurnCandidateQy,VectorBurnCandidateQz,VectorBurnCandidateNoseX,VectorBurnCandidateNoseY,VectorBurnCandidateNoseZ,VectorBurnLiveNoseError_deg,VectorBurnLiveAttitudeError_deg,VectorBurnAppliedOffset_deg,VectorBurnMaxOffset_deg,VectorBurnEffectiveMaxRate_deg_s";
        private string VectorBurnLogCsv(ControlNavigation n,bool hasRef)
        {
            bool row=n!=null&&hasRef&&Math.Abs(n.UT-vectorBurnRowUT)<=1e-6&&burnExecution!=null;
            var v=row?vectorBurnSample:null;
            var plan=row?guidance as ManeuverNodeGuidance:null;
            bool selected=v!=null&&vectorBurnSelected;
            double z=double.NaN;
            return string.Join(",",new[]{
                Txt(string.IsNullOrEmpty(vectorBurnArmedMode)?VectorBurnMode():vectorBurnArmedMode),
                Txt(row?vectorBurnStatus:"NOT_EVALUATED"),
                v!=null?"1":"0",selected?"1":"0",
                Num(v==null?z:v.Along),VCsv(v==null?Nan3:v.Cross),
                Num(v==null?z:v.LookAhead),Num(v==null?z:v.RequestedAngleDeg),
                Num(v==null?z:v.SteeringAngleDeg),Num(v==null?z:v.SteeringRateDegS),
                v!=null&&v.ConeLimited?"1":"0",v!=null&&v.RateLimited?"1":"0",v!=null&&v.Frozen?"1":"0",
                QCsv(v==null?Nan4:v.Candidate),VCsv(v==null?Nan3:v.CommandNose),
                Num(plan==null?z:BurnReferenceNoseError(plan,n.Attitude,reference.Attitude)),
                Num(plan==null?z:Q4.DistanceDeg(n.Attitude,reference.Attitude)),
                Num(selected?v.SteeringAngleDeg:row?0:z),
                Num(vectorBurn==null?z:vectorBurn.Settings.MaxAngleRad/NavMath.RadPerDeg),
                Num(vectorBurn==null?z:vectorBurn.Settings.MaxRateRadS/NavMath.RadPerDeg)});
        }
    }
}
