using System;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField] public float nodeMaxCaptureSeconds=600f;
        [KSPField] public float nodeStartRate_deg_s=.25f;
        [KSPField] public float nodeMinReadyLeadSeconds=5f;
        [KSPField] public float nodeMinDeltaV_m_s=.1f;
        [KSPField] public float nodeEditTimeTolerance_s=.01f;
        [KSPField] public float nodeEditDeltaVTolerance_m_s=.01f;
        [KSPField] public float nodeVectorDriftTolerance_deg=.25f;
        [KSPField] public float nodeVectorMagnitudeTolerance_m_s=.5f;
        [KSPField] public float nodeVectorMagnitudeRelativeTolerance=.005f;
        [KSPField] public float nodeReadyPointing_deg=.1f;
        [KSPField] public float nodeReadyAttitude_deg=.15f;
        [KSPField] public float nodeReadyRate_deg_s=.1f;
        [KSPField] public float nodeReadyDwellSeconds=1f;
        [KSPField(guiActive=true,guiName="Node roll offset (deg)")]
        [UI_FloatRange(minValue=-180f,maxValue=180f,stepIncrement=5f)]
        public float nodeRoll_deg=0f;
        [KSPField(guiActive=true,guiName="Maneuver guidance")] public string nodeStatus="Off";
        [KSPField(guiActive=true,guiName="Node delta-v (m/s)")] public string nodeDeltaVDisplay="--";
        [KSPField(guiActive=true,guiName="Node time remaining (s)")] public string nodeEtaDisplay="--";
        [KSPField(guiActive=true,guiName="Node nose error (deg)")] public string nodeNoseDisplay="--";
        [KSPField(guiActive=true,guiName="Node goal error (deg)")] public string nodeGoalDisplay="--";
        [KSPField(guiActive=true,guiName="Node readiness")] public string nodeReadyDisplay="--";
        private double nodeReadySince=double.NaN;
        private bool nodeReady=false;
        private double nodeDiagnosticsUT=double.NaN;

        // Use stock plan data only. No vessel orientation, navball direction,
        // engine thrust direction, or stock SAS state is used as feedback.
        private interface IBurnManeuverSource : IManeuverNodeSource
        {void CheckCommitted(double ut,double plannedUT,double tolerance);}
        private sealed class KspManeuverSource : IBurnManeuverSource
        {
            private readonly Vessel craft;
            private readonly CelestialBody primary;
            private readonly ManeuverNode selected;
            public KspManeuverSource(Vessel v)
            {
                craft=v;primary=v==null?null:v.mainBody;
                if(primary==null)throw new ArgumentException("No orbital primary");
                selected=FirstNode();
            }
            private ManeuverNode FirstNode()
            {
                if(craft==null||craft.patchedConicSolver==null||
                    craft.patchedConicSolver.maneuverNodes==null||
                    craft.patchedConicSolver.maneuverNodes.Count==0)
                    throw new ArgumentException("Create a stock maneuver node first");
                // Do not skip an unexecuted past node to select a later one.
                ManeuverNode first=null;
                foreach(ManeuverNode n in craft.patchedConicSolver.maneuverNodes)
                {
                    if(n==null||!NavMath.Finite(n.UT))throw new ArgumentException("Invalid maneuver plan");
                    if(first==null||n.UT<first.UT)first=n;
                }
                return first;
            }
            private void CheckContext(double ut)
            {
                double now=Planetarium.GetUniversalTime();
                if(!NavMath.Finite(now)||!NavMath.Finite(ut)||Math.Abs(now-ut)>1e-6)
                    throw new ArgumentException("Maneuver state epoch mismatch");
                if(!HighLogic.LoadedSceneIsFlight||craft==null||craft!=FlightGlobals.ActiveVessel||
                    !craft.loaded||craft.packed||craft.LandedOrSplashed||craft.mainBody!=primary||
                    craft.orbit==null||craft.orbit.referenceBody!=primary||GalaxyCubeControl.Instance==null||
                    !NavMath.Finite(craft.altitude)||craft.altitude<0||
                    (primary.atmosphere&&craft.altitude<primary.atmosphereDepth))
                    throw new ArgumentException("Maneuver guidance requires active vacuum coast on original primary");
                if(FirstNode()!=selected)throw new ArgumentException("First maneuver node changed/deleted");
            }
            public void CheckCommitted(double ut,double plannedUT,double tolerance)
            {
                CheckContext(ut);
                if(Math.Abs(selected.UT-plannedUT)>tolerance)
                    throw new ArgumentException("Committed node epoch edited");
                // Once thrust is delivered stock can rebase its remaining node
                // vector and patch. Neither is the frozen commanded delta-v.
            }
            public ManeuverNodeState Read(double ut)
            {
                CheckContext(ut);
                // The solver can rebuild Orbit patch objects; do not rely on
                // patch object identity. Require the same body, plus the
                // pure core verifies the full planned burn and node epoch.
                if(selected.patch==null||selected.patch.referenceBody!=primary)
                    throw new ArgumentException("Node is not on the current orbital primary");
                Vector3d local=selected.DeltaV;
                // GetBurnVector returns a WORLD-space vector at the node,
                // not raw Z-up Orbit coordinates; no extra xzy swap here.
                Vector3d world=selected.GetBurnVector(selected.patch);
                Q4 worldToGalaxy=ConvertOrbitQuaternion(GalaxyCubeControl.Instance.transform.rotation).Inverse();
                V3 burn=worldToGalaxy.Rotate(new V3(world.x,world.y,world.z));
                return new ManeuverNodeState(ut,selected.UT,new V3(local.x,local.y,local.z),burn,primary.bodyName);
            }
        }
        private ControlSettings NodeControlSettings()
        {
            if(!(guidanceRateFraction>0&&guidanceRateFraction<1&&guidanceAccelerationFraction>0&&guidanceAccelerationFraction<1&&
                guidanceMinDurationSeconds>=2&&guidanceMinDurationSeconds<=600&&
                nodeStartRate_deg_s>0&&nodeStartRate_deg_s<=1&&
                nodeMinReadyLeadSeconds>=0&&nodeMinReadyLeadSeconds<=600&&
                nodeReadyPointing_deg>0&&nodeReadyPointing_deg<=5&&nodeReadyAttitude_deg>0&&nodeReadyAttitude_deg<=5&&
                nodeReadyRate_deg_s>0&&nodeReadyRate_deg_s<=1&&nodeReadyDwellSeconds>=0&&nodeReadyDwellSeconds<=30))
                throw new ArgumentException("Invalid node control settings");
            return new ControlSettings(attitudeGain,rateGain,maxSlewRate_deg_s,maxAcceleration_deg_s2,maxCommand);
        }
        private ManeuverNodeGuidance BuildNodePlan(ControlNavigation n,ControlSettings cfg,IBurnManeuverSource source=null,V3? commandedBurnGalaxy=null)
        {
            // Reserve at least the readiness dwell in addition to capture.
            return new ManeuverNodeGuidance(source??new KspManeuverSource(vessel),n.UT,n.Attitude,GetOrbitMount(),
                nodeRoll_deg*NavMath.RadPerDeg,guidanceMinDurationSeconds,nodeMaxCaptureSeconds,
                cfg.MaxRate*guidanceRateFraction,cfg.MaxAcceleration*guidanceAccelerationFraction,
                Math.Max(nodeMinReadyLeadSeconds,nodeReadyDwellSeconds),nodeMinDeltaV_m_s,
                nodeEditTimeTolerance_s,nodeEditDeltaVTolerance_m_s,nodeVectorDriftTolerance_deg,
                nodeVectorMagnitudeTolerance_m_s,nodeVectorMagnitudeRelativeTolerance,commandedBurnGalaxy);
        }
        [KSPEvent(guiActive=true,guiName="Preview maneuver node (no control)",active=true)]
        public void PreviewManeuverNode()
        {
            if(mode!=Mode.Off){nodeStatus="Disengage first";return;}
            ControlNavigation n;string why;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){nodeStatus=why;return;}
            try
            {
                var plan=BuildNodePlan(n,NodeControlSettings());
                ShowNodePlan(plan,n);
                nodeReadyDisplay="Preview only";
                nodeStatus=string.Format(IC,"Preview | capture {0:F1} s | {1}",plan.Duration,plan.Planned.Body);
                Debug.Log("[KST maneuver preview] "+nodeStatus+" | delta-v "+nodeDeltaVDisplay+
                    " | ETA "+nodeEtaDisplay+" | nose "+nodeNoseDisplay+" deg | goal "+nodeGoalDisplay+
                    " deg | goal q "+QText(plan.Goal));
            }
            catch(Exception ex){ClearNodeDiagnostics("Preview refused: "+ex.Message);}
        }
        [KSPEvent(guiActive=true,guiName="Engage maneuver node guidance",active=true)]
        public void EngageManeuverNode()
        {
            if(MissionOwnsSequence){nodeStatus="Abort mission first";return;}
            if(mode!=Mode.Off){nodeStatus="Disengage first";return;}
            ControlNavigation n;string why;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){ClearNodeDiagnostics(why);Stop(why);return;}
            if(!CalibrationCurrent()||effectiveness==null){ClearNodeDiagnostics("Wheel calibration required");Stop("Wheel calibration required");return;}
            try
            {
                var cfg=NodeControlSettings();
                if(Math.Sqrt(n.Rate.Norm2)>nodeStartRate_deg_s*NavMath.RadPerDeg)
                    throw new ArgumentException("Despin before node capture");
                accelerationHistory.Clear();
                if(!PreparePrediction(n,true,out why)){ClearNodeDiagnostics(why);Stop(why);return;}
                var next=BuildNodePlan(n,cfg);
                AttitudeReference r=next.Evaluate(n.UT);r.Validate(n.UT,cfg);
                if(!RateErrorOk(n,r.Attitude,out why)){ClearNodeDiagnostics(why);Stop(why);return;}
                guidance=next;guideGoal=next.Goal;guidanceFeedforward=guidanceFeedforwardEnabled;
                reference=r;referenceValid=true;target=r.Attitude;tuning=cfg;
                nodeReady=false;nodeReadySince=double.NaN;
                targetDisplay=QText(target);UpdateGuidanceDisplay();UpdateNodeDiagnostics(n);
                CaptureSession(n);lastTargetUT=n.UT;mode=Mode.Hold;
                ratePredictionDisplay=RatePredictionMode()+" / waiting";
                controllerStatus="Capturing maneuver node";Subscribe();
                WriteSafe("TARGET",n,null,new V3(),"New maneuver node guidance (coast only)");
            }
            catch(Exception ex){Stop("Maneuver guidance: "+ex.Message);ClearNodeDiagnostics("Refused: "+ex.Message);}
        }
        private void ShowNodePlan(ManeuverNodeGuidance plan,ControlNavigation n)
        {
            nodeDeltaVDisplay=plan.Planned.Magnitude.ToString("F2",IC);
            nodeEtaDisplay=(plan.Planned.NodeUT-n.UT).ToString("F1",IC);
            nodeNoseDisplay=plan.NoseErrorDeg(n.Attitude).ToString("F4",IC);
            nodeGoalDisplay=Q4.DistanceDeg(n.Attitude,plan.Goal).ToString("F4",IC);
        }
        private void UpdateNodeDiagnostics(ControlNavigation n)
        {
            var plan=guidance as ManeuverNodeGuidance;
            if(plan==null)return;
            ShowNodePlan(plan,n);
            bool settled=reference.Complete&&plan.NoseErrorDeg(n.Attitude)<=nodeReadyPointing_deg&&
                Q4.DistanceDeg(n.Attitude,plan.Goal)<=nodeReadyAttitude_deg&&
                Math.Sqrt(n.Rate.Norm2)<=nodeReadyRate_deg_s*NavMath.RadPerDeg;
            if(!settled){nodeReadySince=double.NaN;nodeReady=false;}
            else
            {
                if(double.IsNaN(nodeReadySince))nodeReadySince=n.UT;
                nodeReady=n.UT-nodeReadySince>=nodeReadyDwellSeconds;
            }
            nodeDiagnosticsUT=n.UT;
            nodeStatus=reference.Complete?"Holding planned inertial burn vector":"Capturing maneuver node";
            nodeReadyDisplay=nodeReady?(burnExecution!=null?"Aligned (burn armed)":"Aligned (coast only)"):reference.Complete?"Settling":"Slewing";
            if(burnExecution!=null&&burnExecution.Committed)
            {nodeStatus="Holding frozen burn attitude";nodeReadyDisplay=burnExecution.Phase.ToString();}
        }
        private void ClearNodeDiagnostics(string reason)
        {
            nodeReady=false;nodeReadySince=nodeDiagnosticsUT=double.NaN;
            nodeStatus=reason;nodeDeltaVDisplay=nodeEtaDisplay=nodeNoseDisplay=nodeGoalDisplay=nodeReadyDisplay="--";
        }

        // Log the frozen plan, not an independently sampled truth state.
        private const string NodeLogHeader=",NodeBody,NodeUT_s,NodeETA_s,NodeDeltaV_m_s,NodeLocalDVX_m_s,NodeLocalDVY_m_s,NodeLocalDVZ_m_s,NodeBurnX_galaxy_m_s,NodeBurnY_galaxy_m_s,NodeBurnZ_galaxy_m_s,NodeMountQw,NodeMountQx,NodeMountQy,NodeMountQz,NodeRoll_deg,NodeNoseError_deg,NodeFullGoalError_deg,NodeRate_deg_s,NodeReady,NodeDirectionDrift_deg,NodeMagnitudeDrift_m_s";
        private string NodeLogCsv(ControlNavigation n,bool hasRef)
        {
            var plan=hasRef?guidance as ManeuverNodeGuidance:null;
            if(plan==null||n==null||((burnExecution==null||!burnExecution.Committed)&&Math.Abs(n.UT-plan.LastState.UT)>1e-6))
                return Txt("")+","+string.Join(",",new[]{ "NaN","NaN","NaN",VCsv(Nan3),VCsv(Nan3),
                    QCsv(Nan4),"NaN","NaN","NaN","NaN","0","NaN","NaN" });
            var p=plan.Planned;
            return string.Join(",",new[]{Txt(p.Body),Num(p.NodeUT),Num(p.NodeUT-n.UT),Num(p.Magnitude),
                VCsv(p.DeltaV),VCsv(p.BurnGalaxy),QCsv(plan.GyroToPointing),Num(plan.RollRad/NavMath.RadPerDeg),
                Num(plan.NoseErrorDeg(n.Attitude)),Num(Q4.DistanceDeg(n.Attitude,plan.Goal)),
                Num(Math.Sqrt(n.Rate.Norm2)/NavMath.RadPerDeg),
                nodeReady&&Math.Abs(nodeDiagnosticsUT-n.UT)<=1e-6?"1":"0",
                Num(burnExecution!=null&&burnExecution.Committed?double.NaN:plan.LastDirectionDriftDeg),
                Num(burnExecution!=null&&burnExecution.Committed?double.NaN:plan.LastMagnitudeDriftMS)});
        }
    }
}
