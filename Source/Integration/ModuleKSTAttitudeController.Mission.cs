using System;
using System.IO;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField(guiActive=true,isPersistant=true,guiName="Mission automatic rails warp")]
        [UI_Toggle(enabledText="Enabled",disabledText="1x only")]
        public bool missionAutoWarp=true;
        [KSPField(guiActive=true,isPersistant=true,guiName="Mission max warp multiplier")]
        [UI_FloatRange(minValue=5f,maxValue=100f,stepIncrement=5f)]
        public float missionMaxWarp=50;
        [KSPField(guiActive=true,isPersistant=true,guiName="Mission DV budget (m/s)")]
        [UI_FloatRange(minValue=25f,maxValue=2000f,stepIncrement=25f)]
        public float missionMaxDV_m_s=500;
        [KSPField(guiActive=true,isPersistant=true,guiName="Mission propellant budget (kg)")]
        [UI_FloatRange(minValue=5f,maxValue=2000f,stepIncrement=5f)]
        public float missionMaxPropellant_kg=200;
        [KSPField] public float missionMaxDuration_s=172800;
        [KSPField] public int missionMaxLegs=6;
        [KSPField] public int missionMaxPlans=20;
        [KSPField] public float missionReacquireTimeout_s=90;
        [KSPField] public float missionStableNavigation_s=2;
        [KSPField] public float missionMaxOpticalAge_s=5;
        [KSPField] public int missionMinFreshFixes=2;
        [KSPField] public float missionWarpMargin_s=20;
        [KSPField] public float missionMinCoastToWarp_s=60;
        [KSPField] public float missionCoastOrbitTolerance_m=10;
        [KSPField] public float missionBudgetReserve_m_s=.5f;
        [KSPField] public bool missionLogEnabled=true;
        [KSPField(guiActive=true,guiName="Mission state")] public string missionStatus="Idle";
        [KSPField(guiActive=true,guiName="Mission legs verified / started")] public string missionLegDisplay="--";
        [KSPField(guiActive=true,guiName="Mission DV used / limit (m/s)")] public string missionDVDisplay="--";
        [KSPField(guiActive=true,guiName="Mission mass used / limit (kg)")] public string missionMassDisplay="--";
        [KSPField(guiActive=true,guiName="Mission next event ETA (s)")] public string missionETADisplay="--";
        [KSPField(guiActive=true,guiName="Mission optical reacquisition")] public string missionNavDisplay="--";

        private OrbitMission mission;
        private MissionNavigationGate missionGate;
        private Vessel missionCraft;
        private CelestialBody missionPrimary;
        private ModuleKSTAttitudeComputer missionComputer;
        private KspEngineSource missionEngine;
        private OrbitalState missionAnchor;
        private double missionAnchorMass,missionLastUT=double.NaN,missionLastLogUT=double.NaN;
        private int missionStage,missionPartCount,missionWarpIndex;
        private bool missionOwnsWarp,missionWarpConfirmed;
        private double missionReturnWall,missionWarpCommandWall;
        private string missionSignature="",missionId="";
        private StreamWriter missionLog;
        private bool missionLogFailed;
        private OrbitMissionPhase? missionLastPhase;
        private bool MissionOwnsSequence {get{return mission!=null&&mission.Active;}}
        // A packed vessel has no valid gyro/control sample. Preserve the wheel
        // survey identity while the mission intentionally waits for unpacking;
        // recheck the actual reference and computer before the next arm.
        private bool MissionAllowPackedCalibration()
        {
            return mission!=null&&vessel!=null&&vessel==missionCraft&&vessel==FlightGlobals.ActiveVessel&&vessel.packed&&
                (mission.Phase==OrbitMissionPhase.Coasting||mission.Phase==OrbitMissionPhase.Returning||mission.Phase==OrbitMissionPhase.Suspended);
        }
        private string MissionSignature()
        {
            // Freeze user inputs relevant to this mission, including both
            // "preserve" switches. The actual preserve values are in Goal.
            return string.Join("|",new[]{autoUseApsisTarget.ToString(),autoUseInclination.ToString(),
                Num(autoTargetPe_km),Num(autoTargetAp_km),Num(autoTargetInclination_deg),
                Num(autoApsisTolerance_m),Num(autoInclinationTolerance_deg),Num(autoPlanHorizon_s),Num(autoPlanMaxDV_m_s),Num(autoExtraLead_s),
                orbitalSurveyIdentity,orbitalSurveyQuaternion,orbitalUseConfiguredMount.ToString(),
                Num(orbitalMountW),Num(orbitalMountX),Num(orbitalMountY),Num(orbitalMountZ),Num(orbitalSurveyVerifyTolerance_deg),
                missionAutoWarp.ToString(),Num(missionMaxWarp),Num(missionMaxDV_m_s),Num(missionMaxPropellant_kg),
                Num(missionMaxDuration_s),Num(missionMaxLegs),Num(missionMaxPlans),Num(missionReacquireTimeout_s),
                Num(missionStableNavigation_s),Num(missionMaxOpticalAge_s),Num(missionMinFreshFixes),Num(missionWarpMargin_s),
                Num(missionMinCoastToWarp_s),Num(missionCoastOrbitTolerance_m),Num(missionBudgetReserve_m_s),
                FiniteOrbitMode(),VectorBurnMode(),finiteOrbitOnlineEnabled.ToString(),Num(finiteOrbitMinClearance_m),
                Num(finiteOrbitPlanMaxCorrection_m_s),Num(finiteOrbitPlanMaxCorrectionFraction),Num(finiteOrbitPlanMaxAngle_deg),
                Num(finiteOrbitMaxIgnitionOffset_s),Num(finiteOrbitSuccessError_m_s),Num(finiteOrbitUpdateSeconds),
                Num(finiteOrbitOnlineMaxCorrection_m_s),Num(finiteOrbitOnlineMaxStep_m_s),Num(finiteOrbitOnlineMinRemaining_m_s),
                Num(finiteOrbitMinImprovement_m_s),Num(burnMaxThrottle),Num(burnMaxDurationSeconds),Num(burnMaxAcceleration_m_s2),
                Num(burnAlongTolerance_m_s),Num(burnVectorTolerance_m_s),Num(burnTaperSeconds),Num(burnIgnitionToleranceSeconds),
                Num(burnSettleSeconds),Num(burnNoProgressSeconds),Num(burnPositionTolerance_m),Num(burnCoastAccelerationTolerance_m_s2),
                Num(burnCrossTrackFloor_m_s),Num(burnCrossTrackFraction),Num(burnMountTolerance_deg),
                Num(burnAbortNoseError_deg),Num(burnAbortFullError_deg),Num(burnAbortRate_deg_s),
                Num(nodeRoll_deg),Num(nodeMaxCaptureSeconds),Num(nodeMinReadyLeadSeconds),Num(nodeReadyDwellSeconds),
                Num(nodeMinDeltaV_m_s),Num(nodeStartRate_deg_s),Num(nodeReadyPointing_deg),Num(nodeReadyAttitude_deg),Num(nodeReadyRate_deg_s),
                Num(maxSlewRate_deg_s),Num(maxAcceleration_deg_s2),Num(guidanceRateFraction),Num(guidanceAccelerationFraction),
                Num(guidanceMinDurationSeconds),Num(attitudeGain),Num(rateGain),Num(maxCommand),
                Num(maxPredicted3Sigma_arcsec),Num(maxMeasuredRate_deg_s),Num(maxControlExtrapolationSeconds)});
        }
        private void MissionValidateSettings()
        {
            if(!(missionMaxWarp>=5&&missionMaxWarp<=100&&missionWarpMargin_s>=5&&missionWarpMargin_s<=180&&
                missionMinCoastToWarp_s>=10&&missionMinCoastToWarp_s<=600&&
                missionCoastOrbitTolerance_m>=1&&missionCoastOrbitTolerance_m<=1000&&
                missionBudgetReserve_m_s>=.1&&missionBudgetReserve_m_s<=10))
                throw new ArgumentException("Invalid mission warp, coast, or reserve settings");
            // Constructing the gate validates the remaining navigation settings.
            NewMissionGate(Planetarium.GetUniversalTime());
            if(FiniteOrbitMode()!="ACTIVE"||VectorBurnMode()!="ACTIVE")
                throw new ArgumentException("Mission requires ACTIVE finite orbit and vector burn modes");
        }
        private MissionNavigationGate NewMissionGate(double ut)
        {return new MissionNavigationGate(ut,missionReacquireTimeout_s,missionStableNavigation_s,missionMaxOpticalAge_s,missionMinFreshFixes);}
        private bool MissionPhysicsReady()
        {return vessel!=null&&!vessel.packed&&TimeWarp.CurrentRateIndex==0&&Math.Abs(TimeWarp.CurrentRate-1f)<=.001f;}
        private bool MissionNav(out ControlNavigation n,out string why)
        {
            n=null;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why))return false;
            if(computer!=missionComputer||!CalibrationCurrent()||effectiveness==null)
            {why="Wheel calibration / computer identity changed";return false;}
            if(!NavMath.Finite(n.Rate)||Math.Sqrt(n.Rate.Norm2)>nodeStartRate_deg_s*NavMath.RadPerDeg)
            {why="Gyro rate above maneuver capture limit";return false;}
            why="OK";return true;
        }

        [KSPEvent(guiActive=true,guiName="START autonomous orbital mission",active=true)]
        public void StartOrbitMission()
        {
            if(mode!=Mode.Off||MissionOwnsSequence||(mission!=null&&mission.Phase==OrbitMissionPhase.Suspended))
            {missionStatus="Disengage or abort/resume existing mission first";return;}
            try
            {
                MissionValidateSettings();
                ControlNavigation n;string why;
                if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why))throw new ArgumentException(why);
                if(!MissionPhysicsReady()||!ThrottleZero()||!CalibrationCurrent()||effectiveness==null)
                    throw new ArgumentException("Need 1x physics, zero throttle and calibrated wheels");
                if(n.UT-n.LastOpticalUT>missionMaxOpticalAge_s||!NavMath.Finite(n.LastOpticalUT)||
                    Math.Sqrt(n.Rate.Norm2)>nodeStartRate_deg_s*NavMath.RadPerDeg)
                    throw new ArgumentException("Need fresh optical navigation and low gyro rate");
                GetOrbitMount(); // validate before any mission coast or warp
                missionEngine=new KspEngineSource(vessel,burnMountTolerance_deg);
                missionAnchor=new KspOrbitSource(vessel).Read(n.UT);missionAnchorMass=missionEngine.MassKg;
                var plan=BuildAutonomous(n,NodeControlSettings(),null,missionMaxDV_m_s,missionMaxDuration_s);
                mission=new OrbitMission(plan.Goal,n.UT,missionMaxDuration_s,missionMaxDV_m_s,missionMaxPropellant_kg,missionMaxLegs,missionMaxPlans);
                missionCraft=vessel;missionPrimary=vessel.mainBody;missionComputer=computer;
                missionStage=vessel.currentStage;missionPartCount=vessel.parts.Count;missionSignature=MissionSignature();
                missionLastUT=n.UT;missionGate=null;missionOwnsWarp=false;missionWarpIndex=0;
                missionId=DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",IC)+"_"+GetInstanceID();
                OpenMissionLog();MissionReport("START",true);
                MissionContext(n.UT,false);
                MissionAcceptPlan(plan,n);
            }
            catch(Exception ex)
            {
                if(MissionOwnsSequence)MissionFail("Start refused: "+ex.Message,false);
                else missionStatus="Start refused: "+ex.Message;
            }
        }

        [KSPEvent(guiActive=true,guiName="ABORT autonomous orbital mission",active=true)]
        public void AbortOrbitMission()
        {
            if(mission==null||(!mission.Active&&mission.Phase!=OrbitMissionPhase.Suspended))return;
            MissionFail("Pilot mission abort",false);
        }
        [KSPAction("Abort KST orbital mission")]
        public void AbortOrbitMissionAction(KSPActionParam p){AbortOrbitMission();}
        [KSPEvent(guiActive=true,guiName="Suspend orbital mission (coast only)",active=true)]
        public void SuspendOrbitMission()
        {
            if(!MissionOwnsSequence)return;
            if(mission.LegOpen||burnExecution!=null){MissionFail("Pilot interrupted an armed burn",false);return;}
            MissionFail("Pilot suspended unpowered mission",true);
        }
        [KSPEvent(guiActive=true,guiName="Resume suspended orbital mission",active=true)]
        public void ResumeOrbitMission()
        {
            if(mission==null||mission.Phase!=OrbitMissionPhase.Suspended)return;
            try
            {
                if(mode!=Mode.Off||!MissionPhysicsReady())throw new ArgumentException("Return to 1x physics first");
                MissionContext(Planetarium.GetUniversalTime(),false);
                if(!ThrottleZero())throw new ArgumentException("Set throttle to zero");
                string why;if(!Resolve(out why)||!CalibrationCurrent()||effectiveness==null||computer!=missionComputer)
                    throw new ArgumentException("Original wheel calibration / computer required");
                missionEngine.Validate();MissionCheckCoastAnchor(new KspOrbitSource(vessel).Read(Planetarium.GetUniversalTime()));
                mission.Resume();missionGate=NewMissionGate(Planetarium.GetUniversalTime());
                MissionReport("RESUME",true);
            }
            catch(Exception ex){missionStatus="Resume refused: "+ex.Message;}
        }

        private void MissionContext(double now,bool executing)
        {
            mission.CheckTime(now);
            if(NavMath.Finite(missionLastUT)&&now<missionLastUT-1e-6)throw new ArgumentException("Mission UT moved backwards");
            missionLastUT=now;
            if(!HighLogic.LoadedSceneIsFlight||vessel==null||vessel!=missionCraft||vessel!=FlightGlobals.ActiveVessel||
                !vessel.loaded||vessel.mainBody!=missionPrimary||vessel.orbit==null||
                vessel.orbit.referenceBody!=missionPrimary||vessel.LandedOrSplashed||vessel.currentStage!=missionStage||
                vessel.parts.Count!=missionPartCount)
                throw new ArgumentException("Mission vessel, stage or orbital primary changed");
            if(missionSignature!=MissionSignature())throw new ArgumentException("Frozen mission settings edited");
            RequireNoStockNodes(vessel);
            if(vessel.ActionGroups[KSPActionGroup.SAS]||vessel.ActionGroups[KSPActionGroup.RCS])
                throw new ArgumentException("SAS / RCS enabled during mission");
            if(!executing)
            {
                // Same-primary radial corridor check works even while packed:
                // use raw orbit coordinates only for rotation-invariant radii.
                var o=vessel.orbit;var r=o.getRelativePositionAtUT(now);var v=o.getOrbitalVelocityAtUT(now);
                var raw=new OrbitalState(now,new V3(r.x,r.y,r.z),new V3(v.x,v.y,v.z),
                    missionPrimary.gravParameter,missionPrimary.bodyName);
                if(!mission.Goal.Elements(raw).Safe(mission.Goal.MinR,mission.Goal.MaxR))
                    throw new ArgumentException("Coast orbit outside safe radial corridor");
                // Conservative refusal for an upcoming SOI transition; planning
                // and warp are only valid on the original primary.
                if(o.nextPatch!=null&&o.nextPatch.activePatch&&o.nextPatch.referenceBody!=null&&
                    o.nextPatch.referenceBody!=missionPrimary)
                    throw new ArgumentException("Predicted primary transition; mission requires same-primary coast");
                if(MissionPhysicsReady())
                {
                    if(!ThrottleZero()||!vessel.IsControllable)throw new ArgumentException("Unpowered controllable coast required");
                    var pilot=FlightInputHandler.state;
                    if(pilot==null||Math.Abs(pilot.pitch)>manualOverrideThreshold||Math.Abs(pilot.yaw)>manualOverrideThreshold||
                        Math.Abs(pilot.roll)>manualOverrideThreshold)throw new ArgumentException("Pilot / conflicting rotation input during coast");
                }
            }
        }

        private void MissionCheckCoastAnchor(OrbitalState now)
        {
            var a=mission.Goal.Elements(missionAnchor);var b=mission.Goal.Elements(now);
            if(!b.Safe(mission.Goal.MinR,mission.Goal.MaxR)||
                Math.Abs(b.Periapsis-a.Periapsis)>missionCoastOrbitTolerance_m||
                Math.Abs(b.Apoapsis-a.Apoapsis)>missionCoastOrbitTolerance_m||
                V3.AngleDeg(a.H,b.H)>.01||
                Math.Sqrt((a.E-b.E).Norm2)*a.SemiMajor>missionCoastOrbitTolerance_m||
                Math.Abs(missionEngine.MassKg-missionAnchorMass)>Math.Max(.05,missionAnchorMass*.0001))
                throw new ArgumentException("Unplanned change in coast orbit or vessel mass");
        }

        private double MissionCorrectionReserve(double dv)
        {
            return Math.Min(finiteOrbitPlanMaxCorrection_m_s,finiteOrbitPlanMaxCorrectionFraction*dv)+
                (finiteOrbitOnlineEnabled?Math.Min(finiteOrbitOnlineMaxCorrection_m_s,.05*dv):0)+missionBudgetReserve_m_s;
        }
        private double MissionReservedDV(AutoOrbitPlan plan,BurnSchedule actualFirst=null)
        {
            double total=0;
            for(int i=0;i<plan.Legs.Length;i++)
            {
                double d=plan.Legs[i].Schedule.DeltaV;
                total+=i==0&&actualFirst!=null?actualFirst.DeltaV+
                    (finiteOrbitOnlineEnabled?Math.Min(finiteOrbitOnlineMaxCorrection_m_s,.05*actualFirst.DeltaV):0)+missionBudgetReserve_m_s:
                    d+MissionCorrectionReserve(d);
            }
            return total;
        }
        private double MissionReservedKg(double dv,double mass)
        {return mass*(1-Math.Exp(-dv/(BurnSchedule.G0*missionEngine.Isp)));}

        private void MissionAcceptPlan(AutoSession s,ControlNavigation n)
        {
            double dv=MissionReservedDV(s.Plan),kg=MissionReservedKg(dv,missionEngine.MassKg);
            double wake=s.Plan.Legs.Length==0?n.UT:s.Plan.Legs[0].Schedule.IgnitionUT-s.PlanningLead-
                missionReacquireTimeout_s-missionWarpMargin_s;
            mission.AcceptPlan(s.Plan,new KspOrbitSource(vessel).Read(n.UT),wake,dv,kg);
            ShowAutonomous(s,n.UT);LogAutoPreview(s,n.UT);MissionReport("PLAN",true);
            if(mission.Phase==OrbitMissionPhase.Complete){CloseMissionLog();return;}
            double eta=mission.NextNodeUT-n.UT;
            // Do not waste time warping for a near-term arm. Reserve a full
            // reacquisition window and worst-case actual capture before ignition.
            if(wake-n.UT>=missionMinCoastToWarp_s||eta>1800)
            {
                if(wake<=n.UT||s.PlanningLead+missionReacquireTimeout_s+missionWarpMargin_s>=1800)
                    throw new ArgumentException("No safe coast-to-arm window within finite prediction horizon");
                mission.Coast();missionGate=null;missionWarpIndex=0;missionOwnsWarp=false;missionWarpConfirmed=false;
                MissionReport("COAST",true);return;
            }
            // Still require the original exact lead and finite forecast at arm.
            ArmBurnCore(true,s);
            if(!mission.LegOpen||burnExecution==null||mode!=Mode.Hold)
            {
                if(mission.Active)MissionFail("Leg arm refused: "+burnStatus,false);
            }
        }
        private void MissionBeginBurn(AutoSession s,BurnExecution e)
        {
            if(!MissionOwnsSequence||mission.Phase!=OrbitMissionPhase.Arming||s.Goal!=mission.Goal||
                !MissionPhysicsReady()||missionOwnsWarp||missionWarpIndex!=0)
                throw new ArgumentException("Mission has not authorized this burn at 1x");
            mission.CheckTime(e.LastUT);
            if(e.Schedule.IgnitionUT+e.Schedule.EstimatedDuration+e.Limits.SettleSeconds>mission.DeadlineUT)
                throw new ArgumentException("Finite burn would exceed mission deadline");
            double dv=MissionReservedDV(s.Plan,e.Schedule)+e.Limits.MaxAcceleration*.15;
            mission.BeginLeg(dv,MissionReservedKg(dv,e.Schedule.InitialMass));
            missionGate=null;MissionReport("ARM",true);
        }

        // Called immediately before the existing burn authorizer. While on a
        // mission, include conservative one-control-gap consumption in the
        // budget check; the original burn controller still computes throttle.
        private void MissionCheckBurnBudget()
        {
            if(mission==null||!mission.LegOpen)return;
            MissionContext(Planetarium.GetUniversalTime(),true);
            if(!MissionPhysicsReady())throw new ArgumentException("Warp during armed mission burn");
            var b=burnExecution;
            if(b==null)throw new ArgumentException("Mission executor disappeared");
            mission.ObserveLeg(Math.Max(b.DeliveredPathMS,b.EngineImpulse),Math.Max(0,b.Schedule.InitialMass-burnMassKg));
            if(!b.Terminal)
            {
                double maxThrust=b.Schedule.FullThrust*b.Schedule.MaxThrottle;
                double dm=maxThrust/(BurnSchedule.G0*b.Schedule.Isp)*.15;
                double dv=Math.Min(b.Limits.MaxAcceleration,maxThrust/Math.Max(1,burnMassKg-dm))*.15;
                mission.CheckBudget(dv,dm);
            }
        }

        private void MissionOnControllerStop(string reason)
        {
            if(mission==null||!mission.Active)return;
            // Called by Stop AFTER FinishBurn zeroes throttle and updates
            // finite/autonomous verification, BEFORE the leg object is cleared.
            try
            {
                if(mission.LegOpen)
                {
                    var b=burnExecution;
                    bool verified=b!=null&&b.Phase==BurnPhase.Complete&&autonomousOrbit!=null&&autonomousOrbit.LegVerified&&
                        finiteOrbit!=null&&finiteOrbit.TargetAchieved;
                    if(b!=null)mission.ObserveLeg(Math.Max(b.DeliveredPathMS,b.EngineImpulse),Math.Max(0,b.Schedule.InitialMass-burnMassKg));
                    bool met=verified&&mission.Goal.Met(b.ObservedState);
                    mission.FinishLeg(verified,met,verified,verified?"Leg complete; budget status checked":reason);
                    if(verified){missionAnchor=b.ObservedState;missionAnchorMass=burnMassKg;}
                    missionGate=null;MissionReport("LEG_END",true);
                }
                else {StopMissionWarp();mission.Abort(reason);MissionReport("ABORT",true);}
            }
            catch(Exception ex)
            {
                // Always fail closed: no later leg is authorized after a reporting error.
                if(mission.LegOpen)mission.FinishLeg(false,false,false,"Unverified leg accounting: "+ex.Message);
                if(mission.Active)mission.Abort("Mission stop error: "+ex.Message);
                MissionReport("STOP_ERROR",true);
            }
            finally{if(!mission.Active&&mission.Phase!=OrbitMissionPhase.Suspended)CloseMissionLog();}
        }

        // Only disarmed, unpowered coast owns warp. Explicit bounded rates
        // instead of WarpTo, so there is no uncapped stock auto-warp command.
        private void StopMissionWarp()
        {
            if(!missionOwnsWarp)return;
            // Cancel only the warp session initiated by this mission.
            if(TimeWarp.fetch!=null){TimeWarp.fetch.CancelAutoWarp();TimeWarp.SetRate(0,true);}
            missionWarpIndex=0;missionOwnsWarp=false;missionWarpConfirmed=false;
        }
        private void MissionReturnToPhysics()
        {
            StopMissionWarp();mission.ReturnToPhysics();missionReturnWall=Time.realtimeSinceStartup;
            missionGate=null;MissionReport("RETURN_1X",true);
        }
        private void MissionCoast(double now)
        {
            if(mode!=Mode.Off||burnExecution!=null||subscribed!=null)
                throw new ArgumentException("Control still attached during coast");
            if(now>mission.WakeUT+missionWarpMargin_s)
                throw new ArgumentException("Coast wake overshot; explicit resume required");
            double remaining=mission.WakeUT-now;
            if(!missionOwnsWarp&&(!MissionPhysicsReady()||TimeWarp.CurrentRateIndex!=0))
                throw new ArgumentException("External warp detected");
            if(missionOwnsWarp)
            {
                if(TimeWarp.WarpMode!=TimeWarp.Modes.HIGH||TimeWarp.CurrentRate>missionMaxWarp+.05)
                    throw new ArgumentException("Warp mode/rate changed");
                if(TimeWarp.CurrentRateIndex!=missionWarpIndex)
                {
                    if(remaining<=0){MissionReturnToPhysics();return;}
                    if(missionWarpConfirmed)throw new ArgumentException("Warp changed by pilot/game");
                    if(Time.realtimeSinceStartup-missionWarpCommandWall<=2)return;
                    // Stock may clamp a requested rate at low altitude. Only
                    // accept a positive LOWER index before confirmation, and
                    // never raise it again in this coast. 0 means stop/refusal.
                    int actual=TimeWarp.CurrentRateIndex;
                    if(actual<=0||actual>missionWarpIndex)throw new ArgumentException("Warp command not accepted");
                    missionWarpIndex=actual;missionWarpConfirmed=true;MissionReport("WARP_CLAMPED",true);
                }
                else missionWarpConfirmed=true;
            }
            if(!missionOwnsWarp&&MissionPhysicsReady())
            {
                missionEngine.Validate();
                if(Math.Abs(missionEngine.ActualThrustN)>Math.Max(1,missionEngine.FullThrust*.001))
                    throw new ArgumentException("Unexpected thrust in coast");
                MissionCheckCoastAnchor(new KspOrbitSource(vessel).Read(now));
            }
            if(remaining<=0){MissionReturnToPhysics();return;}
            if(!missionAutoWarp)return; // automatic sequencing at 1x, not manual warp
            if(!missionOwnsWarp&&remaining<missionMinCoastToWarp_s)return;
            if(TimeWarp.fetch==null||TimeWarp.WarpMode!=TimeWarp.Modes.HIGH)
                throw new ArgumentException("Select normal (on-rails) time warp at 1x");
            int next=MissionWarpPolicy.RateIndex(TimeWarp.fetch.warpRates,missionMaxWarp,remaining);
            // Leave the warp session before the final approach; wait in normal
            // physics until wake. This avoids chatter at the rate boundary.
            if(next==0&&missionOwnsWarp){MissionReturnToPhysics();return;}
            if(next==0)return;
            if(!missionOwnsWarp||next<missionWarpIndex)
            {
                if(!missionOwnsWarp)
                {
                    // No pending Warp Here command is allowed to accelerate
                    // beyond this controller's selected rate.
                    TimeWarp.fetch.CancelAutoWarp();missionOwnsWarp=true;
                }
                missionWarpIndex=next;missionWarpConfirmed=false;missionWarpCommandWall=Time.realtimeSinceStartup;
                TimeWarp.SetRate(next,true);MissionReport("WARP_RATE",true);
            }
        }

        private void MissionTick()
        {
            if(!MissionOwnsSequence)return;
            try
            {
                double now=Planetarium.GetUniversalTime();bool executing=mission.Phase==OrbitMissionPhase.Executing;
                MissionContext(now,executing);
                if(!executing&&BurnThrottleKeys()){MissionFail("Pilot throttle override during coast",false);return;}
                if(executing)
                {
                    if(!mission.LegOpen||burnExecution==null||mode!=Mode.Hold||!MissionPhysicsReady())
                        throw new ArgumentException("Armed mission executor / physics context changed");
                }
                else if(mode!=Mode.Off||burnExecution!=null||subscribed!=null)
                    throw new ArgumentException("Conflicting attitude or throttle controller");
                else if(mission.Phase==OrbitMissionPhase.Coasting)MissionCoast(now);
                else if(mission.Phase==OrbitMissionPhase.Returning)
                {
                    if(now>mission.WakeUT+missionWarpMargin_s||Time.realtimeSinceStartup-missionReturnWall>15)
                        throw new ArgumentException("Return to physics timed out / wake overshot");
                    if(MissionPhysicsReady())
                    {
                        mission.Reacquire("Physics restored; awaiting new optical fixes");
                        missionGate=NewMissionGate(now);MissionReport("REACQUIRE",true);
                    }
                }
                else if(mission.Phase==OrbitMissionPhase.Reacquiring)
                {
                    if(!MissionPhysicsReady())throw new ArgumentException("External warp during reacquisition");
                    missionEngine.Validate();
                    if(Math.Abs(missionEngine.ActualThrustN)>Math.Max(1,missionEngine.FullThrust*.001))
                        throw new ArgumentException("Unexpected engine thrust during reacquisition");
                    MissionCheckCoastAnchor(new KspOrbitSource(vessel).Read(now));
                    if(missionGate==null)missionGate=NewMissionGate(now);
                    if(missionGate.Expired(now)){MissionFail("Optical/gyro reacquisition timeout",true);return;}
                    ControlNavigation n;string why;
                    bool valid=MissionNav(out n,out why);
                    bool ready=missionGate.Observe(now,valid?n.LastOpticalUT:double.NaN,
                        valid?n.ComputerSession:0,valid?n.SensorEpoch:0,valid?n.FilterResetSerial:0,valid);
                    missionNavDisplay=missionGate.Fixes+"/"+missionMinFreshFixes+" fresh optical fixes | "+(valid?"valid":why);
                    if(ready)
                    {
                        mission.Replan();
                        // If the final measured orbit already meets its frozen
                        // goal, no additional maneuver (or budget) is needed.
                        var s=BuildAutonomous(n,NodeControlSettings(),mission.Goal,
                            Math.Max(.001,mission.RemainingDV),mission.DeadlineUT-n.UT);
                        MissionAcceptPlan(s,n);
                    }
                }
                MissionReport("SAMPLE",false);
            }
            catch(Exception ex){MissionFail(ex.Message,!mission.LegOpen&&mission.Phase!=OrbitMissionPhase.Arming);}
        }

        private void MissionFail(string why,bool suspend)
        {
            if(mission==null)return;
            if(mission.LegOpen||burnExecution!=null&&mission.Active)
            {
                Stop("Mission: "+why);return; // throttle zero first; leg is never retried automatically
            }
            try{StopMissionWarp();}
            catch(Exception ex){why+="; warp stop failed: "+ex.Message;suspend=false;}
            if(suspend)mission.Suspend(why);else mission.Abort(why);
            missionGate=null;MissionReport(suspend?"SUSPEND":"ABORT",true);
            if(!suspend)CloseMissionLog();
        }
        private void MissionShutdown()
        {
            try{StopMissionWarp();}catch(Exception ex){Debug.LogWarning("[KST mission] warp stop: "+ex.Message);}
            if(mission!=null&&mission.Active&&!mission.LegOpen)mission.Abort("Controller unloaded");
            CloseMissionLog();
        }

        private void OpenMissionLog()
        {
            CloseMissionLog();missionLogFailed=false;missionLastLogUT=double.NaN;missionLastPhase=null;
            if(!missionLogEnabled)return;
            try
            {
                string dir=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");
                Directory.CreateDirectory(dir);
                missionLog=new StreamWriter(Path.Combine(dir,"KST_"+missionId+".mission.csv"));
                missionLog.WriteLine("Event,UT_s,Body,GoalPe_m,GoalAp_m,GoalIncl_deg,BodyRadius_m,RadiusTolerance_m,InclTolerance_deg,NextNodeUT_s,NominalIgnitionUT_s,WakeUT_s,DeadlineUT_s,PlanDV_m_s,PlanPropellant_kg,AnchorUT_s,AnchorPe_m,AnchorAp_m,AnchorIncl_deg,WarpRate,WarpRateIndex,WarpOwned,Packed,FreshFixes,RequiredFixes"+MissionControllerLogHeader);
                missionLog.Flush();
            }
            catch(Exception ex){missionLogFailed=true;CloseMissionLog();Debug.LogWarning("[KST mission] log: "+ex.Message);}
        }
        private void CloseMissionLog()
        {if(missionLog!=null){try{missionLog.Dispose();}catch(Exception){}missionLog=null;}}
        private void MissionReport(string evt,bool force)
        {
            if(mission==null)return;
            double ut=Planetarium.GetUniversalTime();var m=mission;
            // PAW shows the live scalar expenditure (not the vector sum across burns).
            missionStatus=m.Phase+": "+m.Reason;
            missionLegDisplay=m.LegsVerified+" / "+m.LegsStarted+" (max "+m.MaxLegs+")";
            missionDVDisplay=(m.UsedDV+m.LiveDV).ToString("F3",IC)+" / "+m.MaxDV.ToString("F1",IC);
            missionMassDisplay=(m.UsedPropellant+m.LivePropellant).ToString("F3",IC)+" / "+m.MaxPropellant.ToString("F1",IC);
            missionETADisplay=m.Active&&NavMath.Finite(m.NextNodeUT)?(m.NextNodeUT-ut).ToString("F1",IC):"--";
            if(m.Phase!=OrbitMissionPhase.Reacquiring)missionNavDisplay="--";
            bool changed=missionLastPhase!=m.Phase;
            if(force||changed)Debug.Log("[KST mission "+missionId+"] "+evt+" | "+missionStatus+" | DV "+missionDVDisplay+" | kg "+missionMassDisplay);
            missionLastPhase=m.Phase;
            if(missionLog==null||missionLogFailed||(!force&&!changed&&NavMath.Finite(missionLastLogUT)&&ut-missionLastLogUT<1))return;
            try
            {
                var p=m.Plan;var g=m.Goal;var anchor=g.Elements(missionAnchor);
                missionLog.WriteLine(string.Join(",",new[]{Txt(evt),Num(ut),Txt(g.Body),Num(g.Pe),Num(g.Ap),Num(g.Inclination),
                    Num(missionPrimary==null?double.NaN:missionPrimary.Radius),Num(g.RadiusTolerance),Num(g.InclinationTolerance),Num(m.NextNodeUT),
                    Num(m.NextIgnitionUT),Num(m.WakeUT),Num(m.DeadlineUT),Num(p==null?double.NaN:p.TotalDV),
                    Num(p==null?double.NaN:p.PropellantKg),Num(missionAnchor.UT),Num(anchor.Periapsis),Num(anchor.Apoapsis),Num(g.Incl(anchor)),Num(TimeWarp.CurrentRate),Num(TimeWarp.CurrentRateIndex),
                    missionOwnsWarp?"1":"0",vessel!=null&&vessel.packed?"1":"0",Num(missionGate==null?0:missionGate.Fixes),Num(missionMinFreshFixes)})
                    +","+MissionControllerLogCsv());missionLog.Flush();missionLastLogUT=ut;
            }
            catch(Exception ex){missionLogFailed=true;CloseMissionLog();Debug.LogWarning("[KST mission] log: "+ex.Message);}
        }
        private const string MissionControllerLogHeader=",MissionID,MissionActive,MissionLegOpen,MissionPhase,MissionReason,MissionPlanCount,MissionLegsStarted,MissionLegsVerified,MissionDVUsed_m_s,MissionDVLive_m_s,MissionDVLimit_m_s,MissionPropellantUsed_kg,MissionPropellantLive_kg,MissionPropellantLimit_kg,MissionAccountingValid,MissionGoalAchieved";
        private string MissionControllerLogCsv()
        {
            var m=mission;double z=double.NaN;
            return string.Join(",",new[]{Txt(m==null?"":missionId),m!=null&&m.Active?"1":"0",m!=null&&m.LegOpen?"1":"0",Txt(m==null?"IDLE":m.Phase.ToString()),Txt(m==null?"":m.Reason),
                Num(m==null?0:m.Plans),Num(m==null?0:m.LegsStarted),Num(m==null?0:m.LegsVerified),Num(m==null?z:m.UsedDV),
                Num(m==null?z:m.LiveDV),Num(m==null?z:m.MaxDV),Num(m==null?z:m.UsedPropellant),Num(m==null?z:m.LivePropellant),
                Num(m==null?z:m.MaxPropellant),m!=null&&m.AccountingValid?"1":"0",m!=null&&m.GoalAchieved?"1":"0"});
        }
    }
}
