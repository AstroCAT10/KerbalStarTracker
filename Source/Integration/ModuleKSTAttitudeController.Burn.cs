using System;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField(guiActive=true,guiName="Burn max throttle")]
        [UI_FloatRange(minValue=.1f,maxValue=1f,stepIncrement=.05f)]
        public float burnMaxThrottle=.5f;
        [KSPField] public float burnMaxDurationSeconds=180f;
        [KSPField] public float burnMaxAcceleration_m_s2=15f;
        [KSPField] public float burnAlongTolerance_m_s=.05f;
        [KSPField] public float burnVectorTolerance_m_s=.20f;
        [KSPField] public float burnTaperSeconds=.5f;
        [KSPField] public float burnIgnitionToleranceSeconds=.25f;
        [KSPField] public float burnSettleSeconds=.5f;
        [KSPField] public float burnNoProgressSeconds=2f;
        [KSPField] public float burnPositionTolerance_m=2f;
        [KSPField] public float burnCoastAccelerationTolerance_m_s2=.25f;
        [KSPField] public float burnCrossTrackFloor_m_s=.15f;
        [KSPField] public float burnCrossTrackFraction=.003f;
        [KSPField] public float burnMountTolerance_deg=.25f;
        [KSPField] public float burnAbortNoseError_deg=.5f;
        [KSPField] public float burnAbortFullError_deg=1f;
        [KSPField] public float burnAbortRate_deg_s=.5f;
        [KSPField(guiActive=true,guiName="Burn execution")] public string burnStatus="Off";
        [KSPField(guiActive=true,guiName="Estimated burn duration (s)")] public string burnDurationDisplay="--";
        [KSPField(guiActive=true,guiName="Time to ignition (s)")] public string burnIgnitionDisplay="--";
        [KSPField(guiActive=true,guiName="Burn delivered forward Δv (m/s)")] public string burnDeliveredDisplay="--";
        [KSPField(guiActive=true,guiName="Burn remaining forward Δv (m/s)")] public string burnRemainingDisplay="--";
        [KSPField(guiActive=true,guiName="Burn transverse error (m/s)")] public string burnCrossDisplay="--";
        [KSPField(guiActive=true,guiName="Burn throttle")] public string burnThrottleDisplay="--";

        private BurnExecution burnExecution;
        private IBurnManeuverSource burnNodeSource;
        private KspOrbitSource burnOrbitSource;
        private KspEngineSource burnEngineSource;
        private double burnMassKg=double.NaN,burnActualThrustN=double.NaN;
        private double burnLoggedThrottle=0;
        private double burnNodeEditTolerance, burnNoseLimit,burnFullLimit,burnRateLimit;
        private bool burnAxisSurveyed;

        // Initial release: exactly one already-activated stock engine, no
        // independent throttle, minimum throttle, solid motors or response lag.
        // Stage and lock the gimbal manually. Only a relative geometry survey
        // reads any part/control transforms; guidance feedback remains optical.
        private sealed class KspEngineSource
        {
            private readonly Vessel craft;
            private readonly ModuleEngines engine;
            private readonly Transform reference;
            private readonly int stage;
            private readonly double fullThrust,isp;
            public double FullThrust {get{return fullThrust;}}
            public double Isp {get{return isp;}}
            public double MassKg {get{return 1000.0*craft.GetTotalMass();}}
            public double ActualThrustN {get{return 1000.0*engine.finalThrust;}}
            private ModuleEngines Find()
            {
                ModuleEngines active=null;
                foreach(Part p in craft.parts)foreach(PartModule m in p.Modules)
                {
                    var e=m as ModuleEngines;
                    if(e==null||!e.EngineIgnited||!e.isEnabled)continue;
                    if(active!=null)throw new ArgumentException("Use exactly one activated engine");
                    active=e;
                }
                if(active==null)throw new ArgumentException("Activate one throttleable engine at zero throttle");
                return active;
            }
            private static void VerifyEngine(ModuleEngines e)
            {
                if(e.GetType()!=typeof(ModuleEngines)&&e.GetType()!=typeof(ModuleEnginesFX))
                    throw new ArgumentException("Only stock ModuleEngines / ModuleEnginesFX supported");
                if(e.throttleLocked||e.independentThrottle||e.useEngineResponseTime||e.minThrust>.0001f||
                    e.flameout||!e.EngineIgnited||!e.isEnabled||e.atmosphereCurve==null||e.useVelCurve||e.useVelCurveIsp||e.useThrustCurve||
                    e.useThrottleIspCurve||e.atmChangeFlow||e.useAtmCurve||e.useAtmCurveIsp||e.nonThrustMotor)
                    throw new ArgumentException("Engine must be stock, ignited, throttleable, no minimum throttle/spool/flameout");
                foreach(PartModule m in e.part.Modules)
                {
                    var g=m as ModuleGimbal;
                    if(g!=null&&g.isEnabled&&!g.gimbalLock)
                        throw new ArgumentException("Lock engine gimbal before arming");
                }
            }
            private static double RatedThrust(ModuleEngines e){return 1000.0*e.maxThrust*(e.thrustPercentage*.01);}
            public KspEngineSource(Vessel v,double mountTolerance)
            {
                craft=v;reference=v.ReferenceTransform;stage=v.currentStage;engine=Find();VerifyEngine(engine);
                fullThrust=RatedThrust(engine);isp=engine.atmosphereCurve.Evaluate(0);
                if(reference==null||engine.thrustTransforms==null||engine.thrustTransforms.Count==0||
                    !NavMath.Finite(fullThrust)||fullThrust<=0||!NavMath.Finite(isp)||isp<=0||
                    !NavMath.Finite(ActualThrustN)||Math.Abs(ActualThrustN)>Math.Max(1,fullThrust*.001))
                    throw new ArgumentException("Invalid engine rating/geometry or engine already producing thrust");
                // KSP nozzle -Z is force direction; reference +Y is nose.
                // Relative comparison only, explicitly at disarmed preview/arm.
                foreach(Transform t in engine.thrustTransforms)
                    if(t==null||Vector3.Angle(-t.forward,reference.up)>mountTolerance)
                        throw new ArgumentException("Engine thrust axis not aligned with surveyed control nose");
            }
            public void Validate()
            {
                if(craft.ReferenceTransform!=reference||craft.currentStage!=stage||Find()!=engine)
                    throw new ArgumentException("Engine, stage or control point changed");
                VerifyEngine(engine);
                if(Math.Abs(RatedThrust(engine)-fullThrust)>Math.Max(.01,fullThrust*1e-5)||
                    Math.Abs(engine.atmosphereCurve.Evaluate(0)-isp)>.001)
                    throw new ArgumentException("Engine rating or thrust limiter changed");
            }
        }

        private BurnLimits CreateBurnLimits()
        {
            if(!(burnMountTolerance_deg>0&&burnMountTolerance_deg<=1&&
                burnAbortNoseError_deg>=nodeReadyPointing_deg&&burnAbortNoseError_deg<=5&&
                burnAbortFullError_deg>=nodeReadyAttitude_deg&&burnAbortFullError_deg<=5&&
                burnAbortRate_deg_s>=nodeReadyRate_deg_s&&burnAbortRate_deg_s<=maxMeasuredRate_deg_s))
                throw new ArgumentException("Invalid burn mount / attitude limits");
            return new BurnLimits(burnAlongTolerance_m_s,burnVectorTolerance_m_s,burnTaperSeconds,
                burnMaxAcceleration_m_s2,burnMaxDurationSeconds,burnIgnitionToleranceSeconds,burnSettleSeconds,
                burnNoProgressSeconds,burnPositionTolerance_m,burnCoastAccelerationTolerance_m_s2,
                burnCrossTrackFloor_m_s,burnCrossTrackFraction);
        }
        private bool ThrottleZero()
        {
            return FlightInputHandler.state!=null&&vessel.ctrlState!=null&&
                Math.Abs(FlightInputHandler.state.mainThrottle)<.01&&Math.Abs(vessel.ctrlState.mainThrottle)<.01;
        }

        private void PlanBurn(ControlNavigation n,ControlSettings cfg,out ManeuverNodeGuidance plan,
            out BurnExecution execution,out IBurnManeuverSource nodeSource,out KspOrbitSource orbitSource,out KspEngineSource engineSource,out FiniteOrbitSession finitePlan,IBurnManeuverSource selectedSource=null)
        {
            if(!ThrottleZero())throw new ArgumentException("Set manual throttle to zero");
            BurnLimits limits=CreateBurnLimits();
            engineSource=new KspEngineSource(vessel,burnMountTolerance_deg);
            orbitSource=new KspOrbitSource(vessel);nodeSource=selectedSource??new KspManeuverSource(vessel);
            // Freeze exactly the plan consumed by attitude guidance.
            plan=BuildNodePlan(n,cfg,nodeSource);
            BurnSchedule schedule=new BurnSchedule(plan.Planned.NodeUT,plan.Planned.BurnGalaxy,engineSource.MassKg,
                engineSource.FullThrust,engineSource.Isp,burnMaxThrottle,limits.TaperSeconds,limits.AlongTolerance);
            OrbitalState initial=orbitSource.Read(n.UT);
            finitePlan=BuildFiniteOrbit(initial,schedule,limits);
            if(finitePlan!=null&&finitePlan.Mode=="ACTIVE")
            {
                schedule=finitePlan.Plan.Candidate;
                plan=BuildNodePlan(n,cfg,nodeSource,schedule.Target);
            }
            // Relative to ignition, not node UT. Include at least 0.5 s coast verification.
            double lead=plan.Duration+Math.Max(.5,Math.Max(nodeMinReadyLeadSeconds,nodeReadyDwellSeconds));
            if(schedule.IgnitionUT-n.UT<=lead)
                throw new ArgumentException(string.Format(IC,"Ignition lead too short: need {0:F1} s before ignition (capture {1:F1} s)",lead,plan.Duration));
            execution=new BurnExecution(schedule,limits,initial);
        }

        [KSPEvent(guiActive=true,guiName="Preview automatic burn (no control)",active=true)]
        public void PreviewAutomaticBurn()
        {
            if(mode!=Mode.Off){burnStatus="Disengage first";return;}
            string why;ControlNavigation n;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){burnStatus=why;return;}
            try
            {
                ManeuverNodeGuidance plan;BurnExecution e;IBurnManeuverSource src;KspOrbitSource orbit;KspEngineSource engine;FiniteOrbitSession finitePlan;
                var cfg=NodeControlSettings();
                PlanBurn(n,cfg,out plan,out e,out src,out orbit,out engine,out finitePlan);
                BuildVectorBurn(plan,e,cfg); // validate config; preview does not retain state
                ShowFinitePreview(finitePlan);
                ShowBurn(e,n.UT);ShowNodePlan(plan,n);
                burnStatus=string.Format(IC,"Preview | capture {0:F1}s | {1:F2} kg propellant est.",plan.Duration,e.Schedule.InitialMass-e.Schedule.FinalMass);
                Debug.Log("[KST burn preview] "+burnStatus+" | ignition UT "+Num(e.Schedule.IgnitionUT)+
                    " | estimated duration "+burnDurationDisplay+" | node delta-v "+nodeDeltaVDisplay);
            }
            catch(Exception ex){burnStatus="Preview refused: "+ex.Message;burnDurationDisplay=burnIgnitionDisplay=burnDeliveredDisplay=burnRemainingDisplay=burnCrossDisplay=burnThrottleDisplay="--";}
        }

        [KSPEvent(guiActive=true,guiName="ARM automatic maneuver burn",active=true)]
        public void ArmAutomaticBurn(){ArmBurnCore(false);}
        private void ArmBurnCore(bool autonomous,AutoSession missionPlan=null)
        {
            if(MissionOwnsSequence&&missionPlan==null){burnStatus="Mission owns sequencing; abort mission first";return;}
            if(mode!=Mode.Off){burnStatus="Disengage first";if(autonomous)autoStatus=burnStatus;return;}
            string why;ControlNavigation n;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){burnStatus=why;if(autonomous)autoStatus=why;return;}
            if(!CalibrationCurrent()||effectiveness==null){burnStatus="Wheel calibration required";if(autonomous)autoStatus=burnStatus;return;}
            try
            {
                if(Math.Sqrt(n.Rate.Norm2)>nodeStartRate_deg_s*NavMath.RadPerDeg)
                    throw new ArgumentException("Despin before arming");
                var cfg=NodeControlSettings();
                accelerationHistory.Clear();
                if(!PreparePrediction(n,true,out why))throw new ArgumentException(why);
                ManeuverNodeGuidance plan;BurnExecution e;IBurnManeuverSource src;KspOrbitSource orbit;KspEngineSource engine;FiniteOrbitSession finitePlan;
                var auto=missionPlan??(autonomous?PrepareAutonomous(n,cfg):null);
                if(autonomous&&auto==null)return;
                PlanBurn(n,cfg,out plan,out e,out src,out orbit,out engine,out finitePlan,auto==null?null:auto.Source);
                var vectorPlan=BuildVectorBurn(plan,e,cfg);
                AttitudeReference r=plan.Evaluate(n.UT);r.Validate(n.UT,cfg);
                if(!RateErrorOk(n,r.Attitude,out why))throw new ArgumentException(why);
                if(missionPlan!=null)MissionBeginBurn(missionPlan,e);
                // No automatic ignition from a coast-only mode; the explicit
                // event is the only point where throttle ownership is acquired.
                guidance=plan;guideGoal=plan.Goal;reference=r;referenceValid=true;target=r.Attitude;tuning=cfg;
                guidanceFeedforward=guidanceFeedforwardEnabled;nodeReady=false;nodeReadySince=double.NaN;
                burnExecution=e;burnNodeSource=src;burnOrbitSource=orbit;burnEngineSource=engine;
                burnNodeEditTolerance=nodeEditTimeTolerance_s;burnNoseLimit=burnAbortNoseError_deg;
                burnFullLimit=burnAbortFullError_deg;burnRateLimit=burnAbortRate_deg_s;
                burnAxisSurveyed=true;burnMassKg=engine.MassKg;burnActualThrustN=engine.ActualThrustN;burnLoggedThrottle=0;
                ArmVectorBurn(vectorPlan);ArmFiniteOrbit(finitePlan);ArmAutonomous(auto);
                CaptureSession(n);lastTargetUT=n.UT;mode=Mode.Hold;
                targetDisplay=QText(target);UpdateGuidanceDisplay();UpdateNodeDiagnostics(n);ShowBurn(e,n.UT);
                controllerStatus="Automatic burn armed";Subscribe();WriteSafe("TARGET",n,null,new V3(),"Automatic burn armed");
            }
            catch(Exception ex){Stop("Burn arm refused: "+ex.Message);burnStatus="Refused: "+ex.Message;if(autonomous)autoStatus=burnStatus;}
        }
        [KSPEvent(guiActive=true,guiName="ABORT automatic burn",active=true)]
        public void AbortAutomaticBurn(){if(MissionOwnsSequence){AbortOrbitMission();return;}if(burnExecution!=null)Stop("Pilot burn abort");}
        [KSPAction("Abort KST automatic burn")]
        public void AbortAutomaticBurnAction(KSPActionParam p){AbortAutomaticBurn();}

        private AttitudeReference EvaluateBurnReference(double ut)
        {
            if(burnExecution==null)return guidance.Evaluate(ut);
            if(!burnExecution.Committed)return guidance.Evaluate(ut); // unmodified coast-only checks
            burnNodeSource.CheckCommitted(ut,burnExecution.Schedule.NodeUT,burnNodeEditTolerance);
            var plan=guidance as ManeuverNodeGuidance;
            if(plan==null||!reference.Complete)throw new ArgumentException("Committed burn attitude unavailable");
            return VectorBurnReference(ut,plan);
        }
        private bool BurnPilotOverride(FlightCtrlState st)
        {
            if(burnExecution==null)return Math.Abs(st.mainThrottle)>.01f;
            // Read raw pilot throttle separately. FlyByWire input can retain
            // our previous command; only that exact echo or zero is accepted.
            double raw=FlightInputHandler.state.mainThrottle;
            return BurnThrottleKeys()||!NavMath.Finite(raw)||!NavMath.Finite(st.mainThrottle)||
                (Math.Abs(raw)>.01&&Math.Abs(raw-burnLoggedThrottle)>.015)||
                (Math.Abs(st.mainThrottle)>.01&&Math.Abs(st.mainThrottle-burnLoggedThrottle)>.015);
        }
        private bool BurnThrottleKeys()
        {
            return GameSettings.THROTTLE_CUTOFF.GetKeyDown(true)||GameSettings.THROTTLE_FULL.GetKeyDown(true)||
                GameSettings.THROTTLE_UP.GetKeyDown(true)||GameSettings.THROTTLE_DOWN.GetKeyDown(true);
        }
        private void ShowBurn(BurnExecution e,double ut)
        {
            burnStatus=e.Phase+": "+e.Reason;
            burnDurationDisplay=e.Schedule.EstimatedDuration.ToString("F2",IC);
            burnIgnitionDisplay=(e.Schedule.IgnitionUT-ut).ToString("F2",IC);
            burnDeliveredDisplay=e.DeliveredAlong.ToString("F4",IC);
            burnRemainingDisplay=e.AlongRemaining.ToString("F4",IC);
            burnCrossDisplay=e.CrossError.ToString("F4",IC);
            burnThrottleDisplay=e.Command.ToString("P1",IC);
        }
        // Called only after all navigation/attitude/wheel guards and after
        // computing a valid rotational command. Never applies throttle itself.
        private bool StepAutomaticBurn(ControlNavigation n,ControlOutput output,out string why)
        {
            why="OK";
            if(burnExecution==null)return true;
            var plan=guidance as ManeuverNodeGuidance;
            if(plan==null||!burnAxisSurveyed)throw new ArgumentException("Burn plan invalid");
            // Actual orbital/engine measurement has already been consumed once
            // before generating this epoch's steering reference.
            bool attitudeSafe=BurnReferenceAttitudeSafe(plan,n)&&
                Math.Sqrt(n.Rate.Norm2)<=burnRateLimit*NavMath.RadPerDeg&&output!=null&&!output.CommandLimited;
            MissionCheckBurnBudget();
            burnExecution.Authorize(nodeReady,attitudeSafe);
            ShowBurn(burnExecution,n.UT);
            UpdateFiniteOutcome();UpdateAutonomousOutcome();
            if(burnExecution.Terminal){why=FiniteTerminalReason(burnExecution.Reason);return false;}
            controllerStatus=burnStatus;
            return true;
        }
        private void ZeroBurnThrottle()
        {
            // Do not touch the throttle outside the explicitly armed mode.
            if(burnExecution==null)return;
            burnLoggedThrottle=0;
            if(subscribed!=null&&subscribed.ctrlState!=null)subscribed.ctrlState.mainThrottle=0;
            if(vessel!=null&&vessel.ctrlState!=null)vessel.ctrlState.mainThrottle=0;
            if(vessel!=null&&vessel==FlightGlobals.ActiveVessel&&FlightInputHandler.state!=null)
                FlightInputHandler.state.mainThrottle=0;
        }
        private void FinishBurn(string reason)
        {
            if(burnExecution==null)return;
            ZeroBurnThrottle();burnExecution.Abort(reason);ShowBurn(burnExecution,Planetarium.GetUniversalTime());
            // Diagnostic only; never let final reporting prevent throttle shutdown.
            try{UpdateFiniteOutcome();UpdateAutonomousOutcome();}catch(Exception){finiteOrbitDisplay="Final orbit unavailable";if(autonomousOrbit!=null){autoStatus="FINAL_STATE_UNAVAILABLE";autoOutcomeDisplay="Not verified";}}
        }
        private void ClearBurn()
        {
            burnExecution=null;burnNodeSource=null;burnOrbitSource=null;burnEngineSource=null;
            burnAxisSurveyed=false;burnLoggedThrottle=0;ClearVectorBurn();ClearFiniteOrbit();ClearAutonomous();
        }
        private const string BurnLogHeader=",BurnPhase,BurnReason,BurnIgnitionUT_s,BurnNominalDuration_s,BurnStartUT_s,BurnCutoffUT_s,BurnEndUT_s,BurnMass_kg,BurnRatedThrust_N,BurnActualThrust_N,BurnIsp_s,BurnThrottleCmd,BurnTargetX_m_s,BurnTargetY_m_s,BurnTargetZ_m_s,BurnDeliveredX_m_s,BurnDeliveredY_m_s,BurnDeliveredZ_m_s,BurnRemainingAlong_m_s,BurnCrossError_m_s,BurnResidualNorm_m_s,BurnAccelX_m_s2,BurnAccelY_m_s2,BurnAccelZ_m_s2,BurnPositionResidual_m,BurnEngineImpulse_m_s,BurnEstimatedDuration_s,BurnHalfDeltaVTime_s,BurnDeliveredPath_m_s";
        private string BurnLogCsv()
        {
            var b=burnExecution;
            if(b==null)return Txt("")+","+Txt("")+","+string.Join(",",new[]{
                "NaN","NaN","NaN","NaN","NaN","NaN","NaN","NaN","NaN","NaN",VCsv(Nan3),VCsv(Nan3),"NaN","NaN","NaN",VCsv(Nan3),"NaN","NaN","NaN","NaN","NaN"});
            return string.Join(",",new[]{Txt(b.Phase.ToString()),Txt(b.Reason),Num(b.Schedule.IgnitionUT),
                Num(b.Schedule.NominalDuration),Num(b.StartUT),Num(b.CutoffUT),Num(b.EndUT),Num(burnMassKg),
                Num(b.Schedule.FullThrust),Num(burnActualThrustN),Num(b.Schedule.Isp),Num(burnLoggedThrottle),
                VCsv(b.CurrentTarget),VCsv(b.Delivered),Num(b.AlongRemaining),Num(b.CrossError),Num(b.ResidualNorm),
                VCsv(b.Acceleration),Num(b.PositionResidual),Num(b.EngineImpulse),Num(b.Schedule.EstimatedDuration),Num(b.Schedule.HalfDeltaVTime),Num(b.DeliveredPathMS)});
        }
    }
}
