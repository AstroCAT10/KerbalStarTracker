using System;
using System.Globalization;
using System.IO;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    // Coast attitude control using reaction wheels only. Feedback is sensor
    // based. The optional explicit orbital mechanical-mount survey is in a
    // separate file; the guidance adapter reads translational state only.
    public sealed partial class ModuleKSTAttitudeController : PartModule
    {
        [KSPField] public float attitudeGain=.8f;       // 1/s
        [KSPField] public float rateGain=2.5f;          // 1/s
        [KSPField] public float maxSlewRate_deg_s=2f;
        [KSPField] public float maxAcceleration_deg_s2=4f;
        [KSPField] public float maxCommand=.35f;
        [KSPField] public float maxMeasuredRate_deg_s=8f;
        [KSPField] public float maxTargetError_deg=60f;
        [KSPField] public float maxControlExtrapolationSeconds=.065f;
        [KSPField] public float controlAccelerationSigma_deg_s2=5f;
        [KSPField] public float maxPredicted3Sigma_arcsec=75f;
        // Keep the existing held-rate covariance gate even when using the
        // acceleration-assisted attitude. This is a model comparison first.
        [KSPField] public bool accelerationPredictionEnabled=true;
        [KSPField] public bool accelerationPredictionCompareOnly=true;
        [KSPField] public float accelerationCommandAlignmentSeconds=-.03f;
        [KSPField] public float accelerationModelScale=.95f;
        // Independent feedback-only rate comparison. Defaults to shadow.
        [KSPField] public bool ratePredictionEnabled=true;
        [KSPField] public bool ratePredictionCompareOnly=true;
        // Covariance comparison runs independently of attitude comparison.
        // Default: log candidate, keep legacy gate. Opt in after validation.
        [KSPField] public bool useAssistedCovarianceForValidity=false;
        [KSPField] public float residualAccelerationFloor_deg_s2=.2f;
        [KSPField] public float residualAccelerationFraction=.5f;
        [KSPField] public float maneuverOnsetSigma_deg_s2=2f;
        [KSPField] public float maneuverOnsetSeconds=.2f;
        [KSPField] public float manualOverrideThreshold=.08f;
        [KSPField(guiActive=true,guiName="Calibration pulse command")]
        [UI_FloatRange(minValue=.005f,maxValue=.15f,stepIncrement=.005f)]
        public float calibrationCommand=.03f;
        [KSPField(guiActive=true,guiName="Calibration pulse duration (s)")]
        [UI_FloatRange(minValue=.35f,maxValue=1.5f,stepIncrement=.05f)]
        public float calibrationPulseSeconds=.5f;
        [KSPField] public float calibrationSettleSeconds=.25f;
        [KSPField] public float calibrationStartRate_deg_s=.25f;
        [KSPField] public float calibrationMaxRate_deg_s=4f;
        [KSPField] public float targetW=1f;
        [KSPField] public float targetX=0f;
        [KSPField] public float targetY=0f;
        [KSPField] public float targetZ=0f;
        [KSPField] public bool logController=true;
        // Reserve feedback headroom during time-tagged slews.
        [KSPField] public float guidanceRateFraction=.75f;
        [KSPField] public float guidanceAccelerationFraction=.5f;
        [KSPField] public float guidanceStartRate_deg_s=.1f;
        [KSPField] public bool guidanceFeedforwardEnabled=true;
        [KSPField(guiActive=true,guiName="Minimum planned duration (s)")]
        [UI_FloatRange(minValue=2f,maxValue=120f,stepIncrement=1f)]
        public float guidanceMinDurationSeconds=5f;
        [KSPField(guiActive=true,guiName="Attitude guidance")] public string guidanceDisplay="Off";
        [KSPField(guiActive=true,guiName="Relative slew (deg)")]
        [UI_FloatRange(minValue=-45f,maxValue=45f,stepIncrement=1f)]
        public float slewAngleDegrees=10f;
        // Dimensionless direction weights in the gyro frame. Their magnitude
        // does not change the total signed slew angle.
        [KSPField(guiActive=true,guiName="Slew axis X weight")]
        [UI_FloatRange(minValue=-1f,maxValue=1f,stepIncrement=.1f)]
        public float slewAxisX=1f;
        [KSPField(guiActive=true,guiName="Slew axis Y weight")]
        [UI_FloatRange(minValue=-1f,maxValue=1f,stepIncrement=.1f)]
        public float slewAxisY=1f;
        [KSPField(guiActive=true,guiName="Slew axis Z weight")]
        [UI_FloatRange(minValue=-1f,maxValue=1f,stepIncrement=.1f)]
        public float slewAxisZ=1f;
        [KSPField(guiActive=true,guiName="KST controller")] public string controllerStatus="Off";
        [KSPField(guiActive=true,guiName="Wheel calibration")] public string calibrationStatus="Required";
        [KSPField(guiActive=true,guiName="Attitude target [w x y z]")] public string targetDisplay="--";
        [KSPField(guiActive=true,guiName="Attitude error [deg]")] public string controlError="--";
        [KSPField(guiActive=true,guiName="Wheel cmd [p y r]")] public string commandDisplay="--";
        [KSPField(guiActive=true,guiName="Feedback rate [deg/s]")] public string rateDisplay="--";
        [KSPField(guiActive=true,guiName="Rate prediction")] public string ratePredictionDisplay="Shadow / waiting";
        [KSPField(guiActive=true,guiName="Acceleration prediction")] public string predictionDisplay="Shadow / waiting";
        [KSPField(guiActive=true,guiName="Prediction covariance")] public string covarianceDisplay="Legacy gate / waiting";

        private enum Mode{Off,Calibrate,Hold}
        private Mode mode;
        private Vessel subscribed,calVessel;
        // Identity ONLY: never examine rotation, directions, or position.
        private Transform calReference;
        private ModuleKSTAttitudeComputer computer,calComputer;
        private int calPartCount;
        private ControlEffectiveness effectiveness;
        private ControlSettings tuning;
        private Q4 target,guideGoal;
        private IAttitudeGuidance guidance;
        private AttitudeReference reference;
        private bool referenceValid,guidanceFeedforward;
        private int session,epoch,resetSerial;
        private double lastTick=double.NaN;
        private int calAxis,phase;
        private double phaseStart,lastFitSample=double.NaN,pulse,pulseDuration,settleDuration,startRate,maxCalRate;
        private PulseRateFit fit;
        private V3 positiveSlope;
        private readonly V3[] columns=new V3[3];
        private StreamWriter log;
        private int logRows;
        private readonly ControlAccelerationHistory accelerationHistory=new ControlAccelerationHistory();
        private AccelerationPrediction assisted;
        private ControlRateSelection rateSelection;
        private double rateSelectionUT=double.NaN;
        private Q4 constantRateAttitude;
        private string predictionReason="NOT_HOLDING";
        private bool predictionApplied;
        private ControlCovarianceResult assistedCovariance;
        private double constantRate3Sigma=double.NaN,lastTargetUT=double.NaN;
        private bool covarianceApplied,onsetGuard;
        private string covarianceReason="NOT_HOLDING";

        [KSPEvent(guiActive=true,guiName="Calibrate wheel response",active=true)]
        public void Calibrate()
        {
            if(MissionOwnsSequence){controllerStatus="Abort mission before calibration";return;}
            if(mode!=Mode.Off){controllerStatus="Disengage first";return;}
            ControlNavigation n;string why;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){controllerStatus=why;return;}
            startRate=calibrationStartRate_deg_s*NavMath.RadPerDeg;
            maxCalRate=calibrationMaxRate_deg_s*NavMath.RadPerDeg;
            pulse=calibrationCommand;pulseDuration=calibrationPulseSeconds;settleDuration=calibrationSettleSeconds;
            if(!(pulse>=.005&&pulse<=.25&&pulseDuration>=.35&&pulseDuration<=1.5&&settleDuration>=.15&&settleDuration<=2&&
                startRate>0&&startRate<=NavMath.RadPerDeg&&maxCalRate>startRate&&maxCalRate<=10*NavMath.RadPerDeg))
            {controllerStatus="Invalid calibration settings";return;}
            if(Math.Sqrt(n.Rate.Norm2)>startRate){controllerStatus="Despin first; gyro rate too high";return;}
            effectiveness=null;calibrationStatus="Calibrating";
            accelerationHistory.Clear();
            calVessel=vessel;calReference=vessel.ReferenceTransform;calPartCount=vessel.parts.Count;calComputer=computer;
            for(int i=0;i<3;i++)columns[i]=new V3();
            calAxis=0;phase=0;phaseStart=n.UT;lastFitSample=double.NaN;fit=null;
            CaptureSession(n);mode=Mode.Calibrate;controllerStatus="Calibrating: settle";
            Subscribe();WriteSafe("CAL_START",n,null,new V3(),controllerStatus);
        }

        [KSPEvent(guiActive=true,guiName="Hold current inertial attitude",active=true)]
        public void Hold()
        {StartHold(new Q4(1,0,0,0),new V3(),true);}
        [KSPEvent(guiActive=true,guiName="Slew about gyro X",active=true)]
        public void SlewX(){Slew(new V3(1,0,0));}
        [KSPEvent(guiActive=true,guiName="Slew about gyro Y",active=true)]
        public void SlewY(){Slew(new V3(0,1,0));}
        [KSPEvent(guiActive=true,guiName="Slew about gyro Z",active=true)]
        public void SlewZ(){Slew(new V3(0,0,1));}
        [KSPEvent(guiActive=true,guiName="Slew about custom gyro axis",active=true)]
        public void SlewCustom()
        {
            V3 axis=new V3(slewAxisX,slewAxisY,slewAxisZ);
            if(!NavMath.Finite(axis)||axis.Norm2<1e-12)
            {
                controllerStatus="Invalid custom slew axis";
                Debug.LogWarning("[KST controller] Custom slew denied: select a nonzero finite gyro axis.");
                return;
            }
            // One relative rotation, not three Euler rotations. Slew() uses
            // the existing signed angle, nav snapshot, and all safety checks.
            Slew(axis.Unit());
        }
        [KSPEvent(guiActive=true,guiName="Toggle guidance feedforward (disarmed)",active=true)]
        public void ToggleGuidanceFeedforward()
        {
            if(mode!=Mode.Off){controllerStatus="Disengage first";return;}
            guidanceFeedforwardEnabled=!guidanceFeedforwardEnabled;
            guidanceDisplay=guidanceFeedforwardEnabled?"Feedforward on (disarmed)":"Feedforward off (disarmed)";
        }
        [KSPEvent(guiActive=true,guiName="Plan smooth custom-axis slew",active=true)]
        public void PlanCustomSlew()
        {
            V3 axis=new V3(slewAxisX,slewAxisY,slewAxisZ);
            if(!NavMath.Finite(axis)||axis.Norm2<1e-12||!NavMath.Finite(slewAngleDegrees)||Math.Abs(slewAngleDegrees)>45)
            {controllerStatus="Invalid planned slew axis/angle";return;}
            StartHold(new Q4(1,0,0,0),axis.Unit()*(slewAngleDegrees*NavMath.RadPerDeg),true,true);
        }
        [KSPEvent(guiActive=true,guiName="Plan smooth slew to configured q",active=true)]
        public void PlanConfiguredSlew()
        {StartHold(new Q4(targetW,targetX,targetY,targetZ),new V3(),false,true);}
        [KSPEvent(guiActive=true,guiName="Hold configured inertial q",active=true)]
        public void HoldConfigured()
        {StartHold(new Q4(targetW,targetX,targetY,targetZ),new V3(),false);}
        [KSPEvent(guiActive=true,guiName="Disengage KST controller",active=true)]
        public void Disengage(){if(MissionOwnsSequence){AbortOrbitMission();return;}Stop("Manual disengage");}
        [KSPAction("Disengage KST controller")]
        public void DisengageAction(KSPActionParam p){Disengage();}
        [KSPEvent(guiActive=true,guiName="Toggle controller log",active=true)]
        public void ToggleLog(){logController=!logController;if(!logController)CloseLog();}

        [KSPEvent(guiActive=true,guiName="Cycle prediction: shadow / active / off",active=true)]
        public void CyclePrediction()
        {
            if(burnExecution!=null){controllerStatus="Abort/disengage automatic burn first";return;}
            if(!accelerationPredictionEnabled)
            {accelerationPredictionEnabled=true;accelerationPredictionCompareOnly=true;}
            else if(accelerationPredictionCompareOnly)accelerationPredictionCompareOnly=false;
            else accelerationPredictionEnabled=false;
            predictionDisplay=PredictionMode()+" / waiting";
        }

        private string PredictionMode()
        {return !accelerationPredictionEnabled?"OFF":accelerationPredictionCompareOnly?"SHADOW":"ACTIVE";}

        [KSPEvent(guiActive=true,guiName="Cycle rate prediction: shadow / active / off (disarmed)",active=true)]
        public void CycleRatePrediction()
        {
            if(mode!=Mode.Off){controllerStatus="Disengage before changing rate prediction";return;}
            if(!ratePredictionEnabled){ratePredictionEnabled=true;ratePredictionCompareOnly=true;}
            else if(ratePredictionCompareOnly)ratePredictionCompareOnly=false;
            else ratePredictionEnabled=false;
            ratePredictionDisplay=RatePredictionMode()+" / waiting";
        }

        private string RatePredictionMode()
        {return !ratePredictionEnabled?"OFF":ratePredictionCompareOnly?"SHADOW":"ACTIVE";}

        private bool PrepareRateFeedback(ControlNavigation n,out string reason)
        {
            // Called only after the existing sample and selected prediction
            // gates pass. Does not modify n.Rate or any covariance.
            bool ok=ControlRateFeedback.TrySelect(n.Rate,assisted,ratePredictionEnabled,
                ratePredictionCompareOnly,predictionApplied,maxMeasuredRate_deg_s*NavMath.RadPerDeg,
                out rateSelection);
            rateSelectionUT=n.UT;reason=rateSelection.Status;
            ratePredictionDisplay=RatePredictionMode()+" / "+reason;
            return ok;
        }

        [KSPEvent(guiActive=true,guiName="Toggle coast assisted covariance gate (disarmed)",active=true)]
        public void ToggleCovarianceGate()
        {
            if(mode!=Mode.Off){covarianceDisplay="Disengage before changing gate";return;}
            useAssistedCovarianceForValidity=!useAssistedCovarianceForValidity;
            covarianceDisplay=(useAssistedCovarianceForValidity?"Assisted":"Legacy")+" gate / waiting";
        }
        private bool WantsAssistedGate()
        {return NetPredictionInScope()?WantsNetCovarianceGate():
            useAssistedCovarianceForValidity&&accelerationPredictionEnabled&&!accelerationPredictionCompareOnly;}

        private bool PreparePrediction(ControlNavigation n,bool newTarget,out string reason)
        {
            rateSelection=null;rateSelectionUT=double.NaN;
            constantRateAttitude=n.Attitude;constantRate3Sigma=n.Predicted3SigmaArcsec;
            assisted=null;predictionApplied=false;assistedCovariance=null;covarianceApplied=false;
            predictionReason="DISABLED";covarianceReason="NO_ASSISTED_PREDICTION";onsetGuard=false;
            BeginNetPredictionRow(n);BeginNetCovarianceRow(n);
            if(netPredictionScope)covarianceReason="NO_NET_CANDIDATE";
            reason="VALID";
            if(accelerationPredictionEnabled)
            {
                double bound=maxAcceleration_deg_s2*NavMath.RadPerDeg*1.05*Math.Max(1.0,accelerationModelScale);
                if(SelectPredictionCandidate(n,newTarget,bound,out assisted,out predictionReason))
                {
                    bool validOnsetSettings=NavMath.Finite(maneuverOnsetSeconds)&&maneuverOnsetSeconds>=0&&maneuverOnsetSeconds<=2&&
                        maneuverOnsetSigma_deg_s2>=0&&maneuverOnsetSigma_deg_s2<=100;
                    bool validSettings=validOnsetSettings&&
                        residualAccelerationFloor_deg_s2>=0&&residualAccelerationFloor_deg_s2<=100;
                    onsetGuard=newTarget||(NavMath.Finite(lastTargetUT)&&n.UT>=lastTargetUT-1e-8&&
                        n.UT-lastTargetUT<=maneuverOnsetSeconds);
                    // Separate models: never pair a wheel-only covariance with
                    // a net-predicted mean, even under strong cancellation.
                    if(netPredictionScope)
                    {
                        PrepareNetCovariance(n,validOnsetSettings);
                        covarianceReason=netCovarianceStatus;
                    }
                    else
                    {
                        covarianceReason="BAD_COVARIANCE_SETTINGS";
                        if(validSettings)
                            ControlPredictionCovariance.TryCompute(n,assisted,residualAccelerationFloor_deg_s2*NavMath.RadPerDeg,
                                residualAccelerationFraction,maneuverOnsetSigma_deg_s2*NavMath.RadPerDeg,onsetGuard,
                                out assistedCovariance,out covarianceReason);
                    }
                    // If the new gate is requested but its candidate fails,
                    // fall back to BOTH the original attitude and the original gate.
                    if(!accelerationPredictionCompareOnly&&NetCandidateMayApply()&&
                        (!WantsAssistedGate()||assistedCovariance!=null))
                    {
                        n.Attitude=assisted.Attitude;predictionApplied=true;
                        if(WantsAssistedGate())
                        {
                            n.Predicted3SigmaArcsec=assistedCovariance.ThreeSigmaArcsec;
                            covarianceApplied=true;
                        }
                    }
                }
            }
            if(netPredictionScope&&netCovarianceStatus=="NO_NET_CANDIDATE")
                netCovarianceStatus=predictionReason;
            ShowNetPrediction();ShowNetCovariance();
            predictionDisplay=PredictionMode()+" / "+predictionReason;
            covarianceDisplay=(covarianceApplied?(netPredictionScope?"NET ASSISTED":"WHEEL ASSISTED"):"LEGACY")+" / "+
                constantRate3Sigma.ToString("F1",CultureInfo.InvariantCulture)+" -> "+
                (assistedCovariance==null?"--":assistedCovariance.ThreeSigmaArcsec.ToString("F1",CultureInfo.InvariantCulture))+" arcsec";
            // Mandatory final cap AFTER candidate selection even when the API
            // supplied a deferred baseline snapshot. Never fall back merely
            // because a valid selected covariance exceeds the cap.
            if(!NavMath.Finite(n.Predicted3SigmaArcsec)||n.Predicted3SigmaArcsec>maxPredicted3Sigma_arcsec)
            {reason=covarianceApplied?"ASSISTED_CONTROL_PREDICTION_UNCERTAIN":"CONTROL_PREDICTION_UNCERTAIN";return false;}
            return true;
        }

        private void Slew(V3 axis)
        {
            if(!NavMath.Finite(slewAngleDegrees)||Math.Abs(slewAngleDegrees)>45){controllerStatus="Invalid slew angle";return;}
            StartHold(new Q4(1,0,0,0),axis*(slewAngleDegrees*NavMath.RadPerDeg),true);
        }
        // All relative commands are referenced to the CURRENT predicted sensor
        // attitude at the button press (not Unity, not the old target).
        private void StartHold(Q4 absolute,V3 relative,bool useRelative,bool planned=false)
        {
            if(MissionOwnsSequence){controllerStatus="Abort mission before manual hold";return;}
            if(burnExecution!=null){controllerStatus="Abort/disengage automatic burn first";return;}
            if(mode==Mode.Calibrate){controllerStatus="Finish or disengage calibration first";return;}
            ControlNavigation n;string why;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why))
            {Stop(why);return;}
            if(!CalibrationCurrent()||effectiveness==null){Stop("Wheel calibration required");return;}
            try
            {
                var cfg=new ControlSettings(attitudeGain,rateGain,maxSlewRate_deg_s,maxAcceleration_deg_s2,maxCommand);
                if(mode==Mode.Hold&&!SameSession(n)){Stop("Navigation session reset");return;}
                if(mode==Mode.Hold&&(n.UT<lastTick-1e-6||n.UT-lastTick>.15))
                {Stop("Control timing discontinuity");return;}
                if(mode!=Mode.Hold)accelerationHistory.Clear();
                if(!PreparePrediction(n,true,out why)){Stop(why);return;}
                Q4 q=useRelative?(n.Attitude*NavMath.Exp(relative)).Unit():absolute.Unit();
                IAttitudeGuidance next;
                if(planned)
                {
                    if(!(guidanceRateFraction>0&&guidanceRateFraction<1&&
                        guidanceAccelerationFraction>0&&guidanceAccelerationFraction<1&&
                        guidanceStartRate_deg_s>0&&guidanceStartRate_deg_s<=.25f&&
                        guidanceMinDurationSeconds>=2&&guidanceMinDurationSeconds<=600))
                    {Stop("Invalid guidance settings");return;}
                    // Rest-to-rest planner: no instantaneous velocity reset
                    // mid-maneuver. Complete the old trajectory or hold/despin.
                    if(Math.Sqrt(n.Rate.Norm2)>guidanceStartRate_deg_s*NavMath.RadPerDeg||
                        (mode==Mode.Hold&&guidance is QuinticAttitudeSlew&&!guidance.Evaluate(n.UT).Complete))
                    {
                        controllerStatus="Plan denied: finish slew and settle first";
                        Debug.LogWarning("[KST guidance] "+controllerStatus);
                        return;
                    }
                    // Stage 1 retains the proven endpoint excursion limit.
                    if(!RateErrorOk(n,q,out why)){Stop(why);return;}
                    next=new QuinticAttitudeSlew(n.UT,n.Attitude,q,guidanceMinDurationSeconds,
                        cfg.MaxRate*guidanceRateFraction,cfg.MaxAcceleration*guidanceAccelerationFraction);
                }
                else
                {
                    if(!RateErrorOk(n,q,out why)){Stop(why);return;}
                    next=new FixedAttitudeGuidance(n.UT,q);
                }
                AttitudeReference r=next.Evaluate(n.UT);r.Validate(n.UT,cfg);
                if(guidance is OrbitalAttitudeGuidance){orbitalStatus="Replaced by inertial guidance";orbitalNoseError=orbitalRateDisplay="--";}
                if(guidance is ManeuverNodeGuidance)ClearNodeDiagnostics("Replaced by inertial guidance");
                guidance=next;guideGoal=q;guidanceFeedforward=guidanceFeedforwardEnabled;
                reference=r;referenceValid=true;target=r.Attitude;tuning=cfg;
                targetDisplay=QText(target);UpdateGuidanceDisplay();
                CaptureSession(n);lastTargetUT=n.UT;mode=Mode.Hold;
                ratePredictionDisplay=RatePredictionMode()+" / waiting";
                controllerStatus=planned?"Tracking planned attitude":"Holding inertial target";
                Subscribe();WriteSafe("TARGET",n,null,new V3(),planned?"New smooth slew":"New target");
            }
            catch(Exception ex){Stop("Target/tuning error: "+ex.Message);}
        }

        private void UpdateGuidanceDisplay()
        {
            var node=guidance as ManeuverNodeGuidance;
            if(node!=null)
            {
                guidanceDisplay=reference.Complete?"Maneuver vector hold":
                    string.Format(IC,"Node capture {0:F1} / {1:F1} s ({2:F0}%)",
                        Math.Max(0,reference.UT-node.StartUT),node.Duration,100*reference.Progress);
                return;
            }
            var orbital=guidance as OrbitalAttitudeGuidance;
            if(orbital!=null)
            {
                guidanceDisplay=reference.Complete?"Orbital following "+orbital.Pointing:
                    string.Format(IC,"Orbital capture {0:F1} / {1:F1} s ({2:F0}%)",
                        Math.Max(0,reference.UT-orbital.StartUT),orbital.Duration,100*reference.Progress);
                return;
            }
            var slew=guidance as QuinticAttitudeSlew;
            guidanceDisplay=slew==null?"Inertial hold":
                (reference.Complete?"Endpoint hold":string.Format(IC,"Smooth slew {0:F1} / {1:F1} s ({2:F0}%)",
                    Math.Max(0,reference.UT-slew.StartUT),slew.Duration,100*reference.Progress));
        }

        private bool Resolve(out string why)
        {
            why="Not active flight";
            if(!BasicContext())return false;
            int nc=0,na=0;ModuleKSTAttitudeComputer c=null;
            foreach(Part p in vessel.parts)foreach(PartModule pm in p.Modules)
            {
                var ac=pm as ModuleKSTAttitudeComputer;if(ac!=null){c=ac;nc++;}
                if(pm is ModuleKSTAttitudeController)na++;
            }
            if(nc!=1||na!=1){why="Need exactly 1 MEKF and 1 controller on vessel";return false;}
            computer=c;why="OK";return true;
        }
        private bool BasicContext()
        {
            return HighLogic.LoadedSceneIsFlight&&vessel!=null&&vessel==FlightGlobals.ActiveVessel&&
                vessel.loaded&&!vessel.packed&&vessel.IsControllable;
        }
        private bool ContextOk(out string why)
        {
            why="Vessel inactive / packed / not controllable";
            if(!BasicContext())return false;
            why="Time warp unsupported";if(Math.Abs(TimeWarp.CurrentRate-1f)>.001f)return false;
            why="Switch SAS off";if(vessel.ActionGroups[KSPActionGroup.SAS])return false;
            why="Switch RCS off";if(vessel.ActionGroups[KSPActionGroup.RCS])return false;
            why="Use an unpowered free-flight spacecraft";if(vessel.LandedOrSplashed)return false;
            // This is an identity/availability check; no pose is read.
            why="Control reference unavailable";if(vessel.ReferenceTransform==null)return false;
            why="MEKF unbound";if(computer==null||computer.vessel!=vessel)return false;
            why="OK";return true;
        }
        private bool CalibrationCurrent()
        {
            return calVessel!=null&&vessel!=null&&vessel==calVessel&&vessel.ReferenceTransform==calReference&&
                vessel.parts.Count==calPartCount&&computer==calComputer;
        }
        private bool ReadNav(out ControlNavigation n,out string why)
        {
            n=null;why="MEKF unavailable";
            if(computer==null)return false;
            if(!(maxControlExtrapolationSeconds>0&&maxControlExtrapolationSeconds<=.15&&
                controlAccelerationSigma_deg_s2>=0&&controlAccelerationSigma_deg_s2<=100&&
                maxPredicted3Sigma_arcsec>0&&maxPredicted3Sigma_arcsec<=300))
            {why="Invalid controller prediction settings";return false;}
            return computer.TryGetControlNavigation(Planetarium.GetUniversalTime(),maxControlExtrapolationSeconds,
                controlAccelerationSigma_deg_s2,maxPredicted3Sigma_arcsec,mode==Mode.Hold&&WantsAssistedGate(),out n,out why);
        }
        private void CaptureSession(ControlNavigation n)
        {session=n.ComputerSession;epoch=n.SensorEpoch;resetSerial=n.FilterResetSerial;lastTick=n.UT;ResetDisturbance();}
        private bool SameSession(ControlNavigation n)
        {return session==n.ComputerSession&&epoch==n.SensorEpoch&&resetSerial==n.FilterResetSerial;}
        private bool RateErrorOk(ControlNavigation n,Q4 q,out string why)
        {
            why="Invalid rate/error limit";
            if(!(maxMeasuredRate_deg_s>0&&maxMeasuredRate_deg_s<=30&&maxTargetError_deg>0&&maxTargetError_deg<=180))return false;
            why="Measured rate exceeded";if(Math.Sqrt(n.Rate.Norm2)>maxMeasuredRate_deg_s*NavMath.RadPerDeg)return false;
            why="Target error exceeded";if(Q4.DistanceDeg(n.Attitude,q)>maxTargetError_deg)return false;
            why="OK";return true;
        }
        private void Subscribe()
        {
            if(subscribed==vessel)return;
            Unsubscribe();subscribed=vessel;subscribed.OnFlyByWire+=Fly;
        }
        private void Unsubscribe()
        {
            if(subscribed!=null)subscribed.OnFlyByWire-=Fly;
            subscribed=null;
        }
        private void Stop(string reason)
        {
            bool wasActive=mode!=Mode.Off;
            FinishBurn(reason); // cut throttle before log or unsubscription
            MissionOnControllerStop(reason);
            if(wasActive)WriteSafe("STOP",null,null,new V3(),reason);
            if(mode==Mode.Calibrate){effectiveness=null;calibrationStatus="Calibration incomplete";}
            mode=Mode.Off;Unsubscribe();lastTick=double.NaN;controllerStatus=reason;
            accelerationHistory.Clear();ResetDisturbance();ResetNetCovariance();assisted=null;predictionApplied=false;
            rateSelection=null;rateSelectionUT=double.NaN;
            ratePredictionDisplay=RatePredictionMode()+" / waiting";rateDisplay="--";
            assistedCovariance=null;covarianceApplied=false;lastTargetUT=double.NaN;
            covarianceDisplay=(useAssistedCovarianceForValidity?"Assisted":"Legacy")+" gate / waiting";
            predictionReason="NOT_HOLDING";predictionDisplay=PredictionMode()+" / waiting";
            if(guidance is OrbitalAttitudeGuidance){orbitalStatus="Stopped: "+reason;orbitalNoseError=orbitalRateDisplay="--";}
            if(guidance is ManeuverNodeGuidance)ClearNodeDiagnostics("Stopped: "+reason);
            guidance=null;referenceValid=false;guidanceDisplay="Off";
            commandDisplay="--";controlError="--";
            ClearBurn();
            if(wasActive)CloseLog();
        }
        private void Update()
        {
            MissionTick();
            if(burnExecution!=null&&BurnThrottleKeys()){Stop("Pilot throttle override");return;}
            if(calVessel!=null&&!MissionAllowPackedCalibration()&&(!BasicContext()||!CalibrationCurrent()))
            {
                if(mode!=Mode.Off)Stop("Vessel/control reference changed");
                effectiveness=null;calVessel=null;calReference=null;calComputer=null;calibrationStatus="Recalibration required";
            }
            if(mode!=Mode.Off)
            {
                string why;if(!ContextOk(out why))Stop(why);
            }
        }
        private static V3 Axis(int i)
        {return i==0?new V3(1,0,0):i==1?new V3(0,1,0):new V3(0,0,1);}
        private static string AxisName(int i){return i==0?"Pitch":i==1?"Yaw":"Roll";}
        private void BeginPhase(int value,double now)
        {phase=value;phaseStart=now;lastFitSample=double.NaN;fit=value==0?null:new PulseRateFit();}
        private bool CalibrationCommand(ControlNavigation n,out V3 command,out string reason)
        {
            command=new V3();reason="Calibration limit exceeded";
            if(Math.Sqrt(n.Rate.Norm2)>maxCalRate)return false;
            double elapsed=n.UT-phaseStart;
            if(phase!=0)
            {
                // Record each distinct gyro sample using its interval midpoint;
                // omit edge samples where the command may have just changed.
                const double edge=.06;
                if(n.SampleUT!=lastFitSample&&n.SampleStartUT>=phaseStart+edge&&
                    n.SampleUT<=phaseStart+pulseDuration-edge)
                {
                    fit.Add((n.SampleStartUT+n.SampleUT)*.5-phaseStart,n.Rate);lastFitSample=n.SampleUT;
                }
                if(elapsed>=pulseDuration)
                {
                    V3 slope;reason="Insufficient timed gyro samples for "+AxisName(calAxis);
                    if(!fit.TrySlope(out slope))return false;
                    if(phase==1){positiveSlope=slope;BeginPhase(2,n.UT);}
                    else
                    {
                        V3 col;reason="Weak/asymmetric "+AxisName(calAxis)+" wheel response; adjust pulse";
                        if(!PulseRateFit.TryColumn(positiveSlope,slope,pulse,pulseDuration,out col))return false;
                        columns[calAxis]=col;calAxis++;BeginPhase(0,n.UT);
                    }
                }
            }
            else if(elapsed>=settleDuration)
            {
                reason="Residual rate after pulse; despin / reduce pulse";
                if(Math.Sqrt(n.Rate.Norm2)>startRate)return false;
                if(calAxis==3)
                {
                    try{effectiveness=new ControlEffectiveness(columns[0],columns[1],columns[2]);}
                    catch(Exception ex){reason="Calibration rejected: "+ex.Message;return false;}
                    calibrationStatus=string.Format(CultureInfo.InvariantCulture,"Ready | B condition {0:F2}",effectiveness.Condition);
                    controllerStatus="Calibration complete; engage hold";
                    Debug.Log("[KST controller] B deg/s^2 per command: pitch "+VText(effectiveness.Pitch*(1/NavMath.RadPerDeg))+
                        ", yaw "+VText(effectiveness.Yaw*(1/NavMath.RadPerDeg))+", roll "+VText(effectiveness.Roll*(1/NavMath.RadPerDeg)));
                    WriteSafe("CAL_DONE",n,null,new V3(),"Calibration complete");
                    // Preserve the calibrated matrix while releasing authority.
                    mode=Mode.Off;Unsubscribe();lastTick=double.NaN;CloseLog();
                    reason="DONE";return true;
                }
                BeginPhase(1,n.UT);
            }
            if(phase!=0)command=Axis(calAxis)*(phase==1?pulse:-pulse);
            controllerStatus=phase==0?"Calibrating: settle":"Calibrating "+AxisName(calAxis)+(phase==1?" +":" -");
            reason="OK";return true;
        }
        private void Fly(FlightCtrlState st)
        {
            if(mode==Mode.Off)return;
            bool ownedBurn=burnExecution!=null,throttleTickFinished=false;
            try
            {
                string why;ControlNavigation n;
                if(!ContextOk(out why)){Stop(why);return;}
                if(!CalibrationCurrent()){effectiveness=null;calibrationStatus="Recalibration required";Stop("Control reference / vessel changed");return;}
                // Incoming control state is player/other-controller input.
                // Rotation only except for the explicitly armed burn mode.
                // Translation is always left as received.
                if(!(manualOverrideThreshold>0&&manualOverrideThreshold<=.5f)){Stop("Invalid override threshold");return;}
                if(Math.Abs(st.pitch)>manualOverrideThreshold||Math.Abs(st.yaw)>manualOverrideThreshold||
                    Math.Abs(st.roll)>manualOverrideThreshold){Stop("Pilot or conflicting control input");return;}
                if(BurnPilotOverride(st)){Stop(ownedBurn?"Pilot/conflicting throttle input":"Throttle active");return;}
                if(!ReadNav(out n,out why)){Stop("Navigation: "+why);return;}
                if(!SameSession(n)){Stop("Navigation session reset");return;}
                if(n.UT<lastTick-1e-6||n.UT-lastTick>.15){Stop("Control timing discontinuity");return;}
                lastTick=n.UT;
                V3 command;ControlOutput o=null;
                rateDisplay=VText(n.Rate*(1/NavMath.RadPerDeg));
                if(mode==Mode.Calibrate)
                {
                    if(!CalibrationCommand(n,out command,out why)){Stop(why);return;}
                    if(mode==Mode.Off)return;
                }
                else
                {
                    if(guidance==null){Stop("Guidance unavailable");return;}
                    referenceValid=false;
                    if(ownedBurn&&!ObserveAutomaticBurn(n.UT,out why))
                    {Stop(why);return;}
                    AttitudeReference r=EvaluateBurnReference(n.UT);
                    r.Validate(n.UT,tuning);
                    reference=r;referenceValid=true;target=r.Attitude;
                    var orbital=guidance as OrbitalAttitudeGuidance;
                    if(orbital!=null)guideGoal=orbital.LastGoal.Q;
                    var node=guidance as ManeuverNodeGuidance;
                    if(node!=null)guideGoal=node.Goal;
                    targetDisplay=QText(target);UpdateGuidanceDisplay();
                    if(!RateErrorOk(n,target,out why)){Stop(why);return;}
                    ObserveDisturbance(n);
                    if(!PreparePrediction(n,false,out why))
                    {WriteSafe("PRED_REJECT",n,null,new V3(),why);Stop(why);return;}
                    if(!RateErrorOk(n,target,out why)){Stop(why);return;}
                    if(orbital!=null)UpdateOrbitDiagnostics(n.Attitude);
                    if(!PrepareRateFeedback(n,out why))
                    {WriteSafe("RATE_REJECT",n,null,new V3(),why);Stop(why);return;}
                    if(node!=null){UpdateNodeDiagnostics(n);UpdateVectorBurnDiagnostics(n);}
                    V3 feedbackRate=rateSelection.Feedback;
                    rateDisplay=VText(feedbackRate*(1/NavMath.RadPerDeg));
                    // Same feedback rate in the inner rate loop AND the
                    // transported-reference acceleration cross term.
                    o=KSTQuaternionController.Compute(n.Attitude,target,feedbackRate,
                        guidanceFeedforward?reference.Rate:new V3(),
                        guidanceFeedforward?reference.Acceleration:new V3(),effectiveness,tuning);
                    PrepareDisturbance(n,o);
                    command=o.Command;controlError=o.ErrorDeg.ToString("F4",CultureInfo.InvariantCulture);
                    controllerStatus=o.CommandLimited?"Tracking (command limited)":
                        node!=null?(reference.Complete?(nodeReady?"Maneuver aligned (coast only)":"Settling maneuver alignment"):"Capturing maneuver node"):
                        orbital!=null?(reference.Complete?"Following orbital frame":"Capturing orbital frame"):
                        reference.Complete?"Holding inertial target":"Tracking planned attitude";
                }
                if(!NavMath.Finite(command)){Stop("Nonfinite command");return;}
                if(ownedBurn)
                {
                    if(!StepAutomaticBurn(n,o,out why))
                    {
                        ZeroBurnThrottle();st.mainThrottle=0;
                        WriteSafe("HOLD",n,o,new V3(),why);
                        Stop(why);return;
                    }
                    if(!NavMath.Finite(burnExecution.Command)||burnExecution.Command<0||burnExecution.Command>1)
                    {Stop("Invalid automatic throttle");return;}
                    st.mainThrottle=(float)burnExecution.Command;
                    burnLoggedThrottle=st.mainThrottle;
                    RecordNetThrottle(n.UT,st.mainThrottle);
                }
                st.pitch=(float)command.X;st.yaw=(float)command.Y;st.roll=(float)command.Z;
                if(mode==Mode.Hold)
                {
                    // Record the actual float command, not the requested
                    // acceleration or the command computed before limiting.
                    command=new V3(st.pitch,st.yaw,st.roll);
                    V3 appliedAcceleration=effectiveness.Apply(command);
                    accelerationHistory.Record(n.UT,appliedAcceleration);
                    RecordDisturbanceCommand(n.UT,appliedAcceleration);
                }
                commandDisplay=VText(command);
                DashboardCapture(n,o,command); // observational, independent of CSV logging
                WriteSafe(mode==Mode.Calibrate?"CAL":"HOLD",n,o,command,controllerStatus);
                throttleTickFinished=true;
            }
            catch(Exception ex){Stop("Controller error: "+ex.Message);Debug.LogWarning("[KST controller] "+ex);}
            finally
            {
                // All early returns / exceptions in an owned tick lay down
                // zero throttle on the very same FlightCtrlState if aborted.
                if(ownedBurn&&(!throttleTickFinished||burnExecution==null||burnExecution.Terminal))st.mainThrottle=0;
            }
        }

        private static readonly CultureInfo IC=CultureInfo.InvariantCulture;
        private static string Num(double x){return x.ToString("R",IC);}
        private static string Txt(string s){return "\""+(s??"").Replace("\"","\"\"")+"\"";}
        private static string VText(V3 v){return string.Format(IC,"[{0:F4}, {1:F4}, {2:F4}]",v.X,v.Y,v.Z);}
        private static string QText(Q4 q){return string.Format(IC,"[{0:F7}, {1:F7}, {2:F7}, {3:F7}]",q.W,q.X,q.Y,q.Z);}
        private static string VCsv(V3 v){return Num(v.X)+","+Num(v.Y)+","+Num(v.Z);}
        private static string QCsv(Q4 q){return Num(q.W)+","+Num(q.X)+","+Num(q.Y)+","+Num(q.Z);}
        // Log symmetric attitude covariance in arcsec^2, w.r.t. each
        // corresponding nominal quaternion's right-tangent error.
        private static string CovCsv(double[,] p)
        {
            if(p==null)return "NaN,NaN,NaN,NaN,NaN,NaN";
            double f=3600/NavMath.RadPerDeg;f*=f;
            return Num(p[0,0]*f)+","+Num(p[0,1]*f)+","+Num(p[0,2]*f)+","+
                Num(p[1,1]*f)+","+Num(p[1,2]*f)+","+Num(p[2,2]*f);
        }
        private static readonly V3 Nan3=new V3(double.NaN,double.NaN,double.NaN);
        private static readonly Q4 Nan4=new Q4(double.NaN,double.NaN,double.NaN,double.NaN);
        private void WriteSafe(string type,ControlNavigation n,ControlOutput o,V3 command,string reason)
        {
            if(!logController)return;
            try
            {
                if(log==null)
                {
                    string dir=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");
                    Directory.CreateDirectory(dir);
                    log=new StreamWriter(Path.Combine(dir,"KST_"+DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",IC)+"_"+GetInstanceID()+".control.csv"));logRows=0;
                    log.WriteLine("Event,Mode,Reason,UT_s,SampleStartUT_s,SampleUT_s,LastOpticalUT_s,Extrap_s,Sample3Sigma_arcsec,Predicted3Sigma_arcsec,SensorEpoch,ComputerSession,FilterResetSerial,Sequence,EstimateQw,EstimateQx,EstimateQy,EstimateQz,SampleQw,SampleQx,SampleQy,SampleQz,TargetQw,TargetQx,TargetQy,TargetQz,MeasuredX_deg_s,MeasuredY_deg_s,MeasuredZ_deg_s,BiasX_deg_h,BiasY_deg_h,BiasZ_deg_h,RateX_deg_s,RateY_deg_s,RateZ_deg_s,ErrorX_deg,ErrorY_deg,ErrorZ_deg,Error_deg,DesiredRateX_deg_s,DesiredRateY_deg_s,DesiredRateZ_deg_s,DesiredAccelX_deg_s2,DesiredAccelY_deg_s2,DesiredAccelZ_deg_s2,PitchCmd,YawCmd,RollCmd,RateLimited,AccelLimited,CommandLimited,CalAxis,CalPhase,CalFitSamples,BPitchX_deg_s2,BPitchY_deg_s2,BPitchZ_deg_s2,BYawX_deg_s2,BYawY_deg_s2,BYawZ_deg_s2,BRollX_deg_s2,BRollY_deg_s2,BRollZ_deg_s2,BCondition,PredictionMode,PredictionStatus,PredictionApplied,ConstantRateQw,ConstantRateQx,ConstantRateQy,ConstantRateQz,AssistedQw,AssistedQx,AssistedQy,AssistedQz,PredictionCorrection_arcsec,EndRateCorrectionX_deg_s,EndRateCorrectionY_deg_s,EndRateCorrectionZ_deg_s,CommandAlignment_s,AccelerationModelScale,CovarianceGate,CovarianceStatus,CovarianceApplied,ConstantRate3Sigma_arcsec,Assisted3Sigma_arcsec,ResidualAccelerationSigma_deg_s2,PeakModelAcceleration_deg_s2,OnsetGuard,StateSigma_arcsec,GyroSigma_arcsec,ModelSigma_arcsec,BiasWalkSigma_arcsec,SamplePxx_arcsec2,SamplePxy_arcsec2,SamplePxz_arcsec2,SamplePyy_arcsec2,SamplePyz_arcsec2,SamplePzz_arcsec2,AssistedPxx_arcsec2,AssistedPxy_arcsec2,AssistedPxz_arcsec2,AssistedPyy_arcsec2,AssistedPyz_arcsec2,AssistedPzz_arcsec2,GuidanceMode,GuidanceStartUT_s,GuidanceDuration_s,GuidanceProgress,GuidanceComplete,GoalQw,GoalQx,GoalQy,GoalQz,ReferenceRateX_deg_s,ReferenceRateY_deg_s,ReferenceRateZ_deg_s,ReferenceAccelX_deg_s2,ReferenceAccelY_deg_s2,ReferenceAccelZ_deg_s2,GuidanceFeedforward,TransportedRateX_deg_s,TransportedRateY_deg_s,TransportedRateZ_deg_s,TransportedAccelX_deg_s2,TransportedAccelY_deg_s2,TransportedAccelZ_deg_s2,AccelFeedforwardApplied,RatePredictionMode,RatePredictionStatus,RatePredictionCandidateValid,RatePredictionApplied,RateMidpointAge_s,FutureRateCorrectionX_deg_s,FutureRateCorrectionY_deg_s,FutureRateCorrectionZ_deg_s,ControlRateCorrectionX_deg_s,ControlRateCorrectionY_deg_s,ControlRateCorrectionZ_deg_s,AssistedRateX_deg_s,AssistedRateY_deg_s,AssistedRateZ_deg_s,FeedbackRateX_deg_s,FeedbackRateY_deg_s,FeedbackRateZ_deg_s"+OrbitLogHeader+NodeLogHeader+BurnLogHeader+DisturbanceLogHeader+NetPredictionLogHeader+NetCovarianceLogHeader+VectorBurnLogHeader+FiniteOrbitLogHeader+AutonomousLogHeader+MissionControllerLogHeader);
                }
                double d=1/NavMath.RadPerDeg;
                bool predictionRow=n!=null&&mode==Mode.Hold&&(type=="HOLD"||type=="TARGET"||type=="PRED_REJECT"||type=="RATE_REJECT");
                AccelerationPrediction p=predictionRow?assisted:null;
                ControlCovarianceResult pc=predictionRow?assistedCovariance:null;
                bool hasRef=predictionRow&&referenceValid&&guidance!=null&&Math.Abs(reference.UT-n.UT)<=1e-6;
                var plan=hasRef?guidance as QuinticAttitudeSlew:null;
                var orbital=hasRef?guidance as OrbitalAttitudeGuidance:null;
                var node=hasRef?guidance as ManeuverNodeGuidance:null;
                bool rateRow=predictionRow&&rateSelection!=null&&Math.Abs(rateSelectionUT-n.UT)<=1e-6&&
                    (type=="HOLD"||type=="RATE_REJECT");
                bool hasRateCandidate=rateRow&&rateSelection.HasCandidate;
                bool feedbackUsed=rateRow&&type=="HOLD"&&o!=null;
                log.WriteLine(string.Join(",",new[]{Txt(type),Txt(mode.ToString()),Txt(reason),Num(n==null?Planetarium.GetUniversalTime():n.UT),
                    Num(n==null?double.NaN:n.SampleStartUT),Num(n==null?double.NaN:n.SampleUT),Num(n==null?double.NaN:n.LastOpticalUT),
                    Num(n==null?double.NaN:n.ExtrapolatedSeconds),Num(n==null?double.NaN:n.Sample3SigmaArcsec),Num(n==null?double.NaN:n.Predicted3SigmaArcsec),
                    (n==null?-1:n.SensorEpoch).ToString(IC),(n==null?-1:n.ComputerSession).ToString(IC),(n==null?-1:n.FilterResetSerial).ToString(IC),(n==null?-1:n.Sequence).ToString(IC),
                    QCsv(n==null?Nan4:n.Attitude),QCsv(n==null?Nan4:n.SampleAttitude),QCsv(mode==Mode.Hold?target:Nan4),
                    VCsv(n==null?Nan3:n.MeasuredRate*d),VCsv(n==null?Nan3:n.Bias*(d*3600)),VCsv(n==null?Nan3:n.Rate*d),
                    VCsv(o==null?Nan3:o.RotationError*d),Num(o==null?double.NaN:o.ErrorDeg),
                    VCsv(o==null?Nan3:o.DesiredRate*d),VCsv(o==null?Nan3:o.DesiredAcceleration*d),VCsv(command),
                    o!=null&&o.RateLimited?"1":"0",o!=null&&o.AccelerationLimited?"1":"0",o!=null&&o.CommandLimited?"1":"0",
                    (mode==Mode.Calibrate?calAxis:-1).ToString(IC),(mode==Mode.Calibrate?phase:-1).ToString(IC),(fit==null?0:fit.Count).ToString(IC),
                    VCsv(effectiveness==null?Nan3:effectiveness.Pitch*d),VCsv(effectiveness==null?Nan3:effectiveness.Yaw*d),
                    VCsv(effectiveness==null?Nan3:effectiveness.Roll*d),Num(effectiveness==null?double.NaN:effectiveness.Condition),
                    Txt(PredictionMode()),Txt(predictionRow?predictionReason:"NOT_HOLDING"),
                    predictionRow&&predictionApplied?"1":"0",QCsv(predictionRow?constantRateAttitude:Nan4),
                    QCsv(p==null?Nan4:p.Attitude),Num(p==null?double.NaN:p.CorrectionArcsec),
                    VCsv(p==null?Nan3:p.EndRateCorrection*d),Num(accelerationCommandAlignmentSeconds),Num(accelerationModelScale),
                    Txt(predictionRow&&covarianceApplied?"ASSISTED":"LEGACY"),Txt(predictionRow?covarianceReason:"NOT_HOLDING"),
                    predictionRow&&covarianceApplied?"1":"0",Num(n==null?double.NaN:predictionRow?constantRate3Sigma:n.Predicted3SigmaArcsec),
                    Num(pc==null?double.NaN:pc.ThreeSigmaArcsec),Num(pc==null?double.NaN:pc.ResidualSigmaRadS2*d),
                    Num(p==null?double.NaN:p.PeakAccelerationRadS2*d),predictionRow&&onsetGuard?"1":"0",
                    Num(pc==null?double.NaN:pc.StateSigmaArcsec),Num(pc==null?double.NaN:pc.GyroSigmaArcsec),
                    Num(pc==null?double.NaN:pc.ModelSigmaArcsec),Num(pc==null?double.NaN:pc.BiasSigmaArcsec),
                    CovCsv(n==null?null:n.SampleCovariance),CovCsv(pc==null?null:pc.AttitudeCovariance),
                    Txt(hasRef?guidance.Kind:"NONE"),Num(hasRef?guidance.StartUT:double.NaN),
                    Num(node!=null?node.Duration:orbital!=null?orbital.Duration:plan==null?double.NaN:plan.Duration),Num(hasRef?reference.Progress:double.NaN),
                    hasRef&&reference.Complete?"1":"0",QCsv(hasRef?guideGoal:Nan4),
                    VCsv(hasRef?reference.Rate*d:Nan3),VCsv(hasRef?reference.Acceleration*d:Nan3),
                    hasRef&&guidanceFeedforward?"1":"0",
                    VCsv(o==null?Nan3:o.ReferenceRateCurrent*d),VCsv(o==null?Nan3:o.ReferenceAccelerationCurrent*d),
                    o!=null&&o.AccelerationFeedforwardApplied?"1":"0",
                    Txt(RatePredictionMode()),Txt(rateRow?rateSelection.Status:"NOT_EVALUATED"),
                    hasRateCandidate?"1":"0",feedbackUsed&&rateSelection.Applied?"1":"0",
                    Num(n==null?double.NaN:(n.UT-n.SampleUT)+.5*(n.SampleUT-n.SampleStartUT)),
                    VCsv(hasRateCandidate?p.FutureRateCorrection*d:Nan3),
                    VCsv(hasRateCandidate?p.ControlRateCorrection*d:Nan3),
                    VCsv(hasRateCandidate?rateSelection.Candidate*d:Nan3),
                    VCsv(feedbackUsed?rateSelection.Feedback*d:Nan3)})+","+OrbitLogCsv(n,hasRef)+","+NodeLogCsv(n,hasRef)+","+BurnLogCsv()+","+DisturbanceLogCsv(n,o,command)+","+NetPredictionLogCsv(n,predictionRow)+","+NetCovarianceLogCsv(n,predictionRow)+","+VectorBurnLogCsv(n,hasRef)+","+FiniteOrbitLogCsv()+","+AutonomousLogCsv()+","+MissionControllerLogCsv());
                if(++logRows%25==0||type=="STOP"||type=="CAL_DONE")log.Flush();
            }
            catch(Exception ex){logController=false;CloseLog();Debug.LogWarning("[KST controller] log: "+ex.Message);}
        }
        private void CloseLog(){if(log!=null){log.Dispose();log=null;}}
        private void OnDisable(){Stop("Controller disabled");MissionShutdown();CloseLog();effectiveness=null;calVessel=null;}
        private void OnDestroy(){if(burnExecution!=null||MissionOwnsSequence)Stop("Controller destroyed");MissionShutdown();Unsubscribe();CloseLog();}
    }
}
