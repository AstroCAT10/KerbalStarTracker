using System;
using System.Collections.Generic;
using System.Globalization;
using System.Reflection;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField(isPersistant=true)] public bool dashboardCompactPAW=true;
        private readonly List<BaseField> dashboardPAWFields=new List<BaseField>();
        private readonly List<BaseEvent> dashboardPAWEvents=new List<BaseEvent>();
        private bool dashboardPAWInitialized,dashboardShowDiagnostics;
        internal bool DashboardFlight {get{return BasicContext()&&Math.Abs(TimeWarp.CurrentRate-1f)<=.001f;}}
        internal bool DashboardMissionPending {get{return MissionOwnsSequence||(mission!=null&&mission.Phase==OrbitMissionPhase.Suspended);}}
        internal bool DashboardBusy {get{return mode!=Mode.Off||burnExecution!=null||DashboardMissionPending;}}
        internal bool DashboardCanEdit {get{return DashboardFlight&&!DashboardBusy&&!DashboardSensorCalibrationBusy();}}
        internal bool DashboardCanRetarget {get{return DashboardFlight&&!DashboardMissionPending&&burnExecution==null&&mode!=Mode.Calibrate&&!DashboardSensorCalibrationBusy();}}
        private bool DashboardSensorCalibrationBusy()
        {
            if(vessel==null)return false;
            foreach(Part p in vessel.parts)foreach(PartModule m in p.Modules)
            {var c=m as ModuleKSTAttitudeComputer;if(c!=null&&c.DashboardCalibrationBusy)return true;}
            return false;
        }

        private void DashboardInitPAW()
        {
            if(dashboardPAWInitialized)return;
            dashboardPAWInitialized=true;
            try
            {
            // Remember the existing flight PAW entries, including those in
            // other controller partials. Do not modify editor fields/actions.
            foreach(FieldInfo f in GetType().GetFields(BindingFlags.Public|BindingFlags.Instance))
                if(Attribute.IsDefined(f,typeof(KSPField)))
                {
                    BaseField field=Fields[f.Name];if(field!=null&&field.guiActive)dashboardPAWFields.Add(field);
                }
            foreach(MethodInfo m in GetType().GetMethods(BindingFlags.Public|BindingFlags.Instance))
                if(Attribute.IsDefined(m,typeof(KSPEvent)))
                {
                    if(m.Name=="OpenKSTDashboard"||m.Name=="ToggleDashboardPAW"||
                       m.Name=="Disengage"||m.Name=="AbortOrbitMission"||m.Name=="AbortAutomaticBurn")continue;
                    BaseEvent e=Events[m.Name];if(e!=null&&e.guiActive)dashboardPAWEvents.Add(e);
                }
            DashboardApplyPAW();
            }
            catch(Exception ex)
            {
                dashboardCompactPAW=false;
                foreach(var f in dashboardPAWFields)f.guiActive=true;
                foreach(var e in dashboardPAWEvents)e.guiActive=true;
                Debug.LogWarning("[KST dashboard] Legacy PAW retained: "+ex.Message);
            }
        }
        private void DashboardApplyPAW()
        {
            foreach(var f in dashboardPAWFields)f.guiActive=!dashboardCompactPAW;
            foreach(var e in dashboardPAWEvents)e.guiActive=!dashboardCompactPAW;
            Events[nameof(ToggleDashboardPAW)].guiName=dashboardCompactPAW?"Show legacy controller controls":"Compact controller controls";
        }
        [KSPEvent(guiActive=true,guiName="Open KST flight dashboard",active=true)]
        public void OpenKSTDashboard(){KSTFlightDashboard.Open(vessel);}
        [KSPEvent(guiActive=true,guiName="Show legacy controller controls",active=true)]
        public void ToggleDashboardPAW(){dashboardCompactPAW=!dashboardCompactPAW;DashboardApplyPAW();MonoUtilities.RefreshContextWindows(part);}

        internal readonly KSTDashboardHistory DashboardHistory=new KSTDashboardHistory();
        // Called in Fly after an accepted command. No logging dependency,
        // no Unity orientation reads, no allocations per sample, no mutations
        // of navigation or control output.
        private void DashboardCapture(ControlNavigation n,ControlOutput o,V3 command)
        {
            if(!DashboardHistory.Recording)return;
            try
            {
            var s=new KSTDashboardSample {
                UT=n.UT,Error=o==null?double.NaN:o.ErrorDeg*3600,
                SampleSigma=n.Sample3SigmaArcsec,PredictedSigma=n.Predicted3SigmaArcsec,
                SigmaLimit=maxPredicted3Sigma_arcsec,OpticalAge=n.UT-n.LastOpticalUT,
                RateX=n.Rate.X/NavMath.RadPerDeg,RateY=n.Rate.Y/NavMath.RadPerDeg,RateZ=n.Rate.Z/NavMath.RadPerDeg,
                Pitch=command.X,Yaw=command.Y,Roll=command.Z,
                Delivered=double.NaN,Remaining=double.NaN,Cross=double.NaN,Throttle=double.NaN,
                Session=n.ComputerSession,Epoch=n.SensorEpoch,Reset=n.FilterResetSerial
            };
            if(burnExecution!=null)
            {
                s.Delivered=burnExecution.DeliveredAlong;s.Remaining=Math.Sqrt(burnExecution.Remaining.Norm2);
                s.Cross=burnExecution.CrossError;s.Throttle=burnExecution.Command;
            }
            DashboardHistory.Add(s);
            }
            catch(Exception){DashboardHistory.Recording=false;} // UI failure is not a control fault
        }
        private string DashboardNavStatus(out bool ready)
        {
            ready=false;
            if(!DashboardFlight)return "Awaiting active, controllable 1x physics";
            ModuleKSTAttitudeComputer c=null;int nc=0,ng=0,na=0;
            foreach(Part p in vessel.parts)foreach(PartModule m in p.Modules)
            {
                if(m is ModuleKSTGyroscope)ng++;
                if(m is ModuleKSTAttitudeController)na++;
                var ac=m as ModuleKSTAttitudeComputer;if(ac!=null){c=ac;nc++;}
            }
            if(nc!=1||ng!=1||na!=1)return "Need exactly one gyro, MEKF and controller";
            Q4 q;double ut;
            // This API reads the published estimate; unlike TryGetControlNavigation,
            // it does not drain gyro queues or reset the filter.
            try{ready=c.TryGetFusedAttitude(c.maxGyroAgeSeconds,out q,out ut);}
            catch(Exception){ready=false;}
            return c.fusionStatus;
        }
        private float dashboardReadinessAt=-1;
        private bool dashboardNavReady,dashboardMountReady;
        private string dashboardNav="Waiting for navigation",dashboardMount="Measure or configure";
        private void DashboardRefreshReadiness()
        {
            if(Time.realtimeSinceStartup<dashboardReadinessAt)return;
            dashboardReadinessAt=Time.realtimeSinceStartup+.35f;
            dashboardNav=DashboardNavStatus(out dashboardNavReady);
            dashboardMountReady=false;
            if(DashboardFlight)dashboardMountReady=OrbitMountIdentityReady(out dashboardMount);
            else dashboardMount="Validation deferred until 1x physics";
        }
        internal void DashboardDraw(KSTDashboardUI ui,int tab)
        {
            bool edit=DashboardCanEdit,retarget=DashboardCanRetarget;
            DashboardRefreshReadiness();
            bool ready=dashboardNavReady&&DashboardFlight;string nav=dashboardNav;
            bool wheels=effectiveness!=null&&CalibrationCurrent();
            bool stock=DashboardFlight&&!vessel.ActionGroups[KSPActionGroup.SAS]&&!vessel.ActionGroups[KSPActionGroup.RCS]&&!vessel.LandedOrSplashed;
            string mountWhy=dashboardMount;bool mounting=dashboardMountReady&&DashboardFlight;
            bool control=retarget&&ready&&wheels&&stock;
            bool orbit=edit&&ready&&wheels&&stock&&mounting;
            if(tab==0)
            {
                ui.Section("Flight readiness");
                ui.Check("Navigation",ready,nav);
                ui.Check("Reaction wheels",wheels,calibrationStatus);
                ui.Check("Orbital pointing mount",mounting,mountWhy);
                ui.Check("Flight context",stock,stock?"1x physics; SAS and RCS off":"Need controllable free flight at 1x, SAS and RCS off");
                if(DashboardSensorCalibrationBusy())ui.Alert("Mounting calibration owns the spacecraft. Finish or cancel it in Hardware.",1);
                ui.Note("Readiness is a preliminary check. Original arming, timing, uncertainty, thrust and context checks still run on each command.");
                ui.Section("Current control");
                ui.Row("Guidance",guidanceDisplay);
                ui.Row("Estimated attitude error (deg)",controlError);
                ui.Row("Feedback rate (deg/s)",rateDisplay);
                ui.Row("Wheel commands (pitch, yaw, roll)",commandDisplay);
                ui.Row("Target quaternion (w, x, y, z)",targetDisplay);
                ui.Row("Mission",missionStatus,true);
                ui.Section("Commissioning");
                ui.Number("Calibration pulse",calibrationCommand,.005f,.25f,edit,v=>calibrationCommand=v);
                ui.Number("Pulse duration (s)",calibrationPulseSeconds,.35f,1.5f,edit,v=>calibrationPulseSeconds=v);
                if(ui.Button("Calibrate reaction wheels",edit&&ready&&stock))Calibrate();
                if(ui.Button("Measure & save pointing mount",edit)){MeasureOrbitMount();dashboardReadinessAt=-1;}
                ui.Row("Mount survey",orbitalMountDisplay,true);
                ui.Row("Mount status",orbitalStatus,true);
                if(ui.Confirm("Clear saved pointing mount","Clear the saved mechanical survey?",edit&&!string.IsNullOrEmpty(orbitalSurveyQuaternion))){ClearOrbitSurvey();dashboardReadinessAt=-1;}
                if(ui.Button(dashboardCompactPAW?"Show legacy part controls":"Use compact part controls",true))ToggleDashboardPAW();
            }
            else if(tab==1)
            {
                ui.Section("Inertial attitude hold");
                ui.Row("Guidance",guidanceDisplay,true);ui.Row("Estimated error (deg)",controlError);
                if(ui.Button("Hold current attitude",control))Hold();
                ui.Section("Relative slew");
                ui.Note("Each slew is relative to the current measured attitude. Custom axis weights define one rotation, not Euler angles.");
                ui.Number("Slew angle (deg)",slewAngleDegrees,-45,45,edit,v=>slewAngleDegrees=v);
                GUILayout.BeginHorizontal();
                if(ui.Button("Gyro X",control))SlewX();
                if(ui.Button("Gyro Y",control))SlewY();
                if(ui.Button("Gyro Z",control))SlewZ();
                GUILayout.EndHorizontal();
                ui.Number("Axis X weight",slewAxisX,-1,1,edit,v=>slewAxisX=v);
                ui.Number("Axis Y weight",slewAxisY,-1,1,edit,v=>slewAxisY=v);
                ui.Number("Axis Z weight",slewAxisZ,-1,1,edit,v=>slewAxisZ=v);
                ui.Number("Minimum smooth duration (s)",guidanceMinDurationSeconds,2,120,edit,v=>guidanceMinDurationSeconds=v);
                GUILayout.BeginHorizontal();
                if(ui.Button("Custom-axis slew",control))SlewCustom();
                if(ui.Button("Smooth custom-axis slew",control))PlanCustomSlew();
                GUILayout.EndHorizontal();
                ui.Section("Absolute inertial quaternion");
                ui.Number("Target w",targetW,-1,1,edit,v=>targetW=v);
                ui.Number("Target x",targetX,-1,1,edit,v=>targetX=v);
                ui.Number("Target y",targetY,-1,1,edit,v=>targetY=v);
                ui.Number("Target z",targetZ,-1,1,edit,v=>targetZ=v);
                GUILayout.BeginHorizontal();
                if(ui.Button("Hold configured q",control))HoldConfigured();
                if(ui.Button("Smooth slew to q",control))PlanConfiguredSlew();
                GUILayout.EndHorizontal();
            }
            else if(tab==2)
            {
                ui.Section("Orbital reference frame");
                ui.Check("Pointing mount",mounting,mountWhy);
                ui.Note("Choose a direction and roll. Preview before engaging.");
                string[] options={"Prograde","Retrograde","Normal","Anti-normal","Radial out","Radial in","Nadir","Zenith","Transverse","Anti-transverse"};
                for(int i=0;i<options.Length;i++)
                {
                    if(i%2==0)GUILayout.BeginHorizontal();
                    if(ui.Choice(options[i],orbitalTargetMode==i,edit))
                    {orbitalTargetMode=i;orbitalModeDisplay=((OrbitalPointing)i).ToString();orbitalStatus="Selected; preview or engage";}
                    if(i%2==1)GUILayout.EndHorizontal();
                }
                ui.Number("Orbital roll (deg)",orbitalRoll_deg,-180,180,edit,v=>orbitalRoll_deg=v);
                if(ui.Button("Measure & save pointing mount",edit)){MeasureOrbitMount();dashboardReadinessAt=-1;}
                GUILayout.BeginHorizontal();
                if(ui.Button("Preview orbital target",orbit))PreviewOrbit();
                if(ui.Button("Engage orbital guidance",orbit))EngageOrbitalGuidance();
                GUILayout.EndHorizontal();
                ui.Row("Orbital guidance",orbitalStatus,true);ui.Row("Nose error (deg)",orbitalNoseError);
                ui.Row("Target rate (deg/s)",orbitalRateDisplay);
                ui.Section("Stock maneuver node");
                ui.Number("Node roll (deg)",nodeRoll_deg,-180,180,edit,v=>nodeRoll_deg=v);
                GUILayout.BeginHorizontal();
                if(ui.Button("Preview maneuver node",orbit))PreviewManeuverNode();
                if(ui.Button("Engage node guidance",orbit))EngageManeuverNode();
                GUILayout.EndHorizontal();
                ui.Row("Maneuver guidance",nodeStatus,true);ui.Row("Delta-v (m/s)",nodeDeltaVDisplay);
                ui.Row("Time remaining (s)",nodeEtaDisplay);ui.Row("Readiness",nodeReadyDisplay,true);
                ui.Row("Nose / full attitude error (deg)",nodeNoseDisplay+" / "+nodeGoalDisplay);
                ui.Section("Automatic node burn");
                DrawDashboardBurnSettings(ui,edit);
                if(ui.Button("Preview automatic burn",orbit))PreviewAutomaticBurn();
                if(ui.Confirm("Arm automatic burn","Authorize automatic throttle for the current maneuver node?",orbit))ArmAutomaticBurn();
                DrawDashboardBurnStatus(ui);
            }
            else if(tab==3)
            {
                ui.Section("Mission status");
                ui.Alert(missionStatus,mission==null?0:mission.Phase==OrbitMissionPhase.Complete?2:
                    mission.Phase==OrbitMissionPhase.Aborted?3:mission.Phase==OrbitMissionPhase.Suspended?1:0);
                ui.Row("Verified / started legs",missionLegDisplay);
                ui.Row("Next event ETA (s)",missionETADisplay);
                ui.Row("Optical reacquisition",missionNavDisplay);
                if(mission!=null)
                {
                    ui.Progress("Delta-v budget (m/s)",mission.UsedDV+mission.LiveDV,mission.MaxDV);
                    ui.Progress("Mass expenditure (kg)",mission.UsedPropellant+mission.LivePropellant,mission.MaxPropellant);
                    if(!mission.AccountingValid)ui.Alert("Burn accounting invalid; inspect logs",3);
                }
                ui.Section("Orbital mission target");
                if(vessel.orbit!=null&&vessel.mainBody!=null)
                {
                    ui.Row("Current Pe / Ap altitude (km)",(vessel.orbit.PeA/1000).ToString("F3",IC)+" / "+(vessel.orbit.ApA/1000).ToString("F3",IC));
                    ui.Row("Current inclination (deg)",vessel.orbit.inclination.ToString("F4",IC));
                }
                if(ui.Toggle("Target apsides (otherwise preserve)",autoUseApsisTarget,edit))autoUseApsisTarget=!autoUseApsisTarget;
                ui.Number("Periapsis altitude (km)",autoTargetPe_km,0,20000,edit&&autoUseApsisTarget,v=>autoTargetPe_km=v);
                ui.Number("Apoapsis altitude (km)",autoTargetAp_km,0,20000,edit&&autoUseApsisTarget,v=>autoTargetAp_km=v);
                if(ui.Button("Set circular target (Ap = Pe)",edit&&autoUseApsisTarget))SetAutoCircularTarget();
                if(ui.Toggle("Target inclination (otherwise preserve)",autoUseInclination,edit))autoUseInclination=!autoUseInclination;
                ui.Number("Inclination (deg)",autoTargetInclination_deg,0,180,edit&&autoUseInclination,v=>autoTargetInclination_deg=v);
                ui.Section("Sequencing limits");
                if(ui.Toggle("Automatic on-rails warp",missionAutoWarp,edit))missionAutoWarp=!missionAutoWarp;
                ui.Number("Max warp multiplier",missionMaxWarp,5,100,edit&&missionAutoWarp,v=>missionMaxWarp=v);
                ui.Number("Mission delta-v budget (m/s)",missionMaxDV_m_s,25,2000,edit,v=>missionMaxDV_m_s=v);
                ui.Number("Mission mass budget (kg)",missionMaxPropellant_kg,5,2000,edit,v=>missionMaxPropellant_kg=v);
                DrawDashboardBurnSettings(ui,edit);
                bool algorithms=FiniteOrbitMode()=="ACTIVE"&&VectorBurnMode()=="ACTIVE";
                ui.Check("Mission algorithms",algorithms,"Finite orbit: "+FiniteOrbitMode()+" / Vector DV: "+VectorBurnMode());
                ui.Check("Pointing mount",mounting,mountWhy);
                if(ui.Button("Preview autonomous orbital plan",orbit))PreviewAutonomousOrbit();
                ui.Row("Plan",autoStatus,true);ui.Row("Legs / nominal total DV",autoPlanDisplay);
                ui.Row("Next leg",autoNextDisplay);ui.Row("Target orbit",autoTargetDisplay);
                ui.Row("Measured orbit",autoActualDisplay);ui.Row("Verification",autoOutcomeDisplay,true);
                if(ui.Confirm("Arm next leg only","Authorize one automatic orbital burn?",orbit&&algorithms))ArmAutonomousOrbit();
                if(ui.Confirm("Start autonomous mission","Authorize all planned burns and enabled time warp within the displayed budgets?",orbit&&algorithms))StartOrbitMission();
                GUILayout.BeginHorizontal();
                if(ui.Button("Suspend coast",mission!=null&&mission.Phase==OrbitMissionPhase.Coasting))SuspendOrbitMission();
                if(ui.Button("Resume mission",mission!=null&&mission.Phase==OrbitMissionPhase.Suspended&&DashboardFlight))ResumeOrbitMission();
                if(ui.Button("Abort mission",DashboardMissionPending,true))AbortOrbitMission();
                GUILayout.EndHorizontal();
                DrawDashboardBurnStatus(ui);
            }
            else if(tab==4)
            {
                ui.Section("Algorithm modes");
                ui.Note("OFF = disabled. SHADOW = calculate without applying. ACTIVE = apply when original guards permit. Changes require a disarmed controller.");
                ui.Mode("Attitude acceleration prediction",PredictionMode,edit,CyclePrediction);
                ui.Mode("Angular velocity prediction",RatePredictionMode,edit,CycleRatePrediction);
                if(ui.Toggle("Use assisted coast covariance gate",useAssistedCovarianceForValidity,edit))ToggleCovarianceGate();
                ui.Mode("Disturbance rejection",DisturbanceMode,edit,CycleDisturbanceRejection);
                ui.Mode("Disturbance-aware prediction",NetPredictionMode,edit,CycleNetPrediction);
                ui.Mode("Disturbance covariance",NetCovarianceMode,edit,CycleNetCovariance);
                ui.Mode("Closed-loop vector delta-v",VectorBurnMode,edit,CycleVectorBurnGuidance);
                ui.Mode("Finite-duration orbital targeting",FiniteOrbitMode,edit,CycleFiniteOrbitTargeting);
                if(ui.Toggle("Guidance feedforward",guidanceFeedforwardEnabled,edit))ToggleGuidanceFeedforward();
                ui.Section("Logging");
                if(ui.Toggle("Controller CSV",logController,true))ToggleLog();
                if(ui.Toggle("Mission CSV (next mission)",missionLogEnabled,edit))missionLogEnabled=!missionLogEnabled;
                ui.Note("Gyro, MEKF, optical, and calibration logs are in Hardware.");
                ui.Section("Controller tuning");
                ui.Number("Attitude gain (1/s)",attitudeGain,.01f,10,edit,v=>attitudeGain=v);
                ui.Number("Rate gain (1/s)",rateGain,.01f,25,edit,v=>rateGain=v);
                ui.Number("Max slew rate (deg/s)",maxSlewRate_deg_s,.01f,30,edit,v=>maxSlewRate_deg_s=v);
                ui.Number("Max acceleration (deg/s²)",maxAcceleration_deg_s2,.01f,100,edit,v=>maxAcceleration_deg_s2=v);
                ui.Number("Max normalized command",maxCommand,.01f,1,edit,v=>maxCommand=v);
                ui.Number("Max measured rate (deg/s)",maxMeasuredRate_deg_s,.01f,100,edit,v=>maxMeasuredRate_deg_s=v);
                ui.Number("Guidance rate fraction",guidanceRateFraction,.05f,.95f,edit,v=>guidanceRateFraction=v);
                ui.Number("Guidance acceleration fraction",guidanceAccelerationFraction,.05f,.95f,edit,v=>guidanceAccelerationFraction=v);
                ui.Number("Max predicted 3σ (arcsec)",maxPredicted3Sigma_arcsec,1,300,edit,v=>maxPredicted3Sigma_arcsec=v);
                ui.Note("The existing controller validates these settings at engagement. Runtime tuning is not persisted unless the underlying field was already persistent.");
                ui.Section("Algorithm diagnostic status");
                ui.Row("Attitude prediction",predictionDisplay,true);ui.Row("Rate prediction",ratePredictionDisplay,true);
                ui.Row("Coast covariance",covarianceDisplay,true);ui.Row("Disturbance rejection",disturbanceDisplay,true);
                ui.Row("Net prediction",netPredictionDisplay,true);ui.Row("Net covariance",netCovarianceDisplay,true);
                ui.Row("Vector guidance",vectorBurnDisplay,true);ui.Row("Finite orbit",finiteOrbitDisplay,true);
                if(ui.Toggle("Show all original diagnostic fields",dashboardShowDiagnostics,true))dashboardShowDiagnostics=!dashboardShowDiagnostics;
                if(dashboardShowDiagnostics)
                {
                    foreach(FieldInfo f in GetType().GetFields(BindingFlags.Public|BindingFlags.Instance))
                    {
                        if(f.FieldType!=typeof(string)||!Attribute.IsDefined(f,typeof(KSPField)))continue;
                        BaseField field=Fields[f.Name];if(field!=null&&dashboardPAWFields.Contains(field))
                            ui.Row(field.guiName,(string)f.GetValue(this),true);
                    }
                }
            }
            else ui.DrawTelemetry(DashboardHistory,Planetarium.GetUniversalTime(),DashboardBusy);
        }
        private void DrawDashboardBurnSettings(KSTDashboardUI ui,bool edit)
        {
            ui.Number("Max throttle (fraction)",burnMaxThrottle,.1f,1,edit,v=>burnMaxThrottle=v);
            ui.Number("Abort angular rate (deg/s)",burnAbortRate_deg_s,nodeReadyRate_deg_s,Math.Max(nodeReadyRate_deg_s,maxMeasuredRate_deg_s),edit,
                v=>burnAbortRate_deg_s=v);
            ui.Number("Abort nose error (deg)",burnAbortNoseError_deg,nodeReadyPointing_deg,5,edit,v=>burnAbortNoseError_deg=v);
            ui.Number("Abort full attitude error (deg)",burnAbortFullError_deg,nodeReadyAttitude_deg,5,edit,v=>burnAbortFullError_deg=v);
            ui.Note("Abort rate must not exceed the controller maximum measured rate. These are limits, not gains.");
        }
        private void DrawDashboardBurnStatus(KSTDashboardUI ui)
        {
            ui.Section("Burn execution");
            ui.Row("State",burnStatus,true);ui.Row("Time to ignition (s)",burnIgnitionDisplay);
            ui.Row("Estimated duration (s)",burnDurationDisplay);ui.Row("Delivered forward DV (m/s)",burnDeliveredDisplay);
            ui.Row("Remaining forward DV (m/s)",burnRemainingDisplay);ui.Row("Transverse error (m/s)",burnCrossDisplay);
            ui.Row("Throttle",burnThrottleDisplay);ui.Row("Finite orbit residual (m/s equiv.)",finiteOrbitErrorDisplay);
            if(ui.Button("Abort automatic burn",burnExecution!=null||DashboardMissionPending,true))
            {if(DashboardMissionPending)AbortOrbitMission();else AbortAutomaticBurn();}
        }
    }
}
