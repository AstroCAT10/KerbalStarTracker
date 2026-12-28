using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeComputer
    {
        // Independent gyro-only rate autopilot. No MEKF or mounting quaternion
        // is needed. Wheel response is identified by the existing bipolar
        // regression in the raw gyro frame, not the KSP vessel pose.
        [KSPField] public float handEyeDriveRate_deg_s=5.5f;
        [KSPField] public int handEyeDriveIntervals=48; // fixed mode only
        [KSPField] public bool handEyeDriveAdaptive=true;
        [KSPField] public int handEyeDriveFirstCheckIntervals=24;
        [KSPField] public int handEyeDriveMaxIntervals=48;
        [KSPField] public float handEyeDriveCheckpointTimeoutSeconds=45f;
        [KSPField] public int handEyeDriveBiasBlockIntervals=12;
        [KSPField] public float handEyeDriveTargetSigma_arcsec=8.5f;
        [KSPField] public float handEyeDriveTimeoutSeconds=1200f;
        [KSPField] public float handEyeDrivePulse=.03f;
        [KSPField] public float handEyeDrivePulseSeconds=.5f;
        [KSPField] public float handEyeDriveMaxCommand=.25f;
        [KSPField] public float handEyeDriveMaxAcceleration_deg_s2=3f;
        [KSPField] public float handEyeDriveRateGain=1.8f;
        [KSPField] public float handEyeDriveTolerance_deg_s=.3f;
        [KSPField] public float handEyeDriveOpticalTimeoutSeconds=5f;
        [KSPField] public float handEyeDriveLegTimeoutSeconds=28f;
        [KSPField] public float handEyeDriveOverrideThreshold=.08f;
        [KSPField(guiActive=true,guiName="Automatic calibration motion")]
        public string handEyeDriveStatus="Off";
        [KSPField(guiActive=true,guiName="Calibration rate command / error")]
        public string handEyeDriveRateStatus="--";

        [KSPField(guiActive=true,guiName="Calibration checkpoint")]
        public string handEyeCheckpointStatus="--";

        private enum DrivePhase{Off,Wait,PulsePlus,PulseMinus,PulseSettle,Ramp,Collect,Brake,Checkpoint}
        private DrivePhase drivePhase;
        private bool driveSession;
        private Vessel driveVessel;
        private Transform driveReference; // identity only, never read orientation
        private int driveAxis;
        private double drivePhaseUT,driveLegUT,driveCollectUT,driveStableUT,driveLastOpticalUT,driveLastTick;
        private double driveLastSampleUT;
        private long driveSequence;
        private V3 driveRate,drivePlus;
        private readonly V3[] driveColumns=new V3[3];
        private readonly List<GyroSample> driveSamples=new List<GyroSample>();
        private PulseRateFit drivePulseFit;
        private ControlEffectiveness driveMatrix;
        private string driveBrakeReason;
        private bool driveFitOnStop,driveResumeAfterFit;
        private HandEyeCheckpointPlan drivePlan;
        private int driveNextCheckpoint;
        private float driveCheckpointWallStart;
        private string driveCheckpointDiagnostic="";

        public void StartDrivenGyroMountCalibration(ModuleKSTOpticalTracker camera)
        {
            if(handEyeCamera!=null||calTarget!=null||drivePhase!=DrivePhase.Off)
            {camera.automaticGyroMountStatus="Cancel existing calibration first";return;}
            string why;
            if(!DriveContext(out why)){camera.automaticGyroMountStatus=why;return;}
            HandEyeCheckpointPlan plan;
            try{plan=new HandEyeCheckpointPlan(handEyeDriveAdaptive,handEyeDriveFirstCheckIntervals,
                handEyeDriveMaxIntervals,handEyeDriveIntervals,handEyeMinTraining,handEyeMinValidation);}
            catch(ArgumentException ex){camera.automaticGyroMountStatus=ex.Message;return;}
            if(!(handEyeDriveRate_deg_s>=1&&handEyeDriveRate_deg_s<=8&&
                handEyeDriveRate_deg_s+1<handEyeMaxRate_deg_s&&
                (handEyeDriveBiasBlockIntervals==0||(handEyeDriveBiasBlockIntervals>=8&&handEyeDriveBiasBlockIntervals<=64))&&
                (!plan.Adaptive||handEyeDriveBiasBlockIntervals==12)&&
                handEyeDriveCheckpointTimeoutSeconds>=10&&handEyeDriveCheckpointTimeoutSeconds<=180&&
                handEyeDriveRate_deg_s*handEyeMaxPairSeconds<110&&
                handEyeDriveTargetSigma_arcsec>0&&handEyeDriveTargetSigma_arcsec<=handEyeMaxMountSigma_arcsec&&
                handEyeDriveTimeoutSeconds>=60&&handEyeDriveTimeoutSeconds<=3600&&
                handEyeDrivePulse>=.005&&handEyeDrivePulse<=.15&&
                handEyeDrivePulseSeconds>=.35&&handEyeDrivePulseSeconds<=1.5&&
                handEyeDriveMaxCommand>=handEyeDrivePulse&&handEyeDriveMaxCommand<=.5&&
                handEyeDriveMaxAcceleration_deg_s2>0&&handEyeDriveMaxAcceleration_deg_s2<=10&&
                handEyeDriveRateGain>0&&handEyeDriveRateGain<=5&&
                handEyeDriveTolerance_deg_s>=.08&&handEyeDriveTolerance_deg_s<=.5&&
                handEyeDriveOpticalTimeoutSeconds>=2&&handEyeDriveOpticalTimeoutSeconds<=12&&
                handEyeDriveLegTimeoutSeconds>=handEyeMaxPairSeconds+5&&handEyeDriveLegTimeoutSeconds<=60&&
                handEyeDriveOverrideThreshold>0&&handEyeDriveOverrideThreshold<=.5))
            {camera.automaticGyroMountStatus="Invalid auto-motion settings";return;}
            StartGyroMountCalibration(camera);
            if(handEyeCamera!=camera)return;
            // Read only existing noisy sensor samples. Refuse before taking
            // authority if the vessel is already spinning.
            handEyeGyro.ReadSince(0,driveSamples);
            double now=Planetarium.GetUniversalTime();
            if(driveSamples.Count==0)
            {CancelGyroMountCalibration("No gyro rate for auto-motion");return;}
            var latest=driveSamples[driveSamples.Count-1];
            if(latest.Saturated||!NavMath.Finite(latest.Rate)||now-latest.EndUT>maxGyroAgeSeconds||
                Math.Sqrt(latest.Rate.Norm2)>.25*NavMath.RadPerDeg)
            {CancelGyroMountCalibration("Despin to <0.25 deg/s before auto-motion");return;}
            driveSession=true;driveVessel=vessel;driveReference=vessel.ReferenceTransform;
            drivePlan=plan;driveNextCheckpoint=plan.First;driveResumeAfterFit=false;
            driveCheckpointDiagnostic="";
            handEyeCheckpointStatus=(plan.Adaptive?"Adaptive: ":"Fixed: ")+plan.First+" / "+plan.Maximum+" intervals";
            driveAxis=0;driveMatrix=null;drivePulseFit=null;driveSequence=latest.Sequence;
            driveRate=latest.Rate;driveLastSampleUT=latest.EndUT;driveLastTick=now;
            driveLastOpticalUT=double.NaN;driveFitOnStop=false;driveBrakeReason="";
            driveLegUT=now;driveCollectUT=double.NaN;SetDrivePhase(DrivePhase.Wait,now);
            BeginPlannerSession();
            driveVessel.OnFlyByWire+=FlyMountDrive;
            handEyeDriveStatus="Waiting for independent optical acquisition";
        }

        private bool DriveContext(out string why)
        {
            why="MEKF must be off";
            if(fusionEnabled)return false;
            why="Vessel inactive / packed / not controllable";
            if(!HighLogic.LoadedSceneIsFlight||vessel==null||vessel!=FlightGlobals.ActiveVessel||
                !vessel.loaded||vessel.packed||!vessel.IsControllable)return false;
            why="Time warp unsupported";if(Math.Abs(TimeWarp.CurrentRate-1f)>.001f)return false;
            why="Turn stock SAS and RCS off";
            if(vessel.ActionGroups[KSPActionGroup.SAS]||vessel.ActionGroups[KSPActionGroup.RCS])return false;
            why="Use unpowered free flight";if(vessel.LandedOrSplashed||vessel.ReferenceTransform==null)return false;
            why="OK";return true;
        }
        private static V3 DriveAxisVector(int i)
        {return i==0?new V3(1,0,0):i==1?new V3(0,1,0):new V3(0,0,1);}
        // Reversible axis pairs. Every fourth held-out interval covers a
        // different axis across a 12-interval pattern.
        private V3 DriveTarget()
        {
            return DriveAxisVector(DriveLegAxis())*(DriveSign()*DriveLegRateDegS()*NavMath.RadPerDeg);
        }
        private int DriveSign()
        {
            // Alternate the order of each signed pair every 12 intervals,
            // so the held-out set includes both signs on all axes.
            return (handEyePairs.Count%2==0?1:-1)*((handEyePairs.Count/12)%2==0?1:-1);
        }
        private static V3 DriveLimit(V3 a,double bound)
        {double n=Math.Sqrt(a.Norm2);return n>bound?a*(bound/n):a;}
        private void SetDrivePhase(DrivePhase phase,double now)
        {
            drivePhase=phase;drivePhaseUT=now;driveStableUT=double.NaN;
            drivePulseFit=(phase==DrivePhase.PulsePlus||phase==DrivePhase.PulseMinus)?new PulseRateFit():null;
        }
        private void StartDriveLeg(double now)
        {
            PreparePlannerLeg(now);
            handEyeAnchor=null;driveCollectUT=double.NaN;
            driveLegUT=now;SetDrivePhase(DrivePhase.Ramp,now);
        }
        private void BrakeDrive(string reason,bool fit,double now,bool resumeAfterFit=false)
        {
            if(drivePhase==DrivePhase.Brake||drivePhase==DrivePhase.Checkpoint)return;
            handEyeAnchor=null;driveCollectUT=double.NaN;
            driveBrakeReason=reason;driveFitOnStop=fit;driveResumeAfterFit=resumeAfterFit;
            SetDrivePhase(DrivePhase.Brake,now);
            if(fit)handEyeCheckpointStatus="Braking to fit "+handEyePairs.Count+" intervals";
            handEyeDriveStatus=resumeAfterFit?"Braking for adaptive checkpoint":
                fit?(string.IsNullOrEmpty(reason)?"Braking before fitting":"Braking and fitting partial data: "+reason):"Braking: "+reason;
        }
        private void ReleaseMountDrive(string reason)
        {
            if(driveVessel!=null)driveVessel.OnFlyByWire-=FlyMountDrive;
            driveVessel=null;driveReference=null;drivePhase=DrivePhase.Off;
            drivePulseFit=null;driveMatrix=null;driveRate=new V3();
            handEyeDriveStatus=reason;handEyeDriveRateStatus="--";
        }
        private void EndDriveSession(string why)
        {
            if(driveSession)
            {
                EndPlannerSession(why);
                ReleaseMountDrive(why);driveSession=false;drivePlan=null;driveResumeAfterFit=false;
            }
        }
        // Called for every newly accepted independent optical sample,
        // including those outside a rate plateau. The frame acquisition UT
        // (not publish time) is used to gate collection.
        private bool DriveAcceptOptical(double ut)
        {
            if(!driveSession)return true;
            driveLastOpticalUT=ut;
            return drivePhase==DrivePhase.Collect&&ut>=driveCollectUT;
        }
        private void DrivePairAccepted(double now)
        {
            if(!driveSession||drivePhase!=DrivePhase.Collect)return;
            int count=handEyePairs.Count;
            PlannerPairAccepted(now);
            if(count>=driveNextCheckpoint)
            {
                // Only intermediate automatic checkpoints may resume. A user
                // request, optical-loss brake, and maximum-count fit are final.
                bool resume=drivePlan.Adaptive&&count<drivePlan.Maximum;
                BrakeDrive("",true,now,resume);
            }
            else StartDriveLeg(now);
        }
        private bool DriveCheckpointCanExtend(HandEyeFit fit,double now)
        {
            if(!driveSession||drivePhase!=DrivePhase.Checkpoint||!driveResumeAfterFit||
                drivePlan==null||!drivePlan.CanExtend(handEyePairs.Count,fit.Status)||
                driveMatrix==null)return false;
            if(fit.Status=="MOUNT_UNCERTAINTY_TOO_LARGE"&&!NavMath.Finite(fit.MountSigmaArcsec))return false;
            // Do not keep maneuvering on gross individual residuals; extending
            // the dataset may not remove a persistent systematic/outlier error.
            if(fit.Status=="RESIDUAL_LIMIT_EXCEEDED"&&
                (!NavMath.Finite(fit.MaxResidualArcsec)||fit.MaxResidualArcsec>handEyeMaxResidual_arcsec))return false;
            string why;
            return DriveContext(out why)&&driveVessel==vessel&&driveReference==vessel.ReferenceTransform&&
                NavMath.Finite(driveLastOpticalUT)&&now-driveLastOpticalUT<=handEyeDriveOpticalTimeoutSeconds&&
                Time.realtimeSinceStartup-handEyeWallStart<handEyeDriveTimeoutSeconds;
        }
        private void ExtendDriveCheckpoint(HandEyeFit fit,double now)
        {
            int completed=handEyePairs.Count;
            driveNextCheckpoint=drivePlan.Next(completed);
            driveResumeAfterFit=false;
            driveCheckpointDiagnostic=string.Format(CultureInfo.InvariantCulture,
                "{0} intervals: {1}, sigma {2:F2} arcsec",completed,fit.Status,fit.MountSigmaArcsec);
            handEyeCheckpointStatus=driveCheckpointDiagnostic+"; continuing to "+driveNextCheckpoint;
            handEyeStatus="Collecting next balanced excitation block";
            StartDriveLeg(now);
        }
        private bool DriveStable(double now,bool condition,double seconds)
        {
            if(!condition){driveStableUT=double.NaN;return false;}
            if(!NavMath.Finite(driveStableUT))driveStableUT=now;
            return now-driveStableUT>=seconds;
        }
        private void FlyMountDrive(FlightCtrlState st)
        {
            if(drivePhase==DrivePhase.Off)return;
            try
            {
                string why;
                if(!DriveContext(out why)){CancelGyroMountCalibration(why);return;}
                if(handEyeCamera==null||handEyeGyro==null||driveVessel!=vessel||
                    driveReference!=vessel.ReferenceTransform||vessel.parts.Count!=handEyePartCount||
                    handEyeGyro.vessel!=vessel||handEyeCamera.vessel!=vessel||
                    handEyeGyro.Epoch!=handEyeEpoch||!handEyeGyro.gyroEnabled||
                    !handEyeGyro.LatestSampleValid||!handEyeCamera.MountSamplingActive||
                    AutomaticMountKey(handEyeGyro,handEyeCamera)!=handEyeKey)
                {CancelGyroMountCalibration("Auto-motion hardware/context changed");return;}
                if(Math.Abs(st.pitch)>handEyeDriveOverrideThreshold||Math.Abs(st.yaw)>handEyeDriveOverrideThreshold||
                    Math.Abs(st.roll)>handEyeDriveOverrideThreshold||Math.Abs(st.mainThrottle)>.01)
                {CancelGyroMountCalibration("Pilot override / throttle active");return;}
                double now=Planetarium.GetUniversalTime();
                if(!NavMath.Finite(now)||now<driveLastTick-1e-6||now-driveLastTick>.15)
                {CancelGyroMountCalibration("Auto-motion timing discontinuity");return;}
                driveLastTick=now;
                if(Time.realtimeSinceStartup-handEyeWallStart>handEyeDriveTimeoutSeconds)
                {CancelGyroMountCalibration("Auto-motion timed out");return;}
                handEyeGyro.ReadSince(driveSequence,driveSamples);
                foreach(var s in driveSamples)
                {
                    driveSequence=s.Sequence;
                    if(s.Saturated||!NavMath.Finite(s.Rate)||!(s.Dt>0&&s.Dt<=handEyeGyro.MaxGap)||
                        Math.Abs(s.StartUT-driveLastSampleUT)>1e-6||Math.Sqrt(s.Rate.Norm2)>handEyeMaxRate_deg_s*NavMath.RadPerDeg)
                    {CancelGyroMountCalibration("Gyro gap / saturation / rate limit");return;}
                    driveLastSampleUT=s.EndUT;
                    // Fast, low-noise feedback; pulse regression uses raw samples.
                    double alpha=1-Math.Exp(-s.Dt/.08);
                    driveRate=driveRate+(s.Rate-driveRate)*alpha;
                    if(drivePulseFit!=null&&s.StartUT>=drivePhaseUT+.06&&
                        s.EndUT<=drivePhaseUT+handEyeDrivePulseSeconds-.06)
                        drivePulseFit.Add((s.StartUT+s.EndUT)*.5-drivePhaseUT,s.Rate);
                }
                if(now-driveLastSampleUT>Math.Min(.15,maxGyroAgeSeconds)||now-driveLastSampleUT<-.15)
                {CancelGyroMountCalibration("Auto-motion gyro stale");return;}
                double elapsed=now-drivePhaseUT;
                V3 command=new V3();
                if(drivePhase==DrivePhase.Wait)
                {
                    if(elapsed>15){CancelGyroMountCalibration("No independent optical acquisition");return;}
                    if(Math.Sqrt(driveRate.Norm2)>.25*NavMath.RadPerDeg)
                    {CancelGyroMountCalibration("Despin before pulse identification");return;}
                    if(NavMath.Finite(driveLastOpticalUT)&&now-driveLastOpticalUT<=handEyeDriveOpticalTimeoutSeconds)
                        SetDrivePhase(DrivePhase.PulsePlus,now);
                }
                if(drivePhase==DrivePhase.PulsePlus||drivePhase==DrivePhase.PulseMinus)
                {
                    if(Math.Sqrt(driveRate.Norm2)>4*NavMath.RadPerDeg)
                    {CancelGyroMountCalibration("Pulse rate too high; reduce pulse and despin");return;}
                    if(now-drivePhaseUT>=handEyeDrivePulseSeconds)
                    {
                        V3 slope;
                        if(!drivePulseFit.TrySlope(out slope))
                        {CancelGyroMountCalibration("Insufficient pulse samples");return;}
                        if(drivePhase==DrivePhase.PulsePlus)
                        {drivePlus=slope;SetDrivePhase(DrivePhase.PulseMinus,now);}
                        else
                        {
                            V3 col;
                            if(!PulseRateFit.TryColumn(drivePlus,slope,handEyeDrivePulse,handEyeDrivePulseSeconds,out col))
                            {CancelGyroMountCalibration("Weak / asymmetric wheel response; adjust pulse");return;}
                            driveColumns[driveAxis++]=col;SetDrivePhase(DrivePhase.PulseSettle,now);
                        }
                    }
                    if(drivePhase==DrivePhase.PulsePlus||drivePhase==DrivePhase.PulseMinus)
                    {
                        command=DriveAxisVector(driveAxis)*(drivePhase==DrivePhase.PulsePlus?handEyeDrivePulse:-handEyeDrivePulse);
                        handEyeDriveStatus="Identifying wheel axis "+(driveAxis+1)+(drivePhase==DrivePhase.PulsePlus?" +":" -");
                    }
                }
                if(drivePhase==DrivePhase.PulseSettle&&now-drivePhaseUT>=.35)
                {
                    if(Math.Sqrt(driveRate.Norm2)>.35*NavMath.RadPerDeg)
                    {CancelGyroMountCalibration("Residual motion after pulses; despin / adjust pulse");return;}
                    if(driveAxis<3)
                    {
                        SetDrivePhase(DrivePhase.PulsePlus,now);
                        command=DriveAxisVector(driveAxis)*handEyeDrivePulse;
                    }
                    else
                    {
                        driveMatrix=new ControlEffectiveness(driveColumns[0],driveColumns[1],driveColumns[2]);
                        Debug.Log("[KST mount drive] gyro-frame wheel response condition "+driveMatrix.Condition.ToString("F2",CultureInfo.InvariantCulture));
                        StartDriveLeg(now);
                    }
                }
                if(drivePhase==DrivePhase.Ramp||drivePhase==DrivePhase.Collect)
                {
                    int count=handEyePairs.Count,held=count/4;
                    bool canFit=count-held>=handEyeMinTraining&&held>=handEyeMinValidation;
                    if(!NavMath.Finite(driveLastOpticalUT)||now-driveLastOpticalUT>handEyeDriveOpticalTimeoutSeconds)
                        BrakeDrive("Independent optical solutions lost",canFit,now);
                    else if(now-driveLegUT>handEyeDriveLegTimeoutSeconds)
                        BrakeDrive("Rate plateau / interval timeout",canFit,now);
                }
                if(drivePhase==DrivePhase.Checkpoint&&
                    Time.realtimeSinceStartup-driveCheckpointWallStart>handEyeDriveCheckpointTimeoutSeconds)
                {CancelGyroMountCalibration("Checkpoint fit timed out; previous calibration unchanged");return;}
                if(drivePhase==DrivePhase.Ramp||drivePhase==DrivePhase.Collect||
                    drivePhase==DrivePhase.Brake||drivePhase==DrivePhase.Checkpoint)
                {
                    V3 target=(drivePhase==DrivePhase.Brake||drivePhase==DrivePhase.Checkpoint)?new V3():DriveTarget();
                    V3 err=target-driveRate;
                    double errDeg=Math.Sqrt(err.Norm2)/NavMath.RadPerDeg;
                    if(drivePhase==DrivePhase.Collect&&errDeg>handEyeDriveTolerance_deg_s*1.5)
                    {handEyeAnchor=null;driveCollectUT=double.NaN;SetDrivePhase(DrivePhase.Ramp,now);}
                    if(drivePhase==DrivePhase.Ramp&&DriveStable(now,errDeg<=handEyeDriveTolerance_deg_s,.6))
                    {SetDrivePhase(DrivePhase.Collect,now);driveCollectUT=now;handEyeAnchor=null;}
                    if(drivePhase==DrivePhase.Brake)
                    {
                        if(DriveStable(now,errDeg<=.15,.6))
                        {
                            bool fit=driveFitOnStop;string reason=driveBrakeReason;
                            if(fit&&driveResumeAfterFit)
                            {
                                // Keep this gyro-stream subscription and the
                                // identified wheel matrix; hold zero rate while
                                // the independent worker evaluates the snapshot.
                                SetDrivePhase(DrivePhase.Checkpoint,now);
                                driveCheckpointWallStart=Time.realtimeSinceStartup;
                                handEyeDriveStatus="Holding zero rate; checkpoint fit";
                                handEyeCheckpointStatus="Fitting "+handEyePairs.Count+" intervals";
                                if(!BeginHandEyeFit())
                                {CancelGyroMountCalibration("Could not start checkpoint fit");return;}
                            }
                            else
                            {
                                ReleaseMountDrive(fit?"Motion complete; fitting":reason);
                                if(fit)FitGyroMountCalibration();else CancelGyroMountCalibration(reason);
                                return;
                            }
                        }
                        if(drivePhase==DrivePhase.Brake&&now-drivePhaseUT>12)
                        {CancelGyroMountCalibration("Unable to brake; take manual control");return;}
                    }
                    V3 accel=DriveLimit(err*handEyeDriveRateGain,handEyeDriveMaxAcceleration_deg_s2*NavMath.RadPerDeg);
                    command=driveMatrix.Invert(accel);
                    double largest=Math.Max(Math.Abs(command.X),Math.Max(Math.Abs(command.Y),Math.Abs(command.Z)));
                    if(largest>handEyeDriveMaxCommand)command=command*(handEyeDriveMaxCommand/largest);
                    if(drivePhase==DrivePhase.Ramp||drivePhase==DrivePhase.Collect)
                        handEyeDriveStatus=string.Format(CultureInfo.InvariantCulture,"{0}: leg {1}/{2}, gyro {3}{4}",
                           drivePhase,handEyePairs.Count+1,driveNextCheckpoint,"XYZ"[DriveLegAxis()],DriveSign()>0?"+":"-");
                    handEyeDriveRateStatus=string.Format(CultureInfo.InvariantCulture,
                        "{0:F2} deg/s / {1:F2} deg/s",Math.Sqrt(target.Norm2)/NavMath.RadPerDeg,errDeg);
                }
                if(!NavMath.Finite(command)){CancelGyroMountCalibration("Nonfinite auto-motion command");return;}
                st.pitch=(float)command.X;st.yaw=(float)command.Y;st.roll=(float)command.Z;
            }
            catch(Exception ex){CancelGyroMountCalibration("Auto-motion error: "+ex.Message);}
        }
    }
}
