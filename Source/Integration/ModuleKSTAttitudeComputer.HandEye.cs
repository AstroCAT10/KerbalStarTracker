using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeComputer
    {
        // Existing co-located reference installations retain their configured Euler mount.
        // A separately installed gyro must be calibrated, unless the user explicitly
        // opts into a manually known static gyro-to-reference mounting angle.
        [KSPField] public bool allowManualSeparateGyroMount=false;
        [KSPField] public float handEyePairSeconds=8f;
        [KSPField] public float handEyeMaxPairSeconds=14f;
        [KSPField] public float handEyeTimeoutSeconds=420f;
        [KSPField] public float handEyeMaxRate_deg_s=10f;
        [KSPField] public int handEyeMinTraining=12;
        [KSPField] public int handEyeMinValidation=4;
        [KSPField] public float handEyeMinMotion_deg_s=.30f;
        [KSPField] public float handEyeMinAxisRatio=.06f;
        [KSPField] public float handEyeMinValidationAxisRatio=.025f;
        [KSPField] public float handEyeOpticalSigma_arcsec=3f;
        [KSPField] public float handEyeMaxBias_deg_s=.20f;
        [KSPField] public float handEyeMaxFitRms_arcsec=25f;
        [KSPField] public float handEyeMaxValidationRms_arcsec=40f;
        [KSPField] public float handEyeMaxResidual_arcsec=90f;
        [KSPField] public float handEyeMaxMountSigma_arcsec=60f;
        [KSPField] public float handEyeSigmaInflation=2f;
        [KSPField] public float handEyeMountSigmaFloor_arcsec=3f;
        [KSPField] public bool handEyeLog=true;
        [KSPField(guiActive=true,guiName="Gyro mount calibration")] public string handEyeStatus="Idle";
        [KSPField(guiActive=true,guiName="Gyro mount fit")] public string handEyeQuality="--";
        [KSPField(guiActive=true,guiName="Mount uncertainty floor")] public string handEyeGuardStatus="--";

        private ModuleKSTOpticalTracker handEyeCamera;
        private ModuleKSTGyroscope handEyeGyro;
        private string handEyeKey;
        private int handEyeEpoch,handEyePartCount;
        private long handEyeSequence;
        private float handEyeWallStart;
        private double handEyeStart,handEyeLastGyro,handEyeSeen;
        private TimedAttitude? handEyeAnchor;
        private readonly List<GyroSample> handEyeRead=new List<GyroSample>(),handEyeRates=new List<GyroSample>();
        private readonly List<HandEyeInterval> handEyePairs=new List<HandEyeInterval>();
        [KSPField(guiActive=true,guiName="Preflight prior fit")] public string handEyePriorStatus="--";
        private MountPrior handEyePrior; // immutable snapshot for entire calibration
        private Task<HandEyeFit> handEyeTask;
        private HandEyeInterval[] handEyeSnapshot;

        private static string AutomaticMountKey(ModuleKSTGyroscope g,ModuleKSTOpticalTracker c)
        {
            return "KSTHandEyeV1|"+g.part.flightID+"|"+g.gyroTransformName+"|"+VecKey(g.gyroBoresightEuler)+"|"+CameraKey(c);
        }
        private bool TryDirectGyroMount(ModuleKSTGyroscope g,ModuleKSTOpticalTracker c,out Q4 mount,out double sigma)
        {
            double stored;
            if(c.TryReadAutomaticMount(AutomaticMountKey(g,c),out mount,out stored))
            {
                sigma=Math.Max(Math.Max(.01,handEyeMountSigmaFloor_arcsec),stored);return true;
            }
            sigma=0;return false;
        }

        // Fixed misalignment is not fresh white measurement noise. Keep a
        // session-long output-only allowance for all auto-mounted sources that
        // have contributed, even if they are currently occluded. This is a
        // conservative engineering heuristic, not an augmented-state covariance.
        private double AutomaticMountGuardSigma()
        {
            double sigma=0;
            foreach(var s in sources)if(s.AutomaticMount&&s.Accepted>0)sigma=Math.Max(sigma,s.MountSigma);
            return sigma;
        }
        private double GuardedThreeSigma(double raw)
        {
            double floor=3*AutomaticMountGuardSigma();
            return Math.Sqrt(raw*raw+floor*floor);
        }
        private MekfValidity OutputValidity(double ut,double maxAge,out double max3)
        {
            MekfValidity validity=filter.GetValidity(ut,maxAge,out max3);
            max3=GuardedThreeSigma(max3);
            if(validity==MekfValidity.VALID&&(!NavMath.Finite(max3)||max3>maxAttitude3SigmaArcsec))
                return MekfValidity.UNCERTAINTY_EXCEEDED;
            return validity;
        }
        private bool ApplyControlMountGuard(ControlNavigation nav,bool deferPredictionGate,double maxPredicted3SigmaArcsec,out string reason)
        {
            reason="VALID";
            double sigma=AutomaticMountGuardSigma();
            if(sigma<=0)return true;
            nav.Sample3SigmaArcsec=GuardedThreeSigma(nav.Sample3SigmaArcsec);
            nav.Predicted3SigmaArcsec=GuardedThreeSigma(nav.Predicted3SigmaArcsec);
            double rad=sigma*NavMath.RadPerDeg/3600;
            for(int i=0;i<3;i++)nav.SampleCovariance[i,i]+=rad*rad;
            if(!NavMath.Finite(nav.Sample3SigmaArcsec)||nav.Sample3SigmaArcsec>maxAttitude3SigmaArcsec)
            {reason="MOUNT_GUARD_UNCERTAIN";return false;}
            if(!NavMath.Finite(nav.Predicted3SigmaArcsec)||(!deferPredictionGate&&nav.Predicted3SigmaArcsec>maxPredicted3SigmaArcsec))
            {reason="CONTROL_PREDICTION_MOUNT_UNCERTAIN";return false;}
            return true;
        }

        public void StartGyroMountCalibration(ModuleKSTOpticalTracker camera)
        {
            if(fusionEnabled||calTarget!=null||handEyeCamera!=null||
                (handEyeTask!=null&&!handEyeTask.IsCompleted))
            {camera.automaticGyroMountStatus="Disarm, turn MEKF off, finish/cancel calibration";return;}
            handEyeTask=null;handEyeSnapshot=null;
            ModuleKSTGyroscope g;ModuleKSTOpticalTracker reference;List<ModuleKSTOpticalTracker> cameras;
            if(!ScanHardware(out g,out cameras,out reference)||!cameras.Contains(camera)||
                !camera.CanMountSample()||!g.gyroEnabled||!g.LatestSampleValid||g.NoiseSettings==null)
            {camera.automaticGyroMountStatus="Open camera; enable gyro; need one computer";return;}
            if(!(handEyePairSeconds>=1&&handEyeMaxPairSeconds>=handEyePairSeconds&&handEyeMaxPairSeconds<=30&&
                handEyeMaxRate_deg_s>0&&handEyeMaxRate_deg_s<=20&&handEyeTimeoutSeconds>=30&&
                handEyeMinTraining>=3&&handEyeMinTraining<=48&&handEyeMinValidation>=2&&handEyeMinValidation<=16))
            {camera.automaticGyroMountStatus="Invalid hand-eye settings";return;}
            handEyeCamera=camera;handEyeGyro=g;handEyeKey=AutomaticMountKey(g,camera);
            handEyeEpoch=g.Epoch;handEyePartCount=vessel.parts.Count;
            handEyeStart=Planetarium.GetUniversalTime();handEyeWallStart=Time.realtimeSinceStartup;
            handEyeSequence=0;handEyeLastGyro=handEyeSeen=double.NaN;handEyeAnchor=null;
            handEyePairs.Clear();handEyeRates.Clear();handEyeQuality="--";
            handEyePrior=null;
            var p=PreflightModule(camera);
            MountPrior prior;
            if(p!=null&&p.preflightUseForFit&&p.TryReadFlight(g,camera,out prior))
                handEyePrior=prior;
            handEyePriorStatus=handEyePrior==null?"No prior: independent fit":"Preflight prior: "+Num(handEyePrior.SigmaArcsec)+" arcsec 1sigma";
            camera.BeginMountSampling(); // same independent full-frame mode as inter-camera calibration
            handEyeStatus="Collecting: rotate about different axes";
            camera.automaticGyroMountStatus=handEyeStatus;
        }
        public void ClearGyroMountCalibration(ModuleKSTOpticalTracker camera)
        {
            if(fusionEnabled||calTarget!=null||handEyeCamera!=null)
            {camera.automaticGyroMountStatus="Turn MEKF off; cancel calibration";return;}
            camera.ClearStoredAutomaticMount();bindingKey="";ResolveSensors();
        }
        [KSPEvent(guiActive=true,guiName="Fit and validate gyro mounting",active=true)]
        public void FitGyroMountCalibration()
        {
            if(handEyeCamera==null||fusionEnabled||handEyeTask!=null||handEyeGyro==null||handEyeGyro.NoiseSettings==null)return;
            int n=handEyePairs.Count,validation=n/4;
            if(n-validation<handEyeMinTraining||validation<handEyeMinValidation)
            {handEyeStatus="Need more intervals: "+(n-validation)+"/"+handEyeMinTraining+" fit, "+validation+"/"+handEyeMinValidation+" validation";return;}
            // Stop the rate-controlled maneuver before taking the snapshot.
            // This PAW event can also request an early, controlled finish.
            if(drivePhase!=DrivePhase.Off)
            {
                if(driveMatrix!=null)BrakeDrive("",true,Planetarium.GetUniversalTime());
                return;
            }
            BeginHandEyeFit();
        }
        // Also used by the adaptive checkpoint while the rate autopilot
        // retains control at zero commanded gyro rate.
        private bool BeginHandEyeFit()
        {
            if(handEyeCamera==null||fusionEnabled||handEyeTask!=null||
                handEyeGyro==null||handEyeGyro.NoiseSettings==null)return false;
            int n=handEyePairs.Count,held=n/4;
            if(n-held<handEyeMinTraining||held<handEyeMinValidation)return false;
            // Snapshot immutable sensor-only intervals. No Part/Vessel, Unity API,
            // time source, or mutable live sensor state is touched by the worker.
            var data=handEyePairs.ToArray();
            var noise=handEyeGyro.NoiseSettings;
            var settings=new HandEyeSettings{
                MinTraining=handEyeMinTraining,MinValidation=handEyeMinValidation,
                BiasBlockIntervals=driveSession?handEyeDriveBiasBlockIntervals:0,MinMotionDegS=handEyeMinMotion_deg_s,
                MinAxisRatio=handEyeMinAxisRatio,MinValidationAxisRatio=handEyeMinValidationAxisRatio,
                OpticalSigmaArcsec=handEyeOpticalSigma_arcsec,ArwRadSqrtSec=noise.ARW,QuantizationRadS=noise.LSB,
                MaxBiasDegS=handEyeMaxBias_deg_s,MaxFitRmsArcsec=handEyeMaxFitRms_arcsec,
                MaxValidationRmsArcsec=handEyeMaxValidationRms_arcsec,MaxResidualArcsec=handEyeMaxResidual_arcsec,
                MaxMountSigmaArcsec=driveSession?Math.Min(handEyeMaxMountSigma_arcsec,handEyeDriveTargetSigma_arcsec):handEyeMaxMountSigma_arcsec,SigmaInflation=handEyeSigmaInflation,Prior=handEyePrior};
            handEyeSnapshot=data;
            handEyeTask=Task.Run(()=>KSTHandEye.Fit(data,settings));
            handEyeStatus="Fitting and checking held-out intervals";
            return true;
        }
        private void CancelGyroMountCalibration(string why)
        {
            if(handEyeCamera==null&&!driveSession)return;
            EndDriveSession(why);
            if(handEyeCamera!=null){handEyeCamera.automaticGyroMountStatus=why;handEyeCamera.EndMountSampling();}
            handEyeCamera=null;handEyeGyro=null;handEyePairs.Clear();handEyeRates.Clear();handEyeAnchor=null;handEyeSnapshot=null;
            // Completed worker result is discarded. A new calibration waits for
            // any cancelled session's bounded pure computation to finish.
            handEyeStatus=why;nextResolve=Time.realtimeSinceStartup+1;
        }
        private void TickGyroMountCalibration()
        {
            if(handEyeCamera==null)
            {
                if(driveSession)CancelGyroMountCalibration("Calibration camera unavailable");
                if(handEyeTask!=null&&handEyeTask.IsCompleted){handEyeTask=null;handEyeSnapshot=null;}
                return;
            }
            if(handEyeGyro==null||handEyeGyro.vessel!=vessel||handEyeCamera.vessel!=vessel||
                vessel.parts.Count!=handEyePartCount||handEyeGyro.Epoch!=handEyeEpoch||
                !handEyeGyro.gyroEnabled||!handEyeGyro.LatestSampleValid||!handEyeCamera.MountSamplingActive||
                AutomaticMountKey(handEyeGyro,handEyeCamera)!=handEyeKey)
            {CancelGyroMountCalibration("Gyro calibration interrupted / geometry changed");return;}
            if(driveSession&&drivePhase!=DrivePhase.Off)
            {
                string why;
                if(!DriveContext(out why)||driveVessel!=vessel||driveReference!=vessel.ReferenceTransform)
                {CancelGyroMountCalibration("Auto-motion context interrupted: "+why);return;}
                if(drivePhase==DrivePhase.Checkpoint&&Time.realtimeSinceStartup-driveCheckpointWallStart>handEyeDriveCheckpointTimeoutSeconds)
                {CancelGyroMountCalibration("Checkpoint fit timed out; previous calibration unchanged");return;}
            }
            if(Time.realtimeSinceStartup-handEyeWallStart>(driveSession?handEyeDriveTimeoutSeconds:handEyeTimeoutSeconds))
            {CancelGyroMountCalibration("Gyro calibration timed out");return;}
            handEyeGyro.ReadSince(handEyeSequence,handEyeRead);
            foreach(var s in handEyeRead)
            {
                handEyeSequence=s.Sequence;
                if(s.EndUT<=handEyeStart)continue;
                if(s.Saturated||!NavMath.Finite(s.Rate)||!(s.Dt>0&&s.Dt<=handEyeGyro.MaxGap)||
                    Math.Sqrt(s.Rate.Norm2)/NavMath.RadPerDeg>handEyeMaxRate_deg_s||
                    (NavMath.Finite(handEyeLastGyro)&&Math.Abs(s.StartUT-handEyeLastGyro)>1e-6))
                {CancelGyroMountCalibration("Gyro saturation, gap or excessive calibration rate");return;}
                handEyeLastGyro=s.EndUT;handEyeRates.Add(s);
            }
            double now=Planetarium.GetUniversalTime();
            if(!NavMath.Finite(handEyeLastGyro))return;
            if(now-handEyeLastGyro>Math.Max(1,maxGyroAgeSeconds*4))
            {CancelGyroMountCalibration("Stale gyro samples");return;}
            if(handEyeTask!=null&&handEyeTask.IsCompleted)
            {
                HandEyeFit fit=handEyeTask.GetAwaiter().GetResult();handEyeTask=null;
                handEyePriorStatus=fit.PriorStatus+(NavMath.Finite(fit.PriorNis)?" | NIS "+Num(fit.PriorNis):"")+
                    (NavMath.Finite(fit.DataOnlyMountSigmaArcsec)?" | data-only sigma "+fit.DataOnlyMountSigmaArcsec.ToString("F2",CultureInfo.InvariantCulture):"");
                if(fit.PriorStatus=="PRIOR_CONFLICT_DATA_ONLY")
                {
                    // Don't continue to use a challenged prior for navigation
                    // or later checkpoints in this flight. Independent fit may still pass.
                    var priorModule=PreflightModule(handEyeCamera);
                    if(priorModule!=null)
                    {
                        priorModule.preflightUseForNavigation=false;
                        priorModule.preflightUseForFit=false;
                    }
                    handEyePrior=null;
                }
                // A checkpoint may reject a candidate yet preserve all data and
                // automatically continue. Log each attempt with the decision.
                bool extend=!fit.Success&&DriveCheckpointCanExtend(fit,now);
                string action=fit.Success?"ACCEPT":extend?"EXTEND":"REJECT";
                PlannerCheckpoint(fit,action);
                if(handEyeLog)try{WriteHandEyeLog(fit,handEyeSnapshot,action);}catch(Exception ex){Debug.LogWarning("[KST hand-eye] Log error: "+ex.Message);}
                handEyeSnapshot=null;
                handEyeQuality=string.Format(CultureInfo.InvariantCulture,"Fit {0:F1} / validation {1:F1} / mount sigma {2:F1} arcsec | axis {3:F3}",
                    fit.TrainingRmsArcsec,fit.ValidationRmsArcsec,fit.MountSigmaArcsec,fit.AxisRatio);
                if(fit.Success)
                {
                    if(driveSession)handEyeCheckpointStatus=string.Format(CultureInfo.InvariantCulture,
                        "Accepted {0} intervals; mount sigma {1:F2} arcsec",handEyePairs.Count,fit.MountSigmaArcsec);
                    handEyeCamera.StoreAutomaticMount(fit.Mount,handEyeKey,fit.MountSigmaArcsec,fit.ValidationRmsArcsec);
                    Debug.Log("[KST hand-eye] "+handEyeCamera.part.flightID+" mount "+handEyeCamera.automaticGyroMountQuaternion+" "+handEyeQuality+
                        " | mean fitted bias (rad/s) "+Num(fit.Bias.X)+" "+Num(fit.Bias.Y)+" "+Num(fit.Bias.Z));
                    CancelGyroMountCalibration("Automatic gyro mounting calibrated");
                    bindingKey="";ResolveSensors();return;
                }
                if(extend)
                {
                    ExtendDriveCheckpoint(fit,now);
                    return;
                }
                // A failed intermediate fit that cannot continue must release
                // the zero-rate hold. A final fit already released authority.
                // Retain the prior saved mount and failed-fit diagnostic.
                if(driveSession)
                {
                    handEyeCheckpointStatus=string.Format(CultureInfo.InvariantCulture,
                        "Rejected {0} intervals: {1}; sigma {2:F2} arcsec",handEyePairs.Count,fit.Status,fit.MountSigmaArcsec);
                    CancelGyroMountCalibration("Fit rejected: "+fit.Status+"; previous mount unchanged");
                    return;
                }
                handEyeStatus=fit.Status+"; add diverse rotations and fit again";
                handEyeCamera.automaticGyroMountStatus=handEyeStatus;
                handEyeSeen=double.NaN;handEyeAnchor=null;
            }
            Q4 q;double ut,rms;string mode;int matched;
            // At a 60/64-interval cap, no more intervals are accepted. Continue
            // refreshing optical acquisition time during an intermediate hold.
            if(handEyePairs.Count<64&&handEyeCamera.TryGetFusionSample(Math.Max(5,gyroHistorySeconds),out q,out ut,out mode,out matched,out rms)&&
                ut>=handEyeStart&&ut<=handEyeLastGyro&&mode!="MEKF_TRACKING"&&matched>=mountCalibrationMinMatches&&
                NavMath.Finite(rms)&&rms<=mountCalibrationMaxFitRms_arcsec&&
                (!NavMath.Finite(handEyeSeen)||ut>handEyeSeen+1e-6))
            {
                handEyeSeen=ut;
                bool eligible=DriveAcceptOptical(ut);
                var frame=new TimedAttitude(ut,q);
                if(!eligible){handEyeAnchor=null;}
                else if(!handEyeAnchor.HasValue)handEyeAnchor=frame;
                else
                {
                    TimedAttitude start=handEyeAnchor.Value;double dt=ut-start.UT;
                    if(dt>handEyeMaxPairSeconds||Q4.DistanceDeg(start.Q,frame.Q)>120)
                        handEyeAnchor=frame; // unusable interval, start again
                    else if(dt>=handEyePairSeconds)
                    {
                        HandEyeInterval pair;
                        if(HandEyeInterval.TryCreate(start,frame,handEyeRates,out pair))
                        {
                            double total=0;
                            for(int i=0;i<pair.SliceCount;i++){var s=pair.Slice(i);total+=s.Dt*Math.Sqrt(s.Rate.Norm2)/NavMath.RadPerDeg;}
                            // Exclude wrap/aliasing and very long integrated turns.
                            double net=Math.Sqrt(NavMath.Log(pair.OpticalDelta).Norm2)/NavMath.RadPerDeg;
                            if(total<=120&&(!driveSession||net>=.85*DriveLegRateDegS()*dt))
                            {
                                handEyePairs.Add(pair);
                                if(driveSession)DrivePairAccepted(now);
                            }
                        }
                        handEyeAnchor=driveSession? (TimedAttitude?)null:frame;
                    }
                }
            }
            // Retain enough gyro history for the current optical endpoint.
            // Raw interval slices are copied into immutable calibration pairs.
            double keep=handEyeAnchor.HasValue?Math.Min(handEyeAnchor.Value.UT,now-handEyeMaxPairSeconds-gyroHistorySeconds):now-handEyeMaxPairSeconds-gyroHistorySeconds;
            // Drop an anchor that cannot yield a valid interval even with delayed arrival.
            if(handEyeAnchor.HasValue&&now-handEyeAnchor.Value.UT>handEyeMaxPairSeconds+gyroHistorySeconds)
            {handEyeAnchor=null;keep=now-handEyeMaxPairSeconds-gyroHistorySeconds;}
            int remove=0;while(remove<handEyeRates.Count&&handEyeRates[remove].EndUT<keep)remove++;
            if(remove>0)handEyeRates.RemoveRange(0,remove);
            if(handEyeTask!=null)return;
            int n=handEyePairs.Count,validation=n/4;
            string progress=(n-validation)+"/"+handEyeMinTraining+" fit, "+validation+"/"+handEyeMinValidation+" validation";
            // Keep most recent fit diagnostic in separate field; progress is always visible.
            handEyeCamera.automaticGyroMountStatus=(driveSession?handEyeDriveStatus+" | ":
                n==64?"Buffer full; fit or cancel | ":"Rotate about different axes | ")+progress;
            if(handEyeStatus.StartsWith("Collecting")||handEyeStatus.StartsWith("Need more"))
                handEyeStatus="Collecting | "+progress+(n-validation>=handEyeMinTraining&&validation>=handEyeMinValidation?" | Fit ready":"");
        }
        private static string MountCov(HandEyeFit f,int i,int j)
        {
            double a=3600/NavMath.RadPerDeg;
            return Num(f.MountCovarianceRad2==null?double.NaN:f.MountCovarianceRad2[i,j]*a*a);
        }
        private void WriteHandEyeLog(HandEyeFit fit,HandEyeInterval[] data,string action)
        {
            if(data==null)return;
            string dir=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");Directory.CreateDirectory(dir);
            string path=Path.Combine(dir,"KST_"+DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",CultureInfo.InvariantCulture)+"_"+handEyeCamera.part.flightID);
            using(var log=new StreamWriter(path+".handeye.csv"))
            using(var rates=new StreamWriter(path+".handeye.gyro.csv"))
            {
                log.WriteLine("Interval,Validation,StartUT_s,EndUT_s,Duration_s,OpticalDeltaW,OpticalDeltaX,OpticalDeltaY,OpticalDeltaZ,ResidualX_arcsec,ResidualY_arcsec,ResidualZ_arcsec,ResidualNorm_arcsec,FitStatus,MountQw,MountQx,MountQy,MountQz,BiasX_deg_h,BiasY_deg_h,BiasZ_deg_h,TrainingRMS_arcsec,ValidationRMS_arcsec,MountSigma_arcsec,FormalMountSigma_arcsec,Motion_deg_s,AxisRatio,ValidationAxisRatio,BiasBlock,BiasBlockCount,DrivenCalibration,AdaptiveCalibration,CheckpointAction,CheckpointIntervals,PriorStatus,PriorID,PriorSigma_arcsec,PriorDataAngle_arcsec,PriorNIS,DataOnlyMountSigma_arcsec,DataVarianceScale,MountCovXX_arcsec2,MountCovXY_arcsec2,MountCovXZ_arcsec2,MountCovYY_arcsec2,MountCovYZ_arcsec2,MountCovZZ_arcsec2");
                rates.WriteLine("Interval,Slice,StartUT_s,EndUT_s,RateX_rad_s,RateY_rad_s,RateZ_rad_s");
                for(int i=0;i<data.Length;i++)
                {
                    var d=data[i];Q4 a=d.OpticalDelta;Q4 m=fit.Mount;
                    V3 localBias=fit.IntervalBias!=null?fit.IntervalBias[i]:fit.Bias;
                    V3 e=fit.ResidualArcsec!=null?d.Residual(m,localBias)*(3600/NavMath.RadPerDeg):new V3(double.NaN,double.NaN,double.NaN);
                    V3 b=localBias*(3600/NavMath.RadPerDeg);
                    string status=(fit.Status??"UNKNOWN").Replace(",",";").Replace("\r"," ").Replace("\n"," ");
                    log.WriteLine(string.Join(",",new[]{i.ToString(),KSTHandEye.IsValidation(i)?"1":"0",Num(d.StartUT),Num(d.EndUT),Num(d.Duration),Num(a.W),Num(a.X),Num(a.Y),Num(a.Z),
                        Num(e.X),Num(e.Y),Num(e.Z),Num(Math.Sqrt(e.Norm2)),status,Num(m.W),Num(m.X),Num(m.Y),Num(m.Z),
                        Num(b.X),Num(b.Y),Num(b.Z),Num(fit.TrainingRmsArcsec),Num(fit.ValidationRmsArcsec),Num(fit.MountSigmaArcsec),Num(fit.FormalMountSigmaArcsec),
                        Num(fit.MotionDegS),Num(fit.AxisRatio),Num(fit.ValidationAxisRatio),
                        (fit.BiasBlock!=null?fit.BiasBlock[i]:-1).ToString(),fit.BiasBlockCount.ToString(),driveSession?"1":"0",
                        driveSession&&drivePlan!=null&&drivePlan.Adaptive?"1":"0",action,data.Length.ToString(),fit.PriorStatus,fit.PriorId,Num(fit.PriorSigmaArcsec),
                        Num(fit.PriorDataAngleArcsec),Num(fit.PriorNis),Num(fit.DataOnlyMountSigmaArcsec),Num(fit.DataVarianceScale),
                        MountCov(fit,0,0),MountCov(fit,0,1),MountCov(fit,0,2),MountCov(fit,1,1),MountCov(fit,1,2),MountCov(fit,2,2)}));
                    double t=d.StartUT;
                    for(int j=0;j<d.SliceCount;j++)
                    {
                        var s=d.Slice(j);rates.WriteLine(string.Join(",",new[]{i.ToString(),j.ToString(),Num(t),Num(t+s.Dt),Num(s.Rate.X),Num(s.Rate.Y),Num(s.Rate.Z)}));t+=s.Dt;
                    }
                }
            }
        }
    }
}
