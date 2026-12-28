using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    // This module NEVER reads a Transform, Rigidbody angular velocity, truth
    // quaternion, or body position. All navigation inputs are sensor outputs.
    public sealed partial class ModuleKSTAttitudeComputer : PartModule
    {
        [KSPField] public bool fusionEnabled=false;
        // Fixed, calibrated rotation from gyro coordinates TO tracker camera coordinates.
        // For the first test use the same marker and Euler offsets on one part: zero.
        [KSPField] public Vector3 gyroToCameraEuler=Vector3.zero;
        [KSPField] public float opticalCrossAxisSigma_arcsec=1f;
        [KSPField] public float opticalRollSigma_arcsec=3f;
        [KSPField] public float gyroHistorySeconds=20f;
        // Maximum of the three principal-axis 3-sigma attitude errors (arcsec).
        [KSPField] public float maxAttitude3SigmaArcsec=300f;
        [KSPField] public float opticalNisGate=16.27f;
        [KSPField] public float maxGyroAgeSeconds=.25f;
        [KSPField] public bool logFusion=false;
        [KSPField(guiActive=true,guiName="MEKF")] public string fusionStatus="Off";
        [KSPField(guiActive=true,guiName="Fused q [w x y z]")] public string fusedQ="--";
        [KSPField(guiActive=true,guiName="Estimated bias [deg/h]")] public string estimatedBias="--";
        [KSPField(guiActive=true,guiName="Attitude sigma [arcsec]")] public string attitudeSigma="--";
        [KSPField(guiActive=true,guiName="Max attitude 3σ [arcsec]")] public string attitude3SigmaMax="--";
        private ModuleKSTGyroscope gyro;
        private DelayedMekf filter;
        private int sensorEpoch=-1,controlSession;
        private long lastSequence;
        private readonly List<GyroSample> samples=new List<GyroSample>();
        private float nextResolve;
        private StreamWriter log;
        private int logRows;
        private double lastLogUT=double.NaN,lastLogOpticalUT=double.NaN;
        private MekfValidity? lastLogValidity;
        [KSPEvent(guiActive=true,guiName="Toggle MEKF",active=true)]
        public void ToggleFusion(){CancelCalibration("Calibration cancelled: MEKF toggled");fusionEnabled=!fusionEnabled;ResetFilter();fusionStatus=fusionEnabled?"Waiting for sensors":"Off";}
        [KSPEvent(guiActive=true,guiName="Reset MEKF",active=true)]
        public void ResetFusion(){ResetFilter();fusionStatus="Waiting for optical";}
        [KSPEvent(guiActive=true,guiName="Toggle MEKF log",active=true)]
        public void ToggleLog(){logFusion=!logFusion;if(!logFusion){CloseLog();CloseSourceLog();}}
        private void ResetFilter()
        {
            controlSession++;filter=null;sensorEpoch=-1;lastSequence=0;ResetOpticalQueue();
            fusedQ=estimatedBias=attitudeSigma=attitude3SigmaMax="--";lastLogUT=lastLogOpticalUT=double.NaN;lastLogValidity=null;handEyeGuardStatus="--";
        }
        private void Update()
        {
            if(!HighLogic.LoadedSceneIsFlight||vessel==null||vessel!=FlightGlobals.ActiveVessel||!vessel.loaded||vessel.packed)
            {CancelCalibration("Vessel unavailable");if(filter!=null)ResetFilter();fusionStatus="Off / unavailable";return;}
            try
            {
                if(!fusionEnabled)
                {
                    if(filter!=null)ResetFilter();
                    TickCalibration();
                    TickGyroMountCalibration();
                    if(calTarget==null&&handEyeCamera==null&&Time.realtimeSinceStartup>=nextResolve){nextResolve=Time.realtimeSinceStartup+1;ResolveSensors();}
                    fusionStatus="Off";return;
                }
                if(calTarget!=null||handEyeCamera!=null)CancelCalibration("Calibration cancelled: MEKF enabled");
                if(!BindingsPresent()||Time.realtimeSinceStartup>=nextResolve)
                {nextResolve=Time.realtimeSinceStartup+1;if(!ResolveSensors())return;}
                if(gyro.NoiseSettings==null||!gyro.gyroEnabled||!gyro.LatestSampleValid)
                {if(filter!=null)ResetFilter();fusionStatus="Waiting for gyro";return;}
                if(filter==null||sensorEpoch!=gyro.Epoch)
                {
                    ResetFilter();sensorEpoch=gyro.Epoch;
                    filter=new DelayedMekf(new MekfSettings(gyro.NoiseSettings,gyroHistorySeconds,gyro.MaxGap,maxAttitude3SigmaArcsec,opticalNisGate));
                }
                DrainGyro();
                PollOpticalSources();
                MekfState x=filter.Current;double now=Planetarium.GetUniversalTime();
                double max3Sigma;
                MekfValidity reason=OutputValidity(now,maxGyroAgeSeconds,out max3Sigma);
                handEyeGuardStatus=(3*AutomaticMountGuardSigma()).ToString("F2",CultureInfo.InvariantCulture)+" arcsec (3 sigma)";
                if(!GyroReady())reason=MekfValidity.GYRO_UNAVAILABLE;
                bool valid=reason==MekfValidity.VALID;
                if(x==null){fusionStatus=reason+" | "+filter.Status;fusedQ=estimatedBias=attitudeSigma=attitude3SigmaMax="--";return;}
                double age=now-filter.LastOpticalUT;
                fusionStatus=reason+" | "+filter.Status+" | optical "+age.ToString("F2",CultureInfo.InvariantCulture)+" s";
                attitude3SigmaMax=NavMath.Finite(max3Sigma)?
                    string.Format(CultureInfo.InvariantCulture,"{0:F2} / {1:F2}",max3Sigma,maxAttitude3SigmaArcsec):"Invalid covariance";
                Q4 qr=x.Q;V3 b=x.Bias*(3600/NavMath.RadPerDeg);
                fusedQ=string.Format(CultureInfo.InvariantCulture,"{0:F7}, {1:F7}, {2:F7}, {3:F7}",qr.W,qr.X,qr.Y,qr.Z);
                estimatedBias=string.Format(CultureInfo.InvariantCulture,"{0:F2}, {1:F2}, {2:F2}",b.X,b.Y,b.Z);
                attitudeSigma=string.Format(CultureInfo.InvariantCulture,"{0:F2}, {1:F2}, {2:F2}",x.Sigma(0)*3600/NavMath.RadPerDeg,x.Sigma(1)*3600/NavMath.RadPerDeg,x.Sigma(2)*3600/NavMath.RadPerDeg);
                if(logFusion&&(x.UT!=lastLogUT||filter.LastOpticalUT!=lastLogOpticalUT||lastLogValidity!=reason||filter.AcceptedOptical!=lastLogAccepted))
                {
                    try{WriteLog(x,valid,reason,max3Sigma);lastLogUT=x.UT;lastLogOpticalUT=filter.LastOpticalUT;lastLogValidity=reason;lastLogAccepted=filter.AcceptedOptical;}
                    catch(Exception ex){logFusion=false;CloseLog();CloseSourceLog();Debug.LogWarning("[KST MEKF] Log error: "+ex.Message);}
                }
            }
            catch(Exception ex){CancelCalibration("Calibration error");ResetFilter();fusionStatus="MEKF error; check log";Debug.LogWarning("[KST MEKF] "+ex.Message);}
        }
        private void DrainGyro()
        {
            int oldReset=filter.ResetSerial;
            gyro.ReadSince(lastSequence,samples);
            foreach(GyroSample s in samples){filter.Push(s);lastSequence=s.Sequence;}
            if(filter.ResetSerial!=oldReset)ResetOpticalQueue();
        }
        // Main-thread navigation API for the attitude controller. Drain the
        // already available sensor queue so a physics callback need not wait
        // for the next rendering Update. No Unity attitude/rate is read.
        public bool TryGetControlNavigation(double ut,double maxExtrapolationSeconds,
            double accelerationSigmaDegS2,double maxPredicted3SigmaArcsec,out ControlNavigation nav,out string reason)
        {
            return TryGetControlNavigation(ut,maxExtrapolationSeconds,accelerationSigmaDegS2,
                maxPredicted3SigmaArcsec,false,out nav,out reason);
        }

        public bool TryGetControlNavigation(double ut,double maxExtrapolationSeconds,
            double accelerationSigmaDegS2,double maxPredicted3SigmaArcsec,bool deferPredictionGate,
            out ControlNavigation nav,out string reason)
        {
            nav=null;reason="MEKF_UNAVAILABLE";
            if(!fusionEnabled||filter==null||!GyroReady())return false;
            try
            {
                DrainGyro();
                if(!filter.TryControlNavigation(ut,Math.Min(maxExtrapolationSeconds,maxGyroAgeSeconds),
                    accelerationSigmaDegS2*NavMath.RadPerDeg,maxPredicted3SigmaArcsec,deferPredictionGate,out nav,out reason))return false;
                if(!ApplyControlMountGuard(nav,deferPredictionGate,maxPredicted3SigmaArcsec,out reason)){nav=null;return false;}
                nav.SensorEpoch=sensorEpoch;nav.ComputerSession=controlSession;return true;
            }
            catch(Exception ex)
            {
                ResetFilter();reason="NAV_ERROR: "+ex.Message;nav=null;return false;
            }
        }
        private bool GyroReady()
        {
            return gyro!=null&&gyro.gyroEnabled&&gyro.LatestSampleValid&&
                sensorEpoch==gyro.Epoch&&BindingsPresent()&&vessel!=null&&gyro.vessel==vessel&&
                vessel==FlightGlobals.ActiveVessel&&vessel.loaded&&!vessel.packed;
        }
        // Search-only snapshot at the image acquisition UT, not arrival UT.
        // The tracking uncertainty limit is independent of control validity.
        // No truth or Unity pose is consulted; the fixed mount is calibrated.
        public bool TryGetCameraTrackingPrior(ModuleKSTOpticalTracker requester,double imageUT,
            double maxPrior3SigmaArcsec,double maxExtrapolationSeconds,double accelerationSigmaDegS2,
            out MekfTrackingPrior prior,out string reason)
        {
            prior=null;reason="MEKF_UNAVAILABLE";
            if(!fusionEnabled||filter==null||requester==null||!GyroReady())return false;
            OpticalSource source=FindSource(requester);if(source==null){reason="MEKF_UNCALIBRATED_TRACKER";return false;}
            MekfState current=filter.Current;if(current==null){reason="MEKF_NOT_INITIALIZED";return false;}
            double now=Planetarium.GetUniversalTime();
            if(!NavMath.Finite(now)||now<current.UT-1e-6||now-current.UT>maxGyroAgeSeconds||
                imageUT>now+1e-6){reason="MEKF_GYRO_STALE";return false;}
            MekfState prediction;double extra;
            if(!filter.TryPredictAt(imageUT,maxExtrapolationSeconds,accelerationSigmaDegS2*NavMath.RadPerDeg,
                out prediction,out extra)){reason="MEKF_NO_TIMESTAMPED_PREDICTION";return false;}
            // Mount uncertainty affects search windows for this camera only.
            prior=MekfTrackingPrior.FromGyroState(TrackerMount.WithMountUncertainty(prediction,Math.Sqrt(source.MountSigma*source.MountSigma+AutomaticMountGuardSigma()*AutomaticMountGuardSigma())),source.Mount,filter.LastOpticalUT,extra);
            if(prior==null){reason="MEKF_INVALID_COVARIANCE";return false;}
            if(!NavMath.Finite(maxPrior3SigmaArcsec)||maxPrior3SigmaArcsec<=0||
                prior.Max3SigmaArcsec>maxPrior3SigmaArcsec)
            {reason="MEKF_PRIOR_UNCERTAIN";return false;}
            reason="MEKF_PRIOR_READY";return true;
        }
        // Main-thread API for future attitude controller. Results are in gyro
        // axes (gyro -> galaxy), stamped at latest actual gyro sample.
        public bool TryGetFusedAttitude(double maxAgeSeconds,out Q4 gyroToGalaxy,out double measurementUT)
        {
            gyroToGalaxy=new Q4(double.NaN,double.NaN,double.NaN,double.NaN);measurementUT=double.NaN;
            if(!fusionEnabled||filter==null||!GyroReady()||!(maxAgeSeconds>=0))return false;
            double ignored;if(OutputValidity(Planetarium.GetUniversalTime(),Math.Min(maxAgeSeconds,maxGyroAgeSeconds),out ignored)!=MekfValidity.VALID)return false;
            MekfState x=filter.Current;if(x==null)return false;
            gyroToGalaxy=x.Q;measurementUT=x.UT;return true;
        }
        private static string Num(double x){return x.ToString("R",CultureInfo.InvariantCulture);}
        private void WriteLog(MekfState x,bool valid,MekfValidity reason,double max3Sigma)
        {
            if(log==null)
            {
                string folder=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");
                Directory.CreateDirectory(folder);
                string file="KST_"+DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",CultureInfo.InvariantCulture)+"_"+GetInstanceID()+".mekf.csv";
                log=new StreamWriter(Path.Combine(folder,file));logRows=0;
                log.WriteLine("Epoch,UT_s,LastOpticalUT_s,OpticalAge_s,Qw,Qx,Qy,Qz,BiasX_deg_h,BiasY_deg_h,BiasZ_deg_h,SigmaX_arcsec,SigmaY_arcsec,SigmaZ_arcsec,BiasSigmaX_deg_h,BiasSigmaY_deg_h,BiasSigmaZ_deg_h,NIS,AcceptedOptical,Status,Valid,Attitude3SigmaMax_arcsec,Attitude3SigmaLimit_arcsec,ValidityReason,AutoMountGuardSigma_arcsec,RawAttitude3SigmaMax_arcsec");
            }
            Q4 q=x.Q;V3 b=x.Bias*(3600/NavMath.RadPerDeg);double sa=3600/NavMath.RadPerDeg;
            log.WriteLine(string.Join(",",new[]{sensorEpoch.ToString(),Num(x.UT),Num(filter.LastOpticalUT),Num(x.UT-filter.LastOpticalUT),
                Num(q.W),Num(q.X),Num(q.Y),Num(q.Z),Num(b.X),Num(b.Y),Num(b.Z),Num(x.Sigma(0)*sa),Num(x.Sigma(1)*sa),Num(x.Sigma(2)*sa),
                Num(x.Sigma(3)*sa),Num(x.Sigma(4)*sa),Num(x.Sigma(5)*sa),Num(filter.LastNis),filter.AcceptedOptical.ToString(),filter.Status,valid?"1":"0",Num(max3Sigma),Num(maxAttitude3SigmaArcsec),reason.ToString(),Num(AutomaticMountGuardSigma()),Num(x.Attitude3SigmaMaxArcsec())}));
            if(++logRows%50==0)log.Flush();
        }
        private void CloseLog(){if(log!=null){log.Dispose();log=null;}}
        private void OnDisable(){CancelCalibration("Computer disabled");ResetFilter();CloseLog();CloseSourceLog();}
        private void OnDestroy(){CancelCalibration("Computer destroyed");CloseLog();CloseSourceLog();}
    }
}
