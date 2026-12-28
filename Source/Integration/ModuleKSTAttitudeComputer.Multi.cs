using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeComputer
    {
        [KSPField] public float opticalReorderSeconds=3f;
        [KSPField] public float secondaryMountSigmaFloor_arcsec=3f;
        [KSPField] public int mountCalibrationPairs=20;
        [KSPField] public float mountCalibrationRmsLimit_arcsec=8f;
        [KSPField] public float mountCalibrationMaxGapSeconds=4f;
        [KSPField] public float mountCalibrationMaxRate_deg_s=.15f;
        [KSPField] public float mountCalibrationTimeoutSeconds=180f;
        [KSPField] public int mountCalibrationMinMatches=20;
        [KSPField] public float mountCalibrationMaxFitRms_arcsec=10f;
        [KSPField(guiActive=true,guiName="Tracker sources")] public string trackerSources="Not bound";
        [KSPField(guiActive=true,guiName="Mount calibration")] public string mountCalibrationStatus="Idle";

        private sealed class OpticalSource
        {
            public ModuleKSTOpticalTracker Camera;
            public Q4 Mount;
            public double MountSigma;
            public double[,] R;
            public int Id,Accepted,Rejected;
            public bool Reference,AutomaticMount,PreflightMount;
            public double Seen=double.NaN,AcceptedUT=double.NaN;
            public string Result="Waiting";
        }
        private sealed class PendingOptical
        {
            public OpticalSource Source;
            public double UT;
            public Q4 Q;
            public string Mode;
            public int Matched;
            public double RMS;
        }
        private readonly List<OpticalSource> sources=new List<OpticalSource>();
        private readonly List<PendingOptical> opticalQueue=new List<PendingOptical>();
        private string bindingKey="";
        private int boundPartCount=-1,lastLogAccepted=-1;
        private Vessel boundVessel;
        private double opticalNotBefore;
        private StreamWriter sourceLog;

        private bool ScanHardware(out ModuleKSTGyroscope g,out List<ModuleKSTOpticalTracker> cameras,out ModuleKSTOpticalTracker reference)
        {
            g=null;reference=null;cameras=new List<ModuleKSTOpticalTracker>();
            int gyros=0,computers=0,refs=0;
            if(vessel==null)return false;
            foreach(Part p in vessel.parts)foreach(PartModule mod in p.Modules)
            {
                var gg=mod as ModuleKSTGyroscope;if(gg!=null){g=gg;gyros++;}
                if(mod is ModuleKSTAttitudeComputer)computers++;
                var cam=mod as ModuleKSTOpticalTracker;
                if(cam!=null){cameras.Add(cam);if(cam.fusionReference){reference=cam;refs++;}}
            }
            cameras.Sort((a,b)=>a.part.flightID.CompareTo(b.part.flightID));
            if(gyros!=1||computers!=1||cameras.Count==0)
            {trackerSources="Need 1 gyro, 1 computer, >=1 tracker";return false;}
            for(int i=1;i<cameras.Count;i++)if(cameras[i].part.flightID==cameras[i-1].part.flightID)
            {trackerSources="Use one tracker module per part";return false;}
            if(cameras.Count==1&&refs==0&&string.IsNullOrEmpty(cameras[0].fusionMountKey))
                reference=cameras[0]; // backwards compatible single-camera craft
            else if(refs!=1)reference=null;
            return true;
        }
        private static ModuleKSTPreflightAlignment PreflightModule(ModuleKSTOpticalTracker camera)
        {
            ModuleKSTPreflightAlignment found=null;
            foreach(PartModule m in camera.part.Modules)
            {
                var p=m as ModuleKSTPreflightAlignment;
                if(p==null)continue;
                if(found!=null)return null; // duplicate module is invalid
                found=p;
            }
            return found;
        }
        private static bool TryPreflightMount(ModuleKSTGyroscope g,ModuleKSTOpticalTracker c,out MountPrior prior)
        {
            prior=null;var p=PreflightModule(c);
            return p!=null&&p.preflightUseForNavigation&&p.TryReadFlight(g,c,out prior);
        }
        private static string PreflightKey(ModuleKSTGyroscope g,ModuleKSTOpticalTracker r)
        {
            if(!string.IsNullOrEmpty(r.automaticGyroMountKey))return "";
            MountPrior prior;
            if(TryPreflightMount(g,r,out prior))
                return "|PREFLIGHT|"+prior.Id+"|"+Num(prior.Mount.W)+"|"+Num(prior.Mount.X)+"|"+
                    Num(prior.Mount.Y)+"|"+Num(prior.Mount.Z)+"|"+Num(prior.SigmaArcsec);
            var p=PreflightModule(r);
            return p!=null&&p.preflightUseForNavigation?"|PREFLIGHT_INVALID":"";
        }
        private bool TryReferenceMount(ModuleKSTGyroscope g,ModuleKSTOpticalTracker r,out Q4 mount,out double sigma)
        {
            mount=new Q4();sigma=0;
            if(TryDirectGyroMount(g,r,out mount,out sigma))return true;
            // A stale automatic calibration is never silently replaced by a zero Euler mount.
            if(!string.IsNullOrEmpty(r.automaticGyroMountKey))return false;
            MountPrior prior;
            if(TryPreflightMount(g,r,out prior))
            {mount=prior.Mount;sigma=Math.Max(Math.Max(.01,handEyeMountSigmaFloor_arcsec),prior.SigmaArcsec);return true;}
            var p=PreflightModule(r);
            if(p!=null&&p.preflightUseForNavigation)return false; // no silent manual fallback
            if(g.part!=r.part&&!allowManualSeparateGyroMount)return false;
            Quaternion q=Quaternion.Euler(gyroToCameraEuler); // static configuration only
            mount=new Q4(q.w,q.x,q.y,q.z).Unit();return true;
        }
        private static string VecKey(Vector3 v){return Num(v.x)+":"+Num(v.y)+":"+Num(v.z);}
        private static string CameraKey(ModuleKSTOpticalTracker c)
        {
            return c.part.flightID+"|"+c.opticalTransformName+"|"+VecKey(c.boresightEuler)+"|"+
                c.detectorPixels+"|"+Num(c.fieldOfViewDegrees)+"|"+c.patternIndexRelativePath;
        }
        private string MountKey(ModuleKSTGyroscope g,ModuleKSTOpticalTracker r,ModuleKSTOpticalTracker c)
        {
            return "KSTMountV1|"+g.part.flightID+"|"+g.gyroTransformName+"|"+VecKey(g.gyroBoresightEuler)+"|"+
                VecKey(gyroToCameraEuler)+"|"+CameraKey(r)+"|"+CameraKey(c)+
                (string.IsNullOrEmpty(r.automaticGyroMountKey)?"":"|AUTO|"+r.automaticGyroMountKey+"|"+r.automaticGyroMountQuaternion+"|"+Num(r.automaticGyroMountSigma_arcsec))+PreflightKey(g,r);
        }
        private static bool SameCatalog(ModuleKSTOpticalTracker a,ModuleKSTOpticalTracker b)
        {return string.Equals(a.patternIndexRelativePath,b.patternIndexRelativePath,StringComparison.Ordinal);}
        private bool BindingsPresent()
        {
            if(gyro==null||gyro.vessel!=vessel||vessel==null||boundVessel!=vessel||boundPartCount!=vessel.parts.Count||sources.Count==0)return false;
            foreach(var s in sources)if(s.Camera==null||s.Camera.vessel!=vessel)return false;
            return true;
        }
        private OpticalSource FindSource(ModuleKSTOpticalTracker c)
        {foreach(var s in sources)if(s.Camera==c)return s;return null;}
        private bool ResolveSensors()
        {
            ModuleKSTGyroscope g;ModuleKSTOpticalTracker r;List<ModuleKSTOpticalTracker> cams;
            bool hardware=ScanHardware(out g,out cams,out r);
            if(!hardware||r==null)
            {
                if(hardware)trackerSources="Select exactly one fusion reference";
                foreach(var c in cams)c.fusionSourceStatus="Not bound";
                if(filter!=null||sources.Count>0)ResetFilter();
                sources.Clear();bindingKey="";gyro=null;boundVessel=null;
                fusionStatus=trackerSources;return false;
            }
            string key=g.GetInstanceID()+"|"+r.GetInstanceID()+"|"+MountKey(g,r,r)+"|"+
                Num(opticalCrossAxisSigma_arcsec)+"|"+Num(opticalRollSigma_arcsec)+"|"+Num(secondaryMountSigmaFloor_arcsec)+"|"+allowManualSeparateGyroMount+"|"+Num(handEyeMountSigmaFloor_arcsec);
            Q4 referenceMount;double referenceSigma;bool referenceKnown=TryReferenceMount(g,r,out referenceMount,out referenceSigma);
            MountPrior referencePrior;
            bool referenceUsesPrior=referenceKnown&&string.IsNullOrEmpty(r.automaticGyroMountKey)&&TryPreflightMount(g,r,out referencePrior);
            var next=new List<OpticalSource>();
            foreach(var c in cams)
            {
                key+=";"+c.GetInstanceID()+"|"+CameraKey(c)+"|"+c.fusionReference+"|"+c.fusionMountKey+"|"+
                    c.fusionMountQuaternion+"|"+Num(c.fusionMountScatter_arcsec)+"|"+c.automaticGyroMountKey+"|"+
                    c.automaticGyroMountQuaternion+"|"+Num(c.automaticGyroMountSigma_arcsec);
                bool primary=c==r;Q4 m;double sigma=0;
                if(!primary&&!SameCatalog(c,r)){c.fusionMountStatus="Catalog differs from reference";c.fusionSourceStatus="Excluded";continue;}
                if(TryDirectGyroMount(g,c,out m,out sigma))
                {
                    c.fusionMountStatus=(primary?"Reference: ":"")+"Automatic gyro mount";
                    c.automaticGyroMountStatus="Calibrated; sigma "+sigma.ToString("F2",CultureInfo.InvariantCulture)+" arcsec";
                }
                else if(!string.IsNullOrEmpty(c.automaticGyroMountKey))
                {
                    c.fusionMountStatus="Automatic mount stale / invalid";
                    c.automaticGyroMountStatus="Recalibrate gyro mounting";c.fusionSourceStatus="Excluded";continue;
                }
                else if(primary)
                {
                    if(!referenceKnown){c.fusionMountStatus="Automatic gyro calibration required";c.fusionSourceStatus="Excluded";continue;}
                    m=referenceMount;sigma=referenceSigma;c.fusionMountStatus=referenceUsesPrior?"Reference: preflight estimate; sigma "+Num(sigma)+" arcsec":"Reference: configured gyro mount";
                }
                else if(!referenceKnown||!SameCatalog(c,r)||!c.TryReadMount(MountKey(g,r,c),out m))
                {c.fusionMountStatus="Uncalibrated / mount changed";c.fusionSourceStatus="Excluded";continue;}
                else
                {
                    double relative=Math.Max(Math.Max(.01,secondaryMountSigmaFloor_arcsec),c.fusionMountScatter_arcsec);
                    sigma=Math.Sqrt(referenceSigma*referenceSigma+relative*relative);
                    c.fusionMountStatus="Calibrated relative mount; sigma "+sigma.ToString("F2",CultureInfo.InvariantCulture)+" arcsec";
                }
                bool automatic=!string.IsNullOrEmpty(c.automaticGyroMountKey)||referenceUsesPrior||(!primary&&!string.IsNullOrEmpty(r.automaticGyroMountKey));
                var s=new OpticalSource{Camera=c,Reference=primary,AutomaticMount=automatic,PreflightMount=referenceUsesPrior&&string.IsNullOrEmpty(c.automaticGyroMountKey),Mount=m,MountSigma=sigma,Id=next.Count+1};
                s.R=KSTMekf.OpticalCovariance(m,Math.Sqrt(opticalCrossAxisSigma_arcsec*opticalCrossAxisSigma_arcsec+sigma*sigma),
                    Math.Sqrt(opticalRollSigma_arcsec*opticalRollSigma_arcsec+sigma*sigma));
                next.Add(s);
            }
            if(key!=bindingKey||boundVessel!=vessel||boundPartCount!=vessel.parts.Count)
            {
                ResetFilter();sources.Clear();sources.AddRange(next);bindingKey=key;gyro=g;boundPartCount=vessel.parts.Count;boundVessel=vessel;
            }
            trackerSources=sources.Count+"/"+cams.Count+" mounted | 1 gyro"+(referenceUsesPrior?" | preflight":"");
            if(sources.Count==0)fusionStatus="No calibrated tracker | calibrate gyro mounting";
            return sources.Count>0;
        }
        private void ResetOpticalQueue()
        {
            opticalQueue.Clear();opticalNotBefore=HighLogic.LoadedSceneIsFlight?Planetarium.GetUniversalTime():double.PositiveInfinity;lastLogAccepted=-1;
            foreach(var s in sources){s.Seen=s.AcceptedUT=double.NaN;s.Accepted=s.Rejected=0;s.Result="Waiting";if(s.Camera!=null)s.Camera.fusionSourceStatus="Waiting for fresh frame";}
        }
        private void PollOpticalSources()
        {
            double now=Planetarium.GetUniversalTime();
            foreach(var s in sources)
            {
                Q4 q;double ut,rms;string mode;int matched;
                if(s.Camera.TryGetFusionSample(gyroHistorySeconds,out q,out ut,out mode,out matched,out rms)&&
                    NavMath.Finite(ut)&&ut>=opticalNotBefore&&(!NavMath.Finite(s.Seen)||ut>s.Seen+1e-6))
                {
                    s.Seen=ut;
                    // The optical worker returns at most one newest solution per polling frame.
                    opticalQueue.Add(new PendingOptical{Source=s,UT=ut,Q=TrackerMount.GyroToInertial(q,s.Mount),Mode=mode,Matched=matched,RMS=rms});
                }
            }
            opticalQueue.Sort((a,b)=>{int c=a.UT.CompareTo(b.UT);return c!=0?c:a.Source.Id.CompareTo(b.Source.Id);});
            // WAIT_GYRO only if the acquisition epoch has not yet been sampled.
            // Bound pending memory/age and discard on any gyro/filter reset.
            for(int i=0;i<opticalQueue.Count;)
            {
                var p=opticalQueue[i];
                string result=now-p.UT>gyroHistorySeconds?"OPTICAL_QUEUE_EXPIRED":
                    filter.MeasureFromTracker(p.Source.Id,p.Q,p.UT,p.Source.R,Math.Min(gyroHistorySeconds,Math.Max(0,opticalReorderSeconds)));
                if(result=="WAIT_GYRO")
                {
                    if(opticalQueue.Count<=64)break;
                    result="OPTICAL_QUEUE_OVERFLOW";
                }
                bool accepted=result=="INITIALIZED"||result=="OPTICAL_ACCEPTED";
                var s=p.Source;s.Result=result;
                if(accepted){s.Accepted++;s.AcceptedUT=p.UT;}
                else
                {
                    s.Rejected++;
                    if(result=="OPTICAL_REJECTED_NIS"||result=="OPTICAL_REPLAY_CONFLICT")s.Camera.RequestFusionReacquisition(p.UT);
                }
                if(logFusion)try{WriteSourceLog(p,now,result);}catch(Exception ex){CloseSourceLog();Debug.LogWarning("[KST multi] Log error: "+ex.Message);logFusion=false;CloseLog();}
                opticalQueue.RemoveAt(i);
            }
            int recent=0;
            foreach(var s in sources)
            {
                double age=now-s.AcceptedUT;
                if(NavMath.Finite(age)&&age<=Math.Max(3,3/Math.Max(.1,s.Camera.estimatorHz)))recent++;
                s.Camera.fusionSourceStatus=(s.Reference?"REF ":"SEC ")+s.Result+" | accepted "+s.Accepted+
                    " rejected "+s.Rejected+" | "+(NavMath.Finite(age)?age.ToString("F1",CultureInfo.InvariantCulture)+" s ago":"no accepted frame");
            }
            trackerSources=recent+"/"+sources.Count+" recent | "+sources.Count+" mounted";
        }
        private void WriteSourceLog(PendingOptical p,double now,string result)
        {
            if(sourceLog==null)
            {
                string dir=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");Directory.CreateDirectory(dir);
                sourceLog=new StreamWriter(Path.Combine(dir,"KST_"+DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",CultureInfo.InvariantCulture)+"_"+GetInstanceID()+".multitracker.csv"));
                sourceLog.WriteLine("Session,Epoch,ResetSerial,SourceID,PartFlightID,Role,AcquisitionUT_s,ArrivalUT_s,Age_s,Result,NIS,Replayed,AcceptedOptical,LastOpticalUT_s,SourceAccepted,SourceRejected,OpticalMode,Matched,FitRMS_arcsec,MountSigma_arcsec,Qw,Qx,Qy,Qz,MountSource");
            }
            var s=p.Source;
            bool attempted=result!="OPTICAL_QUEUE_EXPIRED"&&result!="OPTICAL_QUEUE_OVERFLOW";
            sourceLog.WriteLine(string.Join(",",new[]{controlSession.ToString(),sensorEpoch.ToString(),filter.ResetSerial.ToString(),s.Id.ToString(),s.Camera.part.flightID.ToString(),s.Reference?"REF":"SEC",
                Num(p.UT),Num(now),Num(now-p.UT),result,Num(attempted?filter.LastNis:double.NaN),
                (attempted?filter.LastReplayCount:0).ToString(),filter.AcceptedOptical.ToString(),Num(filter.LastOpticalUT),s.Accepted.ToString(),s.Rejected.ToString(),p.Mode,p.Matched.ToString(),Num(p.RMS),Num(s.MountSigma),
                Num(p.Q.W),Num(p.Q.X),Num(p.Q.Y),Num(p.Q.Z),s.PreflightMount?"PREFLIGHT":s.AutomaticMount?"CALIBRATED":"CONFIGURED"}));
            sourceLog.Flush();
        }
        private void CloseSourceLog(){if(sourceLog!=null){sourceLog.Dispose();sourceLog=null;}}

        // Mount calibration is entirely optical, with gyro used only as a rate guard.
        private ModuleKSTOpticalTracker calReference,calTarget;
        private ModuleKSTGyroscope calGyro;
        private string calKey;
        private int calEpoch;
        private long calSequence;
        private double calStart,calRefSeen,calSecSeen,calLastGyroUT;
        private float calWallStart;
        private readonly List<TimedAttitude> calRefs=new List<TimedAttitude>(),calSeconds=new List<TimedAttitude>();
        private readonly List<Q4> calMounts=new List<Q4>();
        private readonly List<GyroSample> calRates=new List<GyroSample>();
        public void SelectFusionReference(ModuleKSTOpticalTracker camera)
        {
            if(fusionEnabled||calTarget!=null||handEyeCamera!=null){camera.fusionMountStatus="Turn MEKF off and cancel calibration first";return;}
            ModuleKSTGyroscope g;ModuleKSTOpticalTracker r;List<ModuleKSTOpticalTracker> cams;
            if(!ScanHardware(out g,out cams,out r)||!cams.Contains(camera))return;
            foreach(var c in cams)c.fusionReference=c==camera;
            bindingKey="";ResolveSensors();
        }
        public void StartMountCalibration(ModuleKSTOpticalTracker camera)
        {
            if(fusionEnabled||calTarget!=null||handEyeCamera!=null){camera.fusionMountStatus="MEKF must be off; finish/cancel other calibration";return;}
            ModuleKSTGyroscope g;ModuleKSTOpticalTracker r;List<ModuleKSTOpticalTracker> cams;
            if(!ScanHardware(out g,out cams,out r)||r==null||r==camera||!cams.Contains(camera)||!SameCatalog(camera,r))
            {camera.fusionMountStatus="Select other reference; use same catalog";return;}
            Q4 knownReference;double knownSigma;
            if(!TryReferenceMount(g,r,out knownReference,out knownSigma))
            {camera.fusionMountStatus="Calibrate reference gyro mounting first";return;}
            if(!string.IsNullOrEmpty(camera.automaticGyroMountKey))
            {camera.fusionMountStatus="Clear automatic mount before relative calibration";return;}
            if(!r.CanMountSample()||!camera.CanMountSample()||!g.gyroEnabled||!g.LatestSampleValid)
            {camera.fusionMountStatus="Open both camera panels; enable gyro";return;}
            calTarget=camera;calReference=r;calGyro=g;calKey=MountKey(g,r,camera);calEpoch=g.Epoch;
            calStart=Planetarium.GetUniversalTime();calWallStart=Time.realtimeSinceStartup;
            calSequence=0;calRefSeen=calSecSeen=calLastGyroUT=double.NaN;calRefs.Clear();calSeconds.Clear();calMounts.Clear();
            r.BeginMountSampling();camera.BeginMountSampling();mountCalibrationStatus="Collecting independent optical pairs";
        }
        [KSPEvent(guiActive=true,guiName="Cancel mount calibration",active=true)]
        public void CancelMountCalibration(){CancelCalibration("Cancelled");}
        private void CancelCalibration(string why)
        {
            CancelGyroMountCalibration(why);
            if(calTarget==null&&calReference==null)return;
            if(calTarget!=null){calTarget.fusionMountStatus=why;calTarget.EndMountSampling();}
            if(calReference!=null)calReference.EndMountSampling();
            calReference=null;calTarget=null;calGyro=null;calRefs.Clear();calSeconds.Clear();calMounts.Clear();mountCalibrationStatus=why;
            nextResolve=Time.realtimeSinceStartup+1;
        }
        private void TickCalibration()
        {
            if(calTarget==null)return;
            Q4 knownReference;double knownSigma;
            if(calReference==null||calGyro==null||calGyro.vessel!=vessel||!calTarget.MountSamplingActive||!calReference.MountSamplingActive||
                !calReference.fusionReference||!calGyro.gyroEnabled||!calGyro.LatestSampleValid||calGyro.Epoch!=calEpoch||
                MountKey(calGyro,calReference,calTarget)!=calKey||!TryReferenceMount(calGyro,calReference,out knownReference,out knownSigma))
            {CancelCalibration("Calibration interrupted / configuration changed");return;}
            if(Time.realtimeSinceStartup-calWallStart>Math.Max(10,mountCalibrationTimeoutSeconds))
            {CancelCalibration("Calibration timed out; check clear sky and cadence");return;}
            calGyro.ReadSince(calSequence,calRates);
            foreach(var s in calRates)
            {
                calSequence=s.Sequence;if(s.EndUT<=calStart)continue;
                if(s.Saturated||!NavMath.Finite(s.Rate)||Math.Sqrt(s.Rate.Norm2)/NavMath.RadPerDeg>mountCalibrationMaxRate_deg_s||
                    (NavMath.Finite(calLastGyroUT)&&Math.Abs(s.StartUT-calLastGyroUT)>1e-6))
                {CancelCalibration("Calibration aborted: motion or gyro gap");return;}
                calLastGyroUT=s.EndUT;
            }
            if(!NavMath.Finite(calLastGyroUT)||Planetarium.GetUniversalTime()-calLastGyroUT>maxGyroAgeSeconds)return;
            Q4 q;double ut,rms;string mode;int matched;
            double age=Math.Max(5,gyroHistorySeconds);
            if(calReference.TryGetFusionSample(age,out q,out ut,out mode,out matched,out rms)&&ut>=calStart&&
                (!NavMath.Finite(calRefSeen)||ut>calRefSeen+1e-6)&&mode!="MEKF_TRACKING"&&matched>=mountCalibrationMinMatches&&NavMath.Finite(rms)&&rms<=mountCalibrationMaxFitRms_arcsec)
            {
                calRefSeen=ut;
                calRefs.Add(new TimedAttitude(ut,TrackerMount.GyroToInertial(q,knownReference)));
                if(calRefs.Count>64)calRefs.RemoveAt(0);
            }
            if(calTarget.TryGetFusionSample(age,out q,out ut,out mode,out matched,out rms)&&ut>=calStart&&
                (!NavMath.Finite(calSecSeen)||ut>calSecSeen+1e-6)&&mode!="MEKF_TRACKING"&&matched>=mountCalibrationMinMatches&&NavMath.Finite(rms)&&rms<=mountCalibrationMaxFitRms_arcsec)
            {
                calSecSeen=ut;calSeconds.Add(new TimedAttitude(ut,q));if(calSeconds.Count>64)calSeconds.RemoveAt(0);
            }
            while(calSeconds.Count>0&&calRefs.Count>0&&calSeconds[0].UT<=calRefs[calRefs.Count-1].UT+1e-6&&calSeconds[0].UT<=calLastGyroUT)
            {
                TimedAttitude sec=calSeconds[0];calSeconds.RemoveAt(0);
                if(TrackerMount.TryReferenceAt(calRefs,sec.UT,mountCalibrationMaxGapSeconds,mountCalibrationMaxRate_deg_s,out q))
                    calMounts.Add(TrackerMount.GyroToCamera(sec.Q,q));
            }
            int count=Math.Max(3,Math.Min(100,mountCalibrationPairs));
            mountCalibrationStatus="Pairs "+calMounts.Count+"/"+count;
            calTarget.fusionMountStatus=mountCalibrationStatus;
            if(calMounts.Count<count)return;
            Q4 mount;double scatter,peak;
            if(!TrackerMount.TryFit(calMounts,count,mountCalibrationRmsLimit_arcsec,out mount,out scatter,out peak))
            {CancelCalibration("Mount fit rejected: RMS "+scatter.ToString("F2",CultureInfo.InvariantCulture)+" arcsec");return;}
            calTarget.StoreMount(mount,calKey,scatter);
            Debug.Log("[KST multi] Optical mount calibrated for part "+calTarget.part.flightID+" | "+calTarget.fusionMountQuaternion+
                " | RMS "+Num(scatter)+" arcsec | max "+Num(peak));
            CancelCalibration("Mount calibrated: RMS "+scatter.ToString("F2",CultureInfo.InvariantCulture)+" arcsec");
            bindingKey="";ResolveSensors();
        }
    }
}
