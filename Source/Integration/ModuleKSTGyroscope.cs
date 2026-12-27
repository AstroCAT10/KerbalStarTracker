using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    // Truth is confined to the simulated transducer and its optional diagnostic
    // file. Consumers receive GyroSample only, with no ideal rate or true pose.
    public sealed class ModuleKSTGyroscope : PartModule
    {
        [KSPField] public bool gyroEnabled=true;
        [KSPField] public string gyroTransformName="gyroOrigin";
        [KSPField] public Vector3 gyroBoresightEuler=Vector3.zero;
        [KSPField] public float gyroSampleHz=50f;
        [KSPField] public float initialBiasStd_deg_h=30f;
        [KSPField] public float arw_deg_sqrt_h=.05f;
        [KSPField] public float biasWalk_deg_h_sqrt_h=10f;
        [KSPField] public float fullScale_deg_s=250f;
        [KSPField] public float quantization_deg_s=.0001f;
        [KSPField] public float maxSampleGapSeconds=.25f;
        [KSPField] public int randomSeed=2026;
        [KSPField] public bool logGyroTruth=false;
        [KSPField(guiActive=true,guiName="Gyroscope")] public string gyroStatus="Off";
        [KSPField(guiActive=true,guiName="Rate [deg/s]")] public string gyroRate="--";
        [KSPField] public float gyroTimestampLagSeconds = 0.0f;
        private Transform origin;
        private GyroEmulator emulator;
        private bool sampled;
        private Q4 previousTruth;
        private double previousUT;
        private long sequence;
        private int epoch;
        private readonly Queue<GyroSample> queue=new Queue<GyroSample>();
        private StreamWriter log;
        private int logRows;
        public int Epoch {get{return epoch;}}
        public bool LatestSampleValid {get;private set;}
        public GyroSettings NoiseSettings {get{return emulator==null?null:emulator.Settings;}}
        public double MaxGap {get{return Math.Max(.1,Math.Max(maxSampleGapSeconds,2.0/Math.Max(1,gyroSampleHz)));}}
        public override void OnStart(StartState state)
        {
            base.OnStart(state);if(!HighLogic.LoadedSceneIsFlight)return;
            origin=string.IsNullOrEmpty(gyroTransformName)?null:part.FindModelTransform(gyroTransformName);
            try{emulator=new GyroEmulator(new GyroSettings(initialBiasStd_deg_h,arw_deg_sqrt_h,biasWalk_deg_h_sqrt_h,fullScale_deg_s,quantization_deg_s),randomSeed);}
            catch(Exception ex){gyroStatus="Invalid configuration";Debug.LogError("[KST gyro] "+ex);}
        }
        [KSPEvent(guiActive=true,guiName="Toggle gyroscope",active=true)]
        public void ToggleGyro(){gyroEnabled=!gyroEnabled;BreakInterval(gyroEnabled?"Waiting for sample":"Off");}
        [KSPEvent(guiActive=true,guiName="Toggle gyro validation log",active=true)]
        public void ToggleGyroLog(){logGyroTruth=!logGyroTruth;if(!logGyroTruth)CloseLog();}
        // Main-thread consumer API. Epoch changes on invalid/discontinuous
        // intervals; sample sequence IDs are monotonic for this module lifetime.
        public void ReadSince(long after,List<GyroSample> output)
        {
            output.Clear();foreach(GyroSample s in queue)if(s.Sequence>after)output.Add(s);
        }
        private void BreakInterval(string reason)
        {
            if(sampled||queue.Count>0){epoch++;queue.Clear();}
            sampled=false;LatestSampleValid=false;gyroStatus=reason;gyroRate="--";
        }
        private static Q4 Convert(Quaternion q){return new Q4(q.w,q.x,q.y,q.z).Unit();}
        private Q4 TruthPose()
        {
            Transform mount=origin==null?part.transform:origin;
            // Compose in double precision after reading Unity float transforms.
            // Same reference frame as the optical catalog, including KSP
            // rotating/floating world-frame changes. Never returned by ReadSince.
            Q4 g=Convert(GalaxyCubeControl.Instance.transform.rotation);
            return (g.Inverse()*Convert(mount.rotation)*Convert(Quaternion.Euler(gyroBoresightEuler))).Unit();
        }
        private void FixedUpdate()
        {
            if(!HighLogic.LoadedSceneIsFlight||!gyroEnabled||emulator==null||vessel==null||
                vessel!=FlightGlobals.ActiveVessel||!vessel.loaded||vessel.packed||GalaxyCubeControl.Instance==null)
            {BreakInterval("Off / unavailable");return;}
            try
            {
                double rawUT = Planetarium.GetUniversalTime();
                double ut = rawUT - gyroTimestampLagSeconds;
                if (!NavMath.Finite(ut)){BreakInterval("Invalid UT");return;}
                if(!sampled){previousTruth=TruthPose();previousUT=ut;sampled=true;gyroStatus="Initializing";return;}
                double dt=ut-previousUT;
                if(dt<0||dt>MaxGap){BreakInterval("Time discontinuity");previousTruth=TruthPose();previousUT=ut;sampled=true;return;}
                if(dt<=0||dt<.95/Math.Max(1,Math.Min(200,gyroSampleHz)))return;
                Q4 q=TruthPose();
                // Reject an interval whose principal rotation is close to
                // pi: sampled orientations cannot resolve multi-turn aliasing.
                V3 ideal=NavMath.IntervalRate(previousTruth,q,dt);
                if(Math.Sqrt(ideal.Norm2)*dt>=Math.PI*.95){BreakInterval("Aliased rotation");return;}
                GyroSample s=emulator.Measure(++sequence,previousUT,ut,ideal);
                previousTruth=q;previousUT=ut;
                LatestSampleValid=!s.Saturated;queue.Enqueue(s);while(queue.Count>0&&queue.Peek().EndUT<ut-125)queue.Dequeue();
                V3 deg=s.Rate*(1/NavMath.RadPerDeg);
                gyroRate=string.Format(CultureInfo.InvariantCulture,"{0:F4}, {1:F4}, {2:F4}",deg.X,deg.Y,deg.Z);
                gyroStatus=s.Saturated?"SATURATED":string.Format(CultureInfo.InvariantCulture,"{0:F1} Hz",1/dt);
                if(logGyroTruth)try{WriteLog(s,q,ideal,emulator.DiagnosticBias);}catch(Exception ex){logGyroTruth=false;CloseLog();Debug.LogWarning("[KST gyro] Log error: "+ex.Message);}
            }
            catch(Exception ex){BreakInterval("Gyro error");Debug.LogWarning("[KST gyro] "+ex.Message);}
        }
        private static string Num(double x){return x.ToString("R",CultureInfo.InvariantCulture);}
        private void WriteLog(GyroSample s,Q4 truth,V3 ideal,V3 bias)
        {
            if(log==null)
            {
                string folder=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");
                Directory.CreateDirectory(folder);
                string filename="KST_"+DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",CultureInfo.InvariantCulture)+"_"+GetInstanceID()+".gyro.csv";
                log=new StreamWriter(Path.Combine(folder,filename));logRows=0;
                log.WriteLine("Epoch,Sequence,StartUT_s,UT_s,TrueQw,TrueQx,TrueQy,TrueQz,IdealX_deg_s,IdealY_deg_s,IdealZ_deg_s,MeasuredX_deg_s,MeasuredY_deg_s,MeasuredZ_deg_s,TrueBiasX_deg_h,TrueBiasY_deg_h,TrueBiasZ_deg_h,Saturated");
            }
            V3 a=ideal*(1/NavMath.RadPerDeg),m=s.Rate*(1/NavMath.RadPerDeg),b=bias*(3600/NavMath.RadPerDeg);
            log.WriteLine(string.Join(",",new[]{epoch.ToString(),s.Sequence.ToString(),Num(s.StartUT),Num(s.EndUT),
                Num(truth.W),Num(truth.X),Num(truth.Y),Num(truth.Z),Num(a.X),Num(a.Y),Num(a.Z),
                Num(m.X),Num(m.Y),Num(m.Z),Num(b.X),Num(b.Y),Num(b.Z),s.Saturated?"1":"0"}));
            if(++logRows%50==0)log.Flush();
        }
        private void CloseLog(){if(log!=null){log.Dispose();log=null;}}
        private void OnDisable(){BreakInterval("Off");CloseLog();}
        private void OnDestroy(){CloseLog();}
    }
}
