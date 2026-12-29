using System;
using System.Collections.Generic;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField] public int orbitalTargetMode=0;
        [KSPField] public bool orbitalUseConfiguredMount=false;
        // G->P, P +Z nose, +Y top. Only used when explicitly enabled.
        [KSPField] public float orbitalMountW=1f;
        [KSPField] public float orbitalMountX=0f;
        [KSPField] public float orbitalMountY=0f;
        [KSPField] public float orbitalMountZ=0f;
        [KSPField] public float orbitalMaxCaptureSeconds=600f;
        [KSPField] public float orbitalStartRate_deg_s=.25f;
        [KSPField] public float orbitalPositionJumpTolerance_m=25f;
        [KSPField] public float orbitalVelocityJumpTolerance_m_s=5f;
        [KSPField(guiActive=true,guiName="Orbital roll offset (deg)")]
        [UI_FloatRange(minValue=-180f,maxValue=180f,stepIncrement=5f)]
        public float orbitalRoll_deg=0f;
        [KSPField(guiActive=true,guiName="Orbital pointing mode")] public string orbitalModeDisplay="Prograde";
        [KSPField(guiActive=true,guiName="Orbital mounting G to P")] public string orbitalMountDisplay="Measure or configure";
        [KSPField(guiActive=true,guiName="Orbital guidance status")] public string orbitalStatus="Off";
        [KSPField(guiActive=true,guiName="Orbital nose error (deg)")] public string orbitalNoseError="--";
        [KSPField(guiActive=true,guiName="Orbital target rate (deg/s)")] public string orbitalRateDisplay="--";
        // Saved mechanical survey, not a navigation attitude. KSP persists
        // these fields in the controller part's MODULE node in the save.
        [KSPField(isPersistant=true)] public string orbitalSurveyIdentity="";
        [KSPField(isPersistant=true)] public string orbitalSurveyQuaternion="";
        // Explicit manually configured override remains supported.
        [KSPField] public float orbitalSurveyVerifyTolerance_deg=.10f;

        public override void OnStart(StartState state)
        {
            base.OnStart(state);
            if(!HighLogic.LoadedSceneIsFlight)return;
            orbitalModeDisplay=orbitalTargetMode>=0&&orbitalTargetMode<=9?
                ((OrbitalPointing)orbitalTargetMode).ToString():"Invalid mode";
            orbitalMountDisplay=orbitalUseConfiguredMount?"Configured (verify / preview)":
                string.IsNullOrEmpty(orbitalSurveyQuaternion)?"Measure or configure":"Saved survey (verify before use)";
            DashboardInitPAW();
        }

        // Explicit measurement or validation at an arm/preview boundary only.
        // No live vehicle attitude is supplied to the estimator or controller.
        private static Q4 ConvertOrbitQuaternion(Quaternion q)
        {return new Q4(q.w,q.x,q.y,q.z).Unit();}
        private ModuleKSTGyroscope FindOrbitalGyro()
        {
            ModuleKSTGyroscope found=null;int count=0;
            foreach(Part p in vessel.parts)foreach(PartModule m in p.Modules)
            {var g=m as ModuleKSTGyroscope;if(g!=null){found=g;count++;}}
            if(count!=1)throw new ArgumentException("Orbital pointing needs exactly one gyro");
            return found;
        }
        private static string OrbitGyroHardware(ModuleKSTGyroscope g)
        {
            var e=g.gyroBoresightEuler;
            return g.part.flightID.ToString(IC)+"|"+g.gyroTransformName+"|"+Num(e.x)+"|"+Num(e.y)+"|"+Num(e.z);
        }
        private string OrbitSurveyIdentity(ModuleKSTGyroscope g)
        {
            Part cp=vessel.GetReferenceTransformPart();
            if(cp==null||vessel.ReferenceTransform==null||cp.vessel!=vessel||cp.flightID==0||g.part.flightID==0||part.flightID==0)
                throw new ArgumentException("No identifiable control point; select Control From Here");
            // Part flight IDs survive a save/reload. Include the full rigid
            // attachment topology and path to the actual reference transform.
            var topology=new List<string>();
            foreach(Part p in vessel.parts)
                topology.Add(p.flightID.ToString(IC)+":"+(p.parent==null?"root":p.parent.flightID.ToString(IC)));
            topology.Sort(StringComparer.Ordinal);
            Transform r=vessel.ReferenceTransform;
            var path=new List<string>();
            Transform t=r;
            while(t!=null&&t!=cp.transform)
            {
                path.Add(t.name+":"+t.GetSiblingIndex().ToString(IC));t=t.parent;
            }
            // Some stock references are external proxies. Their name + owning
            // part is checked here; relative geometry is checked at each arm.
            string referencePath=t==cp.transform?string.Join("/",path.ToArray()):"proxy:"+r.name;
            return "KST-pointing-v1|"+part.flightID.ToString(IC)+"|"+cp.flightID.ToString(IC)+"|"+
                referencePath+"|"+OrbitGyroHardware(g)+"|"+string.Join(",",topology.ToArray());
        }
        private Q4 SurveyRelativeOrbitMount(ModuleKSTGyroscope g)
        {
            Transform t=string.IsNullOrEmpty(g.gyroTransformName)?null:g.part.FindModelTransform(g.gyroTransformName);
            Q4 qGW=(ConvertOrbitQuaternion((t==null?g.part.transform:t).rotation)*
                ConvertOrbitQuaternion(Quaternion.Euler(g.gyroBoresightEuler))).Unit();
            Q4 pToControl=Q4.FromColumns(new V3(-1,0,0),new V3(0,0,1),new V3(0,1,0));
            Q4 qPW=(ConvertOrbitQuaternion(vessel.ReferenceTransform.rotation)*pToControl).Unit();
            return (qPW.Inverse()*qGW).Unit();
        }
        private Q4 ParseSavedOrbitMount()
        {
            var a=orbitalSurveyQuaternion.Split(',');
            double w,x,y,z;
            if(a.Length!=4||!double.TryParse(a[0],System.Globalization.NumberStyles.Float,IC,out w)||
                !double.TryParse(a[1],System.Globalization.NumberStyles.Float,IC,out x)||
                !double.TryParse(a[2],System.Globalization.NumberStyles.Float,IC,out y)||
                !double.TryParse(a[3],System.Globalization.NumberStyles.Float,IC,out z)||
                !NavMath.Finite(w)||!NavMath.Finite(x)||!NavMath.Finite(y)||!NavMath.Finite(z)||
                Math.Abs(w*w+x*x+y*y+z*z-1)>1e-5)
                throw new ArgumentException("Saved pointing mount invalid; measure again");
            return new Q4(w,x,y,z).Unit();
        }
        // Identity-only readiness used by the dashboard; no pose survey here.
        private bool OrbitMountIdentityReady(out string why)
        {
            try
            {
                if(orbitalUseConfiguredMount)
                {new Q4(orbitalMountW,orbitalMountX,orbitalMountY,orbitalMountZ).Unit();why="Configured override (not surveyed)";return true;}
                if(string.IsNullOrEmpty(orbitalSurveyIdentity)||string.IsNullOrEmpty(orbitalSurveyQuaternion))
                    throw new ArgumentException("Measure pointing mount for this control point");
                if(OrbitSurveyIdentity(FindOrbitalGyro())!=orbitalSurveyIdentity)
                    throw new ArgumentException("Control point / gyro / attachment topology changed; measure again");
                Q4 saved=ParseSavedOrbitMount();why="Saved "+QText(saved)+"; geometry verified at arm";return true;
            }
            catch(Exception ex){why=ex.Message;return false;}
        }
        [KSPEvent(guiActive=true,guiName="Measure orbital pointing mount (disarmed)",active=true)]
        public void MeasureOrbitMount()
        {
            if(mode!=Mode.Off||MissionOwnsSequence||(mission!=null&&mission.Phase==OrbitMissionPhase.Suspended))
            {orbitalStatus="Disengage / abort mission first";return;}
            if(!BasicContext()||Math.Abs(TimeWarp.CurrentRate-1f)>.001f||vessel.ReferenceTransform==null)
            {orbitalStatus="Need active control point at 1x physics";return;}
            try
            {
                var g=FindOrbitalGyro();string identity=OrbitSurveyIdentity(g);
                Q4 q=SurveyRelativeOrbitMount(g);
                string record=string.Join(",",new[]{Num(q.W),Num(q.X),Num(q.Y),Num(q.Z)});
                orbitalSurveyIdentity=identity;orbitalSurveyQuaternion=record;
                orbitalUseConfiguredMount=false;
                orbitalMountDisplay="Saved "+QText(q);
                orbitalStatus="Fixed relative mount measured and saved";
            }
            catch(Exception ex){orbitalStatus="Mount: "+ex.Message;}
        }
        internal void ClearOrbitSurvey()
        {
            if(!DashboardCanEdit)return;
            orbitalSurveyIdentity=orbitalSurveyQuaternion="";
            orbitalMountDisplay=orbitalUseConfiguredMount?"Configured override":"Measure or configure";
            orbitalStatus="Saved survey cleared";
        }
        private Q4 GetOrbitMount()
        {
            if(orbitalUseConfiguredMount)
            {
                Q4 q=new Q4(orbitalMountW,orbitalMountX,orbitalMountY,orbitalMountZ).Unit();
                orbitalMountDisplay="Configured "+QText(q);return q;
            }
            string why;if(!OrbitMountIdentityReady(out why))throw new ArgumentException(why);
            if(!BasicContext()||Math.Abs(TimeWarp.CurrentRate-1f)>.001f)
                throw new ArgumentException("Pointing mount validation requires unpacked 1x physics");
            if(!(orbitalSurveyVerifyTolerance_deg>0&&orbitalSurveyVerifyTolerance_deg<=.25f))
                throw new ArgumentException("Invalid pointing mount verification tolerance");
            Q4 saved=ParseSavedOrbitMount();
            // Compare the stored mechanical geometry against a fresh relative
            // measurement ONLY at a preview/arm boundary. Never replace the
            // saved quaternion automatically or use the measurement as attitude.
            if(Q4.DistanceDeg(saved,SurveyRelativeOrbitMount(FindOrbitalGyro()))>orbitalSurveyVerifyTolerance_deg)
                throw new ArgumentException("Saved pointing geometry changed; measure again");
            orbitalMountDisplay="Verified saved "+QText(saved);return saved;
        }

        private OrbitalPointing GetOrbitalPointing()
        {
            if(orbitalTargetMode<0||orbitalTargetMode>9)throw new ArgumentException("Invalid orbital pointing mode");
            return (OrbitalPointing)orbitalTargetMode;
        }

        [KSPEvent(guiActive=true,guiName="Cycle orbital pointing mode (disarmed)",active=true)]
        public void CycleOrbitTarget()
        {
            if(mode!=Mode.Off){orbitalStatus="Disengage first";return;}
            orbitalTargetMode=(Math.Max(0,Math.Min(9,orbitalTargetMode))+1)%10;
            orbitalModeDisplay=GetOrbitalPointing().ToString();orbitalStatus="Selected; preview or engage";
        }
        // Isolated game translational-state adapter. Do not read vessel/part
        // attitude, angular velocity, SAS directions, or the navball. Galaxy
        // transform is the catalog WORLD->INERTIAL coordinate mapping only.
        private sealed class KspOrbitSource : IOrbitalStateSource
        {
            private readonly Vessel craft;
            private readonly CelestialBody centralBody;
            public KspOrbitSource(Vessel v)
            {
                craft=v;centralBody=v==null?null:v.mainBody;
                if(centralBody==null)throw new ArgumentException("No orbital primary");
            }
            public OrbitalState Read(double ut)
            {
                double now=Planetarium.GetUniversalTime();
                if(!NavMath.Finite(now)||Math.Abs(now-ut)>1e-6)throw new ArgumentException("Orbital state epoch mismatch");
                if(!HighLogic.LoadedSceneIsFlight||craft==null||craft!=FlightGlobals.ActiveVessel||
                    !craft.loaded||craft.packed||craft.LandedOrSplashed||craft.mainBody!=centralBody||
                    craft.orbit==null||GalaxyCubeControl.Instance==null)
                    throw new ArgumentException("Orbital primary/active state changed");
                if(centralBody.atmosphere&&craft.altitude<centralBody.atmosphereDepth)
                    throw new ArgumentException("Orbital guidance requires vacuum coast");
                if(!NavMath.Finite(craft.altitude)||craft.altitude<0)
                    throw new ArgumentException("Invalid orbital altitude");
                // CoMD and obt_velocity may refresh at different stages of
                // KSP's physics loop. Do NOT label them as a coherent UT
                // sample: even one held 20 ms position at LKO is ~45 m stale.
                // Evaluate the SAME osculating orbit at the SAME requested
                // epoch. KSP Orbit returns Z-up coordinates, so swap Y/Z
                // on BOTH vectors before applying the galaxy rotation.
                Orbit orbit=craft.orbit;
                if(orbit.referenceBody!=centralBody)throw new ArgumentException("Orbital patch primary mismatch");
                Vector3d ro=orbit.getRelativePositionAtUT(ut);
                Vector3d vo=orbit.getOrbitalVelocityAtUT(ut);
                V3 rw=new V3(ro.x,ro.z,ro.y),vw=new V3(vo.x,vo.z,vo.y);
                Q4 worldToGalaxy=ConvertOrbitQuaternion(GalaxyCubeControl.Instance.transform.rotation).Inverse();
                V3 r=worldToGalaxy.Rotate(rw),v=worldToGalaxy.Rotate(vw);
                // Raw live fields are diagnostic ONLY, never mixed into
                // guidance, used as fallback, or used to relax the gate.
                Vector3d liveR=craft.CoMD-centralBody.position,liveV=craft.obt_velocity;
                double dr=Math.Sqrt((rw-new V3(liveR.x,liveR.y,liveR.z)).Norm2);
                double dv=Math.Sqrt((vw-new V3(liveV.x,liveV.y,liveV.z)).Norm2);
                return new OrbitalState(ut,r,v,centralBody.gravParameter,centralBody.bodyName,dr,dv);
            }
        }
        [KSPEvent(guiActive=true,guiName="Preview orbital target (no control)",active=true)]
        public void PreviewOrbit()
        {
            if(mode!=Mode.Off){orbitalStatus="Disengage first";return;}
            ControlNavigation n;string why;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){orbitalStatus=why;return;}
            try
            {
                Q4 mount=GetOrbitMount();OrbitalPointing p=GetOrbitalPointing();
                OrbitalState s=new KspOrbitSource(vessel).Read(n.UT);
                var goal=KSTOrbitFrame.Target(s,p,mount,orbitalRoll_deg*NavMath.RadPerDeg);
                orbitalModeDisplay=p.ToString();orbitalStatus="Preview "+s.Body+" | q "+QText(goal.Q);
                orbitalRateDisplay=VText(goal.Rate*(1/NavMath.RadPerDeg));
                orbitalNoseError=OrbitNoseError(n.Attitude,mount,goal.Nose).ToString("F4",IC);
                Debug.Log("[KST orbit preview] "+orbitalStatus+" | nose error "+orbitalNoseError+
                    " deg | full goal error "+Num(Q4.DistanceDeg(n.Attitude,goal.Q))+
                    " deg | orbit-live r "+Num(s.LivePositionDifferenceM)+
                    " m | orbit-live v "+Num(s.LiveVelocityDifferenceMS)+" m/s");
            }
            catch(Exception ex){orbitalStatus="Preview refused: "+ex.Message;}
        }

        [KSPEvent(guiActive=true,guiName="Engage orbital guidance",active=true)]
        public void EngageOrbitalGuidance()
        {
            if(MissionOwnsSequence){orbitalStatus="Abort mission first";return;}
            if(mode!=Mode.Off){orbitalStatus="Disengage before engaging orbital guidance";return;}
            ControlNavigation n;string why;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){Stop(why);return;}
            if(!CalibrationCurrent()||effectiveness==null){Stop("Wheel calibration required");return;}
            try
            {
                if(!(guidanceRateFraction>0&&guidanceRateFraction<1&&guidanceAccelerationFraction>0&&guidanceAccelerationFraction<1&&
                    guidanceMinDurationSeconds>=2&&guidanceMinDurationSeconds<=600&&
                    orbitalMaxCaptureSeconds>=guidanceMinDurationSeconds&&orbitalMaxCaptureSeconds<=1200&&
                    orbitalStartRate_deg_s>0&&orbitalStartRate_deg_s<=1&&
                    orbitalPositionJumpTolerance_m>=1&&orbitalPositionJumpTolerance_m<=100&&
                    orbitalVelocityJumpTolerance_m_s>=.1&&orbitalVelocityJumpTolerance_m_s<=20&&
                    NavMath.Finite(orbitalRoll_deg)&&Math.Abs(orbitalRoll_deg)<=180))
                    throw new ArgumentException("Invalid orbital guidance settings");
                Q4 mount=GetOrbitMount();
                var cfg=new ControlSettings(attitudeGain,rateGain,maxSlewRate_deg_s,maxAcceleration_deg_s2,maxCommand);
                if(Math.Sqrt(n.Rate.Norm2)>orbitalStartRate_deg_s*NavMath.RadPerDeg)
                    throw new ArgumentException("Despin before orbital capture");
                accelerationHistory.Clear();
                if(!PreparePrediction(n,true,out why)){Stop(why);return;}
                // The existing feedback guard applies to the *moving
                // reference*, not the far-away final pointing direction.
                // This permits smooth, bounded capture even from >60 deg.
                var next=new OrbitalAttitudeGuidance(new KspOrbitSource(vessel),n.UT,n.Attitude,GetOrbitalPointing(),
                    mount,orbitalRoll_deg*NavMath.RadPerDeg,guidanceMinDurationSeconds,orbitalMaxCaptureSeconds,
                    cfg.MaxRate*guidanceRateFraction,cfg.MaxAcceleration*guidanceAccelerationFraction,
                    orbitalPositionJumpTolerance_m,orbitalVelocityJumpTolerance_m_s);
                AttitudeReference r=next.Evaluate(n.UT);r.Validate(n.UT,cfg);
                if(!RateErrorOk(n,r.Attitude,out why)){Stop(why);return;}
                guidance=next;guideGoal=next.LastGoal.Q;guidanceFeedforward=guidanceFeedforwardEnabled;
                reference=r;referenceValid=true;target=r.Attitude;tuning=cfg;
                targetDisplay=QText(target);UpdateGuidanceDisplay();UpdateOrbitDiagnostics(n.Attitude);
                CaptureSession(n);lastTargetUT=n.UT;mode=Mode.Hold;
                ratePredictionDisplay=RatePredictionMode()+" / waiting";
                controllerStatus="Capturing orbital frame";Subscribe();
                WriteSafe("TARGET",n,null,new V3(),"New orbital guidance");
            }
            catch(Exception ex){Stop("Orbital guidance: "+ex.Message);orbitalStatus="Refused: "+ex.Message;}
        }
        private static double OrbitNoseError(Q4 actual,Q4 mount,V3 goalNose)
        {return V3.AngleDeg(actual.Rotate(mount.Inverse().Rotate(new V3(0,0,1))),goalNose);}
        private void UpdateOrbitDiagnostics(Q4 estimated)
        {
            var orbit=guidance as OrbitalAttitudeGuidance;
            if(orbit==null)return;
            orbitalModeDisplay=orbit.Pointing.ToString();
            orbitalStatus=(reference.Complete?"Following ":"Capturing ")+orbit.Pointing+" | "+orbit.LastState.Body;
            orbitalNoseError=OrbitNoseError(estimated,orbit.GyroToPointing,orbit.LastGoal.Nose).ToString("F4",IC);
            orbitalRateDisplay=VText(orbit.LastGoal.Rate*(1/NavMath.RadPerDeg));
        }
        // Appended named columns; existing plot scripts still read original
        // schema. Use a single same-epoch sample, never additional reads.
        private const string OrbitLogHeader=",OrbitBody,OrbitMode,OrbitRoll_deg,OrbitMu_m3_s2,OrbitRX_m,OrbitRY_m,OrbitRZ_m,OrbitVX_m_s,OrbitVY_m_s,OrbitVZ_m_s,OrbitMountQw,OrbitMountQx,OrbitMountQy,OrbitMountQz,OrbitGoalQw,OrbitGoalQx,OrbitGoalQy,OrbitGoalQz,OrbitGoalRateX_deg_s,OrbitGoalRateY_deg_s,OrbitGoalRateZ_deg_s,OrbitGoalAccelX_deg_s2,OrbitGoalAccelY_deg_s2,OrbitGoalAccelZ_deg_s2,OrbitNoseError_deg,OrbitLivePositionDifference_m,OrbitLiveVelocityDifference_m_s,OrbitStepPositionResidual_m,OrbitStepVelocityResidual_m_s";
        private string OrbitLogCsv(ControlNavigation n,bool hasRef)
        {
            var o=hasRef?guidance as OrbitalAttitudeGuidance:null;
            if(o==null||n==null||Math.Abs(n.UT-o.LastState.UT)>1e-6)
                return Txt("")+","+Txt("")+",NaN,NaN,"+VCsv(Nan3)+","+VCsv(Nan3)+","+QCsv(Nan4)+","+QCsv(Nan4)+","+VCsv(Nan3)+","+VCsv(Nan3)+",NaN,NaN,NaN,NaN,NaN";
            var s=o.LastState;var g=o.LastGoal;double d=1/NavMath.RadPerDeg;
            return Txt(s.Body)+","+Txt(o.Pointing.ToString())+","+Num(o.RollRad*d)+","+Num(s.Mu)+","+VCsv(s.R)+","+VCsv(s.V)+","+
                QCsv(o.GyroToPointing)+","+QCsv(g.Q)+","+VCsv(g.Rate*d)+","+VCsv(g.Acceleration*d)+","+
                Num(OrbitNoseError(n.Attitude,o.GyroToPointing,g.Nose))+","+
                Num(s.LivePositionDifferenceM)+","+Num(s.LiveVelocityDifferenceMS)+","+
                Num(o.LastStepPositionResidualM)+","+Num(o.LastStepVelocityResidualMS);
        }
    }
}
