using System;
using System.Collections.Generic;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    // Optional camera part module. Only EditorGeometry() reads orientations;
    // flight consumers receive the saved independent noisy metrology result.
    public sealed class ModuleKSTPreflightAlignment : PartModule
    {
        [KSPField(isPersistant=true,guiActiveEditor=true,guiName="Preflight alignment 1sigma",guiUnits=" arcsec")]
        [UI_FloatRange(minValue=5f,maxValue=300f,stepIncrement=1f)]
        public float preflightSigma_arcsec=30f;
        [KSPField(isPersistant=true,guiActiveEditor=true,guiName="Prior in hand-eye fit")]
        [UI_Toggle(enabledText="Use",disabledText="Ignore")]
        public bool preflightUseForFit=true;
        [KSPField(isPersistant=true,guiActiveEditor=true,guiName="Prior-only navigation")]
        [UI_Toggle(enabledText="Allow",disabledText="Off")]
        public bool preflightUseForNavigation=false;
        [KSPField(isPersistant=true)] public string preflightId="",preflightMount="",preflightHardware="",preflightGeometry="";
        [KSPField(isPersistant=true)] public string preflightGyroCraft="",preflightCameraCraft="";
        [KSPField(isPersistant=true)] public string preflightGyroFlight="",preflightCameraFlight="",preflightFlightPath="";
        [KSPField(isPersistant=true)] public float preflightMeasuredSigma_arcsec=0;
        [KSPField(isPersistant=true)] public bool preflightStale=false;
        [KSPField(guiActive=true,guiActiveEditor=true,guiName="Preflight alignment")] public string preflightStatus="Not measured";
        [KSPField(guiActive=true,guiActiveEditor=true,guiName="Preflight q G to C (wxyz)")] public string preflightDisplay="--";
        [KSPField(guiActive=true,guiActiveEditor=true,guiName="Preflight covariance")] public string preflightCovariance="--";
        [KSPField(guiActive=true,guiName="Preflight enabled uses")] public string preflightUses="--";
        private float nextCheck;
        private static readonly CultureInfo CI=CultureInfo.InvariantCulture;
        private static string F(double x){return x.ToString("R",CI);}
        private static string Quat(Q4 q){return string.Join(" ",new[]{F(q.W),F(q.X),F(q.Y),F(q.Z)});}
        private static string Vec(Vector3 v){return F(v.x)+":"+F(v.y)+":"+F(v.z);}
        private static string Hardware(ModuleKSTGyroscope g,ModuleKSTOpticalTracker c)
        {
            return "KSTPriorV1|"+g.part.partInfo.name+"|"+g.gyroTransformName+"|"+Vec(g.gyroBoresightEuler)+"|"+
                c.part.partInfo.name+"|"+c.opticalTransformName+"|"+Vec(c.boresightEuler);
        }
        private static Q4 Convert(Quaternion q){return new Q4(q.w,q.x,q.y,q.z).Unit();}
        private bool Find(IList<Part> parts,out ModuleKSTGyroscope g,out ModuleKSTOpticalTracker c)
        {
            g=null;c=null;int ng=0,nc=0;
            if(parts==null||part==null||!parts.Contains(part))return false;
            foreach(Part p in parts)foreach(PartModule m in p.Modules)
            {
                var gyro=m as ModuleKSTGyroscope;if(gyro!=null){g=gyro;ng++;}
                var cam=m as ModuleKSTOpticalTracker;if(cam!=null&&p==part){c=cam;nc++;}
            }
            return ng==1&&nc==1;
        }
        // Only called in editor, not flight, even if accidentally requested.
        private bool EditorGeometry(out ModuleKSTGyroscope g,out ModuleKSTOpticalTracker c,out Q4 mount,out string signature)
        {
            g=null;c=null;mount=new Q4();signature="";
            if(!HighLogic.LoadedSceneIsEditor||EditorLogic.fetch==null||EditorLogic.fetch.ship==null||
                !Find(EditorLogic.fetch.ship.parts,out g,out c))return false;
            Transform gt=string.IsNullOrEmpty(g.gyroTransformName)?null:g.part.FindModelTransform(g.gyroTransformName);
            Transform ct=string.IsNullOrEmpty(c.opticalTransformName)?null:c.part.FindModelTransform(c.opticalTransformName);
            // Same fallback and boresight conventions as the existing transducers.
            Q4 gw=Convert((gt==null?g.part.transform:gt).rotation)*Convert(Quaternion.Euler(g.gyroBoresightEuler));
            Q4 cw=Convert((ct==null?c.part.transform:ct).rotation)*Convert(Quaternion.Euler(c.boresightEuler));
            mount=(cw.Inverse()*gw).Unit();
            // Coarse sign-independent geometry fingerprint; does not persist
            // true quaternion. Quantization is ~2 arcsec on matrix elements.
            var b=new StringBuilder(Hardware(g,c));
            for(int i=0;i<3;i++)
            {
                V3 v=mount.Rotate(new V3(i==0?1:0,i==1?1:0,i==2?1:0));
                for(int j=0;j<3;j++)b.Append('|').Append(Math.Round(v[j]*1e5).ToString(CI));
            }
            using(var sha=SHA256.Create())signature=System.Convert.ToBase64String(sha.ComputeHash(Encoding.UTF8.GetBytes(b.ToString())));
            return true;
        }
        private bool CheckEditor()
        {
            if(string.IsNullOrEmpty(preflightId))return false;
            ModuleKSTGyroscope g;ModuleKSTOpticalTracker c;Q4 unused;string signature;
            if(!EditorGeometry(out g,out c,out unused,out signature)||
                signature!=preflightGeometry||Hardware(g,c)!=preflightHardware||
                g.part.craftID.ToString(CI)!=preflightGyroCraft||c.part.craftID.ToString(CI)!=preflightCameraCraft||
                preflightMeasuredSigma_arcsec!=preflightSigma_arcsec) return false;
            return !preflightStale;
        }
        [KSPEvent(guiActiveEditor=true,guiName="Measure preflight mounting",active=true)]
        public void MeasurePreflight()
        {
            if(!HighLogic.LoadedSceneIsEditor)return;
            // Preserve a valid sample across repeated button presses, save/reload.
            if(CheckEditor()){SelectReferenceEditor();preflightStatus="Already measured; fixed sample retained";return;}
            try
            {
                ModuleKSTGyroscope g;ModuleKSTOpticalTracker c;Q4 nominal;string signature;
                if(!EditorGeometry(out g,out c,out nominal,out signature)||g.part.craftID==0||c.part.craftID==0)
                {preflightStatus="Need placed tracker and exactly one gyro";return;}
                if(!(preflightSigma_arcsec>=5&&preflightSigma_arcsec<=300))
                {preflightStatus="Sigma must be 5-300 arcsec";return;}
                string id=Guid.NewGuid().ToString("N");
                var m=MountPrior.Simulate(nominal,preflightSigma_arcsec,new System.Random(Guid.NewGuid().GetHashCode()),id);
                preflightId=id;preflightMount=Quat(m.Mount);preflightMeasuredSigma_arcsec=(float)m.SigmaArcsec;
                preflightHardware=Hardware(g,c);preflightGeometry=signature;
                preflightGyroCraft=g.part.craftID.ToString(CI);preflightCameraCraft=c.part.craftID.ToString(CI);
                preflightGyroFlight=preflightCameraFlight=preflightFlightPath="";preflightStale=false;
                // Explicit editor selection of principal reference.
                SelectReferenceEditor();
                Display(m,"Measured; selected fusion reference");
            }
            catch(Exception ex){preflightStale=true;preflightStatus="Measurement failed: "+ex.Message;}
        }
        [KSPEvent(guiActiveEditor=true,guiName="Set as fusion reference (editor)",active=true)]
        public void SelectReferenceEditor()
        {
            ModuleKSTGyroscope g;ModuleKSTOpticalTracker c;
            if(!HighLogic.LoadedSceneIsEditor||EditorLogic.fetch==null||EditorLogic.fetch.ship==null||
                !Find(EditorLogic.fetch.ship.parts,out g,out c))return;
            foreach(Part p in EditorLogic.fetch.ship.parts)foreach(PartModule mod in p.Modules)
                if(mod is ModuleKSTOpticalTracker)((ModuleKSTOpticalTracker)mod).fusionReference=mod==c;
        }
        [KSPEvent(guiActiveEditor=true,guiName="Clear preflight mounting",active=true)]
        public void ClearPreflight()
        {
            if(!HighLogic.LoadedSceneIsEditor)return;
            preflightId=preflightMount=preflightHardware=preflightGeometry=preflightGyroCraft=preflightCameraCraft="";
            preflightGyroFlight=preflightCameraFlight=preflightFlightPath="";preflightMeasuredSigma_arcsec=0;preflightStale=false;
            preflightDisplay=preflightCovariance="--";preflightStatus="Not measured";
        }
        public override void OnSave(ConfigNode node)
        {
            // Validate again at editor serialization, not just on the UI timer.
            // Explicit ConfigNode value avoids dependence on base field-save ordering.
            if(HighLogic.LoadedSceneIsEditor&&!string.IsNullOrEmpty(preflightId))
            {
                try{if(!CheckEditor())preflightStale=true;}catch{preflightStale=true;}
                node.SetValue(nameof(preflightStale),preflightStale.ToString(),true);
                preflightGyroFlight=preflightCameraFlight=preflightFlightPath="";
                node.SetValue(nameof(preflightGyroFlight),"",true);
                node.SetValue(nameof(preflightCameraFlight),"",true);
                node.SetValue(nameof(preflightFlightPath),"",true);
            }
            base.OnSave(node);
        }
        private bool Parse(out MountPrior prior)
        {
            prior=null;
            if(preflightStale||string.IsNullOrEmpty(preflightId)||!(preflightMeasuredSigma_arcsec>=5&&preflightMeasuredSigma_arcsec<=300))return false;
            var t=(preflightMount??"").Split(new[]{' '},StringSplitOptions.RemoveEmptyEntries);
            if(t.Length!=4)return false;
            var d=new double[4];
            for(int i=0;i<4;i++)if(!double.TryParse(t[i],NumberStyles.Float,CI,out d[i])||!NavMath.Finite(d[i]))return false;
            try{prior=new MountPrior(new Q4(d[0],d[1],d[2],d[3]),preflightMeasuredSigma_arcsec,preflightId);return true;}
            catch(ArgumentException){return false;}
        }
        // Connecting tree path, independent of vessel root when re-rooted.
        // Uses only part IDs, not pose. Refuse an alignment after a topology change.
        private static string FlightPath(Part gyro,Part camera)
        {
            var a=new List<Part>();var seen=new HashSet<Part>();
            for(Part p=gyro;p!=null;p=p.parent){if(!seen.Add(p))return "";a.Add(p);}
            var b=new List<Part>();seen.Clear();int common=-1;
            for(Part p=camera;p!=null;p=p.parent)
            {
                if(!seen.Add(p))return "";
                common=a.IndexOf(p);if(common>=0)break;b.Add(p);
            }
            if(common<0)return "";
            var ids=new List<string>();
            for(int i=0;i<=common;i++)ids.Add(a[i].flightID.ToString(CI));
            for(int i=b.Count-1;i>=0;i--)ids.Add(b[i].flightID.ToString(CI));
            return string.Join("/",ids.ToArray());
        }
        internal bool TryReadFlight(ModuleKSTGyroscope g,ModuleKSTOpticalTracker c,out MountPrior prior)
        {
            prior=null;
            if(!HighLogic.LoadedSceneIsFlight||g==null||c==null||c.part!=part||g.vessel!=c.vessel||
                g.part.launchID!=c.part.launchID||g.part.flightID==0||c.part.flightID==0||
                Hardware(g,c)!=preflightHardware||!Parse(out prior))return false;
            string gf=g.part.flightID.ToString(CI),cf=c.part.flightID.ToString(CI);
            string path=FlightPath(g.part,c.part);
            if(string.IsNullOrEmpty(path)){prior=null;return false;}
            if(string.IsNullOrEmpty(preflightGyroFlight)&&string.IsNullOrEmpty(preflightCameraFlight))
            {
                // First launch: craft IDs bind the measurement to the physical
                // pair; thereafter the unique flight IDs must match.
                if(g.part.craftID.ToString(CI)!=preflightGyroCraft||c.part.craftID.ToString(CI)!=preflightCameraCraft)
                {prior=null;return false;}
                preflightGyroFlight=gf;preflightCameraFlight=cf;preflightFlightPath=path;
            }
            if(preflightGyroFlight!=gf||preflightCameraFlight!=cf||preflightFlightPath!=path){prior=null;return false;}
            return true;
        }
        private void Display(MountPrior m,string status)
        {
            preflightStatus=status;
            preflightDisplay=string.Format(CI,"{0:F8} {1:F8} {2:F8} {3:F8}",m.Mount.W,m.Mount.X,m.Mount.Y,m.Mount.Z);
            preflightCovariance=string.Format(CI,"1sigma {0:F1} arcsec | P = {1:F1} I arcsec²",m.SigmaArcsec,m.SigmaArcsec*m.SigmaArcsec);
        }
        private void Update()
        {
            if(Time.realtimeSinceStartup<nextCheck)return;nextCheck=Time.realtimeSinceStartup+.5f;
            if(string.IsNullOrEmpty(preflightId))return;
            try
            {
                MountPrior m;
                if(HighLogic.LoadedSceneIsEditor)
                {
                    // Temporary editor detach/drag is ignored until save;
                    // changed geometry can't silently launch as a valid prior.
                    if(CheckEditor()&&Parse(out m))Display(m,"Measured; fixed sample");
                    else preflightStatus="Changed or stale; measure again";
                }
                else if(HighLogic.LoadedSceneIsFlight&&vessel!=null&&vessel.loaded)
                {
                    ModuleKSTGyroscope g;ModuleKSTOpticalTracker c;
                    preflightUses=(preflightUseForFit?"Fit: on":"Fit: off")+" | "+(preflightUseForNavigation?"Nav: allowed":"Nav: off");
                    if(Find(vessel.parts,out g,out c)&&TryReadFlight(g,c,out m))
                        Display(m,string.IsNullOrEmpty(c.automaticGyroMountKey)?"Saved measurement":"Saved measurement; refined mount separate");
                    else preflightStatus="Unavailable / hardware changed";
                }
            }
            catch(Exception ex){preflightStatus="Unavailable: "+ex.Message;}
        }
    }
}
