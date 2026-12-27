using System;
using System.Globalization;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTOpticalTracker
    {
        [KSPField(isPersistant=true,guiActive=true,guiName="Fusion reference")] public bool fusionReference=false;
        [KSPField(isPersistant=true)] public string fusionMountQuaternion="";
        [KSPField(isPersistant=true)] public string fusionMountKey="";
        [KSPField(isPersistant=true)] public float fusionMountScatter_arcsec=0;
        [KSPField(guiActive=true,guiName="Mount calibration")] public string fusionMountStatus="Not configured";
        [KSPField(guiActive=true,guiName="Fusion source")] public string fusionSourceStatus="Not bound";

        private ModuleKSTAttitudeComputer FindFusionComputer()
        {
            if(vessel==null||!IsActiveVessel())return null;
            ModuleKSTAttitudeComputer found=null;
            foreach(Part p in vessel.parts)foreach(PartModule m in p.Modules)
            {
                var c=m as ModuleKSTAttitudeComputer;
                if(c==null)continue;
                if(found!=null)return null;
                found=c;
            }
            return found;
        }
        [KSPEvent(guiActive=true,guiName="Set as fusion reference",active=true)]
        public void SetFusionReference()
        {
            var c=FindFusionComputer();
            if(c==null){fusionMountStatus="Need one attitude computer";return;}
            c.SelectFusionReference(this);
        }
        [KSPEvent(guiActive=true,guiName="Calibrate mount to gyro",active=true)]
        public void CalibrateFusionMount()
        {
            var c=FindFusionComputer();
            if(c==null){fusionMountStatus="Need one attitude computer";return;}
            c.StartMountCalibration(this);
        }
        internal bool CanMountSample(){return panelOpen&&IsActiveVessel()&&vessel.loaded&&!vessel.packed;}
        private bool mountSampling,oldAssist,oldTracking,oldROI;
        internal void BeginMountSampling()
        {
            oldAssist=mekfAssistEnabled;oldTracking=trackingEnabled;oldROI=roiEnabled;
            mountSampling=true;mekfAssistEnabled=false;trackingEnabled=false;roiEnabled=false;
            InvalidateEstimator();autoSolve=true;forceBlindNext=true;nextSolveAt=0;
        }
        internal void EndMountSampling()
        {
            if(!mountSampling)return;
            mountSampling=false;mekfAssistEnabled=oldAssist;trackingEnabled=oldTracking;roiEnabled=oldROI;
            InvalidateEstimator();forceBlindNext=true;
        }
        internal bool MountSamplingActive
        {get{return mountSampling&&CanMountSample()&&!mekfAssistEnabled&&!trackingEnabled&&!roiEnabled&&autoSolve;}}
        internal bool TryGetFusionSample(double maxAge,out Q4 q,out double ut,out string mode,out int matched,out double rms)
        {
            mode="";matched=0;rms=double.NaN;
            if(!TryGetOpticalAttitude(maxAge,out q,out ut))return false;
            mode=latest.Sol.Mode;matched=latest.Sol.Matched;rms=latest.Sol.RMSArcsec;return true;
        }
        internal void RequestFusionReacquisition(double ut)
        {
            if(latest!=null&&Math.Abs(latest.UT-ut)<=1e-6){forceBlindNext=true;history=null;}
        }
        internal void StoreMount(Q4 q,string key,double rms)
        {
            q=q.Unit();
            fusionMountQuaternion=string.Join(" ",new[]{F(q.W),F(q.X),F(q.Y),F(q.Z)});
            fusionMountKey=key;fusionMountScatter_arcsec=(float)rms;
        }
        private static string F(double x){return x.ToString("R",CultureInfo.InvariantCulture);}
        internal bool TryReadMount(string expectedKey,out Q4 mount)
        {
            mount=new Q4();
            if(string.IsNullOrEmpty(expectedKey)||fusionMountKey!=expectedKey||
                !NavMath.Finite(fusionMountScatter_arcsec)||fusionMountScatter_arcsec<0)return false;
            var tokens=(fusionMountQuaternion??"").Split(new[]{' '},StringSplitOptions.RemoveEmptyEntries);
            if(tokens.Length!=4)return false;
            var v=new double[4];
            for(int i=0;i<4;i++)if(!double.TryParse(tokens[i],NumberStyles.Float,CultureInfo.InvariantCulture,out v[i])||!NavMath.Finite(v[i]))return false;
            try{mount=new Q4(v[0],v[1],v[2],v[3]).Unit();return true;}catch(ArgumentException){return false;}
        }
    }
}
