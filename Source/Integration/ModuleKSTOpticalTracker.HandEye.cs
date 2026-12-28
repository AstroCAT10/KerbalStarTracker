using System;
using System.Globalization;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTOpticalTracker
    {
        // Separate from the existing two-camera optical relative calibration.
        [KSPField(isPersistant=true)] public string automaticGyroMountKey="";
        [KSPField(isPersistant=true)] public string automaticGyroMountQuaternion="";
        [KSPField(isPersistant=true)] public float automaticGyroMountSigma_arcsec=0;
        [KSPField(isPersistant=true)] public float automaticGyroMountValidationRms_arcsec=0;
        [KSPField(guiActive=true,guiName="Automatic gyro mount")] public string automaticGyroMountStatus="Not calibrated";

        [KSPEvent(guiActive=true,guiName="Start automatic gyro mount calibration",active=true)]
        public void StartAutomaticGyroMount()
        {
            var c=FindFusionComputer();
            if(c==null){automaticGyroMountStatus="Need one attitude computer";return;}
            c.StartGyroMountCalibration(this);
        }
        [KSPEvent(guiActive=true,guiName="Run rate-controlled gyro mounting",active=true)]
        public void RunDrivenGyroMount()
        {
            var c=FindFusionComputer();
            if(c==null){automaticGyroMountStatus="Need one attitude computer";return;}
            c.StartDrivenGyroMountCalibration(this);
        }
        [KSPEvent(guiActive=true,guiName="Clear automatic gyro mounting",active=true)]
        public void ClearAutomaticGyroMount()
        {
            var c=FindFusionComputer();
            if(c==null){automaticGyroMountStatus="Need one attitude computer";return;}
            c.ClearGyroMountCalibration(this);
        }
        internal void ClearStoredAutomaticMount()
        {
            automaticGyroMountKey=automaticGyroMountQuaternion="";
            automaticGyroMountSigma_arcsec=automaticGyroMountValidationRms_arcsec=0;
            automaticGyroMountStatus="Not calibrated";
        }
        internal void StoreAutomaticMount(Q4 mount,string key,double sigma,double validationRms)
        {
            mount=mount.Unit();
            automaticGyroMountQuaternion=string.Join(" ",new[]{F(mount.W),F(mount.X),F(mount.Y),F(mount.Z)});
            automaticGyroMountKey=key;
            automaticGyroMountSigma_arcsec=(float)sigma;
            automaticGyroMountValidationRms_arcsec=(float)validationRms;
        }
        internal bool TryReadAutomaticMount(string key,out Q4 mount,out double sigma)
        {
            mount=new Q4();sigma=double.NaN;
            if(string.IsNullOrEmpty(key)||automaticGyroMountKey!=key||
                !(automaticGyroMountSigma_arcsec>0)||!NavMath.Finite(automaticGyroMountSigma_arcsec))return false;
            var tokens=(automaticGyroMountQuaternion??"").Split(new[]{' '},StringSplitOptions.RemoveEmptyEntries);
            if(tokens.Length!=4)return false;
            var v=new double[4];
            for(int i=0;i<4;i++)if(!double.TryParse(tokens[i],NumberStyles.Float,CultureInfo.InvariantCulture,out v[i])||
                !NavMath.Finite(v[i]))return false;
            try{mount=new Q4(v[0],v[1],v[2],v[3]).Unit();sigma=automaticGyroMountSigma_arcsec;return true;}
            catch(ArgumentException){return false;}
        }
    }
}
