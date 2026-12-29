using System;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeComputer
    {
        // UI authority interlock, not a replacement for existing calibration guards.
        internal bool DashboardCalibrationBusy {get{return driveSession||handEyeCamera!=null||calTarget!=null;}}
        internal readonly KSTDashboardHistory DashboardNavHistory=new KSTDashboardHistory();
        private double dashboardNextNavUT=double.NaN;
        internal void DashboardSampleNavigation()
        {
            if(!DashboardNavHistory.Recording||!fusionEnabled||filter==null||vessel==null||vessel.packed||
                vessel!=FlightGlobals.ActiveVessel||!GyroReady())return;
            double now=Planetarium.GetUniversalTime();
            if(NavMath.Finite(dashboardNextNavUT)&&now<dashboardNextNavUT&&now>dashboardNextNavUT-.5)return;
            dashboardNextNavUT=now+.2;
            try
            {
                var x=filter.Current;
                if(x==null||now-x.UT>maxGyroAgeSeconds||now<x.UT)return;
                double max3;OutputValidity(now,maxGyroAgeSeconds,out max3);
                // An initialized but uncertain MEKF is deliberately plotted,
                // including points above its configured validity limit.
                DashboardNavHistory.Add(new KSTDashboardSample{
                    UT=x.UT,SampleSigma=max3,PredictedSigma=double.NaN,SigmaLimit=maxAttitude3SigmaArcsec,
                    OpticalAge=x.UT-filter.LastOpticalUT,Error=double.NaN,
                    RateX=double.NaN,RateY=double.NaN,RateZ=double.NaN,Pitch=double.NaN,Yaw=double.NaN,Roll=double.NaN,
                    Delivered=double.NaN,Remaining=double.NaN,Cross=double.NaN,Throttle=double.NaN,
                    Session=controlSession,Epoch=sensorEpoch,Reset=filter.ResetSerial});
            }
            catch(Exception){ /* diagnostics must never change the MEKF */ }
        }
        internal void DashboardCancelCalibration()
        {
            CancelGyroMountCalibration("Cancelled from KST dashboard");
            CancelMountCalibration();
        }
    }
}
