using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    public struct TimedAttitude
    {
        public readonly double UT;
        public readonly Q4 Q;
        public TimedAttitude(double ut,Q4 q){UT=ut;Q=q.Unit();}
    }
    public static class TrackerMount
    {
        // q_CI maps camera->inertial; mounting maps gyro->camera.
        // A common inertial frame cancels in q_CI^-1*q_GI.
        public static Q4 GyroToCamera(Q4 cameraToInertial,Q4 gyroToInertial)
        {return (cameraToInertial.Unit().Inverse()*gyroToInertial.Unit()).Unit();}
        public static Q4 GyroToInertial(Q4 cameraToInertial,Q4 gyroToCamera)
        {return (cameraToInertial.Unit()*gyroToCamera.Unit()).Unit();}
        // Association-only inflation on a copy; never write back into the MEKF.
        public static MekfState WithMountUncertainty(MekfState state,double sigmaArcsec)
        {
            if(state==null||!NavMath.Finite(sigmaArcsec)||sigmaArcsec<0)return null;
            MekfState copy=state.Clone();
            double r=sigmaArcsec*NavMath.RadPerDeg/3600;
            for(int i=0;i<3;i++)copy.P[i,i]+=r*r;
            return copy;
        }
        public static Q4 Slerp(Q4 a,Q4 b,double u)
        {return (a.Unit()*NavMath.Exp(NavMath.Log(a.Unit().Inverse()*b.Unit())*u)).Unit();}
        // No extrapolation: secondary images may arrive before the following
        // reference exposure finishes; retain and wait for a true bracket.
        public static bool TryReferenceAt(IList<TimedAttitude> reference,double ut,double maxGap,
            double maxMotionDegS,out Q4 q)
        {
            q=new Q4();
            if(reference==null||reference.Count==0||!NavMath.Finite(ut)||!(maxGap>0&&maxMotionDegS>0))return false;
            for(int i=0;i<reference.Count;i++)
            {
                if(Math.Abs(reference[i].UT-ut)<=1e-6){q=reference[i].Q;return true;}
                if(reference[i].UT>ut)
                {
                    if(i==0)return false;
                    TimedAttitude a=reference[i-1],b=reference[i];double dt=b.UT-a.UT;
                    if(!(dt>0&&dt<=maxGap)||Q4.DistanceDeg(a.Q,b.Q)>maxMotionDegS*dt)return false;
                    q=Slerp(a.Q,b.Q,(ut-a.UT)/dt);return true;
                }
            }
            return false;
        }
        // Short-arc iterative mean of fixed mount samples. Quality criteria
        // intentionally reject an inconsistent calibration rather than silently
        // discard outliers or claim accuracy from sqrt(N).
        public static bool TryFit(IList<Q4> mounts,int minPairs,double rmsLimitArcsec,
            out Q4 mount,out double rms,out double max)
        {
            mount=new Q4();rms=max=double.NaN;
            if(mounts==null||mounts.Count<minPairs||minPairs<2||!(rmsLimitArcsec>0))return false;
            try
            {
                Q4 q=mounts[0].Unit();
                for(int it=0;it<12;it++)
                {
                    V3 sum=new V3();
                    foreach(Q4 m in mounts)sum=sum+NavMath.Log(q.Inverse()*m.Unit());
                    V3 delta=sum*(1.0/mounts.Count);q=(q*NavMath.Exp(delta)).Unit();
                    if(delta.Norm2<1e-24)break;
                }
                double ss=0;max=0;
                foreach(Q4 m in mounts){double d=Q4.DistanceDeg(q,m.Unit())*3600;ss+=d*d;max=Math.Max(max,d);}
                rms=Math.Sqrt(ss/mounts.Count);mount=q;
                return NavMath.Finite(rms)&&rms<=rmsLimitArcsec&&max<=3*rmsLimitArcsec;
            }
            catch(ArgumentException){return false;}
        }
    }
}
