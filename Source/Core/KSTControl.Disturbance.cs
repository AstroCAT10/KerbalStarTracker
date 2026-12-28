using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    // Units are radians and simulation seconds. No Unity or vessel truth.
    public sealed class DisturbanceSettings
    {
        public readonly double Alignment, Scale, Window, Tau, MaxEstimate, MaxSlew;
        public DisturbanceSettings(double alignment=-.03,double scale=1,double window=.04,
            double tau=.10,double maxEstimateDegS2=10,double maxSlewDegS3=50)
        {
            if(!(Math.Abs(alignment)<=.06&&scale>=.5&&scale<=1.5&&
                window>=.02&&window<=.12&&tau>=.04&&tau<=2&&
                maxEstimateDegS2>0&&maxEstimateDegS2<=100&&maxSlewDegS3>0&&maxSlewDegS3<=1000))
                throw new ArgumentException("Invalid disturbance observer settings");
            Alignment=alignment;Scale=scale;Window=window;Tau=tau;
            MaxEstimate=maxEstimateDegS2*NavMath.RadPerDeg;MaxSlew=maxSlewDegS3*NavMath.RadPerDeg;
        }
    }

    public sealed class DisturbanceEstimate
    {
        public bool Valid, Updated, Limited;
        public string Status="WARMUP";
        public double SampleUT=double.NaN, Window=double.NaN;
        public V3 MeasuredAcceleration, WheelAcceleration, Residual, Estimate;
        public DisturbanceUncertainty Uncertainty;
    }

    public sealed class DisturbanceObserver
    {
        private struct Issue
        {
            public double T; public V3 A;
            public Issue(double t,V3 a){T=t;A=a;}
        }
        private readonly List<Issue> history=new List<Issue>();
        private const double Eps=1e-7, MaxCommandGap=.05, MaxAge=.15, MaxMidpointGap=.20;
        private ControlNavigation baseline;
        private long lastSequence=long.MinValue;
        private double lastSampleEnd=double.NaN, lastUpdate=double.NaN;
        private V3 estimate, measured, wheel, residual;
        private double lastWindow=double.NaN;
        private bool limited;
        private bool ready;
        private readonly DisturbanceUncertaintyHistory uncertainty=new DisturbanceUncertaintyHistory();

        private void ResetSamples()
        {
            baseline=null;lastSequence=long.MinValue;lastSampleEnd=lastUpdate=double.NaN;
            estimate=measured=wheel=residual=new V3();
            lastWindow=double.NaN;limited=ready=false;uncertainty.Clear();
        }
        public void Clear(){history.Clear();ResetSamples();}

        // Record only the final normalized float command actually assigned
        // by the controller, in wheel-equivalent acceleration coordinates.
        public void Record(double t,V3 acceleration)
        {
            if(!NavMath.Finite(t)||!NavMath.Finite(acceleration)){Clear();return;}
            if(history.Count>0)
            {
                double dt=t-history[history.Count-1].T;
                if(dt< -Eps||dt>MaxCommandGap+Eps)Clear();
                else if(dt<=Eps){history[history.Count-1]=new Issue(t,acceleration);return;}
            }
            history.Add(new Issue(t,acceleration));
            while(history.Count>256||(history.Count>1&&t-history[1].T>.65))history.RemoveAt(0);
        }

        private static double Clamp01(double x){return Math.Max(0,Math.Min(1,x));}
        private static double Weight(double t,double a,double b,double c,double d)
        {return Clamp01((t-a)/(b-a))-Clamp01((t-c)/(d-c));}
        private static double Area(double left,double right,double lo,double hi,double a,double b,double c,double d)
        {
            double l=Math.Max(left,lo),r=Math.Min(right,hi);
            return r>l?.5*(r-l)*(Weight(l,a,b,c,d)+Weight(r,a,b,c,d)):0;
        }
        // Exact integral of the trapezoidal sensitivity kernel for two
        // nonoverlapping, interval-average gyro samples. Causal in ISSUE UT.
        private bool TryWheelMean(ControlNavigation p,ControlNavigation n,DisturbanceSettings cfg,
            double dt,out V3 result)
        {
            result=new V3();
            int last=history.Count-1;
            while(last>=0&&history[last].T>=n.UT-Eps)last--;
            if(last<0||n.UT-history[last].T>MaxCommandGap+Eps)return false;
            double a=p.SampleStartUT,b=p.SampleUT,c=n.SampleStartUT,d=n.SampleUT;
            int first=last;
            while(first>=0&&history[first].T+cfg.Alignment>a+Eps)first--;
            if(first<0)return false;
            double coverage=0;
            for(int k=first;k<=last;k++)
            {
                double l=history[k].T+cfg.Alignment;
                double r=k<last?history[k+1].T+cfg.Alignment:d;
                if(l>=d)break;
                if(k<last&&history[k+1].T-history[k].T>MaxCommandGap+Eps)return false;
                double area=Area(l,r,a,b,a,b,c,d)+Area(l,r,b,c,a,b,c,d)+Area(l,r,c,d,a,b,c,d);
                result=result+history[k].A*(area*cfg.Scale/dt);
                coverage+=area;
            }
            return Math.Abs(coverage-dt)<=1e-6&&NavMath.Finite(result);
        }

        private DisturbanceEstimate Snapshot(double now,string status,bool updated=false)
        {
            bool valid=ready&&NavMath.Finite(lastUpdate)&&now-lastUpdate>=-Eps&&now-lastUpdate<=MaxAge;
            return new DisturbanceEstimate{Valid=valid,Updated=updated,Limited=limited,Status=status,
                SampleUT=lastUpdate,Window=lastWindow,MeasuredAcceleration=measured,WheelAcceleration=wheel,
                Residual=residual,Estimate=estimate,Uncertainty=uncertainty.Snapshot()};
        }
        private DisturbanceEstimate Reject(double now,string status)
        {ResetSamples();return Snapshot(now,status);}

        // Store a copy of only the immutable sensor sample fields. Prediction
        // adapters may modify the attitude/rate in the original nav object.
        private static ControlNavigation CopySample(ControlNavigation n)
        {
            return new ControlNavigation{SampleStartUT=n.SampleStartUT,SampleUT=n.SampleUT,
                MeasuredRate=n.MeasuredRate,Sequence=n.Sequence,SensorEpoch=n.SensorEpoch,
                ComputerSession=n.ComputerSession,FilterResetSerial=n.FilterResetSerial,
                GyroArwRadSqrtS=n.GyroArwRadSqrtS,GyroLsbRadS=n.GyroLsbRadS,
                GyroBiasWalkRadSPerSqrtS=n.GyroBiasWalkRadSPerSqrtS};
        }

        public DisturbanceEstimate Update(ControlNavigation n,DisturbanceSettings cfg)
        {
            if(n==null||cfg==null)return Reject(double.NaN,"BAD_INPUT");
            double t=n.UT,s=n.SampleStartUT,e=n.SampleUT,T=e-s;
            if(!NavMath.Finite(t)||!NavMath.Finite(s)||!NavMath.Finite(e)||!NavMath.Finite(n.MeasuredRate)||
                !(T>0&&T<=.1+Eps&&t-e>=-Eps&&t-e<=MaxAge))
                return Reject(t,"BAD_OR_STALE_GYRO");
            if(baseline!=null&&(baseline.SensorEpoch!=n.SensorEpoch||baseline.ComputerSession!=n.ComputerSession||
                baseline.FilterResetSerial!=n.FilterResetSerial))
            {Clear();return Snapshot(t,"SESSION_CHANGED");}
            if(history.Count>0&&t-history[history.Count-1].T>MaxCommandGap+Eps)
            {Clear();return Snapshot(t,"COMMAND_HISTORY_STALE");}
            if(lastSequence!=long.MinValue&&n.Sequence<lastSequence)
            {Clear();return Snapshot(t,"GYRO_SEQUENCE_RESET");}
            if(n.Sequence==lastSequence)
            {
                if(ready&&t-lastUpdate>MaxAge)return Reject(t,"STALE_ESTIMATE");
                return Snapshot(t,ready?"HELD":"WARMUP");
            }
            if(NavMath.Finite(lastSampleEnd)&&s<lastSampleEnd-Eps)
                return Reject(t,"GYRO_INTERVAL_OVERLAP");
            lastSequence=n.Sequence;lastSampleEnd=e;
            if(baseline==null){baseline=CopySample(n);return Snapshot(t,"WARMUP");}
            double dt=.5*((s-baseline.SampleStartUT)+(e-baseline.SampleUT));
            if(dt<cfg.Window-Eps)return Snapshot(t,ready?"HELD":"WARMUP");
            if(dt>MaxMidpointGap||s<baseline.SampleUT-Eps)return Reject(t,"GYRO_INTERVAL_GAP");
            V3 model;
            if(!TryWheelMean(baseline,n,cfg,dt,out model))
            {
                // Retain command history to acquire coverage on next sample,
                // but never keep a stale disturbance estimate.
                ResetSamples();baseline=CopySample(n);lastSequence=n.Sequence;lastSampleEnd=e;
                return Snapshot(t,"COMMAND_HISTORY_WARMUP_OR_GAP");
            }
            // Differencing raw interval averages cancels a constant gyro bias.
            // It also avoids artificial acceleration from MEKF bias updates.
            // Bias random walk and gyro noise remain in the residual.
            V3 observed=(n.MeasuredRate-baseline.MeasuredRate)*(1/dt);
            V3 raw=observed-model;
            if(!NavMath.Finite(raw))return Reject(t,"NONFINITE_RESIDUAL");
            // Reject grossly implausible transients; softly bound usable values.
            double mag=Math.Sqrt(raw.Norm2);
            if(mag>4*cfg.MaxEstimate)return Reject(t,"RESIDUAL_OUTLIER");
            limited=mag>cfg.MaxEstimate;
            V3 bounded=limited?raw*(cfg.MaxEstimate/mag):raw;
            double decay=Math.Exp(-dt/cfg.Tau);
            V3 change=(bounded-estimate)*(1-decay);
            double delta=Math.Sqrt(change.Norm2), slew=cfg.MaxSlew*dt;
            if(delta>slew){change=change*(slew/delta);limited=true;}
            estimate=estimate+change;
            uncertainty.Update(baseline,n,dt,decay,model,raw-estimate,limited);
            ready=true;lastUpdate=e;lastWindow=dt;measured=observed;wheel=model;residual=raw;
            baseline=CopySample(n);
            return Snapshot(t,"UPDATED",true);
        }
    }

    public sealed class DisturbanceCommand
    {
        public V3 Compensation, RequestedWheelAcceleration, CommandedWheelAcceleration;
        public V3 RawCommand, Command;
        public bool AccelerationLimited, CommandLimited;
    }

    public static class KSTDisturbanceRejection
    {
        // Nominal desired NET angular acceleration is not changed. The wheel
        // demand cancels the observed disturbance. Keep both original bounds.
        // The unbounded candidate is logged separately from feasible output.
        public static DisturbanceCommand Compute(ControlOutput nominal,V3 estimate,ControlEffectiveness b,ControlSettings cfg)
        {
            if(nominal==null||b==null||cfg==null||!NavMath.Finite(estimate))
                throw new ArgumentException("Invalid disturbance compensation");
            var r=new DisturbanceCommand{Compensation=estimate,
                RequestedWheelAcceleration=nominal.DesiredAcceleration-estimate};
            V3 a=r.RequestedWheelAcceleration;
            double norm=Math.Sqrt(a.Norm2);
            r.AccelerationLimited=norm>cfg.MaxAcceleration;
            if(r.AccelerationLimited)a=a*(cfg.MaxAcceleration/norm);
            r.RawCommand=b.Invert(a);
            if(!NavMath.Finite(r.RawCommand))throw new ArgumentException("Nonfinite disturbance command");
            double largest=Math.Max(Math.Abs(r.RawCommand.X),Math.Max(Math.Abs(r.RawCommand.Y),Math.Abs(r.RawCommand.Z)));
            r.CommandLimited=largest>cfg.MaxCommand;
            r.Command=r.RawCommand*(r.CommandLimited?cfg.MaxCommand/largest:1);
            r.CommandedWheelAcceleration=b.Apply(r.Command);
            return r;
        }
    }
}
