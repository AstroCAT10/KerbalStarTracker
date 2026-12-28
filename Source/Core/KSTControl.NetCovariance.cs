using System;

namespace KerbalStarTracker.Core
{
    // Observer-error diagnostics. All angular units are radians.
    // A snapshot belongs to the same estimate epoch as DisturbanceEstimate.
    public sealed class DisturbanceUncertainty
    {
        public bool Valid;
        public double WhiteSigma,QuantizationSigma,BiasWalkSigma;
        public double InitialWeight,FilteredWheelNorm,WeightedLagSeconds,MismatchRms;
    }

    // Linear, unclipped portion of the observer's actual exponential filter.
    // Do not change the observer mean. Restart uncertainty bookkeeping after
    // clipping, nonlinear slew limiting, or invalid noise configuration.
    internal sealed class DisturbanceUncertaintyHistory
    {
        private double variance,crossPrevious,quantization,biasWalk,initialWeight=1;
        private double wheelNorm,lag,mismatch2;
        private bool valid;
        public void Clear()
        {
            variance=crossPrevious=quantization=biasWalk=wheelNorm=lag=mismatch2=0;
            initialWeight=1;valid=false;
        }
        private static bool NoiseOK(ControlNavigation n)
        {
            return n.GyroArwRadSqrtS>=0&&n.GyroLsbRadS>=0&&n.GyroBiasWalkRadSPerSqrtS>=0&&
                NavMath.Finite(n.GyroArwRadSqrtS)&&NavMath.Finite(n.GyroLsbRadS)&&NavMath.Finite(n.GyroBiasWalkRadSPerSqrtS);
        }
        public void Update(ControlNavigation p,ControlNavigation n,double dt,double a,
            V3 wheel,V3 mismatch,bool limited)
        {
            double tp=p.SampleUT-p.SampleStartUT,tn=n.SampleUT-n.SampleStartUT;
            double span=n.SampleUT-p.SampleStartUT,advance=n.SampleUT-p.SampleUT;
            if(limited||!NoiseOK(p)||!NoiseOK(n)||!(tp>0&&tn>0&&dt>0&&span>0&&advance>0&&a>=0&&a<=1)||
                !NavMath.Finite(wheel)||!NavMath.Finite(mismatch))
            {Clear();return;}
            double b=1-a,c=b/dt;
            double vp=p.GyroArwRadSqrtS*p.GyroArwRadSqrtS/tp;
            double vn=n.GyroArwRadSqrtS*n.GyroArwRadSqrtS/tn;
            // Adjacent differences share the previous raw gyro interval.
            // If d_noise = a*d_old+c*(eta_n-eta_p), Cov(d_old,eta_p)
            // is positive. Retain it, rather than treating differences as
            // independent. Independent white noise in disjoint gyro means.
            double v=a*a*variance+c*c*(vp+vn)-2*a*c*crossPrevious;
            if(!NavMath.Finite(v)||v< -1e-12*Math.Max(1e-30,a*a*variance+c*c*(vp+vn)))
            {Clear();return;}
            variance=Math.Max(0,v);crossPrevious=c*vn;
            // Quantization: a half-LSB bound per sample, no independence.
            // Brownian bias difference: per-update RMS upper bound from
            // the oldest interval start through the newest interval end.
            quantization=a*quantization+c*.5*(p.GyroLsbRadS+n.GyroLsbRadS);
            biasWalk=a*biasWalk+c*Math.Max(p.GyroBiasWalkRadSPerSqrtS,n.GyroBiasWalkRadSPerSqrtS)*Math.Sqrt(span);
            // Unknown startup/nonlinear history is covered separately.
            lag=a*(lag+(1-initialWeight)*advance)+b*span;
            initialWeight*=a;
            wheelNorm=a*wheelNorm+b*Math.Sqrt(wheel.Norm2);
            mismatch2=a*mismatch2+b*mismatch.Norm2;
            valid=NavMath.Finite(quantization)&&NavMath.Finite(biasWalk)&&
                NavMath.Finite(lag)&&NavMath.Finite(wheelNorm)&&NavMath.Finite(mismatch2);
            if(!valid)Clear();
        }
        public DisturbanceUncertainty Snapshot()
        {
            return new DisturbanceUncertainty{Valid=valid,WhiteSigma=Math.Sqrt(variance),
                QuantizationSigma=quantization,BiasWalkSigma=biasWalk,InitialWeight=initialWeight,
                FilteredWheelNorm=wheelNorm,WeightedLagSeconds=lag,MismatchRms=Math.Sqrt(mismatch2)};
        }
    }

    public sealed class NetCovarianceSettings
    {
        public readonly double Floor,WheelFraction,JerkSigma,MismatchScale;
        public NetCovarianceSettings(double floorDegS2=.2,double wheelFraction=.10,
            double jerkSigmaDegS3=1,double mismatchScale=1)
        {
            if(!(floorDegS2>=0&&floorDegS2<=100&&wheelFraction>=0&&wheelFraction<=3&&
                jerkSigmaDegS3>=0&&jerkSigmaDegS3<=1000&&mismatchScale>=0&&mismatchScale<=10))
                throw new ArgumentException("Invalid disturbance covariance settings");
            Floor=floorDegS2*NavMath.RadPerDeg;WheelFraction=wheelFraction;
            JerkSigma=jerkSigmaDegS3*NavMath.RadPerDeg;MismatchScale=mismatchScale;
        }
    }

    public sealed class NetCovarianceResult
    {
        public ControlCovarianceResult Attitude;
        // Scalar equivalent upper RMS terms for net acceleration error.
        public double White,Quantization,ObserverBiasWalk,Initialization,Wheel,Variation,Mismatch,Floor;
        public double ResidualSigma,AttitudeGain,RateGain;
        // Optional conservative scalar bound for instantaneous gyro-frame
        // feedback-rate error, NOT a separate controller validity gate.
        public double RateThreeSigmaRadS;
    }

    public static class KSTNetCovariance
    {
        private static bool Nonnegative(double x){return NavMath.Finite(x)&&x>=0;}
        public static bool TryCompute(ControlNavigation n,AccelerationPrediction pred,
            DisturbanceEstimate obs,DisturbanceSettings observer,NetPredictionSettings prediction,
            NetCovarianceSettings cfg,double onsetFloorRadS2,bool onset,
            out NetCovarianceResult result,out string reason)
        {
            result=null;reason="NET_COV_BAD_INPUT";
            if(n==null||pred==null||obs==null||observer==null||prediction==null||cfg==null||
                !Nonnegative(onsetFloorRadS2)||!Nonnegative(pred.PeakWheelAccelerationRadS2))return false;
            var u=obs.Uncertainty;
            reason="NET_COV_OBSERVER_UNAVAILABLE";
            if(!obs.Valid||obs.Limited||u==null||!u.Valid)return false;
            double T=n.SampleUT-n.SampleStartUT,h=n.UT-n.SampleUT,age=n.UT-obs.SampleUT;
            reason="NET_COV_EPOCH";
            if(!(T>0&&T<=.1&&h>0&&h<=.15&&age>=-1e-7&&age<=prediction.MaxAge+1e-7&&
                obs.SampleUT<=n.SampleUT+1e-7))return false;
            reason="NET_COV_BAD_UNCERTAINTY";
            if(!Nonnegative(u.WhiteSigma)||!Nonnegative(u.QuantizationSigma)||!Nonnegative(u.BiasWalkSigma)||
                !Nonnegative(u.InitialWeight)||u.InitialWeight>1||!Nonnegative(u.FilteredWheelNorm)||
                !Nonnegative(u.WeightedLagSeconds)||!Nonnegative(u.MismatchRms)||
                !NavMath.Finite(obs.Estimate)||!NavMath.Finite(obs.Residual))return false;
            double mismatch=Math.Sqrt((obs.Residual-obs.Estimate).Norm2);
            if(mismatch>prediction.MaxMismatch||Math.Sqrt(obs.Estimate.Norm2)>observer.MaxEstimate+1e-9)
            {reason="NET_COV_TRANSIENT";return false;}

            var r=new NetCovarianceResult();
            r.White=u.WhiteSigma;r.Quantization=u.QuantizationSigma;r.ObserverBiasWalk=u.BiasWalkSigma;
            // Initial state (zero or last clipped estimate) and true residual
            // may differ by up to twice the configured disturbance range.
            // Treat that range as an uncertainty scale, not measured truth.
            r.Initialization=2*observer.MaxEstimate*u.InitialWeight;
            // Separate wheel uncertainty in the observation and prediction.
            // A constant calibration error can partially cancel; without
            // cross-covariance, take the conservative sum, NOT the net peak.
            r.Wheel=cfg.WheelFraction*(pred.PeakWheelAccelerationRadS2+u.FilteredWheelNorm);
            // Effective observation lag includes the full support of each
            // trapezoid; T covers prediction points before the observer epoch.
            r.Variation=cfg.JerkSigma*(u.WeightedLagSeconds+Math.Max(0,age)+T);
            // Maintain a mismatch memory even if the latest residual happens
            // to be small. Includes noise already modeled; intentionally
            // conservative, not an independent likelihood.
            r.Mismatch=cfg.MismatchScale*Math.Max(mismatch,u.MismatchRms);
            r.Floor=cfg.Floor;
            r.ResidualSigma=r.White+r.Quantization+r.ObserverBiasWalk+r.Initialization+
                r.Wheel+r.Variation+r.Mismatch+r.Floor;
            if(onset)r.ResidualSigma=Math.Max(r.ResidualSigma,onsetFloorRadS2);
            r.AttitudeGain=.5*h*(T+h);r.RateGain=.5*T+h;

            // Existing shared covariance propagator maintains full 6x6 MEKF
            // covariance, the right Jacobian, reused gyro mean and future
            // bias walk, and combines all blocks without independence.
            // Pass the net residual as its absolute floor, NOT a net-peak
            // relative uncertainty. Do not update the persistent MEKF.
            string why;
            if(!ControlPredictionCovariance.TryCompute(n,pred,r.ResidualSigma,0,0,false,
                out r.Attitude,out why))
            {reason="NET_COV_"+why;return false;}

            // Gyro-frame instantaneous rate = measured mean - bias + correction.
            // Its attitude-independent state contribution is the bias block.
            var pBias=new double[3,3];
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)pBias[i,j]=n.SampleCovariance[i+3,j+3];
            double[,] unused;double[] sigmas;
            if(!ControlPredictionCovariance.TryCorrelatedSum(new[]{pBias},out unused,out sigmas))
            {reason="NET_COV_BAD_RATE_COVARIANCE";return false;}
            double bw=n.GyroBiasWalkRadSPerSqrtS;
            double meanVar=n.GyroArwRadSqrtS*n.GyroArwRadSqrtS/T+n.GyroLsbRadS*n.GyroLsbRadS/12+bw*bw*T/3;
            r.RateThreeSigmaRadS=3*(sigmas[0]+Math.Sqrt(meanVar)+r.RateGain*r.ResidualSigma+bw*Math.Sqrt(h));
            if(!Nonnegative(r.RateThreeSigmaRadS)){reason="NET_COV_BAD_RATE_COVARIANCE";return false;}
            result=r;reason="VALID";return true;
        }
    }
}
