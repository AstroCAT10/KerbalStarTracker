using System;

namespace KerbalStarTracker.Core
{
    public sealed class ControlCovarianceResult
    {
        // Right attitude error at the selected control epoch, rad^2.
        public double[,] AttitudeCovariance;
        public double ThreeSigmaArcsec,ResidualSigmaRadS2;
        public double StateSigmaArcsec,GyroSigmaArcsec,ModelSigmaArcsec,BiasSigmaArcsec;
    }

    public static class ControlPredictionCovariance
    {
        private const double ArcsecPerRad=3600/NavMath.RadPerDeg;

        private static bool PrincipalSigma(double[,] p,out double sigma)
        {
            sigma=double.NaN;
            if(p==null||p.GetLength(0)!=p.GetLength(1))return false;
            int n=p.GetLength(0);double scale=0;
            var a=new double[n,n];
            for(int i=0;i<n;i++)
            {
                if(!NavMath.Finite(p[i,i])||p[i,i]<0)return false;
                for(int j=0;j<n;j++)
                {
                    if(!NavMath.Finite(p[i,j]))return false;
                    a[i,j]=.5*p[i,j]+.5*p[j,i];scale=Math.Max(scale,Math.Abs(a[i,j]));
                }
            }
            if(scale==0){sigma=0;return true;}
            for(int i=0;i<n;i++)for(int j=0;j<n;j++)a[i,j]/=scale;
            double[,] u;double[] eigen=AttitudeMath.SymmetricEigen(a,out u);
            double largest=0;
            foreach(double v in eigen)
            {
                if(!NavMath.Finite(v)||v< -1e-10)return false;
                largest=Math.Max(largest,v);
            }
            sigma=Math.Sqrt(largest)*Math.Sqrt(scale);
            return NavMath.Finite(sigma);
        }

        // PSD covariance upper bound when cross-covariances are unknown:
        // P_sum <= sum_i (sum_j s_j / s_i) P_i, s_i=sqrt(lambda_max(P_i)).
        // This does not assume independence between the sample/posterior error,
        // the reused gyro noise, command-model residual, or bias-walk error.
        internal static bool TryCorrelatedSum(double[][,] blocks,out double[,] total,out double[] sigmas)
        {
            total=null;sigmas=new double[blocks.Length];double sum=0;
            for(int i=0;i<blocks.Length;i++)
            {
                if(!PrincipalSigma(blocks[i],out sigmas[i]))return false;
                sum+=sigmas[i];
            }
            if(!NavMath.Finite(sum))return false;
            total=new double[3,3];
            for(int i=0;i<blocks.Length;i++)
                if(sigmas[i]>0)total=M.Add(total,blocks[i],sum/sigmas[i]);
            total=M.Sym(total);double unused;
            return PrincipalSigma(total,out unused);
        }

        // Candidate covariance only; do not mutate the persistent MEKF,
        // use truth, or bypass gyro/sample validity checks.
        public static bool TryCompute(ControlNavigation n,AccelerationPrediction pred,
            double floorRadS2,double relativeSigma,double onsetFloorRadS2,bool onset,
            out ControlCovarianceResult result,out string reason)
        {
            result=null;reason="BAD_COVARIANCE_MODEL";
            if(n==null||pred==null||n.SampleCovariance==null||
                n.SampleCovariance.GetLength(0)!=6||n.SampleCovariance.GetLength(1)!=6||
                !NavMath.Finite(floorRadS2)||floorRadS2<0||
                !NavMath.Finite(relativeSigma)||relativeSigma<0||relativeSigma>3||
                !NavMath.Finite(onsetFloorRadS2)||onsetFloorRadS2<0||
                !NavMath.Finite(n.GyroArwRadSqrtS)||n.GyroArwRadSqrtS<0||
                !NavMath.Finite(n.GyroLsbRadS)||n.GyroLsbRadS<0||
                !NavMath.Finite(n.GyroBiasWalkRadSPerSqrtS)||n.GyroBiasWalkRadSPerSqrtS<0||
                !NavMath.Finite(pred.PeakAccelerationRadS2)||pred.PeakAccelerationRadS2<0)return false;
            double T=n.SampleUT-n.SampleStartUT,h=n.UT-n.SampleUT;
            if(!(T>0&&T<=.1&&h>0&&h<=.15))return false;
            double sampleSigma;
            reason="INVALID_SAMPLE_COVARIANCE";
            if(!PrincipalSigma(n.SampleCovariance,out sampleSigma))return false;

            V3 d=n.Rate*h+pred.RotationCorrection;
            if(!NavMath.Finite(d)){reason="BAD_COVARIANCE_INCREMENT";return false;}
            // Jacobian of q_sample Exp(d): prior right attitude error rotates
            // into the new tangent frame, while bias perturbs the increment.
            Q4 inv=NavMath.Exp(d).Inverse();
            V3 i0=inv.Rotate(new V3(1,0,0)),i1=inv.Rotate(new V3(0,1,0)),i2=inv.Rotate(new V3(0,0,1));
            double[,] jr=M.RightJac(d),g=new double[3,6];
            for(int i=0;i<3;i++)
            {
                g[i,0]=i0[i];g[i,1]=i1[i];g[i,2]=i2[i];
                for(int j=0;j<3;j++)g[i,3+j]=-h*jr[i,j];
            }
            var pState=M.Sym(M.Sandwich(g,n.SampleCovariance));
            double rb=n.GyroBiasWalkRadSPerSqrtS*n.GyroBiasWalkRadSPerSqrtS;
            // Last interval's mean measurement is reused. Include possible
            // bias change between its mean and endpoint as T*rb/3.
            double meanVar=n.GyroArwRadSqrtS*n.GyroArwRadSqrtS/T+
                n.GyroLsbRadS*n.GyroLsbRadS/12+rb*T/3;
            var jjt=M.Sandwich(jr,M.Eye(3));
            var pGyro=M.Scale(jjt,h*h*meanVar);
            double relative=relativeSigma*pred.PeakAccelerationRadS2;
            double residual=Math.Sqrt(floorRadS2*floorRadS2+relative*relative);
            if(onset)residual=Math.Max(residual,onsetFloorRadS2);
            double k=.5*h*(T+h);
            var pModel=M.Scale(jjt,k*k*residual*residual);
            // Future bias random walk: conservative short-interval isotropic
            // bound on attitude variance, integral_0^h (h-t)^2 rb dt.
            var pBias=M.Scale(M.Eye(3),rb*h*h*h/3);
            double[,] total;double[] sigmas;
            reason="INVALID_CONTROL_COVARIANCE";
            if(!TryCorrelatedSum(new[]{pState,pGyro,pModel,pBias},out total,out sigmas))return false;
            double sigma;
            if(!PrincipalSigma(total,out sigma))return false;
            result=new ControlCovarianceResult{AttitudeCovariance=total,ThreeSigmaArcsec=3*sigma*ArcsecPerRad,
                ResidualSigmaRadS2=residual,StateSigmaArcsec=sigmas[0]*ArcsecPerRad,
                GyroSigmaArcsec=sigmas[1]*ArcsecPerRad,ModelSigmaArcsec=sigmas[2]*ArcsecPerRad,
                BiasSigmaArcsec=sigmas[3]*ArcsecPerRad};
            reason="VALID";return true;
        }
    }
}
