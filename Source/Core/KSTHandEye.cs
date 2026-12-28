using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    // Pure sensor-only batch calibration. All internal angles and rates are radians.
    public struct HandEyeSlice
    {
        public readonly double Dt;
        public readonly V3 Rate;
        public HandEyeSlice(double dt,V3 rate){Dt=dt;Rate=rate;}
    }
    public sealed class HandEyeInterval
    {
        public readonly double StartUT,EndUT;
        public readonly Q4 OpticalDelta; // camera(t1) -> camera(t0), A
        private readonly HandEyeSlice[] slices;
        public double Duration{get{return EndUT-StartUT;}}
        public int SliceCount{get{return slices.Length;}}
        public HandEyeSlice Slice(int i){return slices[i];}
        private HandEyeInterval(double start,double end,Q4 optical,List<HandEyeSlice> rates)
        {StartUT=start;EndUT=end;OpticalDelta=optical.Unit();slices=rates.ToArray();}
        // Clip interval-average gyro samples to exact optical acquisition epochs.
        // No integration through holes, no extrapolation or receipt-time correction.
        public static bool TryCreate(TimedAttitude a,TimedAttitude b,IList<GyroSample> gyro,
            out HandEyeInterval interval)
        {
            interval=null;
            if(gyro==null||!NavMath.Finite(a.UT)||!NavMath.Finite(b.UT)||!(b.UT>a.UT))return false;
            const double eps=1e-6;
            double t=a.UT;var pieces=new List<HandEyeSlice>();
            foreach(var s in gyro)
            {
                if(s.EndUT<=t)continue;
                if(s.StartUT>t+eps||s.Saturated||!NavMath.Finite(s.Rate)||!(s.Dt>0))return false;
                double end=Math.Min(b.UT,s.EndUT);
                if(end>t){pieces.Add(new HandEyeSlice(end-t,s.Rate));t=end;}
                if(t>=b.UT-eps)break;
            }
            if(t<b.UT-eps||pieces.Count==0)return false;
            try{interval=new HandEyeInterval(a.UT,b.UT,(a.Q.Inverse()*b.Q).Unit(),pieces);return true;}
            catch(ArgumentException){return false;}
        }
        public Q4 GyroDelta(V3 bias)
        {
            Q4 b=new Q4(1,0,0,0);
            foreach(var s in slices)b=(b*NavMath.Exp((s.Rate-bias)*s.Dt)).Unit();
            return b;
        }
        public V3 Residual(Q4 mount,V3 bias)
        {
            // A X = X B, X maps gyro coordinates -> camera coordinates.
            // Compare A to X B X^-1 in the camera's right tangent coordinates.
            return NavMath.Log(OpticalDelta.Inverse()*mount*GyroDelta(bias)*mount.Inverse());
        }
    }
    public sealed class HandEyeSettings
    {
        public int MinTraining=12,MinValidation=4;
        // Zero preserves the original single constant-bias model. Positive
        // block length shares one mount but fits one bias per balanced block.
        public int BiasBlockIntervals=0;
        public double MinMotionDegS=.30,MinAxisRatio=.06,MinValidationAxisRatio=.025;
        public double OpticalSigmaArcsec=3,ArwRadSqrtSec=.05*NavMath.RadPerDeg/60;
        public double QuantizationRadS=.0001*NavMath.RadPerDeg;
        public double HuberSigma=3,MaxBiasDegS=.20,MaxFitRmsArcsec=25,MaxValidationRmsArcsec=40;
        public double MaxResidualArcsec=90,MaxMountSigmaArcsec=60,SigmaInflation=2;
        public MountPrior Prior=null; // independent preflight measurement, never previous posterior
        public double PriorNisGate=16.266236; // chi-square(3), 99.9%
    }
    public sealed class HandEyeFit
    {
        public bool Success;
        public string Status="NOT_RUN";
        public Q4 Mount=new Q4(1,0,0,0);
        public V3 Bias; // mean of fitted per-block biases, for legacy summary
        public V3[] IntervalBias;
        public int[] BiasBlock;
        public int BiasBlockCount;
        public int TrainingCount,ValidationCount;
        public double MotionDegS=double.NaN,AxisRatio=double.NaN,ValidationAxisRatio=double.NaN;
        public double TrainingRmsArcsec=double.NaN,ValidationRmsArcsec=double.NaN,MaxResidualArcsec=double.NaN;
        public double MountSigmaArcsec=double.NaN,FormalMountSigmaArcsec=double.NaN;
        public double[] ResidualArcsec;
        public string PriorStatus="NOT_REQUESTED",PriorId="";
        public double PriorNis=double.NaN,PriorDataAngleArcsec=double.NaN,PriorSigmaArcsec=double.NaN;
        public double DataOnlyMountSigmaArcsec=double.NaN,DataVarianceScale=double.NaN;
        public double[,] MountCovarianceRad2;
        public bool[] Validation;
    }
    public static class KSTHandEye
    {
        private const double Arcsec=3600/NavMath.RadPerDeg;
        private const double Diff=1e-6;
        // Bias and mount solved jointly; hold every fourth NON-overlapping interval
        // out of both the initial Wahba estimate and nonlinear fit.
        public static bool IsValidation(int i){return i%4==3;}
        public static HandEyeFit Fit(IList<HandEyeInterval> data,HandEyeSettings cfg)
        {
            var r=new HandEyeFit();
            try
            {
                FitInternal(data,cfg,r,null,1,null);
                MountPrior prior=cfg==null?null:cfg.Prior;
                if(prior==null)return r;
                r.PriorId=prior.Id;r.PriorSigmaArcsec=prior.SigmaArcsec;
                r.DataOnlyMountSigmaArcsec=r.MountSigmaArcsec;
                // Do not rescue poor excitation, residuals, or an unobservable model using a prior.
                if(!r.Success&&r.Status!="MOUNT_UNCERTAINTY_TOO_LARGE")
                {r.PriorStatus="DATA_NOT_QUALIFIED";return r;}
                V3 delta=prior.Residual(r.Mount);
                r.PriorDataAngleArcsec=Math.Sqrt(delta.Norm2)*Arcsec;
                var sum=(double[,])r.MountCovarianceRad2.Clone();
                for(int i=0;i<3;i++)sum[i,i]+=prior.SigmaRad*prior.SigmaRad;
                double[] w;
                if(!Solve(sum,new[]{delta.X,delta.Y,delta.Z},out w))
                {r.PriorStatus="CONSISTENCY_SOLVE_FAILED";return r;}
                r.PriorNis=delta.X*w[0]+delta.Y*w[1]+delta.Z*w[2];
                if(!(NavMath.Finite(r.PriorNis)&&r.PriorNis>=0&&r.PriorNis<=cfg.PriorNisGate))
                {r.PriorStatus="PRIOR_CONFLICT_DATA_ONLY";return r;}
                // MAP in same joint tangent space, with empirical data inflation
                // applied to the likelihood, NOT to the independent physical prior.
                var map=new HandEyeFit();
                try{FitInternal(data,cfg,map,prior,r.DataVarianceScale,r);}
                catch(Exception){r.PriorStatus="MAP_ERROR_DATA_ONLY";return r;}
                if(!map.Success&&map.Status!="MOUNT_UNCERTAINTY_TOO_LARGE")
                {r.PriorStatus="MAP_REJECTED_DATA_ONLY";return r;}
                if(r.Success&&!map.Success)
                {r.PriorStatus="MAP_PRECISION_REJECTED_DATA_ONLY";return r;}
                map.PriorStatus="PRIOR_USED";map.PriorId=r.PriorId;
                map.PriorSigmaArcsec=r.PriorSigmaArcsec;map.PriorNis=r.PriorNis;
                map.PriorDataAngleArcsec=r.PriorDataAngleArcsec;
                map.DataOnlyMountSigmaArcsec=r.MountSigmaArcsec;
                return map;
            }
            catch(Exception ex){r.Success=false;r.Status="FIT_ERROR: "+ex.Message;return r;}
        }
        private static HandEyeFit FitInternal(IList<HandEyeInterval> data,HandEyeSettings cfg,HandEyeFit r,MountPrior prior,double dataScale,HandEyeFit seed)
        {
            if(data==null||cfg==null||data.Count>64){r.Status="BAD_DATA";return r;}
            if(!(cfg.MinTraining>=3&&cfg.MinValidation>=2&&cfg.MinMotionDegS>0&&cfg.MinAxisRatio>0&&
                cfg.MinValidationAxisRatio>0&&cfg.OpticalSigmaArcsec>0&&cfg.ArwRadSqrtSec>=0&&cfg.QuantizationRadS>=0&&
                (cfg.BiasBlockIntervals==0||(cfg.BiasBlockIntervals>=8&&cfg.BiasBlockIntervals<=64))&&
                cfg.HuberSigma>0&&cfg.MaxBiasDegS>0&&cfg.MaxFitRmsArcsec>0&&cfg.MaxValidationRmsArcsec>0&&
                cfg.MaxResidualArcsec>0&&cfg.MaxMountSigmaArcsec>0&&cfg.SigmaInflation>=1&&NavMath.Finite(cfg.PriorNisGate)&&cfg.PriorNisGate>0))
            {r.Status="BAD_SETTINGS";return r;}
            var train=new List<HandEyeInterval>();var test=new List<HandEyeInterval>();
            int blocks=cfg.BiasBlockIntervals==0?1:Math.Max(1,data.Count/cfg.BiasBlockIntervals);
            int dimensions=3+3*blocks;
            var trainGroups=new List<int>();var groups=new int[data.Count];
            var blockTrainCount=new int[blocks];
            for(int i=0;i<data.Count;i++)
            {
                if(data[i]==null||!(data[i].Duration>0)||(i>0&&data[i].StartUT<data[i-1].EndUT-1e-6))
                {r.Status="BAD_OR_OVERLAPPING_INTERVALS";return r;}
                groups[i]=i*blocks/data.Count;
                if(IsValidation(i))test.Add(data[i]);
                else{train.Add(data[i]);trainGroups.Add(groups[i]);blockTrainCount[groups[i]]++;}
            }
            r.TrainingCount=train.Count;r.ValidationCount=test.Count;
            r.BiasBlock=groups;r.BiasBlockCount=blocks;
            foreach(int count in blockTrainCount)if(count<3){r.Status="INSUFFICIENT_BIAS_BLOCK_TRAINING";return r;}
            if(train.Count<cfg.MinTraining||test.Count<cfg.MinValidation){r.Status="MORE_INTERVALS_NEEDED";return r;}
            var cam=new List<V3>();var gy=new List<V3>();
            foreach(var x in train)
            {
                cam.Add(NavMath.Log(x.OpticalDelta)*(1/x.Duration));
                gy.Add(NavMath.Log(x.GyroDelta(new V3()))*(1/x.Duration));
            }
            V3 cm,gm;
            List<V3> centeredCam=Center(cam,out cm),centeredGy=Center(gy,out gm);
            double excitation,ratio;
            Geometry(centeredCam,out excitation,out ratio);
            r.MotionDegS=excitation/NavMath.RadPerDeg;r.AxisRatio=ratio;
            if(r.MotionDegS<cfg.MinMotionDegS||ratio<cfg.MinAxisRatio){r.Status="INSUFFICIENT_MULTIAXIS_MOTION";return r;}
            var held=new List<V3>();
            foreach(var x in test)held.Add(NavMath.Log(x.OpticalDelta)*(1/x.Duration));
            V3 ignored;double heldMotion,heldRatio;
            Geometry(Center(held,out ignored),out heldMotion,out heldRatio);
            r.ValidationAxisRatio=heldRatio;
            if(heldMotion/NavMath.RadPerDeg<cfg.MinMotionDegS*.5||heldRatio<cfg.MinValidationAxisRatio)
            {r.Status="VALIDATION_NEEDS_DIFFERENT_AXES";return r;}
            // Optical rotation-vector rates ~ M*(gyro rotation-vector rates - b).
            // Centering removes a constant offset for the initial estimate.
            // The following nonlinear optimization uses exact quaternion products.
            Q4 q=AttitudeMath.Wahba(centeredGy,centeredCam);
            var biases=new V3[blocks];
            for(int i=0;i<train.Count;i++)
                biases[trainGroups[i]]=biases[trainGroups[i]]+gy[i]-q.Inverse().Rotate(cam[i]);
            for(int i=0;i<blocks;i++)
            {
                biases[i]=biases[i]*(1.0/blockTrainCount[i]);
                if(!NavMath.Finite(biases[i])||Math.Sqrt(biases[i].Norm2)>cfg.MaxBiasDegS*NavMath.RadPerDeg)
                {r.Status="BIAS_SEED_OUT_OF_RANGE";return r;}
            }
            if(seed!=null)
            {
                q=seed.Mount;
                for(int i=0;i<data.Count;i++)biases[groups[i]]=seed.IntervalBias[i];
            }
            double cost=Cost(train,trainGroups,cfg,q,biases,prior,dataScale);bool converged=false;
            for(int it=0;it<18;it++)
            {
                double[,] normal;double[] grad;
                Linearize(train,trainGroups,cfg,q,biases,out normal,out grad,prior,dataScale);
                double[] dx;
                if(!Solve(normal,grad,out dx)){r.Status="SINGULAR_NORMAL_MATRIX";return r;}
                double stepNorm=0;foreach(double x in dx)stepNorm+=x*x;
                if(Math.Sqrt(stepNorm)<1e-10){converged=true;break;}
                bool accepted=false;
                for(int ls=0;ls<12;ls++)
                {
                    double scale=Math.Pow(.5,ls);
                    Q4 next=(q*NavMath.Exp(new V3(dx[0],dx[1],dx[2])*scale)).Unit();
                    var nb=new V3[blocks];bool valid=true;
                    for(int k=0;k<blocks;k++)
                    {
                        int j=3+3*k;
                        nb[k]=biases[k]+new V3(dx[j],dx[j+1],dx[j+2])*scale;
                        if(!NavMath.Finite(nb[k])||Math.Sqrt(nb[k].Norm2)>cfg.MaxBiasDegS*NavMath.RadPerDeg)valid=false;
                    }
                    if(!valid)continue;
                    double nc=Cost(train,trainGroups,cfg,next,nb,prior,dataScale);
                    if(nc<=cost)
                    {
                        double improvement=cost-nc;
                        cost=nc;q=next;biases=nb;accepted=true;
                        if(improvement<1e-9*Math.Max(1,cost)||Math.Sqrt(stepNorm)*scale<1e-9)converged=true;
                        break;
                    }
                }
                if(!accepted)
                {
                    if(Math.Sqrt(stepNorm)<1e-7){converged=true;break;}
                    r.Status="NO_DESCENT";return r;
                }
                if(converged)break;
            }
            r.Mount=q;
            r.IntervalBias=new V3[data.Count];
            foreach(var b in biases)r.Bias=r.Bias+b*(1.0/blocks);
            for(int i=0;i<data.Count;i++)r.IntervalBias[i]=biases[groups[i]];
            if(!converged){r.Status="NOT_CONVERGED";return r;}
            r.ResidualArcsec=new double[data.Count];r.Validation=new bool[data.Count];
            double ss=0,vs=0,mx=0,chi=0;
            for(int i=0;i<data.Count;i++)
            {
                double err=Math.Sqrt(data[i].Residual(q,r.IntervalBias[i]).Norm2)*Arcsec;
                r.ResidualArcsec[i]=err;r.Validation[i]=IsValidation(i);
                if(IsValidation(i))vs+=err*err;else
                {ss+=err*err;double norm=err/(Sigma(data[i],cfg)*Arcsec);chi+=norm*norm;}
                mx=Math.Max(mx,err);
            }
            r.TrainingRmsArcsec=Math.Sqrt(ss/train.Count);
            r.ValidationRmsArcsec=Math.Sqrt(vs/test.Count);r.MaxResidualArcsec=mx;
            double residualScale=Math.Max(1,chi/Math.Max(1,3*train.Count-dimensions));
            r.DataVarianceScale=Math.Max(dataScale,residualScale*cfg.SigmaInflation*cfg.SigmaInflation);
            double[,] h;double[] gg;
            // Invert full joint normal matrix; retain the marginalized 3x3 block.
            // With a prior, H = H_data + dataScale * H_prior. Multiplying its
            // inverse by dataScale gives (H_data/dataScale + H_prior)^-1.
            // If residuals grow, inflate the data term further for reporting.
            Linearize(train,trainGroups,cfg,q,biases,out h,out gg,prior,r.DataVarianceScale);
            double[,] cov;double max;
            if(!MountCovariance(h,r.DataVarianceScale,out cov,out max))
            {r.Status="BAD_MOUNT_COVARIANCE";return r;}
            r.MountCovarianceRad2=cov;
            r.MountSigmaArcsec=Math.Sqrt(max)*Arcsec;
            if(prior==null)r.FormalMountSigmaArcsec=Math.Sqrt(max*residualScale/r.DataVarianceScale)*Arcsec;
            else
            {
                Linearize(train,trainGroups,cfg,q,biases,out h,out gg,prior,residualScale);
                double[,] formal;double formalMax;
                if(!MountCovariance(h,residualScale,out formal,out formalMax))
                {r.Status="BAD_MOUNT_COVARIANCE";return r;}
                r.FormalMountSigmaArcsec=Math.Sqrt(formalMax)*Arcsec;
            }
            if(!(r.TrainingRmsArcsec<=cfg.MaxFitRmsArcsec&&r.ValidationRmsArcsec<=cfg.MaxValidationRmsArcsec&&
                r.MaxResidualArcsec<=cfg.MaxResidualArcsec))
            {r.Status="RESIDUAL_LIMIT_EXCEEDED";return r;}
            if(!(NavMath.Finite(r.MountSigmaArcsec)&&r.MountSigmaArcsec<=cfg.MaxMountSigmaArcsec))
            {r.Status="MOUNT_UNCERTAINTY_TOO_LARGE";return r;}
            r.Success=true;r.Status="CALIBRATED";return r;
        }
        private static bool MountCovariance(double[,] h,double scale,out double[,] cov,out double max)
        {
            int dim=h.GetLength(0);cov=new double[3,3];max=0;
            for(int j=0;j<3;j++)
            {
                var rhs=new double[dim];rhs[j]=1;double[] col;
                if(!Solve(h,rhs,out col))return false;
                for(int i=0;i<3;i++)cov[i,j]=scale*col[i];
            }
            for(int i=0;i<3;i++)for(int j=0;j<i;j++)cov[i,j]=cov[j,i]=.5*(cov[i,j]+cov[j,i]);
            double[,] ev;
            foreach(double e in AttitudeMath.SymmetricEigen(cov,out ev))
            {if(!(e>0&&NavMath.Finite(e)))return false;max=Math.Max(max,e);}
            return true;
        }
        private static List<V3> Center(List<V3> vec,out V3 mean)
        {
            mean=new V3();foreach(var v in vec)mean=mean+v;mean=mean*(1.0/vec.Count);
            var result=new List<V3>();foreach(var v in vec)result.Add(v-mean);return result;
        }
        private static void Geometry(List<V3> centered,out double rms,out double ratio)
        {
            var h=new double[3,3];double ss=0;
            foreach(var v in centered){ss+=v.Norm2;for(int i=0;i<3;i++)for(int j=0;j<3;j++)h[i,j]+=v[i]*v[j];}
            rms=Math.Sqrt(ss/centered.Count);double[,] e;double[] d=AttitudeMath.SymmetricEigen(h,out e);Array.Sort(d);
            ratio=d[2]>0?Math.Max(0,d[1]/d[2]):0;
        }
        private static double Sigma(HandEyeInterval x,HandEyeSettings cfg)
        {
            double a=cfg.OpticalSigmaArcsec/Arcsec;
            // Approximate per-axis optical difference + gyro ARW + LSB noise.
            double v=2*a*a+cfg.ArwRadSqrtSec*cfg.ArwRadSqrtSec*x.Duration;
            for(int i=0;i<x.SliceCount;i++){double t=x.Slice(i).Dt;v+=cfg.QuantizationRadS*cfg.QuantizationRadS*t*t/12;}
            return Math.Sqrt(v);
        }
        private static double Cost(List<HandEyeInterval> data,List<int> groups,HandEyeSettings cfg,Q4 q,V3[] biases,MountPrior prior,double dataScale)
        {
            double c=0;
            for(int i=0;i<data.Count;i++)
            {
                var x=data[i];V3 b=biases[groups[i]];
                double n=Math.Sqrt(x.Residual(q,b).Norm2)/Sigma(x,cfg);
                c+=n<=cfg.HuberSigma?.5*n*n:cfg.HuberSigma*(n-.5*cfg.HuberSigma);
            }
            if(prior!=null)c+=.5*dataScale*prior.Residual(q).Norm2/(prior.SigmaRad*prior.SigmaRad);
            return c;
        }
        private static void Linearize(List<HandEyeInterval> data,List<int> groups,HandEyeSettings cfg,Q4 q,V3[] biases,out double[,] h,out double[] gradient,MountPrior prior,double dataScale)
        {
            int dim=3+3*biases.Length;h=new double[dim,dim];gradient=new double[dim];
            for(int i=0;i<data.Count;i++)
            {
                var x=data[i];int block=groups[i];V3 b=biases[block];
                V3 r=x.Residual(q,b);double s=Sigma(x,cfg),n=Math.Sqrt(r.Norm2)/s;
                double w=(n>cfg.HuberSigma?cfg.HuberSigma/n:1)/(s*s);
                var j=new double[3,6];
                for(int k=0;k<6;k++)
                {
                    int axis=k%3;V3 delta=new V3(axis==0?Diff:0,axis==1?Diff:0,axis==2?Diff:0);
                    V3 plus=k<3?x.Residual((q*NavMath.Exp(delta)).Unit(),b):x.Residual(q,b+delta);
                    V3 minus=k<3?x.Residual((q*NavMath.Exp(delta*(-1))).Unit(),b):x.Residual(q,b-delta);
                    V3 d=(plus-minus)*(.5/Diff);
                    for(int a=0;a<3;a++)j[a,k]=d[a];
                }
                for(int k=0;k<6;k++)
                {
                    int kk=k<3?k:k+3*block;
                    for(int a=0;a<3;a++)gradient[kk]-=w*j[a,k]*r[a];
                    for(int l=0;l<6;l++)
                    {
                        int ll=l<3?l:l+3*block;
                        for(int a=0;a<3;a++)h[kk,ll]+=w*j[a,k]*j[a,l];
                    }
                }
            }
            // Independent prior enters only once, into the mount block.
            if(prior!=null)
            {
                V3 r=prior.Residual(q);
                double w=dataScale/(prior.SigmaRad*prior.SigmaRad);
                var j=new double[3,3];
                for(int k=0;k<3;k++)
                {
                    V3 d=new V3(k==0?Diff:0,k==1?Diff:0,k==2?Diff:0);
                    V3 derivative=(prior.Residual((q*NavMath.Exp(d)).Unit())-
                        prior.Residual((q*NavMath.Exp(d*(-1))).Unit()))*(.5/Diff);
                    for(int a=0;a<3;a++)j[a,k]=derivative[a];
                }
                for(int k=0;k<3;k++)
                {
                    for(int a=0;a<3;a++)gradient[k]-=w*j[a,k]*r[a];
                    for(int l=0;l<3;l++)for(int a=0;a<3;a++)h[k,l]+=w*j[a,k]*j[a,l];
                }
            }
        }
        // Diagonally scale the normal matrix, then solve by pivoted elimination.
        // Reject near-null parameters rather than regularizing an unobservable axis.
        private static bool Solve(double[,] h,double[] rhs,out double[] x)
        {
            int n=rhs.Length;
            x=new double[n];var a=new double[n,n+1];var s=new double[n];
            for(int i=0;i<n;i++){if(!(h[i,i]>0&&NavMath.Finite(h[i,i])))return false;s[i]=Math.Sqrt(h[i,i]);}
            for(int i=0;i<n;i++){for(int j=0;j<n;j++)a[i,j]=h[i,j]/(s[i]*s[j]);a[i,n]=rhs[i]/s[i];}
            for(int i=0;i<n;i++)
            {
                int p=i;for(int j=i+1;j<n;j++)if(Math.Abs(a[j,i])>Math.Abs(a[p,i]))p=j;
                if(!(Math.Abs(a[p,i])>1e-10))return false;
                for(int j=i;j<=n;j++){double v=a[i,j];a[i,j]=a[p,j];a[p,j]=v;}
                double d=a[i,i];for(int j=i;j<=n;j++)a[i,j]/=d;
                for(int k=0;k<n;k++)if(k!=i){double c=a[k,i];for(int j=i;j<=n;j++)a[k,j]-=c*a[i,j];}
            }
            for(int i=0;i<n;i++){x[i]=a[i,n]/s[i];if(!NavMath.Finite(x[i]))return false;}
            return true;
        }
    }
}
