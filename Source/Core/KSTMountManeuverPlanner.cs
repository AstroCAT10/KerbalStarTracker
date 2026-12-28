using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    // All information/covariance coordinates use mount arcsec and gyro
    // bias arcsec/s. Geometry and quaternion integrations use radians.
    // This is a DESIGN model only; it does not alter the nonlinear fit.
    public sealed class MountPlannerNoise
    {
        public readonly double OpticalSigmaArcsec,ArwRadSqrtSec,QuantizationRadS,SampleSeconds,DataVarianceScale;
        public MountPlannerNoise(double opticalSigma,double arw,double lsb,double dt,double inflation)
        {
            if(!NavMath.Finite(opticalSigma)||opticalSigma<=0||!NavMath.Finite(arw)||arw<0||
                !NavMath.Finite(lsb)||lsb<0||!NavMath.Finite(dt)||dt<=0||
                !NavMath.Finite(inflation)||inflation<1)throw new ArgumentException("Invalid planner noise");
            OpticalSigmaArcsec=opticalSigma;ArwRadSqrtSec=arw;QuantizationRadS=lsb;SampleSeconds=dt;DataVarianceScale=inflation;
        }
        public double Variance(double duration,double sumDtSquared)
        {
            const double a=3600/NavMath.RadPerDeg;
            return DataVarianceScale*(2*OpticalSigmaArcsec*OpticalSigmaArcsec+
                ArwRadSqrtSec*ArwRadSqrtSec*a*a*duration+QuantizationRadS*QuantizationRadS*a*a*sumDtSquared/12);
        }
        public MountPlannerNoise WithScale(double scale)
        {return new MountPlannerNoise(OpticalSigmaArcsec,ArwRadSqrtSec,QuantizationRadS,SampleSeconds,scale);}
    }
    // A complete reversible 12-leg block: each axis occurs 4 times, every
    // fourth interval is held out (one per axis, opposite sign next block).
    public sealed class MountPlannerBlock
    {
        private readonly int[] order;
        private readonly double[] rates;
        public readonly int Start;
        public readonly double Duration,PredictedSeconds,StartSigma,EndSigma,Score,LogDetGain,BlockDataSigma,IndependentFraction;
        public readonly bool TargetFeasible,IndependentFeasible;
        internal readonly double[,] EndInformation;
        internal MountPlannerBlock(int start,int[] axisOrder,double[] ratesDegS,double duration,double seconds,
            double before,double after,double score,double logDetGain,double[,] endInformation,
            double blockDataSigma,double independentFraction,bool targetFeasible,bool independentFeasible)
        {
            Start=start;order=(int[])axisOrder.Clone();rates=(double[])ratesDegS.Clone();
            Duration=duration;PredictedSeconds=seconds;StartSigma=before;EndSigma=after;
            Score=score;LogDetGain=logDetGain;EndInformation=(double[,])endInformation.Clone();
            BlockDataSigma=blockDataSigma;IndependentFraction=independentFraction;
            TargetFeasible=targetFeasible;IndependentFeasible=independentFeasible;
        }
        public int Axis(int leg){CheckLeg(leg);return order[(leg%6)/2];}
        public int Sign(int leg){CheckLeg(leg);return (leg%2==0?1:-1)*((Start/12)%2==0?1:-1);}
        public double Rate(int leg){return rates[Axis(leg)];}
        public double AxisRate(int axis){return rates[axis];}
        public string Order{get{return new string(new[]{(char)('X'+order[0]),(char)('X'+order[1]),(char)('X'+order[2])});}}
        public V3 CommandDegS(int leg){return KSTMountManeuverPlanner.AxisVector(Axis(leg))*(Sign(leg)*Rate(leg));}
        private static void CheckLeg(int leg){if(leg<0||leg>=12)throw new ArgumentOutOfRangeException("leg");}
    }
    public sealed class MountPlannerChoice
    {
        public MountPlannerBlock Baseline,Recommended;
        public readonly List<MountPlannerBlock> Candidates=new List<MountPlannerBlock>();
    }
    public static class KSTMountManeuverPlanner
    {
        private const double A=3600/NavMath.RadPerDeg;
        private static readonly int[][] Orders={new[]{0,1,2},new[]{0,2,1},new[]{1,0,2},new[]{1,2,0},new[]{2,0,1},new[]{2,1,0}};
        public static V3 AxisVector(int i){return new V3(i==0?1:0,i==1?1:0,i==2?1:0);}
        public static double[,] InitialInformation(MountPrior prior)
        {
            var info=new double[3,3];
            if(prior!=null)for(int i=0;i<3;i++)info[i,i]=1/(prior.SigmaArcsec*prior.SigmaArcsec);
            return info;
        }
        // Checkpoint posterior is already marginalized across historical
        // bias blocks and already includes the prior, if used. DO NOT add
        // the prior again. Convert the rad^2 covariance to arcsec^2.
        public static double[,] InformationFromFit(HandEyeFit fit)
        {
            if(fit==null||fit.MountCovarianceRad2==null)throw new ArgumentException("No checkpoint covariance");
            var p=(double[,])fit.MountCovarianceRad2.Clone();
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)p[i,j]*=A*A;
            return InvertPositive(p);
        }
        public static double SigmaArcsec(double[,] information)
        {
            double min=MinEigen(information);
            return min>0?1/Math.Sqrt(min):double.PositiveInfinity;
        }
        private static double[] Eigen(double[,] h,out double[,] u)
        {
            if(h==null||h.GetLength(0)!=3||h.GetLength(1)!=3)throw new ArgumentException("Expected 3x3 matrix");
            var t=(double[,])h.Clone();
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)
            {
                if(!NavMath.Finite(h[i,j]))throw new ArgumentException("Nonfinite information");
                t[i,j]=.5*(h[i,j]+h[j,i]);
            }
            return AttitudeMath.SymmetricEigen(t,out u);
        }
        private static double MinEigen(double[,] h)
        {
            double[,] u;var d=Eigen(h,out u);Array.Sort(d);
            double tol=Math.Max(1e-30,Math.Abs(d[2]))*1e-8;
            if(d[0]<-tol)throw new ArgumentException("Non-PSD information");
            return Math.Max(0,d[0]);
        }
        private static double LogDet(double[,] h)
        {
            double[,] u;var d=Eigen(h,out u);
            double s=0;foreach(double v in d){if(v<=0)return double.NegativeInfinity;s+=Math.Log(v);}return s;
        }
        private static double[,] InvertPositive(double[,] h)
        {
            double[,] u;double[] d=Eigen(h,out u);
            double mx=Math.Max(d[0],Math.Max(d[1],d[2]));
            var inv=new double[3,3];
            for(int k=0;k<3;k++)
            {
                if(!(d[k]>Math.Max(1e-30,mx*1e-12)))throw new ArgumentException("Singular bias/covariance block");
                for(int i=0;i<3;i++)for(int j=0;j<3;j++)inv[i,j]+=u[i,k]*u[j,k]/d[k];
            }
            return inv;
        }
        // SO(3) right Jacobian applied to one vector, stable near zero.
        public static V3 RightJacobian(V3 phi,V3 v)
        {
            double a2=phi.Norm2,x,y;
            if(a2<1e-8){x=.5-a2/24+a2*a2/720;y=1.0/6-a2/120+a2*a2/5040;}
            else{double a=Math.Sqrt(a2);x=(1-Math.Cos(a))/a2;y=(a-Math.Sin(a))/(a*a2);}
            V3 c=V3.Cross(phi,v);
            return v-c*x+V3.Cross(phi,c)*y;
        }
        // Right tangent derivative of integrated B wrt a constant gyro bias.
        // For B <- B D, Jb <- D^-1 Jb - Jr(phi)*dt.
        public static void IntegratedJacobian(HandEyeInterval interval,V3 bias,out Q4 b,out V3[] jb)
        {
            b=new Q4(1,0,0,0);jb=new V3[3];
            for(int j=0;j<interval.SliceCount;j++)
            {
                var s=interval.Slice(j);V3 phi=(s.Rate-bias)*s.Dt;Q4 d=NavMath.Exp(phi);
                for(int k=0;k<3;k++)jb[k]=d.Inverse().Rotate(jb[k])-RightJacobian(phi,AxisVector(k))*s.Dt;
                b=(b*d).Unit();
            }
        }
        // Model residual at A = X B X^-1, isotropic optical/gyro noise.
        // Common X rotation cancels in J^T J, so no nominal transform or
        // ground truth is required. Jx = B^-1 - I, Jb = integrated derivative.
        private static void AddObservation(double[,] joint,Q4 b,V3[] jb,double variance)
        {
            if(!(variance>0&&NavMath.Finite(variance)))throw new ArgumentException("Bad planner variance");
            var j=new V3[6];
            for(int k=0;k<3;k++){j[k]=b.Inverse().Rotate(AxisVector(k))-AxisVector(k);j[k+3]=jb[k];}
            for(int i=0;i<6;i++)for(int k=0;k<6;k++)joint[i,k]+=V3.Dot(j[i],j[k])/variance;
        }
        // Independent bias per complete 12-interval block. Schur complement
        // removes this block's nuisance bias before combining with history.
        private static double[,] AddBlock(double[,] previous,double[,] joint)
        {
            var bb=new double[3,3];
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)bb[i,j]=joint[i+3,j+3];
            var inverse=InvertPositive(bb);
            var result=new double[3,3];
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)
            {
                double subtract=0;
                for(int k=0;k<3;k++)for(int l=0;l<3;l++)subtract+=joint[i,k+3]*inverse[k,l]*joint[l+3,j];
                result[i,j]=previous[i,j]+joint[i,j]-subtract;
            }
            for(int i=0;i<3;i++)for(int j=0;j<i;j++)result[i,j]=result[j,i]=.5*(result[i,j]+result[j,i]);
            // A complete balanced design must yield usable mount information.
            if(!(MinEigen(result)>0))throw new ArgumentException("Unobservable planned mounting");
            return result;
        }
        private static double[,] PredictBlock(double[,] previous,int start,int[] order,double[] rates,
            double duration,MountPlannerNoise noise,V3 bias)
        {
            var joint=new double[6,6];
            double variance=noise.Variance(duration,duration*Math.Min(duration,noise.SampleSeconds));
            for(int leg=0;leg<12;leg++)
            {
                if(KSTHandEye.IsValidation(start+leg))continue; // never train on holdout
                int a=order[(leg%6)/2],sign=(leg%2==0?1:-1)*((start/12)%2==0?1:-1);
                V3 phi=(AxisVector(a)*(sign*rates[a]*NavMath.RadPerDeg)-bias)*duration;
                Q4 q=NavMath.Exp(phi);var jb=new V3[3];
                for(int k=0;k<3;k++)jb[k]=RightJacobian(phi,AxisVector(k))*(-duration);
                AddObservation(joint,q,jb,variance);
            }
            return AddBlock(previous,joint);
        }
        // Real independent gyro slices, not the commanded motion. Optical
        // results gate accepted pairs upstream; this quick forecast assumes
        // near-zero residual (no Huber weights). Exact checkpoint fit wins.
        public static double[,] ObserveBlock(double[,] previous,IList<HandEyeInterval> data,int start,
            MountPlannerNoise noise,V3 bias)
        {
            if(start<0||start%12!=0||data==null||data.Count<start+12)throw new ArgumentException("Need complete block");
            var joint=new double[6,6];
            for(int leg=0;leg<12;leg++)
            {
                if(KSTHandEye.IsValidation(start+leg))continue;
                var interval=data[start+leg];
                Q4 b;V3[] jb;IntegratedJacobian(interval,bias,out b,out jb);
                double dt2=0;for(int i=0;i<interval.SliceCount;i++){double dt=interval.Slice(i).Dt;dt2+=dt*dt;}
                AddObservation(joint,b,jb,noise.Variance(interval.Duration,dt2));
            }
            return AddBlock(previous,joint);
        }
        private static double Seconds(int start,int[] order,double[] rates,double duration,V3 initialRate,
            double effectiveAccel,double overhead)
        {
            double total=0;V3 prev=initialRate;
            for(int leg=0;leg<12;leg++)
            {
                int a=order[(leg%6)/2],sign=(leg%2==0?1:-1)*((start/12)%2==0?1:-1);
                V3 next=AxisVector(a)*(sign*rates[a]); // deg/s
                total+=duration+overhead+Math.Sqrt((next-prev).Norm2)/effectiveAccel;
                prev=next;
            }
            return total+Math.Sqrt(prev.Norm2)/effectiveAccel; // final brake allowance
        }
        private static bool GeometryOK(int start,int[] order,double[] rates,double minMotion,double minRatio,double minHoldRatio)
        {
            // Forecast the original fit's centered rate excitation tests
            // in deg/s; a constant bias or a rotation of coordinates cancels.
            var train=new List<V3>();var held=new List<V3>();
            for(int leg=0;leg<12;leg++)
            {
                int a=order[(leg%6)/2],sign=(leg%2==0?1:-1)*((start/12)%2==0?1:-1);
                var v=AxisVector(a)*(sign*rates[a]);
                (KSTHandEye.IsValidation(start+leg)?held:train).Add(v);
            }
            return GeometryPass(train,minMotion,minRatio)&&GeometryPass(held,.5*minMotion,minHoldRatio);
        }
        private static bool GeometryPass(List<V3> list,double minMotion,double minRatio)
        {
            V3 mean=new V3();foreach(var v in list)mean=mean+v;mean=mean*(1.0/list.Count);
            var h=new double[3,3];double ss=0;
            foreach(var v in list)
            {
                V3 d=v-mean;ss+=d.Norm2;
                for(int i=0;i<3;i++)for(int j=0;j<3;j++)h[i,j]+=d[i]*d[j];
            }
            double[,] u;double[] e=Eigen(h,out u);Array.Sort(e);
            return Math.Sqrt(ss/list.Count)>=minMotion&&e[2]>0&&Math.Max(0,e[1]/e[2])>=minRatio;
        }
        private static double BlockPrecision(double[,] before,double[,] after)
        {
            var h=new double[3,3];
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)h[i,j]=after[i,j]-before[i,j];
            return MinEigen(h);
        }
        private static bool Better(MountPlannerBlock a,MountPlannerBlock b)
        {
            if(!a.IndependentFeasible)return false;
            if(a.TargetFeasible!=b.TargetFeasible)return a.TargetFeasible;
            if(a.TargetFeasible&&b.TargetFeasible)
            {
                if(a.PredictedSeconds<b.PredictedSeconds-1e-7)return true;
                if(a.PredictedSeconds>b.PredictedSeconds+1e-7)return false;
            }
            double tol=Math.Max(1e-14,Math.Abs(b.Score)*1e-8);
            return a.Score>b.Score+tol||
                (Math.Abs(a.Score-b.Score)<=tol&&a.LogDetGain>b.LogDetGain+1e-8);
        }
        private static MountPlannerBlock Evaluate(double[,] previous,int start,int[] order,double[] rates,
            double duration,MountPlannerNoise noise,V3 bias,V3 initialRate,double accel,double overhead,double basePrecision,double target,double minIndependent,double[,] predicted=null)
        {
            double[,] after=predicted??PredictBlock(previous,start,order,rates,duration,noise,bias);
            double t=Seconds(start,order,rates,duration,initialRate,accel,overhead);
            // Worst-axis precision gain per estimated second. Unlike a
            // variance-reduction ratio it is defined even with no prior.
            double score=(MinEigen(after)-MinEigen(previous))/t;
            double ld=LogDet(previous);
            double gain=LogDet(after)-(NavMath.Finite(ld)?ld:0);
            double block=BlockPrecision(previous,after);
            double fraction=basePrecision>0?block/basePrecision:1;
            double end=SigmaArcsec(after);
            return new MountPlannerBlock(start,order,rates,duration,t,SigmaArcsec(previous),end,score,gain,after,
                block>0?1/Math.Sqrt(block):double.PositiveInfinity,fraction,
                NavMath.Finite(target)&&end<=target,fraction+1e-10>=minIndependent);
        }
        public static MountPlannerChoice Plan(double[,] previous,int start,double baselineRate,double[] allowedRates,
            double duration,MountPlannerNoise noise,V3 bias,V3 initialRate,double effectiveAccel,double overhead,
            double minMotion=.30,double minRatio=.06,double minHoldRatio=.025,
            double targetSigma=double.PositiveInfinity,double targetMargin=.9,double minIndependentFraction=.8)
        {
            if(start<0||start%12!=0||allowedRates==null||allowedRates.Length<1||allowedRates.Length>3||
                !NavMath.Finite(duration)||duration<=0||!NavMath.Finite(effectiveAccel)||effectiveAccel<=0||
                !NavMath.Finite(overhead)||overhead<0||!NavMath.Finite(baselineRate)||baselineRate<=0||baselineRate>8||baselineRate*duration>110||
                !NavMath.Finite(minMotion)||minMotion<=0||!NavMath.Finite(minRatio)||minRatio<=0||!NavMath.Finite(minHoldRatio)||minHoldRatio<=0||
                !NavMath.Finite(bias)||!NavMath.Finite(initialRate)||!(targetSigma>0)||
                !NavMath.Finite(targetMargin)||targetMargin<=0||targetMargin>1||
                !NavMath.Finite(minIndependentFraction)||minIndependentFraction<=0||minIndependentFraction>1)
                throw new ArgumentException("Bad planner settings");
            foreach(double r in allowedRates)if(!NavMath.Finite(r)||r<=0||r>8||r*duration>110)
                throw new ArgumentException("Unsafe candidate");
            var c=new MountPlannerChoice();
            double[] baseRates={baselineRate,baselineRate,baselineRate};
            if(!GeometryOK(start,Orders[0],baseRates,minMotion,minRatio,minHoldRatio))
                throw new ArgumentException("Baseline fails predicted excitation requirements");
            double[,] baseInfo=PredictBlock(previous,start,Orders[0],baseRates,duration,noise,bias);
            double baselinePrecision=BlockPrecision(previous,baseInfo);
            if(!(baselinePrecision>0))throw new ArgumentException("Baseline data-only block is unobservable");
            double target=targetSigma*targetMargin;
            c.Baseline=Evaluate(previous,start,Orders[0],baseRates,duration,noise,bias,initialRate,effectiveAccel,overhead,
                baselinePrecision,target,minIndependentFraction,baseInfo);
            c.Recommended=c.Baseline;
            // All 6 permutations of one rate triple have identical signed
            // train/hold-out geometry (axis-mapped), but different ramp cost.
            // Cache the predicted information to bound main-thread work.
            foreach(double x in allowedRates)foreach(double y in allowedRates)foreach(double z in allowedRates)
            {
                double[] rates={x,y,z};
                if(!GeometryOK(start,Orders[0],rates,minMotion,minRatio,minHoldRatio))continue;
                double[,] predicted=PredictBlock(previous,start,Orders[0],rates,duration,noise,bias);
                foreach(int[] order in Orders)
                {
                    var p=Evaluate(previous,start,order,rates,duration,noise,bias,initialRate,effectiveAccel,overhead,
                        baselinePrecision,target,minIndependentFraction,predicted);
                    c.Candidates.Add(p);
                    if(Better(p,c.Recommended))c.Recommended=p;
                }
            }
            return c;
        }
    }
}
