using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    internal static class M
    {
        internal static double[,] Eye(int n){var a=new double[n,n];for(int i=0;i<n;i++)a[i,i]=1;return a;}
        internal static double[,] Add(double[,] a,double[,] b,double scale=1)
        {var c=(double[,])a.Clone();for(int i=0;i<c.GetLength(0);i++)for(int j=0;j<c.GetLength(1);j++)c[i,j]+=scale*b[i,j];return c;}
        internal static double[,] Scale(double[,] a,double s){var c=(double[,])a.Clone();for(int i=0;i<c.GetLength(0);i++)for(int j=0;j<c.GetLength(1);j++)c[i,j]*=s;return c;}
        internal static double[,] T(double[,] a){var b=new double[a.GetLength(1),a.GetLength(0)];for(int i=0;i<b.GetLength(0);i++)for(int j=0;j<b.GetLength(1);j++)b[i,j]=a[j,i];return b;}
        internal static double[,] Mul(double[,] a,double[,] b)
        {var c=new double[a.GetLength(0),b.GetLength(1)];for(int i=0;i<c.GetLength(0);i++)for(int k=0;k<a.GetLength(1);k++)for(int j=0;j<c.GetLength(1);j++)c[i,j]+=a[i,k]*b[k,j];return c;}
        internal static double[,] Sandwich(double[,] a,double[,] p){return Mul(Mul(a,p),T(a));}
        internal static double[,] Sym(double[,] a)
        {for(int i=0;i<a.GetLength(0);i++)for(int j=0;j<i;j++){double x=(a[i,j]+a[j,i])*.5;a[i,j]=a[j,i]=x;}return a;}
        internal static double[,] Skew(V3 v){return new double[,]{{0,-v.Z,v.Y},{v.Z,0,-v.X},{-v.Y,v.X,0}};}
        internal static double[,] ExpSmall(double[,] f,double h)
        {
            var a=Scale(f,h);var a2=Mul(a,a);var a3=Mul(a2,a);var a4=Mul(a3,a);
            return Add(Add(Add(Add(Eye(f.GetLength(0)),a),a2,.5),a3,1.0/6),a4,1.0/24);
        }
        internal static double[,] InvSPD3(double[,] a)
        {
            var l=new double[3,3];
            for(int i=0;i<3;i++)for(int j=0;j<=i;j++)
            {
                double s=a[i,j];for(int k=0;k<j;k++)s-=l[i,k]*l[j,k];
                if(i==j){if(!(s>0&&NavMath.Finite(s)))throw new InvalidOperationException("Innovation covariance is not positive definite");l[i,j]=Math.Sqrt(s);}
                else l[i,j]=s/l[j,j];
            }
            var inv=new double[3,3];
            for(int col=0;col<3;col++)
            {
                var y=new double[3];var x=new double[3];
                for(int i=0;i<3;i++){double s=i==col?1:0;for(int k=0;k<i;k++)s-=l[i,k]*y[k];y[i]=s/l[i,i];}
                for(int i=2;i>=0;i--){double s=y[i];for(int k=i+1;k<3;k++)s-=l[k,i]*x[k];x[i]=s/l[i,i];}
                for(int i=0;i<3;i++)inv[i,col]=x[i];
            }
            return Sym(inv);
        }
        internal static double[,] RightJac(V3 v)
        {
            double a=Math.Sqrt(v.Norm2),c,d;
            if(a<1e-5){c=.5-a*a/24;d=1.0/6-a*a/120;}
            else{c=(1-Math.Cos(a))/(a*a);d=(a-Math.Sin(a))/(a*a*a);}
            var k=Skew(v);return Add(Add(Eye(3),k,-c),Mul(k,k),d);
        }
    }
    public sealed class MekfState
    {
        public Q4 Q {get;internal set;} // gyro -> galaxy
        public V3 Bias {get;internal set;} // rad/s in gyro axes
        public double UT {get;internal set;}
        internal double[,] P;
        public double Sigma(int axis){return Math.Sqrt(Math.Max(0,P[axis,axis]));}
        // Largest one-dimensional attitude error standard deviation, scaled
        // to 3 sigma in arcseconds. Use the complete 3x3 attitude block, so
        // correlations and the orientation of the principal axes are retained.
        // Non-finite/non-PSD attitude covariance fails closed.
        public double Attitude3SigmaMaxArcsec()
        {
            for(int i=0;i<6;i++)
            {
                if(P[i,i]<0||!NavMath.Finite(P[i,i]))return double.PositiveInfinity;
                for(int j=0;j<6;j++)if(!NavMath.Finite(P[i,j]))return double.PositiveInfinity;
            }
            var a=new double[3,3];double scale=0;
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)
            {
                // Average in a way that avoids overflow on finite inputs.
                a[i,j]=.5*P[i,j]+.5*P[j,i];
                scale=Math.Max(scale,Math.Abs(a[i,j]));
            }
            if(scale==0)return 0;
            // Normalize before Jacobi diagonalization: attitude variances
            // in rad^2 can be tiny for an arcsecond-class tracker.
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)a[i,j]/=scale;
            double[,] u;
            double[] eigen=AttitudeMath.SymmetricEigen(a,out u);
            double largest=0,smallest=double.PositiveInfinity;
            foreach(double v in eigen)
            {
                if(!NavMath.Finite(v))return double.PositiveInfinity;
                largest=Math.Max(largest,v);smallest=Math.Min(smallest,v);
            }
            if(smallest < -1e-12*Math.Max(1,largest))return double.PositiveInfinity;
            // sqrt separately to avoid overflowing the product.
            return 3*Math.Sqrt(largest)*Math.Sqrt(scale)*3600/NavMath.RadPerDeg;
        }
        public double[,] Covariance(){return (double[,])P.Clone();}
        internal MekfState Clone(){return new MekfState{Q=Q,Bias=Bias,UT=UT,P=(double[,])P.Clone()};}
    }
    public sealed class MekfSettings
    {
        public readonly GyroSettings Gyro;
        public readonly double HistorySeconds,MaxGyroGap,MaxAttitude3SigmaArcsec,NisGate;
        public MekfSettings(GyroSettings gyro,double history=20,double maxGap=.25,double maxAttitude3SigmaArcsec=300,double nisGate=16.27)
        {
            if(gyro==null||!(history>=1&&history<=120&&maxGap>0&&maxGap<=history&&maxAttitude3SigmaArcsec>0&&NavMath.Finite(maxAttitude3SigmaArcsec)&&nisGate>0&&NavMath.Finite(nisGate)))
                throw new ArgumentException("Invalid MEKF settings");
            Gyro=gyro;HistorySeconds=history;MaxGyroGap=maxGap;MaxAttitude3SigmaArcsec=maxAttitude3SigmaArcsec;NisGate=nisGate;
        }
    }
    public static class KSTMekf
    {
        // Right multiplicative error: q_true = q_nominal * Exp(deltaTheta).
        // Measurement covariance in gyro axes, using fixed gyro-to-camera rotation.
        public static double[,] OpticalCovariance(Q4 gyroToCamera,double crossAxisArcsec=1,double rollArcsec=3)
        {
            if(!(crossAxisArcsec>0&&rollArcsec>0))throw new ArgumentException("Invalid optical noise");
            double a=crossAxisArcsec*NavMath.RadPerDeg/3600,b=rollArcsec*NavMath.RadPerDeg/3600;
            var d=new double[,]{{a*a,0,0},{0,a*a,0},{0,0,b*b}};
            Q4 q=gyroToCamera.Unit();
            V3 x=q.Rotate(new V3(1,0,0)),y=q.Rotate(new V3(0,1,0)),z=q.Rotate(new V3(0,0,1));
            var r=new double[,]{{x.X,y.X,z.X},{x.Y,y.Y,z.Y},{x.Z,y.Z,z.Z}};
            return M.Sandwich(M.T(r),d);
        }
        internal static MekfState Initialize(Q4 q,double ut,double[,] r,GyroSettings settings)
        {
            var p=new double[6,6];for(int i=0;i<3;i++)for(int j=0;j<3;j++)p[i,j]=r[i,j];
            for(int i=0;i<3;i++)p[3+i,3+i]=settings.InitialBiasStd*settings.InitialBiasStd;
            return new MekfState{Q=q.Unit(),Bias=new V3(),UT=ut,P=p};
        }
        internal static void Propagate(MekfState x,GyroSample sample,double end,GyroSettings g)
        {
            double dt=end-x.UT;if(dt<=0)return;
            V3 w=sample.Rate-x.Bias;
            // Substep covariance dynamics to bound Taylor discretization error.
            int n=Math.Max(1,(int)Math.Ceiling(Math.Max(dt/.025,Math.Sqrt(w.Norm2)*dt/.05)));
            if(n>10000)throw new InvalidOperationException("Invalid rate/gap");
            double h=dt/n;
            var f=new double[6,6];var k=M.Skew(w);
            for(int i=0;i<3;i++){for(int j=0;j<3;j++)f[i,j]=-k[i,j];f[i,3+i]=-1;}
            var qc=new double[6,6];
            double rg=g.ARW*g.ARW+g.LSB*g.LSB*sample.Dt/12,rb=g.BiasWalk*g.BiasWalk;
            for(int i=0;i<3;i++){qc[i,i]=rg;qc[i+3,i+3]=rb;}
            var phi=M.ExpSmall(f,h);var phih=M.ExpSmall(f,h/2);
            // Simpson integration of Phi(t) Qc Phi(t)^T, PSD by construction.
            var qd=M.Scale(M.Add(M.Add(qc,M.Sandwich(phih,qc),4),M.Sandwich(phi,qc)),h/6);
            for(int i=0;i<n;i++)
            {
                x.Q=(x.Q*NavMath.Exp(w*h)).Unit();
                x.P=M.Sym(M.Add(M.Sandwich(phi,x.P),qd));
            }
            x.UT=end;
        }
        internal static bool Correct(MekfState x,Q4 measured,double[,] r,double gate,out double nis)
        {
            // Innovation is the short-arc error quaternion in nominal gyro axes.
            V3 z=NavMath.Log(x.Q.Inverse()*measured.Unit());
            var s=new double[3,3];for(int i=0;i<3;i++)for(int j=0;j<3;j++)s[i,j]=x.P[i,j]+r[i,j];
            var inv=M.InvSPD3(s);nis=0;
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)nis+=z[i]*inv[i,j]*z[j];
            if(!(NavMath.Finite(nis)&&nis<=gate))return false;
            var k=new double[6,3];var dx=new double[6];
            for(int i=0;i<6;i++)for(int j=0;j<3;j++)
            {for(int h=0;h<3;h++)k[i,j]+=x.P[i,h]*inv[h,j];dx[i]+=k[i,j]*z[j];}
            V3 dtheta=new V3(dx[0],dx[1],dx[2]);
            x.Q=(x.Q*NavMath.Exp(dtheta)).Unit();x.Bias=x.Bias+new V3(dx[3],dx[4],dx[5]);
            // Joseph form, followed by covariance reset into the corrected tangent frame.
            var a=M.Eye(6);for(int i=0;i<6;i++)for(int j=0;j<3;j++)a[i,j]-=k[i,j];
            var p=M.Add(M.Sandwich(a,x.P),M.Sandwich(k,r));
            var jreset=M.Eye(6);var jr=M.RightJac(dtheta);
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)jreset[i,j]=jr[i,j];
            x.P=M.Sym(M.Sandwich(jreset,p));return true;
        }
    }
    public enum MekfValidity
    {
        VALID, WAIT_OPTICAL, GYRO_STALE, GYRO_UNAVAILABLE,
        INVALID_COVARIANCE, UNCERTAINTY_EXCEEDED
    }

    // In-sequence delayed optical correction. Gyro samples must be continuous,
    // optical acquisition epochs strictly increase. Anchor is at the most
    // recent accepted optical epoch (advanced if its history is trimmed).
    public sealed partial class DelayedMekf
    {
        private readonly MekfSettings cfg;
        private readonly List<GyroSample> samples=new List<GyroSample>();
        private MekfState anchor,current;
        private const double Eps=1e-6;
        public string Status {get;private set;}="WAIT_OPTICAL";
        public double LastOpticalUT {get;private set;}=double.NaN;
        public double LastNis {get;private set;}=double.NaN;
        public int AcceptedOptical {get;private set;}
        public int ResetSerial {get;private set;}
        public MekfState Current {get{return current==null?null:current.Clone();}}
        public DelayedMekf(MekfSettings settings){cfg=settings;}
        public void Reset(string reason="WAIT_OPTICAL")
        {ResetSerial++;samples.Clear();anchor=current=null;LastOpticalUT=LastNis=double.NaN;AcceptedOptical=0;Status=reason;}
        public bool Push(GyroSample s)
        {
            if(s.Saturated){Reset("GYRO_SATURATED");return false;}
            if(!(s.Dt>0&&s.Dt<=cfg.MaxGyroGap&&NavMath.Finite(s.StartUT)&&NavMath.Finite(s.EndUT)&&NavMath.Finite(s.Rate)))
            {Reset("GYRO_INVALID");return false;}
            if(samples.Count>0 && Math.Abs(s.StartUT-samples[samples.Count-1].EndUT)>Eps)Reset("GYRO_GAP");
            samples.Add(s);
            if(current!=null)
            {
                if(Math.Abs(current.UT-s.StartUT)>Eps){Reset("GYRO_GAP");samples.Add(s);}
                else KSTMekf.Propagate(current,s,s.EndUT,cfg.Gyro);
            }
            // Keep history bounded but preserve all accepted optical updates.
            double cutoff=s.EndUT-cfg.HistorySeconds;
            int remove=0;
            while(remove<samples.Count && samples[remove].EndUT<cutoff)
            {
                GyroSample old=samples[remove++];
                if(anchor!=null&&anchor.UT<old.EndUT)
                    KSTMekf.Propagate(anchor,old,old.EndUT,cfg.Gyro);
            }
            if(remove>0)samples.RemoveRange(0,remove);
            return true;
        }
        private bool Replay(MekfState x,double end)
        {
            if(end<x.UT-Eps)return false;
            foreach(GyroSample s in samples)
            {
                if(s.EndUT<=x.UT)continue;
                if(s.StartUT>x.UT+Eps)return false;
                double until=Math.Min(end,s.EndUT);
                if(until>x.UT)KSTMekf.Propagate(x,s,until,cfg.Gyro);
                if(x.UT>=end-Eps)return true;
            }
            return Math.Abs(x.UT-end)<=Eps;
        }
        // WAIT_GYRO is retryable; other statuses consume the optical frame.
        public string Measure(Q4 measured,double ut,double[,] covariance)
        {
            if(!NavMath.Finite(ut)){Status="BAD_OPTICAL_TIME";return Status;}
            if(NavMath.Finite(LastOpticalUT)&&ut<=LastOpticalUT+Eps){Status="DUPLICATE_OR_OLD";return Status;}
            if(samples.Count==0||ut>samples[samples.Count-1].EndUT){Status="WAIT_GYRO";return Status;}
            double newest=samples[samples.Count-1].EndUT;
            if(ut<samples[0].StartUT || (anchor!=null&&ut<anchor.UT))
            {Status="OPTICAL_TOO_OLD";return Status;}
            // Availability for control is not the same as estimator initialization.
            // Even if uncertainty exceeded the limit during a blackout, keep
            // the bias, covariance and NIS gate for the next optical correction.
            bool fresh=anchor==null;
            MekfState updated;
            if(fresh){updated=KSTMekf.Initialize(measured,ut,covariance,cfg.Gyro);LastNis=double.NaN;}
            else
            {
                updated=anchor.Clone();
                if(!Replay(updated,ut)){Status="OPTICAL_HISTORY_GAP";return Status;}
                double nis;bool accepted=KSTMekf.Correct(updated,measured,covariance,cfg.NisGate,out nis);LastNis=nis;
                if(!accepted){Status="OPTICAL_REJECTED_NIS";return Status;}
            }
            var replayed=updated.Clone();
            if(!Replay(replayed,newest)){Status="OPTICAL_HISTORY_GAP";return Status;}
            anchor=updated;current=replayed;LastOpticalUT=ut;AcceptedOptical++;
            Status=fresh?"INITIALIZED":"OPTICAL_ACCEPTED";return Status;
        }
        // Causal, read-only prediction at the image acquisition epoch.
        // Never use an optical correction acquired at or after this frame.
        // The main-thread caller checks gyro health/freshness independently.
        public bool TryPredictAt(double ut,double maxExtrapolationSeconds,double accelerationSigmaRadS2,
            out MekfState prediction,out double extrapolatedSeconds)
        {
            prediction=null;extrapolatedSeconds=0;
            if(current==null||anchor==null||samples.Count==0||!NavMath.Finite(ut)||
                !NavMath.Finite(maxExtrapolationSeconds)||maxExtrapolationSeconds<0||maxExtrapolationSeconds>.25||
                !NavMath.Finite(accelerationSigmaRadS2)||accelerationSigmaRadS2<0||
                ut<=LastOpticalUT+Eps||ut<anchor.UT)return false;
            MekfState x;
            if(ut<=current.UT)
            {
                if(ut==current.UT)x=current.Clone();
                else {x=anchor.Clone();if(!Replay(x,ut))return false;}
            }
            else
            {
                double dt=ut-current.UT;
                if(dt>maxExtrapolationSeconds)return false;
                GyroSample last=samples[samples.Count-1];
                if(last.Saturated||Math.Abs(last.EndUT-current.UT)>Eps)return false;
                x=current.Clone();
                // Hold the latest measured rate briefly; propagate a CLONE.
                KSTMekf.Propagate(x,last,ut,cfg.Gyro);
                // Association-only inflation for rate hold and unknown angular
                // acceleration. Conservative heuristic, not exact correlated
                // sample-noise propagation or part of the persistent MEKF.
                double hold=cfg.Gyro.ARW*dt/Math.Sqrt(last.Dt);
                double acc=.5*accelerationSigmaRadS2*dt*dt;
                double lsb=cfg.Gyro.LSB*dt/Math.Sqrt(12);
                double extra=hold+acc+lsb;
                for(int i=0;i<3;i++)x.P[i,i]+=extra*extra;
                extrapolatedSeconds=dt;
            }
            if(Math.Abs(x.UT-ut)>Eps||!NavMath.Finite(x.Attitude3SigmaMaxArcsec()))return false;
            prediction=x;return true;
        }
        // This is an output gate, NOT a state reset. Optical age is diagnostic
        // only; gyro freshness and covariance quality are independent checks.
        public MekfValidity GetValidity(double now,double maxGyroAge,out double max3SigmaArcsec)
        {
            max3SigmaArcsec=double.NaN;
            if(current==null)return MekfValidity.WAIT_OPTICAL;
            max3SigmaArcsec=current.Attitude3SigmaMaxArcsec();
            if(!NavMath.Finite(now)||!NavMath.Finite(maxGyroAge)||maxGyroAge<0||
                now<current.UT-Eps||now-current.UT>maxGyroAge)
                return MekfValidity.GYRO_STALE;
            if(!NavMath.Finite(max3SigmaArcsec))return MekfValidity.INVALID_COVARIANCE;
            return max3SigmaArcsec<=cfg.MaxAttitude3SigmaArcsec ?
                MekfValidity.VALID : MekfValidity.UNCERTAINTY_EXCEEDED;
        }
        public bool IsUsable(double now,double maxGyroAge)
        {
            double unused;
            return GetValidity(now,maxGyroAge,out unused)==MekfValidity.VALID;
        }
    }
}
