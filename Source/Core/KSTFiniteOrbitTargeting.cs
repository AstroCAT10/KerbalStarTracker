using System;

namespace KerbalStarTracker.Core
{
    // Numerical galaxy axes, SI. h and eccentricity vector specify an orbit
    // without the circular/equatorial singularities of classical elements.
    // Orbital phase at the end of a finite burn is deliberately NOT targeted.
    public struct FiniteOrbitElements
    {
        public readonly V3 H,E;
        public readonly double Periapsis,Apoapsis,SemiMajor,Energy;
        public FiniteOrbitElements(OrbitalState s)
        {
            H=V3.Cross(s.R,s.V); E=V3.Cross(s.V,H)*(1/s.Mu)-s.R.Unit();
            double e=Math.Sqrt(E.Norm2),p=H.Norm2/s.Mu;
            Energy=.5*s.V.Norm2-s.Mu/Math.Sqrt(s.R.Norm2);
            Periapsis=p/(1+e);Apoapsis=e<1?p/(1-e):double.PositiveInfinity;
            SemiMajor=e<1?p/(1-e*e):double.PositiveInfinity;
            if(!NavMath.Finite(H)||!NavMath.Finite(E)||!NavMath.Finite(Periapsis)||
                !NavMath.Finite(Energy)||!(Periapsis>0))
                throw new ArgumentException("Invalid orbital invariants");
        }
        public bool Safe(double minR,double maxR)
        {return Periapsis>=minR&&Apoapsis<=maxR&&NavMath.Finite(Apoapsis);}
    }
    public sealed class FiniteOrbitGoal
    {
        public readonly double NodeUT,Mu,RadiusScale,SpeedScale,MinRadius,MaxRadius;
        public readonly string Body;
        public readonly OrbitalState ImpulsiveState;
        public readonly FiniteOrbitElements Elements;
        public FiniteOrbitGoal(OrbitalState initial,double nodeUT,V3 nodeDV,double minR,double maxR)
        {
            if(!(NavMath.Finite(minR)&&NavMath.Finite(maxR)&&minR>1&&maxR>minR&&
                nodeUT>=initial.UT&&nodeUT-initial.UT<=1800&&NavMath.Finite(nodeDV)))
                throw new ArgumentException("Finite targeting requires node within 1800 s and finite safe radii");
            NodeUT=nodeUT;Mu=initial.Mu;Body=initial.Body;MinRadius=minR;MaxRadius=maxR;
            OrbitalState coast=FiniteOrbitModel.Coast(initial,nodeUT,minR,maxR,1);
            ImpulsiveState=new OrbitalState(nodeUT,coast.R,coast.V+nodeDV,Mu,Body);
            Elements=new FiniteOrbitElements(ImpulsiveState);
            if(!Elements.Safe(minR,maxR))throw new ArgumentException("Target orbit is not a safe bound vacuum orbit on this primary");
            RadiusScale=Math.Sqrt(coast.R.Norm2);SpeedScale=Math.Sqrt(Mu/RadiusScale);
        }
        public void ValidateBody(OrbitalState s)
        {if(s.Body!=Body||Math.Abs(s.Mu-Mu)>Mu*1e-9)throw new ArgumentException("Finite targeting primary changed");}
        // Residual of current/forecast orbit minus desired orbit, m/s-equivalent,
        // NOT a measured delta-v or a position/phase error.
        public double[] Residual(OrbitalState s)
        {
            ValidateBody(s);var b=new FiniteOrbitElements(s);
            V3 dh=(b.H-Elements.H)*(1/RadiusScale),de=(b.E-Elements.E)*SpeedScale;
            return new[]{dh.X,dh.Y,dh.Z,de.X,de.Y,de.Z};
        }
        public double Error(OrbitalState s){return FiniteOrbitModel.Norm(Residual(s));}
    }

    public sealed class FiniteOrbitSettings
    {
        public readonly double PlanCorrection,PlanFraction,PlanAngle,IgnitionShift,SuccessError,
            UpdateSeconds,OnlineCorrection,OnlineStep,MinRemaining,MinImprovement;
        public readonly bool Online;
        public FiniteOrbitSettings(double planCorrection=10,double planFraction=.1,double planAngle=3,
            double ignitionShift=10,double successError=.10,bool online=true,double updateSeconds=.5,
            double onlineCorrection=.25,double onlineStep=.05,double minRemaining=5,double minImprovement=.001)
        {
            if(!(planCorrection>0&&planCorrection<=50&&planFraction>0&&planFraction<=.25&&
                planAngle>0&&planAngle<=10&&ignitionShift>=0&&ignitionShift<=30&&
                successError>=.005&&successError<=5&&updateSeconds>=.25&&updateSeconds<=5&&
                onlineCorrection>=.01&&onlineCorrection<=2&&onlineStep>=.001&&onlineStep<=onlineCorrection&&
                minRemaining>=1&&minRemaining<=50&&minImprovement>=.00001&&minImprovement<=.1))
                throw new ArgumentException("Invalid finite orbit targeting settings");
            PlanCorrection=planCorrection;PlanFraction=planFraction;PlanAngle=planAngle;
            IgnitionShift=ignitionShift;SuccessError=successError;Online=online;UpdateSeconds=updateSeconds;
            OnlineCorrection=onlineCorrection;OnlineStep=onlineStep;MinRemaining=minRemaining;MinImprovement=minImprovement;
        }
    }

    // Predict constant inertial thrust direction, variable mass, the existing
    // forward-axis throttle taper and measured forward cutoff tolerance.
    // Thrust has no spool. Model is only a prediction, never a throttle command.
    public static class FiniteOrbitModel
    {
        internal static double Norm(double[] x){double s=0;foreach(double v in x)s+=v*v;return Math.Sqrt(s);}
        private static double Norm(V3 x){return Math.Sqrt(x.Norm2);}
        private static void CheckRadius(V3 r,double minR,double maxR)
        {
            double n=Norm(r);
            if(!(NavMath.Finite(n)&&n>=minR&&n<=maxR))throw new ArgumentException("Predicted trajectory leaves safe radial corridor");
        }
        private static V3 Gravity(V3 r,double mu,double minR,double maxR)
        {CheckRadius(r,minR,maxR);return r*(-mu/(r.Norm2*Norm(r)));}
        private static OrbitalState Integrate(OrbitalState begin,double duration,double step,
            double minR,double maxR,V3 direction,Func<double,double> acceleration)
        {
            if(!(duration>=0&&duration<=1800&&step>0))throw new ArgumentException("Invalid prediction horizon");
            V3 r=begin.R,v=begin.V;CheckRadius(r,minR,maxR);
            double count=Math.Ceiling(duration/step);
            if(!NavMath.Finite(count)||count>20000)throw new ArgumentException("Finite propagation step budget exceeded");
            int n=Math.Max(1,(int)count);double dt=duration/n;
            for(int i=0;i<n;i++)
            {
                double t=i*dt;
                V3 a1=Gravity(r,begin.Mu,minR,maxR)+direction*acceleration(t);
                V3 v2=v+a1*(dt*.5),r2=r+v*(dt*.5);
                V3 a2=Gravity(r2,begin.Mu,minR,maxR)+direction*acceleration(t+dt*.5);
                V3 v3=v+a2*(dt*.5),r3=r+v2*(dt*.5);
                V3 a3=Gravity(r3,begin.Mu,minR,maxR)+direction*acceleration(t+dt*.5);
                V3 v4=v+a3*dt,r4=r+v3*dt;
                V3 a4=Gravity(r4,begin.Mu,minR,maxR)+direction*acceleration(t+dt);
                r=r+(v+v2*2+v3*2+v4)*(dt/6);
                v=v+(a1+a2*2+a3*2+a4)*(dt/6);
                CheckRadius(r,minR,maxR);
            }
            return new OrbitalState(begin.UT+duration,r,v,begin.Mu,begin.Body);
        }
        public static OrbitalState Coast(OrbitalState s,double ut,double minR,double maxR,double step=2)
        {
            // Also reduce step for high natural angular frequency.
            double cap=.01*Math.Sqrt(minR*minR*minR/s.Mu);
            return Integrate(s,ut-s.UT,Math.Min(step,cap),minR,maxR,new V3(),t=>0);
        }
        private static double OneMinusExp(double x)
        {return x<1e-5?x*(1-x*(.5-x/6)):1-Math.Exp(-x);}

        // remaining is total requested remaining vector, not the model's
        // delivered vector. Its projection onto frozenAxis is tapered.
        public static OrbitalState Burn(OrbitalState start,V3 remaining,V3 frozenAxis,double mass,
            double thrust,double isp,double maxThrottle,BurnLimits limits,double minR,double maxR,
            double maxAngleDeg,double step=.25)
        {
            double along=V3.Dot(remaining,frozenAxis);
            if(!(NavMath.Finite(mass)&&mass>0&&thrust>0&&isp>0&&maxThrottle>0&&maxThrottle<=1&&
                NavMath.Finite(remaining)&&along>limits.AlongTolerance&&maxAngleDeg>0&&step>0))
                throw new ArgumentException("Invalid predicted remaining burn");
            V3 nose=remaining.Unit();double cosine=V3.Dot(nose,frozenAxis);
            if(!(cosine>0&&V3.AngleDeg(nose,frozenAxis)<=maxAngleDeg+1e-8))
                throw new ArgumentException("Predicted remaining burn outside steering cone");
            double ve=isp*BurnSchedule.G0,veAlong=ve*cosine,F=thrust*maxThrottle,mdot=F/ve;
            double end=along-limits.AlongTolerance;
            double finalMass=mass*Math.Exp(-end/veAlong);
            // BurnExecution already rejects an excessive full-throttle
            // acceleration schedule. Keep the predictor in the same regime.
            if(!(finalMass>0&&F/finalMass<=limits.MaxAcceleration*(1+1e-9)))
                throw new ArgumentException("Predicted acceleration exceeds burn cap");
            double tau=limits.TaperSeconds;
            Func<double,double> f=d=>along-d-F/mass*cosine*Math.Exp(d/veAlong)*tau;
            double transition;
            if(f(0)<=0)transition=0;
            else if(f(end)>=0)transition=end;
            else
            {
                double lo=0,hi=end;
                for(int j=0;j<50;j++){double mid=(lo+hi)*.5;if(f(mid)>0)lo=mid;else hi=mid;}
                transition=(lo+hi)*.5;
            }
            double tf=mass*OneMinusExp(transition/veAlong)/mdot;
            double tt=transition<end?tau*Math.Log((along-transition)/limits.AlongTolerance):0;
            if(!(NavMath.Finite(tf)&&NavMath.Finite(tt)&&tf+tt<=limits.MaxDuration))
                throw new ArgumentException("Predicted burn duration exceeds cap");
            double orbitalCap=.01*Math.Sqrt(minR*minR*minR/start.Mu);
            OrbitalState s=start;
            if(tf>0)s=Integrate(s,tf,Math.Min(step,orbitalCap),minR,maxR,nose,t=>F/(mass-mdot*t));
            if(tt>0)s=Integrate(s,tt,Math.Min(Math.Min(step,tau/8),orbitalCap),minR,maxR,nose,
                t=>(along-transition)*Math.Exp(-t/tau)/(tau*cosine));
            if(!new FiniteOrbitElements(s).Safe(minR,maxR))
                throw new ArgumentException("Predicted terminal orbit outside safe corridor");
            return s;
        }
        public static OrbitalState Forecast(OrbitalState initial,BurnSchedule s,BurnLimits limits,
            FiniteOrbitGoal goal,double step=.25)
        {
            goal.ValidateBody(initial);
            if(s.IgnitionUT<=initial.UT||s.EstimatedDuration>limits.MaxDuration||s.IgnitionUT>=s.NodeUT)
                throw new ArgumentException("Invalid finite-burn ignition");
            var ignition=Coast(initial,s.IgnitionUT,goal.MinRadius,goal.MaxRadius,Math.Min(2,step*8));
            return Burn(ignition,s.Target,s.Direction,s.InitialMass,s.FullThrust,s.Isp,s.MaxThrottle,
                limits,goal.MinRadius,goal.MaxRadius,1,step);
        }
    }

    public sealed class FiniteOrbitPlan
    {
        public FiniteOrbitGoal Goal;
        public BurnSchedule Original, Candidate;
        public OrbitalState BaselineEnd,CandidateEnd;
        public double BaselineError,CandidateError,IgnitionShift,RefinementDifference;
        public int Evaluations;
        public bool Improved;
    }
    public sealed class FiniteOrbitUpdate
    {
        public V3 OldTarget,Candidate;
        public OrbitalState BaselineEnd,CandidateEnd;
        public double BaselineError,CandidateError;
        public int Evaluations;
        public bool Improved;
    }

    // Small bounded Gauss-Newton shooting problem. Numerical Jacobian on
    // h/e residuals, damping and actual residual-decrease line search.
    // A 4-parameter burn cannot in general match all five orbit invariants.
    public static class FiniteOrbitTargeter
    {
        private sealed class Trial
        {
            public double[] X,Error;public OrbitalState End;public BurnSchedule Schedule;
            public double Norm{get{return FiniteOrbitModel.Norm(Error);}}
        }
        private static V3 Vec(double[] x){return new V3(x[0],x[1],x[2]);}
        private static double[] SolveLinear(double[,] a,double[] b)
        {
            int n=b.Length;var z=(double[,])a.Clone();var y=(double[])b.Clone();
            for(int j=0;j<n;j++)
            {
                int p=j;for(int k=j+1;k<n;k++)if(Math.Abs(z[k,j])>Math.Abs(z[p,j]))p=k;
                if(!(Math.Abs(z[p,j])>1e-14))return null;
                for(int k=j;k<n;k++){double q=z[p,k];z[p,k]=z[j,k];z[j,k]=q;}
                double t=y[p];y[p]=y[j];y[j]=t;
                for(int i=j+1;i<n;i++){double f=z[i,j]/z[j,j];for(int k=j;k<n;k++)z[i,k]-=f*z[j,k];y[i]-=f*y[j];}
            }
            var x=new double[n];
            for(int i=n-1;i>=0;i--){double v=y[i];for(int j=i+1;j<n;j++)v-=z[i,j]*x[j];x[i]=v/z[i,i];if(!NavMath.Finite(x[i]))return null;}
            return x;
        }
        private static Trial Try(Func<double[],Trial> evaluate,double[] x,ref int evaluations)
        {evaluations++;try{return evaluate(x);}catch(ArgumentException){return null;}}
        private static Trial Improve(Trial best,Func<double[],Trial> evaluate,Func<double[],double[]> project,
            int iterations,double minImprovement,ref int evaluations)
        {
            int n=best.X.Length;
            for(int iter=0;iter<iterations;iter++)
            {
                var J=new double[6,n];
                for(int j=0;j<n;j++)
                {
                    double eps=j==3?.05:.005;
                    var plus=(double[])best.X.Clone();plus[j]+=eps;
                    var minus=(double[])best.X.Clone();minus[j]-=eps;
                    // Unprojected perturbations; evaluator enforces physical
                    // bounds, line search projects the actual update.
                    Trial p=Try(evaluate,plus,ref evaluations),m=Try(evaluate,minus,ref evaluations);
                    for(int k=0;k<6;k++)J[k,j]=p!=null&&m!=null?(p.Error[k]-m.Error[k])/(2*eps):
                        p!=null?(p.Error[k]-best.Error[k])/eps:m!=null?(best.Error[k]-m.Error[k])/eps:0;
                }
                var A=new double[n,n];var rhs=new double[n];
                for(int i=0;i<n;i++)
                {
                    for(int k=0;k<6;k++)rhs[i]-=J[k,i]*best.Error[k];
                    for(int j=0;j<n;j++)for(int k=0;k<6;k++)A[i,j]+=J[k,i]*J[k,j];
                    A[i,i]+=1e-7+1e-5*A[i,i];
                }
                var dx=SolveLinear(A,rhs);if(dx==null)break;
                Trial chosen=null;
                for(int ls=0;ls<7;ls++)
                {
                    double f=Math.Pow(.5,ls);var x=(double[])best.X.Clone();
                    for(int j=0;j<n;j++)x[j]+=dx[j]*f;
                    x=project(x);
                    Trial t=Try(evaluate,x,ref evaluations);
                    if(t!=null&&t.Norm<best.Norm-1e-7){chosen=t;break;}
                }
                if(chosen==null)break;
                double change=best.Norm-chosen.Norm;best=chosen;
                if(change<minImprovement*.1||best.Norm<.0001)break;
            }
            return best;
        }
        private static V3 Clip(V3 v,double cap)
        {double n=Math.Sqrt(v.Norm2);return n>cap?v*(cap/n):v;}
        private static double[] Project(double[] x,double cap,double timeCap)
        {
            V3 d=Clip(Vec(x),cap);x[0]=d.X;x[1]=d.Y;x[2]=d.Z;
            if(x.Length>3)x[3]=Math.Max(-timeCap,Math.Min(timeCap,x[3]));return x;
        }
        public static FiniteOrbitPlan Plan(OrbitalState initial,BurnSchedule original,BurnLimits limits,
            FiniteOrbitGoal goal,FiniteOrbitSettings settings)
        {
            double cap=Math.Min(settings.PlanCorrection,settings.PlanFraction*original.DeltaV);
            double timeCap=Math.Min(settings.IgnitionShift,original.HalfDeltaVTime*.8);
            int n=timeCap>0?4:3,evals=0;
            Func<double[],Trial> evaluate=x=>
            {
                V3 d=Vec(x),target=original.Target+d;double offset=n==4?x[3]:0;
                if(Math.Sqrt(d.Norm2)>cap+1e-8||Math.Abs(offset)>timeCap+1e-8||
                    V3.AngleDeg(target,original.Target)>settings.PlanAngle)
                    throw new ArgumentException("Finite plan exceeds preflight correction budget");
                var s=new BurnSchedule(original.NodeUT,target,original.InitialMass,original.FullThrust,
                    original.Isp,original.MaxThrottle,limits.TaperSeconds,limits.AlongTolerance,offset);
                OrbitalState end=FiniteOrbitModel.Forecast(initial,s,limits,goal);
                return new Trial{X=x,End=end,Schedule=s,Error=goal.Residual(end)};
            };
            Trial baseline=Try(evaluate,new double[n],ref evals);
            if(baseline==null)throw new ArgumentException("Legacy burn forecast invalid for finite orbit targeting");
            Trial best=Improve(baseline,evaluate,x=>Project(x,cap,timeCap),9,settings.MinImprovement,ref evals);
            // Re-evaluate both at half burn step before selecting; numerical
            // integration agreement rather than a false precision claim.
            OrbitalState fine=FiniteOrbitModel.Forecast(initial,best.Schedule,limits,goal,.125);
            OrbitalState fineBase=FiniteOrbitModel.Forecast(initial,baseline.Schedule,limits,goal,.125);
            double fineError=goal.Error(fine),baseError=goal.Error(fineBase);
            double disagreement=FiniteOrbitModel.Norm(Difference(goal.Residual(fine),best.Error));
            bool improved=fineError+settings.MinImprovement<baseError;
            if(!improved){best=baseline;fine=fineBase;fineError=baseError;disagreement=FiniteOrbitModel.Norm(Difference(goal.Residual(fine),baseline.Error));}
            if(disagreement>Math.Max(.002,settings.SuccessError*.1))
                throw new ArgumentException("Finite burn prediction did not converge under step refinement");
            return new FiniteOrbitPlan{Goal=goal,Original=original,Candidate=best.Schedule,BaselineEnd=fineBase,CandidateEnd=fine,
                BaselineError=baseError,CandidateError=fineError,IgnitionShift=best.Schedule.IgnitionUT-original.IgnitionUT,
                Improved=improved,Evaluations=evals+2,RefinementDifference=disagreement};
        }
        private static double[] Difference(double[] a,double[] b)
        {var c=new double[a.Length];for(int i=0;i<a.Length;i++)c[i]=a[i]-b[i];return c;}

        // Replan at fixed current epoch. Start from today's measured state,
        // not from the original predicted trajectory. Candidate changes are
        // relative to the selected arming plan, with a per-update bound.
        public static FiniteOrbitUpdate Update(OrbitalState current,V3 delivered,V3 activeTarget,
            BurnSchedule schedule,BurnLimits limits,FiniteOrbitGoal goal,FiniteOrbitSettings settings,
            double mass,double coneDeg)
        {
            goal.ValidateBody(current);
            int evals=0;double cap=Math.Min(settings.OnlineCorrection,.05*schedule.DeltaV);
            V3 axis=schedule.Direction;
            Func<double[],Trial> evaluate=x=>
            {
                V3 incremental=Vec(x),target=activeTarget+incremental,rem=target-delivered;
                double along=V3.Dot(rem,axis),done=V3.Dot(delivered,axis);
                if(Math.Sqrt(incremental.Norm2)>settings.OnlineStep+1e-8||
                    Math.Sqrt((target-schedule.Target).Norm2)>cap+1e-8||
                    along<limits.AlongTolerance*2||
                    Math.Sqrt((rem-axis*along).Norm2)>limits.CrossFloor+limits.CrossFraction*Math.Max(0,done))
                    throw new ArgumentException("Online target outside correction/safety bounds");
                var end=FiniteOrbitModel.Burn(current,rem,axis,mass,schedule.FullThrust,schedule.Isp,
                    schedule.MaxThrottle,limits,goal.MinRadius,goal.MaxRadius,coneDeg);
                return new Trial{X=x,End=end,Error=goal.Residual(end)};
            };
            Trial baseline=Try(evaluate,new double[3],ref evals);
            if(baseline==null)throw new ArgumentException("Online baseline forecast outside bounds");
            Trial best=Improve(baseline,evaluate,x=>Project(x,settings.OnlineStep,0),4,settings.MinImprovement,ref evals);
            bool improved=best.Norm+settings.MinImprovement<baseline.Norm;
            if(!improved)best=baseline;
            return new FiniteOrbitUpdate{OldTarget=activeTarget,Candidate=activeTarget+Vec(best.X),
                BaselineEnd=baseline.End,CandidateEnd=best.End,BaselineError=baseline.Norm,CandidateError=best.Norm,
                Improved=improved,Evaluations=evals};
        }
    }
}
