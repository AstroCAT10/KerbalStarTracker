using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    // Bound two-body motion in numerical galaxy axes; no KSP or Unity dependencies.
    public sealed class AutoKeplerOrbit
    {
        public readonly OrbitalState Initial;
        public readonly FiniteOrbitElements Elements;
        public readonly V3 P,Q,N;
        public readonly double Ecc,Period;
        private readonly double a,n,m0;
        public AutoKeplerOrbit(OrbitalState s)
        {
            Initial=s;Elements=new FiniteOrbitElements(s);
            if(!NavMath.Finite(Elements.Apoapsis))throw new ArgumentException("Bound orbit required");
            a=Elements.SemiMajor;Ecc=Math.Sqrt(Elements.E.Norm2);
            N=Elements.H.Unit();P=Ecc>1e-12?Elements.E.Unit():s.R.Unit();Q=V3.Cross(N,P).Unit();
            n=Math.Sqrt(s.Mu/a/a/a);Period=2*Math.PI/n;
            if(!(NavMath.Finite(Period)&&Period>0))throw new ArgumentException("Invalid orbital period");
            m0=Mean(s.R);
        }
        private static double Wrap(double x)
        {double p=2*Math.PI;return x-p*Math.Floor(x/p);}
        private double Mean(V3 r)
        {
            double f=Math.Atan2(V3.Dot(r,Q),V3.Dot(r,P));
            double e=Math.Atan2(Math.Sqrt(1-Ecc*Ecc)*Math.Sin(f),Ecc+Math.Cos(f));
            return e-Ecc*Math.Sin(e);
        }
        public OrbitalState At(double ut)
        {
            if(!NavMath.Finite(ut)||ut<Initial.UT-1e-7)throw new ArgumentException("Invalid coast epoch");
            double m=Wrap(m0+n*(ut-Initial.UT)+Math.PI)-Math.PI,lo=-Math.PI,hi=Math.PI;
            for(int j=0;j<60;j++){double mid=(lo+hi)*.5;if(mid-Ecc*Math.Sin(mid)<m)lo=mid;else hi=mid;}
            double e=(lo+hi)*.5,c=Math.Cos(e),s=Math.Sin(e),b=Math.Sqrt(1-Ecc*Ecc);
            V3 r=P*(a*(c-Ecc))+Q*(a*b*s);
            V3 v=(P*(-s)+Q*(b*c))*(a*n/(1-Ecc*c));
            return new OrbitalState(ut,r,v,Initial.Mu,Initial.Body);
        }
        public double EventAt(V3 direction,double earliest)
        {
            if(!NavMath.Finite(earliest)||earliest<Initial.UT)throw new ArgumentException("Invalid event epoch");
            double t=Initial.UT+Wrap(Mean(direction)-m0)/n;
            if(t<earliest)t+=Math.Ceiling((earliest-t)/Period)*Period;
            if(t<earliest)t+=Period;
            return t;
        }
    }

    public sealed class AutoOrbitGoal
    {
        public readonly double Pe,Ap,Inclination,RadiusTolerance,InclinationTolerance,MinR,MaxR,Mu;
        public readonly V3 Pole;
        public readonly string Body;
        public AutoOrbitGoal(OrbitalState initial,double pe,double ap,double inclination,V3 pole,
            double radiusTolerance,double inclinationTolerance,double minR,double maxR)
        {
            if(!(NavMath.Finite(minR)&&NavMath.Finite(maxR)&&minR>1&&maxR>minR&&
                pe>=minR&&ap>=pe&&ap<=maxR&&inclination>=0&&inclination<=180&&
                radiusTolerance>=1&&radiusTolerance<=10000&&inclinationTolerance>=.0001&&inclinationTolerance<=2))
                throw new ArgumentException("Invalid target radii, inclination or tolerances");
            if(!NavMath.Finite(pole)||!(pole.Norm2>.5))throw new ArgumentException("Invalid inclination reference");
            Pe=pe;Ap=ap;Inclination=inclination;Pole=pole.Unit();RadiusTolerance=radiusTolerance;
            InclinationTolerance=inclinationTolerance;MinR=minR;MaxR=maxR;Body=initial.Body;Mu=initial.Mu;
        }
        public double Incl(FiniteOrbitElements e){return V3.AngleDeg(e.H,Pole);}
        public bool ShapeMet(FiniteOrbitElements e)
        {return e.Safe(MinR,MaxR)&&Math.Abs(e.Periapsis-Pe)<=RadiusTolerance&&Math.Abs(e.Apoapsis-Ap)<=RadiusTolerance;}
        public bool Met(OrbitalState s)
        {var e=Elements(s);return ShapeMet(e)&&Math.Abs(Incl(e)-Inclination)<=InclinationTolerance;}
        public FiniteOrbitElements Elements(OrbitalState s)
        {
            if(s.Body!=Body||Math.Abs(s.Mu-Mu)>Mu*1e-9)throw new ArgumentException("Autonomous target primary changed");
            return new FiniteOrbitElements(s);
        }
    }

    public sealed class AutoOrbitSettings
    {
        public readonly double Lead,Horizon,MaxDV,MinDV,Mass,Thrust,Isp,Throttle;
        public readonly BurnLimits Limits;
        public AutoOrbitSettings(double lead,double horizon,double maxDV,double minDV,double mass,
            double thrust,double isp,double throttle,BurnLimits limits)
        {
            if(limits==null||!(lead>=1&&lead<=3600&&horizon>=lead&&horizon<=2592000&&
                maxDV>0&&maxDV<=20000&&minDV>2*limits.AlongTolerance&&minDV<=10&&
                NavMath.Finite(mass)&&mass>0&&NavMath.Finite(thrust)&&thrust>0&&
                NavMath.Finite(isp)&&isp>0&&throttle>0&&throttle<=1))
                throw new ArgumentException("Invalid autonomous planning constraints");
            Lead=lead;Horizon=horizon;MaxDV=maxDV;MinDV=minDV;Mass=mass;Thrust=thrust;Isp=isp;Throttle=throttle;Limits=limits;
        }
    }

    public sealed class AutoOrbitLeg
    {
        public readonly string Kind;
        public readonly OrbitalState Before,After;
        public readonly BurnSchedule Schedule;
        public double NodeUT {get{return Schedule.NodeUT;}}
        public V3 DeltaV {get{return Schedule.Target;}}
        internal AutoOrbitLeg(string kind,OrbitalState before,OrbitalState after,BurnSchedule schedule)
        {Kind=kind;Before=before;After=after;Schedule=schedule;}
    }

    public sealed class AutoOrbitPlan
    {
        public readonly string Family;
        public readonly AutoOrbitLeg[] Legs;
        public readonly double TotalDV,PropellantKg,EndUT;
        public readonly OrbitalState Final;
        public readonly int ValidCandidates;
        internal AutoOrbitPlan(string family,AutoOrbitLeg[] legs,double dv,double propellant,double end,OrbitalState final,int candidates)
        {Family=family;Legs=legs;TotalDV=dv;PropellantKg=propellant;EndUT=end;Final=final;ValidCandidates=candidates;}
    }

    public static class KSTAutonomousOrbitPlanner
    {
        private sealed class Route
        {
            public OrbitalState State;
            public double Ready,Mass,DV,End;
            public readonly List<AutoOrbitLeg> Legs=new List<AutoOrbitLeg>();
            public readonly AutoOrbitGoal Goal;
            public readonly AutoOrbitSettings Cfg;
            private readonly double deadline;
            public Route(OrbitalState initial,AutoOrbitGoal goal,AutoOrbitSettings cfg)
            {State=initial;Goal=goal;Cfg=cfg;Mass=cfg.Mass;Ready=initial.UT+cfg.Lead;End=initial.UT;deadline=initial.UT+cfg.Horizon;}
            // Fixed direction for apsides and nodes; a circular first shape burn is free in phase.
            private void Add(string kind,V3 direction,bool freePhase,Func<OrbitalState,V3> velocity)
            {
                var orbit=new AutoKeplerOrbit(State);
                double earliest=Ready;
                for(int attempt=0;attempt<6;attempt++)
                {
                    double ut=freePhase?earliest:orbit.EventAt(direction,earliest);
                    if(ut>deadline)throw new ArgumentException("Planning horizon exceeded");
                    var before=orbit.At(ut);V3 target=velocity(before),dv=target-before.V;
                    double mag=Math.Sqrt(dv.Norm2);
                    if(!(mag>=Cfg.MinDV))throw new ArgumentException("Required trim below minimum executable delta-v");
                    if(DV+mag>Cfg.MaxDV)throw new ArgumentException("Total nominal delta-v cap exceeded");
                    var schedule=new BurnSchedule(ut,dv,Mass,Cfg.Thrust,Cfg.Isp,Cfg.Throttle,Cfg.Limits.TaperSeconds,Cfg.Limits.AlongTolerance);
                    if(schedule.EstimatedDuration>Cfg.Limits.MaxDuration||
                        Cfg.Thrust*Cfg.Throttle/schedule.FinalMass>Cfg.Limits.MaxAcceleration)
                        throw new ArgumentException("Nominal burn duration/acceleration exceeds executor limits");
                    if(schedule.IgnitionUT<Ready){earliest=Ready+schedule.HalfDeltaVTime+.1;continue;}
                    var after=new OrbitalState(ut,before.R,target,before.Mu,before.Body);
                    if(!Goal.Elements(after).Safe(Goal.MinR,Goal.MaxR))throw new ArgumentException("Unsafe intermediate orbit");
                    End=schedule.IgnitionUT+schedule.EstimatedDuration+Cfg.Limits.SettleSeconds;
                    if(End>deadline)throw new ArgumentException("Planning horizon exceeded");
                    Legs.Add(new AutoOrbitLeg(kind,before,after,schedule));
                    DV+=mag;Mass=schedule.FinalMass;State=after;Ready=End+Cfg.Lead;return;
                }
                throw new ArgumentException("Could not schedule ignition with required lead");
            }
            private void Apsis(bool atPe,double opposite)
            {
                var orbit=new AutoKeplerOrbit(State);
                Add("APSIS_CHANGE",orbit.P*(atPe?1:-1),orbit.Ecc<1e-10,
                    s=>{
                        double r=Math.Sqrt(s.R.Norm2),a=(r+opposite)*.5;
                        return V3.Cross(orbit.N,s.R.Unit()).Unit()*Math.Sqrt(s.Mu*(2/r-1/a));
                    });
            }
            public void Shape(bool firstAtPe,bool firstToPe)
            {
                var e=Goal.Elements(State);
                if(Goal.ShapeMet(e))return;
                double b=firstToPe?Goal.Pe:Goal.Ap,c=firstToPe?Goal.Ap:Goal.Pe;
                double opposite=firstAtPe?e.Apoapsis:e.Periapsis;
                if(Math.Abs(opposite-b)>Goal.RadiusTolerance)Apsis(firstAtPe,b);
                e=Goal.Elements(State);
                if(Goal.ShapeMet(e))return;
                bool atPe=Math.Abs(e.Periapsis-b)<=Math.Abs(e.Apoapsis-b);
                if(Math.Abs((atPe?e.Periapsis:e.Apoapsis)-b)>Goal.RadiusTolerance)
                    throw new ArgumentException("Transfer did not reach selected target apsis");
                Apsis(atPe,c);
            }
            public void Plane(bool oppositeNode)
            {
                var orbit=new AutoKeplerOrbit(State);
                if(Math.Abs(Goal.Incl(orbit.Elements)-Goal.Inclination)<=Goal.InclinationTolerance)return;
                V3 line=V3.Cross(Goal.Pole,orbit.N);
                bool equatorial=line.Norm2<1e-20;
                line=equatorial?orbit.P:line.Unit();
                double i=Goal.Inclination*NavMath.RadPerDeg;
                V3 desired=(Goal.Pole*Math.Cos(i)+V3.Cross(line,Goal.Pole).Unit()*Math.Sin(i)).Unit();
                Add("PLANE_CHANGE",line*(oppositeNode?-1:1),false,s=>{
                    V3 radial=s.R.Unit();
                    if(Math.Abs(V3.Dot(desired,radial))>1e-8)throw new ArgumentException("Invalid plane-change node geometry");
                    double vr=V3.Dot(s.V,radial),vt=Math.Sqrt(V3.Cross(s.R,s.V).Norm2/s.R.Norm2);
                    return radial*vr+V3.Cross(desired,radial).Unit()*vt;
                });
            }
        }
        public static AutoOrbitPlan Plan(OrbitalState initial,AutoOrbitGoal goal,AutoOrbitSettings cfg)
        {
            if(goal==null||cfg==null||!goal.Elements(initial).Safe(goal.MinR,goal.MaxR))
                throw new ArgumentException("Initial orbit must be safe, bound and outside atmosphere");
            if(goal.Met(initial))return new AutoOrbitPlan("ALREADY_MET",new AutoOrbitLeg[0],0,0,initial.UT,initial,1);
            Route best=null;string family="",lastFailure="";int valid=0;
            for(int apsis=0;apsis<2;apsis++)for(int endpoint=0;endpoint<2;endpoint++)
            for(int order=0;order<2;order++)for(int node=0;node<2;node++)
            {
                var route=new Route(initial,goal,cfg);
                try
                {
                    if(order==0)route.Plane(node!=0);
                    route.Shape(apsis==0,endpoint==0);
                    if(order==1)route.Plane(node!=0);
                    if(!goal.Met(route.State))throw new ArgumentException("Terminal target mismatch");
                    valid++;
                    if(best==null||route.DV<best.DV-1e-6||
                        (Math.Abs(route.DV-best.DV)<=1e-6&&(route.Legs.Count<best.Legs.Count||
                        (route.Legs.Count==best.Legs.Count&&route.End<best.End))))
                    {best=route;family=(order==0?"PLANE_FIRST":"SHAPE_FIRST")+" / "+(apsis==0?"PE":"AP")+" -> "+(endpoint==0?"PE":"AP");}
                }
                catch(ArgumentException ex){lastFailure=ex.Message;}
            }
            if(best==null)throw new ArgumentException("No feasible impulsive route: "+lastFailure+" (try smaller steps, different throttle or wider horizon)");
            return new AutoOrbitPlan(family,best.Legs.ToArray(),best.DV,cfg.Mass-best.Mass,best.End,best.State,valid);
        }
    }
}
