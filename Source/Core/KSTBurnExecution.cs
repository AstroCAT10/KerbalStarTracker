using System;

namespace KerbalStarTracker.Core
{
    // SI: kg, N, m/s, seconds. Constant vacuum effective exhaust velocity,
    // linear throttle, no spool. Scheduling only: cutoff never uses time alone.
    public sealed class BurnSchedule
    {
        public const double G0=9.80665;
        public readonly double NodeUT,IgnitionUT,NominalDuration,EstimatedDuration,HalfDeltaVTime,InitialMass,FinalMass,FullThrust,Isp,MaxThrottle;
        public readonly V3 Target;
        public V3 Direction {get{return Target.Unit();}}
        public double DeltaV {get{return Math.Sqrt(Target.Norm2);}}
        public BurnSchedule(double nodeUT,V3 target,double massKg,double thrustN,double isp,double maxThrottle,double taperSeconds=0,double cutoffTolerance=0,double ignitionOffsetSeconds=0)
        {
            if(!NavMath.Finite(nodeUT)||!NavMath.Finite(target)||!NavMath.Finite(target.Norm2)||!(target.Norm2>0)||
                !NavMath.Finite(massKg)||!NavMath.Finite(thrustN)||!NavMath.Finite(isp)||
                !(massKg>0&&thrustN>0&&isp>0&&maxThrottle>0&&maxThrottle<=1)||
                !NavMath.Finite(ignitionOffsetSeconds)||Math.Abs(ignitionOffsetSeconds)>30)
                throw new ArgumentException("Invalid burn schedule inputs");
            NodeUT=nodeUT;Target=target;InitialMass=massKg;FullThrust=thrustN;Isp=isp;MaxThrottle=maxThrottle;
            double ve=G0*isp,mdot=thrustN*maxThrottle/ve,x=DeltaV/ve;
            FinalMass=massKg*Math.Exp(-x);
            NominalDuration=massKg*OneMinusExp(x)/mdot;
            EstimatedDuration=NominalDuration;
            HalfDeltaVTime=massKg*OneMinusExp(x*.5)/mdot;
            if(taperSeconds!=0||cutoffTolerance!=0)
            {
                if(!(taperSeconds>0&&NavMath.Finite(taperSeconds)&&cutoffTolerance>0&&cutoffTolerance<DeltaV*.5))
                    throw new ArgumentException("Burn target too small or invalid terminal taper");
                // The continuous terminal law is a=min(F*uMax/m, remaining/tau).
                // At delivered d, m=m0 exp(-d/ve). Locate the first switch.
                double end=DeltaV-cutoffTolerance,low=0,high=end;
                Func<double,double> f=d=>DeltaV-d-thrustN*maxThrottle/massKg*Math.Exp(d/ve)*taperSeconds;
                double transition;
                if(f(0)<=0)transition=0;
                else if(f(end)>=0)transition=end;
                else
                {
                    for(int i=0;i<60;i++){double mid=(low+high)*.5;if(f(mid)>0)low=mid;else high=mid;}
                    transition=(low+high)*.5;
                }
                double tTransition=massKg*OneMinusExp(transition/ve)/mdot;
                Func<double,double> timeTo=d=>d<=transition?massKg*OneMinusExp(d/ve)/mdot:
                    tTransition+taperSeconds*Math.Log((DeltaV-transition)/(DeltaV-d));
                EstimatedDuration=timeTo(end);
                HalfDeltaVTime=timeTo(DeltaV*.5);
            }
            IgnitionUT=nodeUT-HalfDeltaVTime+ignitionOffsetSeconds;
            if(!NavMath.Finite(NominalDuration)||!NavMath.Finite(EstimatedDuration)||!NavMath.Finite(IgnitionUT)||!(FinalMass>0&&NominalDuration>0&&IgnitionUT<NodeUT))
                throw new ArgumentException("Invalid calculated burn duration");
        }
        private static double OneMinusExp(double x)
        {return x<1e-5?x*(1-x*(.5-x/6)):1-Math.Exp(-x);}
    }

    public enum BurnPhase { Waiting, Burning, Settling, Complete, Aborted }

    public sealed class BurnLimits
    {
        public readonly double AlongTolerance,VectorTolerance,TaperSeconds,MaxAcceleration,MaxDuration,
            IgnitionTolerance,SettleSeconds,NoProgressSeconds,PositionTolerance,CoastAcceleration,CrossFloor,CrossFraction;
        public BurnLimits(double along,double vector,double taper,double maxAcceleration,double maxDuration,
            double ignitionTolerance,double settle,double noProgress,double positionTolerance,double coastAcceleration,
            double crossFloor,double crossFraction)
        {
            if(!(along>=.005&&along<=1&&vector>=along&&vector<=5&&taper>=.1&&taper<=5&&
                maxAcceleration>=.1&&maxAcceleration<=100&&maxDuration>=2&&maxDuration<=1200&&
                ignitionTolerance>=.02&&ignitionTolerance<=2&&settle>=.1&&settle<=5&&noProgress>=.5&&noProgress<=10&&
                positionTolerance>=.05&&positionTolerance<=25&&coastAcceleration>=.01&&coastAcceleration<=2&&
                crossFloor>=.01&&crossFloor<=5&&crossFraction>=0&&crossFraction<=.05))
                throw new ArgumentException("Invalid burn limits");
            AlongTolerance=along;VectorTolerance=vector;TaperSeconds=taper;MaxAcceleration=maxAcceleration;
            MaxDuration=maxDuration;IgnitionTolerance=ignitionTolerance;SettleSeconds=settle;NoProgressSeconds=noProgress;
            PositionTolerance=positionTolerance;CoastAcceleration=coastAcceleration;CrossFloor=crossFloor;CrossFraction=crossFraction;
        }
    }

    // Coherent orbital position/velocity samples, in fixed inertial galaxy axes.
    // ∫a_non-gravity dt = Δv_kinematic - ∫gravity dt. No attitude, engine
    // thrust, commanded throttle, or remaining stock-node vector enters this estimate.
    public sealed class BurnExecution
    {
        public readonly BurnSchedule Schedule;
        public readonly BurnLimits Limits;
        public BurnPhase Phase {get;private set;}
        public string Reason {get;private set;}
        public double Command {get;private set;}
        public double StartUT {get;private set;}
        public double CutoffUT {get;private set;}
        public double EndUT {get;private set;}
        public double LastUT {get{return previous.UT;}}
        public V3 Delivered {get;private set;}
        // Scalar integral of measured specific-force magnitude for mission accounting.
        public double DeliveredPathMS {get;private set;}
        public V3 Acceleration {get;private set;}
        // Engine telemetry is a separate scalar diagnostic, never cutoff feedback.
        public double EngineImpulse {get;private set;}
        // Schedule is immutable: ignition, frozen safety axis, and armed target.
        // CurrentTarget can be revised only within a fresh pending burning tick.
        public V3 CurrentTarget {get;private set;}
        public OrbitalState ObservedState {get{return previous;}}
        public double DeliveredAlong {get{return V3.Dot(Delivered,Schedule.Direction);}}
        public V3 Remaining {get{return CurrentTarget-Delivered;}}
        public double AlongRemaining {get{return V3.Dot(Remaining,Schedule.Direction);}}
        public double CrossError {get{return Math.Sqrt((Remaining-Schedule.Direction*AlongRemaining).Norm2);}}
        public double ResidualNorm {get{return Math.Sqrt(Remaining.Norm2);}}
        public double PositionResidual {get;private set;}
        private OrbitalState previous;
        private double previousMass,progressMark,lastProgressUT,quietSince;
        private bool observationPending,retargetedThisObservation;
        private double pendingDt,pendingMass,pendingThrust;
        public bool Committed {get{return Phase==BurnPhase.Burning||Phase==BurnPhase.Settling||Phase==BurnPhase.Complete;}}
        public bool Terminal {get{return Phase==BurnPhase.Complete||Phase==BurnPhase.Aborted;}}
        public BurnExecution(BurnSchedule schedule,BurnLimits limits,OrbitalState initial)
        {
            if(schedule==null||limits==null)throw new ArgumentException("Missing burn plan");
            initial.Validate(initial.UT);
            if(schedule.IgnitionUT<=initial.UT||schedule.EstimatedDuration>limits.MaxDuration||
                schedule.DeltaV<=limits.AlongTolerance||
                schedule.FullThrust*schedule.MaxThrottle/schedule.FinalMass>limits.MaxAcceleration)
                throw new ArgumentException("Burn too late, too long, too small, or acceleration exceeds cap");
            Schedule=schedule;CurrentTarget=schedule.Target;Limits=limits;previous=initial;previousMass=schedule.InitialMass;
            StartUT=CutoffUT=EndUT=double.NaN;quietSince=initial.UT;
            Phase=BurnPhase.Waiting;Reason="Waiting for ignition";
        }
        public void Abort(string reason)
        {
            Command=0;observationPending=false;
            if(Phase!=BurnPhase.Complete){Phase=BurnPhase.Aborted;Reason=reason;}
        }
        private void Fail(string reason){Abort(reason);}
        // Two-phase control tick. Observe the actual state first, then compute
        // the attitude reference from the SAME measured residual, then authorize
        // the throttle. Observe never increases Command or starts a burn.
        public bool Observe(OrbitalState now,double massKg,double actualThrustN)
        {
            if(Terminal)return false;
            try
            {
                if(observationPending)throw new ArgumentException("Unfinished burn control tick");
                now.Validate(now.UT);
                if(now.Body!=previous.Body||Math.Abs(now.Mu-previous.Mu)>previous.Mu*1e-9)
                    throw new ArgumentException("Orbital primary changed");
                if(!NavMath.Finite(massKg)||!(massKg>0)||!NavMath.Finite(actualThrustN)||actualThrustN<0)
                    throw new ArgumentException("Invalid propulsion telemetry");
                double dt=now.UT-previous.UT;
                if(dt< -1e-7||dt>.15)throw new ArgumentException("Burn navigation timing discontinuity");
                if(dt<=1e-7)return true; // same physics epoch: no extra dose or ignition
                V3 positionError=now.R-previous.R-(now.V+previous.V)*(.5*dt);
                PositionResidual=Math.Sqrt(positionError.Norm2);
                V3 dv=now.V-previous.V-(now.Gravity+previous.Gravity)*(.5*dt);
                Acceleration=dv*(1/dt);
                if(!NavMath.Finite(Acceleration)||!NavMath.Finite(PositionResidual)||
                    PositionResidual>Limits.PositionTolerance||
                    Math.Sqrt(Acceleration.Norm2)>Limits.MaxAcceleration*1.25+.5)
                    throw new ArgumentException("Translational navigation jump or excessive measured acceleration");
                // A staging/jettison or unexpected mass increase invalidates the plan.
                double expectedMaxLoss=Schedule.FullThrust/(Schedule.Isp*BurnSchedule.G0)*dt;
                double massSlack=Math.Max(.02,Schedule.InitialMass*.0001);
                if(massKg>previousMass+massSlack||previousMass-massKg>2*expectedMaxLoss+massSlack)
                    throw new ArgumentException("Unexpected vessel mass change");
                previous=now;previousMass=massKg;
                pendingDt=dt;pendingMass=massKg;pendingThrust=actualThrustN;
                observationPending=true;retargetedThisObservation=false;
                if(Phase==BurnPhase.Waiting)
                {
                    if(actualThrustN>Math.Max(1,Schedule.FullThrust*.001))
                        throw new ArgumentException("Unexpected thrust before ignition");
                    if(Math.Sqrt(Acceleration.Norm2)>Limits.CoastAcceleration)quietSince=now.UT;
                }
                else
                {
                    Delivered=Delivered+dv; // includes cutoff tail
                    DeliveredPathMS+=Math.Sqrt(dv.Norm2);
                    EngineImpulse+=actualThrustN*dt/massKg;
                    if(!NavMath.Finite(Delivered)||!NavMath.Finite(DeliveredPathMS)||!NavMath.Finite(EngineImpulse))
                        throw new ArgumentException("Invalid accumulated delta-v");
                    double along=DeliveredAlong;
                    if(along< -Limits.AlongTolerance)
                        throw new ArgumentException("Measured delta-v is opposite the planned direction");
                    // Preserve the original frozen-axis measured transverse envelope
                    // even if the outer orbital targeting loop revises its target.
                    double crossLimit=Limits.CrossFloor+Limits.CrossFraction*Math.Max(0,along);
                    if(CrossError>crossLimit||Math.Sqrt((Delivered-Schedule.Direction*along).Norm2)>crossLimit)
                        throw new ArgumentException("Excess transverse delta-v");
                }
                return true;
            }
            catch(ArgumentException e){Fail(e.Message);return false;}
        }

        // Outer targeting can NOT change ignition, axis, limits or state.
        // Accept only a bounded target change after a fresh observation and
        // before authorizing this epoch. No change at/near cutoff or after it.
        public bool TryRetarget(V3 next,double maxTotalCorrection,double maxStep,double minRemaining)
        {
            if(Phase!=BurnPhase.Burning||!observationPending||retargetedThisObservation||
                !NavMath.Finite(next)||!NavMath.Finite(next.Norm2)||
                !(maxTotalCorrection>0&&maxTotalCorrection<=2&&maxStep>0&&maxStep<=maxTotalCorrection&&
                minRemaining>Limits.AlongTolerance)||
                AlongRemaining<minRemaining)return false;
            V3 axis=Schedule.Direction,rem=next-Delivered;
            double along=V3.Dot(rem,axis);
            if(Math.Sqrt((next-Schedule.Target).Norm2)>maxTotalCorrection+1e-8||
                Math.Sqrt((next-CurrentTarget).Norm2)>maxStep+1e-8||
                along<minRemaining||
                Math.Sqrt((rem-axis*along).Norm2)>Limits.CrossFloor+Limits.CrossFraction*Math.Max(0,DeliveredAlong))
                return false;
            CurrentTarget=next;retargetedThisObservation=true;return true;
        }

        // Call only after navigation + attitude + rate + command checks.
        // A repeated physics epoch cannot integrate or ignite again.
        public void Authorize(bool ready,bool attitudeSafe)
        {
            if(Terminal)return;
            try
            {
                if(!observationPending)
                {
                    if(Committed&&!attitudeSafe)
                        throw new ArgumentException("Burn attitude/rate outside safety limits");
                    return;
                }
                observationPending=false;
                double ut=previous.UT,dt=pendingDt,massKg=pendingMass,actualThrustN=pendingThrust;
                if(Phase==BurnPhase.Waiting)
                {
                    if(ut<Schedule.IgnitionUT)return;
                    if(ut-Schedule.IgnitionUT>Limits.IgnitionTolerance||!ready||!attitudeSafe||
                        ut-quietSince<.5||Math.Abs(massKg-Schedule.InitialMass)>Schedule.InitialMass*.005)
                        throw new ArgumentException("Ignition missed or attitude/coast/mass not ready");
                    Phase=BurnPhase.Burning;StartUT=ut;lastProgressUT=ut;progressMark=0;Delivered=new V3();
                    Reason="Burning"; // baseline at last pre-thrust sample
                }
                else
                {
                    if(!attitudeSafe)throw new ArgumentException("Burn attitude/rate outside safety limits");
                }
                if(Phase==BurnPhase.Settling)
                {
                    Command=0;
                    if(ut-CutoffUT>=Limits.SettleSeconds)
                    {
                        EndUT=ut;
                        if(actualThrustN>Math.Max(1,Schedule.FullThrust*.001))
                            throw new ArgumentException("Engine thrust persists after cutoff");
                        if(ResidualNorm>Limits.VectorTolerance||Math.Abs(AlongRemaining)>Limits.VectorTolerance)
                            throw new ArgumentException("Cutoff residual exceeds tolerance");
                        Phase=BurnPhase.Complete;Reason="Burn complete (measured delta-v within tolerance)";
                    }
                    return;
                }
                if(ut-StartUT>Math.Min(Limits.MaxDuration,Schedule.EstimatedDuration*1.5+10))
                    throw new ArgumentException("Burn timeout");
                if(AlongRemaining<=Limits.AlongTolerance)
                {
                    Command=0;CutoffUT=ut;Phase=BurnPhase.Settling;Reason="Cutoff; measuring tail";return;
                }
                double deliveredAlong=DeliveredAlong;
                if(deliveredAlong-progressMark>=Math.Min(.005,Limits.AlongTolerance*.25))
                {lastProgressUT=ut;progressMark=deliveredAlong;}
                if(ut-lastProgressUT>Limits.NoProgressSeconds)
                    throw new ArgumentException("No measured forward delta-v progress");
                double aFull=Schedule.FullThrust/massKg;
                if(!NavMath.Finite(aFull)||aFull<=0)throw new ArgumentException("Invalid thrust/mass");
                // Frozen forward-axis taper rather than stock-node
                // residual. A conservative per-tick horizon also limits dosing.
                Command=Math.Max(0,Math.Min(Schedule.MaxThrottle,Math.Min(Limits.MaxAcceleration/aFull,
                    AlongRemaining/(aFull*Math.Max(Limits.TaperSeconds,2*dt)))));
            }
            catch(ArgumentException e){Fail(e.Message);}
        }

        // Legacy single-call API, equivalent to the split transaction.
        public void Step(OrbitalState now,double massKg,double actualThrustN,bool ready,bool attitudeSafe)
        {
            if(Observe(now,massKg,actualThrustN))Authorize(ready,attitudeSafe);
        }
    }
}
