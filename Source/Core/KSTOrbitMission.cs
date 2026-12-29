using System;

namespace KerbalStarTracker.Core
{
    // Pure sequencing/budget policy. No KSP, Unity, throttle or attitude calls.
    public enum OrbitMissionPhase { Planning, Coasting, Returning, Reacquiring, Arming, Executing, Complete, Suspended, Aborted }

    public sealed class OrbitMission
    {
        public readonly AutoOrbitGoal Goal;
        public readonly double StartUT,DeadlineUT,MaxDV,MaxPropellant;
        public readonly int MaxLegs,MaxPlans;
        public OrbitMissionPhase Phase {get;private set;}
        public string Reason {get;private set;}
        public int Plans {get;private set;}
        public int LegsStarted {get;private set;}
        public int LegsVerified {get;private set;}
        public double UsedDV {get;private set;}
        public double UsedPropellant {get;private set;}
        public double LiveDV {get;private set;}
        public double LivePropellant {get;private set;}
        public double RemainingDV {get{return Math.Max(0,MaxDV-UsedDV-LiveDV);}}
        public double RemainingPropellant {get{return Math.Max(0,MaxPropellant-UsedPropellant-LivePropellant);}}
        public bool GoalAchieved {get;private set;}
        public bool AccountingValid {get;private set;}
        public bool Active {get{return Phase!=OrbitMissionPhase.Complete&&Phase!=OrbitMissionPhase.Suspended&&Phase!=OrbitMissionPhase.Aborted;}}
        public bool LegOpen {get;private set;}
        public AutoOrbitPlan Plan {get;private set;}
        public double WakeUT {get;private set;}
        public double NextNodeUT {get{return Plan==null||Plan.Legs.Length==0?double.NaN:Plan.Legs[0].NodeUT;}}
        public double NextIgnitionUT {get{return Plan==null||Plan.Legs.Length==0?double.NaN:Plan.Legs[0].Schedule.IgnitionUT;}}
        public OrbitMission(AutoOrbitGoal goal,double start,double duration,double maxDV,double maxPropellant,int maxLegs,int maxPlans)
        {
            if(goal==null||!NavMath.Finite(start)||!(duration>=60&&duration<=2592000&&maxDV>0&&maxDV<=20000&&
                maxPropellant>0&&maxPropellant<=1e8&&maxLegs>=1&&maxLegs<=20&&maxPlans>=maxLegs&&maxPlans<=100))
                throw new ArgumentException("Invalid mission limits");
            Goal=goal;StartUT=start;DeadlineUT=start+duration;MaxDV=maxDV;MaxPropellant=maxPropellant;
            MaxLegs=maxLegs;MaxPlans=maxPlans;AccountingValid=true;WakeUT=double.NaN;
            Set(OrbitMissionPhase.Planning,"Mission authorized");
        }
        private void Set(OrbitMissionPhase phase,string reason){Phase=phase;Reason=reason;}
        private void Require(OrbitMissionPhase phase)
        {if(Phase!=phase)throw new ArgumentException("Mission sequence mismatch: "+Phase+" != "+phase);}
        public void CheckTime(double now)
        {if(!NavMath.Finite(now)||now<StartUT-1e-6||now>DeadlineUT)throw new ArgumentException("Mission elapsed time limit / UT reversal");}
        public void CheckBudget(double dv,double kg)
        {
            if(!AccountingValid||!(dv>=0&&kg>=0&&dv<=RemainingDV+1e-8&&kg<=RemainingPropellant+1e-8))
                throw new ArgumentException("Mission cumulative delta-v / propellant budget exhausted");
        }
        public void AcceptPlan(AutoOrbitPlan plan,OrbitalState measured,double wakeUT,double reservedDV,double reservedKg)
        {
            Require(OrbitMissionPhase.Planning);CheckTime(measured.UT);
            if(plan==null||Plans>=MaxPlans)throw new ArgumentException("Mission replan limit");
            if(!Goal.Met(plan.Final))throw new ArgumentException("Plan does not satisfy frozen mission goal");
            Plans++;Plan=plan;WakeUT=wakeUT;
            if(plan.Legs.Length==0)
            {
                if(!Goal.Met(measured))throw new ArgumentException("Empty plan without measured goal");
                GoalAchieved=true;Set(OrbitMissionPhase.Complete,"Measured final orbit met");return;
            }
            if(LegsStarted+plan.Legs.Length>MaxLegs||plan.EndUT>DeadlineUT)
                throw new ArgumentException("Mission leg count / elapsed time limit");
            CheckBudget(reservedDV,reservedKg);
            if(!NavMath.Finite(wakeUT)||wakeUT>plan.Legs[0].Schedule.IgnitionUT)
                throw new ArgumentException("Invalid mission wake epoch");
            Set(OrbitMissionPhase.Arming,"Plan ready");
        }
        public void Coast()
        {Require(OrbitMissionPhase.Arming);Set(OrbitMissionPhase.Coasting,"Unpowered coast");}
        public void ReturnToPhysics()
        {Require(OrbitMissionPhase.Coasting);Set(OrbitMissionPhase.Returning,"Returning to 1x physics");}
        public void Reacquire(string reason)
        {Require(OrbitMissionPhase.Returning);Set(OrbitMissionPhase.Reacquiring,reason);}
        public void Replan()
        {Require(OrbitMissionPhase.Reacquiring);Set(OrbitMissionPhase.Planning,"Replan from measured orbit");}
        public void BeginLeg(double reservedDV,double reservedKg)
        {
            Require(OrbitMissionPhase.Arming);
            if(LegOpen||LegsStarted>=MaxLegs)throw new ArgumentException("Mission leg limit");
            CheckBudget(reservedDV,reservedKg);LegsStarted++;LegOpen=true;LiveDV=LivePropellant=0;
            Set(OrbitMissionPhase.Executing,"Burn executor owns this leg");
        }
        public void ObserveLeg(double pathDV,double propellant)
        {
            if(!LegOpen)throw new ArgumentException("No open mission leg");
            if(!(NavMath.Finite(pathDV)&&pathDV>=LiveDV-1e-7&&NavMath.Finite(propellant)&&propellant>=0))
            {AccountingValid=false;throw new ArgumentException("Invalid mission burn accounting");}
            LiveDV=Math.Max(LiveDV,pathDV);LivePropellant=Math.Max(LivePropellant,propellant);
        }
        // Must run exactly once, AFTER throttle has been zeroed. Never arm here.
        public void FinishLeg(bool verified,bool met,bool accountingValid,string reason)
        {
            if(!LegOpen)return; // duplicate terminal callbacks cannot charge twice
            UsedDV+=LiveDV;UsedPropellant+=LivePropellant;LiveDV=LivePropellant=0;LegOpen=false;
            AccountingValid=AccountingValid&&accountingValid;
            if(verified)LegsVerified++;
            GoalAchieved=verified&&met;
            if(!verified||!AccountingValid||UsedDV>MaxDV||UsedPropellant>MaxPropellant)
            {Set(OrbitMissionPhase.Aborted,!verified?reason:!AccountingValid?"Leg accounting invalid":"Mission cumulative budget exceeded");return;}
            Set(GoalAchieved?OrbitMissionPhase.Complete:OrbitMissionPhase.Reacquiring,
                GoalAchieved?"Verified final mission orbit":"Leg verified; fresh navigation before replanning");
        }
        public void Suspend(string reason)
        {
            if(LegOpen)throw new ArgumentException("Open leg must be stopped first");
            if(Active)Set(OrbitMissionPhase.Suspended,reason);
        }
        public void Resume()
        {Require(OrbitMissionPhase.Suspended);if(!AccountingValid)throw new ArgumentException("Mission accounting invalid");
            Set(OrbitMissionPhase.Reacquiring,"Explicit resume; require fresh optical fixes");}
        public void Abort(string reason)
        {if(LegOpen)throw new ArgumentException("Open leg must be stopped first");if(Phase!=OrbitMissionPhase.Complete)Set(OrbitMissionPhase.Aborted,reason);}
    }

    // Real-time warp command selection; limit to high/rails rates supplied by KSP.
    public static class MissionWarpPolicy
    {
        // Leave at least five seconds of nominal wall-time to the wake boundary.
        // 1x is returned for the final approach. Never schedule an ignition here.
        public static int RateIndex(float[] rates,double maxRate,double remaining)
        {
            if(rates==null||rates.Length==0||!NavMath.Finite(remaining)||!(maxRate>=1&&maxRate<=100))
                throw new ArgumentException("Invalid warp policy");
            int best=0;
            for(int j=1;j<rates.Length;j++)
                if(rates[j]>=1&&rates[j]<=maxRate&&remaining>=5*rates[j]&&rates[j]>rates[best])best=j;
            return best;
        }
    }

    // Require consecutive valid navigation and distinct accepted optical acquisition epochs.
    public sealed class MissionNavigationGate
    {
        public readonly double AfterUT,Timeout,Stable,MaxOpticalAge;
        public readonly int FixCount;
        public int Fixes {get;private set;}
        private double lastOptical=double.NaN,stableSince=double.NaN,lastUT=double.NaN;
        private int session,epoch,reset;
        public MissionNavigationGate(double after,double timeout,double stable,double maxAge,int fixes)
        {
            if(!NavMath.Finite(after)||!(timeout>=5&&timeout<=600&&stable>=.25&&stable<=30&&stable<timeout&&
                maxAge>=.25&&maxAge<=30&&fixes>=1&&fixes<=10))throw new ArgumentException("Invalid mission reacquisition settings");
            AfterUT=after;Timeout=timeout;Stable=stable;MaxOpticalAge=maxAge;FixCount=fixes;
        }
        public bool Expired(double now){return now-AfterUT>Timeout;}
        public void Reset(){Fixes=0;lastOptical=stableSince=lastUT=double.NaN;}
        public bool Observe(double ut,double opticalUT,int computerSession,int sensorEpoch,int resetSerial,bool valid)
        {
            if(!valid||!NavMath.Finite(ut)||!NavMath.Finite(opticalUT)||opticalUT<=AfterUT||
                opticalUT>ut+1e-6||ut-opticalUT>MaxOpticalAge||Expired(ut))
            {Reset();return false;}
            if(NavMath.Finite(lastUT)&&(ut<lastUT-1e-6||ut-lastUT>.25||
                session!=computerSession||epoch!=sensorEpoch||reset!=resetSerial||opticalUT<lastOptical-1e-6))Reset();
            if(!NavMath.Finite(stableSince)){stableSince=ut;session=computerSession;epoch=sensorEpoch;reset=resetSerial;}
            if(!NavMath.Finite(lastOptical)||opticalUT>lastOptical+1e-6){Fixes++;lastOptical=opticalUT;}
            lastUT=ut;return Fixes>=FixCount&&ut-stableSince>=Stable;
        }
    }
}
