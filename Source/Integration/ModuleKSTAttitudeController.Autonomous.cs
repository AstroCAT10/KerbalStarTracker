using System;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField(guiActive=true,isPersistant=true,guiName="Auto target apsides")]
        [UI_Toggle(enabledText="Target",disabledText="Preserve")]
        public bool autoUseApsisTarget=true;
        [KSPField(guiActive=true,isPersistant=true,guiName="Auto target Pe altitude (km)")]
        [UI_FloatRange(minValue=0,maxValue=20000,stepIncrement=1)]
        public float autoTargetPe_km=150;
        [KSPField(guiActive=true,isPersistant=true,guiName="Auto target Ap altitude (km)")]
        [UI_FloatRange(minValue=0,maxValue=20000,stepIncrement=1)]
        public float autoTargetAp_km=150;
        [KSPField(guiActive=true,isPersistant=true,guiName="Auto target inclination")]
        [UI_Toggle(enabledText="Target",disabledText="Preserve")]
        public bool autoUseInclination=false;
        [KSPField(guiActive=true,isPersistant=true,guiName="Auto target inclination (deg)")]
        [UI_FloatRange(minValue=0,maxValue=180,stepIncrement=.1f)]
        public float autoTargetInclination_deg=0;
        [KSPField] public float autoApsisTolerance_m=50;
        [KSPField] public float autoInclinationTolerance_deg=.01f;
        [KSPField] public float autoPlanHorizon_s=172800;
        [KSPField] public float autoPlanMaxDV_m_s=1000;
        [KSPField] public float autoExtraLead_s=20;
        [KSPField(guiActive=true,guiName="Autonomous orbit plan")] public string autoStatus="Disarmed";
        [KSPField(guiActive=true,guiName="Auto legs / total nominal DV (m/s)")] public string autoPlanDisplay="--";
        [KSPField(guiActive=true,guiName="Auto next leg / ETA (s) / DV (m/s)")] public string autoNextDisplay="--";
        [KSPField(guiActive=true,guiName="Auto final Pe / Ap (km) / inc (deg)")] public string autoTargetDisplay="--";
        [KSPField(guiActive=true,guiName="Auto actual Pe / Ap (km) / inc (deg)")] public string autoActualDisplay="--";
        [KSPField(guiActive=true,guiName="Auto final goal verification")] public string autoOutcomeDisplay="--";

        private sealed class AutoSession
        {
            public AutoOrbitPlan Plan;
            public AutoOrbitGoal Goal;
            public KspAutonomousManeuverSource Source;
            public double Radius,PlanningLead;
            public string Status="ARMED";
            public FiniteOrbitElements Measured;
            public bool MeasuredValid,LegVerified,GoalAchieved;
        }
        private AutoSession autonomousOrbit;

        private static void RequireNoStockNodes(Vessel craft)
        {
            if(craft.patchedConicSolver!=null&&craft.patchedConicSolver.maneuverNodes!=null&&
                craft.patchedConicSolver.maneuverNodes.Count!=0)
                throw new ArgumentException("Remove stock maneuver nodes before autonomous planning");
        }

        // Frozen internal impulse/epoch, not a stock node or a stock remaining vector.
        private sealed class KspAutonomousManeuverSource : IBurnManeuverSource
        {
            private readonly Vessel craft;
            private readonly CelestialBody primary;
            private readonly AutoOrbitLeg leg;
            private readonly Func<bool> settingsUnchanged;
            public KspAutonomousManeuverSource(Vessel craft,AutoOrbitLeg leg,Func<bool> unchanged)
            {this.craft=craft;primary=craft.mainBody;this.leg=leg;settingsUnchanged=unchanged;}
            private void Check(double ut)
            {
                if(!HighLogic.LoadedSceneIsFlight||craft==null||craft!=FlightGlobals.ActiveVessel||
                    !craft.loaded||craft.packed||craft.LandedOrSplashed||craft.mainBody!=primary||
                    craft.orbit==null||craft.orbit.referenceBody!=primary||GalaxyCubeControl.Instance==null||
                    !NavMath.Finite(ut)||!NavMath.Finite(Planetarium.GetUniversalTime())||
                    Math.Abs(Planetarium.GetUniversalTime()-ut)>1e-6||!NavMath.Finite(craft.altitude)||
                    craft.altitude<0||(primary.atmosphere&&craft.altitude<primary.atmosphereDepth))
                    throw new ArgumentException("Autonomous maneuver context changed");
                RequireNoStockNodes(craft);
                if(!settingsUnchanged())throw new ArgumentException("Autonomous target/settings edited while armed");
            }
            public ManeuverNodeState Read(double ut)
            {
                Check(ut);
                // No stock-local axes for an internal command. Both fields are
                // the same frozen galaxy vector (AutoActive identifies these rows).
                return new ManeuverNodeState(ut,leg.NodeUT,leg.DeltaV,leg.DeltaV,primary.bodyName);
            }
            public void CheckCommitted(double ut,double plannedUT,double tolerance)
            {Check(ut);if(Math.Abs(plannedUT-leg.NodeUT)>tolerance)throw new ArgumentException("Autonomous epoch mismatch");}
        }

        private AutoSession BuildAutonomous(ControlNavigation n,ControlSettings cfg,AutoOrbitGoal frozen=null,
            double dvCap=double.PositiveInfinity,double horizonCap=double.PositiveInfinity)
        {
            RequireNoStockNodes(vessel);
            if(!ThrottleZero())throw new ArgumentException("Set manual throttle to zero");
            BurnLimits limits=CreateBurnLimits();
            var engine=new KspEngineSource(vessel,burnMountTolerance_deg);
            var initial=new KspOrbitSource(vessel).Read(n.UT);
            var body=vessel.mainBody;
            double minR=body.Radius+(body.atmosphere?body.atmosphereDepth:0)+finiteOrbitMinClearance_m;
            double maxR=double.IsPositiveInfinity(body.sphereOfInfluence)?1e15:.98*body.sphereOfInfluence;
            CreateFiniteOrbitSettings(); // same clearance and correction limits as executor
            // KSP Orbit is Z-up; the established xzy swap reverses handedness.
            // Numeric r cross v for stock zero inclination is therefore -Y
            // in the WORLD basis, then rotate into catalog galaxy axes.
            Q4 wg=ConvertOrbitQuaternion(GalaxyCubeControl.Instance.transform.rotation).Inverse();
            V3 pole=wg.Rotate(new V3(0,-1,0)).Unit();
            var e=new FiniteOrbitElements(initial);
            double inc=V3.AngleDeg(e.H,pole);
            // Fail closed on frame/sign mismatch rather than silently adopting stock inclination.
            if(!NavMath.Finite(vessel.orbit.inclination)||Math.Abs(inc-vessel.orbit.inclination)>.05)
                throw new ArgumentException("Inclination frame check failed (computed "+inc.ToString("F3",IC)+
                    " deg vs stock "+vessel.orbit.inclination.ToString("F3",IC)+" deg)");
            bool shape=autoUseApsisTarget,plane=autoUseInclination;
            float pe=autoTargetPe_km,ap=autoTargetAp_km,i=autoTargetInclination_deg;
            float rt=autoApsisTolerance_m,it=autoInclinationTolerance_deg;
            var goal=frozen??new AutoOrbitGoal(initial,shape?body.Radius+1000.0*pe:e.Periapsis,
                shape?body.Radius+1000.0*ap:e.Apoapsis,plane?i:inc,pole,rt,it,minR,maxR);
            if(frozen!=null&&(V3.AngleDeg(frozen.Pole,pole)>.05||frozen.Body!=initial.Body||Math.Abs(frozen.Mu-initial.Mu)>frozen.Mu*1e-9))
                throw new ArgumentException("Frozen mission primary / equatorial frame changed");
            if(!(autoExtraLead_s>=0&&autoExtraLead_s<=300))throw new ArgumentException("Invalid auto extra lead");
            // Quintic reference: peak rate 1.875*angle/T, peak acceleration
            // 10/sqrt(3)*angle/T^2. Reserve worst-case 180 deg slew,
            // readiness dwell, finite correction shift and extra margin.
            double rate=cfg.MaxRate*guidanceRateFraction,acc=cfg.MaxAcceleration*guidanceAccelerationFraction;
            double capture=Math.Max(guidanceMinDurationSeconds,Math.Max(1.875*Math.PI/rate,
                Math.Sqrt((10/Math.Sqrt(3))*Math.PI/acc)));
            double lead=Math.Min(capture,nodeMaxCaptureSeconds)+Math.Max(.5,Math.Max(nodeMinReadyLeadSeconds,nodeReadyDwellSeconds))
                +finiteOrbitMaxIgnitionOffset_s+autoExtraLead_s;
            double minDV=Math.Max(nodeMinDeltaV_m_s,2.01*limits.AlongTolerance);
            var settings=new AutoOrbitSettings(lead,Math.Min(autoPlanHorizon_s,horizonCap),Math.Min(autoPlanMaxDV_m_s,dvCap),minDV,
                engine.MassKg,engine.FullThrust,engine.Isp,burnMaxThrottle,limits);
            var plan=KSTAutonomousOrbitPlanner.Plan(initial,goal,settings);
            var session=new AutoSession{Goal=goal,Plan=plan,Radius=body.Radius,PlanningLead=lead,Measured=e,MeasuredValid=true};
            if(plan.Legs.Length>0)
            {
                session.Source=new KspAutonomousManeuverSource(vessel,plan.Legs[0],
                    ()=>shape==autoUseApsisTarget&&plane==autoUseInclination&&pe==autoTargetPe_km&&
                        ap==autoTargetAp_km&&i==autoTargetInclination_deg&&rt==autoApsisTolerance_m&&
                        it==autoInclinationTolerance_deg&&FiniteOrbitMode()=="ACTIVE"&&VectorBurnMode()=="ACTIVE");
            }
            return session;
        }
        private string AutoOrbitText(FiniteOrbitElements e,AutoSession s)
        {return OrbitAltText(e,s.Radius)+" / "+s.Goal.Incl(e).ToString("F3",IC);}
        private void ShowAutonomous(AutoSession s,double ut)
        {
            var p=s.Plan;var g=s.Goal;
            autoPlanDisplay=p.Legs.Length.ToString(IC)+" / "+p.TotalDV.ToString("F3",IC);
            autoTargetDisplay=((g.Pe-s.Radius)/1000).ToString("F3",IC)+" / "+((g.Ap-s.Radius)/1000).ToString("F3",IC)+
                " / "+g.Inclination.ToString("F3",IC);
            autoActualDisplay=s.MeasuredValid?AutoOrbitText(s.Measured,s):"--";
            if(p.Legs.Length==0)autoNextDisplay="None";
            else
            {
                var l=p.Legs[0];
                autoNextDisplay=l.Kind+" / "+(l.NodeUT-ut).ToString("F1",IC)+" / "+l.Schedule.DeltaV.ToString("F3",IC);
            }
        }
        private void LogAutoPreview(AutoSession s,double ut)
        {
            Debug.Log("[KST autonomous plan] "+s.Plan.Family+" | candidates "+s.Plan.ValidCandidates+
                " | nominal DV "+Num(s.Plan.TotalDV)+" m/s | propellant estimate "+Num(s.Plan.PropellantKg)+
                " kg | estimated completion UT "+Num(s.Plan.EndUT));
            for(int k=0;k<s.Plan.Legs.Length;k++)
            {
                var l=s.Plan.Legs[k];
                Debug.Log("[KST autonomous leg "+(k+1)+"] "+l.Kind+" | node UT "+Num(l.NodeUT)+
                    " | ETA "+Num(l.NodeUT-ut)+" | nominal ignition UT "+Num(l.Schedule.IgnitionUT)+
                    " | duration "+Num(l.Schedule.EstimatedDuration)+" | DV "+Num(l.Schedule.DeltaV)+
                    " | resulting Pe/Ap km and incl deg "+AutoOrbitText(new FiniteOrbitElements(l.After),s));
            }
        }
        [KSPEvent(guiActive=true,guiName="Preview autonomous orbital plan",active=true)]
        public void PreviewAutonomousOrbit()
        {
            if(MissionOwnsSequence){autoStatus="Abort or suspend mission first";return;}
            if(mode!=Mode.Off){autoStatus="Disengage first";return;}
            autoPlanDisplay=autoNextDisplay=autoTargetDisplay=autoActualDisplay=autoOutcomeDisplay="--";
            ControlNavigation n;string why;
            if(!Resolve(out why)||!ContextOk(out why)||!ReadNav(out n,out why)){autoStatus=why;return;}
            try
            {
                var s=BuildAutonomous(n,NodeControlSettings());ShowAutonomous(s,n.UT);LogAutoPreview(s,n.UT);
                autoStatus=s.Plan.Legs.Length==0?"Target already met":s.Plan.Legs[0].NodeUT-n.UT>1800?
                    "Preview only; coast manually to within 1800 s":"Preview only; ARM next leg";
                autoOutcomeDisplay=s.Plan.Legs.Length==0?"Within tolerances":"Impulsive forecast; not verified";
            }
            catch(Exception ex){autoStatus="Preview refused: "+ex.Message;}
        }
        [KSPEvent(guiActive=true,guiName="ARM autonomous orbit: next leg",active=true)]
        public void ArmAutonomousOrbit(){ArmBurnCore(true);}
        [KSPEvent(guiActive=true,guiName="Set circular target (Ap = Pe)",active=true)]
        public void SetAutoCircularTarget()
        {if(mode==Mode.Off&&!MissionOwnsSequence){autoUseApsisTarget=true;autoTargetAp_km=autoTargetPe_km;autoStatus="Circular target set; preview";}}
        private AutoSession PrepareAutonomous(ControlNavigation n,ControlSettings cfg)
        {
            if(FiniteOrbitMode()!="ACTIVE"||VectorBurnMode()!="ACTIVE")
                throw new ArgumentException("Autonomous execution requires ACTIVE finite orbit and vector burn modes");
            autoOutcomeDisplay="--";
            var s=BuildAutonomous(n,cfg);ShowAutonomous(s,n.UT);LogAutoPreview(s,n.UT);
            if(s.Plan.Legs.Length==0){autoStatus="Target already met";autoOutcomeDisplay="Within tolerances";return null;}
            if(s.Plan.Legs[0].NodeUT-n.UT>1800){autoStatus="Coast manually to within 1800 s; re-preview and ARM";return null;}
            return s;
        }
        private void ArmAutonomous(AutoSession s)
        {
            autonomousOrbit=s;
            if(s!=null){autoStatus="ARMED: "+s.Plan.Legs[0].Kind;autoOutcomeDisplay="Pending verified burn";}
        }
        private void UpdateAutonomousOutcome()
        {
            var s=autonomousOrbit;var b=burnExecution;
            if(s==null||b==null)return;
            var now=b.ObservedState;
            s.Measured=s.Goal.Elements(now);s.MeasuredValid=true;
            autoActualDisplay=AutoOrbitText(s.Measured,s);
            if(!b.Terminal)
            {s.Status=b.Phase.ToString();autoStatus=b.Phase+": "+s.Plan.Legs[0].Kind;
                autoNextDisplay=s.Plan.Legs[0].Kind+" / "+(s.Plan.Legs[0].NodeUT-now.UT).ToString("F1",IC)+" / "+s.Plan.Legs[0].Schedule.DeltaV.ToString("F3",IC);
                return;}
            s.LegVerified=finiteOrbit!=null&&finiteOrbit.TargetAchieved&&b.Phase==BurnPhase.Complete;
            s.GoalAchieved=s.LegVerified&&s.Goal.Met(now);
            s.Status=b.Phase==BurnPhase.Aborted?"ABORTED":!s.LegVerified?"LEG_RESIDUAL":s.GoalAchieved?"GOAL_MET":"NEXT_LEG_REQUIRED";
            autoStatus=s.Status;
            autoOutcomeDisplay=s.GoalAchieved?"Final orbital goal met":!s.LegVerified?
                "Not verified; inspect before replanning":"Leg verified; preview/re-arm from measured orbit";
            autoNextDisplay="--";
        }
        private void ClearAutonomous(){autonomousOrbit=null;}
        private const string AutonomousLogHeader=",AutoActive,AutoStatus,AutoFamily,AutoLegType,AutoPlannedLegs,AutoValidCandidates,AutoPlanTotalDV_m_s,AutoPlanPropellant_kg,AutoPlanEndUT_s,AutoNodeUT_s,AutoNominalDV_m_s,AutoGoalPe_m,AutoGoalAp_m,AutoGoalIncl_deg,AutoRadiusTolerance_m,AutoInclTolerance_deg,AutoBodyRadius_m,AutoMeasuredPe_m,AutoMeasuredAp_m,AutoMeasuredIncl_deg,AutoPeError_m,AutoApError_m,AutoInclError_deg,AutoLegVerified,AutoGoalAchieved";
        private string AutonomousLogCsv()
        {
            var s=autonomousOrbit;var p=s==null?null:s.Plan;var g=s==null?null:s.Goal;
            var leg=p==null||p.Legs.Length==0?null:p.Legs[0];double z=double.NaN;
            bool m=s!=null&&s.MeasuredValid;
            return string.Join(",",new[]{s!=null?"1":"0",Txt(s==null?"NOT_ARMED":s.Status),Txt(p==null?"":p.Family),Txt(leg==null?"":leg.Kind),
                Num(p==null?0:p.Legs.Length),Num(p==null?0:p.ValidCandidates),Num(p==null?z:p.TotalDV),Num(p==null?z:p.PropellantKg),
                Num(p==null?z:p.EndUT),Num(leg==null?z:leg.NodeUT),Num(leg==null?z:leg.Schedule.DeltaV),
                Num(g==null?z:g.Pe),Num(g==null?z:g.Ap),Num(g==null?z:g.Inclination),Num(g==null?z:g.RadiusTolerance),
                Num(g==null?z:g.InclinationTolerance),Num(s==null?z:s.Radius),Num(m?s.Measured.Periapsis:z),
                Num(m?s.Measured.Apoapsis:z),Num(m?g.Incl(s.Measured):z),Num(m?s.Measured.Periapsis-g.Pe:z),
                Num(m?s.Measured.Apoapsis-g.Ap:z),Num(m?g.Incl(s.Measured)-g.Inclination:z),
                s!=null&&s.LegVerified?"1":"0",s!=null&&s.GoalAchieved?"1":"0"});
        }
    }
}
