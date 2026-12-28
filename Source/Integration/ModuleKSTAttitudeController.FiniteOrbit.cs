using System;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeController
    {
        [KSPField] public bool finiteOrbitTargetingEnabled=true;
        [KSPField] public bool finiteOrbitTargetingCompareOnly=true;
        [KSPField] public bool finiteOrbitOnlineEnabled=true;
        [KSPField] public float finiteOrbitPlanMaxCorrection_m_s=10f;
        [KSPField] public float finiteOrbitPlanMaxCorrectionFraction=.1f;
        [KSPField] public float finiteOrbitPlanMaxAngle_deg=3f;
        [KSPField] public float finiteOrbitMaxIgnitionOffset_s=10f;
        [KSPField] public float finiteOrbitSuccessError_m_s=.10f;
        [KSPField] public float finiteOrbitUpdateSeconds=.5f;
        [KSPField] public float finiteOrbitOnlineMaxCorrection_m_s=.25f;
        [KSPField] public float finiteOrbitOnlineMaxStep_m_s=.05f;
        [KSPField] public float finiteOrbitOnlineMinRemaining_m_s=5f;
        [KSPField] public float finiteOrbitMinImprovement_m_s=.001f;
        [KSPField] public float finiteOrbitMinClearance_m=1000f;

        [KSPField(guiActive=true,guiName="Finite orbital targeting")] public string finiteOrbitDisplay="SHADOW / waiting";
        [KSPField(guiActive=true,guiName="Orbit forecast error (m/s equiv.)")] public string finiteOrbitForecastDisplay="--";
        [KSPField(guiActive=true,guiName="Measured orbit error (m/s equiv.)")] public string finiteOrbitErrorDisplay="--";
        [KSPField(guiActive=true,guiName="Finite burn ignition shift (s)")] public string finiteOrbitIgnitionDisplay="--";
        [KSPField(guiActive=true,guiName="Finite burn planned delta-v (m/s)")] public string finiteOrbitPlanDVDisplay="--";
        [KSPField(guiActive=true,guiName="Target periapsis / apoapsis (km)")] public string finiteOrbitTargetAltDisplay="--";
        [KSPField(guiActive=true,guiName="Measured periapsis / apoapsis (km)")] public string finiteOrbitActualAltDisplay="--";

        private sealed class FiniteOrbitSession
        {
            public string Mode,Status,Failure;
            public FiniteOrbitSettings Settings;
            public FiniteOrbitPlan Plan;
            public FiniteOrbitGoal Goal;
            public FiniteOrbitUpdate Update;
            public FiniteOrbitElements Measured;
            public double MeasuredError=double.NaN,LastUT=double.NaN,LastUpdateUT=double.NaN,BodyRadius,PlanWall=double.NaN,UpdateWall=double.NaN;
            public V3 MeasuredR,MeasuredV;
            public int AcceptedUpdates;
            public bool MeasuredValid,UpdateApplied,TargetAchieved,FinalVerified,TerminalFrozen;
        }
        private FiniteOrbitSession finiteOrbit;
        private string FiniteOrbitMode()
        {return !finiteOrbitTargetingEnabled?"OFF":finiteOrbitTargetingCompareOnly?"SHADOW":"ACTIVE";}

        [KSPEvent(guiActive=true,guiName="Cycle finite orbit: shadow / active / off (disarmed)",active=true)]
        public void CycleFiniteOrbitTargeting()
        {
            if(mode!=Mode.Off){finiteOrbitDisplay="Disengage before changing mode";return;}
            if(!finiteOrbitTargetingEnabled){finiteOrbitTargetingEnabled=true;finiteOrbitTargetingCompareOnly=true;}
            else if(finiteOrbitTargetingCompareOnly)finiteOrbitTargetingCompareOnly=false;
            else finiteOrbitTargetingEnabled=false;
            ClearFiniteOrbit();finiteOrbitDisplay=FiniteOrbitMode()+" / waiting";
            finiteOrbitForecastDisplay=finiteOrbitErrorDisplay=finiteOrbitIgnitionDisplay=
                finiteOrbitPlanDVDisplay=finiteOrbitTargetAltDisplay=finiteOrbitActualAltDisplay="--";
        }
        private FiniteOrbitSettings CreateFiniteOrbitSettings()
        {
            if(!(finiteOrbitMinClearance_m>=0&&finiteOrbitMinClearance_m<=20000))
                throw new ArgumentException("Invalid finite orbit clearance");
            return new FiniteOrbitSettings(finiteOrbitPlanMaxCorrection_m_s,finiteOrbitPlanMaxCorrectionFraction,
                finiteOrbitPlanMaxAngle_deg,finiteOrbitMaxIgnitionOffset_s,finiteOrbitSuccessError_m_s,finiteOrbitOnlineEnabled,
                finiteOrbitUpdateSeconds,finiteOrbitOnlineMaxCorrection_m_s,finiteOrbitOnlineMaxStep_m_s,
                finiteOrbitOnlineMinRemaining_m_s,finiteOrbitMinImprovement_m_s);
        }
        // Called only at explicit preview/arm. Goal is obtained from the
        // original node and the measured coast at this epoch, not future stock
        // patched conics after the node is rebased by execution.
        private FiniteOrbitSession BuildFiniteOrbit(OrbitalState initial,BurnSchedule original,BurnLimits limits)
        {
            string m=FiniteOrbitMode();if(m=="OFF")return null;
            var session=new FiniteOrbitSession{Mode=m,Status="PLANNING",BodyRadius=vessel.mainBody.Radius};
            var watch=System.Diagnostics.Stopwatch.StartNew();
            try
            {
                var s=CreateFiniteOrbitSettings();session.Settings=s;
                if(m=="ACTIVE"&&s.Online&&VectorBurnMode()!="ACTIVE")
                    throw new ArgumentException("Active online orbital targeting requires ACTIVE vector burn guidance");
                var body=vessel.mainBody;
                double minR=body.Radius+(body.atmosphere?body.atmosphereDepth:0)+finiteOrbitMinClearance_m;
                double soi=body.sphereOfInfluence;
                double maxR=double.IsPositiveInfinity(soi)?1e15:.98*soi;
                if(!(NavMath.Finite(maxR)&&maxR>minR))throw new ArgumentException("Invalid primary SOI");
                session.Goal=new FiniteOrbitGoal(initial,original.NodeUT,original.Target,minR,maxR);
                session.Plan=FiniteOrbitTargeter.Plan(initial,original,limits,session.Goal,s);
                if(m=="ACTIVE"&&session.Plan.CandidateError>s.SuccessError)
                    throw new ArgumentException("Finite target outside forecast tolerance; preview or split maneuver");
                session.Status=session.Plan.Improved?"PLAN_IMPROVED":"PLAN_UNCHANGED";
                return session;
            }
            catch(ArgumentException ex)
            {
                session.Status="PLAN_REFUSED";session.Failure=ex.Message;
                if(m=="ACTIVE"){ShowFinitePreview(session);throw;}
                // Shadow cannot prevent a valid legacy burn merely because a
                // finite forecast is unavailable. No active candidate is used.
                return session;
            }
            finally{session.PlanWall=watch.Elapsed.TotalSeconds;}
        }
        private string OrbitAltText(FiniteOrbitElements e,double radius)
        {return ((e.Periapsis-radius)/1000).ToString("F3",IC)+" / "+((e.Apoapsis-radius)/1000).ToString("F3",IC);}
        private void ShowFinitePreview(FiniteOrbitSession s)
        {
            if(s==null){finiteOrbitDisplay="OFF";return;}
            finiteOrbitDisplay=s.Mode+" / "+s.Status+(string.IsNullOrEmpty(s.Failure)?"":": "+s.Failure);
            finiteOrbitForecastDisplay=s.Plan==null?"--":
                s.Plan.BaselineError.ToString("F4",IC)+" -> "+s.Plan.CandidateError.ToString("F4",IC);
            finiteOrbitIgnitionDisplay=s.Plan==null?"--":s.Plan.IgnitionShift.ToString("F3",IC);
            finiteOrbitPlanDVDisplay=s.Plan==null?"--":s.Plan.Candidate.DeltaV.ToString("F4",IC);
            finiteOrbitTargetAltDisplay=s.Goal==null?"--":OrbitAltText(s.Goal.Elements,s.BodyRadius);
            finiteOrbitErrorDisplay=finiteOrbitActualAltDisplay="--";
        }
        private void ArmFiniteOrbit(FiniteOrbitSession s)
        {finiteOrbit=s;ShowFinitePreview(s);}
        // Preserve final PAW result until next preview/arm or explicit cycle.
        private void ClearFiniteOrbit(){finiteOrbit=null;}
        private void MeasureFiniteOrbit(FiniteOrbitSession s,OrbitalState now)
        {
            if(s.Goal==null)return;
            s.Goal.ValidateBody(now);s.Measured=new FiniteOrbitElements(now);
            s.MeasuredError=s.Goal.Error(now);s.MeasuredR=now.R;s.MeasuredV=now.V;s.LastUT=now.UT;s.MeasuredValid=true;
            finiteOrbitErrorDisplay=s.MeasuredError.ToString("F4",IC);
            finiteOrbitActualAltDisplay=OrbitAltText(s.Measured,s.BodyRadius);
        }
        private void ObserveFiniteOrbit(double ut)
        {
            var s=finiteOrbit;var e=burnExecution;
            if(s==null||s.Goal==null||e==null)return;
            s.UpdateApplied=false;
            // The same coherent state already used to integrate delivered delta-v.
            OrbitalState now=e.ObservedState;
            if(Math.Abs(now.UT-ut)>1e-6)throw new ArgumentException("Finite orbit measurement epoch mismatch");
            MeasureFiniteOrbit(s,now);
            if(e.Phase!=BurnPhase.Burning)
            {
                if(e.Phase==BurnPhase.Settling){s.Status="FROZEN_AT_CUTOFF";finiteOrbitDisplay=s.Mode+" / "+s.Status;}
                return;
            }
            if(s.Plan==null||s.Settings==null||!s.Settings.Online)return;
            if(ut-e.StartUT<.25)return;
            // Do not chase terminal error once vector steering is regularized
            // by its lookahead, or when thrust is being tapered. The final
            // actual orbit is still measured and reported.
            double available=Math.Min(e.Limits.MaxAcceleration,e.Schedule.FullThrust*e.Schedule.MaxThrottle/burnMassKg);
            double horizon=vectorBurn==null?1.1:vectorBurn.Settings.LookAheadSeconds+vectorBurn.Settings.FilterSeconds;
            double minRemaining=Math.Max(s.Settings.MinRemaining,available*Math.Max(horizon,e.Limits.TaperSeconds*1.5));
            if(s.TerminalFrozen||e.AlongRemaining<minRemaining)
            {s.TerminalFrozen=true;s.Status="TERMINAL_TARGET_FROZEN";finiteOrbitDisplay=s.Mode+" / "+s.Status;return;}
            if(NavMath.Finite(s.LastUpdateUT)&&ut-s.LastUpdateUT<s.Settings.UpdateSeconds-1e-8)return;
            // Date the forecast. Between updates hold the last target, not an
            // extrapolated series of extra corrections. Shadow never writes it.
            s.LastUpdateUT=ut;s.Update=null;
            var watch=System.Diagnostics.Stopwatch.StartNew();
            try
            {
                double cone=vectorBurn==null?1:vectorBurn.Settings.MaxAngleRad/NavMath.RadPerDeg*.75;
                s.Update=FiniteOrbitTargeter.Update(now,e.Delivered,e.CurrentTarget,e.Schedule,e.Limits,s.Goal,s.Settings,burnMassKg,cone);
                s.Status=s.Update.Improved?"ONLINE_CANDIDATE":"ONLINE_NO_IMPROVEMENT";
                if(s.Update.Improved&&s.Mode=="ACTIVE")
                {
                    double cap=Math.Min(s.Settings.OnlineCorrection,.05*e.Schedule.DeltaV);
                    if(e.TryRetarget(s.Update.Candidate,cap,Math.Min(cap,s.Settings.OnlineStep),minRemaining))
                    {s.UpdateApplied=true;s.AcceptedUpdates++;s.Status="ONLINE_APPLIED";}
                    else s.Status="ONLINE_BUDGET_REJECTED";
                }
                finiteOrbitForecastDisplay=s.Update.BaselineError.ToString("F4",IC)+" -> "+s.Update.CandidateError.ToString("F4",IC);
            }
            catch(ArgumentException)
            {
                // Keep the last accepted target. An invalid forecast cannot
                // authorize an extra impulse or bypass existing burn guards.
                s.Status="ONLINE_FORECAST_REJECTED";
                finiteOrbitForecastDisplay="Unavailable";
            }
            finally{s.UpdateWall=watch.Elapsed.TotalSeconds;}
            finiteOrbitDisplay=s.Mode+" / "+s.Status;
        }
        private void UpdateFiniteOutcome()
        {
            var s=finiteOrbit;var e=burnExecution;
            if(s==null||e==null||!e.Terminal)return;
            if(s.Goal!=null&&s.Settings!=null)
            {
                MeasureFiniteOrbit(s,e.ObservedState);
                s.FinalVerified=e.Phase==BurnPhase.Complete;
                s.TargetAchieved=s.FinalVerified&&s.MeasuredError<=s.Settings.SuccessError&&
                    s.Measured.Safe(s.Goal.MinRadius,s.Goal.MaxRadius);
                s.Status=e.Phase==BurnPhase.Aborted?"BURN_ABORTED":s.TargetAchieved?"ORBIT_TARGET_MET":"ORBIT_RESIDUAL_REMAINS";
            }
            else s.Status=e.Phase==BurnPhase.Aborted?"BURN_ABORTED":"NO_ORBIT_FORECAST";
            finiteOrbitDisplay=s.Mode+" / "+s.Status;
        }
        private string FiniteTerminalReason(string reason)
        {
            var s=finiteOrbit;
            if(s!=null&&s.Mode=="ACTIVE"&&s.FinalVerified)
                return s.TargetAchieved?"Burn complete; finite orbit target met":
                    "Burn complete; finite orbit residual outside tolerance (trim required)";
            return reason;
        }

        // Persistent plan/measurement + time-tagged online prediction.
        // Commit flags distinguish the candidate and the selected target.
        private const string FiniteOrbitLogHeader=",FiniteOrbitMode,FiniteOrbitStatus,FiniteOrbitPlanValid,FiniteOrbitPlanApplied,FiniteOrbitPlanImproved,FiniteOrbitNodeDVX_m_s,FiniteOrbitNodeDVY_m_s,FiniteOrbitNodeDVZ_m_s,FiniteOrbitCandidateDVX_m_s,FiniteOrbitCandidateDVY_m_s,FiniteOrbitCandidateDVZ_m_s,FiniteOrbitArmedDVX_m_s,FiniteOrbitArmedDVY_m_s,FiniteOrbitArmedDVZ_m_s,FiniteOrbitIgnitionShift_s,FiniteOrbitPlanBaselineError_m_s,FiniteOrbitPlanCandidateError_m_s,FiniteOrbitPlanRefinement_m_s,FiniteOrbitPlanEvaluations,FiniteOrbitTargetHX_m2_s,FiniteOrbitTargetHY_m2_s,FiniteOrbitTargetHZ_m2_s,FiniteOrbitTargetEX,FiniteOrbitTargetEY,FiniteOrbitTargetEZ,FiniteOrbitRadiusScale_m,FiniteOrbitSpeedScale_m_s,FiniteOrbitTargetPe_m,FiniteOrbitTargetAp_m,FiniteOrbitMeasuredUT_s,FiniteOrbitMeasuredRX_m,FiniteOrbitMeasuredRY_m,FiniteOrbitMeasuredRZ_m,FiniteOrbitMeasuredVX_m_s,FiniteOrbitMeasuredVY_m_s,FiniteOrbitMeasuredVZ_m_s,FiniteOrbitMeasuredHX_m2_s,FiniteOrbitMeasuredHY_m2_s,FiniteOrbitMeasuredHZ_m2_s,FiniteOrbitMeasuredEX,FiniteOrbitMeasuredEY,FiniteOrbitMeasuredEZ,FiniteOrbitMeasuredPe_m,FiniteOrbitMeasuredAp_m,FiniteOrbitMeasuredError_m_s,FiniteOrbitUpdateUT_s,FiniteOrbitUpdateValid,FiniteOrbitUpdateApplied,FiniteOrbitAcceptedUpdates,FiniteOrbitUpdateBaselineError_m_s,FiniteOrbitUpdateCandidateError_m_s,FiniteOrbitUpdateDVX_m_s,FiniteOrbitUpdateDVY_m_s,FiniteOrbitUpdateDVZ_m_s,FiniteOrbitUpdateEvaluations,FiniteOrbitSuccessTolerance_m_s,FiniteOrbitFinalVerified,FiniteOrbitTargetAchieved,FiniteOrbitBodyRadius_m,FiniteOrbitOriginalIgnitionUT_s,FiniteOrbitCandidateIgnitionUT_s,FiniteOrbitCandidateDuration_s,FiniteOrbitPlanWall_s,FiniteOrbitUpdateWall_s";
        private string FiniteOrbitLogCsv()
        {
            var s=finiteOrbit;var p=s==null?null:s.Plan;var goal=s==null?null:s.Goal;var u=s==null?null:s.Update;
            bool measured=s!=null&&s.MeasuredValid;double z=double.NaN;
            return string.Join(",",new[]{
                Txt(s==null?FiniteOrbitMode():s.Mode),Txt(s==null?"NOT_ARMED":s.Status),
                p!=null?"1":"0",p!=null&&s.Mode=="ACTIVE"?"1":"0",p!=null&&p.Improved?"1":"0",
                VCsv(p==null?Nan3:p.Original.Target),VCsv(p==null?Nan3:p.Candidate.Target),
                VCsv(burnExecution==null?Nan3:burnExecution.Schedule.Target),
                Num(p==null?z:p.IgnitionShift),Num(p==null?z:p.BaselineError),Num(p==null?z:p.CandidateError),
                Num(p==null?z:p.RefinementDifference),Num(p==null?z:p.Evaluations),
                VCsv(goal==null?Nan3:goal.Elements.H),VCsv(goal==null?Nan3:goal.Elements.E),
                Num(goal==null?z:goal.RadiusScale),Num(goal==null?z:goal.SpeedScale),
                Num(goal==null?z:goal.Elements.Periapsis),Num(goal==null?z:goal.Elements.Apoapsis),
                Num(measured?s.LastUT:z),VCsv(measured?s.MeasuredR:Nan3),VCsv(measured?s.MeasuredV:Nan3),
                VCsv(measured?s.Measured.H:Nan3),VCsv(measured?s.Measured.E:Nan3),
                Num(measured?s.Measured.Periapsis:z),Num(measured?s.Measured.Apoapsis:z),Num(measured?s.MeasuredError:z),
                Num(s==null?z:s.LastUpdateUT),u!=null?"1":"0",s!=null&&s.UpdateApplied?"1":"0",
                Num(s==null?0:s.AcceptedUpdates),Num(u==null?z:u.BaselineError),Num(u==null?z:u.CandidateError),
                VCsv(u==null?Nan3:u.Candidate),Num(u==null?z:u.Evaluations),
                Num(s==null||s.Settings==null?z:s.Settings.SuccessError),s!=null&&s.FinalVerified?"1":"0",
                s!=null&&s.TargetAchieved?"1":"0",Num(s==null?z:s.BodyRadius),
                Num(p==null?z:p.Original.IgnitionUT),Num(p==null?z:p.Candidate.IgnitionUT),Num(p==null?z:p.Candidate.EstimatedDuration),
                Num(s==null?z:s.PlanWall),Num(s==null?z:s.UpdateWall)});
        }
    }
}
