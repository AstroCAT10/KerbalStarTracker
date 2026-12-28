using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTAttitudeComputer
    {
        // Mode is snapped at session start. A plan is frozen for the whole
        // reversible block; never change a commanded leg once acquisition starts.
        [KSPField] public int handEyePlannerMode=1; // 0 off, 1 shadow, 2 active
        [KSPField] public float handEyePlannerMinRate_deg_s=3.75f;
        [KSPField] public float handEyePlannerMaxRate_deg_s=7f;
        [KSPField] public float handEyePlannerPairOverheadSeconds=.4f;
        [KSPField] public float handEyePlannerLegOverheadSeconds=1.2f;
        [KSPField] public float handEyePlannerEffectiveAccelFraction=.65f;
        [KSPField] public float handEyePlannerTargetMargin=.9f;
        [KSPField] public float handEyePlannerMinIndependentFraction=.8f;
        [KSPField] public bool handEyePlannerLog=true;
        [KSPField(guiActive=true,guiName="Mount planner")] public string handEyePlannerStatus="Shadow (next session)";
        [KSPField(guiActive=true,guiName="Planner predicted mount 1sigma")] public string handEyePlannerSigmaStatus="--";
        [KSPField(guiActive=true,guiName="Planner block rates X/Y/Z")] public string handEyePlannerRatesStatus="--";
        private int plannerModeRun;
        private double[,] plannerInfo,plannerBefore;
        private MountPlannerNoise plannerNoise;
        private V3 plannerBias;
        private MountPlannerBlock plannerExecuted;
        private int plannerStart=-1,plannerCount;
        private float plannerBlockWallStart;
        private double plannerBlockUT;
        private bool plannerForceBaseline,plannerLogFailed;
        private StreamWriter plannerLog;
        private string plannerRunId="";
        private static string PlannerModeName(int mode){return mode==2?"ACTIVE":mode==1?"SHADOW":"OFF";}

        [KSPEvent(guiActive=true,guiName="Cycle mount planner mode",active=true)]
        public void CycleHandEyePlanner()
        {
            if(driveSession||handEyeCamera!=null){handEyePlannerStatus="Finish calibration before changing mode";return;}
            handEyePlannerMode=(Math.Max(0,Math.Min(2,handEyePlannerMode))+1)%3;
            handEyePlannerStatus=PlannerModeName(handEyePlannerMode)+" (next session)";
        }
        private void BeginPlannerSession()
        {
            EndPlannerSession("");plannerModeRun=handEyePlannerMode;
            plannerStart=-1;plannerCount=0;plannerBias=new V3();plannerForceBaseline=false;plannerLogFailed=false;
            plannerExecuted=null;plannerBefore=null;plannerInfo=null;plannerNoise=null;
            handEyePlannerSigmaStatus=handEyePlannerRatesStatus="--";
            if(plannerModeRun==0){handEyePlannerStatus="Off";return;}
            // Exactly the cumulative solver's 12-interval independent bias
            // model. Fixed/manual and other block models stay untouched.
            if((plannerModeRun!=1&&plannerModeRun!=2)||drivePlan==null||!drivePlan.Adaptive||
                handEyeDriveBiasBlockIntervals!=12||handEyeGyro==null||handEyeGyro.NoiseSettings==null)
            {plannerModeRun=0;handEyePlannerStatus="Planner needs adaptive 12-interval blocks";return;}
            try
            {
                var n=handEyeGyro.NoiseSettings;
                if(!(handEyePlannerMinRate_deg_s>=1&&handEyePlannerMinRate_deg_s<=handEyeDriveRate_deg_s&&
                    handEyePlannerMaxRate_deg_s>=handEyeDriveRate_deg_s&&handEyePlannerMaxRate_deg_s<=8&&
                    handEyePlannerPairOverheadSeconds>=0&&handEyePlannerPairOverheadSeconds<=3&&
                    handEyePlannerLegOverheadSeconds>=.6f&&handEyePlannerLegOverheadSeconds<=5&&
                    handEyePlannerEffectiveAccelFraction>=.1f&&handEyePlannerEffectiveAccelFraction<=1&&
                    handEyePlannerTargetMargin>=.5f&&handEyePlannerTargetMargin<=1&&
                    handEyePlannerMinIndependentFraction>=.5f&&handEyePlannerMinIndependentFraction<=1))
                    throw new ArgumentException("Invalid planner rate/overhead settings");
                plannerNoise=new MountPlannerNoise(handEyeOpticalSigma_arcsec,n.ARW,n.LSB,
                    1.0/Math.Max(1,handEyeGyro.gyroSampleHz),handEyeSigmaInflation*handEyeSigmaInflation);
                plannerInfo=KSTMountManeuverPlanner.InitialInformation(handEyePrior);
                plannerRunId=Guid.NewGuid().ToString("N");
                if(handEyePlannerLog)
                {
                    string dir=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");
                    Directory.CreateDirectory(dir);
                    string file=Path.Combine(dir,"KST_"+DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",CultureInfo.InvariantCulture)+"_"+handEyeCamera.part.flightID+".mountplanner.csv");
                    plannerLog=new StreamWriter(file);
                    plannerLog.WriteLine("RunID,Mode,Event,AcquisitionCount,BlockStart,UT_s,PriorID,PriorSigma_arcsec,VarianceScale,Order,RateX_deg_s,RateY_deg_s,RateZ_deg_s,NominalInterval_s,PredictedBlock_s,StartSigma_arcsec,PredictedSigma_arcsec,PrecisionGainPerSecond,LogDetGain,BlockDataSigma_arcsec,IndependentFraction,TargetFeasible,IndependentFeasible,ObservedSigma_arcsec,ObservedBlock_s,WallBlock_s,FitSigma_arcsec,DataOnlySigma_arcsec,FitStatus,PriorStatus,CheckpointAction,Interval,Validation,PlannedAxis,PlannedSign,PlannedRate_deg_s,ObservedAngle_deg,ObservedDuration_s,Note");
                }
                handEyePlannerStatus=PlannerModeName(plannerModeRun)+(handEyePrior==null?" | no prior":" | prior "+Num(handEyePrior.SigmaArcsec)+" arcsec");
            }
            catch(Exception ex)
            {
                ClosePlannerLog();plannerModeRun=0;plannerInfo=null;
                handEyePlannerStatus="Fallback: "+ex.Message;
                Debug.LogWarning("[KST mount planner] "+ex.Message);
            }
        }
        private double[] PlannerCandidateRates()
        {
            // Original rate cap and net rotation safety conditions remain
            // in force for EVERY candidate, not only the baseline.
            double max=Math.Min(handEyePlannerMaxRate_deg_s,Math.Min(8,Math.Min(handEyeMaxRate_deg_s-1.001,109.999/handEyeMaxPairSeconds)));
            var r=new List<double>();
            foreach(double x in new[]{(double)handEyeDriveRate_deg_s,(double)handEyePlannerMinRate_deg_s,max})
            {
                if(!(x>=1&&x<=8&&x+1<handEyeMaxRate_deg_s&&x*handEyeMaxPairSeconds<110))continue;
                if(r.Exists(v=>Math.Abs(v-x)<1e-5))continue;
                r.Add(x);
            }
            if(r.Count==0)throw new ArgumentException("No admissible candidate rates");
            return r.ToArray();
        }
        // Invoked only at StartDriveLeg. One plan/selection per complete block.
        // Pulse characterization, rate controller, and independent optical
        // acquisition remain unchanged. A planner fault cannot grant authority.
        private void PreparePlannerLeg(double now)
        {
            if(plannerModeRun==0||handEyePairs.Count%12!=0||plannerStart==handEyePairs.Count)return;
            plannerStart=handEyePairs.Count;plannerBlockUT=now;plannerBlockWallStart=Time.realtimeSinceStartup;plannerExecuted=null;
            try
            {
                if(plannerCount!=plannerStart||plannerInfo==null||plannerNoise==null)
                    throw new ArgumentException("Incomplete planner history");
                plannerBefore=(double[,])plannerInfo.Clone();
                double duration=Math.Min(handEyeMaxPairSeconds,handEyePairSeconds+handEyePlannerPairOverheadSeconds);
                var choices=KSTMountManeuverPlanner.Plan(plannerBefore,plannerStart,handEyeDriveRate_deg_s,
                    PlannerCandidateRates(),duration,plannerNoise,plannerBias,driveRate*(1/NavMath.RadPerDeg),
                    handEyeDriveMaxAcceleration_deg_s2*handEyePlannerEffectiveAccelFraction,handEyePlannerLegOverheadSeconds,
                    handEyeMinMotion_deg_s,handEyeMinAxisRatio,handEyeMinValidationAxisRatio,
                    Math.Min(handEyeDriveTargetSigma_arcsec,handEyeMaxMountSigma_arcsec),handEyePlannerTargetMargin,handEyePlannerMinIndependentFraction);
                PlannerRow("BASELINE",choices.Baseline);
                foreach(var c in choices.Candidates)PlannerRow("CANDIDATE",c);
                PlannerRow("RECOMMENDED",choices.Recommended);
                // Shadow mode physically executes EXACTLY the original pattern.
                // If a previous checkpoint was unqualified, or logging failed,
                // conservatively use the stock pattern for the next block.
                bool active=plannerModeRun==2&&!plannerForceBaseline&&!plannerLogFailed;
                plannerExecuted=active?choices.Recommended:choices.Baseline;
                PlannerRow("EXECUTED",plannerExecuted,note:active?"Planner":plannerModeRun==1?"Shadow baseline":"Fallback baseline");
                plannerForceBaseline=false;
                handEyePlannerStatus=PlannerModeName(plannerModeRun)+" | "+(active?"selected ":"recommend ")+choices.Recommended.Order+
                    " | actual "+plannerExecuted.Order;
                handEyePlannerRatesStatus=string.Format(CultureInfo.InvariantCulture,"{0:F2} / {1:F2} / {2:F2} deg/s ({3})",
                    plannerExecuted.AxisRate(0),plannerExecuted.AxisRate(1),plannerExecuted.AxisRate(2),plannerExecuted.Order);
                handEyePlannerSigmaStatus=string.Format(CultureInfo.InvariantCulture,"{0:F2} -> {1:F2} arcsec",plannerExecuted.StartSigma,plannerExecuted.EndSigma);
                FlushPlannerLog();
                // If logging failed DURING the selection, don't silently
                // change a leg in progress. We are still before this one.
                if(plannerLogFailed&&active)
                {
                    plannerExecuted=choices.Baseline;handEyePlannerStatus="Log fault; baseline block";
                    handEyePlannerRatesStatus=Num(handEyeDriveRate_deg_s)+" / baseline";
                    handEyePlannerSigmaStatus=Num(choices.Baseline.EndSigma)+" arcsec forecast";
                }
            }
            catch(Exception ex)
            {
                plannerExecuted=null;plannerModeRun=0;handEyePlannerStatus="Fallback: "+ex.Message;
                PlannerRow("FALLBACK",null,note:ex.Message);ClosePlannerLog();
                Debug.LogWarning("[KST mount planner] "+ex.Message);
            }
        }
        private bool HasPlannerLeg()
        {return plannerExecuted!=null&&handEyePairs.Count>=plannerExecuted.Start&&handEyePairs.Count<plannerExecuted.Start+12;}
        private int DriveLegAxis()
        {return HasPlannerLeg()?plannerExecuted.Axis(handEyePairs.Count-plannerExecuted.Start):(handEyePairs.Count%6)/2;}
        private double DriveLegRateDegS()
        {return HasPlannerLeg()?plannerExecuted.Rate(handEyePairs.Count-plannerExecuted.Start):handEyeDriveRate_deg_s;}

        private void PlannerPairAccepted(double now)
        {
            if(plannerModeRun==0||plannerExecuted==null)return;
            int i=handEyePairs.Count-1,leg=i-plannerExecuted.Start;
            if(leg<0||leg>=12)return;
            var pair=handEyePairs[i];
            PlannerRow("INTERVAL",plannerExecuted,interval:i,angle:Math.Sqrt(NavMath.Log(pair.OpticalDelta).Norm2)/NavMath.RadPerDeg,duration:pair.Duration);
            if(leg!=11)return;
            try
            {
                // Use exact integrated noisy gyro slices, exclude the 3
                // validation intervals. No raw-truth or optical estimate is
                // used to score a future maneuver.
                plannerInfo=KSTMountManeuverPlanner.ObserveBlock(plannerBefore,handEyePairs,plannerExecuted.Start,plannerNoise,plannerBias);
                plannerCount=handEyePairs.Count;
                double sigma=KSTMountManeuverPlanner.SigmaArcsec(plannerInfo);
                PlannerRow("OBSERVED",plannerExecuted,obs:sigma,obsTime:now-plannerBlockUT,wall:Time.realtimeSinceStartup-plannerBlockWallStart,
                    note:"Linearized gyro-slice forecast; not fitted sigma");
                handEyePlannerSigmaStatus=string.Format(CultureInfo.InvariantCulture,"Pred {0:F2} / observed model {1:F2} arcsec",plannerExecuted.EndSigma,sigma);
                FlushPlannerLog();
            }
            catch(Exception ex)
            {
                // Block is complete, so falling back cannot break signed pairs.
                PlannerRow("FALLBACK",plannerExecuted,note:ex.Message);
                plannerModeRun=0;plannerExecuted=null;handEyePlannerStatus="Fallback: "+ex.Message;ClosePlannerLog();
            }
        }
        private void PlannerCheckpoint(HandEyeFit fit,string action)
        {
            if(plannerModeRun==0||!driveSession)return;
            PlannerRow("CHECKPOINT",plannerExecuted,fit:fit,action:action);
            FlushPlannerLog();
            if(action!="EXTEND")return;
            try
            {
                if((fit.Success||fit.Status=="MOUNT_UNCERTAINTY_TOO_LARGE")&&
                    fit.MountCovarianceRad2!=null&&NavMath.Finite(fit.DataVarianceScale)&&fit.DataVarianceScale>=1)
                {
                    // Replace the entire historical information with the
                    // nonlinear fit posterior (including prior if admitted).
                    // This is a planning prediction seed only, never a
                    // replacement MountPrior in the hand-eye estimator.
                    plannerInfo=KSTMountManeuverPlanner.InformationFromFit(fit);
                    plannerCount=handEyePairs.Count;
                    plannerNoise=plannerNoise.WithScale(fit.DataVarianceScale);
                    plannerBias=fit.IntervalBias!=null&&fit.IntervalBias.Length>0?fit.IntervalBias[fit.IntervalBias.Length-1]:fit.Bias;
                    if(!NavMath.Finite(plannerBias))plannerBias=new V3();
                }
                else
                {
                    // An invalid data fit must not be used as trusted information.
                    // Keep the approximate geometry diagnostic, but next block
                    // runs the balanced stock sequence, even in active mode.
                    plannerForceBaseline=true;
                    PlannerRow("UNQUALIFIED",plannerExecuted,note:fit.Status);
                }
            }
            catch(Exception ex)
            {plannerForceBaseline=true;PlannerRow("UNQUALIFIED",plannerExecuted,note:ex.Message);}
        }
        private void EndPlannerSession(string why)
        {
            if(plannerLog!=null&&!string.IsNullOrEmpty(why))PlannerRow("END",plannerExecuted,note:why);
            ClosePlannerLog();
            if(plannerModeRun!=0&&!string.IsNullOrEmpty(why))handEyePlannerStatus=PlannerModeName(plannerModeRun)+" | "+why;
            plannerModeRun=0;plannerExecuted=null;plannerInfo=null;plannerBefore=null;plannerStart=-1;
        }
        private static string PlannerCsv(string s)
        {return (s??"").Replace(",",";").Replace("\r"," ").Replace("\n"," ");}
        private void PlannerRow(string kind,MountPlannerBlock c,double obs=double.NaN,double obsTime=double.NaN,double wall=double.NaN,
            HandEyeFit fit=null,string action="",int interval=-1,double angle=double.NaN,double duration=double.NaN,string note="")
        {
            if(plannerLog==null)return;
            try
            {
                int leg=interval<0||c==null?-1:interval-c.Start;
                bool legOK=leg>=0&&leg<12;
                plannerLog.WriteLine(string.Join(",",new[]{plannerRunId,PlannerModeName(plannerModeRun),kind,handEyePairs.Count.ToString(),
                    (c==null?plannerStart:c.Start).ToString(),Num(Planetarium.GetUniversalTime()),
                    fit!=null?fit.PriorId:handEyePrior==null?"":handEyePrior.Id,
                    Num(fit!=null?fit.PriorSigmaArcsec:handEyePrior==null?double.NaN:handEyePrior.SigmaArcsec),
                    Num(plannerNoise==null?double.NaN:plannerNoise.DataVarianceScale),c==null?"":c.Order,
                    Num(c==null?double.NaN:c.AxisRate(0)),Num(c==null?double.NaN:c.AxisRate(1)),Num(c==null?double.NaN:c.AxisRate(2)),
                    Num(c==null?double.NaN:c.Duration),Num(c==null?double.NaN:c.PredictedSeconds),Num(c==null?double.NaN:c.StartSigma),
                    Num(c==null?double.NaN:c.EndSigma),Num(c==null?double.NaN:c.Score),Num(c==null?double.NaN:c.LogDetGain),
                    Num(c==null?double.NaN:c.BlockDataSigma),Num(c==null?double.NaN:c.IndependentFraction),
                    c==null?"":c.TargetFeasible?"1":"0",c==null?"":c.IndependentFeasible?"1":"0",
                    Num(obs),Num(obsTime),Num(wall),Num(fit==null?double.NaN:fit.MountSigmaArcsec),Num(fit==null?double.NaN:fit.DataOnlyMountSigmaArcsec),
                    fit==null?"":PlannerCsv(fit.Status),fit==null?"":fit.PriorStatus,action,interval.ToString(),
                    interval<0?"":KSTHandEye.IsValidation(interval)?"1":"0",
                    legOK?("XYZ"[c.Axis(leg)]).ToString():"",legOK?c.Sign(leg).ToString():"",
                    Num(legOK?c.Rate(leg):double.NaN),Num(angle),Num(duration),PlannerCsv(note)}));
            }
            catch(Exception ex){PlannerLogFault(ex);}
        }
        private void FlushPlannerLog(){try{if(plannerLog!=null)plannerLog.Flush();}catch(Exception ex){PlannerLogFault(ex);}}
        private void PlannerLogFault(Exception ex)
        {
            plannerLogFailed=true;ClosePlannerLog();
            Debug.LogWarning("[KST mount planner] Log fault; future blocks use baseline: "+ex.Message);
        }
        private void ClosePlannerLog()
        {
            if(plannerLog==null)return;
            try{plannerLog.Dispose();}catch(Exception ex){Debug.LogWarning("[KST mount planner] Close log: "+ex.Message);}
            plannerLog=null;
        }
    }
}
