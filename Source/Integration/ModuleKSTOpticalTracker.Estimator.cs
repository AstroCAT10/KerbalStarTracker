using System;
using System.Globalization;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using KerbalStarTracker.Core;

namespace KerbalStarTracker
{
    // Bridge only: no attitude truth enters the core. Unity work stays on the main thread.
    public sealed partial class ModuleKSTOpticalTracker
    {
        [KSPField] public float estimatorHz=1f;
        [KSPField] public bool trackingEnabled=true;
        [KSPField] public float trackingGateDegrees=0.35f;
        [KSPField] public float trackingMaxPriorAgeSeconds=5f;
        [KSPField] public float trackingMaxCorrectionDegrees=3f;
        [KSPField] public bool mekfAssistEnabled=true;
        [KSPField] public float mekfMaxPrior3SigmaArcsec=300f;
        [KSPField] public float mekfGateSigma=3.5f;
        [KSPField] public float mekfPixelSigma=.8f;
        [KSPField] public float mekfMaxWindowPx=12f;
        [KSPField] public float mekfMaxExtrapolationSeconds=.05f;
        [KSPField] public float mekfExtrapAccelerationSigmaDegS2=10f;
        [KSPField] public int mekfBlindCheckEvery=30;
        [KSPField] public bool roiEnabled=true;
        [KSPField] public int roiRefreshEvery=10;
        [KSPField] public int roiMinMatches=30;
        [KSPField] public float roiMinConfirmedFraction=.6f;
        [KSPField] public float roiMaxWorkFraction=.40f;
        [KSPField] public float roiMaxRmsArcsec=10f;
        [KSPField] public float roiMaxGeometryCondition=250f;
        [KSPField] public bool roiCompareFullFrame=false;
        [KSPField] public string patternIndexRelativePath="GameData/KerbalStarTracker/PluginData/KST_pattern_index.bin";
        [KSPField(guiActive=true,guiName="Optical attitude")] public string estimateStatus="Not acquired";

        private bool autoSolve,solveNext,saveEstimatePending,forceBlindNext;
        private int assistedSinceBlind,roiSinceFull;
        private float nextSolveAt;
        private Task<FrameResult> running;
        private CancellationTokenSource cancel;
        private FrameResult latest;
        // Only accepted optical solutions enter this history. Main thread owns it;
        // immutable snapshots are passed to the worker.
        private TrackingPrior history;
        private string historyPath, liveLogPath;
        private int historyWidth,historyHeight;
        private double historyFov;
        private bool logLiveMeasurements;
        private bool Busy { get { return running!=null; } }
        private sealed class FrameResult
        {
            public Solution Sol;
            public int Frame,Width,Height,Detected,Usable;
            public double UT,VerticalFov;
            public float CaptureRealtime,PublishRealtime;
            public double ProcessingSeconds, DetectionSeconds, IndexSeconds;
            public bool TrackingOn,ForceBlind;
            public string MekfPriorReason;
            public double MekfSnapshot3Sigma=double.NaN,MekfSnapshotExtrap=double.NaN,MekfSnapshotOpticalAge=double.NaN;
            public string IndexPath, LiveLogPath;
            public string ImageFile,Failure;
            public Observation[] Stars;
            public string DetectorMode="FULL",RoiStatus="NOT_ATTEMPTED";
            public bool TryRoi,CompareRoi;
            public int RoiWindows,RoiSearchPixels,RoiWorkPixels,RoiDetected,RoiUsable,RoiMatched,RoiSharedIds;
            public double RoiDetectionSeconds,RoiSolverSeconds,RoiAttemptSeconds,FullDetectionSeconds,FullSolverSeconds;
            public double RoiCompareAngleArcsec=double.NaN,RoiCompareCentroidRmsPx=double.NaN,RoiFullFitRmsArcsec=double.NaN;
            public string RoiCompareStatus="OFF";
        }
        private void ResetEstimator()
        {
            InvalidateEstimator();
            autoSolve=false;
            logLiveMeasurements=false;liveLogPath=null;
            nextSolveAt=0;
            estimateStatus="Not acquired";
        }
        private void InvalidateEstimator()
        {
            solveNext=false;saveEstimatePending=false;forceBlindNext=false;assistedSinceBlind=0;roiSinceFull=0;
            latest=null;history=null;historyPath=null;
            if(cancel!=null && !cancel.IsCancellationRequested) cancel.Cancel();
            estimateStatus="Not acquired";
        }
        private void MaybeSolveFrame(float now)
        {
            if(Busy || !imageValid || (!solveNext && (!autoSolve || now<nextSolveAt)))return;
            Texture2D readback=null;RenderTexture previous=RenderTexture.active;
            try
            {
                readback=new Texture2D(frameWidth,frameHeight,TextureFormat.RGB24,false);
                RenderTexture.active=detector;
                readback.ReadPixels(new Rect(0,0,frameWidth,frameHeight),0,0);
                readback.Apply(false,false);
                StartEstimator(readback,null);
            }
            finally {RenderTexture.active=previous;if(readback!=null)Destroy(readback);}
        }
        // Request a genuinely independent (no optical or MEKF prior) frame
        // when the MEKF rejected an assisted measurement. No worker is touched.
        internal void RequestIndependentAcquisition(double rejectedUT)
        {
            if(mekfAssistEnabled&&trackingEnabled&&latest!=null&&latest.Sol!=null&&
                latest.Sol.Mode=="MEKF_TRACKING"&&Math.Abs(latest.UT-rejectedUT)<=1e-6)
            {forceBlindNext=true;history=null;}
        }
        private bool TryCaptureMekfPrior(double imageUT,MekfTrackingSettings cfg,
            out MekfTrackingPrior prior,out string reason)
        {
            prior=null;reason="MEKF_NO_COMPUTER";
            ModuleKSTAttitudeComputer computer=null;int count=0;
            foreach(Part p in vessel.parts)foreach(PartModule module in p.Modules)
            {
                ModuleKSTAttitudeComputer c=module as ModuleKSTAttitudeComputer;
                if(c!=null){computer=c;count++;}
            }
            if(count!=1){if(count>1)reason="MEKF_MULTIPLE_COMPUTERS";return false;}
            return computer.TryGetCameraTrackingPrior(this,imageUT,cfg.MaxPrior3SigmaArcsec,
                Mathf.Clamp(mekfMaxExtrapolationSeconds,0,.25f),
                Mathf.Clamp(mekfExtrapAccelerationSigmaDegS2,0,1000),out prior,out reason);
        }
        private void StartEstimator(Texture2D texture,string imageFile)
        {
            if(Busy) {estimateStatus="Busy; solve not queued";return;}
            solveNext=false;
            nextSolveAt=Time.realtimeSinceStartup+1f/Mathf.Clamp(estimatorHz,0.05f,10f);
            Color32[] bottomUp=texture.GetPixels32();
            int w=frameWidth,h=frameHeight;
            var rgb=new byte[3*w*h];
            for(int y=0;y<h;y++)
            {
                int src=(h-1-y)*w,dst=3*y*w;
                for(int x=0;x<w;x++){Color32 c=bottomUp[src+x];rgb[dst++]=c.r;rgb[dst++]=c.g;rgb[dst++]=c.b;}
            }
            string path=Path.GetFullPath(Path.Combine(KSPUtil.ApplicationRootPath,patternIndexRelativePath));
            if(!trackingEnabled || historyPath!=path || historyWidth!=w ||
                historyHeight!=h || Math.Abs(historyFov-frameVerticalFov)>1e-3)history=null;
            bool periodic=trackingEnabled&&mekfAssistEnabled&&mekfBlindCheckEvery>0&&assistedSinceBlind>=mekfBlindCheckEvery;
            bool blind=forceBlindNext||periodic;
            forceBlindNext=false;
            if(blind)history=null;
            TrackingPrior prior=trackingEnabled&&!blind?history:null;
            var settings=new TrackingSettings(Mathf.Clamp(trackingGateDegrees,0.05f,1f),
                Mathf.Clamp(trackingMaxPriorAgeSeconds,0.1f,60f),Mathf.Clamp(trackingMaxCorrectionDegrees,0.25f,10f));
            var mekfSettings=new MekfTrackingSettings(Mathf.Clamp(mekfMaxPrior3SigmaArcsec,1,3600),
                Mathf.Clamp(mekfGateSigma,2,6),Mathf.Clamp(mekfPixelSigma,.05f,5),
                Mathf.Clamp(mekfMaxWindowPx,2,64));
            MekfTrackingPrior mekfPrior=null,snapshot=null;
            string mekfReason=blind?(periodic?"PERIODIC_BLIND":"FORCED_BLIND"):"MEKF_DISABLED";
            if(trackingEnabled&&mekfAssistEnabled&&!blind)
            {
                // Snapshot only the calibrated sensor prediction. The worker
                // may finish later, but this prior is fixed at the frame UT.
                try
                {
                    if(TryCaptureMekfPrior(frameUT,mekfSettings,out snapshot,out mekfReason))mekfPrior=snapshot;
                }
                catch(Exception ex)
                {mekfReason="MEKF_PRIOR_ERROR";Debug.LogWarning("[KST] MEKF prior: "+ex.Message);}
            }
            var roiSettings=new PredictiveRoiSettings(Mathf.Clamp(roiMinMatches,12,80),
                Mathf.Clamp(roiMinConfirmedFraction,.25f,1f),Mathf.Clamp(roiMaxWorkFraction,.05f,1f),
                Mathf.Clamp(roiMaxRmsArcsec,1f,28.8f),Mathf.Clamp(roiMaxGeometryCondition,1f,100000f));
            bool refresh=roiRefreshEvery>0&&roiSinceFull>=roiRefreshEvery;
            string roiReason=!roiEnabled?"DISABLED":blind?"BLIND":imageFile!=null?"SAVED_FULL_FRAME":
                mekfPrior==null?"NO_MEKF_PRIOR":prior==null?"NO_STAR_HISTORY":refresh?"PERIODIC_REFRESH":"READY";
            if(logLiveMeasurements && liveLogPath==null)
            {
                string folder=Path.Combine(KSPUtil.ApplicationRootPath,"Screenshots","KerbalStarTracker");
                liveLogPath=Path.Combine(folder,"KST_"+
                    DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",CultureInfo.InvariantCulture)+"_"+
                    GetInstanceID()+".tracking.csv");
            }
            var snap=new FrameResult {Frame=frameCount,UT=frameUT,Width=w,Height=h,VerticalFov=frameVerticalFov,
                CaptureRealtime=Time.realtimeSinceStartup,ImageFile=imageFile,IndexPath=path,
                TrackingOn=trackingEnabled,ForceBlind=blind,MekfPriorReason=mekfReason,
                MekfSnapshot3Sigma=snapshot==null?double.NaN:snapshot.Max3SigmaArcsec,
                MekfSnapshotExtrap=snapshot==null?double.NaN:snapshot.ExtrapolatedSeconds,
                MekfSnapshotOpticalAge=snapshot==null?double.NaN:frameUT-snapshot.LastOpticalUT,
                LiveLogPath=logLiveMeasurements?liveLogPath:null,
                TryRoi=roiReason=="READY",CompareRoi=roiCompareFullFrame,RoiStatus=roiReason};
            cancel=new CancellationTokenSource();
            CancellationToken token=cancel.Token;
            estimateStatus=(mekfPrior!=null?"MEKF-assisted tracking":prior==null?"Acquiring":"Tracking")+" frame "+frameCount;
            // Static worker call: no captured Part, Camera, Transform, Vessel or truth quaternion.
            running=Task.Run(()=>ProcessFrame(rgb,path,snap,prior,mekfPrior,settings,mekfSettings,roiSettings,token));
        }
        private static FrameResult ProcessFrame(byte[] rgb,string path,FrameResult snap,TrackingPrior prior,
            MekfTrackingPrior mekfPrior,TrackingSettings settings,MekfTrackingSettings mekfSettings,PredictiveRoiSettings roiSettings,CancellationToken token)
        {
            var timer=System.Diagnostics.Stopwatch.StartNew();
            try
            {
                token.ThrowIfCancellationRequested();
                KSTCatalog cat=KSTCatalog.LoadShared(path);snap.IndexSeconds=timer.Elapsed.TotalSeconds;
                token.ThrowIfCancellationRequested();
                double hfov=2*Math.Atan((double)snap.Width/snap.Height*Math.Tan(snap.VerticalFov*Math.PI/360))*180/Math.PI;
                if(Math.Abs(cat.VerticalFov-snap.VerticalFov)>1e-3||Math.Abs(cat.HorizontalFov-hfov)>1e-3)
                    throw new InvalidDataException("Index FOV does not match optical camera; rebuild index/calibrate");
                var solver=new KSTSolver(cat);
                if(snap.TryRoi)
                {
                    RoiAttempt roi;
                    var attemptTimer=System.Diagnostics.Stopwatch.StartNew();
                    try{roi=solver.TryPredictiveRoi(rgb,prior,mekfPrior,snap.UT,snap.Width,snap.Height,
                        snap.VerticalFov,settings,mekfSettings,roiSettings,token);}
                    catch(OperationCanceledException){throw;}
                    catch(Exception ex){roi=new RoiAttempt{Status="ROI_ERROR: "+ex.Message,TotalSeconds=attemptTimer.Elapsed.TotalSeconds};}
                    snap.RoiStatus=roi.Status;snap.RoiAttemptSeconds=roi.TotalSeconds;
                    snap.RoiDetectionSeconds=roi.DetectionSeconds;snap.RoiSolverSeconds=roi.SolverSeconds;
                    snap.RoiUsable=roi.Usable;snap.RoiMatched=roi.Solution==null?0:roi.Solution.Matched;
                    if(roi.Detection!=null)
                    {
                        snap.RoiWindows=roi.Detection.Windows;snap.RoiSearchPixels=roi.Detection.SearchPixels;
                        snap.RoiWorkPixels=roi.Detection.WorkPixels;snap.RoiDetected=roi.Detection.Detection.Stars.Count;
                    }
                    snap.DetectionSeconds=roi.DetectionSeconds;
                    if(roi.Accepted)
                    {
                        snap.DetectorMode="ROI";snap.Sol=roi.Solution;
                        SetObservations(snap,roi.Detection.Detection);
                        // Optional diagnostic only. Does not update history, publish
                        // a second measurement, or affect the chosen ROI solution.
                        if(snap.CompareRoi)
                        {
                            try{CompareWithFull(rgb,snap,solver,mekfPrior,settings,mekfSettings,token);}
                            catch(OperationCanceledException){throw;}
                            catch(Exception ex){snap.RoiCompareStatus="COMPARE_ERROR: "+ex.Message;}
                        }
                        return snap;
                    }
                    snap.DetectorMode="FULL_FALLBACK";
                }
                // Always re-detect from the untouched full image on rejection.
                var detectorTimer=System.Diagnostics.Stopwatch.StartNew();
                Detection d=KSTCentroid.Detect(rgb,snap.Width,snap.Height,snap.VerticalFov,token);
                snap.FullDetectionSeconds=detectorTimer.Elapsed.TotalSeconds;
                snap.DetectionSeconds+=snap.FullDetectionSeconds;
                SetObservations(snap,d);
                if(snap.ForceBlind||!snap.TrackingOn)
                {
                    snap.Sol=solver.Solve(snap.Stars,token);
                    snap.Sol.TrackingStatus=snap.ForceBlind?snap.MekfPriorReason:"DISABLED";
                }
                else snap.Sol=solver.SolveAssisted(snap.Stars,prior,mekfPrior,snap.UT,snap.Width,snap.Height,
                    snap.VerticalFov,settings,mekfSettings,token);
                snap.FullSolverSeconds=snap.Sol.ElapsedSeconds;
                if(mekfPrior==null)
                {
                    snap.Sol.MekfStatus=snap.MekfPriorReason;
                    snap.Sol.MekfPrior3SigmaArcsec=snap.MekfSnapshot3Sigma;
                    snap.Sol.MekfExtrapSeconds=snap.MekfSnapshotExtrap;
                    snap.Sol.MekfOpticalAgeSeconds=snap.MekfSnapshotOpticalAge;
                }
            }
            catch(OperationCanceledException){snap.Failure="CANCELED";}
            catch(Exception ex){snap.Failure="ERROR: "+ex.Message;}
            finally{snap.ProcessingSeconds=timer.Elapsed.TotalSeconds;}
            return snap;
        }
        private static void SetObservations(FrameResult snap,Detection d)
        {
            snap.Detected=d.Stars.Count;snap.Usable=0;
            foreach(Observation o in d.Stars)if(o.Usable)snap.Usable++;
            snap.Stars=d.Stars.ToArray();
        }
        private static void CompareWithFull(byte[] rgb,FrameResult snap,KSTSolver solver,MekfTrackingPrior prior,
            TrackingSettings settings,MekfTrackingSettings assist,CancellationToken token)
        {
            var sw=System.Diagnostics.Stopwatch.StartNew();
            Detection full=KSTCentroid.Detect(rgb,snap.Width,snap.Height,snap.VerticalFov,token);
            snap.FullDetectionSeconds=sw.Elapsed.TotalSeconds;snap.DetectionSeconds+=snap.FullDetectionSeconds;
            Solution check=solver.TrackMekf(full.Stars,prior,snap.UT,snap.Width,snap.Height,snap.VerticalFov,settings,assist,token);
            snap.FullSolverSeconds=check.ElapsedSeconds;snap.RoiCompareStatus=check.Solved?"SOLVED":check.MekfStatus;
            if(!check.Solved)return;
            snap.RoiFullFitRmsArcsec=check.RMSArcsec;
            snap.RoiCompareAngleArcsec=3600*Q4.DistanceDeg(snap.Sol.CameraToGalaxy,check.CameraToGalaxy);
            var byId=new System.Collections.Generic.Dictionary<int,Observation>();
            foreach(Match m in check.Matches)byId[m.CatalogID]=full.Stars[m.ObservationIndex];
            double sum=0;
            foreach(Match m in snap.Sol.Matches)
            {
                Observation other;if(!byId.TryGetValue(m.CatalogID,out other))continue;
                Observation o=snap.Stars[m.ObservationIndex];double dx=o.Xpx-other.Xpx,dy=o.Ypx-other.Ypx;
                sum+=dx*dx+dy*dy;snap.RoiSharedIds++;
            }
            if(snap.RoiSharedIds>0)snap.RoiCompareCentroidRmsPx=Math.Sqrt(sum/snap.RoiSharedIds);
        }
        private void PollEstimator()
        {
            if(running==null || !running.IsCompleted)return;
            bool discard=cancel.IsCancellationRequested || !panelOpen || !IsActiveVessel() || vessel.packed;
            FrameResult result=null;
            try {result=running.GetAwaiter().GetResult();}
            catch(Exception ex){if(!discard)estimateStatus="Estimator error: "+ex.Message;}
            finally{running=null;cancel.Dispose();cancel=null;}
            if(discard)return;
            if(result==null){latest=null;history=null;return;}
            result.PublishRealtime=Time.realtimeSinceStartup;
            latest=result;
            Solution sol=result.Sol;
            if(result.ForceBlind||(sol!=null&&(sol.Mode=="ACQUISITION"||sol.Mode=="REACQUISITION")))assistedSinceBlind=0;
            else if(sol!=null&&sol.Solved&&sol.Mode=="MEKF_TRACKING")assistedSinceBlind++;
            if(result.DetectorMode=="ROI"&&result.Failure==null&&sol!=null&&sol.Solved)roiSinceFull++;
            else roiSinceFull=0;
            history=result.TrackingOn && result.Failure==null?TrackingPrior.Accept(sol,result.UT,history):null;
            historyPath=result.IndexPath;historyWidth=result.Width;historyHeight=result.Height;historyFov=result.VerticalFov;
            estimateStatus=result.Failure??sol.Status;
            if(sol!=null && sol.Solved)
                estimateStatus=string.Format(CultureInfo.InvariantCulture,"{0}: {1}/{2}, {3:F2} arcsec",sol.Mode,sol.Matched,sol.Observed,sol.RMSArcsec);
            else if(sol!=null)estimateStatus=sol.Mode+": "+sol.Status;
            if(result.Failure!=null)Debug.LogWarning("[KerbalStarTracker] "+result.Failure);
            if(result.LiveLogPath!=null)
            {
                try
                {
                    Directory.CreateDirectory(Path.GetDirectoryName(result.LiveLogPath));
                    string row=EstimateRow(result);
                    if(!File.Exists(result.LiveLogPath))File.WriteAllText(result.LiveLogPath,EstimateHeader+Environment.NewLine);
                    File.AppendAllText(result.LiveLogPath,row+Environment.NewLine);
                }
                catch(Exception ex){Debug.LogError("[KerbalStarTracker] Live log: "+ex);estimateStatus+=" (log failed)";}
            }
            if(result.ImageFile!=null)
            {
                try {WriteEstimate(result);}
                catch(Exception ex){Debug.LogError("[KerbalStarTracker] Estimate sidecar: "+ex);estimateStatus+=" (CSV failed)";}
            }
        }
        private static string Quote(string s) {return "\""+(s??"").Replace("\"","\"\"")+"\"";}
        private const string EstimateHeader="ImageFile,FrameID,UT_s,Width,Height,VerticalFOV_deg,ReferenceFrame,Status,Solved,Detected,Usable,Observed,Matched,RMS_arcsec,qw,qx,qy,qz,GeometryCondition,SeedPairsAttempted,SkippedLargeBins,Hypotheses,Refined,RunnerUpInliers,Processing_s,Solver_s,Mode,TrackingStatus,Prediction,PriorAge_s,PredictionRate_deg_s,PredictionCorrection_deg,PriorMatches,TentativeMatches,TrackingHypotheses,Tracking_s,Detection_s,Index_s,WorkerStartRealtime_s,PublishRealtime_s,WorkerToPublish_s,MekfStatus,MekfPrior3Sigma_arcsec,MekfExtrap_s,MekfOpticalAge_s,MekfMaxGate_px,MekfTentative,MekfConfirmed,MekfRadiusOverflows,MekfAmbiguousObservations,Mekf_s,DetectorMode,RoiStatus,RoiWindows,RoiSearchPixels,RoiWorkPixels,RoiDetected,RoiUsable,RoiMatched,RoiDetection_s,RoiSolver_s,RoiAttempt_s,FullDetection_s,FullSolver_s,RoiCompareStatus,RoiSharedIds,RoiCompareAngle_arcsec,RoiCompareCentroidRMS_px,RoiFullFitRMS_arcsec";
        private static string EstimateRow(FrameResult r)
        {
            Solution s=r.Sol??new Solution {Status="ERROR"};
            Q4 q=s.CameraToGalaxy;
            return string.Join(",",new[]{Quote(Path.GetFileName(r.ImageFile)),r.Frame.ToString(CultureInfo.InvariantCulture),Number(r.UT),
                r.Width.ToString(),r.Height.ToString(),Number(r.VerticalFov),Quote("GalaxyCubeControl local axes"),Quote(r.Failure??s.Status),s.Solved?"1":"0",
                r.Detected.ToString(),r.Usable.ToString(),s.Observed.ToString(),s.Matched.ToString(),Number(s.RMSArcsec),
                Number(q.W),Number(q.X),Number(q.Y),Number(q.Z),Number(s.GeometryCondition),
                s.SeedPairsAttempted.ToString(),s.SkippedLargeBins.ToString(),s.Hypotheses.ToString(),s.Refined.ToString(),s.RunnerUpInliers.ToString(),
                Number(r.ProcessingSeconds),Number(s.ElapsedSeconds),Quote(s.Mode),Quote(s.TrackingStatus),Quote(s.Prediction),
                Number(s.PriorAgeSeconds),Number(s.PredictionRateDegPerSecond),Number(s.PredictionCorrectionDeg),
                s.PriorMatches.ToString(),s.TentativeMatches.ToString(),s.TrackingHypotheses.ToString(),
                Number(s.TrackingSeconds),Number(r.DetectionSeconds),Number(r.IndexSeconds),
                Number(r.CaptureRealtime),Number(r.PublishRealtime),Number((double)r.PublishRealtime-r.CaptureRealtime),
                Quote(s.MekfStatus),Number(s.MekfPrior3SigmaArcsec),Number(s.MekfExtrapSeconds),Number(s.MekfOpticalAgeSeconds),
                Number(s.MekfMaxGatePx),s.MekfTentative.ToString(),s.MekfConfirmed.ToString(),
                s.MekfRadiusOverflows.ToString(),s.MekfAmbiguousObservations.ToString(),Number(s.MekfSeconds),Quote(r.DetectorMode),Quote(r.RoiStatus),r.RoiWindows.ToString(),
                r.RoiSearchPixels.ToString(),r.RoiWorkPixels.ToString(),r.RoiDetected.ToString(),r.RoiUsable.ToString(),r.RoiMatched.ToString(),
                Number(r.RoiDetectionSeconds),Number(r.RoiSolverSeconds),Number(r.RoiAttemptSeconds),
                Number(r.FullDetectionSeconds),Number(r.FullSolverSeconds),Quote(r.RoiCompareStatus),r.RoiSharedIds.ToString(),
                Number(r.RoiCompareAngleArcsec),Number(r.RoiCompareCentroidRmsPx),Number(r.RoiFullFitRmsArcsec)});
        }
        private static void WriteEstimate(FrameResult r)
        {
            Solution s=r.Sol??new Solution {Status="ERROR"};
            File.WriteAllText(Path.ChangeExtension(r.ImageFile,".estimate.csv"),EstimateHeader+Environment.NewLine+EstimateRow(r)+Environment.NewLine);
            if(r.Stars==null)return;
            var byObs=new System.Collections.Generic.Dictionary<int,Match>();
            foreach(Match m in s.Matches)byObs.Add(m.ObservationIndex,m);
            using(var writer=new StreamWriter(Path.ChangeExtension(r.ImageFile,".centroids.csv")))
            {
                writer.WriteLine("StarID,X_px,Y_px,Flux_DN,ContrastSNR,FWHM_px,AxisRatio,Crowded,Saturated,UsableForTracking,CameraX,CameraY,CameraZ,CatalogID,Residual_arcsec");
                for(int i=0;i<r.Stars.Length;i++)
                {
                    Observation o=r.Stars[i];Match m;byObs.TryGetValue(i,out m);
                    writer.WriteLine(string.Join(",",new[]{(i+1).ToString(),Number(o.Xpx),Number(o.Ypx),Number(o.FluxDN),Number(o.ContrastSNR),
                        Number(o.Fwhm),Number(o.AxisRatio),o.Crowded?"1":"0",o.Saturated?"1":"0",o.Usable?"1":"0",
                        Number(o.Ray.X),Number(o.Ray.Y),Number(o.Ray.Z),m==null?"":m.CatalogID.ToString(),m==null?"":Number(m.ErrorArcsec)}));
                }
            }
        }
        private void DrawEstimatorControls(bool wasEnabled)
        {
            autoSolve=GUILayout.Toggle(autoSolve,"Live optical attitude (background worker)");
            GUI.enabled=wasEnabled && !Busy && !savePending && !solveNext;
            bool enabled=GUILayout.Toggle(trackingEnabled,"Tracking mode (automatic reacquisition)");
            if(enabled!=trackingEnabled){trackingEnabled=enabled;history=null;assistedSinceBlind=0;roiSinceFull=0;}
            bool assisted=GUILayout.Toggle(mekfAssistEnabled,"MEKF-assisted star matching");
            if(assisted!=mekfAssistEnabled){mekfAssistEnabled=assisted;assistedSinceBlind=0;roiSinceFull=0;}
            bool roi=GUILayout.Toggle(roiEnabled,"Predictive ROI centroid detection");
            if(roi!=roiEnabled){roiEnabled=roi;roiSinceFull=0;}
            roiCompareFullFrame=GUILayout.Toggle(roiCompareFullFrame,"Compare ROI with full frame (slow validation)");
            bool log=GUILayout.Toggle(logLiveMeasurements,"Log completed estimates (CSV)");
            if(log!=logLiveMeasurements){logLiveMeasurements=log;liveLogPath=null;}
            GUI.enabled=wasEnabled;
            GUILayout.Label(estimateStatus);
            if(latest!=null)
            {
                GUILayout.Label(string.Format(CultureInfo.InvariantCulture,"Frame {0} | UT {1:F3} | processing {2:F2} s",latest.Frame,latest.UT,latest.ProcessingSeconds));
                if(latest.Sol!=null)
                {
                    Solution s=latest.Sol;
                    GUILayout.Label(string.Format(CultureInfo.InvariantCulture,"Detector {0} | {1} | {2} ROI windows",latest.DetectorMode,latest.RoiStatus,latest.RoiWindows));
                    GUILayout.Label(string.Format(CultureInfo.InvariantCulture,"Detection {0:F3} s | solve {1:F3} s | {2}",latest.DetectionSeconds,s.ElapsedSeconds,s.TrackingStatus));
                    if(s.Mode=="MEKF_TRACKING" && s.Solved)
                        GUILayout.Label(string.Format(CultureInfo.InvariantCulture,"MEKF: {0} IDs | 3-sigma {1:F1} arcsec | gate {2:F1} px",
                            s.MekfConfirmed,s.MekfPrior3SigmaArcsec,s.MekfMaxGatePx));
                    else if(mekfAssistEnabled&&s.MekfStatus!="MEKF_DISABLED")
                        GUILayout.Label("MEKF: "+s.MekfStatus);
                    if(s.Mode=="TRACKING" && s.Solved)
                        GUILayout.Label(string.Format(CultureInfo.InvariantCulture,"{0} prior IDs | {1} | correction {2:F3} deg",s.PriorMatches,s.Prediction,s.PredictionCorrectionDeg));
                }
                if(latest.Sol!=null && latest.Sol.Solved)
                {
                    Q4 q=latest.Sol.CameraToGalaxy;
                    GUILayout.Label(string.Format(CultureInfo.InvariantCulture,"q [w x y z] = [{0:F7}, {1:F7}, {2:F7}, {3:F7}]",q.W,q.X,q.Y,q.Z));
                }
            }
            GUILayout.BeginHorizontal();
            GUI.enabled=wasEnabled && imageValid && !Busy && !savePending && !solveNext;
            if(GUILayout.Button("Solve next frame"))solveNext=true;
            if(GUILayout.Button("Save PNG + solve")){saveEstimatePending=true;savePending=true;}
            GUI.enabled=wasEnabled;
            GUILayout.EndHorizontal();
            GUI.enabled=wasEnabled && imageValid && !Busy && !savePending && !solveNext;
            if(GUILayout.Button("Force lost-in-space acquisition")){history=null;forceBlindNext=true;solveNext=true;}
            GUI.enabled=wasEnabled;
        }
        // Main-thread sensor API. Timestamp is acquisition UT, not completion UT.
        // Consumers must choose maximum permissible age based on vehicle dynamics.
        public bool TryGetOpticalAttitude(double maxAgeSeconds,out Q4 cameraToGalaxy,out double measurementUT)
        {
            cameraToGalaxy=new Q4(double.NaN,double.NaN,double.NaN,double.NaN);measurementUT=double.NaN;
            if(!panelOpen || !IsActiveVessel() || vessel.packed || latest==null || latest.Sol==null || !latest.Sol.Solved || latest.Failure!=null || !(maxAgeSeconds>=0))return false;
            double age=Planetarium.GetUniversalTime()-latest.UT;
            if(age<0 || age>maxAgeSeconds)return false;
            cameraToGalaxy=latest.Sol.CameraToGalaxy;measurementUT=latest.UT;return true;
        }
    }
}
