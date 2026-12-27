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
        [KSPField] public string patternIndexRelativePath="GameData/KerbalStarTracker/PluginData/KST_pattern_index.bin";
        [KSPField(guiActive=true,guiName="Optical attitude")] public string estimateStatus="Not acquired";

        private bool autoSolve,solveNext,saveEstimatePending;
        private float nextSolveAt;
        private Task<FrameResult> running;
        private CancellationTokenSource cancel;
        private FrameResult latest;
        private bool Busy { get { return running!=null; } }
        private sealed class FrameResult
        {
            public Solution Sol;
            public int Frame,Width,Height,Detected,Usable;
            public double UT,VerticalFov;
            public float CaptureRealtime;
            public double ProcessingSeconds;
            public string ImageFile,Failure;
            public Observation[] Stars;
        }
        private void ResetEstimator()
        {
            InvalidateEstimator();
            autoSolve=false;
            nextSolveAt=0;
            estimateStatus="Not acquired";
        }
        private void InvalidateEstimator()
        {
            solveNext=false;saveEstimatePending=false;latest=null;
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
            string path=Path.Combine(KSPUtil.ApplicationRootPath,patternIndexRelativePath);
            var snap=new FrameResult {Frame=frameCount,UT=frameUT,Width=w,Height=h,VerticalFov=frameVerticalFov,
                CaptureRealtime=Time.realtimeSinceStartup,ImageFile=imageFile};
            cancel=new CancellationTokenSource();
            CancellationToken token=cancel.Token;
            estimateStatus="Solving frame "+frameCount;
            // Static worker call: no captured Part, Camera, Transform, Vessel or truth quaternion.
            running=Task.Run(()=>ProcessFrame(rgb,path,snap,token));
        }
        private static FrameResult ProcessFrame(byte[] rgb,string path,FrameResult snap,CancellationToken token)
        {
            var timer=System.Diagnostics.Stopwatch.StartNew();
            try
            {
                token.ThrowIfCancellationRequested();
                KSTCatalog cat=KSTCatalog.LoadShared(path);
                token.ThrowIfCancellationRequested();
                double hfov=2*Math.Atan((double)snap.Width/snap.Height*Math.Tan(snap.VerticalFov*Math.PI/360))*180/Math.PI;
                if(Math.Abs(cat.VerticalFov-snap.VerticalFov)>1e-3||Math.Abs(cat.HorizontalFov-hfov)>1e-3)
                    throw new InvalidDataException("Index FOV does not match optical camera; rebuild index/calibrate");
                Detection d=KSTCentroid.Detect(rgb,snap.Width,snap.Height,snap.VerticalFov,token);
                snap.Detected=d.Stars.Count;foreach(Observation o in d.Stars)if(o.Usable)snap.Usable++;
                snap.Stars=d.Stars.ToArray();
                snap.Sol=new KSTSolver(cat).Solve(snap.Stars,token);
            }
            catch(OperationCanceledException){snap.Failure="CANCELED";}
            catch(Exception ex){snap.Failure="ERROR: "+ex.Message;}
            finally{snap.ProcessingSeconds=timer.Elapsed.TotalSeconds;}
            return snap;
        }
        private void PollEstimator()
        {
            if(running==null || !running.IsCompleted)return;
            bool discard=cancel.IsCancellationRequested || !panelOpen || !IsActiveVessel() || vessel.packed;
            FrameResult result=null;
            try {result=running.GetAwaiter().GetResult();}
            catch(Exception ex){if(!discard)estimateStatus="Estimator error: "+ex.Message;}
            finally{running=null;cancel.Dispose();cancel=null;}
            if(discard || result==null)return;
            latest=result;
            Solution sol=result.Sol;
            estimateStatus=result.Failure??sol.Status;
            if(sol!=null && sol.Solved)
                estimateStatus=string.Format(CultureInfo.InvariantCulture,"SOLVED: {0}/{1}, {2:F2} arcsec",sol.Matched,sol.Observed,sol.RMSArcsec);
            if(result.Failure!=null)Debug.LogWarning("[KerbalStarTracker] "+result.Failure);
            if(result.ImageFile!=null)
            {
                try {WriteEstimate(result);}
                catch(Exception ex){Debug.LogError("[KerbalStarTracker] Estimate sidecar: "+ex);estimateStatus+=" (CSV failed)";}
            }
        }
        private static string Quote(string s) {return "\""+(s??"").Replace("\"","\"\"")+"\"";}
        private static void WriteEstimate(FrameResult r)
        {
            Solution s=r.Sol??new Solution {Status="ERROR"};
            Q4 q=s.CameraToGalaxy;
            string header="ImageFile,FrameID,UT_s,Width,Height,VerticalFOV_deg,ReferenceFrame,Status,Solved,Detected,Usable,Observed,Matched,RMS_arcsec,qw,qx,qy,qz,GeometryCondition,SeedPairsAttempted,SkippedLargeBins,Hypotheses,Refined,RunnerUpInliers,Processing_s,Solver_s";
            string row=string.Join(",",new[]{Quote(Path.GetFileName(r.ImageFile)),r.Frame.ToString(CultureInfo.InvariantCulture),Number(r.UT),
                r.Width.ToString(),r.Height.ToString(),Number(r.VerticalFov),Quote("GalaxyCubeControl local axes"),Quote(r.Failure??s.Status),s.Solved?"1":"0",
                r.Detected.ToString(),r.Usable.ToString(),s.Observed.ToString(),s.Matched.ToString(),Number(s.RMSArcsec),
                Number(q.W),Number(q.X),Number(q.Y),Number(q.Z),Number(s.GeometryCondition),
                s.SeedPairsAttempted.ToString(),s.SkippedLargeBins.ToString(),s.Hypotheses.ToString(),s.Refined.ToString(),s.RunnerUpInliers.ToString(),
                Number(r.ProcessingSeconds),Number(s.ElapsedSeconds)});
            File.WriteAllText(Path.ChangeExtension(r.ImageFile,".estimate.csv"),header+Environment.NewLine+row+Environment.NewLine);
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
                        Number(o.Fwhm),Number(o.AxisRatio),o.Crowded?"1":"0",o.Saturated?"1":"0",(!o.Crowded && !o.Saturated)?"1":"0",
                        Number(o.Ray.X),Number(o.Ray.Y),Number(o.Ray.Z),m==null?"":m.CatalogID.ToString(),m==null?"":Number(m.ErrorArcsec)}));
                }
            }
        }
        private void DrawEstimatorControls(bool wasEnabled)
        {
            autoSolve=GUILayout.Toggle(autoSolve,"Live optical attitude (background worker)");
            GUILayout.Label(estimateStatus);
            if(latest!=null)
            {
                GUILayout.Label(string.Format(CultureInfo.InvariantCulture,"Frame {0} | UT {1:F3} | processing {2:F2} s",latest.Frame,latest.UT,latest.ProcessingSeconds));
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
