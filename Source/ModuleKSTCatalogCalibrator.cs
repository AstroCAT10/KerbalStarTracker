using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

namespace KerbalStarTracker
{
    // Ground calibration ONLY. Does not move the spacecraft, player camera or skybox.
    // Install this additional PartModule temporarily on the existing KST part.
    public sealed class ModuleKSTCatalogCalibrator : PartModule
    {
        [KSPField] public int calibrationPixels = 1024;
        [KSPField] public float calibrationFovDeg = 20f;
        [KSPField] public float calibrationSpacingDeg = 10f;
        [KSPField] public float calibrationFramesPerSecond = 3f;
        [KSPField] public int calibrationFrameLimit = 0; // 0 = entire sphere
        [KSPField(guiActive = true, guiName = "Catalog scan")]
        public string calibrationStatus = "Idle";

        private sealed class View
        {
            public float Lat, Lon;
            public Quaternion CameraToGalaxy;
            public string Kind;
        }

        private static ModuleKSTCatalogCalibrator owner;
        private Coroutine loop;
        private bool running;
        private int completed, planned;
        private string directory;
        private StreamWriter manifest;
        private GameObject camObject;
        private Camera cam;
        private Skybox camSkybox;
        private RenderTexture detector;
        private Texture2D cpu;

        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        private static string F(double d) { return d.ToString("R", Inv); }
        private bool Active()
        {
            return HighLogic.LoadedSceneIsFlight && vessel != null &&
                vessel == FlightGlobals.ActiveVessel && vessel.loaded;
        }

        public override void OnStart(StartState state)
        {
            base.OnStart(state);
            if (HighLogic.LoadedSceneIsFlight) SetEvents(false);
        }

        [KSPEvent(guiActive = true, guiName = "Start star catalog calibration", active = true)]
        public void StartCalibration()
        {
            if (!Active() || running) return;
            if (owner != null && owner != this)
            {
                calibrationStatus = "Another catalog scan is running"; return;
            }
            if (vessel.packed)
            {
                calibrationStatus = "Unpack vessel first (1x flight)"; return;
            }
            if (calibrationPixels < 64 || calibrationPixels > 4096 ||
                calibrationFovDeg < 5f || calibrationFovDeg > 90f ||
                calibrationSpacingDeg < 2f ||
                calibrationSpacingDeg > calibrationFovDeg * 0.5f ||
                calibrationFramesPerSecond <= 0 || calibrationFrameLimit < 0)
            {
                calibrationStatus = "Invalid config (2 deg <= spacing <= half FOV)"; return;
            }
            try
            {
                List<View> views = MakeViews(calibrationSpacingDeg);
                int fullCount = views.Count;
                bool partial = calibrationFrameLimit > 0 && calibrationFrameLimit < fullCount;
                if (partial) views.RemoveRange(calibrationFrameLimit, views.Count-calibrationFrameLimit);
                View first = views[0];
                views.Add(new View { Lat=first.Lat, Lon=first.Lon,
                    CameraToGalaxy=first.CameraToGalaxy, Kind="REPEAT" });
                planned = views.Count;
                completed = 0;
                directory = Path.Combine(KSPUtil.ApplicationRootPath, "Screenshots",
                    "KerbalStarTracker", "Calibration",
                    DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",Inv) + "_" +
                    GetInstanceID());
                Directory.CreateDirectory(directory);
                manifest = new StreamWriter(Path.Combine(directory,"manifest.csv"),false);
                manifest.AutoFlush = true;
                manifest.WriteLine("FrameID,ImageFile,Kind,Width,Height,VerticalFOV_deg,Lat_deg,Lon_deg,UT_s,R11,R12,R13,R21,R22,R23,R31,R32,R33");
                File.WriteAllText(Path.Combine(directory,"session.txt"),
                    "Frame=GalaxyCubeControl local axes; camera axes +X right,+Y up,+Z forward\n" +
                    "R columns are camera right/up/forward expressed in galaxy axes\n" +
                    "MATLAB pixels 1-based with Y down; no scene occlusion\n" +
                    "Pixels="+calibrationPixels+"\nFOV_deg="+F(calibrationFovDeg)+
                    "\nRequestedSpacing_deg="+F(calibrationSpacingDeg)+
                    "\nFullScanViews="+fullCount+"\nExpectedFrames="+planned+
                    "\nPartialTest="+partial+"\n");
                owner = this;
                running = true;
                SetEvents(true);
                calibrationStatus = "Starting " + planned + " frames";
                Debug.Log("[KSTCatalog] Calibration directory: " + directory);
                loop = StartCoroutine(Scan(views,partial));
            }
            catch (Exception e)
            {
                Debug.LogError("[KSTCatalog] Start failed: "+e);
                Finish("Failed: see KSP.log");
            }
        }

        [KSPEvent(guiActive = true, guiName = "Cancel star catalog calibration", active = false)]
        public void CancelCalibration()
        {
            if (!running) return;
            if (loop != null) { StopCoroutine(loop); loop=null; }
            Finish("Cancelled ("+completed+"/"+planned+")");
        }

        private void SetEvents(bool busy)
        {
            Events[nameof(StartCalibration)].active = !busy;
            Events[nameof(CancelCalibration)].active = busy;
        }

        private static List<View> MakeViews(float spacing)
        {
            // Latitude rings; ring count ensures <= spacing in latitude.
            // Number per ring scales with circumference. All poses in galaxy axes.
            var views = new List<View>();
            int intervals = Mathf.CeilToInt(180f/spacing);
            for (int j=0; j<=intervals; ++j)
            {
                float lat = -90f + j*180f/intervals;
                float cosLat = Mathf.Cos(lat*Mathf.Deg2Rad);
                int count = (j==0 || j==intervals) ? 1 :
                    Mathf.Max(1,Mathf.CeilToInt(360f*cosLat/spacing));
                for (int k=0;k<count;k++)
                {
                    float lon = (k + (j%2)*0.5f)*360f/count;
                    float phi=lat*Mathf.Deg2Rad, lambda=lon*Mathf.Deg2Rad;
                    Vector3 forward = new Vector3(
                        Mathf.Cos(phi)*Mathf.Sin(lambda), Mathf.Sin(phi),
                        Mathf.Cos(phi)*Mathf.Cos(lambda));
                    // Explicit pole handling avoids colinear LookRotation vectors.
                    Vector3 up = Mathf.Abs(Vector3.Dot(forward,Vector3.up))>0.98f
                        ? Vector3.forward : Vector3.up;
                    views.Add(new View { Lat=lat,Lon=lon,
                        CameraToGalaxy=Quaternion.LookRotation(forward,up), Kind="SCAN" });
                }
            }
            return views;
        }

        private IEnumerator Scan(List<View> views,bool partial)
        {
            var end = new WaitForEndOfFrame();
            float next=0f;
            string error=null;
            float waitStart=Time.realtimeSinceStartup;
            while (running && completed<views.Count)
            {
                yield return end;
                if (!Active() || vessel.packed) { error="Stopped: vessel changed or packed"; break; }
                float now=Time.realtimeSinceStartup;
                if (now<next) continue;
                Camera source = ScaledCamera.Instance==null ? null : ScaledCamera.Instance.galaxyCamera;
                if (source==null || GalaxyCubeControl.Instance==null)
                {
                    calibrationStatus="Waiting for galaxy camera/cube";
                    if (now-waitStart>20f) { error="Galaxy camera/cube unavailable"; break; }
                    continue;
                }
                waitStart=now;
                try
                {
                    EnsureCamera();
                    Capture(source,GalaxyCubeControl.Instance.transform.rotation,
                        views[completed],completed+1);
                    completed++;
                    calibrationStatus=completed+"/"+planned+" frames";
                }
                catch(Exception e)
                {
                    Debug.LogError("[KSTCatalog] Frame failed: "+e);
                    error="Failed: see KSP.log"; break;
                }
                // Time between starts is at least the requested interval.
                next=now+1f/calibrationFramesPerSecond;
            }
            loop=null;
            if (error!=null) Finish(error);
            else if (running && completed==views.Count)
            {
                try
                {
                    manifest.Flush();
                    // Completion marker exists only after every manifest row was written.
                    File.WriteAllText(Path.Combine(directory,partial?"TEST_COMPLETE.txt":"COMPLETE.txt"),
                        completed.ToString(Inv)+" frames, including one closure image\n");
                    Finish(partial?"Test complete: "+completed+" frames":"Complete: "+completed+" frames");
                }
                catch(Exception e)
                {
                    Debug.LogError("[KSTCatalog] Completion failed: "+e);
                    Finish("Failed: see KSP.log");
                }
            }
            else Finish("Stopped");
        }

        private void EnsureCamera()
        {
            if (detector==null)
            {
                detector=new RenderTexture(calibrationPixels,calibrationPixels,24,RenderTextureFormat.ARGB32);
                detector.name="KST catalog detector";
                detector.antiAliasing=1;
                detector.useMipMap=false;
                detector.autoGenerateMips=false;
                detector.filterMode=FilterMode.Point;
            }
            if(!detector.IsCreated() && !detector.Create())
                throw new InvalidOperationException("Cannot create calibration RenderTexture");
            if(cam==null)
            {
                camObject=new GameObject("KST catalog calibration camera");
                cam=camObject.AddComponent<Camera>();
                cam.enabled=false;
                camSkybox=camObject.AddComponent<Skybox>();
                camSkybox.enabled=false;
            }
            if(cpu==null) cpu=new Texture2D(calibrationPixels,calibrationPixels,TextureFormat.RGB24,false);
        }

        private void Capture(Camera source,Quaternion galaxyToWorld,View view,int id)
        {
            // Same optical rendering settings as Phase 1. No modification of source.
            cam.CopyFrom(source);
            cam.enabled=false;
            cam.targetTexture=detector;
            cam.rect=new Rect(0,0,1,1);
            cam.orthographic=false;
            cam.fieldOfView=calibrationFovDeg;
            cam.aspect=1;
            cam.allowMSAA=false;
            cam.allowHDR=false;
            cam.usePhysicalProperties=false;
            cam.transform.position=source.transform.position;
            cam.transform.rotation=galaxyToWorld*view.CameraToGalaxy;
            cam.ResetWorldToCameraMatrix();
            cam.ResetProjectionMatrix();
            cam.ResetCullingMatrix();
            Skybox stock=source.GetComponent<Skybox>();
            camSkybox.enabled=stock!=null && stock.enabled;
            camSkybox.material=stock==null ? null : stock.material;
            if(cam.clearFlags==CameraClearFlags.Depth || cam.clearFlags==CameraClearFlags.Nothing)
            {
                cam.clearFlags=CameraClearFlags.SolidColor;
                cam.backgroundColor=Color.black;
            }

            // Measure the actually assigned relative pose at the same capture instant.
            Quaternion q=Quaternion.Inverse(galaxyToWorld)*cam.transform.rotation;
            Vector3 r=q*Vector3.right, u=q*Vector3.up, f=q*Vector3.forward;
            double ut=Planetarium.GetUniversalTime();
            RenderTexture previous=RenderTexture.active;
            byte[] png;
            try
            {
                cam.Render();
                RenderTexture.active=detector;
                cpu.ReadPixels(new Rect(0,0,calibrationPixels,calibrationPixels),0,0);
                cpu.Apply(false,false);
                png=ImageConversion.EncodeToPNG(cpu);
            }
            finally { RenderTexture.active=previous; }
            string filename="frame_"+id.ToString("D5",Inv)+".png";
            File.WriteAllBytes(Path.Combine(directory,filename),png);
            // Matrix entries in row-major order. Columns r/u/f; camera -> galaxy.
            manifest.WriteLine(string.Join(",",new[]{
                id.ToString(Inv),filename,view.Kind,calibrationPixels.ToString(Inv),
                calibrationPixels.ToString(Inv),F(calibrationFovDeg),F(view.Lat),F(view.Lon),F(ut),
                F(r.x),F(u.x),F(f.x),F(r.y),F(u.y),F(f.y),F(r.z),F(u.z),F(f.z)}));
        }

        private void Finish(string status)
        {
            running=false;
            if (owner==this) owner=null;
            if(manifest!=null)
            {
                try { manifest.Dispose(); } catch(Exception e) { Debug.LogError("[KSTCatalog] "+e); }
                manifest=null;
            }
            if(cam!=null) cam.targetTexture=null;
            if(camObject!=null) Destroy(camObject);
            camObject=null; cam=null; camSkybox=null;
            if(detector!=null) { detector.Release(); Destroy(detector); detector=null; }
            if(cpu!=null) { Destroy(cpu); cpu=null; }
            calibrationStatus=status;
            if(HighLogic.LoadedSceneIsFlight && Events!=null) SetEvents(false);
            Debug.Log("[KSTCatalog] "+status+"; "+(directory??"no directory"));
        }
        private void Update() { if(running && !Active()) CancelCalibration(); }
        private void OnDisable() { if(running) CancelCalibration(); }
        private void OnDestroy() { if(running) CancelCalibration(); }
    }
}
