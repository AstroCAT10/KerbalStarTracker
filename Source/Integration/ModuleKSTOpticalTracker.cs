using System;
using System.Collections;
using System.Globalization;
using System.IO;
using UnityEngine;

namespace KerbalStarTracker
{
    /// <summary>Optical image acquisition with optional, evaluation-only pose logging.</summary>
    public sealed partial class ModuleKSTOpticalTracker : PartModule
    {
        [KSPField] public int detectorPixels = 1024;
        [KSPField] public float fieldOfViewDegrees = 20f;
        [KSPField] public float framesPerSecond = 5f;
        [KSPField] public string opticalTransformName = "opticalOrigin";
        [KSPField] public Vector3 boresightEuler = Vector3.zero;
        // Validation only; never passed into the star identification solver.
        // Can also be toggled in the camera window before saving an image.
        [KSPField] public bool saveGroundTruth = false;

        [KSPField(guiActive = true, guiName = "Tracker")]
        public string trackerStatus = "Off";

        private Camera opticalCamera;
        private GameObject cameraObject;
        private RenderTexture detector;
        private Skybox cameraSkybox;
        private Transform opticalOrigin;
        private Coroutine imagingLoop;
        private bool panelOpen;
        private bool imageValid;
        private bool savePending;
        private int frameCount;
        private double frameUT;
        // This snapshot belongs to the exact RenderTexture frame being captured.
        private bool frameTruthRequested;
        private bool frameTruthValid;
        private Quaternion frameCameraToGalaxy;
        private Quaternion framePartToGalaxy;
        private int frameWidth, frameHeight;
        private float frameVerticalFov;
        private string captureStatus = "";
        private Rect window = new Rect(250, 100, 416, 730);

        public override void OnStart(StartState state)
        {
            base.OnStart(state);
            if (!HighLogic.LoadedSceneIsFlight) return;
            detectorPixels = Mathf.Clamp(detectorPixels, 64, 4096);
            fieldOfViewDegrees = Mathf.Clamp(fieldOfViewDegrees, 1f, 120f);
            framesPerSecond = Mathf.Clamp(framesPerSecond, 0.1f, 30f);
            opticalOrigin = string.IsNullOrEmpty(opticalTransformName)
                ? null : part.FindModelTransform(opticalTransformName);
            if (opticalOrigin == null)
                Debug.Log("[KerbalStarTracker] No optical marker; using part-local axes.");
            Debug.Log("[KerbalStarTracker] Optical module ready on " + part.name);
        }

        [KSPEvent(guiActive = true, guiName = "Open star tracker camera", active = true)]
        public void ToggleCamera()
        {
            if (panelOpen) CloseCamera();
            else if (IsActiveVessel()) OpenCamera();
        }

        private bool IsActiveVessel()
        {
            return HighLogic.LoadedSceneIsFlight && vessel != null &&
                   vessel == FlightGlobals.ActiveVessel && vessel.loaded;
        }

        private void OpenCamera()
        {
            panelOpen = true;
            dashboardHidePreview = false;
            imageValid = false;
            savePending = false;
            frameCount = 0;
            ResetEstimator();
            ResetSceneDiagnostics();
            captureStatus = "";
            trackerStatus = "Waiting for galaxy camera";
            Events[nameof(ToggleCamera)].guiName = "Close star tracker camera";
            imagingLoop = StartCoroutine(ImageLoop());
        }

        private IEnumerator ImageLoop()
        {
            // Let KSP update its skybox and flight cameras first. Do not render
            // from OnGUI or from the source camera's own render callbacks.
            var endOfFrame = new WaitForEndOfFrame();
            float nextFrame = 0f;
            while (panelOpen)
            {
                yield return endOfFrame;
                if (!IsActiveVessel()) break;
                if (vessel.packed)
                {
                    imageValid = false;
                    trackerStatus = "Paused: vessel on rails";
                    continue;
                }
                float now = Time.realtimeSinceStartup;
                if (now < nextFrame && !savePending && !solveNext) continue;
                nextFrame = now + 1f / framesPerSecond;
                try
                {
                    Camera source = ScaledCamera.Instance == null
                        ? null : ScaledCamera.Instance.galaxyCamera;
                    if (source == null)
                    {
                        imageValid = false;
                        trackerStatus = "Waiting for galaxy camera";
                        continue;
                    }
                    EnsureCamera();
                    if (frameCount == 0)
                        Debug.Log("[KerbalStarTracker] Galaxy source: " + source.name +
                            "; cullingMask=" + source.cullingMask + "; clearFlags=" + source.clearFlags);
                    RenderImage(source);
                    imageValid = true;
                    frameCount++;
                    trackerStatus = "Imaging (" + frameSceneMode + ")";
                    if (savePending)
                    {
                        savePending = false;
                        CapturePng();
                    }
                    // Pixel-only estimation on the exact frame most recently rendered.
                    MaybeSolveFrame(now);
                }
                catch (Exception error)
                {
                    imageValid = false;
                    savePending = false;
                    InvalidateEstimator();
                    trackerStatus = "Error: see KSP.log; reopen to retry";
                    Debug.LogError("[KerbalStarTracker] " + error);
                    break;
                }
            }
            imagingLoop = null;
        }

        private void EnsureCamera()
        {
            if (detector == null)
            {
                detector = new RenderTexture(detectorPixels, detectorPixels, 24,
                    RenderTextureFormat.ARGB32);
                detector.name = "KST detector";
                detector.antiAliasing = 1;
                detector.useMipMap = false;
                detector.autoGenerateMips = false;
                detector.filterMode = FilterMode.Point;
            }
            if (!detector.IsCreated() && !detector.Create())
                throw new InvalidOperationException("Cannot allocate detector texture.");
            if (opticalCamera == null)
            {
                cameraObject = new GameObject("KST offscreen optical camera");
                opticalCamera = cameraObject.AddComponent<Camera>();
                opticalCamera.enabled = false;
                cameraSkybox = cameraObject.AddComponent<Skybox>();
                cameraSkybox.enabled = false;
            }
        }

        private void RenderImage(Camera source)
        {
            // True orientation is required to mount the simulated optics.
            // Optional pose logging is evaluation-only and separate from the image.
            Transform mount = opticalOrigin == null ? part.transform : opticalOrigin;
            Quaternion boresight = mount.rotation * Quaternion.Euler(boresightEuler);

            // Copy the stock galaxy camera's rendering settings/layer mask, NOT its
            // GameObject, scripts or orientation. The galaxy has its own coordinate
            // origin/scale; use the source camera's position for the distant sky.
            opticalCamera.CopyFrom(source);
            opticalCamera.enabled = false;
            opticalCamera.targetTexture = detector;
            opticalCamera.rect = new Rect(0f, 0f, 1f, 1f);
            opticalCamera.orthographic = false;
            opticalCamera.fieldOfView = fieldOfViewDegrees;
            opticalCamera.aspect = 1f;
            opticalCamera.allowMSAA = false;
            opticalCamera.allowHDR = false;
            opticalCamera.usePhysicalProperties = false;
            opticalCamera.transform.position = source.transform.position;
            opticalCamera.transform.rotation = boresight;
            opticalCamera.ResetWorldToCameraMatrix();
            opticalCamera.ResetProjectionMatrix();
            opticalCamera.ResetCullingMatrix();

            // Some Unity skyboxes use a component on the source camera; others
            // use a scene mesh cube or RenderSettings.skybox. Preserve either.
            Skybox stockSkybox = source.GetComponent<Skybox>();
            cameraSkybox.enabled = stockSkybox != null && stockSkybox.enabled;
            cameraSkybox.material = stockSkybox == null ? null : stockSkybox.material;
            if (opticalCamera.clearFlags == CameraClearFlags.Depth ||
                opticalCamera.clearFlags == CameraClearFlags.Nothing)
            {
                opticalCamera.clearFlags = CameraClearFlags.SolidColor;
                opticalCamera.backgroundColor = Color.black;
            }

            // Snapshot the pose and time AFTER configuring the real render camera,
            // immediately BEFORE rendering. Do not query transforms later in CapturePng.
            frameUT = Planetarium.GetUniversalTime();
            frameWidth = detector.width;
            frameHeight = detector.height;
            frameVerticalFov = opticalCamera.fieldOfView;
            frameTruthRequested = savePending && saveGroundTruth;
            frameTruthValid = false;
            if (frameTruthRequested) SnapshotGroundTruth();

            RenderTexture previous = RenderTexture.active;
            try
            {
                // Preserve the original, calibrated galaxy image and projection.
                opticalCamera.Render();
                // Render foreground celestial geometry into the SAME texture.
                // Camera/part transforms are used for rendering only.
                frameSceneMode = RenderCelestialPasses(source, mount, boresight);
            }
            finally { RenderTexture.active = previous; }
        }

        private void SnapshotGroundTruth()
        {
            try
            {
                if (GalaxyCubeControl.Instance == null)
                {
                    Debug.LogWarning("[KerbalStarTracker] Galaxy reference unavailable; not logging pose.");
                    return;
                }

                // Same celestial frame and same rotation direction as the calibration
                // manifest and MATLAB solver: r_galaxy = R_cameraToGalaxy * b_camera.
                Quaternion worldToGalaxy = Quaternion.Inverse(
                    GalaxyCubeControl.Instance.transform.rotation);

                // Actual render-camera orientation includes opticalOrigin AND
                // configured boresightEuler. The physical part orientation may differ.
                frameCameraToGalaxy = NormalizeCanonical(
                    worldToGalaxy * opticalCamera.transform.rotation);
                framePartToGalaxy = NormalizeCanonical(
                    worldToGalaxy * part.transform.rotation);
                frameTruthValid = true;
            }
            catch (Exception error)
            {
                frameTruthValid = false;
                Debug.LogWarning("[KerbalStarTracker] Pose snapshot unavailable: " + error);
            }
        }

        private static Quaternion NormalizeCanonical(Quaternion q)
        {
            float norm = Mathf.Sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
            if (norm <= 0f || float.IsNaN(norm) || float.IsInfinity(norm))
                throw new InvalidOperationException("Invalid validation quaternion");
            float scale = (q.w < 0f ? -1f : 1f) / norm;
            return new Quaternion(q.x*scale, q.y*scale, q.z*scale, q.w*scale);
        }

        private static string Number(double x)
        {
            return x.ToString("R", CultureInfo.InvariantCulture);
        }

        private void WriteTruthSidecar(string imageFile)
        {
            if (!frameTruthRequested || !frameTruthValid) return;
            // One independent sidecar per PNG: no shared CSV synchronization and
            // no chance of confusing multiple captures or multiple tracker parts.
            string truthFile = Path.ChangeExtension(imageFile, ".truth.csv");
            string header = "ImageFile,FrameID,UT_s,Width,Height,VerticalFOV_deg," +
                "ReferenceFrame,CameraQw,CameraQx,CameraQy,CameraQz," +
                "PartQw,PartQx,PartQy,PartQz,RenderMode";
            string row = string.Join(",", new[] {
                Path.GetFileName(imageFile), frameCount.ToString(CultureInfo.InvariantCulture),
                Number(frameUT), frameWidth.ToString(CultureInfo.InvariantCulture),
                frameHeight.ToString(CultureInfo.InvariantCulture), Number(frameVerticalFov),
                "GalaxyCubeControl local axes",
                Number(frameCameraToGalaxy.w), Number(frameCameraToGalaxy.x),
                Number(frameCameraToGalaxy.y), Number(frameCameraToGalaxy.z),
                Number(framePartToGalaxy.w), Number(framePartToGalaxy.x),
                Number(framePartToGalaxy.y), Number(framePartToGalaxy.z), frameSceneMode
            });
            File.WriteAllText(truthFile, header + Environment.NewLine + row + Environment.NewLine);
            Debug.Log("[KerbalStarTracker] Saved validation pose: " + truthFile);
        }

        // CPU readback happens only on request in Phase 1. In Phase 2 this
        // texture-to-pixels boundary is where centroiding code will be attached.
        private void CapturePng()
        {
            if (!imageValid || detector == null) return;
            Texture2D pixels = null;
            RenderTexture previous = RenderTexture.active;
            try
            {
                pixels = new Texture2D(detectorPixels, detectorPixels,
                    TextureFormat.RGB24, false);
                RenderTexture.active = detector;
                pixels.ReadPixels(new Rect(0, 0, detectorPixels, detectorPixels), 0, 0);
                pixels.Apply(false, false);
                byte[] png = ImageConversion.EncodeToPNG(pixels);
                string folder = Path.Combine(KSPUtil.ApplicationRootPath,
                    "Screenshots", "KerbalStarTracker");
                Directory.CreateDirectory(folder);
                string stamp = DateTime.UtcNow.ToString("yyyyMMdd_HHmmss_fff",
                    CultureInfo.InvariantCulture);
                string file = Path.Combine(folder, "KST_" + stamp + "_" +
                    GetInstanceID() + "_" + frameCount + ".png");
                File.WriteAllBytes(file, png);
                captureStatus = "Saved " + Path.GetFileName(file);
                if (frameTruthRequested)
                {
                    if (frameTruthValid)
                    {
                        try
                        {
                            WriteTruthSidecar(file);
                            captureStatus += " (+ truth)";
                        }
                        catch (Exception truthError)
                        {
                            // Preserve the successfully saved PNG even if logging fails.
                            captureStatus += " (truth save failed)";
                            Debug.LogError("[KerbalStarTracker] Pose sidecar error: " + truthError);
                        }
                    }
                    else captureStatus += " (truth unavailable)";
                }
                if (saveEstimatePending)
                {
                    // Use the same CPU texture that was encoded as PNG.
                    StartEstimator(pixels, file);
                }
                Debug.Log("[KerbalStarTracker] Saved optical frame: " + file +
                    " (UT " + frameUT.ToString("F3", CultureInfo.InvariantCulture) + ")");
            }
            catch (Exception error)
            {
                captureStatus = "Capture failed; see KSP.log";
                Debug.LogError("[KerbalStarTracker] Capture error: " + error);
            }
            finally
            {
                RenderTexture.active = previous;
                saveEstimatePending = false;
                if (pixels != null) Destroy(pixels);
            }
        }

        private void Update()
        {
            if (panelOpen && !IsActiveVessel()) CloseCamera();
            if (panelOpen && vessel != null && vessel.packed) InvalidateEstimator();
            PollEstimator();
        }

        private void OnGUI()
        {
            if (!panelOpen || !IsActiveVessel() || dashboardHidePreview) return;
            window = GUILayout.Window(GetInstanceID(), window, DrawWindow,
                "KST-01 | Optical star tracker", GUILayout.Width(416));
        }

        private void DrawWindow(int id)
        {
            GUILayout.Label(string.Format(CultureInfo.InvariantCulture,
                "{0} x {0} | {1:F1} deg | {2:F1} Hz target",
                detectorPixels, fieldOfViewDegrees, framesPerSecond));
            Rect imageRect = GUILayoutUtility.GetRect(384f, 384f);
            // Black preview until the first valid frame.
            GUI.DrawTexture(imageRect, Texture2D.blackTexture, ScaleMode.StretchToFill);
            if (imageValid && detector != null)
                GUI.DrawTexture(imageRect, detector, ScaleMode.ScaleToFit, false);
            GUILayout.Label(trackerStatus + " | frame " + frameCount);
            if (imageValid) GUILayout.Label("UT " + frameUT.ToString("F3",
                CultureInfo.InvariantCulture) + " s");
            bool wasEnabled = GUI.enabled;
            GUI.enabled = wasEnabled && !savePending;
            saveGroundTruth = GUILayout.Toggle(saveGroundTruth, "Save ground truth (validation only)");
            GUI.enabled = wasEnabled;
            GUILayout.BeginHorizontal();
            GUI.enabled = wasEnabled && imageValid && !savePending;
            if (GUILayout.Button("Save PNG")) savePending = true;
            GUI.enabled = wasEnabled;
            if (GUILayout.Button("Hide preview")) dashboardHidePreview = true;
            if (GUILayout.Button("Stop imaging")) CloseCamera();
            GUILayout.EndHorizontal();
            if (!string.IsNullOrEmpty(captureStatus)) GUILayout.Label(captureStatus);
            DrawSceneControls(wasEnabled);
            DrawEstimatorControls(wasEnabled);
            GUI.DragWindow(new Rect(0, 0, 10000, 22));
        }

        private void CloseCamera()
        {
            panelOpen = false;
            InvalidateEstimator();
            savePending = false;
            imageValid = false;
            frameTruthValid = false;
            frameTruthRequested = false;
            if (imagingLoop != null)
            {
                StopCoroutine(imagingLoop);
                imagingLoop = null;
            }
            CloseCelestialCamera();
            if (opticalCamera != null) opticalCamera.targetTexture = null;
            if (cameraObject != null) Destroy(cameraObject);
            cameraObject = null;
            opticalCamera = null;
            cameraSkybox = null;
            if (detector != null)
            {
                detector.Release();
                Destroy(detector);
                detector = null;
            }
            trackerStatus = "Off";
            if (Events != null) Events[nameof(ToggleCamera)].guiName = "Open star tracker camera";
        }

        private void OnDisable() { if (panelOpen) CloseCamera(); }
        private void OnDestroy() { if (panelOpen || detector != null) CloseCamera(); }
    }
}
