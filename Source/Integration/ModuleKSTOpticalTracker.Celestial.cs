using System;
using System.Globalization;
using UnityEngine;

namespace KerbalStarTracker
{
    // KSP 1.12 celestial image formation. This partial class only touches the
    // renderer; the estimator still receives the final RGB image and FOV.
    public sealed partial class ModuleKSTOpticalTracker
    {
        [KSPField] public bool renderCelestialBodies = true;
        [KSPField] public bool renderLocalTerrain = true;
        // Cosmetic stock lens-flare support, not a physical optical PSF.
        [KSPField] public bool renderStockSolarFlare = false;

        // Zero: detect stock celestial layers by name (stock-number fallback).
        // Otherwise supply a signed 32-bit layer mask, intersected with the
        // source camera's mask. -1 allows all its non-galaxy layers.
        [KSPField] public int scaledBodyLayerMaskOverride = 0;
        [KSPField] public int localTerrainLayerMaskOverride = 0;

        private Camera foregroundCamera;
        private GameObject foregroundObject;
        private FlareLayer foregroundFlares;
        private string frameSceneMode = "galaxy only";
        private string lastScaledDiagnostic, lastLocalDiagnostic;

        private static int LayerBit(string name, int stockNumber)
        {
            int layer = LayerMask.NameToLayer(name);
            if (layer < 0) layer = stockNumber;
            return 1 << layer;
        }

        private void ResetSceneDiagnostics()
        {
            frameSceneMode = "galaxy only";
            lastScaledDiagnostic = lastLocalDiagnostic = null;
        }

        private static void LogPass(ref string previous, string message)
        {
            if (previous == message) return;
            previous = message;
            Debug.Log("[KerbalStarTracker] " + message);
        }

        private static string DescribeCamera(string pass, Camera source, int mask)
        {
            if (source == null) return pass + ": source camera unavailable";
            return string.Format(CultureInfo.InvariantCulture,
                "{0}: source={1}; stockMask=0x{2:X8}; effectiveMask=0x{3:X8}; clip={4:G6} .. {5:G6}",
                pass, source.name, source.cullingMask, mask, source.nearClipPlane, source.farClipPlane);
        }

        private void EnsureForegroundCamera()
        {
            if (foregroundCamera != null) return;
            foregroundObject = new GameObject("KST foreground optical camera");
            foregroundCamera = foregroundObject.AddComponent<Camera>();
            foregroundCamera.enabled = false;
            // Camera.Render() is always invoked explicitly, not by the stock
            // camera stack. No stock scripts or GameObjects are cloned.
        }

        private void RenderForeground(Camera source, Vector3 position, Quaternion rotation,
            int layerMask, bool enableFlares)
        {
            if (source == null || layerMask == 0) return;
            EnsureForegroundCamera();

            foregroundCamera.CopyFrom(source);
            foregroundCamera.enabled = false;
            foregroundCamera.targetTexture = detector;
            foregroundCamera.rect = new Rect(0f, 0f, 1f, 1f);
            foregroundCamera.cullingMask = layerMask;
            // Clear depth, NOT color: galaxy RGB remains in the detector.
            // Depth from one coordinate scale must never occlude the next pass.
            foregroundCamera.clearFlags = CameraClearFlags.Depth;
            foregroundCamera.orthographic = false;
            foregroundCamera.usePhysicalProperties = false;
            foregroundCamera.fieldOfView = opticalCamera.fieldOfView;
            foregroundCamera.aspect = opticalCamera.aspect;
            foregroundCamera.allowMSAA = false;
            foregroundCamera.allowHDR = false;

            // Keep the matching stock camera's clip distances. They are in
            // scaled units for the scaled pass, local units for terrain.
            foregroundCamera.nearClipPlane = source.nearClipPlane;
            foregroundCamera.farClipPlane = source.farClipPlane;
            foregroundCamera.transform.position = position;
            foregroundCamera.transform.rotation = rotation;
            foregroundCamera.ResetWorldToCameraMatrix();
            foregroundCamera.ResetProjectionMatrix();
            foregroundCamera.ResetCullingMatrix();

            // Only optional legacy lens flare behavior. The Sun's surface mesh
            // does not require this component. Never change global Sun state.
            if (enableFlares && foregroundFlares == null)
                foregroundFlares = foregroundObject.AddComponent<FlareLayer>();
            if (foregroundFlares != null) foregroundFlares.enabled = enableFlares;

            try
            {
                foregroundCamera.Render();
            }
            finally
            {
                if (foregroundFlares != null) foregroundFlares.enabled = false;
                foregroundCamera.targetTexture = null;
            }
        }

        // Pass 1 (galaxy) was already rendered by the original camera, using
        // its original position, rotation and calibrated FOV. All additional
        // passes use the same optical rotation and perspective intrinsics.
        private string RenderCelestialPasses(Camera galaxySource, Transform mount, Quaternion boresight)
        {
            if (!renderCelestialBodies) return "galaxy only";

            string mode = "galaxy";
            Camera scaledSource = ScaledCamera.Instance == null ? null : ScaledCamera.Instance.cam;
            int scaledAllowed = scaledBodyLayerMaskOverride != 0 ? scaledBodyLayerMaskOverride :
                LayerBit("Scaled Scenery", 10) | LayerBit("Atmosphere", 9);
            // The default mask excludes UI/map overlays and other non-celestial
            // layers. Also exclude layers already rendered by the galaxy camera.
            int scaledMask = scaledSource == null ? 0 :
                scaledSource.cullingMask & scaledAllowed & ~galaxySource.cullingMask;
            LogPass(ref lastScaledDiagnostic, DescribeCamera("Scaled celestial pass", scaledSource, scaledMask));

            if (scaledSource != null && scaledSource != galaxySource && ScaledSpace.Instance != null && scaledMask != 0)
            {
                // Do not copy the player camera's viewpoint. Convert the
                // physical tracker position through KSP's floating/scaled
                // coordinate transform, even when the external view is zoomed.
                Vector3 scaledPosition = (Vector3)ScaledSpace.LocalToScaledSpace((Vector3d)mount.position);
                RenderForeground(scaledSource, scaledPosition, boresight, scaledMask, renderStockSolarFlare);
                mode += " + scaled";
                if (renderStockSolarFlare) mode += " + flare";
            }
            else mode += " (scaled unavailable)";

            if (renderLocalTerrain)
            {
                Camera localSource = FlightCamera.fetch == null ? null : FlightCamera.fetch.mainCamera;
                // Use only the stock local scenery and water layers; never
                // draw vessel parts, internal cameras, UI, or map markers.
                int terrainAllowed = localTerrainLayerMaskOverride != 0 ? localTerrainLayerMaskOverride :
                    LayerBit("Local Scenery", 15) | LayerBit("Water", 4);
                int terrainMask = localSource == null ? 0 :
                    localSource.cullingMask & terrainAllowed & ~galaxySource.cullingMask;
                LogPass(ref lastLocalDiagnostic, DescribeCamera("Local terrain pass", localSource, terrainMask));
                if (localSource != null && localSource != galaxySource && localSource != scaledSource && terrainMask != 0)
                {
                    RenderForeground(localSource, mount.position, boresight, terrainMask, false);
                    mode += " + terrain";
                }
                else mode += " (terrain unavailable)";
            }
            return mode;
        }

        private void DrawSceneControls(bool wasEnabled)
        {
            // Don't change image formation while a saved/worker frame is pending.
            GUI.enabled = wasEnabled && !savePending && !solveNext && !Busy;
            bool bodies = GUILayout.Toggle(renderCelestialBodies, "Render planets, moons and Sun");
            GUI.enabled = wasEnabled && !savePending && !solveNext && !Busy && bodies;
            bool terrain = GUILayout.Toggle(renderLocalTerrain, "Include nearby terrain / water");
            bool flare = GUILayout.Toggle(renderStockSolarFlare, "Optional stock solar lens flare");
            GUI.enabled = wasEnabled;

            if (bodies != renderCelestialBodies || terrain != renderLocalTerrain || flare != renderStockSolarFlare)
            {
                renderCelestialBodies = bodies;
                renderLocalTerrain = terrain;
                renderStockSolarFlare = flare;
                // Old estimates belong to the previous imaging mode. Start a
                // new acquisition and disallow saving the stale preview.
                InvalidateEstimator();
                imageValid = false;
                ResetSceneDiagnostics();
                trackerStatus = "Waiting for new optical frame";
            }
        }

        private void CloseCelestialCamera()
        {
            if (foregroundCamera != null) foregroundCamera.targetTexture = null;
            if (foregroundObject != null) Destroy(foregroundObject);
            foregroundCamera = null;
            foregroundObject = null;
            foregroundFlares = null;
            ResetSceneDiagnostics();
        }
    }
}
