# Kerbal Star Tracker — celestial scene rendering (KSP 1.12.x)

Adds the actual KSP celestial scene to the calibrated galaxy-only optical
camera. Planet/moon/star geometry is the game's existing rendered geometry;
no synthetic disks, ephemeris injection, or truth-based masking are added.

## Installation

1. Back up the working Visual Studio project and DLL.
2. Replace the previous ModuleKSTOpticalTracker.cs with the supplied one (it is
   based on the KST_TrackingMode version); add
   ModuleKSTOpticalTracker.Celestial.cs to the same project.
3. Keep all other Core and estimator/partial class files, the existing part
   configuration, model, and KST_pattern_index.bin unchanged. The earlier
   acquisition-only C# bridge also provides the methods used by this update.
   If you made local edits to the optical module, merge the small changes
   instead of overwriting them. The relevant diff is included.
4. Build Release and replace the existing mod DLL. No new package dependency
   or recalibration is required. The optional legacy Unity FlareLayer
   component is part of the Unity API used by KSP's built-in renderer.

Optional fields in the existing MODULE block (defaults):

    renderCelestialBodies = true
    renderLocalTerrain = true
    renderStockSolarFlare = false
    scaledBodyLayerMaskOverride = 0
    localTerrainLayerMaskOverride = 0

The last two are optional bit masks for troubleshooting. Zero automatically
selects the stock named layers with stock-number fallback. -1 uses all of
the matching stock camera's layers except those of the galaxy source (may
include undesired objects/UI; use only for diagnostic testing). Any explicit
value is still intersected with the source camera's culling mask.

## Rendering architecture

The previous camera only copied ScaledCamera.Instance.galaxyCamera. That
camera's layer mask does not include the celestial geometry. The new
implementation renders sequentially into the same detector RenderTexture:

1. Galaxy: unchanged original camera and source position, original calibrated
   projection, color and depth initialization.
2. Scaled-space celestial geometry: copy ScaledCamera.Instance.cam settings
   onto a separate disabled offscreen camera. Use the original tracker
   rotation and FOV/aspect; its position is the tracker optical mount
   transformed by ScaledSpace.LocalToScaledSpace, NOT the external player's
   camera position. By default select Scaled Scenery (10) and Atmosphere (9)
   as present in the stock scaled camera's mask.
3. Optional nearby scene: copy FlightCamera.fetch.mainCamera settings, use the
   original tracker optical mount local position and same rotation/FOV,
   and render Local Scenery (15) and Water (4) only. Useful for near-orbit
   PQS terrain where the scaled planet may be faded/disabled. The normal
   vessel/part and UI layers are not included with the default masks.

Each foreground pass clears only depth (CameraClearFlags.Depth), preserving
the galaxy color. Geometry rendered behind/in front of other geometry within
the same pass is depth tested normally. Different coordinate systems require
separate depth buffers/passes. Stock camera clip ranges are preserved in their
native units. The actual Earth/Kerbin-scale and Sun angular sizes therefore
come from the game's scene meshes and the tracker viewpoint.

No stock camera, body, light, skybox or material is modified. The auxiliary
camera is manually rendered during the existing end-of-frame coroutine.
It uses an existing RenderTexture, is not independently enabled, and is
destroyed when the tracker is closed. The experimental flare option enables
a FlareLayer on the auxiliary camera during the scaled render only; it
does not clone KSP's SunFlare script or modify global sunlight. The solar
disk itself is part of the scaled geometry and does not require a flare.

Ground-truth logging remains an evaluation-only snapshot of the original
optical camera rotation and acquisition UT. RenderMode is appended to the
truth CSV; existing fields are preserved. The estimator sees the composite
RGB detector frame and camera FOV exactly as before, never the scene layers,
body positions, mount transform, ground truth, or individual render passes.

## In-game checking

New checkboxes in the tracker window:
- Render planets, moons and Sun (on by default).
- Include nearby terrain / water (on by default; disable in a distant orbit
  or when diagnosing overlapping scaled/local meshes).
- Optional stock solar lens flare (off by default; cosmetic and not a
  calibrated detector response).

The status reports the passes actually attempted/rendered (not a guarantee
that a body is in the field of view). Switching modes invalidates the previous
estimate/tracking history and requires a fresh frame. This update does not
alter the validated image processing or attitude solver.

Suggested validation:
1. Keep live estimation off initially and aim at empty sky. Toggle celestial
   imaging off/on at fixed attitude and verify stars retain the original pixel
   positions and appearance outside any foreground geometry.
2. In high orbit point toward Kerbin, Mun or another world. Confirm a disk
   and limb render and stars behind the disk are occluded.
3. In low Kerbin orbit, aim toward the surface. Toggle nearby terrain to verify
   the local pass fills in the scaled/PQS transition. If clipping, doubling or
   other cross-fade artifacts occur, compare with scaled-only.
4. Point at the Sun with no intervening planet. Inspect the surface disk in
   the detector, then optionally enable legacy flare. A stock flare is not
   guaranteed to appear at the secondary viewpoint; camera-dependent graphics
   mods may implement their own effects.
5. Move the external player's camera without moving the craft. Planet/star
   positions should remain fixed in the tracker image (lighting or LOD may
   still change with the player camera because KSP updates the scene for it).
6. Take PNG + solve captures with truth enabled in empty-sky and partly
   occulted fields. Compare C#/MATLAB estimates, match count, RMS and failures.

If planets do not show, inspect KSP.log for:
    [KerbalStarTracker] Scaled celestial pass: source=...; stockMask=...;
    effectiveMask=...; clip=...
    [KerbalStarTracker] Local terrain pass: source=...; stockMask=...;
    effectiveMask=...; clip=...
A zero effective mask indicates the source didn't render the presumed layers.
Try scaledBodyLayerMaskOverride = -1 (stock mask excluding galaxy layers) in
part.cfg if a visual mod assigns planets to nonstandard layers. Use the
effective mask / clip distances and a saved image to diagnose further. A pass
can exist but its meshes may be disabled by local/remote LOD at that instant.
Test in ordinary flight view, in unpacked orbit. Map-camera rendering is not
a separate supported mode.

## Important limitations and follow-on

This is renderer integration, not a physically calibrated optical simulation.
Stock KSP scene lighting/LOD, eclipse shading, near-terrain visibility, sun
flares, and visual mods may depend on the player's camera. The local pass
excludes the dedicated local atmospheric layer and mod-specific clouds/
scattering components; the scaled pass uses stock layer masks. This preserves
the star tracker geometry but does not reproduce every visual effect from the
main game screen. The disk sizes are those of the rendered KSP meshes, not
independently calibrated physical limb measurements.

The existing centroid detector may mistake planet limb/terrain/bright
extended features for stars, or reject more of the frame. Use its existing
match-quality rejection and validate the resulting composite images. Do NOT
build the star catalog from frames with extended objects present. Switch
celestial imaging off for any future calibration. A next phase can implement
an IMAGE-BASED bright/extended source mask, dilated around the limb/glare, for
star detection; later we can extract sun/horizon measurements from those same
pixels. Do not pass the celestial body ephemeris or truth orientation to the
star identifier when testing it.

The KSP 1.12.4 modding API documents ScaledCamera.cam and galaxyCamera,
ScaledSpace.LocalToScaledSpace, and FlightCamera.mainCamera. Unity 2019.4
documents depth-only clearing and manual camera rendering. This source was
reviewed against those APIs and the prior tracker module, but cannot be
compiled or run in KSP in the current environment. First validate the actual
star/planet/Sun image in-game, especially in low orbit or a modded renderer.

References:
https://kspmoddinglibs.github.io/KSPDocsSite/class_scaled_camera.html
https://kspmoddinglibs.github.io/KSPDocsSite/class_scaled_space.html
https://kspmoddinglibs.github.io/KSPDocsSite/class_flight_camera.html
https://docs.unity.cn/2019.4/Documentation/Manual/class-Camera.html
https://docs.unity3d.com/ru/2019.4/ScriptReference/FlareLayer.html
