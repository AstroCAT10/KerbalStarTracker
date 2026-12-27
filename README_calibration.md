# KST Phase 4 — full-sky catalog calibration

This **source-only add-on** leaves the working KST optical camera, its custom 3D model, and the existing part configuration intact. It adds an explicitly separate calibration PartModule to the same part. The one-time scanner uses the actual KSP galaxy render layer and a known camera pose in the galaxy cube's local frame. It never changes a spacecraft, the player camera, or the galaxy cube orientation. Do not enable normal star tracking and calibration at the same time during testing.

## 1. Install the calibration code

1. Copy `ModuleKSTCatalogCalibrator.cs` into the same C# project as `ModuleKSTOpticalTracker.cs` (normally the Source directory). SDK-style projects automatically compile new .cs files in that directory; for an older project, use Add > Existing Item in Visual Studio.
2. Build Release using your existing, working KSP 1.12 references. Copy the newly compiled DLL into the game's `GameData/KerbalStarTracker/Plugins`, with KSP closed. No new dependencies should be needed.
3. In your actual custom part.cfg, append the MODULE block from `CALIBRATION_MODULE.cfg.txt` **inside the existing PART**, next to the existing optical tracker MODULE. Preserve your MODEL, node_attach, and opticalOrigin. The two MODULEs must be siblings. Calibration parameters should equal your normal camera's actual detector dimensions and vertical FOV.
4. For the first test keep `calibrationFrameLimit = 8`. Start KSP, use a simple probe in orbit, keep time warp at 1x and stay in flight view with stock graphics. Close the normal camera preview. Right-click the KST part and press **Start star catalog calibration**. Status appears in the part action window. **Cancel star catalog calibration** stops the scan. Switching vessels or packing the vessel stops it too.
5. The first 8 test poses plus a repeat of the first pose are captured. The directory is printed to KSP.log ([KSTCatalog]) and is located at:

   `<KSP>/Screenshots/KerbalStarTracker/Calibration/<timestamp>_<instanceID>/`

   It contains `frame_00001.png` etc., `manifest.csv`, `session.txt`, and only on success, `TEST_COMPLETE.txt`. A full scan instead writes `COMPLETE.txt`.

## 2. Validate the calibration render pipeline before a full scan

- Check the images are genuinely different orientations (not identical screenshots) and contain stars. The first and last PNG should show the same sky orientation. Pixel intensities may change with the game's skybox fade.
- Repeat the 8-pose test with the spacecraft and player's external view pointed somewhere substantially different. Frame 00001 from both sessions should show the same celestial star pattern and the repeat frame should agree within centroid noise. If it does not, fix the skybox frame or shader-dependent rendering first. Never try to repair this by consulting the vehicle orientation in operational estimation.
- Use lossless PNG images, rather than browser screenshots.
- Compare independently captured ordinary star-tracker images to calibration data after pattern matching is implemented. Ground truth is validation only.
- If frames are uniformly black, check in-game skybox brightness and KSP.log. The actual renderer has not been tested here against a real KSP install; `GalaxyCubeControl.Instance.transform.rotation` is a plausible stable orientation based on KSP's API/other mods, not a guarantee of the exact behavior of every skybox/graphics mod.
- Camera rendering is the same galaxy-layer approach as the working Phase 1 camera; no planets, spacecraft, atmospheric or sun occlusion are included.

## 3. Full-sky scan

After the short test passes, set `calibrationFrameLimit = 0` in cfg and restart KSP. On a 20 degree square FOV with 10 degree ring spacing, the scan has about 424 unique pointings plus one repeated closure view; small float rounding can change the ring count. No spacecraft maneuver is needed. At 3 Hz, the ideal minimum is roughly 2.4 minutes; PNG encoding and GPU readback may make it slower. Ensure adequate disk space (hundreds of MB may be needed).

Latitude rings use approximately ten-degree spacing; each ring has a longitude interval chosen by the ring circumference. Neighboring frames overlap. A numerical calculation of 100,000 sampling directions using the ideal 424 rotations found every direction geometrically covered and at least 99.6% covered at least twice after a 24-pixel edge margin. This is geometry only, not a guarantee every visible star will be detected twice.

Camera local axes are +X right, +Y up, +Z forward. MATLAB image x is right and y is down. The catalog basis is defined by the local axes of GalaxyCubeControl. The manifest rotation maps a camera-local direction column into a galaxy-local direction column:
`r = R * b`. For MATLAB row vectors, `r = b * R'`. Matrix columns are the actual camera right/up/forward unit vectors expressed in galaxy coordinates; no quaternion ordering ambiguity. The catalog longs are atan2d(X,Z) modulo 360, latitudes are asind(Y); these are KSP galaxy-frame angles, not terrestrial RA/Dec. Use the same basis for future matching and attitude transformations. KSP/Unity uses a left-handed coordinate convention; do not mix with an external right-handed astronomy frame without defining the conversion.

## 4. Batch process the captured frames with your existing detector

In your working `KST_detect_stars.m`, replace the imageFiles setting and adjust the later settings (set these in their original settings locations, rather than leaving subsequent assignments to override them):

```matlab
calibrationFolder = 'C:\path\to\calibration\session';
files = dir(fullfile(calibrationFolder,'frame_*.png'));
imageFiles = fullfile(calibrationFolder,{files.name});

% Match actual calibration FOV:
cfg.verticalFOV_deg = 20;
cfg.showFigures = false;
cfg.showBrightestZoom = false;
cfg.saveCSV = false; % optional, MAT output is sufficient
cfg.saveMAT = true;
cfg.outputFolder = fullfile(calibrationFolder,'detections');
cfg.runSyntheticTest = false; % optional
```

Run the detector. It processes all frames and creates `detections/KST_all_frames.mat` (and per-frame MAT files). Image filenames are used to join results to the manifest, not input order. Use the detections from this EXACT session; frame filenames repeat between sessions.

## 5. Generate the catalog

Run `KST_build_catalog.m`. It prompts for the calibration session and the aggregate detection MAT file. For test scans only set `cfg.allowPartial = true`; leave false for real catalogs. It checks the manifest, completion marker and image sizes, recomputes projected rays using each frame's actual FOV, transforms them into the celestial frame, and groups neighboring unit vectors using a configurable 0.035 deg angular gate. Each group contributes at most one observation per independent SCAN frame. The REPEAT frame is reserved for the closure check (mutual nearest centroid matches). The default retains groups with at least two independent views and rejects groups flagged as having multiple nearby candidates in one frame.

The script uses a seed-centered gated spherical mean (not a global multi-hypothesis star association solver). If two very close stars are present, a large gate may merge them; an overly small gate duplicates stars. Inspect closure and repeat-cluster scatter. Try smaller gates such as 0.02 degrees after validating cross-frame scatter. The scatter is a consistency metric, not an absolute accuracy claim.

Output:
- `catalog/KST_star_catalog.csv` — one row per retained candidate, bright-sorted CatalogID, X/Y/Z (unit vector), IndependentViews, median flux, repeat angular scatter, longitude/latitude and provenance.
- `catalog/KST_star_catalog.mat` — catalog table plus all clusters, observation-to-cluster/catalog mapping, settings, manifest, and closure metadata.
- `catalog/KST_all_clusters.csv` — including single-view/rejected groups for diagnostics.

The integrated digital flux is a brightness proxy, not an astrophysical magnitude. GUI plots show unit-vector coverage and within-cluster angular scatter; labels are in the galaxy-local frame.

## 6. Separation from operational attitude estimation

The calibration mode deliberately knows the camera's rotation and uses it only to generate the catalog. Normal tracking will use only measured camera pixels and catalog rows. Remove the calibration MODULE from part.cfg when not needed and eventually build/ship it as development-only code (or in a separate plugin). The flight solver estimates camera-to-galaxy rotation from matched measured and cataloged vectors. Known sensor mounts allow subsequent body attitude conversion.

Static package checks, synthetic projection/unprojection and ideal scan-coverage calculations have been performed. No KSP, Unity/C# compiler or MATLAB execution was available in the authoring environment; the integrated code needs your local compile/runtime test. No game assets or proprietary DLLs are included.
