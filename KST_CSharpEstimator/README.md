# Kerbal Star Tracker — C# estimator port (KSP 1)

Source package for C# 7.3 / .NET Framework 4.8. The Core files are independent of
Unity and KSP, with no external NuGet packages or orientation/ground-truth inputs.
This keeps MATLAB for offline calibration and validation, and performs actual
image processing and attitude estimation in C#.

## 1. Export the existing index

In MATLAB, add the MATLAB folder to your path. Run:

    KST_export_index

Choose KST_pattern_index.mat from KST_build_pattern_index.m, not the original
catalog MAT. If you have only the catalog, first rerun the previous index builder
with the original FOV/settings. No recalibration is needed. Copy the resulting
KST_pattern_index.bin to your KSP installation:

    GameData/KerbalStarTracker/PluginData/KST_pattern_index.bin

Create PluginData if necessary. Alternatively call KST_export_index(indexMAT,
outputBIN) with explicit paths. The roughly 184k star / 1.99M pair index is about
35 MiB. The camera FOV/aspect must match the index. Restart KSP after replacing
the binary, because it is cached once per path.

Binary layout (little endian, no padding): 8 ASCII bytes KSTIDX01; int32 N,M;
4 doubles vertical FOV, horizontal FOV, minimum pair angle, maximum pair angle;
N triples of double vector components; N int32 IDs; M double sorted pair angles;
M int32 zero-based PairA rows; M int32 zero-based PairB rows. Total bytes:
48 + 28*N + 16*M. MATLAB's 1-based pair row indices are converted during export.

## 2. Standalone replay tests (before touching the plugin)

Use a VS 2022 Developer PowerShell with the .NET Framework 4.8 Developer Pack
installed. Open Tests/KST.CoreTests.csproj or build from this package's root:

    dotnet build ./Tests/KST.CoreTests.csproj -c Release
    $test = "./Tests/bin/Release/net48/KST.CoreTests.exe"
    & $test

This tests synthetic subpixel centroiding, blank-image rejection, pixel axes,
TRIAD, Wahba, and 180-degree rotations.

Next use your exported catalog (replace the sample Windows path):

    $index = "D:\Steam\steamapps\common\Kerbal Space Program\GameData\KerbalStarTracker\PluginData\KST_pattern_index.bin"
    & $test $index

This exercises the KD-tree against brute-force nearest-neighbor searches and
five synthetic acquisitions with noisy rays and clutter. Synthetic tests use
the catalog's own geometry; this is not independent image validation. Nonzero
exit codes indicate test/acquisition failure or an error.

**First isolate pattern matching from centroiding:** use an original detector
*_stars.csv file:

    & $test $index --rays "D:\KSP\KerbalStarTracker\KST_star_detection\01_KST_20261226_042129_480_-333388_205_stars.csv"

Compare scalar-first q, IDs, observed/matched count, and RMS with
KST_solve_attitude on the same MATLAB star table. This skips the C# detector.

Then replay the very same PNG to exercise the full C# pipeline:

    & $test $index --png "D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\KST_20261226_042129_480_-333388_205.png"

The replay writes *.csharp_replay.csv with observations and match IDs. Test
executable uses System.Drawing only for reading offline PNGs; the plugin does not.
Use lossless PNGs, matching FOV/aspect.

Initial parity targets (proposed, not demonstrated C# results):
- With the same MATLAB rays, the same identified stars or near-identical count
  and ideally under 0.1 arcsec quaternion disagreement for identical associations.
- With the same PNG, compare isolated matched centroids (<0.05 px RMS is an
  initial target), then the attitude. A few arcsec of difference is a reasonable
  initial target. Investigate any failures or systematic biases.
- Include dark sky, bright galactic band, random attitudes and 180-degree roll,
  and low-star-count images. Never seed with the truth quaternion.

## 3. Merge into the KSP mod

1. Back up the current VS project and DLL.
2. Copy Core/*.cs into your plugin project (e.g., Source/Core).
3. Add Integration/ModuleKSTOpticalTracker.Estimator.cs to the source folder.
4. Replace the old ModuleKSTOpticalTracker.cs with the included
   Integration/ModuleKSTOpticalTracker.cs. This version is based on the previously
   supplied ground-truth module; camera, part/event names, rendering and truth
   logic are retained. If you made local changes, merge the new calls instead:
   make the class partial; call ResetEstimator on open, MaybeSolveFrame after
   rendering/capture, StartEstimator from CapturePng when saveEstimatePending
   is true, PollEstimator from Update, DrawEstimatorControls from DrawWindow,
   and InvalidateEstimator on close/packing/render errors.
5. Do not copy the Tests directory into the plugin project. SDK-style projects
   include copied .cs files automatically; otherwise Add > Existing Item.
6. Keep the current references, net48 and C# 7.3. Build Release in Visual Studio.
   For the previous SDK-style project the command from its source directory is:

    dotnet build ./KerbalStarTracker.csproj -c Release "-p:KspRoot=D:/Steam/steamapps/common/Kerbal Space Program"

The earlier project stages the DLL in its local GameData/KerbalStarTracker/Plugins
directory. Copy the DLL into KSP's actual GameData/KerbalStarTracker/Plugins.
Do not install a second copy of the same DLL. Keep your model, part.cfg and
calibration module unchanged.

Optional part.cfg settings inside your existing MODULE block:

    estimatorHz = 1
    patternIndexRelativePath = GameData/KerbalStarTracker/PluginData/KST_pattern_index.bin

No new fields are required with the defaults.

## 4. In-game operation

- Open your optical tracker window as before.
- Solve next frame runs one acquisition.
- Live optical attitude repeatedly schedules acquisition at up to estimatorHz
  (default 1 Hz) while the camera is open and vessel active/unpacked. The normal
  preview may stay at 5 Hz. Only one solve is outstanding at a time.
- Save ground truth (validation only) is the original diagnostic option.
- Save PNG + solve captures a fresh image, optionally writes truth, and solves
  on the exact RGB texture used to encode the PNG. Wait for completion before
  closing the camera/switching vessels, which discards pending results.
- Regular Save PNG still works independently.

Look in Screenshots/KerbalStarTracker for .png, .truth.csv (if requested),
.estimate.csv, and .centroids.csv. The estimate file has q, solution status,
counts, fit residual, geometry and timing. Failed solves carry NaN q values;
never use them for control. Centroids/match IDs are in the centroids CSV.

Run MATLAB/KST_compare_csharp.m and choose the capture folder. It joins
truth and estimates by image filename, checks frame ID/UT/dimensions/FOV,
and plots full attitude truth error, boresight truth error, and fit residual.
Optional matlabSummaryCSV can point to KST_attitude_summary.csv from the
MATLAB solver on those same PNGs, to compare C# vs MATLAB and both vs truth.
It processes all estimate CSVs in the selected folder.

## 5. Architecture and algorithm

- KSTCentroid.cs: RGB luminance using exact integer numerators (0.2126, 0.7152,
  0.0722 coefficients); exact 21x21 symmetric running median; exact 25x25
  median of absolute background residual; MAD scale/floor; separable Gaussian
  (sigma .65, radius 2); 5 DN or 5*sigma peak threshold; 4 px nonmaximum
  suppression; circular aperture (2.5–4 px), 6–9 px annulus, three centroid
  recenter passes; original shape, support, saturation, contrast and crowding
  filters. MATLAB UsableForTracking excludes crowded/saturated, and matching
  additionally requires SNR>=8. C# uses local deterministic plateau tie-breaking
  instead of MATLAB's entire regional-max plateau handling. Rare ties and
  floating summation differences may change candidate selection. Rays and
  centroids remain double precision.
- KSTCatalog.cs: shared immutable loaded catalog, median-split KD tree of all
  verification stars, binary search of sorted pair angles.
- KSTSolver.cs: brightest 80 clean observations; seeds from brightest 20; up to
  45 seed pairs, +/-0.020 deg tolerance, skip bins exceeding 12000 pairs,
  both permutations; TRIAD hypotheses; 6 probes, >=3 hits in .060 deg gate;
  <=30 refined per pair; one-to-one nearest associations and Wahba refits with
  .060/.030/.015/.015 deg gates; >=12 and >=25% matches; <=28.8 arcsec fit RMS;
  geometry rejection; strong lock plus three additional pairs; ambiguity
  rejection for distinct attitudes within three matches. Runner-up clustering
  and eigenvalue geometry conditioning are close equivalents, not line-for-line
  MATLAB rcond/runner code. Bounded acquisition cannot prove global uniqueness.
- KSTMath.cs: double-precision vectors, quaternions, stable TRIAD and quaternion
  comparison. Davenport q-method (4x4 symmetric eigensystem) instead of SVD,
  minimizing exactly the same unweighted Wahba objective.
- Integration: Unity calls and readback on main thread. A background worker
  receives top-down RGB bytes, image geometry, static catalog path, capture
  metadata; no Unity transform, truth quaternion, prior attitude or vessel pose.
  First acquisition loads/builds the index; later solves reuse it. Actual
  acquisition rate is limited by processing time. No guarantee of 1 Hz; no
  async GPU readback or tracking-mode optimization yet.

## 6. Coordinate conventions and future control

q = [w,x,y,z] is the active camera-to-galaxy rotation, mapping observed camera
rays to catalog rays: r_galaxy = q.Rotate(b_camera). Image x right, y down;
camera x right, y up, z forward. Pinhole f = H/(2*tan(verticalFOV/2)),
image center ((W-1)/2,(H-1)/2) for zero-based coordinates. Exported centroids
use the MATLAB 1-based convention.

For display or Unity math, convert with:
    new Quaternion((float)q.X,(float)q.Y,(float)q.Z,(float)q.W)

Retain doubles for accuracy validation. The reference is GalaxyCubeControl local
axes. Optical attitude is not necessarily the vessel-body attitude. Use a fixed
calibrated mounting rotation to transform between camera and body. Do not read
the live object attitude to do this conversion.

A main-thread sensor API is supplied:
    TryGetOpticalAttitude(maxAgeSeconds, out Q4 cameraToGalaxy, out double measurementUT)

It rejects missing, failed, off, packed or stale results. Choose allowable age
based on vehicle dynamics. This is an acquisition-time measurement, not completion
time/current attitude. Later, use a simulated gyro to propagate estimates and fuse
absolute optical corrections; add a tracking mode after lost-in-space parity
is verified. Flight control, gyro integration and actuator commands are not enabled.

## Verification status

The source has been reviewed against the previous MATLAB detector, solver and
ground-truth camera module. Independent Python checks (Tests/verify_numerics.py;
numpy/scipy) passed: 300 Davenport cases including exact 180-degree rotations,
about 1e-8 arcsec worst disagreement with SVD on noisy narrow-FOV vectors; nine
exact sliding median tests vs SciPy; 0.01760 px centroid error on a rounded
synthetic Gaussian. These are checks of the numerical algorithms, not a run of
the C# implementation. No C# compiler, MATLAB, or KSP assemblies were available
in this environment. No DLL was compiled and no live C# acquisition was verified.
Run the C# unit tests and independent captured-frame comparisons before flight control.
