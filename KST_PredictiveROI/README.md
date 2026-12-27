# Kerbal Star Tracker — predictive ROI centroid detection (KSP 1)

Incremental update built from the validated MEKF-assisted tracking release.
No changes to catalog format, Wahba estimator, camera reference frame, gyro
noise model, MEKF state or covariance equations, delayed replay, NIS gates,
or the image renderer. The user's validated 20 ms gyroscope timestamp correction
must remain in their existing gyro source and part configuration.

## Install

Back up the currently working project/DLL. In Visual Studio:

* REPLACE Core/KSTCentroid.cs (only change: declares KSTCentroid partial).
* ADD Core/KSTCentroid.Roi.cs and Core/KSTSolver.Roi.cs.
* REPLACE Integration/ModuleKSTOpticalTracker.Estimator.cs.
* The other Core files are unchanged copies for the standalone test build.
  Do not add duplicate source files or overwrite your own later changes.
* Do NOT replace your existing ModuleKSTGyroscope.cs,
  ModuleKSTAttitudeComputer.cs, camera renderer or celestial imaging source.
  These are deliberately not included here. Keep gyroTimestampLagSeconds=0.02
  for the validated 50 Hz / 1x setup, and keep the 30 arcsec MEKF validity gate.
* Merge the fields from OpticalPartSettings.cfg.txt into the existing optical
  MODULE (do not duplicate the MODULE or the fields).
* Build the existing plugin for its existing .NET Framework/KSP target and
  deploy the DLL. No new dependencies or index rebuild are required.
* MATLAB/KST_plot_tracking_log.m reads old logs and new ROI logs.

Start a new tracking log after installing. Tests/ is for a separate console
project, not the KSP plugin.

## Operation

1. The existing full-frame detector and lost-in-space solver bootstrap optical
   attitude. Fusion must be enabled and a timestamped MEKF prior available.
2. From the immediately preceding solved optical frame, project up to 80 matched
   catalog rows into the current frame using the immutable acquisition-time
   MEKF camera quaternion. The catalog stores vectors, not calibrated star
   brightness, so this first implementation uses known observed stars.
3. The existing camera-frame covariance projection forms each search ellipse.
   The rectangular peak-search region contains the ellipse plus 2 px, allowing
   for integer peak-to-subpixel centroid displacement. The eventual identity
   verification still uses the actual Mahalanobis ellipse. It is not assigned
   an ID merely because it falls in a predicted window.
4. Exact sparse 21x21 median background, 5x5 Gaussian, 25x25 median absolute
   residual, existing centroid fitting and morphology checks are computed
   locally. The 12-pixel context halo outside each peak search box allows
   neighbor suppression and crowding checks; a further 12-pixel residual halo
   and 10-pixel raw-input halo support the unchanged filters. Real camera
   boundaries use the same reflected indexing as the full detector. Global
   coordinates are restored before constructing optical rays. Overlapping
   windows deduplicate integer peaks. Remote suppression chains outside the
   halo and selection of a different set of stars can give different results;
   use the same-image diagnostic to measure this. Full-frame detection is
   unchanged except for the partial class declaration.
5. The existing MEKF matcher searches all nearby catalog entries, resolves
   one-to-one associations, and independently fits and validates the optical
   quaternion. No prior quaternion enters Wahba as a measurement. Accept ROI
   only when there are at least 30 confirmed matches AND 60% of the projected
   windows are confirmed, fit RMS <=10 arcsec and geometry condition <=250.
   These stricter ROI checks are provisional engineering defaults, not
   calibrated uncertainties. Existing full-frame checks are unchanged.
6. If the prior/history is unavailable, windows are too few/expensive, or
   local detection/verification fails, re-run the original full-frame detector
   on the same snapshot. Only full-frame observations can enter the existing
   optical tracking/lost-in-space fallback. Publish one solution per image.
7. After 10 consecutive ROI successes, do a full-frame refresh (MEKF matching
   allowed) to discover bright new stars. Periodic blind acquisition every
   30 assisted successes and NIS-triggered blind recovery still bypass both
   ROI and MEKF star matching. A requested saved PNG + solve retains full-frame
   centroid sidecars. No extra image is acquired during fallback or shadow.
8. A single worker processes one frame at a time; camera frames can be skipped
   under load. 5 Hz is a requested rate, not a guaranteed achieved rate.

## Validation and tuning

1. Run with ROI off at the same camera/estimator targets to establish baseline.
2. Enable ROI and **Compare ROI with full frame (slow validation)** for a
   stationary then slowly rotating spacecraft. This computes full-frame
   detections and the same MEKF matching on the SAME image, compares matched
   catalog IDs, centroid differences and quaternion difference. Only ROI
   result is published on ROI success. The comparison is not ground-truth
   attitude error and adds full-frame time/latency. Disable it for speed tests.
3. Log optical + gyro + MEKF CSVs with the comparison off. Repeat the ~5.8 deg/s
   test, plus changing rotation rates and temporary optical interruption.
   Use the existing MEKF validation tool and the updated tracking plot.
   Compare truth-referenced attitude error, validity, NIS, latency, achieved
   frame rate and ROI/fallback ratios against your baseline. Ensure full
   acquisition and NIS recovery succeed. Keep the 20 ms timestamp correction.
4. If too few stars leave/enter the FOV during slow processing, decrease
   roiRefreshEvery (e.g. 5); if many full frame refreshes are unnecessary,
   increase it after checking long slews. Do not relax quality gates simply
   to make ROI success look better. If WORK_BUDGET is frequent, inspect
   prior covariance and window sizes before changing the budget. Use 10 Hz
   only when measured worker-to-publish/cadence permit it.

New log fields:
- DetectorMode: ROI, FULL, FULL_FALLBACK. Mode remains MEKF_TRACKING,
  TRACKING, ACQUISITION etc. to preserve legacy analyses.
- RoiStatus: ACCEPTED or skip/rejection reason (PERIODIC_REFRESH, BLIND,
  NO_MEKF_PRIOR, TOO_FEW_WINDOWS, WORK_BUDGET, TOO_FEW_USABLE,
  SOLVER_..., TOO_FEW_CONFIRMED, FIT_QUALITY etc.).
- RoiWindows, RoiSearchPixels, RoiWorkPixels: sums across windows, including
  overlap. WorkPixels counts planned locally filtered residual pixels including
  padding, even if budget rejects. Not unique pixel coverage. Global grayscale
  conversion/rank compression still reads the entire image once.
- RoiDetected, RoiUsable, RoiMatched: ROI candidate/solution counts even
  on fallback. The old Detected/Usable/Matched represent the published path.
- RoiDetection_s includes ROI planning and detection; RoiSolver_s is the
  ROI matching/solve; RoiAttempt_s covers complete ROI attempt; FullDetection_s
  and FullSolver_s cover full-frame work (including optional shadow).
  Detection_s includes both detection passes if performed; Solver_s is the
  published solution's solver duration. Processing_s includes all worker work.
- RoiCompareStatus, RoiSharedIds, RoiCompareAngle_arcsec,
  RoiCompareCentroidRMS_px, RoiFullFitRMS_arcsec: optional shadow diagnostics.
  Centroid RMS is radial pixel separation for shared confirmed catalog IDs;
  attitude comparison is the full 3D quaternion rotation difference.

## Tests

Tests/KST.CoreTests.csproj targets .NET Framework 4.8 / C# 7.3 and builds all
Core files. Run from Windows VS Developer PowerShell:

    msbuild Tests\KST.CoreTests.csproj /t:Build /p:Configuration=Release
    .\Tests\bin\Release\net48\KST.CoreTests.exe

New fixture checks actual detection on a colored gradient, edge reflection,
overlap deduplication, crowding/saturation, blank images and work-budget
rejection, plus end-to-end optical ROI tracking with a biased MEKF prior, wrong
field/stale prior rejection and timing printouts. Existing numerical core tests
are retained. The independent NumPy check (Tests/verify_roi_background.py)
was executed and verified 21,172 sparse histogram medians against brute force.
The C# tests were authored but could not be compiled/executed in the available
environment (no .NET/Mono or Unity/KSP runtime); use the above build/test
commands before deploying. No game speedup or on-sky accuracy claim is made.
