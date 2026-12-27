# KST: optical tracking mode for KSP 1

This release extends the previous KST_CSharpEstimator source package. Existing
KSTIDX01 binary catalogs are compatible; no new calibration, pattern index, part
model, or Unity references are required. Source is C# 7.3 / .NET Framework 4.8.

## Quick upgrade

Back up your working project and DLL. The only new or modified plugin source files are:

- Core/KSTSolver.cs: replace (new partial declaration and diagnostic fields only).
- Core/KSTSolver.Tracking.cs: add.
- Integration/ModuleKSTOpticalTracker.Estimator.cs: replace or merge.
- Integration/ModuleKSTOpticalTracker.cs: optional replacement (only window height
  changes from 580 to 660). Keep your validated local file if you modified it.

The other Core files are included unchanged so the standalone test project can
build. Do not add the Tests directory to your plugin project. If you customized
the validated source, merge these changes rather than overwriting your edits.
The existing C# project, Unity references, binary index and plugin staging steps
are unchanged. Recompile Release and replace the existing DLL in KSP.

Optional part.cfg fields within the existing MODULE block (defaults shown):

    trackingEnabled = true
    trackingGateDegrees = 0.35
    trackingMaxPriorAgeSeconds = 5
    trackingMaxCorrectionDegrees = 3
    estimatorHz = 1

Start with these defaults. Estimator Hz is a wall-clock target, not a guaranteed
rate. The prior-age limit is in simulation UT seconds. At time warp, the limit
can be exceeded even if wall-clock capture cadence is unchanged.

## What changed

Acquisition and tracking run through the same original centroid detector and
catalog. The existing lost-in-space Solve() routine is functionally unchanged.
The new SolveAdaptive() entry point behaves as follows:

1. No accepted history: run the original lost-in-space acquisition.
2. Accepted history: take up to 80 clean detections, as before. Build an optical
   prediction from the previous two accepted camera-to-galaxy quaternions,
   their actual simulation UT timestamps, and the previous matched catalog rows.
3. Associate detected rays with ONLY the previously matched catalog IDs, transformed
   into the predicted camera frame. Greedy one-to-one angular associations with
   a 0.35 degree gate. This loose gate does NOT apply to the full dense catalog.
4. Initial Wahba fit plus bounded two-vector TRIAD hypotheses, requiring prior
   consensus in the 0.060-degree gate. Pairs use >=6 degree baselines and
   <=0.060 degree inter-star-angle mismatch. Up to 64 pair hypotheses per
   prediction; up to six distinct hypotheses enter the full-catalog refit.
5. Run the same progressive full-catalog refinement as acquisition, including
   0.060/0.030/0.015/0.015 degree gates. Require >=12 and >=35% of selected
   observations matched (stricter than acquisition's 25%), >=8 previous IDs
   that survive the final gate (also >=35% of the tentative prior assignments),
   <=28.8 arcsec fit RMS, acceptable geometry, and <=3 degree correction from
   the prediction. Distinct candidate attitudes within three inliers are rejected.
6. If both predictions are tried, select by full-catalog inlier count and then
   fit RMS, rejecting nearby-count distinct solutions. Search is bounded, not
   an exhaustive proof of global uniqueness.
7. Reject an unsuccessful or stale track and run the original acquisition on
   the SAME current observation array (no second median filter). If acquisition
   fails too, output invalid attitude; clear optical history and try acquisition
   on the next frame. No failed/predicted quaternion is published as a measurement.

The default prediction uses constant angular velocity inferred solely from the
last two accepted optical attitudes. With q mapping camera -> galaxy, define

    dq = inverse(q_older) * q_last
    q_pred = q_last * dq^((UT_new-UT_last)/(UT_last-UT_older))

Quaternion power is evaluated as a short-arc axis-angle increment, with proper
sign handling at 180 degrees. The extrapolated predictor is tried if its epoch
spacing is valid (previous/current intervals <=5 s by default, extrapolation
factor <=3, prior interval >=0.001 s), and the predicted increment <=30 deg.
The last-attitude prediction is also checked when distinct. This helps when
rotation starts/stops or optical angular rate is noisy. At first acquisition
there is only a last-attitude prediction. A rapidly changing field may need
a second independent acquisition before the optical rate predictor can work.

The tracking gate is angular. Projecting previously identified catalog vector
r into the predicted camera frame gives b_pred = inverse(q_pred).Rotate(r).
For camera focal length f and zero-based principal point (cx,cy):

    x_pred = cx + f*b_pred.x/b_pred.z
    y_pred = cy - f*b_pred.y/b_pred.z

Only b_pred.z>0 is considered. The implemented unit-vector chord gate avoids
pixel-plane distortion: ||b_observed-b_pred|| <= 2*sin(gate/2).
At 20-degree vertical FOV and 1024 pixels, 0.35 degrees is about 18 central pixels.
Slew tolerance is not a hard angular-rate limit: roll displaces stars less
than an equivalent boresight slew. If prediction error exceeds the gate,
tracking may fail and acquisition takes over. Do not simply enlarge the gate
indefinitely; the full catalog is dense and false associations become easier.

## In-game operation

Open the existing tracker camera. Enable **Live optical attitude** and
**Tracking mode (automatic reacquisition)**. The first accepted solution is
ACQUISITION; subsequent ones should be TRACKING once a useful prior exists.
REACQUISITION means tracking was rejected and the original acquisition was tried
on that same frame, whether or not it ultimately solved.

- Toggle tracking off to obtain the original lost-in-space mode every frame.
- Force lost-in-space acquisition clears prior history and solves the next
  captured image. Does not change the tracker toggle.
- Log completed estimates (CSV) is opt-in, writes a separate session
  *.tracking.csv log in Screenshots/KerbalStarTracker. No PNG or truth is
  generated by live logging; it stores only estimator output/diagnostics.
- Save PNG + solve and the previous ground-truth checkbox continue to work.
  Take several consecutive independent saved frames with tracking enabled for
  exact truth validation; wait for each result and keep the camera open.
- Close, pack, active-vessel change, render error, catalog path/FOV/dimension
  change and failed estimation invalidate or discard tracking history.
- One worker remains outstanding at a time; no Unity/KSP object is consulted by
  that worker. State is immutable when passed to the worker and updated only
  after accepted completed estimates. The external TryGetOpticalAttitude API is
  unchanged and still reports the actual acquisition UT, not the prediction UT
  of any future frame. Existing controls remain off.

## Logs and benchmarking

The .estimate.csv headers are backward compatible (original columns retained,
new columns appended). Existing KST_compare_csharp.m still performs independent
truth and optional MATLAB comparisons for PNGs; run it on captures with
tracking and acquisition, preferably in separate test folders.

New telemetry columns:
- Mode: ACQUISITION / TRACKING / REACQUISITION.
- TrackingStatus: ACCEPTED / NO_PRIOR / DISABLED / TRACK_REJECTED /
  TRACK_AMBIGUOUS / STALE_OR_NONMONOTONIC_PRIOR / etc.
- Prediction: CONSTANT_RATE or LAST_ATTITUDE for accepted tracking; NONE
  otherwise.
- PriorAge_s, PredictionRate_deg_s, PredictionCorrection_deg.
- PriorMatches: inherited IDs surviving final verification (accepted tracking).
- TentativeMatches, TrackingHypotheses, Tracking_s.
- Detection_s, Index_s, Solver_s, Processing_s.
- WorkerStartRealtime_s, PublishRealtime_s, WorkerToPublish_s. Worker start
  timestamp follows CPU image readback and copying; this measured latency
  excludes preview rendering and GPU readback. Solver_s includes both track
  attempt and acquisition on a fallback frame. Index_s includes cache lookup.

Run MATLAB/KST_plot_tracking_log.m on a session log to visualize solve time,
centroid time, latency, matched star counts, residual and mode. It reports
wall-clock capture scheduling throughput, not simulation time-warp rate.

Testing regimen:
1. Hold still for 20–30 frames; first acquisition then continuous tracking.
2. Rotate slowly about all axes; track with optical angular-rate prediction.
3. Stop the rotation; last-attitude fallback can rescue an inaccurate prediction.
4. Rotate rapidly into a different star field; inspect REACQUISITION and return
   to TRACKING. Confirm a failed frame does not publish a valid new estimate.
5. Change illumination; validate on lossless saved PNGs with truth. Include
   varied rotations, bright/dark galactic background and insufficient detections.
6. Compare tracking-enabled vs tracking-disabled timings at the same detector
   geometry and estimatorHz. If tracking is accurate, increase estimatorHz and
   preview FPS incrementally. The full-frame median filters remain unchanged:
   optimizing them or using predicted-star ROIs should be the NEXT performance
   step if centroiding dominates. ROI detection would need separate validation.

## Standalone tests

Open Tests/KST.CoreTests.csproj in Visual Studio 2022 (.NET Framework 4.8
Developer Pack) or from the package directory:

    dotnet build ./Tests/KST.CoreTests.csproj -c Release
    $test = "./Tests/bin/Release/net48/KST.CoreTests.exe"
    & $test

In addition to the old math/centroid tests, the executable creates a temporary
binary test catalog covering two unrelated sky fields and tests acquisition,
adaptive tracking of noisy/cluttered observations, roll through the quaternion
sign boundary, 90-degree slew and reacquisition, stale/duplicate epochs and
empty observations. A failing check returns nonzero.

With your real binary index:

    & $test "D:/path/to/KST_pattern_index.bin" --tracking

This also exercises a synthetic tracking sequence using the full calibrated
catalog and tests automatic lost-in-space reacquisition. The legacy offline
--png, --rays and catalog-only tests still use the original acquisition solver.

## Verification and limitations

Independent Python model of the new tracking logic (Tests/verify_tracking.py)
ran against 183,564 eligible vectors from your catalog. 27/27 follow-up frames
tracked with 3.666 arcsec RMS and 5.511 arcsec maximum full attitude error under
simulated 5 arcsec ray jitter, intermittent observations and clutter; stationary,
mixed-axis slew and roll were tested. All three abrupt unrelated fields and
stale priors were rejected. The initial test prior used known simulated star
associations; the Python check did not execute C# nor test the actual fallback
acquisition. The supplied C# fixture tests are intended to exercise the fallback
end to end. No C# compiler, MATLAB or KSP runtime was available here to execute
those tests. Compile/test before operational use. The verified old acquisition
algorithm is not changed.

This is not a gyro or an attitude filter. The predictor is only a search seed,
not an attitude measurement. All published accepted attitudes are new absolute
optical Wahba solutions, and the algorithm still determines the attitude from
star images, without reading Unity's attitude. The method trades some search
breadth for speed and can lose tracking at high slew rates, during severe
brightness changes, or if previous identities disappear. No guaranteed frame
rate or false-lock probability. A future gyro propagation / MEKF can replace
the optical-only predictor while keeping the same validation and reacquisition
logic.
