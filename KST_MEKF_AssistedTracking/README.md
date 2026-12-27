# Kerbal Star Tracker — MEKF-assisted optical tracking (KSP 1)

Incremental update for the existing tracking-mode, optional celestial imaging,
gyro + MEKF, and uncertainty-based validity releases. The star catalog and
binary pattern index (KSTIDX01), mounting transforms, camera model, centroid
algorithm, gyro stochastic model and original MEKF measurement/prediction
updates are unchanged. No catalog recalibration or new libraries required.

## Upgrade your existing project

Back up your validated DLL and project. In Visual Studio, replace these
existing plugin source files with the supplied versions (merge if you
customized them yourself):

- Core/KSTCatalog.cs (adds bounded KD-tree radius query)
- Core/KSTSolver.cs (adds MEKF diagnostics; original acquisition and refit unchanged)
- Core/KSTMekf.cs (adds causal read-only timestamped prediction API; existing
  covariance-based control gate unchanged)
- Integration/ModuleKSTAttitudeComputer.cs (tracking prior API and NIS fallback)
- Integration/ModuleKSTOpticalTracker.Estimator.cs (main-thread snapshot,
  worker dispatch, GUI controls and CSV fields)

ADD Core/KSTSolver.Mekf.cs. This contains the new assisted matcher, immutable
camera-frame prior, and projected covariance.

Other Core files and ModuleKSTGyroscope.cs are included unchanged for reference
and the standalone test build; do NOT add duplicates. Keep your existing
ModuleKSTOpticalTracker.cs (camera/planet/Sun rendering), optional Celestial.cs,
and all existing cfg fields. Do not copy Tests into the KSP plugin project.
Build and deploy the same plugin DLL as usual. No changes to your existing
TryGetOpticalAttitude or TryGetFusedAttitude signatures.

Add the fields from OpticalPartSettings.cfg.txt inside your existing
ModuleKSTOpticalTracker MODULE. All fields already have these defaults in C#.
Do not add them to ModuleKSTAttitudeComputer.

## How it works

1. Bootstrap through the existing lost-in-space solver, then start the MEKF
   using an accepted optical attitude. The user can turn assisted tracking
   on/off independently of the original tracking toggle.
2. At the frame acquisition UT (not the worker completion time), the camera
   module obtains an immutable MEKF attitude and 3x3 attitude covariance
   prediction. The computer must have a valid bound gyro and this exact
   optical module, and only one computer is supported per vessel.
3. If imageUT is inside the current retained gyro history, replay a clone
   from the last accepted optical anchor. Never use a correction from the
   same image or one acquired after it. If imageUT is a little ahead of the
   newest sample, propagate a clone with the last measured rate minus bias,
   for at most 0.05 simulation seconds (configurable). Inflate the covariance
   for rate-hold noise and unknown angular acceleration. This is a heuristic
   association-only allowance for extrapolation, not exact correlated-noise
   propagation. The persistent filter is not advanced or changed by predictions.
   No truth quaternion, body orientation, or ideal gyro rate enters the worker.
4. Given the configured gyro-to-camera rotation R_cg and a nominal unit
   quaternion q_g (gyro -> galaxy), the camera prior is

       q_c = q_g * inverse(q_cg)
       P_c = R_cg * P_theta * R_cg^T

   This rotates the MEKF's RIGHT-multiplicative attitude error covariance into
   camera axes, including off-diagonal correlations. It is not the same as
   applying the mounting transform in the opposite direction.
5. For each usable detected ray in the brightest 80 observations, query the
   immutable KD tree near its predicted inertial direction. Unlike the
   original optical tracking mode, **all** nearby catalog IDs are eligible.
   A strict 64-row radius query cap skips overcrowded observations; it never
   returns an arbitrarily truncated set of candidate IDs. No previous star
   identification is required, so newly entered FOV stars can be matched.
6. Project each eligible candidate b = inverse(q_c).Rotate(r_catalog) into
   one-based detector coordinates:

       f = height / (2*tan(verticalFOV/2))
       u = (width+1)/2 + f*b.x/b.z
       v = (height+1)/2 - f*b.y/b.z

   The right-error derivative db/dtheta = [b]_cross. For X=b.x/b.z and
   Y=b.y/b.z, the full 2x3 pixel Jacobian is

       J = f * [[X*Y, -(1+X*X), Y],
                [-(1+Y*Y), X*Y, X]]

   and pixel covariance is S = J * P_c * J^T + sigma_px^2 * I.
   The latter term is an illustrative centroid/calibration/model floor
   (0.8 pixels per axis), not a new optical attitude measurement covariance.

   A candidate passes if its measured-minus-predicted pixel residual d obeys
   d^T * inv(S) * d <= gateSigma^2. The 3.5-sigma ellipse has a major
   semi-axis gateSigma*sqrt(lambda_max(S)); if it exceeds the 12-pixel
   cap the candidate is skipped, not narrowed. A radius query with chord
   2*sin(min(pi,maxWindowPx/f)/2) is conservative for candidate windows
   inside the cap because the inverse pinhole map has angular Lipschitz bound
   1/f along pixel-plane displacement. The exact ellipse is still tested.

7. Reject near-tied candidate IDs (second-best Mahalanobis squared distance
   within 1 of best), greedily enforce one-to-one catalog IDs, and require at
   least 12 tentative matches. Use a direct optical Wahba fit and up to 64
   bounded two-vector hypotheses, retaining support with the old 0.060-degree
   seed gate; up to six distinct refits. Verify the final fit with the original
   full-catalog progressive refinement, 0.015-degree final angular gate,
   maximum 28.8 arcsec star fit RMS, acceptable geometry, at least 12 and
   35% optical inliers, at least 8 and 50% of tentative associations confirmed
   as the exact same observation/catalog row pairs, and a bounded attitude
   correction from the predicted attitude. Reject close-count distinct
   verified solutions. This is bounded search, not guaranteed global uniqueness.

The published quaternion is determined by optical Wahba fitting of observed
rays and validated catalog associations, NOT by fusing an optical quaternion
with the gyro prior inside the optical solver. The MEKF receives the resulting
optical-only fit at its acquisition epoch and applies the ordinary NIS-gated
delayed correction. The prior chooses associations, so selection is not fully
statistically independent: a false prior can still cause false associations.
Periodic blind checks and NIS-rejection-triggered blind acquisition reduce,
but do not eliminate, this risk. Do not treat fit RMS as truth error, or
claim that prior-assisted associations are perfectly independent.

## Settings (inside ModuleKSTOpticalTracker)

| Setting | Default | Meaning |
|---|---:|---|
| mekfAssistEnabled | true | Enable assisted association, only if trackingEnabled is also true |
| mekfMaxPrior3SigmaArcsec | 300 | Separate limit on search-prior uncertainty |
| mekfGateSigma | 3.5 | Scale of 2D Mahalanobis ellipse |
| mekfPixelSigma | 0.8 | Per-axis image-space uncertainty floor (px) |
| mekfMaxWindowPx | 12 | Hard major semi-axis cap (px) |
| mekfMaxExtrapolationSeconds | 0.05 | Maximum held-rate extrapolation in simulation UT |
| mekfExtrapAccelerationSigmaDegS2 | 10 | Heuristic angular acceleration uncertainty for extrapolation |
| mekfBlindCheckEvery | 30 | Force an independent solve after this many assisted successes since last acquisition; 0 disables periodic checks |

Keep your current maxAttitude3SigmaArcsec in the attitude computer. E.g. you
may use 30 arcsec for control and 300 arcsec for optical search. A temporarily
invalid control output due to uncertainty can still be a useful search prior
if its own uncertainty limit and gyro health/freshness checks pass. The search
prior cap does not change the control flag. The normal sensor gap/saturation,
time discontinuity, loaded/packed, active vessel and freshness checks remain.

Do not blindly enlarge the search ellipse in a dense catalog; increasingly
ambiguous associations are possible. Check logged prior uncertainty, gate size,
epoch, and elapsed extrapolation. If the tracker routinely runs ahead of the
gyro, verify physics/render timestamp synchronization, rather than simply
increasing extrapolation. The extra angular acceleration term is intentionally
configurable: high maneuver accelerations or physics/rendering lag may need a
different model. The full frame centroid detector still runs first; this
release speeds/search-stabilizes identification, not pixel readback or median
filtering. Actual solver and end-to-end performance depend on the field, noise,
KSP timing and processor; not guaranteed faster than ordinary optical tracking.

## Fallback chain and blind validation

- MEKF prior available and sufficiently certain: try MEKF_TRACKING.
- Failure/insufficient detections/ambiguity/large uncertainty/no usable prior:
  run existing optical tracking and then original lost-in-space acquisition as
  necessary, on the SAME extracted centroid array.
- No optical success: output an unsolved frame, never the predicted MEKF pose.
- After 30 assisted successes since an independent solve attempt: use pure
  lost-in-space on the next frame (no optical or MEKF prior). This is an
  independent acquisition attempt, not a mandatory blind confirmation of
  every assisted match. Failed blind frames can fall back on subsequent frames.
- If the MEKF NIS rejects its latest assisted optical measurement, request a
  pure independent acquisition on the next solve. The existing NIS gate is
  never bypassed. An already running worker may complete first.
- **Force lost-in-space acquisition** now bypasses both priors. It retains
  normal auto/live settings. Disabling tracking bypasses both predictors.
- The worker never reads live Unity/KSP objects. Only snapshot + current image
  pixels + original index are passed in. No need to modify planet/Sun rendering.

## Flight tests

1. Start at 1 Hz estimator, normal simulation time, one gyro/tracker/computer.
   Enable logs (optical "Log completed estimates (CSV)", gyro diagnostic and
   MEKF). Turn on live optical, original tracking, MEKF-assisted matching and
   MEKF. Expect ACQUISITION, then MEKF_TRACKING when a causal prior exists.
2. Hold steady, rotate slowly, test roll and changes in angular acceleration,
   then perform progressively faster slews about multiple axes. Include large
   changes in visible IDs. Compare MEKF-assisted on/off with same cadence,
   identical configuration, comparable maneuver, and new log sessions.
3. Use Save PNG + solve and the existing ground-truth option on independent
   frames with both methods; compare quaternion truth errors using your old
   MATLAB KST_compare_csharp.m. Compare NIS and MEKF covariance as before.
4. Temporarily close optical panel with gyro/MEKF running, reopen and enable
   live; the MEKF can match new stars without the old optical history. Test
   low control limit (30 arcsec) but separate search limit (300 arcsec).
5. Cross search prior limit by an extended blackout or set a smaller
   mekfMaxPrior3SigmaArcsec (maintain > initial uncertainty); confirm
   fallback to independent identification. Force lost-in-space explicitly.
   Try gyro disabled/saturation, bright sky/occultation, packed vessel, and
   sensor failures. Verify no false attitude is published on failed frames.
6. Run the updated MATLAB/KST_plot_tracking_log.m on the two sessions.
   Its new panel plots projected largest window, uncertainty, matches,
   extrapolation time and solver time. Existing validation plots remain
   usable. This script also reads older tracking logs.

Appended CSV diagnostics: MekfStatus (accepted or reason for fallback),
MekfPrior3Sigma_arcsec, MekfExtrap_s, MekfOpticalAge_s,
MekfMaxGate_px (largest tested in-cap ellipse semi-axis),
MekfTentative, MekfConfirmed (exact observation/row matches surviving optical
refit), MekfRadiusOverflows, MekfAmbiguousObservations, Mekf_s (assisted
attempt wall time). Mode MEKF_TRACKING is a successful assisted optical
measurement. Mode TRACKING is the optical-only fallback, ACQUISITION/
REACQUISITION uses lost-in-space. Solver_s on fallback includes failed
assisted search and fallback. OpticalAge_s is time since accepted optical
correction (not processing latency). A missed prediction reason is logged
even if fallback succeeds. Forced controls and periodic blind attempts
are distinguished by MekfStatus.

## Tests and verification

Open Tests/KST.CoreTests.csproj with VS 2022 / .NET Framework 4.8 Developer Pack.
Run without arguments to synthesize a two-field binary catalog, including the
existing optical tests and new tests for causal in-history replay, short rate
hold, no state mutation, frame reuse rejection, mounting covariance, projection,
KD radius completeness/cap, new field with no old IDs, deliberately biased
prior, wrong/oversized/stale prior, pure optical reacquisition and dark frame.
You can also use the original command-line options and validated index.

    dotnet run --project Tests/KST.CoreTests.csproj -c Release
    python Tests/verify_mekf_tracking.py

Independent Python numerical reference was executed: finite-difference
image Jacobian maximum discrepancy 1.07e-7 px/rad; pixel covariance
Monte Carlo relative discrepancy 0.90%; 40 of 40 synthetic alternating
disjoint field associations recovered from biased priors with 5 arcsec ray
jitter and clutter, 5.26 arcsec RMS and 13.95 arcsec maximum optical-only
quaternion error, median 70 confirmed matches. Unrelated field, overly
uncertain prior and empty image were rejected. Python uses KD radius
queries and optical-only Wahba/SVD with iterative residual rejection,
not the C# exact bounded TRIAD/refinement or Unity timing. The environment
has no C# compiler, MATLAB, or KSP runtime; C# unit tests and in-game
accuracy/speed must be verified there.
