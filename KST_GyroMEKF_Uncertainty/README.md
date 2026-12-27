# Kerbal Star Tracker — gyro and multiplicative EKF (KSP 1)
## Uncertainty-based validity update

Incremental add-on for the existing C# optical tracker (including the tracking
and optional celestial imaging updates). It does not replace the optical
solver, star catalog, part model or existing camera code.

## Upgrade from the previous gyro/MEKF release

Replace ONLY these existing plugin source files:
- Core/KSTMekf.cs
- Integration/ModuleKSTAttitudeComputer.cs

The gyroscope, optical estimator and existing KSTMath.cs are unchanged.
The archive includes the complete original core and integration sources
for a fresh installation, plus updated standalone tests.

In your existing ModuleKSTAttitudeComputer PART configuration, remove
`maxCoastSeconds = 120` (or any other previous value) and insert
`maxAttitude3SigmaArcsec = 300`. Do not confuse this with the time units
of the old setting. Keep all your original gyro, optical, mounting and
history settings unchanged. Rebuild/deploy the DLL. Update
MATLAB/KST_compare_mekf.m to view the new diagnostic plot. Older logs
remain compatible with the MATLAB script.

This is an output-validity change, not a change to the gyro noise,
MEKF propagation or optical measurement covariance.

## 1. Install in Visual Studio

Add these four source files to the **existing** KerbalStarTracker plugin project:

- Core/KSTGyroModel.cs
- Core/KSTMekf.cs
- Integration/ModuleKSTGyroscope.cs
- Integration/ModuleKSTAttitudeComputer.cs

Keep the project's existing Core/KSTMath.cs. The included duplicate is only
for the standalone .NET Framework 4.8 console tests; do not add it as a
second copy. The existing ModuleKSTOpticalTracker must have the public
TryGetOpticalAttitude(double, out Q4, out double) API from the tracking-mode
update. Its Q4 maps camera to GalaxyCubeControl local axes, and its timestamp
is the **image acquisition UT**, not the completion time.

Build the existing project with its normal KSP/Unity references and deploy
the resulting DLL as before. No new external runtime libraries are required.

For a first test, add both MODULE blocks in PartModuleExamples.cfg.txt
inside your current camera PART, leaving its original MODULE intact.
Set gyroTransformName to exactly your camera's opticalTransformName and
gyroBoresightEuler to exactly the camera's boresightEuler (including any
180-degree corrective offset). For identical sensor axes, leave
gyroToCameraEuler = 0, 0, 0. Do not use two gyro or tracker modules on one
vessel for this first version. This needs no new model asset.

For a separate gyro part later, use ModuleKSTGyroscope in that part's cfg,
ModuleKSTAttitudeComputer in one avionics part, and specify a surveyed
constant rotation gyroToCameraEuler (maps gyro vector components into
camera components). Mounts must be rigid and their relative alignment
known. Do not infer it from live object transforms in the estimator.

## 2. Sensor design

The ideal gyro transducer internally samples orientation of its mount
relative to GalaxyCubeControl at consecutive physics updates in
simulation time. All estimator-facing data are timestamped, perturbed
rate samples in the gyro's axes (rad/s), not pose.

q_sg = inverse(q_gw) * q_sw
omega_ideal = Log(inverse(q_sg_previous) * q_sg_current) / dt

Here Log gives a rotation vector in radians (not half-angle). Quaternions
are active, scalar-first Hamilton convention; q_sg maps gyro to galaxy.
The shortest quaternion arc avoids sign discontinuities; high-frequency
sampling and reasonable range are essential to avoid aliasing rotations.
Quaternion increment is an equivalent constant body rate across an interval,
not finite-difference Euler angles. Use sampled, actual dt from UT. This
accounts for rotating reference frames in principle, but KSP rendering and
physics transforms can update on different schedules; validate a stationary
inertial craft and rotating craft to detect reference-frame artifacts.
Unity transform inputs are single precision, so very small increments can
be affected by rounding.

Model:
  b[k+1] = b[k] + sigma_b * sqrt(dt) * N(0,I)
  omega_m = omega_ideal + (b[k]+b[k+1])/2 + sigma_arw/sqrt(dt) * N(0,I)
  apply finite full scale and rate quantization.

Defaults (example values, not measured specifications):
- Requested sample rate 50 Hz (limited by actual physics updates)
- Startup bias per axis: Gaussian standard deviation 30 deg/h
- Angle random walk: 0.05 deg/sqrt(h)
- Bias rate random walk: 10 (deg/h)/sqrt(h)
- Range +/-250 deg/s; quantization step 0.0001 deg/s
- Reproducible seeded RNG. The bias persists through temporary sensor
  interruptions within the module lifetime; new module creation resets it.
  Bias does not evolve during unavailable intervals in this prototype.

Configure all of the above in the part cfg. Set errors to zero for an ideal
sensor (use nonzero optical noise and a reasonable range). Use more than one
seed for Monte Carlo testing. Scale factor, cross-axis coupling, misalignment,
temperature effects, flicker/bias instability, time correlation and exposure
smear are future refinements, not included. The fixed relative gyro-camera
alignment is separate from those errors.

## 3. MEKF

State: nominal unit quaternion q (gyro -> galaxy) and estimated three-axis
bias b. Covariance P is 6-by-6 in [delta-theta (rad), delta-bias (rad/s)].
Right multiplicative convention: q_true = q * Exp(delta-theta).
Propagation: q <- q * Exp((omega_m-b_hat) dt). Linearized error dynamics:
F = [[-skew(omega_m-b_hat), -I], [0,0]].
Process covariance uses independent rate/angle white noise and bias random
walk (plus an approximate independent quantization-noise term); short
Taylor substeps and Simpson integration for discrete covariance.
Optical innovation: Log(inverse(q_pred) * q_optical_gyroToGalaxy).
H = [I,0]. Joseph update and right-Jacobian covariance reset.
For the independently validated tracker, start with 1 arcsec cross-axis
and 3 arcsec roll (1-sigma, not guaranteed confidence). R is rotated
from camera into gyro coordinates. Tune these with more independent
ground-truth data; per-frame star fit RMS is not an attitude measurement
standard deviation.

The first valid optical measurement initializes the attitude. Bias is
initialized at zero with configured startup covariance. No simulated
truth quaternion or bias is used to initialize or update the filter.
A 3-D NIS gate of 16.27 is used (~99.9% chi-square acceptance under the
model assumptions). Reject outliers; the first optical acquisition is
trusted subject to the existing optical-valid flag. Optical age is now
only diagnostic. Neither an optical blackout nor
exceeding the uncertainty limit automatically resets the state. Optical
reacquisition uses the ordinary NIS-gated measurement correction, including
the existing bias estimate and full covariance. A genuine loss of gyro
continuity (or manual Reset MEKF) still requires fresh initialization.

Optical estimates arrive after their acquisition times. A 20-second gyro
history allows correction at the optical epoch, then replay of gyro
increments to current sample time. This implementation accepts strictly
increasing optical acquisition times, not arbitrary out-of-order updates.
Within an interval, replay treats the measured rate as constant.
For optical times between gyro samples, splitting that sample approximates
noise as white independent increments; exact interval-noise correlation
is not modeled. It is a useful small-dt approximation to validate.

### Uncertainty-based output gate

Extract the top-left 3x3 attitude covariance P_theta in rad^2. The largest
eigenvalue lambda_max gives the worst-direction attitude-error variance:

    max3SigmaArcsec = 3 * sqrt(lambda_max(P_theta)) * 3600 * 180 / pi

Use the full covariance (including cross-axis correlations), not just the
largest diagonal standard deviation. The normalized symmetric eigensolver
is already present in KSTMath.cs. The metric is the longest semi-axis of
a 3-sigma covariance ellipsoid; it is not a guaranteed bound on the actual
3-D rotation error, nor a 99.7% simultaneous probability region in 3-D.
The configured 300 arcsec (0.0833 deg) limit is a provisional design choice,
not a hard limit on actual attitude error. A finite, nonnegative principal
uncertainty at or below the limit is eligible for output, provided other
health checks pass.

The output validity flag becomes UNCERTAINTY_EXCEEDED above the threshold.
The filter still propagates q, bias and P, trims its history normally,
and accepts only NIS-consistent optical updates. When the uncertainty
falls below the limit again, the output becomes VALID without resetting
the bias. History duration limits how late an image can arrive and is
not a limit on the interval between optical observations.

Gyro gaps/saturation, packed/on-rails flight, active vessel changes,
unavailable or stale gyro, uninitialized state, and invalid covariance
still withhold output. An excessively long outage can violate the MEKF
small-angle assumptions despite this output gate. If true loss of lock
causes repeated NIS rejection, obtain a verified optical solution and
manually reset MEKF; there is no automatic NIS bypass or large-error
reacquisition logic. No attitude controller or star predictor yet.

## 4. Flight validation

1. Launch a rigid craft with one tracker, gyro and computer. Use normal
   time, no time warp. Get a clear sky. Start by checking the gyro rate
   PAW field for sensible units, actual cadence, axes and sign.
2. Enable **Toggle gyro validation log** and **Toggle MEKF log** in PAW.
   The truth fields in the gyro log are only for offline testing.
3. Open the optical tracker panel with calibrated index loaded, switch
   on Live optical attitude and tracking, and choose Toggle MEKF.
   Wait for INITIALIZED, then OPTICAL_ACCEPTED / VALID. Check the optical
   age, estimated bias in deg/h and new Max attitude 3σ field, displayed
   as current principal uncertainty / configured threshold in arcsec.
4. Test steady sky pointing, all three rate axes, and moderate slews.
   Begin with ideal gyro settings for sign/time/alignment validation,
   then repeat with nominal noise. A gyro rate near zero while holding
   inertially should show bias/noise, not a large false rotation.
5. Close the optical window (temporarily no observations), rotate for
   5–20 seconds and reopen. The filter should coast, covariance grow,
   then correct. Try an occluded or bright sky; it should not accept
   false star matches as reliable updates. Test gyro saturation/gaps
   and verify stale/invalid status. Do not time warp during baseline.
6. Toggle logging off to flush both CSVs. The files are in
   KSP/Screenshots/KerbalStarTracker (choose corresponding .gyro.csv
   and .mekf.csv files from the same flight in MATLAB/KST_compare_mekf.m).
   It joins exact gyro sample timestamps and plots quaternion error,
   right-error components against +/-3 sigma, NIS, optical age and bias.
   In new logs it also plots principal-axis 3-sigma uncertainty against
   the configured limit, marks invalid output, and reports the first
   uncertainty crossing. New CSV fields: Attitude3SigmaMax_arcsec,
   Attitude3SigmaLimit_arcsec and ValidityReason. The existing Valid field
   is still 1/0.
7. Deliberately set maxAttitude3SigmaArcsec = 60 for a crossing test.
   Once initialized, disable optical observations and wait for uncertainty
   to exceed the limit (the PAW should report UNCERTAINTY_EXCEEDED; the
   internal attitude and bias remain visible for diagnostics). Reenable
   the optical tracker, allow accepted updates to reduce uncertainty, and
   check that VALID returns without a zero-bias reset. Compare with the
   300 arcsec setting. Do not change the gyro noise just to cross the
   threshold. If the initial estimate is invalid due to latency/bias
   uncertainty, allow optical updates to converge first.

Quaternion error: 2 atan2(norm(vector(q_hat^-1*q_true)),
abs(scalar(q_hat^-1*q_true))) converted to arcseconds. Use quaternion
difference instead of subtraction of component arrays. Record logs from
the same flight; repeated timestamp corrections retain the latest result.
MATLAB does not require estimated bias to exactly match a stochastic
true bias. Examine consistency as well as accuracy.

## 5. Test before deploying

Standalone core unit tests (VS 2022 / .NET Framework 4.8 Developer Pack):
open Tests/KST.NavTests.csproj or from a Developer Command Prompt:
  dotnet run --project Tests/KST.NavTests.csproj -c Release

They test quaternion sign crossing, ideal rate, gyro saturation, delayed
correction parity, random motion, gross outlier rejection, bias convergence,
principal uncertainty with correlation/rotated axes, covariance invalidation,
stale gyro, delayed recovery after exceeding the uncertainty limit and
a 150 s coast that stays valid with sufficiently low uncertainty.

Independent numerical reference tests (NumPy/SciPy):
  python Tests/verify_mekf.py
  python Tests/verify_uncertainty.py

The latter uses a stationary small-angle, zero-process-noise reference for
the two limiting cases: crossing the uncertainty threshold before an old
time limit, and remaining eligible after a long blackout despite elapsed time.

The reference is not a substitute for compiling the C# tests or testing
inside KSP. This package was not compiled against Unity/KSP assemblies
in the delivery environment. Validate reference synchronization, mounting,
physics cadence, startup, saturation, delayed updates and actual accuracy
in game before passing the output to control.

## 6. Sensor output for future control

The computer exposes:
  bool TryGetFusedAttitude(double maxAgeSeconds,
      out Q4 gyroToGalaxy, out double measurementUT)

This returns false when the estimate exceeds the principal-axis 3-sigma
limit or fails a gyro/initialization/freshness check. It returns true again
after covariance recovery without requiring a reinitialization. The
maxAgeSeconds argument is the maximum age of the latest fused gyro epoch,
NOT the age of the last star-tracker measurement. It returns the
gyro frame orientation, not the vessel reference/control transform.
Apply a known fixed mounting transform when using the estimate for a
controller, and design the controller around sensor validity. Neither
spacecraft actuation nor automatic pointing is enabled by this package.
