# Kerbal Star Tracker — gyro and multiplicative EKF (KSP 1)

Incremental add-on for the existing C# optical tracker (including the tracking
and optional celestial imaging updates). It does not replace the optical
solver, star catalog, part model or existing camera code.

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
trusted subject to the existing optical-valid flag. Long optical gaps
eventually invalidate the output and a new optical acquisition can
initialize again.

Optical estimates arrive after their acquisition times. A 20-second gyro
history allows correction at the optical epoch, then replay of gyro
increments to current sample time. This implementation accepts strictly
increasing optical acquisition times, not arbitrary out-of-order updates.
Within an interval, replay treats the measured rate as constant.
For optical times between gyro samples, splitting that sample approximates
noise as white independent increments; exact interval-noise correlation
is not modeled. It is a useful small-dt approximation to validate.

The filter invalidates on gyro gaps/saturation, packed/on-rails flight,
active vessel changes, or too-old output. It coasts with gyro only during
optical loss for up to 30 s by default. It is not yet a controller, nor
is the fused attitude used as predictor for star pattern tracking.

## 4. Flight validation

1. Launch a rigid craft with one tracker, gyro and computer. Use normal
   time, no time warp. Get a clear sky. Start by checking the gyro rate
   PAW field for sensible units, actual cadence, axes and sign.
2. Enable **Toggle gyro validation log** and **Toggle MEKF log** in PAW.
   The truth fields in the gyro log are only for offline testing.
3. Open the optical tracker panel with calibrated index loaded, switch
   on Live optical attitude and tracking, and choose Toggle MEKF.
   Wait for INITIALIZED, then OPTICAL_ACCEPTED / VALID. Check the optical
   age, estimated bias in deg/h and estimated uncertainty in arcsec.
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
correction parity, random motion, a 20-second optical outage, gross
outlier rejection, and bias convergence. The included independent Python
reference test uses NumPy and SciPy:
  python Tests/verify_mekf.py

The reference is not a substitute for compiling the C# tests or testing
inside KSP. This package was not compiled against Unity/KSP assemblies
in the delivery environment. Validate reference synchronization, mounting,
physics cadence, startup, saturation, delayed updates and actual accuracy
in game before passing the output to control.

## 6. Sensor output for future control

The computer exposes:
  bool TryGetFusedAttitude(double maxAgeSeconds,
      out Q4 gyroToGalaxy, out double measurementUT)

This returns false when the estimate is invalid or stale. It returns the
gyro frame orientation, not the vessel reference/control transform.
Apply a known fixed mounting transform when using the estimate for a
controller, and design the controller around sensor validity. Neither
spacecraft actuation nor automatic pointing is enabled by this package.
