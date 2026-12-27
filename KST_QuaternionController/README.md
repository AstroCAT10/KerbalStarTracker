# Kerbal Star Tracker: sensor-based quaternion attitude controller (KSP 1)

First closed-loop release, building on the validated predictive ROI tracker,
gyro and delayed MEKF. Intended for a simple rigid spacecraft in orbit at
1x simulation speed, with working stock reaction wheels in normal/pilot
control, SAS and RCS off, no throttle or other steering mods. This is a
game mod, not flight hardware software.

## Install

Back up the current working project and DLL. In the existing Visual Studio
KSP project:
- REPLACE Core/KSTMekf.cs (only adds partial declaration and reset serial).
- ADD Core/KSTMekf.Control.cs and Core/KSTControl.cs.
- REPLACE Integration/ModuleKSTAttitudeComputer.cs (adds control navigation
  API and shared gyro queue draining; existing MEKF behavior remains).
- ADD Integration/ModuleKSTAttitudeController.cs.
- Other Core files are unchanged copies from the PredictiveROI release,
  included so Tests/KST.CoreTests.csproj is self-contained. Do not duplicate
  them or overwrite local improvements. Do not include Tests in the KSP DLL.
- Keep your existing ModuleKSTGyroscope.cs, optical tracker renderer,
  ROI integration, calibrated mounts, index and configurations.
  In particular, retain gyroTimestampLagSeconds=0.02 at the validated
  50 Hz physics timestep. No camera or catalog change needed.
- Add the entire MODULE from AttitudeControllerPartSettings.cfg.txt to one
  existing avionics part or to a new custom flight computer part. Exactly
  one controller, MEKF, gyro and tracker per active vessel.
- Rebuild and deploy the usual DLL. If using a non-default older KSP version,
  verify FlightCtrlState and UI attributes against its assemblies.

## How to test

1. Use a simple rigid, balanced craft in orbit. Include a functional command
   pod/probe core, powered stock reaction wheel(s) in normal/pilot control,
   adequate EC, the existing gyro/optical/MEKF and the controller module.
   No atmospheric controls, throttle, RCS, other autopilot/steering plugins,
   or asymmetric external torque. Do not stage, dock, switch control point,
   change wheel authority, move sensor mounts, or change inertia after
   calibrating. Use 1x time and the validated physics timestep.
2. Start gyro, optical tracking (ROI, compare off), fusion and diagnostic logs.
   Wait for the MEKF to converge and show VALID. Manually despin with SAS if
   desired, then TURN SAS OFF; ensure rates below 0.25 deg/s. RCS off.
3. Click "Calibrate wheel response". The controller sends small positive and
   negative normalized commands on each pitch/yaw/roll axis in turn, with
   zero-command settle intervals. It estimates each angular response from
   measured bias-corrected gyro rate slopes, never Unity orientation or
   Rigidbody rate. This takes about 4 seconds at the default settings.
   It releases control after calibration. The PAW will say Ready and B
   condition, with the columns printed in KSP.log and the CAL_DONE CSV row.
   A weak, non-opposed, singular, residual-rate or navigation failure stops
   calibration rather than silently assuming the signs. The pulse command
   and duration can be changed in the part menu before retrying. A small
   spacecraft with strong wheel torque may need lower amplitude / shorter
   pulse (or reduce wheel authority before calibrating); a very sluggish
   craft may need larger amplitude / longer pulse. Manually despin before
   each retry. No automatic resumption after any stop.
4. Click "Hold current inertial attitude". This snapshots the MEKF gyro-to-
   galaxy quaternion at the current control epoch. Record 20 s of hold.
   Try a SMALL relative slew first (5 or 10 deg selected in the slider),
   using "Slew about gyro X", Y, or Z. Signed slider sets direction.
   These are gyro axes, not KSP pitch/yaw/roll; each command starts from
   the current predicted attitude, then holds the resulting inertial target.
   After confirming each axis, try 20 deg and combined sequential slews.
   "Hold configured inertial q" uses targetW/X/Y/Z from cfg (unit normalized)
   in the galaxy reference; it is rejected if initial target error exceeds
   maxTargetError_deg. Defaults (identity) are not necessarily a useful target.
5. Test automatic disengage separately: turn SAS on, or switch gyro off,
   or interrupt optical tracking until the existing MEKF 30 arcsec validity
   threshold fails. Verify STOP row, no more HOLD commands, manual control
   works, and there is no automatic re-engagement. To resume, explicitly
   press Hold or a slew button after validity recovers; recalibrate if
   configuration changed. Manual override also stops control. If a conflicting
   autopilot or trim causes input override, remove that conflict; do not
   disable the interlock just to get a test to run.
6. Select the calibration and hold .control.csv logs in
   MATLAB/KST_plot_control_log.m (multi-select). Optional .gyro.csv is used
   ONLY offline to compare the control-epoch navigation and true target
   error; gyro truth timestamps must be corrected and in the same epoch.
   The calibration and hold sessions are separate log files (closed on stop).
   Retain tracking and MEKF CSVs too, including the last STOP reason.

## Control law and frames

q and qd are active gyro -> GalaxyCubeControl quaternions. The current error
is e=Log(inv(q)*qd), shortest right-error rotation vector in gyro axes [rad].
For a stationary target, measured angular rate w = gyro measurement - MEKF bias.
The bounded cascaded PD law is:

  wdes = normClamp(Ka * e, maxSlewRate)
  ades = normClamp(Kw * (wdes - w), maxAcceleration)
  u = B^-1 ades

with uniform scaling if any pitch/yaw/roll command exceeds maxCommand.
Near the target (no limits), ades = Kw*Ka*e - Kw*w. Gains are in 1/s,
accelerations radians/s^2, and u is dimensionless, NOT an N*m torque.
Default Ka=0.8, Kw=2.5 gives a small-signal model with wn=sqrt(2) rad/s
and damping ratio 0.884 if calibration is accurate. No integral term
or feed-forward for moving targets yet. Do not claim actual dynamics
are exactly this model. Rate/acceleration/command limits remain active.

B = [Bp By Br], rad/s^2 per unit normalized control. Each column comes
from (positive slope - negative slope)/(2*pulseCommand). Time-tagged
gyro samples (distinct sample UTs) within each phase are fit linearly;
the initial/final 60 ms are excluded. Opposing response checks, minimum
response and fit sample count, matrix conditioning and safe speed gate
reject bad calibration. B is estimated once in flight and not saved across
sessions. It can represent non-aligned gyro axes and unequal wheel/inertia
response; a fixed linearized model is only valid for a given rigid craft and
actuator configuration. Nonlinear gyroscopic terms, flex, actuator saturation,
authority changes and external torques are not modeled. Recalibrate after
any change. The module observes the control-reference Transform identity and
vessel/part count only (not its pose), to reject obvious reference/topology
changes. It cannot detect every mechanical/mass/authority change.

## Navigation timestamp and safeguards

Control calls the new MEKF API at callback UT. It drains already available
gyro samples and obtains the latest corrected state + bias + measured rate in
the same filter epoch. It checks the existing sample-epoch MEKF uncertainty
limit (keep 30 arcsec), then propagates a clone only for the bounded gap
(max 65 ms; typically 20-40 ms in the validated clock setup). Equal epochs
are allowed. Uses held last bias-corrected rate, includes conservative
held-rate/unknown acceleration covariance inflation (heuristic, not a full
correlated noise model), and checks a separate default control-epoch 3sigma
budget of 75 arcsec. This larger budget accommodates the short extrapolation,
does not change the actual MEKF validity limit, and is not a claim of
75 arcsec accuracy. Maximum age or uncertainty failure disengages. Inspect
logged Extrap_s and predicted-epoch sigma; if this rejects often, investigate
callback timing/frame load, do not blindly relax limits. No persistent MEKF
state is mutated by the extrapolation itself; it does incorporate newly
available gyro measurements into the usual persistent MEKF queue.

Uses Vessel.OnFlyByWire to write only FlightCtrlState.pitch/yaw/roll. KSP
does actuator allocation internally; controller deliberately restricts the
test to reaction wheels (RCS and SAS off; user must ensure no other sources
of steering). Controller does not call the stock attitude autopilot. No
world attitude or body angular velocity is obtained from KSP for feedback.
Callbacks unsubscribed on stop, scene disable, or destroy. No throttle,
translation or SAS switching. Incoming manual/conflicting rotation input,
throttle >1%, control reference/vessel change, invalid navigation/epoch,
timing discontinuity, time warp, measured rate/error limits, and nonfinite
output all latch stop. Stop releases authority (does not command braking
or turn on SAS), and requires user action to resume.

The callback and reference identity are described in the KSP 1.12.4
community API reference:
https://kspmoddinglibs.github.io/KSPDocsSite/class_vessel.html
Normalized controls and control-point behavior:
https://ksp-kos.github.io/KOS_DOC/commands/flight/raw.html
https://ksp-kos.github.io/KOS_DOC/commands/flight/systems

## Log fields and verification

Event CAL_START/CAL/CAL_DONE/TARGET/HOLD/STOP; actual callback UT, sample
start/end UT, last optical acquisition, source/predicted uncertainty, epoch
and filter session, controller-epoch quaternion, sample-epoch quaternion,
fixed target, sensor rates and bias, rotation-vector error, desired rate and
acceleration, normalized commanded inputs, saturation flags, calibration axis
(0 pitch,1 yaw,2 roll), phase (0 settle,1 positive,2 negative), regression
sample count, calibrated B columns in deg/s^2 per unit input and condition.
STOP rows describe why authority was released; their zero command fields
are diagnostic markers, not an applied command. Calibrated B condition is
the Frobenius condition metric (minimum 3 for a scaled orthogonal matrix).

Tests: the standalone console project is NET Framework 4.8/C# 7.3.
From Visual Studio Developer PowerShell:

    msbuild Tests\KST.CoreTests.csproj /t:Build /p:Configuration=Release
    .\Tests\bin\Release\net48\KST.CoreTests.exe

Added C# tests for sign invariance, axis inverse, calibration rejection,
damping sign, limiting, simple simulated convergence, same-epoch control,
read-only prediction, uncertainty/staleness and saturation. The independent
SciPy script Tests/verify_controller.py was executed: a noisy synthetic
bipolar calibration had 3.01% relative matrix error and 10/22/45-degree
slews converged in a simple acceleration model. These are implementation
reference checks, not in-game results. The host lacks the C#/.NET Framework,
Unity and KSP runtime; C# build and first real in-game closed-loop tests are
pending. Default controller gains and pulses are deliberately provisional.
