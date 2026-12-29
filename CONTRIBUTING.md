# Contributing to KerbalStarTracker

Thank you for your interest in contributing to KerbalStarTracker (KST)! KST is a Kerbal Space Program 1 mod that simulates spacecraft guidance, navigation, and control (GNC), with an emphasis on image-based attitude determination, sensor fusion, and autonomous maneuver execution.

Contributions of all sizes are welcome, including bug fixes, new algorithms, sensor models, performance improvements, part models, documentation, and validation results. Alternative implementations of existing algorithms are especially encouraged.

## Getting started

- Fork the repository and clone your fork.
- Create a descriptive branch from the latest development baseline, such as `fix/optical-timestamp` or `feature/gyro-temperature-model`.
- For major architectural changes, new dependencies, or changes to existing estimation and control behavior, consider opening an issue first to discuss your approach. Small fixes and documentation improvements do not require prior discussion.

Review the repository README and the KST GNC technical reference before modifying an existing subsystem.

## Development environment

The plugin is developed for **KSP 1.12.x**, using C# 7.3 and .NET Framework 4.8. KSP 1.12.5 is the recommended testing baseline. You will generally need:

- A local installation of KSP 1.
- Visual Studio 2022 with the .NET desktop development workload, or an equivalent compatible build toolchain.
- The .NET Framework 4.8 Developer Pack.
- A suitable .NET SDK for the standalone numerical test projects.
- MATLAB for offline catalog generation, algorithm development, and log analysis (optional for changes that do not use it).

Build the plugin against the assemblies from your own KSP installation. For the original project layout, an example PowerShell build command is:

```powershell
$KspRoot = 'C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program'
dotnet build .\Source\KerbalStarTracker.csproj -c Release "-p:KspRoot=$KspRoot"
```

Adjust the project path to match your checkout. If necessary, use `-p:KspManaged=...` to point directly to the game's Managed directory. Keep machine-specific paths out of commits.

Follow the repository's installation instructions and verify that the rebuilt plugin is installed in `GameData/KerbalStarTracker/Plugins`. Close KSP before replacing plugin assemblies. Use a disposable sandbox save for testing, particularly when changing automatic control or maneuver execution.

## Development principles

KST aims to be a physically meaningful GNC simulation, rather than simply a wrapper around KSP's built-in navigation and SAS.

- **Keep truth and measurements separate.** Game truth may be used to emulate sensors, implement documented calibration or idealized measurement adapters, and validate results. Do not feed true vessel attitude, true gyro bias, or other otherwise unavailable truth directly into navigation or control to improve estimated performance.
- **Preserve frame and time conventions.** Document coordinate frames, quaternion direction and composition order, units, epoch conventions, and any conversions. Be explicit about simulation time versus wall-clock time.
- **Keep numerical algorithms testable.** Where practical, separate numerical estimation, guidance, and control logic from KSP and Unity integration. Follow the existing class and partial-class structure; avoid duplicating implementations.
- **Treat uncertainty and invalid states explicitly.** Handle invalid measurements, stale data, nonfinite values, unobservable states, and saturation. Do not silently reset uncertainty or bypass existing validity, arming, abort, or actuator safeguards.
- **Introduce experimental algorithms incrementally.** Where practical, add an off, shadow, or active mode for new estimator, predictor, and controller algorithms. Preserve the established behavior until the alternative has been evaluated. Shadow mode must not affect control authority.
- **Document assumptions.** Distinguish implemented physics from idealized KSP inputs and proposed models. Cite relevant literature when introducing a published algorithm, and explain significant modifications.

Follow the existing code style and naming conventions. Keep changes focused, prefer descriptive names, and comment non-obvious mathematical or physical assumptions. Update affected configuration descriptions and documentation, including units and default values.

## Testing and validation

Testing requirements should be proportional to the scope of the change. A documentation correction does not require a flight test, but changes to core estimation, control, or burn logic should include appropriate numerical and in-game validation.

Run the relevant standalone tests where available. For example, in a checkout containing the dashboard test project:

```powershell
dotnet run --project Tests/KST.DashboardTests.csproj
```

Other test harnesses may target .NET Framework 4.8 or require the assembled numerical core via `-p:KstCoreDir=...`. Refer to the corresponding test project and README. Do not compile test harnesses into the KSP plugin.

Suggested validation by subsystem:

| Subsystem | Recommended checks |
| --- | --- |
| Optical processing | Centroid accuracy, catalog matching, independent quaternion truth error, acquisition/tracking/reacquisition, occlusion and processing latency |
| Navigation and calibration | Attitude and bias errors, covariance consistency (NIS/NEES where applicable), sensor interruptions, delayed observations, mounting uncertainty |
| Attitude control | Inertial hold, signed single-axis and combined-axis slews, rate/command limits, disturbance rejection, invalid-navigation disengagement |
| Maneuver execution and autonomy | Preview without actuation, ignition/cutoff, delivered vector delta-v and final orbit errors, warp transitions, aborts, budget and authorization checks |
| UI and integration | Vessel switching, scene changes, save/reload, window and input-lock cleanup, no unintended command or sensor changes |

For algorithm comparisons, use the same inputs, initial conditions, and random seed where possible. Include quantitative results, relevant plots or short logs, the configuration used, and any known limitations. Optical fit residuals and reported covariance are not substitutes for independent truth-error validation.

If you cannot run part of the test suite or KSP itself, state what was and was not verified in your pull request. A successful compile alone does not establish correct in-game behavior.

## Reporting bugs and suggesting features

Search existing issues before opening a new one. A useful bug report includes:

- KSP version, KST version or commit, operating system, and other relevant mods (especially visual or control mods).
- A short description of the expected and observed behavior.
- Steps to reproduce the problem, relevant spacecraft/sensor configuration, and the active algorithm modes.
- Relevant excerpts from `KSP.log`, KST CSV logs, screenshots, or a minimal reproduction case.

For feature requests, describe the problem, proposed functionality, expected benefits, and any assumptions or dependencies. Algorithm proposals are welcome even if they do not yet include a full implementation.

Remove unrelated personal information from logs and avoid uploading large images, full catalogs, or save files unless needed to reproduce the issue.

## Submitting pull requests

1. Make your changes on a focused branch and use clear commit messages.
2. Run the relevant build and validation checks.
3. Update documentation, configuration examples, and tests where appropriate.
4. Submit a pull request with a concise explanation of the change, why it is needed, and how it was tested.

A useful pull request description includes:

- **Summary:** what changed and which subsystems are affected.
- **Validation:** tests performed, results, and any remaining untested behavior.
- **Compatibility:** changes to settings, dependencies, save data, catalog formats, or existing behavior.
- **References:** related issues, literature, or external material, if applicable.

Please avoid unrelated formatting changes, generated build output, local installation paths, and third-party game binaries in pull requests. Do not commit proprietary KSP/Unity assemblies or game assets. Include only assets and data that you have permission to distribute.

## Licensing and attribution

Contributions must be compatible with the repository's [LICENSE](LICENSE). By submitting a contribution for inclusion, you confirm that you have the right to submit it under the repository's applicable license terms. Preserve existing copyright notices and attribution, and document any third-party code, assets, or other dependencies and their licenses.

If you build upon published research, other mods, or external code, cite or credit the original authors appropriately. A citation does not by itself grant permission to reuse copyrighted code or assets.

## Community and project scope

Be respectful and constructive in discussions and reviews. Questions, incomplete experiments, and negative results are welcome.

KST is a simulation and educational project, not flight-qualified spacecraft software. Maintain a clear distinction between demonstrated in-game performance, numerical test results, and unverified assumptions about real hardware.

Thank you for helping improve KerbalStarTracker!
