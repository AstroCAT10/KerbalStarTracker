# KerbalStarTracker — Phase 1 (KST-01)

A **source-only prototype for Kerbal Space Program 1.12.x**. This project adds a separate radial part with an independently oriented, off-screen galaxy camera, a live preview and PNG export. It does not read orientation as a sensor result. The actual orientation is used inside the physical imaging simulation only to mount the camera. No attitude solution is implemented yet.

## 1. Build prerequisites (Windows)

- A local KSP 1.12.x installation (1.12.5 is the recommended target).
- Visual Studio 2022 Community with the .NET desktop development workload, or an installed .NET SDK with an editor of your choice.
- .NET Framework 4.8 **Developer Pack/targeting pack**, not merely the runtime.
- Unity/Blender/PartTools are optional for now. The placeholder part references a model in your KSP installation; no stock game assets or binaries are redistributed.

Find KSP's root (the directory containing `KSP_x64.exe` and `GameData`). Steam: Library > KSP > Manage > Browse local files. Verify `KSP_x64_Data/Managed/Assembly-CSharp.dll` exists. Don't use KSP 2 DLLs or the `Assembly-CSharp.dll` of a blank Unity project.

## 2. Build and install

1. Extract the entire archive into a working directory **outside** the game's GameData.
2. Open PowerShell in the extracted `KerbalStarTracker_Phase1` directory. Replace the example path with your actual KSP location:

   ```powershell
   $KspRoot = 'C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program'
   dotnet build .\Source\KerbalStarTracker.csproj -c Release "-p:KspRoot=$KspRoot"
   ```

   The project targets net48 and references DLLs from your game. It stages only `KerbalStarTracker.dll` inside `GameData/KerbalStarTracker/Plugins` automatically after a successful build. If using Linux/macOS, use the actual path to the game's `Managed` directory with `-p:KspManaged=...` and a compatible C#/.NET Framework reference-assembly toolchain. This guide is Windows-first.

3. Confirm that `GameData/KerbalStarTracker/Plugins/KerbalStarTracker.dll` now exists in the extracted project. If it doesn't, do not install: fix the build errors first.
4. With KSP closed, copy `GameData/KerbalStarTracker` from the extracted project into the game's `GameData`. Do not copy the entire extracted repository or create `GameData/GameData`. Do not copy any KSP/Unity reference DLLs.

   ```powershell
   Copy-Item .\GameData\KerbalStarTracker -Destination "$KspRoot\GameData" -Recurse -Force
   ```

5. Launch the game. In a sandbox save, find **KST-01 Optical Star Tracker** in Science. Attach it to the outside of a small probe with a reaction wheel and electricity. The original stock accelerometer stays unchanged.
6. Put the probe into orbit, leave map view, and use 1x time warp. Right click the KST-01 and choose **Open star tracker camera**. Press **Save PNG** to save the next acquired image in `<KSP root>/Screenshots/KerbalStarTracker/`.

### Using Visual Studio instead of the command line

Open `Source/KerbalStarTracker.csproj`. You can supply the same `KspRoot` property using an environment variable named `KspRoot` (set it before launching Visual Studio) or add a local property directly under the main `PropertyGroup` in the project file:

```xml
<KspRoot>C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program</KspRoot>
```

Build Release. The same staging step runs. Keep your personal absolute path out of any shared repo.

## 3. What the code does

- `part.cfg` defines the part, model path, attachment, mass, optical properties and `MODULE` class.
- `ModuleKSTOpticalTracker.cs` implements a `PartModule` bound to one sensor. When opened, one independent, disabled-by-default Unity camera renders into an ARGB32 render texture at up to the configured real-time frame rate. The stock galaxy camera supplies layer/camera settings and a skybox-compatible position, but never the optical boresight. It is not changed by this module.
- The boresight is the orientation of the model's `opticalOrigin` transform (+Z forward, +Y up), or the local part axes if the marker is absent. The configurable Euler rotation is relative to that frame.
- Frame capture uses `ReadPixels` followed by lossless PNG encoding; the saved file does not contain attitude or orientation. The detector is rendered using the actual game background, not a separately generated star pattern.
- Capture is deliberately galaxy-only: scaled planets, Kerbol, atmosphere, spacecraft and other occluders are not composited. This version also does not consume EC, simulate exposure/noise/bit depth, solve stars, fuse sensors or command spacecraft.
- The preview runs only for the active loaded vessel when the window is open and pauses for packed/on-rails vessels. Update/cleanup are in the module. A rendering exception is logged and the camera must be closed and reopened to retry.

## 4. Configuration

`GameData/KerbalStarTracker/Parts/StarTracker/part.cfg`:

```ini
MODULE
{
    name = ModuleKSTOpticalTracker
    detectorPixels = 1024
    fieldOfViewDegrees = 20
    framesPerSecond = 5
    opticalTransformName = opticalOrigin
    boresightEuler = 0, 0, 0
}
```

`fieldOfViewDegrees` is the vertical FOV; square detector means horizontal FOV is the same. The acquisition rate is real-time and limited by game frame rate. Change the cfg in your game's installed mod folder and restart KSP to reload. The supplied stock-model node/boresight settings are provisional. If the sensor clips into the craft, find the stock sensor's own cfg (`GameData/Squad/Parts/Science/sensorAccelerometer/sensorAccelerometer.cfg`) and use its `node_attach` values as the starting point; keep the new part name and module. `boresightEuler` adjusts optical direction relative to the chosen model frame.

## 5. Acceptance tests (use stock KSP graphics initially)

1. Part is present in the editor; no `[ERR]` about missing models/modules in `KSP.log`.
2. Camera opens in orbit at 1x, frame counter advances, image has stars. Test in a dark area of sky. The first frame logs the stock galaxy camera/layer mask and clear flags.
3. Keep the probe attitude fixed using stock SAS **for this test only**. Orbit the player's external view around it. The star pattern should remain fixed, except possible changes in skybox brightness or rendering. If the image moves with the player's view, the coordinate/render setup needs correction before proceeding.
4. Rotate the probe itself with pitch/yaw/roll. The sky image should translate/rotate. A complete rotation should return approximately to the same image. Roll about the actual optical boresight should rotate the pattern around its center.
5. Capture two PNGs before and after a maneuver. They should be 1024 x 1024 and differ. A PNG of a stationary probe should show the same star locations. Inspect the image in MATLAB (`I = imread('file.png'); imshow(I,[])`) or Python.
6. Close/reopen the window, switch vessels, return to Space Center. No remaining camera window or repeated exception. Verify a packed vessel does not produce fresh frames.

### Troubleshooting

- **Build: missing Assembly-CSharp.dll / CS0246** — check the explicit `KspRoot` and `KspManaged` paths and make sure references are from KSP 1.12.x. If a specific dependency is named in CS0012, add a Reference for that DLL from the same Managed folder with `Private=false`. For MSB3644, install the net48 Developer Pack.
- **Part missing** — confirm the new cfg and DLL are in the correct GameData subtree. Search KSP.log for `KST_OpticalStarTracker01`, `ModuleKSTOpticalTracker`, or `[KerbalStarTracker]`. Confirm the referenced stock model exists.
- **Part appears but camera option missing** — likely the plugin failed to load or the class name differs from `MODULE.name`. Search for `AssemblyLoader` errors and the module name.
- **Black preview with advancing frame counter** — the galaxy source may be faded by the game's scene brightness, have a different layer setup, or depend on a source-specific shader/callback. Test in orbit, stock visuals, no map view. Save a PNG and inspect brightness with MATLAB (`max(I(:))`) rather than relying on screen appearance. Send the `[KerbalStarTracker]` source log line plus nearby warnings/errors and screenshot. Do not assume a black image means no stars.
- **Pattern moves when only player view moves** — there is an additional galaxy-frame transform or skybox shader dependence. Record the result and fix this before building the catalog; do not bypass the optical pipeline by outputting object orientation.
- **Lag** — reduce detectorPixels to 512 and framesPerSecond to 2. Save PNGs sparingly. Phase 2 can use async GPU readback if compatible with the actual KSP graphics backend.

## 6. Replace the temporary mesh with an original part

Once the camera tests pass, use Unity 2019.4.18f1 and the corresponding KSP PartTools package (community quick-start: https://github-wiki-see.page/m/the-dev-hole/the_ksp_1_modding_bible/wiki/Quick-Start-Guide%3A-Unity-%26-Part-Tools). Start with Unity primitives or an original Blender mesh. Use meters and root scale (1,1,1).

Suggested original model, with the attachment plane at Z=0 and optics looking toward +Z:

- Base housing: 0.18 x 0.16 x 0.10 m, centered at (0,0,0.05).
- Optical barrel: 0.10 m outer diameter, 0.12 m long, centered at (0,0,0.16).
- Black aperture at the front (Z=0.22), with a lens/open bore if desired. This geometry is decorative in Phase 1.
- Box collider on body (simple convex collider geometry, no collider across the aperture needed for this phase).
- Add an empty GameObject named `opticalOrigin` at (0,0,0.225), rotation (0,0,0). Its blue +Z arrow must point out of the front aperture; parent it under the exported part root. It should have no Camera component.
- Assign KSP-compatible materials (e.g. KSP/Diffuse, if available in the PartTools shaders). Import original textures only if needed.

Attach the PartTools exporter to the root and write `model.mu` with textures into `GameData/KerbalStarTracker/Parts/StarTracker`. Change the MODEL and radial node in `part.cfg` to:

```ini
MODEL
{
    model = KerbalStarTracker/Parts/StarTracker/model
}
node_attach = 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0
```

For the suggested geometry this puts the radial node at the back with an outward normal of -Z. Verify direction/placement in the editor, adjust if necessary. Leave `opticalTransformName = opticalOrigin` and `boresightEuler = 0, 0, 0`. A different model orientation requires adjusting the node or the marker. Take care not to ship stock assets, executables or assemblies.

## 7. Next milestone

The first star catalog can be built by calibration imaging or analysis of the actual accessible stock skybox in a fixed celestial basis. During operation, the star identification and attitude solver must not receive the camera transform. Use captured PNGs to prototype segmentation/centroiding in MATLAB. Next, establish the mapping between detector pixels and catalog directions and verify it across changes in the vessel's and player's camera orientations.

## Verification status

This is source code and configuration, not a precompiled or game-tested release. The current environment has no KSP installation, Unity, or C# compiler, so compile and render behavior remains to be confirmed using your local KSP assemblies. The project and package structure have been checked statically. No generated stock assets or DLLs are included. The galaxy-only render approach is intentional for this first stage; it is not yet an optically faithful all-scene camera.
