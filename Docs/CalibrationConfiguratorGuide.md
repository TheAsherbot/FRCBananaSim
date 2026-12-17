# CalibrationConfigurator — Complete User & Feature Guide

> **Tool README:** [FRCBananaSim/Source/Tools/CalibrationConfigurator/README.md](../FRCBananaSim/Source/Tools/CalibrationConfigurator/README.md) (quick overview); see also [Docs/RobotIntegration.md](RobotIntegration.md).

> **Camera calibration:** per-camera vision calibration lives here in
> `calibrated.json` (`cameras.<name>.*`), never in the sidecar. Vision
> camera pages appear only when the season code registers the
> `limelight_report` calibration test (from the RobotIntegration
> template) and syncs it over NT — sidecar cameras alone do not create
> pages. On a Vision page, **Fetch from Limelight** pulls from a real
> Limelight at `host:5807` (default `limelight.local`): lens calibration
> (`/cal-file`, falling back to `/cal-eeprom`, then factory
> `/cal-default`, source shown), sampled pipeline FPS + `cl`/`tl`
> latency (~10 s of `/results` + `/status`), and active-pipeline
> exposure/gain. The Draft column stays empty (`--`) until a value is
> actually fetched, fitted, or explicitly set — preset priors are
> labeled **Preset Prior**, never presented as measured, and an
> unreachable Limelight fails fast with a clear "no values changed"
> error. Review before→after, then **Accept & Save**; Main applies the
> overlay over sidecar presets. Manual entry (incl.
> `cameras.<name>.pipelineFpsCap`, preset-seeded LL3 ~23 / LL3G ~34 /
> LL4 ~45 FPS and invalidated if pipeline type, resolution, or
> decimate changes) still works. Sidecar CameraPanel intrinsics import
> (Limelight/PhotonVision/OpenCV) remains available for lens data —
> see [Docs/LimelightGuide.md](LimelightGuide.md).

`CalibrationConfigurator` is a standalone desktop application (OpenGL 3.3 Core + ImGui + ImPlot + WPILib NT4, with zero Jolt dependency) for acquiring real-robot calibration logs, comparing real vs. 1 kHz simulated physics side-by-side in full 3D and synchronized plots, running automated system identification, and interactively tuning `calibrated.json` overlays.

---

## 1. Launching the App

```powershell
# Launch the desktop UI
.\build\Release\CalibrationConfigurator.exe

# Run the headless pipeline smoke test (replay + 3D pose reconstruction + auto-fit + live draft edit)
.\build\Release\CalibrationConfigurator.exe --smoke-test

# Generate ready-to-open example bundles into a directory
.\build\Release\CalibrationConfigurator.exe --write-examples FRCBananaSim\Resources\CalibrationExamples
```

On startup, the app automatically loads `FRCBananaSim/Resources/Robots/Reference2026` (read-only) and opens an example bundle from `FRCBananaSim/Resources/CalibrationExamples/` if present.

---

## 2. Three-Pane Workspace Overview

### A. Left Panel — Robot Target, Live NT4 & Offline Bundles

1. **Robot Target (Read-Only)**
   - Enter a robot directory path or pick from the **Presets** dropdown (`FRCBananaSim/Resources/Robots/*`) and click **Load**.
   - Reads `manifest.json`, `sidecar.json`, `materials.json`, and any existing `calibrated.json` **strictly read-only** (never edits `manifest.json` or `sidecar.json`).
   - Displays per-subsystem SHA-256 staleness badges (`VALID` vs `STALE`) comparing `calibrated.json` against the current base schema.

2. **Live Robot (`NT4 /BananaCal`)**
   - Connect either by **Host + Port** (default `127.0.0.1:5810` for local sim/loopback) or by **Team #** (`Connect by Team #`).
   - **Sync Actions from Robot**: Fetches the robot's registered calibration actions (`LIST_ACTIONS`).
   - **Action Selector & Typed Arguments**: Displays the action's expected motion summary, wheels-off-ground requirement warning, and bounded sliders/checkboxes for its arguments (e.g. `durationS`, `voltageV`, `wheelsOffGround`, `minAngleRad`, `maxAngleRad`, `heartbeatTimeoutS`).
   - **Preflight Check**: Runs `PREFLIGHT_CHECK` on the robot and displays pass/fail checks (robot enabled, no FMS conflict, ownership lock, argument bounds, battery voltage, initial position limits, wheels-off-ground confirmation).
   - **Arm & Run**: Starts the supervised test on the robot while automatically sending `HEARTBEAT` keepalives every `0.1 s` and streaming live telemetry into the plots.
   - **ABORT**: High-contrast red button that immediately sends `ABORT` to engage fail-closed `SafeStop()`.
   - **Download & Verify Bundle (ACK)**: Downloads the recorded bundle over indexed NT4 raw chunks, automatically retries any missing chunks, verifies full SHA-256 checksum and sample count, sends `BUNDLE_ACK` back to the robot, and loads the bundle into the split-view.

3. **Offline Log Bundles**
   - Load any single-file `.json` bundle or directory (`bundle_meta.json` + `samples.csv`), or pick from **Examples**:
     - `example_swerve_steer_scrub.json`
     - `example_flywheel_step_coast.json`
     - `example_elevator_sweep.json`
   - **On Carpet (vs Lifted on Blocks)**: Switches between `FlatCarpetTerrainProvider` and `AirNoContactTerrainProvider` for swerve replay and 3D jack-block rendering.
   - **Run Auto-Fit (Staged Calibrator)**: Runs bounded MAP Levenberg-Marquardt system identification (`FitBattery`, `FitSwerveSteerAndScrub`, `FitSwerveDriveAndTire`, `FitFlywheel`, `FitArm`, or `FitElevator`) on the training split and updates the draft overlay + 1 kHz replay.

---

### B. Center Panel — Dual 3D Split-View & Synchronized `ImPlot` Traces

1. **Transport & Layout Bar**
   - **Play / Pause**, **-10ms** / **+10ms** single-step, **Loop** toggle, **Speed** (`0.1x` to `2.0x`), and **Time Scrubber** (`t = ... s`).
   - Layout modes: **3D+Plots**, **3D Only**, **Plots Only**.

2. **Dual 3D Split-View (`DualViewport3D`)**
   - **Left Viewport (`REAL ROBOT`)**: Reconstructs the real robot's articulated 3D pose from the logged data (chassis X/Y/Yaw, 4 swerve azimuth housings, rolling tires + spoke bars, virtual bumpers, and elevator/arm/flywheel motion), plus live `Vbat`, chassis `(x, y)`, and `Yaw` readout.
   - **Right Viewport (`SIM 1 kHz REPLAY`)**: Reconstructs the headless 1 kHz Zero-Order Hold (`ReplayRunner`) prediction using the exact logged commands and current draft parameters, plus live `dPos (mm)`, `dSteer0 (deg)`, and `dMech (SI)` error readout.
   - **Viewport Controls**:
     - **Sync Cameras**: Links orbit/pan/zoom between Left and Right viewports.
     - **Follow Chassis**: Keeps the camera target centered on the robot chassis.
     - **Ghost Diff Overlay**: Renders the Real robot pose as a translucent cyan ghost inside the Sim viewport for direct spatial comparison.
     - **Grid**: Toggles the metric carpet grid and world origin triad.
     - **Camera Presets**: `Iso`, `Top`, `Front`, `Side`.
     - **Mouse Controls**: Left-drag = orbit, Right-drag (or `Shift` + Left-drag) = pan, Scroll wheel = zoom.

3. **Synchronized `ImPlot` Traces (`CalibrationPlotPanels`)**
   - **Comparison Mode**: 4 synchronized plots (`Module M0..M3 Steer Angle`, `Steer Angular Velocity` or `Drive Wheel Velocity`, `Battery Terminal Voltage`, and `Mechanism Position/Speed` or `Chassis Speed`). Each plot overlays **Real Log**, **Sim 1 kHz**, and **Residual (Sim-Real)**, marks the **Holdout** split, and includes a draggable yellow vertical time cursor synced with the 3D viewports.
   - **Live Mode**: While an NT4 action is actively running, displays real-time **Live Battery & Mech** and **Live Swerve M0** plots.

---

### C. Right Panel — Parameter Editor & Export

- Parameters are grouped by subsystem (`electrical`, `swerve`, `mechanisms.shooter (flywheel)`, `mechanisms.arm`, `mechanisms.elevator`, and `cameras.<name>` for vision: `pipelineFpsCap`, intrinsics, `cl`/`tl` latency, exposure, gain) from `CalibrationParameterRegistry`. Vision pages exist only for cameras whose season code registered `limelight_report` (synced over NT); each `cameras.<name>.pipelineFpsCap` (Hz) is preset-seeded from `EstimatePipelineFpsCap` (LL3 ~23 / LL3G ~34 / LL4 ~45), lets you enter or fetch your real camera's measured pipeline throughput FPS, and is automatically invalidated if the camera's pipeline type, resolution, or decimate changes in `sidecar.json`.
- **Live Reactive Replay**: Dragging any parameter slider immediately clamps to physical bounds, updates the draft overlay, re-runs `ReplayRunner` at 1 kHz, and updates the Right 3D viewport, `ImPlot` traces, and Holdout RMS on the same frame.
- **Prior**: Resets an individual parameter back to its sidecar/registry prior.
- **Revert Draft**: Discards all unsaved draft edits and reverts to the loaded disk overlay/baseline.
- **Export `calibrated.json`**: Saves the draft overlay atomically to the path in the export box (defaults to `calibrated_export.json` so tracked robot files are never overwritten unintentionally).

---

## 3. Robot-Side Integration & Safety

Both **WPILib C++** and **WPILib Java** teams are supported via zero-dependency drop-in files (see [RobotIntegration/README.md](../FRCBananaSim/Resources/RobotIntegration/README.md)):
- **C++**: Drop [BananaCalibrationAgent.h](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.h), [RobotCalibration.h](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.h), and [RobotCalibration.cpp](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.cpp) into your robot project so `Robot.cpp` only calls `Init()`, `Periodic()`, and `DisabledInit()`.
- **Java**: Drop [BananaCalibrationAgent.java](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.java) and [RobotCalibration.java](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.java) into your robot project so `Robot.java` only calls `init()`, `periodic()`, and `disabledInit()`.
- **Season-Code Test Registration (`/BananaCal` v2.0.0)**: Teams register calibration tests inside `RobotCalibration` (`RegisterTest` in C++, `registerTest` in Java) so team software soft limits, interlocks, and homing remain active without cluttering `Robot.cpp` / `Robot.java`. Desktop simulation (`simulateJava` / `simulateNative`) also works out of the box over HALSim WebSocket (`:3300`) or SharedMemory.
- **Fail-Closed Safety**: FMS/disabled interlocks, single-client ownership lock, heartbeat watchdog (`SafeStop()` on timeout or disconnect), and hard current, brownout, position, and velocity limits.
