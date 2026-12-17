# CalibrationConfigurator — Standalone Physics Calibration & Split-View Tool

> **Full guide in Docs:** [Docs/CalibrationConfiguratorGuide.md](../../../../Docs/CalibrationConfiguratorGuide.md)

> **Camera calibration:** per-camera vision calibration lives here in `calibrated.json` (`cameras.<name>.*`), never in the sidecar. Vision camera pages appear only when the season code registers the `limelight_report` calibration test (synced over NT); sidecar cameras alone do not create them. On a Vision camera page, **Fetch from Limelight** pulls from a real Limelight at `host:5807` (default `limelight.local`): lens calibration (`/cal-file`, falling back to `/cal-eeprom`, then factory `/cal-default` — the source used is shown), sampled pipeline FPS + capture/pipeline latency `cl`/`tl` (~10 s of `/results` + `/status`), and active-pipeline exposure/gain. Fetched values land in the draft overlay with before -> after lines; review, then **Accept & Save calibrated.json**. Main applies them over sidecar presets (intrinsics, FPS cap, latency-model seeding, exposure/gain). Manual entry still works for every parameter, including `cameras.<name>.pipelineFpsCap` (preset-seeded, invalidated if pipeline type/resolution/decimate changes).

`CalibrationConfigurator` is a standalone desktop tool (OpenGL 3.3 Core + ImGui + ImPlot + WPILib NT4, zero Jolt dependency) for acquiring real-robot calibration logs, visually comparing real vs. 1 kHz simulated physics side-by-side in full 3D and synchronized traces, running bounded MAP/LM system identification, and interactively tuning `calibrated.json` overlays.

## Key Features
1. **Non-Destructive Schema Workflow**:
   - Reads `manifest.json`, `sidecar.json`, and `default_materials.json` strictly read-only.
   - Evaluates per-subsystem canonical SHA-256 digests (`STALE` vs `VALID`) so schema edits never silently invalidate fitted parameters.
   - Parameter adjustments stay in an interactive draft overlay until you explicitly click **Export calibrated.json** (or **Revert Draft**).
2. **Supervised Live Robot Connection (NT4 `/BananaCal`)**:
   - Connects by Host/Port (`127.0.0.1:5810` for sim/localhost) or FRC Team Number.
   - Discovers registered robot calibration actions (`LIST_ACTIONS`), displays expected motion summaries, runs `PREFLIGHT_CHECK`, maintains periodic heartbeats during `Arm & Run`, and exposes an emergency **ABORT** button.
   - Downloads recorded logs over indexed NT4 raw chunks with missing-chunk retry recovery, SHA-256 checksum & sample-count verification, and `BUNDLE_ACK`.
3. **Full 3D Dual Split-View & Ghost Diff Overlay**:
   - **Left Viewport**: Real robot articulated 3D pose reconstructed from the logged run (chassis pose, swerve steer azimuth + wheel roll, elevator cascade/lift, arm pivot, flywheel spin).
   - **Right Viewport**: Headless 1 kHz Zero-Order Hold (`ReplayRunner`) simulation replay driven by the exact logged commands + current draft parameters, with optional translucent Ghost Diff overlay of the real robot.
   - Synchronized orbit/pan/zoom camera presets (`Iso`, `Top`, `Front`, `Side`), `Follow Chassis`, play/pause/step timeline scrubber, and synchronized `ImPlot` traces + residuals (`Sim - Real`) with holdout split markers.
4. **Auto-Fit & Live Interactive Parameter Editor**:
   - **Run Auto-Fit** runs `StagedCalibrator` (`FitBattery`, `FitSwerveSteerAndScrub`, `FitSwerveDriveAndTire`, `FitFlywheel`, `FitArm`, `FitElevator`) with Huber IRLS + MAP priors + posterior uncertainty.
   - Dragging any parameter slider (including per-camera `cameras.<name>.pipelineFpsCap` in Hz) or reverting to Prior immediately updates the draft overlay (re-running 1 kHz replay on physics parameters and updating holdout RMS).

## Headless Smoke Check & Example Bundles
Ready-to-open example calibration bundles are in [Resources/CalibrationExamples](../../Resources/CalibrationExamples) (`example_swerve_steer_scrub.json`, `example_flywheel_step_coast.json`, `example_elevator_sweep.json`) alongside read-only `Reference2026`.

```powershell
# Run headless pipeline smoke verification:
.\build\Release\CalibrationConfigurator.exe --smoke-test

# Launch desktop UI:
.\build\Release\CalibrationConfigurator.exe
```
