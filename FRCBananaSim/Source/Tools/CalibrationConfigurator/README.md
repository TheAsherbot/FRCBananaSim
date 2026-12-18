# CalibrationConfigurator — Standalone Physics Calibration & Split-View Tool

> **Full guide in Docs:** [Docs/CalibrationConfiguratorGuide.md](../../../../Docs/CalibrationConfiguratorGuide.md)

> **Camera calibration:** per-camera vision calibration lives here in `calibrated.json` (`cameras.<name>.*`), never in the sidecar. Vision camera pages appear only when season code registers a Limelight with `BananaSimRecorder::AddLimelight(...)` and the connected robot's `/BananaSim` schema lists it; sidecar cameras alone do not create them. On a Vision camera page, **Fetch from Limelight** pulls from a real Limelight at `host:5807` (default `limelight.local`): lens calibration (`/cal-file`, falling back to `/cal-eeprom`, then factory `/cal-default` — the source used is shown), sampled pipeline FPS + capture/pipeline latency `cl`/`tl` (~10 s of `/results` + `/status`), and active-pipeline exposure/gain. Fetched values land in the draft overlay with before -> after lines; review, then **Accept & Save calibrated.json**. Main applies them over sidecar presets (intrinsics, FPS cap, latency-model seeding, exposure/gain). Manual entry still works for every parameter, including `cameras.<name>.pipelineFpsCap` (preset-seeded, invalidated if pipeline type/resolution/decimate changes).

`CalibrationConfigurator` is a standalone desktop tool (OpenGL 3.3 Core + ImGui + ImPlot + WPILib NT4) and a **passive listener** for `BananaSimRecorder` recordings: robot code owns the test, this app only receives, labels, replays, and fits — it never commands motors. It visually compares real vs. 1 kHz simulated physics side-by-side in full 3D and synchronized traces, runs bounded MAP/LM system identification, and interactively tunes `calibrated.json` overlays.

## Key Features
1. **Non-Destructive Schema Workflow**:
   - Reads `manifest.json`, `sidecar.json`, and `default_materials.json` strictly read-only.
   - Evaluates per-subsystem canonical SHA-256 digests (`STALE` vs `VALID`) so schema edits never silently invalidate fitted parameters.
   - Parameter adjustments stay in an interactive draft overlay until you explicitly click **Export calibrated.json** (or **Revert Draft**).
2. **Passive Recorder Stream (NT4 `/BananaSim` v3)**:
   - Connects by Host/Port (`127.0.0.1:5810` for sim/localhost) or FRC Team Number. Tests run from robot code: register every mechanism once with `BananaSimRecorder`, call `recorder.Update()` in `RobotPeriodic()`, write the test in `TestPeriodic()` — each Test-mode enable becomes one labeled recording here. Safety is robot code's job; the recorder never commands motors, and `SetSoftLimits()` only flags breaches. While FMS is connected the recorder streams state only unless robot code called `SetStreamOnFms(true)`, and back-fill/bundle transfers never run while FMS-enabled.
   - Connection card shows robot alive, schema hash/boot, mode, recording state/label, and FMS info. The **mechanism check** (report only) flags registered names missing from the sidecar and schema-kind vs sidecar-role mismatches; nothing is written to the sidecar.
   - The **recordings list** auto-creates an entry per Test enable (`LIVE` badge, editable label/rename, active set, frames, gaps, bundle verified/unverified, fit-gate failures, **include in fit** checkbox, load-for-replay, delete-to-backup). On disable it back-fills gaps, downloads and SHA-256-verifies the final bundle, saves `<robotDir>/calibration_runs/<label>_<utc>/` (`recording.json` + `frames.csv`), and optionally auto-fits; a robot that dies mid-test is finalized from live frames, unverified but fittable.
   - **Fit gates** (excitation / saturation / gaps) flag and exclude bad recordings from auto-fit with reasons, overridable per recording. Fits group selected recordings by active mechanism, dispatch by sidecar role, and take a per-mechanism **Replay input** choice (`Auto` / `Applied V (measured, no re-sag)` / `Command`): recorded applied voltage already contains battery sag and is replayed as-is, command replay keeps the battery model, and `Auto` prefers applied voltage when present or when the command is closed-loop.
   - Legacy v2 `calibration_runs/` bundles are converted to v3 recordings on load, in memory, originals untouched. **Java** stays on v2 until Phase 4, so a Java robot cannot talk to this configurator yet.
3. **Full 3D Dual Split-View, Field Rendering & Ghost Overlay (`FRCBananaRender`)**:
   - **Left Viewport (Real)**: `KinematicRobotPuppet` + field visuals (`FieldVisualBuilder`) rendered via `FRCBananaRender` offscreen PBR viewports — live during Test mode and scrubbable afterward. Field packs are selectable per robot folder and remembered in `configurator_settings.json`; pose resolves via `poseSource` → Limelight `botpose` → swerve odometry → configurable Spawn Pose (with optional pose-source comparison markers).
   - **Right Viewport (Sim)**: Switchable **Model** (streaming `ReplayStreams` 1 kHz ODE plant replay) ↔ **Physics (Jolt)** (`SimulatedRobotSession` in `ExternalFrames` mode) with an optional translucent cyan Ghost Real overlay (both scenes share one `glbCache`).
   - Synchronized orbit/pan/zoom camera presets (`Follow Robot`, `Field Overview`, `DS Blue`, `DS Red`, `Iso Local`, `Top Down`, `Front`, `Side`), grid/shadows/CAD/bumper toggles, play/pause/step timeline scrubber, and synchronized `ImPlot` traces + residuals (`Sim - Real`) with holdout split markers.
4. **Auto-Fit & Live Interactive Parameter Editor**:
   - **Run Joint Multi-Run Auto-Fit** groups recordings checked **include in fit** by active mechanism and runs `StagedCalibrator` by sidecar role (`FitBattery`, `FitSwerveSteerAndScrub`, `FitSwerveDriveAndTire`, `FitFlywheel`, `FitArm`, `FitElevator`, differential/coupling fits) with Huber IRLS + MAP priors + posterior uncertainty, after the fit gates above.
   - Dragging any parameter slider (including per-camera `cameras.<name>.pipelineFpsCap` in Hz) or reverting to Prior immediately updates the draft overlay (re-running 1 kHz replay on physics parameters and updating holdout RMS).

## Headless Smoke Check & Example Bundles
Ready-to-open example calibration bundles are in [Resources/CalibrationExamples](../../Resources/CalibrationExamples) (`example_swerve_steer_scrub.json`, `example_flywheel_step_coast.json`, `example_elevator_sweep.json`) alongside read-only `Reference2026`.

```powershell
# Run headless pipeline smoke verification:
.\build\Release\CalibrationConfigurator.exe --smoke-test

# Launch desktop UI:
.\build\Release\CalibrationConfigurator.exe
```
