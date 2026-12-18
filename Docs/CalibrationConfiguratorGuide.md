# CalibrationConfigurator — Complete User & Feature Guide

> **Tool README:** [FRCBananaSim/Source/Tools/CalibrationConfigurator/README.md](../FRCBananaSim/Source/Tools/CalibrationConfigurator/README.md) (quick overview); see also [Docs/RobotIntegration.md](RobotIntegration.md).

> **Camera calibration:** per-camera vision calibration lives here in
> `calibrated.json` (`cameras.<name>.*`), never in the sidecar. Vision
> camera pages appear only when the season code registers a
> Limelight with `BananaSimRecorder::AddLimelight(...)` and the
> connected robot's `/BananaSim` schema lists it — sidecar cameras
> alone do not create pages. On a Vision page, **Fetch from Limelight** pulls from a real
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

`CalibrationConfigurator` is a standalone desktop application (OpenGL 3.3 Core + ImGui + ImPlot + WPILib NT4) and a **passive listener**: robot code owns the test, the configurator only receives, labels, replays, and fits. It ingests `BananaSimRecorder` recordings over NT4 `/BananaSim` v3, compares real vs. 1 kHz simulated physics side-by-side in full 3D and synchronized plots, runs automated system identification, and interactively tunes `calibrated.json` overlays. It never commands motors.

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

   - **Robot Target (Read-Only)**:
     - Enter a robot directory path or pick from the **Presets** dropdown (`FRCBananaSim/Resources/Robots/*`) and click **Load**.
     - Reads `manifest.json`, `sidecar.json`, `materials.json`, and any existing `calibrated.json` **strictly read-only** (never edits `manifest.json` or `sidecar.json`).
     - **Field Pack selector**: Pick any discovered field pack (`FieldLoader::ListFieldPacks`) or `None (Grid Only)`; remembered per robot folder in `configurator_settings.json` (never written into `sidecar.json`).
     - Displays per-subsystem SHA-256 staleness badges (`VALID` vs `STALE`) comparing `calibrated.json` against the current base schema.

2. **Recorder Stream (Passive) (`NT4 /BananaSim` v3)**
   - Connect either by **Host + Port** (default `127.0.0.1:5810` for local sim/loopback) or by **Team #**. There is nothing to start from here: tests run from robot code in Test mode, and this app only listens. The only desktop-to-robot messages are back-fill / bundle-download requests for the most recent recording; nothing in the protocol can command motors.
   - **Connection card**: robot alive indicator (`ROBOT ALIVE` / `CONNECTED, NO STREAM` / `OFFLINE`), robot name, schema hash + boot id, mechanism/channel/Limelight counts, DS mode + enabled, recording state (`IDLE` / `RECORDING` / `READY`) with its label, FMS match info when connected, soft-limit flags (flagged only — robot code owns safety), and the estimated desktop↔robot clock offset.
   - **Mechanism check (report only)**: each mechanism registered in the recorder schema is checked against the loaded sidecar — OK when the name matches a sidecar mechanism with a compatible role, a warning when the name is not in `sidecar.json`, and a warning on a schema-kind vs sidecar-role mismatch (couplings and swerve are checked against their sidecar sections). Nothing is written to the sidecar; fix names/roles in robot code or the Sidecar Configurator.
   - **Recordings list**: one entry is auto-created per Test-mode enable (label from `SetTestLabel()`, else auto-named `test_001`, …). Each entry shows a `LIVE` badge while running, an editable label (**Rename** re-saves in place), the active set from `SetActive({...})` (default all registered), frame count, gap spans, bundle verified/unverified, how it was finalized, any fit-gate failures with reasons, and an **include in fit** checkbox. **Load for replay** loads it into the split-view; **Delete** is delete-to-backup (moved under `calibration_runs/backups/`, never erased).
   - **Auto-pipeline on test end**: when you disable, the configurator back-fills any live frame gaps from the robot's ring buffer, downloads and SHA-256-verifies the final bundle (the bundle wins on mismatch), saves the recording to `<robotDir>/calibration_runs/<label>_<utc>/` (`recording.json` + `frames.csv`), and optionally auto-fits (**Auto-fit after each test**). If robot code dies mid-test, the recording is finalized from the live frames on alive-timeout instead, marked unverified, and still fittable.
   - **FMS**: while FMS is connected the recorder streams state only (schema + `State`, no frames) unless robot code explicitly called `SetStreamOnFms(true)`; back-fill/bundle transfers never run while FMS-enabled, so an FMS recording is saved from the live copy, unverified.
   - **Fit grouping & replay input**: **Run Joint Multi-Run Auto-Fit** groups the recordings checked **include in fit** by active mechanism name and dispatches each group by sidecar role to the existing fitters. Per mechanism you pick the **Replay input**: `Auto` / `Applied V (measured, no re-sag)` / `Command`. Recorded applied voltage already contains real battery sag, so applied-voltage replay drives it as-is and the battery model does not sag it a second time; command replay keeps the battery model, and a closed-loop command (position/velocity/MotionMagic) warns because it would replay as 0 V — `Auto` picks applied voltage when that channel exists or the command is closed-loop, otherwise command.
   - **Fit gates**: before fitting, each recording/mechanism is checked for excitation (position/velocity/command actually spanned a usable range), saturation (fraction of samples at current/voltage limits), and gaps (dropped spans inside the active window). Failing a gate flags the recording with the reason and excludes it from auto-fit; **Override fit gates for this recording** re-includes it deliberately. `SetActive` default-all is fit candidacy, not a promise everything gets fitted.

3. **Offline Recordings & Legacy Bundles**
   - Load a v3 recording folder (`recording.json` + `frames.csv`), any single-file `.json` bundle or directory (`bundle_meta.json` + `samples.csv`), or pick from **Examples**. Legacy v2 `calibration_runs/` bundles are **converted to v3 recordings on load**, in memory; the originals stay untouched, and saving the converted copy is your choice. `--fit-headless` accepts v3 recording folders as well as legacy bundles:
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

2. **Dual 3D Split-View (`FRCBananaRender` Offscreen PBR Viewports)**
   - **Left Viewport (`REAL ROBOT`)**: Renders a `KinematicRobotPuppet` (assembled via `RobotAssembler(..., jolt = nullptr)` + `RobotVisualBuilder`) and the selected field pack via `FRCBananaRender::RenderViewport` — live during a Test recording and scrubbable after the test. Pose resolves in priority order: `poseSource` → Limelight `botpose` → integrated swerve odometry → configurable **Spawn Pose (NWU m, deg)**; toggle **Compare Poses** to overlay markers for all available sources.
   - **Right Viewport (`SIM`)**: Switchable between **Model** (streaming `ReplayStreams` 1 kHz ODE plant predictions driving a second `KinematicRobotPuppet`) and **Physics (Jolt)** (live `SimulatedRobotSession` Jolt scene fed via `ExternalFrames` or HALSim). Dragging any draft parameter slider immediately re-seeds the Model stream and invalidates Physics playback so changes appear live.
   - **Viewport Controls**:
     - **Model / Physics (Jolt)**: Switches the right-hand sim renderer between plant-model stream replay and full Jolt physics.
     - **Ghost Real**: Renders the Real robot as a translucent cyan ghost overlay inside the Sim viewport (both scenes share `glbCache`).
     - **Sync Cams**: Links orbit/pan/zoom between Left and Right viewports.
     - **Grid / Shadows / CAD / Bumpers**: Toggles the metric carpet grid, shadow passes, CAD `.glb` link meshes, and bumper colliders.
     - **Camera Presets**: `Follow Robot`, `Field Overview`, `DS Blue`, `DS Red`, `Iso Local`, `Top Down`, `Front`, `Side`.
     - **Mouse Controls**: Left-drag = orbit, Right-drag (or `Shift` + Left-drag / Middle-drag) = pan, Scroll wheel = zoom.

3. **Synchronized `ImPlot` Traces (`CalibrationPlotPanels`)**
   - **Comparison Mode**: 4 synchronized plots (`Module M0..M3 Steer Angle`, `Steer Angular Velocity` or `Drive Wheel Velocity`, `Battery Terminal Voltage`, and `Mechanism Position/Speed` or `Chassis Speed`). Each plot overlays **Real Log**, **Sim 1 kHz**, and **Residual (Sim-Real)**, marks the **Holdout** split, and includes a draggable yellow vertical time cursor synced with the 3D viewports.
   - **Live Mode**: While a Test recording is streaming, displays live per-active-mechanism plots (applied V vs command, position, velocity, current) fed from the recorder frames.

---

### C. Right Panel — Parameter Editor & Export

- Parameters are grouped by subsystem (`electrical`, `swerve`, `mechanisms.shooter (flywheel)`, `mechanisms.arm`, `mechanisms.elevator`, and `cameras.<name>` for vision: `pipelineFpsCap`, intrinsics, `cl`/`tl` latency, exposure, gain) from `CalibrationParameterRegistry`. Vision pages exist only when the connected robot's schema lists a Limelight registered with `AddLimelight(...)` in season code (sidecar cameras alone never create them); each `cameras.<name>.pipelineFpsCap` (Hz) is preset-seeded from `EstimatePipelineFpsCap` (LL3 ~23 / LL3G ~34 / LL4 ~45), lets you enter or fetch your real camera's measured pipeline throughput FPS, and is automatically invalidated if the camera's pipeline type, resolution, or decimate changes in `sidecar.json`.
- **Live Reactive Replay**: Dragging any parameter slider immediately clamps to physical bounds, updates the draft overlay, re-runs `ReplayRunner` at 1 kHz, and updates the Right 3D viewport, `ImPlot` traces, and Holdout RMS on the same frame.
- **Prior**: Resets an individual parameter back to its sidecar/registry prior.
- **Revert Draft**: Discards all unsaved draft edits and reverts to the loaded disk overlay/baseline.
- **Export `calibrated.json`**: Saves the draft overlay atomically to the path in the export box (defaults to `calibrated_export.json` so tracked robot files are never overwritten unintentionally).

---

## 3. Robot-Side Integration & Safety

C++ robot code uses the header-only `BananaSimRecorder` (see [RobotIntegration.md](RobotIntegration.md) for the full drop-in guide):

- **Register once, stream always**: drop [`BananaSimRecorder.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorder.h) + [`BananaSimRecorderVersion.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderVersion.h) (optionally the [CTRE](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderCTRE.h)/[REV](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderREV.h) one-liner adapters) into a WPILib **2026** C++ project, register every mechanism once with the vendor adapters (`bs::ctre::AddSwerve` for a CTRE drivetrain, `bs::ctre::`/`bs::rev::AddElevator`/`AddArm`/`AddFlywheel`/`AddRoller`/`AddDifferential`/`AddCoupling` per mechanism; manual getters are the fallback for custom sensors/servos/other vendors), plus `AddBattery`, `AddLimelight`, `SetPoseSource` under names matching the sidecar, call `Start()`, then `recorder.Update()` every `RobotPeriodic()`. Everything registered is always streamed (50 Hz enabled, 10 Hz disabled; opt-in high-rate Notifier sampling up to 200 Hz); `SetActive({...})` only marks what gets fitted, and the fitter is chosen from the mechanism's sidecar role.
- **Test enable = labeled recording**: write the test as plain code in `TestPeriodic()`; optionally `SetTestLabel("elevator_quasistatic_up")` and `SetActive({"Elevator"})` in `TestInit()`. Each Test-mode enable becomes one recording; disabling finalizes the SHA-verified bundle the configurator downloads after back-filling gaps.
- **Safety is robot code's job**: the recorder never commands motors and cannot stop them. There is no desktop preflight, heartbeat watchdog, FMS lockout of your test code, argument bounds, or position-limit auto-stop — your `TestPeriodic()` owns soft limits and stop conditions exactly like teleop code. `SetSoftLimits()` only flags breaches in the recording and UI. While FMS is connected the recorder drops to state-only streaming unless robot code calls `SetStreamOnFms(true)`.
- **Vendor adapters (`BananaSimRecorderCTRE.h` / `BananaSimRecorderREV.h`)**: optional one-liner registration for mechanisms on CTRE TalonFX / REV SparkMax/SparkFlex controllers — `bs::ctre::AddSwerve(m_recorder, "Swerve", m_drivetrain);` / `bs::ctre::AddElevator(m_recorder, "Elevator", m_elevatorLead);` reads applied volts, currents, encoder position/velocity, and control mode/setpoint for you (main-thread snapshot, so high-rate sampling stays off vendor APIs), with zero getter boilerplate. Add one when the mechanism runs on that vendor's controllers; skip it for custom/external sensors, servos, other vendors, or fused state — write a `MechSample` getter instead. The core recorder works completely without either adapter. Adapters stream **raw motor rotations** (tagged `unitKind: "motorRotations"` in the schema); this configurator converts to mechanism SI from the sidecar (`gearRatio`, plus `drumRadius_m`/Spool Radius for elevators) in the fit path and live plots, labeled with the factors used, and errors clearly if the sidecar value is missing — robot code carries no gearing/drum numbers. Hand-written getters are the fallback (custom sensors/servos/other vendors) and stream mechanism SI by default, or motor rotations with `SampleUnits::MotorRotations`. Full explainer with with/without-adapter examples: [RobotIntegration.md](RobotIntegration.md).
- **Two motors on one mechanism (leader + follower)**: register once under the sidecar name with the leader plus follower list — `bs::ctre::AddArm(m_recorder, "IntakePivot", m_leftPivot, {{&m_rightPivot, true}});` (`true` = follower opposed/inverted vs leader; same shape under `bs::rev::`). Position/velocity/appliedVolts/command stream from the leader only (never average opposed encoders); stator/supply current stream **summed** over all motors (NaN skipped, all-NaN stays NaN; an opposed follower's signed stator current is flipped before summing, supply never flipped). Never register a follower as its own mechanism. The sidecar mechanism must list every controller: the fit plant scales by that count, replay current limits scale to mechanism totals, and fit warnings label currents as summed leader+follower totals. Hand-written getters follow the same rules. Full section: [RobotIntegration.md](RobotIntegration.md#two-motors-on-one-mechanism-leader--follower). The recorder is header-only — no DLL to copy anywhere.
- **Java (Phase 4 pending)**: the Java agent stays on the old v2 protocol until Phase 4, so a Java robot **cannot** talk to this configurator yet. Desktop-sim C++ robot code using `BananaSimRecorder` streams over localhost NT exactly like a real robot.
