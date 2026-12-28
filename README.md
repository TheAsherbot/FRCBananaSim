# FRC Banana Simulator 🍌

[![C++20](https://img.shields.io/badge/Language-C%2B%2B20-00599C?logo=c%2B%2B)](https://en.wikipedia.org/wiki/C%2B%2B20)
[![Physics](https://img.shields.io/badge/Physics-Jolt%20Physics-orange)](https://github.com/jrouwe/JoltPhysics)
[![Graphics](https://img.shields.io/badge/Graphics-OpenGL%203.3%20Core-blue?logo=opengl)](https://www.opengl.org/)
[![UI](https://img.shields.io/badge/GUI-Dear%20ImGui-7B68EE)](https://github.com/ocornut/imgui)
[![WPILib](https://img.shields.io/badge/Bridge-Shared--Memory%20HALSim%20Extension-red)](https://github.com/wpilibsuite/allwpilib)
[![Tests](https://img.shields.io/badge/Tests-50%20CTest%20Targets-blue)](Tests/)
[![Platform](https://img.shields.io/badge/Platform-Windows%20x64-brightgreen?logo=windows)](https://github.com/)

A high-fidelity, high-performance 3D robotics simulation platform for **FIRST Robotics Competition (FRC)** robots. Built from scratch in modern C++20 on top of **Jolt Physics**, custom Entity-Component-System (ECS) architecture, and a **shared-memory HALSim extension** for precision robot-code simulation (WPILib HALSim WebSocket remains as a fallback).

Test and tune autonomous and teleop robot code interactively in the 3D simulation test station, then calibrate the plant against real-robot data with the CalibrationConfigurator.

---

## 📸 Highlights

- **⚡ Deterministic Plant**: 200 Hz outer loop with the robot plant always substepped at a constant 1 kHz, regardless of transport (shared memory, WebSocket fallback, Playground manual control, or disconnected), so the same robot code sees the same plant on every path.
- **🔄 High-Fidelity Swerve Dynamics**: 4-wheel independent steering and driving kinematics, wheel scrub modeling, chassis tilt/roll stabilization, and high-traction carpet physics.
- **🏀 Realistic Game Piece Pipeline**: Compliant Hunt-Crossley contact modeling, aerodynamic drag and Magnus lift, surface traction forces, and optical beam-break sensor detection. Ball contact is fully two-way: mechanism links and net segments are subshapes of the one dynamic chassis body (mutable compound), and ground-backed pieces use implicit compliant contact, so internal ball forces cancel on the robot instead of shoving it.
- **🤖 Multi-Robot `SimulationWorld` & Field Packs**: Shared `Scene`, `JoltContext`, world-owned `PhysicsSystem`, `PieceManager`, `ScoringEngine`, and `MatchController` supporting up to 6 concurrent robots (`collisionGroupID = 1..6`, isolated electrical/mechanism/sensor/roller ownership, per-slot IPC), authored via the **`FieldBuilder`** season pack app.
- **🔌 WPILib Driver Station & HALSim Bridge**: Shared-memory HALSim extension (`halsim_bananasim.dll`, protocol v4, 1 kHz feedback) is the precision path for real robot code; the built-in WebSocket server (`:3300/wpilibws`, or `:3300+N` per slot) is the fallback.
- **🛠️ Schema v1 CAD Ingestion**: Full pipeline from Autodesk Fusion 360 CAD exports into `manifest.json`, `sidecar.json`, and `materials.json`.
- **🎯 Calibration (BananaSimRecorder)**: C++ robot code registers every mechanism once with the header-only `BananaSimRecorder`, calls `recorder.Update()` in `RobotPeriodic()`, and writes tests as plain `TestPeriodic()` code; each Test-mode enable becomes one labeled recording streamed over NT4 `/BananaSim` v3 to the CalibrationConfigurator, which is a passive listener (it never commands motors — safety is robot code's job). It checks registered mechanisms against the sidecar, lists recordings with fit gates, replays real vs sim in 3D, auto-fits plant parameters by sidecar role, and exports real-vs-sim CSVs. Calibration writes a separate `calibrated.json` overlay — it never edits your sidecar. C++ and **Java** recorders (with CTRE/REV adapters) speak the same v3 protocol; the old v2 calibration agent and legacy run support are removed — only v3 recordings load.
- **🚀 Fleet**: Standalone app running 1–50 lockstep worker pairs (headless sim + robot code) at 1–20× for parallel auto testing — environment picker (field/balls/Limelight/robots/mechanisms/phase/jitter/battery/noise), optional per-worker sweep variable, watched member, Start/Pause/Resume/Stop, and an auto-benchmark that recommends a worker count for the environment you selected. See [Docs/FleetGuide.md](Docs/FleetGuide.md).
- **🏁 Match Roster**: 6-slot roster in Main (station, start-line sliders, setup collision-off, clipping/off-line warnings) for building full matches. See [Docs/MultiRobotWorld.md](Docs/MultiRobotWorld.md).
- **📡 Sensor Noise**: Engine-wide seeded noise on reported gyro/accel/encoder/analytical-Limelight values (physics truth untouched), toggle + scale in Main/headless/Fleet, calibrated from real stationary recordings via Allan variance in the CalibrationConfigurator. Priors are labeled, never presented as measured. See [Docs/SensorNoiseGuide.md](Docs/SensorNoiseGuide.md).
- **🔬 MechanismBench**: Standalone app for testing 1..N mechanisms in isolation on a pinned mount (height/tilt, carpet, root colliders), from a full robot or a mechanism-only CAD export with a No Swerve sidecar. Manual voltage/closed-loop/step/sine/servo controls yield to connected WPILib code on the original CAN/PWM IDs, a configurable spawner fires balls, Notes, Coral, and custom pieces with trajectory preview, an optional field pack loads as visual + collider reference, and simulation transport (pause/step/speed), live piece and mechanism velocities, typed slider entry, telemetry plots, and `.bench.json` presets round it out. See [Docs/MechanismBenchGuide.md](Docs/MechanismBenchGuide.md).
- **🏟️ MatchRecorder**: Standalone app recording matches/drive practice from the same recorder stream (never for calibration) — live 3D field view with pose trail, channel plots, record gating (Record button AND robot alive), >1 s gap segmentation, Wi-Fi-drop backfill from the robot ring buffer, FMS state-only protection by default, and playback scrubbing. See [Docs/MatchRecorderGuide.md](Docs/MatchRecorderGuide.md).
- **🧰 Sidecar Configurator**: GUI editor for mechanisms, sensors, nets/covers, materials, and wiring with save validation, atomic saves with backups, and unsaved-changes prompts. Collision modes are honored exactly: `custom_proxy` uses only your custom extra colliders and ignores the CAD/manifest colliders, `auto_hulls` layers extras on top of CAD, `none` disables the link.
- **🕸️ Multi-Anchor Nets**: Fabric nets/covers through ordered left/right anchor stations pinned to links (e.g. basket top → dip before the shooter → intake top), with per-anchor **Pick vertex in 3D view**, sag/thickness/material controls, and black-strand rendering in Main.
- **💡 Indicator Lights & Manual Match Start**: Generic field indicator lights lit during any picked timeline timeframe(s) (none = always on), optionally only while a chosen gated scoring zone is active, flashing for the last X seconds at Y Hz, using picked whole faces; mirroring flips hub color and reflects faces. Match mode has a manual **START MATCH** button (plus Stop/Restart and live status) so clock, shifts, scoring gates, and hub lights run without Driver Station auto enable.
- **🧺 Playground Fill Basket**: Hex-packs balls under the whole net profile (basket + intake slope), bottom layer first, computed from the net station geometry, with a count slider — no dropping balls on top of the net.
- **📈 Diagnostics**: Opt-in diagnostic recording (Start Recording) with CSV export in both Main and Playground, including per-category contact diagnostics (impulse/penetration by ball-vs-chassis/link/net/field/ground, worst contacts named by collider); frame/Performance HUD breaks down Physics / Update / Render / Present / Wait and shows Triangles + Draw Calls. See [Docs/ContactDiagnostics.md](Docs/ContactDiagnostics.md).
- **🎨 Block 9 Visual & Lighting Studio**: Five fidelity tiers (Ultra, High, Medium, Low / Legacy, Diagnostic Clay) and exactly five venue presets (Championship Arena, High School Gymnasium, Team Machine Shop, Broadcast Studio, Performance / Legacy Fast). Controls with no effect at the current tier are grayed out with a hover tooltip naming the required tier (e.g. “Requires Ultra tier”); scratch/wear intensity is Ultra-only. Each preset's customizations are saved per-preset in `render_profiles.json` — switching presets stashes/restores that preset's saved profile instead of resetting to factory defaults, and Reset clears only that preset's saved slot. Opaque materials render single-sided with back-face culling even when the GLB export marks everything `doubleSided`; transparent (BLEND / alpha < 1) sheets stay double-sided, and a per-material studio override can force double-sided back on. AprilTags render in Main from a mipmap-safe texture atlas at the loaded `apriltags.json` poses (0.206 m rendered quad, 0.1651 m black border = PnP tag size); **Draw AprilTag Debug Overlays** only toggles wireframe overlays, never the tags vision sees.
- **📷 Block 10/11 Limelight Cameras**: Cameras declared in the sidecar `cameras[]` array (non-driver kinds) publish Limelight-style NT4 topics under `/<ntTableName>/*`, with an embedded web dashboard, MJPEG stream, and REST JSON per camera. Vision is **pixel-only**: each camera renders its view (optics, distortion, motion blur, noise), reads pixels back asynchronously, and solves from those pixels — real AprilRobotics AprilTag detector + IPPE/LM/MegaTag2 PnP, HSV color contours, ONNX detector/classifier — with no ground-truth peeking in the solve path (ground truth is only shown afterward in the studio/validation comparison). Pipeline FPS is capped like real hardware (preset estimates LL3 ~23 / LL3G ~34 / LL4 ~45 FPS, tunable per camera in the `calibrated.json` overlay), frames publish through a latency ring buffer so `cl`/`tl` reflect modeled delivery delay, and MegaTag2 needs fresh `robot_orientation_set` or `botpose_orb*` is zeroed. Limelights **start inactive** every launch; turn each on individually in the Camera & Vision Studio (or its web UI). Per-camera visual tuning (tier override incl. cheap Legacy, post/optics) with live preview of the exact detector pixels, validation sweeps, and calibrator auto-fetch from a real Limelight are included. Accuracy figures are aims pending real-Limelight comparison data, not hard limits. See [Docs/LimelightGuide.md](Docs/LimelightGuide.md).

---

## 🤖 Selecting a Robot

No robot identity is hardcoded. Both the test station and the Playground
resolve the robot the same way, in this order:

1. `--robot <name|dir>` (a name under `Resources/Robots/`, a robot
   directory, or a `manifest.json` path), or explicit
   `--manifest/--sidecar/--materials <path>` flags (`--help` lists them).
2. The `BANANASIM_ROBOT` environment variable.
3. `robot=<name>` in `banana_sim.cfg` (working directory or `Resources/`).
4. Discovery: the single complete robot (`manifest.json` + `sidecar.json`)
   under `Resources/Robots/`. If several complete robots exist, startup
   (test station) or the robot scene (Playground) asks for a selection
   instead of guessing.

Example: `FRCBananaSim.exe --robot "Robot Comp 2"`.

Gyro/accel feedback has a single producer: the primary IMU model in
`SensorSystem`, fed the swerve plant orientation/angular velocity/linear
acceleration when a drivetrain is present. The plant never writes gyro
fields directly.

---

## 🕹️ Controls & Navigation

| Key / Input | Action | Description |
| :--- | :--- | :--- |
| **`Right-Click + Mouse Drag`** | Orbit Camera Look | Swing camera freely around the robot |
| **`W` / `A` / `S` / `D`** | Camera Fly | Move camera in 3D world space (Free-Fly mode) |
| **`Scroll Wheel`** | Zoom Camera | Zoom camera in and out |
| **`Tab`** | Switch Camera Mode | Toggles between **Free-Fly** and **Orbit Robot** camera |
| **`F3`** | Diagnostics | Toggle diagnostics / recording overlay |
| **`0` .. `9`** | Simulation Speed | Change simulation speed multiplier |

---

## ⚙️ Robot Storage & Mechanism Pipeline

Robot Comp 2 features a physically modeled 4-stage internal ball transfer system:

```
[ Field Carpet ]
       │
       ▼  (Intake Pivot Down + Intake Rollers Active)
[ 3-Slot Intake Tray ]  (Front lower bumper tray)
       │
       ▼  (Conveyor translation speed: ~2.6 m/s)
[ 18-Slot Basket Hopper ]  (Stacked 3 to 4 wide, 3 layers tall, staggered jitter)
       │
       ▼  (Feeder Funnel active)
[ Funnel Guide Neck ]  (Pre-indexes 1 ball right below flywheel nip)
       │
       ▼  (Flywheel active: ~7,600 RPM)
[ Dual-Roller Flywheel Hood ]  (Launches ball with realistic backspin & trajectory)
```

- **Intake Interlock**: Balls can only be intaken when the intake pivot is deployed down.
- **No Teleporting**: Balls smoothly translate from the carpet into the intake tray, transfer along the indexer rollers into the hopper basket, and feed up the vertical funnel at realistic conveyor speeds.
- **Natural Stacking**: Hopper balls stack naturally across 3 layers with subtle randomized offset jitter, mimicking real FRC foam ball compression.
- **Capacity Overflow Protection**: If the hopper basket is full (18 balls), balls queue up in the intake tray (3 balls). Once the intake tray is full, additional balls bounce off the front rollers.

---

## 🌐 WPILib HALSIM Integration

The precision path is the **shared-memory HALSim extension**
(`halsim_bananasim.dll`) running inside your robot-code process; the
**WPILib HALSim WebSocket Server** on port `:3300/wpilibws` is only a
fallback when the extension is not loaded. The steer loop stays in robot
code — BananaSim is the plant only.

### Running with Real Robot Code
1. Run `build_dll.bat` — it builds `halsim_bananasim.dll` (Release) and
   copies it to a stable path (`C:\Rototics\FRC\Libs\` by default) — not
   under the robot project's `build/jni`, which Gradle regenerates.
   Rebuild/recopy after any shared-memory protocol change (currently v4);
   a stale DLL fails the heartbeat instead of silently misbehaving.
2. In your robot project's `build.gradle`, set `HALSIM_EXTENSIONS` to all
   three full paths (it replaces the whole list, so listing only the
   BananaSim DLL breaks the Sim GUI and Driver Station). Debug build:
   ```groovy
   wpi.sim.envVar("HALSIM_EXTENSIONS",
       "C:\\FRC\\Libs\\halsim_bananasim.dll;" +
       "${buildDir}/install/frcUserProgram/windowsx86-64/debug/lib/halsim_guid.dll;" +
       "${buildDir}/install/frcUserProgram/windowsx86-64/debug/lib/halsim_ds_socketd.dll")
   ```
   Release builds use `halsim_gui.dll` / `halsim_ds_socket.dll` under
   `.../release/lib` instead.
3. Start BananaSim first, then Simulate Robot Code with **Sim GUI** and
   **Use Real DriverStation** checked and **Sim Websockets Client**
   unchecked. Success looks like: HAL Extensions load lines with no
   failure, Driver Station comms, BananaSim shared-memory
   heartbeat/connected, and modules holding heading.

See [Docs/SharedMemoryTransport.md](Docs/SharedMemoryTransport.md) and
§5E of the Configuration & Calibration Guide for the full checklist
(sidecar/robot-code matching, `SetMotorType` for non-X60 Talons, and
common failures).

---

## 🏗️ Architecture & Tech Stack

```
FRCBananaSim/
├── Source/
│   ├── Actuation/          # Electrical system, battery model, terminal voltage sag
│   ├── Bridge/             # Shared-memory bridge (precision) + WebSocket fallback (:3300/wpilibws)
│   ├── Calibration/        # Replay, auto-fit, parameter registry, /BananaSim v3 stream client
│   ├── Recording/          # v3 recording store, replay-input adapters, legacy run conversion, fit gates
│   ├── Extension/          # halsim_bananasim HALSim extension DLL (runs in robot process)
│   ├── Playground/         # Manual-control robot session
│   ├── Tools/              # CalibrationConfigurator, Sidecar Configurator, FieldBuilder, MechanismBench
│   ├── Control/            # Motor boundaries, PWM servos, driver station inputs
│   ├── Core/               # Engine loop, SimulationWorld (1..6 robots), fixed-timestep scheduler, ECS Scene & Systems
│   ├── Field/              # FieldSchema, FieldLoader, PieceManager, ScoringEngine, MatchController
│   ├── Interaction/        # Cargo ball physics, aerodynamics (Magnus lift), compression
│   ├── Physics/            # Jolt Physics context, rigid bodies, colliders, joints
│   ├── Renderer/           # Block 9 Visual & Lighting Studio, PBR/IBL/shadows, camera optics, .glb meshes
│   ├── Vision/             # Block 10/11 Limelight NT4 bridge, MJPEG/web/REST, pixel-only AprilTag/HSV/ONNX vision
│   ├── Robot/              # Schema v1 loader, robot assembler, swerve drive, mechanisms
│   ├── Telemetry/          # 200 Hz telemetry recorder, profiler window, CSV/FTC export
│   └── Utils/              # DebugDraw immediate mode renderer, logger, math helpers
├── Resources/
│   ├── Config/             # materials.json (friction/restitution)
│   ├── Fields/             # Season packs (field.json, visual.glb, apriltags.json)
│   └── Robots/             # CAD Schema v1 files (manifest.json, sidecar.json)
├── FusionAddin/            # Autodesk Fusion 360 automated robot & field exporter script
└── Tests/                  # 50 CTest targets: unit, endurance, calibration, multi-robot, field, configurator
```

---

## 🛠️ Building from Source

### Prerequisites
- **OS**: Windows 10/11 (64-bit)
- **Compiler**: Visual Studio 2022 (MSVC v143) with C++20 support
- **CMake**: Version 3.20 or newer
- **Git**: For cloning submodules / third-party dependencies

### Build Steps

```powershell
# 1. Clone repository
git clone https://github.com/TheAsherbot/FRCBananaSim.git
cd FRCBananaSim

# 2. Configure with CMake (generates Visual Studio 2022 solution)
cmake -B build -S .

# 3. Build Release configuration
cmake --build build --config Release --target FRCBananaSim

# 4. Run automated test suite (50 CTest targets)
ctest --test-dir build -C Release --output-on-failure
```

### Packaging a Release Bundle
To package a standalone `.zip` distribution containing `FRCBananaSim.exe`, debug symbols (`.pdb`), and the `Resources/` folder:

```powershell
python package_release.py
```
This produces `build/FRCBananaSim-Release-Windows-x64.zip`.

---

## 🧭 Coordinate Frame Convention

Across all 3D viewports, CAD exports, and simulation dynamics:
- **`+X`**: Right side of the robot (`-X` is Left)
- **`+Y`**: Up towards the ceiling (`-Y` is Down towards the carpet floor)
- **`+Z`**: Front / Forward of the robot (`-Z` is Back / Reverse)

*(Converts bidirectionally to/from WPILib's standard North-West-Up [NWU] frame automatically).*

---

## 📚 Documentation & Guides

- [Configuration & Calibration Guide](Docs/Configuration%20%26%20Calibration%20Guide.md) — Comprehensive guide to mechanical parameters, electrical models, motor curves, and contact pair friction tables.
- [CalibrationConfigurator Guide](Docs/CalibrationConfiguratorGuide.md) — Standalone physics calibration, passive NT4 `/BananaSim` v3 recording ingestion, mechanism check, recordings list with fit gates, 3D split-view replay, and `calibrated.json` tuning (also see [tool README](FRCBananaSim/Source/Tools/CalibrationConfigurator/README.md)).
- [Robot-Side Integration (BananaSimRecorder)](Docs/RobotIntegration.md) — Drop-in C++ and Java `BananaSimRecorder` mechanism registration (CTRE/REV adapters) for RoboRIO & desktop WPILib sim (copy of [RobotIntegration/README.md](FRCBananaSim/Resources/RobotIntegration/README.md)).
- [MatchRecorder Guide](Docs/MatchRecorderGuide.md) — Recording matches/drive practice, live field view, playback (also see [tool README](FRCBananaSim/Source/Tools/MatchRecorder/README.md)).
- [Shared-Memory Transport](Docs/SharedMemoryTransport.md) — Precision robot-code setup via the `halsim_bananasim` HALSim extension (protocol v4 + multi-robot slots); WebSocket is the fallback.
- [Fleet Guide](Docs/FleetGuide.md) — Block 8C-3/8C-4: Fleet GUI app, FleetCoordinator worker pairs, environment picker, watched member, benchmark + `Saved/fleet_profile.json`.
- [Sensor Noise Guide](Docs/SensorNoiseGuide.md) — engine-wide gyro/accel/encoder noise, seeded determinism, Allan calibration from recorder data.
- [Headless Lockstep & Environment](Docs/HeadlessLockstepGuide.md) — Block 8C-1: `FRCBananaSimHeadless --lockstep --speed 1..20`, per-worker SHM/WS/NT4 ports, environment picker (field extent, balls, Limelight, robots, mechanisms, phase, pose jitter, battery, sensor noise), achieved-speed telemetry.
- [Multi-Robot `SimulationWorld`](Docs/MultiRobotWorld.md) — Architecture of the 6-slot shared physics world, per-robot entity ownership, IPC channels, and `TeleportRobot`.
- [FieldBuilder & Match Guide](Docs/FieldBuilderAndMatchGuide.md) — Authoring Season Field Packs (`field.json`, `visual.glb`, WPILib `apriltags.json`), indicator lights, and Practice/Match field rules.
- [Limelight Guide](Docs/LimelightGuide.md) — sidecar `cameras[]`, pixel-only AprilTag/HSV/ONNX vision, pipeline FPS cap, latency ring buffer, MegaTag2 orientation, start-inactive/Turn On, per-camera visual tuning, validation sweeps, calibrator auto-fetch, NT4/MJPEG/web/REST surfaces.
- [VR Guide (Oculus / Meta Quest)](Docs/VRGuide.md) — OpenXR PCVR (Quest Link / Air Link / Virtual Desktop) & Standalone Quest APK (`AndroidQuest/`), 1:1 Alliance Driver Station sightlines with 6-DOF walking, Solo Full-HUD + PC Match Spectator mode, and Competition Realism (Zero-HUD VR + PC Coach Station) mode.
- [Contact Diagnostics Log](Docs/ContactDiagnostics.md) — Recording and reading the contact-force CSV in Main and Playground when something is pushing the robot.
- [Sidecar Configurator & CAD Ingestion Guide](Docs/SidecarConfiguratorGuide.md) — Manual for defining mechanisms, collision hulls, joint limits, and sensor wiring (copy of [Configurator/README.md](FRCBananaSim/Source/Tools/Configurator/README.md)).
- [MechanismBench Guide](Docs/MechanismBenchGuide.md) — Isolated 1..N mechanism testing bench, Mechanism-Only sidecar workflow, and configurable multi-shape game-element spawner (copy of [MechanismBench/README.md](FRCBananaSim/Source/Tools/MechanismBench/README.md)).
- [Fusion 360 Add-in Guide](Docs/FusionAddinGuide.md) — Script for exporting CAD assemblies into Schema v1 `manifest.json` (copy of [FusionAddin/README.md](FusionAddin/README.md)).

---

## 📄 License & Credits

Distributed under the MIT License. See `LICENSE` for more information.

- **Physics**: [Jolt Physics](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwe
- **Rendering & Context**: [GLFW](https://www.glfw.org/) & [GLAD](https://glad.dav1d.de/)
- **GUI**: [Dear ImGui](https://github.com/ocornut/imgui) by Omar Cornut
- **JSON**: [nlohmann/json](https://github.com/nlohmann/json) by Niels Lohmann
- **Math**: [GLM (OpenGL Mathematics)](https://github.com/g-truc/glm)

Blocks 8A (field, FieldBuilder, scoring, match/practice), 8B (multi-robot world), 8C (Fleet + engine-wide sensor noise), 9 (Visual & Lighting Studio), 10 (Limelight cameras), and 11 (pixel-only AprilTag/HSV/ONNX vision on rendered frames, pipeline FPS cap, latency ring buffer, validation studio, calibrator auto-fetch) are complete and merged to main, along with the BananaSimRecorder rewrite (P1-P4), MechanismBench, and the optimization pass (ball solvers, dispatcher/shared-memory transport, renderer/UI caching, Limelight Fast/Hybrid/VisionOnly modes with selectable Multithreaded/MainThreadOnly threading, headless/Fleet overhead, Fleet threading strategies, AVX2 + clean Jolt rebuild). See `Docs/LimelightGuide.md`, `Docs/FleetGuide.md`, `Docs/FieldBuilderAndMatchGuide.md`, and `Docs/MultiRobotWorld.md`.
