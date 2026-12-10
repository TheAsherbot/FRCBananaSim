# FRC Simulation — Block 7 Implementation Plan (Revision 2: Split 7A / 7B — Engine Readiness, Guided Characterization & Split-View Calibrator)
**Make "run guided tests on the real robot → stream live & reliably download the bundle → compare Real vs. Sim side-by-side in 3D → fit the physics" actually true**  
**Structure:** Split into **Block 7A** (7 Days: Engine Readiness, Scrub Physics, Offline Replay & Staged Fitter for Swerve + All 3 Mechanisms) and **Block 7B** (6 Days: Vendored `ntcore`, Robot Module Actions, Live Stream + ACK'd Bundle Download, & Full-3D Split-View `CalibrationConfigurator`)  
**Total Estimated Duration:** 13 Days (2 gated milestones: Gate 7A + Gate 7B)  
**Target Engine:** `FRCBananaSim` (C++20 / Jolt Physics / unified 1 kHz plant / `ParameterStore` layered overlay / `ntcore` NT4 / OpenGL 3D + ImGui + ImPlot)  
**Status:** REVISION 2 — Incorporates `/grill-me` design decisions and full engine codebase audit (2026-12-07). Current architecture baseline is in `../Architecture Baseline 2026-12-06.md`.

---

## 1. Executive Summary & Design Philosophy

Block 7 turns **FRCBananaSim** from "physics with plausible constants" into "physics fitted to a specific robot," verified visually and quantitatively against real-robot recordings.

Revision 1 assumed several engine foundations were already wired (`ParameterStore`, 1 kHz swerve rate, working off-ground drive, active rolling resistance, NetworkTables, plotting, and 3D configurator rendering). A full codebase audit (2026-12-07) revealed concrete engine bugs and missing infrastructure that would corrupt or block calibration if left unfixed. Revision 2 resolves every audit blocker first in **Block 7A**, then builds the real-robot NT4 workflow and full-3D side-by-side `CalibrationConfigurator` in **Block 7B**.

### Core Philosophy (Unchanged from v1, Hardened by Audit)
> **"Calibration measures missing physics. It must not hide missing physics — or engine bugs."**

1. **Fix engine physics bugs before fitting anything.** Never let an optimizer absorb 4 kHz vs 1 kHz rate drift, unclamped current readbacks, dead friction terms, or a phantom arm gas strut.
2. **Benchmark physics fidelity before committing to complexity.** Compare compact analytical vs. distributed contact-patch steer scrub models in Python against a high-fidelity synthetic reference before locking the C++ steer scrub equation.
3. **Designed excitation beats ordinary driving logs.** Closed-loop match driving mixes inertia, friction, efficiency, current limiting, battery sag, and PID behavior.
4. **Fit in stages with mandatory priors and bounds.** Isolate one subsystem at a time; weakly identifiable parameters stay at their prior and are reported honestly.
5. **Never modify `sidecar.json` or `manifest.json`.** Calibration writes strictly to a separate, versioned, per-subsystem-hashed `calibrated.json` overlay that the user can inspect, edit, accept, reject, and roll back.
6. **Do not calibrate around simulator artifacts.** Never fit plant parameters to compensate for Phoenix simulation's 20 ms output hold.
7. **Safety is a state machine on the robot, not a warning label.** Characterization commands have explicit preconditions, limits, timeouts, deadman/abort behavior, and fail-closed data checks.

---

## 2. Root-Cause & Engine Audit Findings (Verified Against Codebase)

Every item below was verified directly in `FRCBananaSim/Source` and `CMakeLists.txt` and is scheduled explicitly in Block 7A/7B:

| # | Severity | Finding | Exact Code Evidence | Impact on Calibration | Resolution Phase |
|---|---|---|---|---|---|
| **E1** | Blocker | **Wheels-off-ground drive never spins.** | `SwerveDrivetrainModel.cpp:413-437`: `FinalizeDriveStep` is inside `if (wheelContacts[i].hasContact)`. | Stage 3 ("Drive off ground") produces zero wheel motion. | **7A-P0** |
| **E2** | Blocker | **Steer & drive stator current readbacks are unclamped.** | `SwerveModuleModel.cpp:354, 728`: `CalculateCurrent(appliedVolts, vel)` ignores `statorCurrentLimit`. | Current residuals diverge whenever current limiting triggers during step tests. | **7A-P0** |
| **E3** | Blocker | **Steer scrub order-of-execution inversion & ignored `chassisYawRate`.** | `SwerveDrivetrainModel.cpp:260-437` runs `StepSteer` before terrain probes & `normalForce`; `SwerveModuleModel.cpp:53-55` ignores `chassisYawRate`; `SwerveChassisSolver` has no scrub yaw torque input. | Cannot model load-dependent scrub moment or chassis yaw reaction. | **7A-P1** |
| **E4** | Blocker | **`ParameterStore` is 100% unwired; `Units` rejects calibration units.** | `ParameterStore` has zero runtime callers; `Units.cpp:172-197` lacks `^` exponent token (`kg*m^2`, `N*m*s/rad`, `N/m` fail) and marks `ohm`/`watt` as `Dimensionless`. | Overlay cannot load, validate, or apply calibrated values. | **7A-P0 / 7A-P2** |
| **E5** | Blocker | **Swerve runs at 4 kHz instead of 1 kHz + rate-dependent battery filter.** | `RobotSession.h:54-58` steps pipeline at 1 kHz, then `SwerveDriveSystem.cpp:213` hardcodes `subSteps = 4` (4 kHz). `SwerveDrivetrainModel.cpp:252` uses fixed `batteryFilterAlpha = 0.20` per substep. `DrivetrainLogger.h:72` decimates to 200 Hz. | Plant rate differs across runtime (4 kHz), tests (800 Hz / 1 kHz), and logs (200 Hz); voltage sag shifts with substep count. | **7A-P0** |
| **E6** | Blocker | **No `ntcore` / NetworkTables & no plotting library; `SidecarConfigurator` has no engine/3D renderer.** | `CMakeLists.txt:192-233`, `External/` only has `glad/glfw/glm/imgui/jolt/nlohmann`. `CMakeLists.txt:9` forces `/MT` static CRT while prebuilt WPILib `ntcore` uses `/MD`. | Blocks NT4 discovery, live telemetry, plotting, and 3D split-view playback. | **7B-P0** |
| **E7** | High | **Dead physical parameters & hardcoded `RobotAssembler` defaults.** | `TireParams::rollingResistance` (`SwerveParams.h:65`) and `DriveModuleParams::coulombFrictionTorque` (`SwerveParams.h:94`) are never read; `DriveModuleParams` lacks `viscousDamping`; `MaterialLibrary::ResolveContactProperties` is never called; `RobotAssembler.cpp:1594-1647` ignores sidecar tire/steer/drive friction and drops custom motors to `KrakenX60`. | Calibrated parameters would have zero effect on simulation. | **7A-P0 / 7A-P2** |
| **E8** | High | **Split battery solvers & wrong current limit type.** | `ElectricalSystem` and `SwerveDrivetrainModel` run separate unsynced `BatteryModel`s; `ElectricalSystem.cpp:253,289,325` clamps mechanism supply current with `statorCurrentLimitA` and hardcodes `6.8V`/`6.3V`. | Battery sag calibration (`R_int`) cannot match both swerve and mechanisms. | **7A-P0** |
| **E9** | High | **Mechanism model bugs & Jolt coupling.** | `RobotAssembler.cpp:1114-1119` unconditionally attaches a 100% gravity-canceling `GasStrut` to every non-turret arm; `MechanismSystem.cpp:138-143` overwrites inertia with heuristic; `RobotAssembler.cpp:1026-1064` ignores elevator cascade; Arm/Elevator/Differential require Jolt constraints. | Corrupts Arm/Elevator calibration and makes optimizer loops 100x–1000x too slow. | **7A-P4** |
| **E10** | High | **Global `JPH::Factory::sInstance` destruction hazard.** | `JoltContext.cpp:274-276, 338-340` allocates and deletes `JPH::Factory::sInstance` per instance. | Creating/destroying a headless replay `JoltContext` while a 3D viewport `JoltContext` is alive crashes the app. | **7A-P0** |
| **E11** | High | **Hardcoded 50 kg reference mass in tire contact.** | `TireContactModel.cpp:43-44, 65, 103, 140` & `SwerveModuleModel.cpp:666` hardcode `referenceLoad = 125.0 N`, `effectiveQuarterMass = 12.5 kg`. | Breaks load-sensitivity scaling for non-50 kg robots. | **7A-P0** |
| **E12** | Medium | **Schema key mismatch & IMU stochastic noise.** | `Robot Comp 2/sidecar.json:204-206` uses `servoRail*` while `RobotSchemaLoader.cpp:417-419` reads `regulatedRail*`; `IMUSensorModel` injects Gaussian noise unless disabled. | Silent fallback to defaults (fix in loader with alias support; never edit `sidecar.json`); noisy replay residuals. | **7A-P0** |

---

## 3. Target Architecture (Block 7A + Block 7B)

```mermaid
flowchart TD
    subgraph Inputs["Read-Only Robot Config"]
        Man["manifest.json<br/>CAD links, mass, geometry"]
        Side["sidecar.json<br/>devices, gearing, mechanisms, priors"]
        Mat["materials.json<br/>material pairs"]
    end

    subgraph Overlay["Calibration Output"]
        Cal["calibrated.json<br/>per-subsystem hashes + provenance + bounds + status"]
    end

    subgraph Robot["Real Robot (C++ Module Actions)"]
        Sup["Module Action Supervisor<br/>ownership, watchdog, safety limits"]
        Rec["Deterministic Local Recorder<br/>high-rate ring/file buffer"]
        Xfer["Live NT4 Streamer +<br/>Background Reliable Transfer"]
        HW["Motors / Encoders / Gyro"]
        Sup --> HW
        HW --> Rec
        Rec --> Xfer
    end

    subgraph App["CalibrationConfigurator (Standalone Full-3D Executable)"]
        NT["WPILib ntcore (built /MT)<br/>native NT4 client"]
        Wiz["Wizard & Live Monitor<br/>preflight, arm/abort, live plots, ACK download"]
        Split["Side-by-Side Dual 3D Viewport<br/>Left: Real Pose from Log | Right: Sim Replay<br/>(locked scrubber + synced camera)"]
        Plots["ImPlot Trace & Residual Panels<br/>cmd, pos, vel, V, I, battery, yaw"]
        Edit["Parameter Editor & Diff<br/>prior vs fitted vs manual draft + rollback"]
    end

    subgraph Core["FRCBananaPlant (Headless 1 kHz Library)"]
        Reg["Parameter Registry +<br/>Overlay Loader + Stale Checker"]
        Imp["Log Bundle Importer / Validator<br/>fail-closed checks + ZOH resampling"]
        Rep["Deterministic 1 kHz Headless Replay<br/>Swerve + Arm + Flywheel + Elevator"]
        Fit["Staged Fitter<br/>priors, bounds, robust loss, identifiability"]
    end

    Man --> Reg
    Side --> Reg
    Mat --> Reg
    Cal --> Reg
    Reg --> Rep
    Xfer <-->|"NT4 live + ACK'd bundle"| NT
    NT --> Wiz
    Wiz --> Imp
    Imp --> Rep
    Rep <--> Fit
    Fit --> Edit
    Rep --> Split
    Imp --> Split
    Rep --> Plots
    Edit --> Cal
    Reg --> Sim["FRCBananaSim / Playground Runtime"]
```

### 3.1 Unified 1 kHz Plant Contract (Resolving E5)
- **Everywhere 1 kHz (with 4 kHz accuracy benchmark):** `SwerveDrivetrainModel`, `ElectricalSystem`, and mechanism ODE plants step at **1 kHz (`dt = 0.001 s`)** across `Main`, `Playground`, `FRCBananaSim_Tests`, and `HeadlessReplay`. Before locking `subSteps = 1` at 1 kHz, run an explicit accuracy benchmark comparing 1 kHz vs. current 4 kHz (`subSteps = 4`) across step reversals, high-slip turns, and coast-downs: verify that 1 kHz integration diverges by **≤ 0.5° steer angle RMS**, **≤ 10°/s steer rate RMS**, **≤ 0.02 m/s chassis speed RMS**, and **zero bristle/solver instability** (if any regime exceeds those bounds, isolate and fix the root numerical stiffness rather than reverting to 4 kHz).
- `SwerveDriveSystem::FixedUpdate(dt)` computes `subSteps = std::max<uint32_t>(1, static_cast<uint32_t>(std::lround(dt * 1000.0)))` instead of hardcoding `4`. When `RobotSession` calls `StepPipeline(robot, 0.001)`, `subSteps == 1` → exact **1 kHz** (not 4 kHz). When a 200 Hz caller passes `0.005`, `subSteps == 5` → still exact **1 kHz**.
- Battery RC filter uses rate-invariant exponential decay: `alpha = 1.0 - std::exp(-subDt / tauBatteryRc)` (default `tauBatteryRc = 0.005 s`).
- `DrivetrainLogger` makes `minSampleIntervalS` configurable (default `0.005 s` for casual runs, `0.001 s` for calibration captures).
- **Replay command alignment:** Real robot logs arrive at 50–250 Hz (or asynchronous Phoenix status-signal timestamps). Headless replay steps the plant at 1 kHz using **zero-order hold (ZOH)** on recorded commanded voltage/duty/current limits between monotonic log timestamps, evaluating residuals at exact logged sensor timestamps (no lossy downsampling of the plant).

### 3.2 Steer Scrub Physics: Python Benchmark First, Then C++ (Resolving E3)
Before locking the C++ steer scrub equation in `SwerveModuleModel::StepSteer`:
1. **Python synthetic benchmark (`scratch/steer_scrub_benchmark.py`):** Build a high-fidelity distributed contact-patch reference model (integrating tangential shear across a rectangular/elliptical footprint with normal load distribution, combined rolling + yaw slip, drive torque coupling, and Stribeck static/kinetic friction).
2. Benchmark two candidate C++ plant models against that reference across off-ground, stationary-on-carpet, slow-rolling, and high-speed reversal scenarios:
   - **Candidate A (Compact analytical):** $\tau_{\text{scrub}} = \mu_{\text{eff}}(N)\, N\, r_{\text{eff}} \cdot f_{\text{Stribeck}}(\omega_{\text{rel}}) \cdot g_{\text{roll}}(v_{\text{roll}}, \omega_{\text{rel}})$ with $\omega_{\text{rel}} = \omega_{\text{steer}} + \omega_{\text{chassis},z}$ and reaction yaw moment $-\tau_{\text{scrub}}$ fed to `SwerveChassisSolver` (2 calibratable parameters: `scrubEffectiveRadius_m`, `scrubStaticToKineticRatio`).
   - **Candidate B (Multi-point / bristle contact-patch):** Distributed shear points coupled directly to the tire traction ellipse and drive held/free state.
3. Choose the candidate that achieves the best **accuracy-to-identifiability tradeoff** (lowest holdout RMS without non-identifiable parameter degeneracy) and port it to C++ with exact reaction-torque conservation in `SwerveChassisSolver` and proper execution order in `SwerveDrivetrainModel::Step` (terrain probe & normal load resolved before/coupled with `StepSteer`).

### 3.3 Parameter Registry & Per-Subsystem Stale-Aware `calibrated.json` (Resolving E4, E7)
- Extend `Core/Units/Units.cpp` to tokenize `^` exponents and support rotational inertia (`kg*m^2`), viscous damping (`N*m*s/rad`), stiffness (`N/m`, `N*m/rad`), and proper electrical dimensions (`ohm`, `W`).
- Wire `ParameterStore` + `CalibrationOverlayLoader` into `RobotAssembler` and `MaterialLibrary::ResolveContactProperties()` so runtime loading strictly follows:
  `built-in defaults → materials/CAD/sidecar measured values → calibrated.json overlay`
- **Per-subsystem hashing:** Instead of invalidating the entire file on any edit to `sidecar.json`, `calibrated.json` records both whole-file hashes *and* canonical per-subsystem section hashes (`swerveHash`, `electricalHash`, `mechanisms.<name>.hash`, `materialsHash`). Editing an unrelated mechanism never marks swerve calibration stale.
- **Read-only guarantee:** `manifest.json` and `sidecar.json` are strictly read-only. (`RobotSchemaLoader` adds non-mutating alias fallback for `servoRail*` ↔ `regulatedRail*`.)

### 3.4 All 3 Mechanism ODE Plants (Resolving E9)
Extract Jolt-free, deterministic 1 kHz ODE plant models (mirroring `SwerveDrivetrainModel`) shared between headless replay/fitting and runtime validation for **all three** mechanism types:
1. **Flywheel (`FlywheelPlantModel`):** 1-DOF rotary velocity plant — `inertia_kgm2`, `coulombFriction_Nm`, `viscousDamping_NmsPerRad`, `aerodynamicDrag_NmPerRad2s2`.
2. **Single-Jointed Arm / Hood (`ArmPlantModel`):** 1-DOF rotary position/velocity plant — `inertia_kgm2`, `coulombFriction_Nm`, `viscousDamping_NmsPerRad`, `gravityTorqueMax_Nm` ($m g r_{\text{com}}$), `comAngleOffset_rad`, optional opt-in `springStiffness` / `springPreload_Nm` (removing the hardcoded phantom 100% `GasStrut` from `RobotAssembler.cpp:1114-1119`).
3. **Elevator (`ElevatorPlantModel`):** 1-DOF linear carriage/cascade plant — `effectiveMass_kg`, `coulombFriction_N`, `viscousDamping_NsPerM`, `gravityForce_N`, optional `springAssist_N`, plus fixing multi-stage `elevator_cascade` assembly in `RobotAssembler`.

### 3.5 Robot-Side Module Actions, Live Stream & Reliable ACK'd Download (Block 7B)
- **NT4 Build (`/MT` Static CRT Parity):** Build WPILib `ntcore` (along with `wpiutil` and `wpinet`) from source with `/MT` (`/MTd` in Debug) to match `Jolt.lib` and `FRCBananaSim`'s static CRT configuration, vendoring the resulting static libs/headers into `External/ntcore/` for direct, zero-shim C++ linking into `CalibrationConfigurator`.
- **Module Action Registry & Safety Supervisor:** Robot code registers typed, bounded actions per module (`drivetrain.characterize_steer`, `drivetrain.characterize_drive`, `arm.characterize`, `flywheel.characterize`, `elevator.characterize`, etc.) with `canRun` preconditions, travel/current/velocity/voltage/timeout limits, deadman/watchdog, and safe `Stop()`. No raw-motor bypass.
- **Dual-path Telemetry Capture:**
  1. **During test (Live):** Robot records every high-rate deterministic sample into a local ring/file buffer on the roboRIO/USB *and* publishes live telemetry over NT4 so `CalibrationConfigurator` renders live motion and plots.
  2. **After test (Reliable Background Download):** Robot sends the complete recorded bundle (metadata + binary/CSV chunks + SHA-256 checksum + sample count) in the background over NT4/chunked transfer, retransmitting missing chunks until `CalibrationConfigurator` verifies integrity and sends an explicit **`BUNDLE_ACK`** message back to the robot. Only after `BUNDLE_ACK` does the robot mark the run transferred.

### 3.6 Standalone Full-3D Split-View `CalibrationConfigurator` (Block 7B)
Separate executable from `SidecarConfigurator`, linking `FRCBananaPlant`, the **full OpenGL 3D box/mesh renderer** (same visual fidelity as `Main`, not wireframe), ImGui, vendored **ImPlot**, and `/MT`-built **`ntcore`**:
- **Wizard & Live Monitor:** Preflight identity/safety checks, expected-motion preview, explicit arm/abort controls, live NT4 telemetry plots, background download progress + ACK indicator, and fail-closed data-quality gate.
- **Side-by-Side Dual 3D Split View:**
  - **Left Viewport (Real Life):** Renders the robot CAD meshes/boxes driven by the downloaded real-robot log (wheel/steer/mechanism encoder angles + IMU gyro orientation + swerve odometry pose).
  - **Right Viewport (Sim Replay):** Renders the identical robot CAD meshes/boxes driven by headless 1 kHz sim replay of the exact same logged commands using the selected parameter set (Prior / Fitted / Manual Draft).
  - **Controls:** Single locked timeline scrubber, play/pause/step/slow-mo, synchronized camera orbit/pan/zoom between both viewports, and an optional ghost-overlay toggle.
- **ImPlot Trace & Residual Panels:** Synchronized plots of command, position, velocity, voltage, stator/supply current, battery voltage, yaw, and real-minus-sim residuals.
- **Parameter Editor & Rollback:** Grouped panels showing prior, fitted, manual draft, unit, bounds, uncertainty/identifiability status, and stale warnings; editing any draft value triggers an immediate headless replay update in the Right viewport and residual plots; per-parameter accept/reject/reset and whole-overlay rollback.

---

## 4. Updated Schema: `calibrated.json` Overlay

```json
{
  "schemaVersion": 1,
  "plantModelVersion": "banana-plant-2026-12-08",
  "robot": {
    "name": "Robot Comp 2",
    "manifestHash": "sha256:...",
    "sidecarHash": "sha256:...",
    "materialsHash": "sha256:...",
    "subsystemHashes": {
      "swerve": "sha256:...",
      "electrical": "sha256:...",
      "mechanisms": {
        "ShooterFlywheel": "sha256:...",
        "ShooterHood": "sha256:...",
        "Elevator": "sha256:..."
      }
    }
  },
  "createdUtc": "2026-12-20T00:00:00Z",
  "surface": "carpet",
  "tire": "example-tire",
  "procedures": [
    { "id": "steer-off-ground", "version": 1, "logBundle": "bundles/2026-12-15_steer_air.zip", "sha256": "..." },
    { "id": "steer-on-carpet", "version": 1, "logBundle": "bundles/2026-12-15_steer_carpet.zip", "sha256": "..." }
  ],
  "parameters": [
    {
      "key": "swerve.steer.scrubEffectiveRadius_m",
      "subsystem": "swerve",
      "unit": "m",
      "prior": 0.012,
      "value": 0.017,
      "uncertainty": 0.003,
      "bounds": [0.002, 0.045],
      "status": "fitted",
      "sourceProcedure": "steer-on-carpet"
    }
  ],
  "validation": {
    "holdoutSteerPositionRms_deg": 0.8,
    "holdoutSteerVelocityRms_degPerSec": 35.0,
    "accepted": true
  },
  "warnings": []
}
```

Parameter status is `fitted`, `prior_retained`, `manual`, `rejected`, or `stale`. Unknown keys, wrong units, out-of-bounds values, and model-version mismatch fail closed.

---

## 5. Staged Excitation Procedures (All Subsystems)

| Stage | Subsystem | Setup | Motion | Fits |
|---|---|---|---|---|
| **0. Preflight** | All | Robot identified, area clear | No motion | Identity, manual mass/dimension checks, safety envelope |
| **1. Steer off ground** | Swerve | Wheels off ground | Voltage steps, coast-downs | Azimuth effective inertia, bearing Coulomb/viscous friction |
| **2. Steer on carpet** | Swerve | Stationary + slow-roll on carpet | Reduced steps, breakaway ramps | Scrub effective radius, static/kinetic scrub ratio (Stage 1 fixed/tight prior) |
| **3. Drive & electrical** | Swerve + Battery | Off ground, then straight carpet run | Voltage/duty steps, coast-downs, sag pulls | Drive axle inertia, drive Coulomb/viscous friction, rolling resistance, battery $R_{\text{int}}$ |
| **4. Chassis** | Swerve | Clear carpet area | Straight, pure spin, arcs, combined | Yaw inertia correction, CG offset correction, tire $\mu_{\text{static}}/\mu_{\text{kinetic}}$ |
| **5a. Flywheel** | Mechanism | Safe spin-up zone (no feed) | Voltage steps, coast-down | Flywheel inertia, Coulomb/viscous friction, aero drag |
| **5b. Arm / Hood** | Mechanism | Travel-limited safe arc | Slow quasistatic ramps, bounded steps | Arm inertia, gravity torque ($mgr$), Coulomb/viscous friction, optional spring |
| **5c. Elevator** | Mechanism | Travel-limited vertical stroke | Quasistatic up/down, bounded steps | Effective mass, gravity force, Coulomb/viscous friction, optional spring assist |
| **6. Holdout validation** | All | Real-world motions | Closed-loop steps, combined drive+turn reversals, mechanism setpoints | Prediction error only (no fitting); Side-by-Side 3D visual check |

---

## 6. Phased Roadmap — Block 7A & Block 7B

### Block 7A: Engine Readiness, Scrub Physics, Offline Replay & Staged Fitter (7 Days)

| Phase | Days | Focus | Concrete Deliverables |
|---|---|---|---|
| **7A-P0** | 1.5 | **Engine prerequisite fixes** | Fix off-ground drive skip (`E1`); clamp stator current readbacks (`E2`); unify swerve to **1 kHz** (`subSteps = max(1, round(dt*1000))`) + **1 kHz vs. 4 kHz accuracy benchmark** + rate-invariant battery RC filter + configurable 1 kHz `DrivetrainLogger` (`E5`); wire `rollingResistance` + `drive.coulombFrictionTorque` + `drive.viscousDamping` + custom motors + `MaterialLibrary` (`E7`); unify single shared `BatteryModel` + distinct `supplyCurrentLimitA` (`E8`); ref-count `JPH::Factory::sInstance` (`E10`); replace hardcoded 50 kg tire reference mass (`E11`); add `servoRail*` alias in `RobotSchemaLoader` + noise-free IMU replay flag (`E12`); fix `Units` `^` exponents & `ohm`/`W` (`E4`). |
| **7A-P1** | 1.0 | **Python scrub benchmark + C++ scrub physics** | Run `scratch/steer_scrub_benchmark.py` comparing compact analytical vs. distributed contact-patch scrub models against high-fidelity reference; reorder `SwerveDrivetrainModel::Step` so normal load feeds `StepSteer`; wire `chassisYawRate` + chosen scrub model + chassis yaw reaction torque in `SwerveChassisSolver`; unit & energy-conservation tests. |
| **7A-P2** | 1.0 | **Parameter registry & `calibrated.json` overlay** | Extract headless `FRCBananaPlant` static library in `CMakeLists.txt`; build canonical Parameter Registry; implement `CalibrationOverlayLoader` with per-subsystem SHA-256 stale detection; wire `defaults → sidecar/materials → calibrated.json` into `RobotAssembler` (strictly read-only on `sidecar.json`/`manifest.json`). |
| **7A-P3** | 1.5 | **Log bundle importer, 1 kHz replay & staged swerve/battery fitter** | Native log-bundle schema + fail-closed importer (monotonic time, units, dropouts, identity); 1 kHz ZOH headless replay for swerve + electrical; staged optimizer (priors, bounds, Huber/Cauchy robust loss, Jacobian/identifiability report, holdout RMS); synthetic ground-truth recovery tests for Stages 1–4. |
| **7A-P4** | 1.5 | **All 3 mechanism ODE plants & fitters** | Remove unconditional phantom arm `GasStrut` (make opt-in); use manifest/calibrated inertia tensors; fix `elevator_cascade` assembly; extract Jolt-free 1 kHz `FlywheelPlantModel`, `ArmPlantModel`, and `ElevatorPlantModel`; add registry entries, staged fitters, and synthetic ground-truth recovery tests for all 3 mechanisms. |
| **7A-P5** | 0.5 | **Gate 7A verification & regression suite** | All existing CTest targets green at unified 1 kHz + new 7A tests (engine fixes, scrub physics, units/registry/stale detection, synthetic recovery for swerve/battery/arm/flywheel/elevator). |

### Block 7B: Vendored `ntcore`, Robot Module Actions & Full-3D Split-View `CalibrationConfigurator` (6 Days)

| Phase | Days | Focus | Concrete Deliverables |
|---|---|---|---|
| **7B-P0** | 1.0 | **Dependencies & standalone app skeleton** | Build WPILib `ntcore` (`wpiutil`/`wpinet`/`ntcore`) from source with `/MT` static CRT to match `Jolt.lib` and vendor into `External/ntcore/`; vendor `ImPlot` into `External/`; add standalone `CalibrationConfigurator` CMake target linking `FRCBananaPlant` + full OpenGL 3D renderer (shared with `Main`) + ImGui + ImPlot + `ntcore`. |
| **7B-P1** | 1.5 | **Robot-side module action supervisor + live/ACK transfer** | C++ robot-side action registry, typed argument schemas, safety supervisor (ownership, watchdog, limits, safe-stop), and example actions for swerve + flywheel + arm + elevator; deterministic local recorder + live NT4 streamer + post-test chunked reliable transfer with SHA-256 verification and `BUNDLE_ACK`. |
| **7B-P2** | 1.5 | **Side-by-side dual 3D split view & ImPlot trace panels** | Full-3D dual viewport in `CalibrationConfigurator`: Left = real robot CAD pose reconstructed from downloaded log (encoders + gyro + odometry), Right = headless 1 kHz sim replay; locked time scrubber, play/pause/step, synchronized camera, ghost-overlay toggle; synchronized ImPlot traces & residuals. |
| **7B-P3** | 1.0 | **Wizard workflow, live parameter editor & rollback** | Preflight checklist, expected-motion preview, arm/abort UI, live NT4 telemetry view, download/ACK status bar, data-quality retry gate; grouped parameter editor (prior/fitted/manual draft) that reruns Right-viewport replay immediately on edit; per-parameter accept/reject/reset and whole-overlay rollback to `calibrated.json`. |
| **7B-P4** | 1.0 | **End-to-end real-robot validation & Gate 7B sign-off** | Run real-robot characterization on steer, drive/battery, and mechanisms; verify live stream → reliable ACK download → split-view visual match → improved holdout RMS; docs, example bundles, and full regression pass. |

---

## 7. Verification & Acceptance Criteria

### Gate 7A (Offline Engine & Fitter Sign-Off)
1. **Engine bugs fixed, 1 kHz unified & accuracy-verified:** Off-ground drive spins cleanly; stator currents obey `statorCurrentLimit`; swerve runs at exact 1 kHz everywhere and matches 4 kHz reference within **≤ 0.5° steer RMS / ≤ 10°/s steer rate RMS / ≤ 0.02 m/s chassis speed RMS** with zero instability; battery RC filter is `dt`-invariant; single shared `BatteryModel` drives swerve + mechanisms; `JPH::Factory::sInstance` is ref-counted; phantom arm `GasStrut` is opt-in.
2. **Scrub physics benchmarked & verified:** Python benchmark documents model selection; C++ steer plant has load-dependent scrub moment (`N = 0 → tau_scrub = 0`, increasing load increases breakaway/kinetic scrub) and conserves reaction yaw torque in `SwerveChassisSolver`.
3. **Overlay & units fail closed:** `Units` parses `kg*m^2`, `N*m*s/rad`, `N/m`, `ohm`, `W`; `calibrated.json` loads through `ParameterStore` without touching `sidecar.json` or `manifest.json`; per-subsystem hash change marks only affected parameters `stale`.
4. **Synthetic recovery passes for swerve + all 3 mechanisms:** Known-parameter synthetic bundles recover swerve inertia/friction/scrub/rolling resistance, battery $R_{\text{int}}$, flywheel, arm, and elevator parameters within **≤ 5% relative error** (or **≤ 2×** stated posterior uncertainty, whichever is tighter) — or explicitly flag non-identifiability.
5. **Deterministic replay & CTest green:** Identical bundle + parameters produce bit-identical residuals; all existing and new CTest targets pass.

### Gate 7B (Real Robot & Split-View `CalibrationConfigurator` Sign-Off)
6. **Reliable live + ACK download works:** Live NT4 telemetry updates smoothly during tests; post-test background transfer survives dropped packets and completes only on verified `BUNDLE_ACK` (checksum + sample count match).
7. **Safety fails closed on robot:** Disconnect, stale heartbeat, limit violation, ownership conflict, out-of-range args, and abort immediately invoke module safe-stop.
8. **Side-by-side 3D split view works:** User downloads a test and scrubs/plays Real (Left) vs. Sim (Right) in full 3D box/mesh rendering with synchronized camera and ImPlot traces; editing a manual draft parameter updates the Right viewport and residuals live.
9. **Real-robot holdout improvement (numeric targets):** Fitted `calibrated.json` reduces holdout prediction RMS vs. uncalibrated priors by **≥ 25%** (or meets absolute holdout ceilings: **steer position ≤ 1.5° RMS**, **steer velocity ≤ 45°/s RMS**, **drive velocity ≤ 0.10 m/s RMS**, **battery voltage ≤ 0.25 V RMS**, **mechanism position/velocity ≤ 3% of full-scale RMS**) without fitting simulator artifacts.

---

## 8. Explicitly Out of Scope

- Robot PID tuning (stays in team robot code)
- Moving the Phoenix steer loop into BananaSim (explicitly rejected)
- Vision / AprilTag latency calibration (later vision block)
- Field-element / match-environment calibration & game-piece material calibration (deferred unless 7A + 7B finish early)
- Automatic CAD correction or mutating `sidecar.json` / `manifest.json`

---

## 9. User Actions Required on the Real Robot

1. Provide a safe test area with clear space for drive/chassis stages and a stand/blocks to lift wheels off ground.
2. Measure robot mass on a scale and confirm tire type, surface, wheel diameter, gearing, and module locations.
3. Integrate the C++ characterization action registry, safety supervisor, local recorder, and NT4 live/ACK transfer in robot code (Test/Characterization mode only, preventing teleop/auto ownership fights).
4. Expose telemetry getters for module targets, motor position/velocity/voltage/stator & supply current/temperature/faults, gyro, and battery state.
5. Run holdout validation motions after fitting and recalibrate whenever tires, gearing, mass, or mechanisms change.
