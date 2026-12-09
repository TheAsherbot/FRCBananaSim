# FRC Simulation — Block 7 Rewrite Plan (Revision 1: Robot-Driven, Season-Code-Native Calibration Configurator)
**Replace the hardcoded Block 7 prototype with a robot-driven, season-code-native Calibration Configurator that loads any robot, exposes every tunable mechanism/coupling/material variable, runs season-code-registered tests against Real, Simulated, or Past Recorded data, and tunes both manually and automatically without ever editing JSON**  
**Structure:** 7 Phased Milestones (**7R-P0** through **7R-P6**, 14 Days total)  
**Target Engine:** `FRCBananaSim` (C++20 / Embedded `FRCBananaEngine` Jolt + CAD Renderer / `FRCBananaPlant` 1 kHz Headless Replay + Fitter / `FRCBananaNT4` `/BananaCal` v2 / HALSim SharedMemory + WebSocket / ImGui + ImPlot)  
**Status:** REVISION 1 — Incorporates `/grill-me` design decisions, full codebase audit (2026-12-08), and 100% coverage of *Block 7 Configurator Requirements*. Supersedes the UI/Action/Material sections of `Block 7 Plan v2.md` while preserving its verified Block 7A engine fixes.

---

## 1. Executive Summary & Design Philosophy

The initial Block 7 implementation (`Block 7 Plan v2.md`) successfully delivered foundational 1 kHz engine fixes, `FRCBananaPlant`, `FRCBananaNT4`, and an initial `CalibrationConfigurator` executable. However, a direct audit against the **Block 7 Configurator Requirements** revealed structural limitations:
- `CalibrationConfiguratorApp` hardcodes 5 right-panel groups (`electrical`, `swerve`, `mechanisms.shooter`, `mechanisms.arm`, `mechanisms.elevator`) instead of generating its navigation from the loaded robot.
- `RobotCalibrationSupervisor` and `BananaCalibrationAgent.h` hardcode the **"base eight tests"** (`RegisterStandardActions()`), bypassing dynamic season-code test discovery and lacking rich per-test metadata (`purpose`, `requiredSetup`, `hazards`, `measuredData`).
- `CalibrationConfigurator` cannot run registered tests against a **simulated robot** with live season code, cannot edit **materials or material pairs**, renders only primitive boxes instead of loaded CAD meshes, omits **intake**, **hood**, **turret**, **differential**, and **coaxial/coupled** tuning pages, and lacks multi-run reliability warnings, non-destructive backup-on-erase, and Manual Comparison Mode.

This rewrite fixes every gap cleanly without throwing away the working Block 7A/7B foundation.

### Core Philosophy
> **"The robot defines its own structure; the season code defines its own tests; the user never touches JSON."**

1. **Zero hardcoded robots, mechanisms, or tests.** Navigation, tunable variable pages, and test lists are populated dynamically from the loaded robot (`manifest.json` + `sidecar.json` + `materials.json`) and the connected season code's registered `/BananaCal` v2 actions.
2. **Never bypass season code.** BananaSim never commands raw motors during calibration tests. Registered actions call the team's own subsystem/module methods, preserving all clamps, interlocks, sequencing, and coordination.
3. **Two-tier simulation fidelity.** `CalibrationConfigurator` embeds full `FRCBananaEngine` physics + CAD `.glb` rendering for live simulated tests (driven by desktop season code over NT4 + HALSim/SharedMemory) and material/contact previews, while retaining fast 1 kHz headless `FRCBananaPlant` models for instant interactive manual scrubbing and multi-run auto-fitting against recorded bundles.
4. **Never edit `manifest.json` or `sidecar.json`.** All tuned parameters, material overrides, and material-pair overrides persist atomically to `<robotDir>/calibrated.json` (with optional "Save to robot `materials.json`" / "Reset to defaults" on the Materials page).
5. **Non-destructive test history & honest statistics.** Recorded tests live offline per-robot under `<robotDir>/calibration_runs/`. Erasing tests moves them into timestamped backups — never permanent deletion. Reliability thresholds (`< 3`, `< 5`, `< 10` runs) and multi-run variance are always visible.

---

## 2. Codebase Audit Findings (Verified 2026-12-08)

Every item below was verified in `FRCBananaSim/Source` and is scheduled explicitly in **7R-P0** through **7R-P6**:

| # | Severity | Finding | Exact Code Evidence | Impact on Requirements | Resolution Phase |
|---|---|---|---|---|---|
| **R1** | Blocker | **Hardcoded "Base Eight Tests" & raw-action assumptions.** | `RobotCalibrationSupervisor.cpp:126-480` (`RegisterStandardActions`), `CalibrationConfiguratorApp.cpp` ctor, `BananaCalibrationAgent.h` ctor. | Violates "Remove the hardcoded base eight tests" and "Tests must call functions or actions registered by the robot's season code." | **7R-P0** |
| **R2** | Blocker | **Hardcoded 5-group UI & first-role mechanism lookup.** | `CalibrationConfiguratorApp.cpp` (`RenderRightParamPanel` hardcodes `electrical`, `swerve`, `mechanisms.shooter`, `arm`, `elevator`; `BuildFlywheelParams`/`BuildArmParams`/`BuildElevatorParams` grab the *first* matching role). | Intake disappears into shooter; multi-mechanism robots (`Robot Comp 2`, `TestAssembly2026`) cannot tune `Hood`, `Turret`, `FrontIntake`, `BackIntake`, `Funnel`, etc. | **7R-P1 / 7R-P3** |
| **R3** | Blocker | **No simulated-robot test execution in Configurator.** | `CalibrationConfigurator` only links `FRCBananaPlant` + `FRCBananaNT4` + `DualViewport3D` (primitive boxes); does not embed `FRCBananaEngine` or HALSim bridge. | Cannot run season-code registered tests against the simulated robot or tune before collecting real-robot data. | **7R-P2** |
| **R4** | Blocker | **Materials & material pairs are uneditable in UI and disconnected from Jolt physics.** | `CalibrationOverlay` only supports `materialPairs` (no material scalar overrides); `PhysicsSystem.cpp:440` has no Jolt `ContactListener` pair lookup; `RobotAssembler.cpp:1765,1878` queries `"tire"/"carpet"` and `"game_piece"` while `materials.json` defines `"colson_performa"/"bilinear_carpet"`, `"game_piece_foam"`, `"silicon_40a"`. | Material edits (e.g. game-piece-to-polycarbonate friction) would have no visible effect in simulation. | **7R-P1** |
| **R5** | High | **No Differential or Coaxial/Coupled calibration parameters, cross-axis physics, or 1 kHz replay/fitters.** | `CalibrationParameterRegistry.cpp` has 27 entries across 5 subsystems only; `DifferentialComponent` lacks cross-axis load/mesh friction; `CouplingComponent` lacks cross-axis drag; `RobotAssembler.cpp:1345+` ignores `CalibrationOverlay` for differentials/couplings/rollers. | Differential and coaxial mechanisms cannot expose coupled behavior or be tuned/fitted. | **7R-P1 / 7R-P4** |
| **R6** | High | **`RobotAssembler` drops 4 registered calibration parameters.** | `RobotAssembler.cpp:1135-1145` ignores `elevator.effectiveMassKg` & `gravityScale`; `RobotAssembler.cpp:1241-1258` ignores `arm.gravityTorquePeakNm` & `comAngleOffsetRad`. | Tuning those parameters in the Configurator changes nothing in full-engine simulation. | **7R-P1** |
| **R7** | High | **No C++/Java dual-language agent or rich test metadata in `/BananaCal`.** | `BananaCalibrationAgent.h` is C++-only and `CalibrationActionDesc` lacks `purpose`, `requiredSetup`, `hazards`, `measuredData`, `targetSubsystem`, `targetMechanism`. | Java teams cannot register tests; UI cannot display required safety/setup/measured-data fields. | **7R-P0** |
| **R8** | High | **No per-robot run archive, backup-on-erase, reliability badges, or Manual Comparison Mode.** | `CalibrationConfiguratorApp` loads one single `m_realBundle`, defaults export path to CWD `calibrated_export.json`, has no `<robotDir>/calibration_runs/` archive, no backup folder, and no Baseline-Sim vs Candidate-Sim RMS delta view. | Violates offline history, reliability warnings (`<3`/`<5`/`<10`), non-destructive erase, and manual compare requirements. | **7R-P4 / 7R-P5** |
| **R9** | Medium | **Robot selector lacks `SidecarConfigurator` ergonomics.** | `RefreshRobotPresets()` only checks hardcoded relative `FRCBananaSim/Resources/Robots/` with no `../` resolution, no MRU recents, no Browse button, and fixed non-resizable columns. | Inconsistent with `SidecarConfigurator` navigation experience. | **7R-P3** |
| **R10** | Medium | **`Configuration & Calibration Guide.md` has zero Block 7 documentation.** | `Configuration & Calibration Guide.md` (1,251 lines) stops at Block 2/3/5/6 manual workbench notes. | Violates all Guide requirements (registered tests, manual/auto workflow, full variable dictionary, material measurement linkage). | **7R-P6** |

---

## 3. Target Architecture

```mermaid
flowchart TD
    subgraph Inputs["Read-Only Robot Definition"]
        Man["manifest.json<br/>CAD meshes, links, mass, joints"]
        Side["sidecar.json<br/>electrical, swerve, mechanisms, couplings, rollers"]
        MatDef["Resources/Config/materials.json<br/>(+ optional robot materials.json)"]
    end

    subgraph RobotDir["Per-Robot Calibration Workspace (<robotDir>/)"]
        Cal["calibrated.json<br/>all tuned params + material & pair overrides"]
        Runs["calibration_runs/<target_id>/*.json<br/>offline recorded real & sim bundles"]
        Baks["calibration_runs/backups/<timestamp>/<target_id>/*.json<br/>non-destructive erase archive"]
    end

    subgraph SeasonCode["Team Season Code (C++ or Java)"]
        Agent["BananaCalibrationAgent (.h / .java)<br/>dynamic test registration + metadata<br/>calls module methods (preserves clamps/interlocks)"]
        RealRIO["Real RoboRIO<br/>NT4 /BananaCal v2"]
        DeskSim["Desktop WPILib Sim<br/>NT4 /BananaCal v2 + HALSim SharedMem/WS"]
        Agent --> RealRIO
        Agent --> DeskSim
    end

    subgraph App["CalibrationConfigurator (Embedded Engine + Dynamic UI)"]
        Nav["Dynamic Robot Dropdown & Side Menu<br/>generated from loaded sidecar/manifest"]
        Pages["Type-Specific Parameter Pages<br/>Electrical, Swerve Steer, Swerve Drive/Tires,<br/>Intake, Shooter/Flywheel, Arm/Hood/Wrist/Turret/4-Bar,<br/>Elevator, Differential, Coaxial/Coupled, Materials"]
        TestMgr["Registered Test Runner & Run Library<br/>Run on Real | Run on Sim | Replay Past Runs<br/>Reliability Warnings (<3/<5/<10) & Backup-Erase"]
        Eng["Embedded FRCBananaEngine<br/>Jolt Physics + ContactListener Material Pairs<br/>CAD .glb 3D Viewport + SimDeviceDispatcher"]
        Plant["FRCBananaPlant (1 kHz Headless)<br/>Fast Replay + Multi-Run Joint Staged Fitter<br/>(Swerve, Flywheel/Intake, Arm, Elevator, Diff, Coupled)"]
        Cmp["Compare & Accept Suite<br/>3-Column Prior / Auto-Fit / Draft Table<br/>Manual Compare Mode (Real vs Baseline vs Candidate + RMS Delta)"]
    end

    Man --> Nav
    Side --> Nav
    MatDef --> Pages
    Cal <--> Cmp
    Nav --> Pages
    Pages --> Eng
    Pages --> Plant
    RealRIO <-->|"NT4 /BananaCal v2"| TestMgr
    DeskSim <-->|"NT4 /BananaCal v2"| TestMgr
    DeskSim <-->|"HALSim SharedMem / WS"| Eng
    TestMgr <--> Runs
    TestMgr -->|"Erase = Move"| Baks
    Runs --> Plant
    Runs --> Eng
    Plant --> Cmp
    Eng --> Cmp
    Cal --> SimRuntime["FRCBananaSim / Playground Runtime"]
```

### 3.1 Season-Code Test Registration & `/BananaCal` v2 Protocol (Resolving R1, R7)
- **Complete removal of hardcoded tests:**
  - Delete `RobotCalibrationSupervisor::RegisterStandardActions()` and remove all hardcoded `battery_load`, `steer_air`, `steer_carpet`, `drive_coast`, `drive_traction`, `flywheel_step`, `arm_sine`, `elevator_step` definitions from `RobotCalibrationSupervisor.cpp`, `CalibrationConfiguratorApp.cpp`, and `BananaCalibrationAgent.h`.
  - When no robot/season-code is connected, the Test Runner shows only previously recorded runs for the loaded robot (offline mode) plus a clear prompt to connect to Real Robot or Desktop Sim to discover registered tests.
- **Zero-dependency C++ & Java drop-in agents:**
  - `FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.h` (C++20, uses WPILib `nt::NetworkTableInstance`).
  - `FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.java` (Java 17+, uses `edu.wpi.first.networktables.*`).
  - Both speak `/BananaCal` protocol **`2.0.0`** identically on the **real RoboRIO** and in **desktop simulation** (no RoboRIO native DLL or JNI required).
- **Rich per-test metadata contract (`RegisteredTestDescriptor`):**
  Every test registered by season code MUST supply:
  ```json
  {
    "id": "intake_roller_step",
    "displayName": "Front Intake Roller Step & Coast",
    "targetCategory": "intake",
    "targetMechanism": "FrontIntake",
    "description": "Commands FrontIntake through IntakeSubsystem::SetRollerPercent() to 60% for 1.5s then coasts.",
    "purpose": "Identifies roller inertia, coulomb friction, and viscous damping through real subsystem current limits.",
    "requiredSetup": "Robot on floor or blocks; intake deployed clear of bumpers; no game piece loaded.",
    "hazards": "Spinning high-grip silicone rollers; keep hands, hair, and loose cables clear.",
    "expectedMotion": "Front intake rollers accelerate smoothly to ~3500 RPM for 1.5s, then coast to rest.",
    "measuredData": ["commanded_duty", "motor_voltage_v", "stator_current_a", "supply_current_a", "roller_velocity_rad_s", "battery_voltage_v"],
    "defaultDurationS": 4.0,
    "maxDurationS": 8.0,
    "args": [
      { "name": "target_percent", "type": "float", "unit": "%", "default": 60.0, "min": 10.0, "max": 85.0, "description": "Subsystem duty command" }
    ]
  }
  ```
- **Preserving module clamps, interlocks, sequencing, and coordination:**
  - Registration takes a **season-code callback** (e.g., `agent.RegisterTest(descriptor, onStart, onPeriodic, onStop, sampleFn)` or WPILib `Command` supplier in Java/C++).
  - The callback executes inside the robot's normal `TestPeriodic()` / `CommandScheduler`, calling the team's real subsystem methods — **never** bypassing subsystem code to write raw motor voltages.
  - The supervisor still enforces fail-closed safety interlocks (`IsEnabled() && IsTest()`, `!IsFMSAttached()`, 500 ms NT4 heartbeat watchdog, `ABORT` command, and max-duration timeout), calling `onStop()` on abort or disconnect.

### 3.2 Running Registered Tests Against Real, Simulated, and Past Recorded Data (Resolving R3)
The Test Runner presents three explicit execution targets for every registered test (or offline run):
1. **Run on Real Robot:** Connects `CalibrationNT4Client` to RoboRIO (`Team #` or IP). Preflights, arms, streams live telemetry + live 3D/plot updates, downloads chunked SHA-256-verified bundle with `BUNDLE_ACK`, and saves it to `<robotDir>/calibration_runs/<target_id>/`.
2. **Run on Simulated Robot (Embedded `FRCBananaEngine`):**
   - `CalibrationConfigurator` embeds `FRCBananaEngine` (`World`, `JoltContext`, `RobotAssembler`, `PhysicsSystem`, `SwerveDriveSystem`, `MechanismSystem`, `RollerContactSystem`, `ElectricalSystem`, `SimDeviceDispatcher`, and `CADViewport` OpenGL `.glb` mesh renderer).
   - User runs their desktop WPILib season code (`gradlew simulateJava` / `simulateNative`) with `halsim_bananasim.dll` (or HALSim WebSocket fallback) and `BananaCalibrationAgent` on `localhost:5810`.
   - Clicking **Run on Simulated Robot** triggers the registered test via NT4 `/BananaCal` v2 on `localhost`. Season code drives the embedded simulated robot through `SimDeviceDispatcher`, using the **current live Draft parameters & material overrides**!
   - Works **before any real-robot data exists**: users can run tests, tweak parameters or materials, immediately re-run in simulation, and observe the change in 3D + ImPlot traces.
3. **Run Against Past Recorded Robot Data (Offline):**
   - Works completely offline with no robot or desktop sim running.
   - Replays any selected recorded bundle (or all active bundles for the selected mechanism) through 1 kHz `FRCBananaPlant` (instant interactive scrubbing < 10 ms) or through embedded `FRCBananaEngine` when full Jolt/material/game-piece contact fidelity is needed.

### 3.3 Dynamic Robot Selection & Side Menu Architecture (Resolving R2, R9)
- **Robot Selection Bar (matching `SidecarConfigurator`):**
  - Resolves `FRCBananaSim/Resources/Robots` across CWD, `../`, and `../../`.
  - Populates **Robots dropdown** with every subdirectory containing `manifest.json` + `sidecar.json` (plus Recent MRU dropdown persisted in `configurator_settings.json` and `Browse...` folder picker).
  - Loading a robot immediately renders its actual CAD `.glb` meshes in the 3D viewport (with translucent ghost overlay or split Real vs Sim view).
- **Dynamic Side Menu (generated 100% from loaded `sidecar.json` + `manifest.json`):**
  - **Electrical System** (always present)
  - **Swerve Drivetrain** (present if `sidecar.swerve` configured — split into two dedicated child pages):
    - *Swerve Steering*
    - *Swerve Driving & Tires*
  - **Mechanisms** (one dedicated page per entry in `sidecar.mechanisms[]`, categorized by `role` and never collapsed into a generic bucket):
    - *Intake* (`role == "intake"` — NEVER merged into shooter; child rollers with `roller.mechanism == intake.name` grouped underneath)
    - *Shooter / Flywheel* (`role == "flywheel"` — child rollers with `roller.mechanism == flywheel.name` grouped underneath)
    - *Arm / Hood / Wrist / Turret / Four-Bar* (`role` in `{"arm", "hood", "wrist", "turret", "four_bar"}` — each instance gets its own page with role-tailored fields, e.g., turret omits gravity torque while arm/hood/wrist/four-bar include gravity & spring assist)
    - *Elevator* (`role == "elevator"` — includes cascade/continuous stage parameters if linked in `couplings`)
    - *Differential* (`role == "differential"` — exposes dual-axis + coupled cross-axis parameters)
    - *Standalone Rollers* (any `sidecar.rollers[]` not owned by a mechanism)
  - **Coaxial & Coupled Mechanisms** (one page per `sidecar.couplings[]` group of type `power_coupling`, `elevator_cascade`, `four_bar_loop`, or coaxial shaft linkage — showing master/slave relationships and coupled behavior parameters)
  - **Materials & Material Pairs** (always present — shows materials referenced by the loaded robot's links/rollers/tires/game-pieces first, with toggle to inspect/edit all library materials and add/edit custom pairs like `game_piece_foam` ↔ `polycarbonate`)

### 3.4 Complete Tunable Parameter Registry & Coupled Physics (Resolving R4, R5, R6)
Every tunable variable is registered in `CalibrationParameterRegistry` with:
- `key` (canonical path, e.g. `mechanisms.FrontIntake.coulombFrictionTorqueNm`)
- `displayName`, `unit`, `minBound`, `maxBound`, `defaultPrior`
- `plainDescription` (what it does in plain language, displayed directly in the GUI)
- `quickMeasureHint` (how to measure/estimate on the real robot)
- `fittable` (bool) & `livePhysicsWired` (bool — verified by unit tests so zero dead parameters exist)

#### Minimum Required Parameter Coverage by Page
| Page / Type | Tunable Variables (All Live-Wired to Physics + Replay) |
|---|---|
| **Electrical System** | `openCircuitVoltageV` (V), `internalResistanceOhm` (Ω), `quiescentCurrentA` (A), `brownoutWarningV` (V), `brownoutShutoffV` (V), `brownoutRecoveryV` (V), `regulatedRailVoltageV` (V), `regulatedRailCurrentLimitA` (A), `regulatedRailEfficiency` (0–1) |
| **Swerve Steering** | `steer.coulombFrictionTorqueNm` (N·m), `steer.viscousDampingNmsPerRad` (N·m·s/rad), `steer.housingInertiaKgM2` (kg·m²), `steer.scrubEffectiveRadiusM` (m), `steer.scrubStaticToKineticRatio` (ratio), `steer.efficiency` (0–1) |
| **Swerve Driving & Tires** | `drive.coulombFrictionTorqueNm` (N·m), `drive.viscousDampingNmsPerRad` (N·m·s/rad), `drive.efficiency` (0–1), `tire.wheelRadiusM` (m), `tire.muStatic`, `tire.muKinetic`, `tire.rollingResistanceCoeff`, `tire.lateralFrictionRatio`, `tire.loadSensitivityBeta`, `tire.stribeckVelocityMps` (m/s) |
| **Intake** (+ grouped child rollers) | `momentOfInertiaKgM2` (kg·m²), `coulombFrictionTorqueNm` (N·m), `viscousDampingNmsPerRad` (N·m·s/rad), `efficiency` (0–1), plus per-roller: `complianceK` (N/m), `frictionMu`, `restitutionE`, `speedRatio` |
| **Shooter / Flywheel** (+ grouped child rollers) | `momentOfInertiaKgM2` (kg·m²), `coulombFrictionTorqueNm` (N·m), `viscousDampingNmsPerRad` (N·m·s/rad), `efficiency` (0–1), `rollerInertiaKgM2` (kg·m²), plus per-roller contact compliance/friction/restitution |
| **Arm / Hood / Wrist / Turret / Four-Bar** | `effectiveInertiaKgM2` (kg·m²), `coulombFrictionTorqueNm` (N·m), `viscousDampingNmsPerRad` (N·m·s/rad), `efficiency` (0–1), plus (for gravity-affected roles) `gravityTorquePeakNm` (N·m), `comAngleOffsetRad` (rad), `springStiffnessNmPerRad` (N·m/rad), `springZeroAngleRad` (rad), `constantSpringPreloadNm` (N·m) — *wired into `RobotAssembler` (fixing R6)* |
| **Elevator** | `effectiveMassKg` (kg), `gravityScale` (ratio), `staticFrictionN` (N), `viscousDampingNsPerM` (N·s/m), `drumRadiusM` (m), `efficiency` (0–1), `springPreloadForceN` (N) — *wired into `RobotAssembler` (fixing R6)* |
| **Differential Mechanisms** | Per-axis (`A`, `B`): `axisInertiaKgM2`, `coulombFrictionNm`, `viscousDampingNmsPerRad`, `efficiency`; **Coupled behavior**: `crossAxisFrictionCoupling` (load-dependent bevel/mesh friction transferred when axis A runs while axis B is loaded), `crossAxisViscousDragNmsPerRad`, `meshEfficiencyLoss` (0–1), `backlashRad` (rad) |
| **Coaxial & Coupled Mechanisms** | `transmissionEfficiency` (0–1), `backlashRad` (rad), `couplingStiffnessNmPerRad` (N·m/rad), `couplingDampingNmsPerRad` (N·m·s/rad), **Coupled behavior**: `coaxialBearingDragNm` (parasitic torque induced on inner/outer shaft when the paired shaft spins), `coaxialViscousCouplingNmsPerRad`, `loadTransferFrictionCoeff` |
| **Materials & Material Pairs** | Per-material: `densityKgM3` (kg/m³), `friction`, `restitution`; Per-pair (e.g., `game_piece_foam` ↔ `polycarbonate`, `wheel_tread` ↔ `carpet`, `silicone_roller` ↔ `game_piece_foam`): `staticFriction`, `dynamicFriction`, `restitution`, `rollingResistance` |

- **Fixing Material-to-Simulation Wiring (Resolving R4):**
  1. Register a Jolt `ContactListener` (or `OnContactAdded` / `OnContactPersisted` combine hook) in `PhysicsSystem` that maps each body's `materialName` through `MaterialLibrary::ResolveContactProperties(matA, matB)` to set exact Jolt `mCombinedFriction` and `mCombinedRestitution`.
  2. Standardize material name aliases/resolution in `RobotAssembler` so `sidecar.swerve` tire material + `"bilinear_carpet"` and `roller.surface` + `"game_piece_foam"` resolve cleanly through `MaterialLibrary` (eliminating the `"tire"/"carpet"` and `"game_piece"` mismatch without editing any existing `sidecar.json`).
  3. Extend `CalibrationOverlay` (`calibrated.json` schema `2.0.0`, backward-compatible with `1.0.0`) to store both `subsystems.materials.materials` (scalar overrides) and `subsystems.materials.pairs` (pair overrides), applied live to `MaterialLibrary` and active Jolt bodies/rollers/tires on every edit.

### 3.5 Offline Run Archive, Reliability Warnings, Non-Destructive Erase & Manual Compare (Resolving R8)
- **Per-Robot Directory Layout:**
  ```
  FRCBananaSim/Resources/Robots/<RobotName>/
  ├── manifest.json                  (NEVER edited)
  ├── sidecar.json                   (NEVER edited)
  ├── calibrated.json                (atomic save target for all accepted parameters + materials)
  └── calibration_runs/
      ├── electrical/
      │   └── 2026-12-08_17-10-02_real_<testId>.json
      ├── swerve_steer/
      ├── swerve_drive/
      ├── mech_<MechanismName>/
      ├── coupling_<CouplingName>/
      └── backups/
          └── 2026-12-08_18-00-00_<scope>/
              └── ... (moved files; NEVER permanently deleted)
  ```
- **Reliability Thresholds (per mechanism/subsystem, counting active real-robot runs):**
  - **0 runs:** Info banner — *"No real-robot runs recorded yet. You can run registered tests in Simulation and tune manually now."*
  - **1–2 runs (`< 3`):** **Important Warning** (high-visibility red/amber banner) — *"Important Warning: Only N recorded test(s). Data may not be reliable; collect at least 3 tests to expose run-to-run variation."* (Auto-fit and replay remain fully usable.)
  - **3–4 runs (`< 5`):** **Normal Warning** (yellow banner) — *"Warning: N recorded tests. Collect at least 5 tests for higher confidence."*
  - **5–9 runs (`< 10`):** **Log Message** (status log entry) — *"Info: N recorded tests. Reaching 10 tests is recommended to verify consistency across battery/ball-to-ball variation."*
  - **10+ runs:** **Reliable** (green badge).
- **Non-Destructive Erase & Recovery:**
  - Two buttons: **Erase Runs for This Mechanism** and **Erase All Robot Runs** (with confirmation dialog).
  - Action moves matching `.json` files into `<robotDir>/calibration_runs/backups/<YYYY-MM-DD_HH-MM-SS>_<scope>/` using `std::filesystem::rename` (with copy+verify fallback across volumes) — **never** `std::filesystem::remove`.
  - A **Backups / Restore** drawer lets the user inspect backed-up batches and move them back into active use with one click.
- **Joint Multi-Run Auto-Fit:**
  - `StagedCalibrator` accepts a `std::vector<CalibrationLogBundle>` (all active runs for the selected target) and minimizes the combined robust Huber loss across all runs simultaneously, reporting:
    - Aggregate RMS & holdout RMS
    - Per-run RMS spread (min / median / max) so run-to-run variation (e.g., shooter voltage drop between balls) is explicitly visible.
- **Prior vs. Auto-Fit vs. Draft Manual Comparison & Manual Compare Mode:**
  - Persistent 3-column comparison table (**Prior** | **Auto-Fit** | **Draft Manual**) with per-parameter **Keep** / **Discard** buttons, plus top-bar **Accept & Save to `calibrated.json`** and **Revert All**.
  - **Manual Compare Mode** toggle:
    1. Snapshots the current sim trace as `Baseline-Sim` before editing a variable.
    2. When the user changes a variable and reruns against real-robot logs (auto-rerun or click **Rerun**), ImPlot overlays **Real** vs. **Baseline-Sim** vs. **Candidate-Sim**.
    3. Displays an immediate green/red delta badge: e.g., **`Closer: RMS -11.4% (0.42 → 0.37 rad/s)`** or **`Farther: RMS +6.2%`**, with one-click **Keep Change** (promotes Candidate to Baseline) or **Discard Change** (restores prior value).

---

## 4. Phased Implementation Roadmap

| Phase | Days | Focus | Concrete Deliverables |
|---|---|---|---|
| **7R-P0** | Days 1–2 | **Protocol v2, Remove Base-8, C++ & Java Agents** | Delete `RegisterStandardActions()` & all hardcoded base-8 tests; upgrade `/BananaCal` to v2 with full `RegisteredTestDescriptor` (`description`, `purpose`, `requiredSetup`, `hazards`, `expectedMotion`, `measuredData`, `targetCategory`, `targetMechanism`); deliver drop-in `BananaCalibrationAgent.h` (C++) and `BananaCalibrationAgent.java` (Java) that invoke season-code callbacks without bypassing module clamps/interlocks; update `CalibrationSupervisorTest`. |
| **7R-P1** | Days 3–5 | **Full Registry, Coupled Physics, Material Contact Wiring & `calibrated.json` v2** | Expand `CalibrationParameterRegistry` to cover all required mechanism/coupling/material types with plain-language descriptions, units, ranges, and quick-measure hints; fix `RobotAssembler` gaps (arm gravity/COM, elevator mass/gravityScale, differential/coupling/roller overlay application); add cross-axis friction/drag/backlash/load-transfer to `DifferentialComponent` & `CouplingComponent`; wire Jolt `ContactListener` to `MaterialLibrary` pairs and fix tire/roller material name resolution; extend `CalibrationOverlay` (`calibrated.json` v2) for material + pair overrides. |
| **7R-P2** | Days 6–7 | **Embed `FRCBananaEngine` + CAD 3D Renderer + Sim Test Execution** | Link `FRCBananaEngine` into `CalibrationConfigurator`; replace primitive-box `DualViewport3D` with real `.glb` CAD mesh viewport (reusing `CADViewportPanel` / engine mesh loader) supporting live Real vs Sim and Sim-only preview; wire `SimDeviceDispatcher` (HALSim SharedMemory + WebSocket) + `localhost` NT4 `/BananaCal` v2 so registered tests execute against the simulated robot with live Draft parameters & materials (including before any real-robot data exists). |
| **7R-P3** | Days 8–9 | **Dynamic Robot Dropdown, Side Menu & Type-Specific Pages** | Add `SidecarConfigurator`-style robot discovery (`Resources/Robots` + MRU + Browse + resizable splitters); build dynamic side menu generated 100% from loaded `sidecar.json` + `manifest.json`; implement dedicated pages for Electrical, Swerve Steer, Swerve Drive/Tires, Intake (separate from Shooter, grouping child rollers), Shooter/Flywheel, Arm/Hood/Wrist/Turret/Four-Bar, Elevator, Differential, Coaxial/Coupled, and Materials/Material Pairs (with add/edit/reset & optional save to robot `materials.json`). |
| **7R-P4** | Days 10–11 | **1 kHz Differential/Coupled Replay, Multi-Run Auto-Fit & Offline Run Archive** | Add 1 kHz `DifferentialPlantModel` & `CoupledPlantModel` to `FRCBananaPlant` (`ReplayRunner` + `StagedCalibrator`); upgrade `StagedCalibrator` for joint multi-run fitting with per-run variance reporting; build `<robotDir>/calibration_runs/` offline archive manager, reliability threshold engine (`<3` important warning, `<5` warning, `<10` log), and non-destructive move-to-`backups/` erase + restore UI. |
| **7R-P5** | Day 12 | **Prior/Fitted/Manual Table, Manual Comparison Mode & Atomic Save** | Implement persistent 3-column comparison table (Prior / Auto-Fit / Draft Manual) with per-parameter Keep/Discard; implement Manual Comparison Mode (Baseline-Sim vs Candidate-Sim vs Real overlay + green/red RMS delta badge + Keep/Discard); default save target to `<robotDir>/calibrated.json` with atomic write & in-app Revert. |
| **7R-P6** | Days 13–14 | **Guide Rewrite, In-App Variable Help & End-to-End Verification** | Rewrite/expand `Configuration & Calibration Guide.md` with complete Block 7 documentation (registered tests in C++ & Java, safety & result interpretation, manual + automatic calibration, every modifiable variable's 5 required fields, and material measurement instructions mapped directly to GUI fields); wire in-app descriptions/hints; run full CTest suite + end-to-end verification across `Reference2026`, `Robot Comp 2`, and `TestAssembly2026`. |

---

## 5. Verification & Acceptance Criteria

Every phase is gated by automated `CTest` targets (`FRCBananaSim_Tests`) plus explicit end-to-end checks:

1. **Zero Hardcoded Tests or Mechanisms:**
   - Grep/unit test confirms `RegisterStandardActions` and hardcoded base-8 action IDs do not exist anywhere in `Source/` or `Resources/RobotIntegration/`.
   - Loading `Reference2026`, `Robot Comp 2`, and `TestAssembly2026` each generates a distinct dynamic side menu matching their exact `sidecar.json` mechanisms (`FrontIntake`, `BackIntake`, `Hood`, `Turret`, `Flywheel`, `Funnel`, etc.), with Intake never collapsed into Shooter.
2. **Season-Code Registered Tests (Real, Sim, Offline):**
   - Integration test registers custom C++ (and validates Java protocol schema) actions with full metadata; verifies execution through module callback (clamps & interlocks respected), live simulation response in embedded `FRCBananaEngine`, and offline replay from `<robotDir>/calibration_runs/`.
3. **Materials & Coupled Mechanisms Live-Wired:**
   - Physics unit test (`MaterialContactOverrideTest`) changes `game_piece_foam` ↔ `polycarbonate` friction via `CalibrationOverlay` and asserts measurable change in Jolt sliding acceleration/exit speed.
   - Physics & replay unit tests (`DifferentialCalibrationTest`, `CoaxialCouplingCalibrationTest`) verify that running motor/axis A measurably changes friction/load/motion of coupled axis B and that 1 kHz replay & fitter recover injected coupled parameters within 5%.
4. **Reliability Thresholds, Backup-on-Erase & Manual Compare:**
   - Unit tests verify exact warning tiers at 1, 2, 3, 4, 5, 9, and 10 recorded runs.
   - Unit test verifies erasing one mechanism or whole robot moves files to `calibration_runs/backups/<timestamp>/`, leaves zero deleted files, and restores cleanly.
   - Unit test verifies Manual Comparison Mode reports negative RMS delta ("Closer") when moving toward ground truth and positive RMS delta ("Farther") when moving away, and that Accept writes `<robotDir>/calibrated.json` atomically without modifying `sidecar.json` or `manifest.json`.
5. **Guide Completeness Audit:**
   - Automated check verifies every key in `CalibrationParameterRegistry` has a non-empty GUI `plainDescription`, `unit`, `minBound`/`maxBound`, and a matching entry in `Configuration & Calibration Guide.md` covering all 5 required subsections (what it does, when useful, how to measure, where in GUI, how to tweak & judge).

---

## 6. Explicitly Out of Scope

- **3D viewport click-to-select mechanisms:** Explicitly not required; navigation is driven by the dynamic side menu.
- **Modifying `manifest.json` or `sidecar.json`:** Strictly read-only inside `CalibrationConfigurator`.
- **Bypassing robot module code:** BananaSim will never directly drive raw motors during calibration tests.
- **RoboRIO native `.so`/JNI binaries:** `BananaCalibrationAgent` remains pure zero-dependency C++ / Java over WPILib NT4 so teams drop in a single source file with zero cross-compilation.
