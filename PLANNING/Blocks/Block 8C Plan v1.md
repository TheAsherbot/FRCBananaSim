# FRC Simulation — Block 8C Implementation Plan (Headless, Fleet, & Fleet Benchmark)

> **Scope & Engineering Standard:** Full-fidelity implementation with zero shortcuts or duct-tape workarounds. Every subsystem below is designed cleanly on top of the `2026-12-06` Architecture Baseline (`Dev 5721dd3+`) so it integrates into `FRCBananaEngine`, `FRCBananaPlant`, `FRCBananaNT4`, `halsim_bananasim`, `FusionAddin`, and `FRCBananaSim_Tests` without duplicating physics or transport code.

---

## Goal Description

Deliver a complete, season-reusable competition & autonomous-testing environment for **FRCBananaSim** across six tightly integrated pillars:
1. **Season Pack Ingestion, Fusion Visual Field Export, Engine `.glb` Rendering, & GUI Field Builder** — Eliminate tedious `.step` collider configuration for teams by introducing **Season Packs** (`field.json` + optional `visual.glb` + WPILib `apriltags.json`), authored once per season in a dedicated **`FieldBuilder`** GUI app, backed by a **Fusion 360 Field Export** mode (visual-only `.glb` + fiducial poses) and a static-manifest fallback for odd geometry. Move `.glb` loading into `FRCBananaEngine` with a clean basic lit shader (leaving full PBR & Limelight optics for Blocks 9–10).
2. **Data-Driven Scoring Rules Engine & `PieceManager`** — Visual scoring zones and robot park/climb zones configured in the Field Builder GUI (`PieceEntersZone` with directional plane gating, `RobotInZone` with Z-height gating, phase-indexed point values, timeline-gated active/inactive shifts, plus an `IGameRulesHook` C++ extension point), paired with a pooled `PieceManager` using dynamic Jolt `LinearCast` CCD above speed threshold and sleep at rest.
3. **Practice Mode & Match Mode** —
   - **Practice Mode:** Unlimited time, `Reset Field` (resets pieces & robot pose, preserves score), `Clear Score`, exact `(X, Y, Heading)` entry & instant teleport, DS-mode-following point values with all zones active, and an automatic NetworkTables `/BananaSim/PoseReset` notification (no robot-code helper required).
   - **Match Mode:** Season-configurable Auto duration (e.g., 20 s for 2026 REBUILT vs. 15 s legacy), post-auto grace period, Teleop shifts/endgame timers, pre-match starting pose & alliance station selector, and full synchronization with both the **NI FRC Driver Station** (Practice mode) and the **2027 FIRST Driver Station for SystemCore** via **Shared-Memory Protocol v4** and WebSocket parity.
4. **Full 6-Robot Multi-Robot Engine Refactor** — Eliminate all single-robot assumptions (`chasses[0]`, shared `collisionGroupID = 1`, scene-wide unfiltered queries, per-robot `PhysicsSystem` instances, fixed SHM name/WS port) so 1–6 `AssembledRobot` instances simulate simultaneously in one `Scene` with bumper-to-bumper collisions and independent robot-code IPC channels.
5. **Headless Mode, Lockstep Fleet Runner (1–50 instances, 1–30× speed), & Watched GUI Instance** — Add `--headless` mode to `FRCBananaSim`, add lockstep `PauseTiming` / `StepTiming` support inside `halsim_bananasim` (no robot-code edits required; works with Auto, Teleop, or Test code), and build a `FleetCoordinator` that runs `1–50` headless instances at `1–30×` (default `10×`) plus an optional `+1` rendered GUI "watch" instance at its own independent speed.
6. **3-Mode Fleet Benchmark & Per-Machine Profile** — Automated benchmarking supporting (1) max recommended instances & speed, (2) fixed min speed → max instances, and (3) fixed min instances → fastest sustainable speed, saved to `FRCBananaSim/Saved/fleet_profile.json` (git-ignored) with user override controls.

---

## User Review Required

> [!IMPORTANT]
> **Shared-Memory Protocol Upgrade (`V3` → `V4`):**
> `SharedMemoryProtocol.h` bumps `kVersion = 4` (`Local\BananaSimSharedStateV4` + optional instance suffix via `BANANASIM_SHM_NAME`). After building, `build_dll.bat` (or equivalent copy step) must recopy the updated `halsim_bananasim.dll` into any robot project's simulation folder. Stale V3 DLLs will fail visibly by heartbeat/version mismatch rather than silently dropping match time, game data, or lockstep frames.

> [!NOTE]
> **Project Rule Compliance:**
> Per repository rules, automated code and tests will **never** edit any existing robot `sidecar.json`, `manifest.json`, or `calibrated.json`. All new machine/fleet settings live in `FRCBananaSim/Saved/fleet_profile.json`, and season field packs live under `FRCBananaSim/Resources/Fields/<SeasonName>/`. Documentation updates will update both `Docs/` and mirrored copies (`FRCBananaSim/Resources/RobotIntegration/README.md`, `FusionAddin/README.md`).

> [!WARNING]
> **2027 SystemCore / FIRST Driver Station Verification (`wpilibsuite/FirstDriverStation-Public` & `allwpilib`):**
> Only WPILib `2026` is currently installed on this machine (`C:\Users\Public\wpilib\2026`). Based on inspecting `FirstDriverStation-Public` and `allwpilib` 2027 architecture:
> - **Transport Shift:** Legacy `halsim_ds_socket` (NI UDP protocol) became a **no-op in WPILib 2027 Alpha 6+**, because the 2027 FIRST DS uses **NetworkTables `/Dscomm/*` (`ProtobufControlData`)** and native loopback DS communication (plus ports `6767`/`6768` for AdvantageScope/logs), renames "Practice Mode" to **"Match Mode"**, and adds an **A-Stop** button.
> - **How BananaSim stays compatible:** `halsim_bananasim` resolves HAL C symbols dynamically at runtime (reading `HALSIM_GetDriverStation*` rather than talking DS UDP/Protobuf directly), so it works with **both** 2026 NI DS (`halsim_ds_socket`) and 2027 FIRST DS once the 2027 `wpiHal` binaries are installed and smoke-tested.

---

## System Architecture Overview

```mermaid
flowchart TB
    subgraph Authoring["1. Season Authoring (Once per Season)"]
        CAD["Official Field CAD (Fusion 360)"] -->|"Field Export Mode"| GLB["visual.glb + fiducials"]
        WPILibAT["WPILib apriltags.json"] --> FB["FieldBuilder GUI Tool"]
        GLB --> FB
        FB -->|"Saves"| Pack["Resources/Fields/<Season>/field.json"]
    end

    subgraph RuntimeWorld["2. Multi-Robot SimulationWorld (1..6 Robots, 1 kHz Plant / 200 Hz Jolt)"]
        Pack --> FL["FieldLoader + PieceManager (Pooled + Speed-Gated CCD)"]
        FL --> PS["World-Owned PhysicsSystem (1x JoltContext)"]
        R1["AssembledRobot [0..5] (RobotSlotComponent, GroupID 1..6)"] --> PS
        PS --> SE["ScoringEngine (PieceEntersZone, RobotInZone, Shifts, IGameRulesHook)"]
        MC["MatchController (Practice | Match)"] --> SE
    end

    subgraph IPC["3. Multi-Instance Transports & DS"]
        DS["NI FRC DS / 2027 FIRST DS / WPILib GUI"] -->|"HALSim"| EXT["halsim_bananasim.dll (Protocol v4 + Lockstep)"]
        EXT <-->|"SHM V4 (_slot0..N)"| SHM["SharedMemoryBridge"]
        WS["HALSimWebSocketServer (:3300+N)"] <-->|"Fallback"| R1
        SHM --> MC
        NT4["NT4Publisher (/BananaSim/PoseReset)"] -->|"Optional Subscribe"| R1
    end

    subgraph Execution["4. Execution Modes"]
        GUI["FRCBananaSim Windowed (Basic Lit GLB + Practice/Match HUD)"]
        HDL["FRCBananaSim --headless (No GLFW/OpenGL)"]
        FLT["FleetCoordinator (1..50 Headless @ 1-30x + Optional 1 Watched GUI)"]
        BMK["FleetBenchmark (3 Sweep Modes -> Saved/fleet_profile.json)"]
        FLT --> HDL
        FLT -.->|"Optional Watch"| GUI
        BMK --> FLT
    end
```

---

## Proposed Changes

Components are ordered bottom-up by dependency layer.

### Component 5: Headless Runner, Fleet Coordinator (1–50 × 1–30× + Watched GUI), & 3-Mode Benchmark

#### [MODIFY] [Main.cpp](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Main.cpp) & [CMakeLists.txt](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/CMakeLists.txt)
- Link `FRCBananaNT4` into `FRCBananaSim` (for `/BananaSim/PoseReset` and `/BananaSim/Match/*` NT4 publishing).
- Add CLI flags to `FRCBananaSim`:
  - `--headless` (skips `Renderer` / GLFW / OpenGL / ImGui completely, runs `SimulationWorld` + `MatchController` + `PieceManager` + `ScoringEngine` in a tight CPU/lockstep loop)
  - `--mode practice|match|fleet`
  - `--field <name|dir>`
  - `--shm-name <name>`, `--ws-port <port>`, `--nt4-host <host>`, `--nt4-port <port>`, `--nt4-server`
  - `--speed <1.0..30.0>` (decoupled speed multiplier; removes `steps < 4` frame catch-up clamp in `--headless` / accelerated mode)
  - `--lockstep` (pulses `simStepRequestSeq` per `5 ms` / `20 ms` slice and waits on `clientStepAckSeq`, pacing up to `--speed`)
  - `--exit-after-sim-s <seconds>` & `--pose <x,y,headingDeg>`
- **Windowed `Main.cpp` UI Upgrades:**
  - Top mode bar: `Practice Mode` | `Match Mode` | `Fleet Mode` + `Season Field` dropdown + `Launch Field Builder` button.
  - **Practice Panel:** `X (m)`, `Y (m)`, `Heading (deg)` inputs + `Teleport Now` + `Set as Reset Pose` + `Gyro: Re-zero / Field-Absolute` toggle + `Reset Field` + `Clear Score` + Scoreboard & Event Log.
  - **Match Panel:** 6-Slot Robot Roster (add/remove robot 1..6, robot folder picker, alliance station `Red1..3` / `Blue1..3`, start `X, Y, Heading`, SHM name & WS port, live DS badge), editable `Auto Duration (s)` & phase timeline viewer, live Match Clock, Hub Active/Inactive badges, Blue vs. Red Scoreboard, and DS timing-mismatch warning banner.

#### [NEW] `FleetCoordinator.h` & `FleetCoordinator.cpp` *(under `FRCBananaSim/Source/Fleet/`)*
- **Multi-Process Worker Orchestrator (Windows `CreateProcess` + Win32 Job Object `JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE`):**
  - Guarantees zero orphaned/zombie child processes if the coordinator exits or crashes.
  - Supports `1..50` headless worker pairs + optional `+1` windowed `FRCBananaSim` "Watch" instance:
    - Headless workers `i = 0..N-1` get unique `BANANASIM_SHM_NAME=Local\BananaSimSharedStateV4_fleet_<i>`, `HALSIMWS_PORT=3400+i`, `NT4_PORT=5900+i`, `BANANASIM_LOCKSTEP=1`, `--speed <headlessSpeedX>` (`1.0..30.0`, default `10.0`).
    - Optional Watched GUI instance gets `Local\BananaSimSharedStateV4_watch`, `HALSIMWS_PORT=3399`, `NT4_PORT=5810`, and its own independent `--speed <watchSpeedX>` (e.g., `2.0×` while `20` headless workers run at `10.0×`).
  - **Runs Whatever Robot Code Is Enabled:** Lockstep lives inside `halsim_bananasim` (`PauseTiming` + `StepTiming`), so Fleet runs Auto, Teleop, or Test code identically with zero robot-code changes.
  - **Live Status & Resource Control:** Reads lightweight per-worker heartbeat (`simTimeS`, `achievedSpeedX`, `score`, `robotPose`, `cpuMsPerStep`) for the Fleet UI without throttling workers.

#### [NEW] `FleetBenchmark.h` & `FleetBenchmark.cpp` *(under `FRCBananaSim/Source/Fleet/`)*
- **Deterministic Fixed Workload:** Spawns workers against the active robot + field pack (with either the user's robot command or a synthetic lockstep load generator) for a fixed simulated duration per trial (default `10.0 s` sim time after warmup), measuring wall-clock duration, per-instance achieved `speedX`, aggregate `simSecondsPerWallSecond`, host CPU %, and working-set RAM MB.
- **Three Benchmark Modes:**
  1. **Auto-Recommend Max Instances & Speed:** Probes instance counts (`1..50`) and finds the highest `totalSimSecPerWallSec` knee where every instance still achieves `>= minAcceptableSpeedX` (default `2.0×`), recording both recommended `(instances, speedX)` and the throughput curve.
  2. **Target Min Speed → Find Max Instances:** Binary/step search over `N in [1..50]` to find the largest `N` whose 10th-percentile worker speed stays `>= targetMinSpeedX`.
  3. **Target Min Instances → Find Fastest Speed:** Fixes `N = targetMinInstances` (`1..50`) and ramps target speed cap (`1×..30×`) to measure maximum sustainable `achievedSpeedX`.
- **Per-Machine Persistence (`FRCBananaSim/Saved/fleet_profile.json`):**
  - Add `FRCBananaSim/Saved/` to `.gitignore`.
  - Stores CPU brand, core count, RAM, benchmark timestamp, sweep table, recommended `(instances, speedX)`, and user's saved overrides (`configuredInstances`, `configuredSpeedX`, `watchEnabled`, `watchSpeedX`).

---

---

## Phased Execution Roadmap

| Phase | Est. Days | Focus | Gate / Deliverable |
|---|---|---|---|
| **8-P1** | Days 1–3 | **Protocol v4, Full DS State, & 2027 Readiness** | `SharedMemoryProtocol.h` v4, `BananaSimHALSimExtension.cpp` (DS fields, `BANANASIM_SHM_NAME`, `BANANASIM_LOCKSTEP` `PauseTiming`/`StepTiming`, 2027 timing-unit abstraction), `SharedMemoryBridge` + `HALSimWebSocketServer` parity, `SharedMemoryV4Test` passing. |
| **8-P2** | Days 4–6 | **Season Pack Schema, `FieldLoader`, `PieceManager` + CCD, & `ScoringEngine`** | `FieldSchema`, `FieldLoader`, `PieceManager` (dynamic `LinearCast` CCD + sleep), `ScoringEngine` (`PieceEntersZone` plane check, `RobotInZone` Z-height, shifts, `IGameRulesHook`), `MatchController` (Practice & Match states), `SyntheticTestField` fixture, unit tests passing. |
| **8-P3** | Days 7–10 | **Engine `.glb` Renderer, Fusion Field Export Mode, & `FieldBuilder` GUI** | Shared `GlbMeshLoader`, basic lit `.glb` rendering in `Renderer`, Fusion add-in Field Export mode + pytest, `FieldBuilder` executable + headless `FieldBuilderState` tests, 2026 REBUILT `field.json` + `apriltags.json`. |
| **8-P4** | Days 11–14 | **Full 6-Robot Multi-Robot Engine Refactor** | `SimulationWorld`, world-owned `PhysicsSystem`, per-robot `collisionGroupID = 1..6`, entity-ownership filtering across all 10 robot systems + `RobotAssembler::ApplyInputs`, `TeleportRobot` + IMU reset, `MultiRobotWorldTest` (6 concurrent robots colliding + scoring). |
| **8-P5** | Days 15–17 | **Main App Practice/Match UI + NT4 Pose Reset** | Link `FRCBananaNT4` into `FRCBananaSim`, Practice Mode UI (`X, Y, Heading`, `Reset Field`, `Clear Score`, `/BananaSim/PoseReset`), Match Mode UI (6-slot roster, editable auto duration, phase timers, Hub Active/Inactive HUD, DS timing-mismatch warning). |
| **8-P6** | Days 18–21 | **Headless Mode, Fleet Coordinator (1–50 × 1–30× + Watch), & 3-Mode Benchmark** | `FRCBananaSim --headless`, `FleetCoordinator` (Win32 Job Objects, `1–50` workers, `1–30×`, `+1` watched GUI), `FleetBenchmark` (3 modes + `Saved/fleet_profile.json`), Fleet UI panel, docs synced, full CTest + 2026 REBUILT acceptance run. |

---

## Verification Plan

### Automated Tests (CTest + Pytest)
All new C++ runtime tests live under `Tests/` and register in `CMakeLists.txt` (`FRCBananaSim_Tests`), built and run via:
```bat
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
python -m unittest discover -s FusionAddin/tests
```
New test suites:
1. `SharedMemoryV4Test` (`--shared-memory-v4`): Verifies `V4` DS fields (`matchTime`, `allianceStation`, `fmsAttached`, `matchType`, `gameSpecificMessage`), custom `BANANASIM_SHM_NAME` isolation, and lockstep `simStepRequestSeq` / `clientStepAckSeq` handshake.
2. `FieldSchemaAndLoaderTest` (`--field-loader`): Validates `SyntheticTestField/field.json`, WPILib NWU ↔ Engine coordinate parity, static wall creation, and fail-closed validation on invalid zones/timings.
3. `ScoringRulesTest` (`--scoring`): Tests directional `PieceEntersZone` (rejects entry from wrong side), `TeleportToExit` chute behavior, `RobotInZone` Z-height climb threshold, and 2026 REBUILT `AutoWinnerInactive` shift alternation + tiebreak.
4. `PieceManagerCcdTest` (`--piece-manager`): Fires a 25 m/s ball at a thin 2 cm polycarbonate wall to verify speed-gated `LinearCast` CCD prevents tunneling, and verifies sleeping & `ResetToStartingLayout()`.
5. `MatchControllerTest` (`--match-controller`): Tests Practice mode (unlimited time, DS-mode point tracking, `Reset Field` keeps score, `Clear Score` zeros it, `/BananaSim/PoseReset` NT4 update) and Match mode (`Auto` → `PostAutoGrace` → `Teleop` → `Endgame` transitions, editable auto duration, timing-mismatch warning).
6. `MultiRobotWorldTest` (`--multi-robot`): Spawns **6 full `AssembledRobot` instances** in one `SimulationWorld`, drives Robot 0 into Robot 1 (verifying bumper-to-bumper Jolt collision impulse), drives mechanisms independently with zero electrical/slot cross-talk, and verifies `TeleportRobot` resets pose + `IMUSensorModel` without velocity/yaw spikes.
7. `GlbLoaderAndFieldBuilderTest` (`--field-builder`): Headlessly tests `GlbMeshLoader` parsing of `Meshes/*.glb` and `FieldBuilderState` collider/zone symmetry mirroring & serialization.
8. `FleetBenchmarkTest` (`--fleet`): Tests `FleetCoordinator` Job-Object worker lifecycle (2 headless lockstepped instances + `/BananaSim` state), `fleet_profile.json` save/load, and all 3 benchmark sweep modes using a fast synthetic workload.
9. `test_field_export.py` (FusionAddin unittest): Verifies Field Export mode visual export without `E230` single-root failure and AprilTag occurrence name extraction.

### Manual Verification (User Acceptance)
1. **Fusion Field Export & Field Builder:** Open the official 2026 REBUILT field CAD in Fusion 360 → run **Field Export Mode** → open the exported `visual.glb` + WPILib `apriltags.json` in `FieldBuilder` → snap/verify colliders, HUB scoring zones, and TOWER climb zones → verify `visual.glb` renders cleanly in `FRCBananaSim`.
2. **Practice Mode & NI DS:** Launch `FRCBananaSim` in Practice Mode with your C++ robot code + NI FRC Driver Station: enter an exact `(X, Y, Heading)`, verify teleport + `/BananaSim/PoseReset` on NT4, run an auto, score fuel, click `Reset Field` (confirm score stays & pieces/robot reset), click `Clear Score`.
3. **Match Mode (Auto → Teleop Switch):** Start NI FRC Driver Station in Practice mode (configured for 20 s auto / 2:20 teleop, and also test mismatched 15 s auto to verify the warning banner). Confirm Match Mode auto-starts on DS Auto enable, tracks 3 s post-auto grace, switches seamlessly to Teleop, alternates Hub Active/Inactive shifts, and evaluates climb height at Endgame. *(Repeat against 2027 FIRST Driver Station once SystemCore toolchain is installed.)*
4. **Fleet & Benchmark:** Run all 3 Fleet Benchmark modes (`Auto-Recommend`, `Target Min Speed`, `Target Min Instances`), confirm `Saved/fleet_profile.json` persists, then launch e.g. `10–20` headless instances at `10×` alongside `1` watched GUI instance at `2×`, verifying live robot code execution and clean teardown on Stop.
