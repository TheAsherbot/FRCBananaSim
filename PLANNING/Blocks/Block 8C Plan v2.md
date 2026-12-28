# FRC Simulation — Block 8C Implementation Plan v2 (Lockstep Drive, Fleet GUI App, & Fleet Benchmark)

> **Scope & Engineering Standard:** Full-fidelity implementation with zero shortcuts or duct-tape workarounds. This v2 plan supersedes the fleet portion of the v1 plan (`Block 8C Plan v1.md`, kept untouched for history) after an audit of Dev `5dc1637` on 2026-12-20: v1's pillars 1–4 (Season Pack Ingestion / FieldBuilder, Scoring Rules Engine & `PieceManager`, Practice & Match Mode, Full 6-Robot Multi-Robot Engine) are **already done** (Blocks 8A/8B and later work), so v2 covers **Component 5 only** — lockstep drive, headless speed control, the Fleet GUI app, the Fleet Benchmark, and the match roster UI. Every subsystem below integrates into `FRCBananaEngine`, `FRCBananaPlant`, `FRCBananaNT4`, `halsim_bananasim`, and `FRCBananaSim_Tests` without duplicating physics or transport code. Decisions locked by Asher on 2026-12-20 are marked inline as **[Locked]**.

---

## Goal Description

Deliver a complete, season-reusable parallel autonomous-testing environment for **FRCBananaSim** across five tightly integrated pillars:
1. **Lockstep Drive & Headless Speed Control** — Wire the already-built lockstep primitives (`simStepRequestSeq` / `clientStepAckSeq` handshake, `halsim_bananasim` `PauseTiming` / `StepTiming`) into an actual driver: `SharedMemoryBridge::StepLockstepSync()` currently has **zero callers**, so `BANANASIM_LOCKSTEP=1` robot code would pause and wait forever. **[Locked: lockstep wiring first — nothing else in 8C matters until lockstep is driven end-to-end.]** Add `--lockstep`, `--speed <1.0..20.0>` **[Locked: max sim speed 20×, not v1's 30×]**, `--shm-name`, `--ws-port`, `--nt4-port`, `--exit-after-sim-s`, and `--pose` to the existing `FRCBananaSimHeadless` executable, with achieved-speed telemetry and a clear ack-timeout failure path (never hang forever silently).
2. **Fleet GUI App (Own Executable) & `FleetCoordinator` (1–50 instances, 1–20× speed)** — Build Fleet as its **own GUI app, 100%** **[Locked: not a panel in Main; separate executable like MatchRecorder, CMake-only target, never added to the VS Main project]**, backed by a `FleetCoordinator` that spawns `1–50` headless worker pairs (one headless BananaSim + one copy of the team's robot code in WPILib sim mode per worker) at `1–20×`. **[Locked: worker cap is 50; the auto-benchmark *recommends* a count (expected ~10) and the recommendation never forbids going higher.]** The GUI controls the whole fleet — worker count, sim speed, **Start / Pause / Resume / Stop**, per-worker status, and a results table — so the user never opens instances by hand.
3. **Watched Fleet Member (Independent Render Rate)** — Pick any one fleet member to render live while it runs the **identical physics/lockstep** as the headless workers; it just also draws. **[Locked: render FPS is independent of sim speed — e.g. 30 FPS render at 20× sim speed = one rendered frame per ~0.67 s of sim time.]**
4. **Environment Picker (Compute Savings + Test Conditions)** — Per fleet run, select the simulation environment: field pack, **Field: None / 1/4 / 1/2 / Full**, **Ball Count: None / Few / Half / Full**, **Limelight: None / Analytical / Full (pixel)**, **Robots per Worker: 1 / 6** (single robot vs full match in each instance), **Mechanisms: On / Off** (drive-only testing skips mechanism plant), **Match Phase: Auto / Teleop / Full Match** plus duration cap, **Start Pose Randomization** (per-worker position/heading jitter for robustness testing), **Battery: Fresh / Sagging** (catches routines that only work at full voltage), and **Sensor Noise: Off / On** (gyro drift, encoder noise) — all user-selectable, nothing forced **[Locked]**, plus robot folder / robot code exe and start pose/station. An **optional per-worker sweep variable** (environment variable or NT value the robot code reads; fleet delivers a different value per worker and records which variant produced which result) is available but never required — identical workers are the default **[Locked]**. The same environment applies to every worker in a run except start-pose jitter and the optional sweep variable. Fewer balls/robots/mechanisms means much cheaper physics, so testing that does not need them runs faster and with more workers. **Sensor noise is an engine-wide feature, not Fleet-only [Locked]:** the same noise model applies in Main/headless/Fleet, and the calibration configurator should be able to fit noise parameters (gyro drift rate, encoder noise) from BananaSimRecorder recordings so sim noise matches the real robot instead of being guessed.
5. **Fleet Benchmark & Per-Machine Profile** — Automated benchmarking that probes instance counts against the **user-selected environment** (no forced worst case) and recommends `(instances, speedX)` from the throughput knee, saved to `FRCBananaSim/Saved/fleet_profile.json` (git-ignored) with user override controls that always win over the recommendation. The match **roster UI** (Main slots 1–6 for 6-robot matches) is included as a separate, Fleet-independent deliverable **[Locked: roster UI is separate from Fleet]**.

---

## User Review Required

> [!IMPORTANT]
> **Lockstep Is Built but Never Driven:**
> Protocol v4, the `simStepRequestSeq` / `clientStepAckSeq` handshake, and the `halsim_bananasim` lockstep loop (`BANANASIM_SHM_NAME`, `BANANASIM_LOCKSTEP=1`, `HALSIM_PauseTiming`, `StepTiming` + ack, `BANANASIM_STEP_UNIT` timing-unit abstraction) already exist. What does not exist is anything pulsing step requests. Phase 8C-1 wires `StepLockstepSync()` into the headless loop before any Fleet work. After building, `build_dll.bat` (or equivalent copy step) must recopy the updated `halsim_bananasim.dll` into any robot project's simulation folder; stale DLLs fail visibly by heartbeat/version mismatch rather than silently dropping lockstep frames.

> [!NOTE]
> **Project Rule Compliance:**
> Per repository rules, automated code and tests will **never** edit any existing robot `sidecar.json`, `manifest.json`, `calibrated.json`, or `field.json` (read-only; Asher alone touches those). All new machine/fleet settings live in `FRCBananaSim/Saved/fleet_profile.json`. One fix = one batched GitHub push. Documentation updates (new Fleet guide + README section) land before any Dev→main merge, and drop-in files are linked at point of mention with jargon (lockstep) explained at first use.

> [!WARNING]
> **Vision & Recorder Port Collisions Across Workers:**
> Limelight HTTP servers bind fixed ports (`5800`/`5801`/`5807`, +10 per camera) and NT4 defaults to `5810`, so N fleet workers collide without per-worker port offsets. **[Locked: analytical vision stays as-is — fail-closed, opt-in only (`--allow-analytical-vision-headless`), for fleet/headless where rendering N cameras is impossible; Block 11 pixel vision remains the real path in Main; in Fleet it is the user-selectable **Full** Limelight option — allowed, never forced, and expected to need a very strong PC at fleet scale.]** **[Locked: BananaSimRecorder is off by default in fleet runs; every worker still gets a distinct NT4 port so recordings never land in one configurator.]** Calibration no longer needs Fleet (BananaSimRecorder + configurator fit does it) and match recording exists (MatchRecorder); Fleet's unique value is parallel auto-routine / behavior rollouts.

> [!NOTE]
> **2027 SystemCore Timing Is Owned by Recorder P1.5:**
> **[Locked: 2027 timing belongs to BananaSimRecorder P1.5, not 8C.]** 8C consumes whatever timing-unit handling P1.5 establishes and must not fork it. The v1 plan's 2027 Driver Station readiness section is not duplicated here.

---

## System Architecture Overview

```mermaid
flowchart TB
    subgraph FleetApp["1. Fleet GUI App (Own Executable, CMake-Only)"]
        GUI["Fleet GUI (Count 1..50, Speed 1x..20x, Environment Picker, Start/Pause/Resume/Stop)"]
        GUI --> BMK["FleetBenchmark (Auto-Recommend Sweep -> Saved/fleet_profile.json)"]
        GUI --> STATUS["Per-Worker Status + Results Table"]
    end

    subgraph Coordinator["2. FleetCoordinator (Source/Fleet/)"]
        FC["FleetCoordinator (CreateProcess + Win32 Job Object, Kill-on-Close)"]
        GUI --> FC
        FC -->|"Per-Worker SHM / WS / NT4 / Vision Port Offsets"| PORTS["Port Allocation (Collision-Checked at Launch)"]
        FC -->|"Heartbeat: simTimeS, achievedSpeedX, score, pose, cpuMsPerStep"| STATUS
    end

    subgraph Workers["3. Fleet Workers (1..50 Pairs, Lockstep)"]
        W0["Worker i: FRCBananaSimHeadless --lockstep --speed X"]
        R0["Robot Code i (WPILib Sim, BANANASIM_LOCKSTEP=1)"]
        EXT["halsim_bananasim.dll (PauseTiming / StepTiming)"]
        W0 <-->|"SHM V4 (_fleet_i)"| EXT
        EXT <--> R0
        FC --> W0
        FC --> R0
    end

    subgraph Watched["4. Watched Fleet Member (Optional, One of the N)"]
        WATCH["Watched Worker (Identical Lockstep/Physics + Rendering)"]
        WATCH -->|"User-Picked Render FPS, Independent of Sim Speed"| RENDER["Renderer (e.g. 30 FPS @ 20x = 1 Frame / 0.67 Sim-s)"]
        FC -.->|"Optional Watch"| WATCH
    end

    subgraph Environment["5. Environment Picker (Same for All Workers in a Run)"]
        ENV["Field Pack + Field/Balls/Limelight + Robots/Mechanisms/Phase/Jitter/Battery/Noise + Optional Sweep Variable"]
        ENV --> W0
        ENV --> WATCH
    end
```

**Lockstep contract:** the sim pauses the robot-code clock, advances exactly one robot loop of sim time, steps the robot clock, waits for the ack plus new motor commands, and repeats. Deterministic: same inputs produce identical results at 1×/10×/20×, with zero robot-code changes (Auto, Teleop, or Test code identically).

**Per-worker port allocation** (base + worker index, all configurable, collision-checked at launch):
- SHM: `Local\BananaSimSharedStateV4_fleet_<i>`
- HALSim WebSocket: `3400 + i`
- NT4: `5900 + i` (recorder off by default; if enabled, recordings stay per-worker)
- Limelight HTTP (Analytical or Full selected): base `5800`/`5801`/`5807` offset per worker; None binds no vision ports.

---

## Proposed Changes

Components are ordered bottom-up by dependency layer.

### Component 1: Lockstep Drive & Headless Speed Control

#### [MODIFY] `HeadlessRunnerMain.cpp` *(under `FRCBananaSim/Source/Headless/`)* & [CMakeLists.txt](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/CMakeLists.txt)
- Wire `SharedMemoryBridge::StepLockstepSync()` into the headless `halsim` scenario loop: pulse step requests per robot-loop slice, wait on `clientStepAckSeq` with a bounded timeout and a clear failure message (never hang forever silently).
- Add CLI flags to `FRCBananaSimHeadless`:
  - `--lockstep` (pulses `simStepRequestSeq` per `20 ms` robot-loop slice and waits on `clientStepAckSeq`, pacing up to `--speed`)
  - `--speed <1.0..20.0>` (decoupled speed multiplier; removes real-time pacing in lockstep/accelerated mode)
  - `--shm-name <name>`, `--ws-port <port>`, `--nt4-port <port>`
  - `--exit-after-sim-s <seconds>` & `--pose <x,y,headingDeg>`
  - Environment flags: `--field <name|dir>`, `--field-extent none|quarter|half|full`, `--balls none|few|half|full`, `--limelight none|analytical|full`, `--robots-per-worker 1|6`, `--mechanisms on|off`, `--phase auto|teleop|full` (+ duration via `--exit-after-sim-s`), `--pose-jitter <posM,headingDeg>` (seeded per worker, seed recorded in results), `--battery fresh|sagging`, `--sensor-noise off|on`
- Achieved-speed telemetry (`achievedSpeedX`, `simTimeS`, `cpuMsPerStep`) reported for the Fleet heartbeat without throttling the worker.
- Analytical vision remains fail-closed opt-in (`--allow-analytical-vision-headless`, set only when Limelight=Analytical); Limelight=Full runs Block 11 pixel vision per worker; recorder off by default.
- DLL recopy step (`build_dll.bat`) verified and documented; stale DLLs fail visibly by version/heartbeat mismatch.

### Component 2: Match Roster UI in Main

#### [MODIFY] [Main.cpp](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Main.cpp)
- **Match Panel Roster Upgrades:** 6-Slot Robot Roster on the existing `ConfigureRobotSlot` (add/remove robot 1..6, robot folder picker, alliance station `Red1..3` / `Blue1..3`, start `X, Y, Heading`, SHM name & WS port readouts, live DS badge). Main currently configures slot 0 only; slot 0 behavior must remain unchanged.
- Roster UI is independent of Fleet and useful for 6-robot matches alone.

### Component 3: Fleet GUI App & Fleet Coordinator (1–50 × 1–20× + Watched Member)

#### [NEW] `FleetCoordinator.h` & `FleetCoordinator.cpp` *(under `FRCBananaSim/Source/Fleet/`)*
- **Multi-Process Worker Orchestrator (Windows `CreateProcess` + Win32 Job Object `JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE`):**
  - Guarantees zero orphaned/zombie child processes if the coordinator exits, stops, or crashes.
  - Supports `1..50` headless worker pairs (headless BananaSim + robot code), one of which may be the watched member:
    - Worker `i = 0..N-1` gets unique `BANANASIM_SHM_NAME=Local\BananaSimSharedStateV4_fleet_<i>`, `HALSIMWS_PORT=3400+i`, `NT4_PORT=5900+i`, Limelight HTTP port offset (when Limelight is Analytical or Full), `BANANASIM_LOCKSTEP=1`, `--speed <speedX>` (`1.0..20.0`).
    - **Pause / Resume / Stop semantics:** pause stops pulsing lockstep (workers hold state, robot clocks held); resume continues pulsing; stop tears down every pair via the Job Object.
  - **Runs Whatever Robot Code Is Enabled:** Lockstep lives inside `halsim_bananasim` (`PauseTiming` + `StepTiming`), so Fleet runs Auto, Teleop, or Test code identically with zero robot-code changes.
  - **Live Status & Resource Control:** Reads lightweight per-worker heartbeat (`simTimeS`, `achievedSpeedX`, `score`, `robotPose`, `cpuMsPerStep`) for the Fleet GUI without throttling workers.

#### [NEW] Fleet GUI App *(under `FRCBananaSim/Source/Tools/Fleet/`, own executable, CMake-only target — never added to the VS Main project)*
- **Fleet Controls:** Worker count (`1..50`), sim speed (`1×..20×`), **Start / Pause / Resume / Stop**, per-worker status table, and results table (score, final pose, logged values) collected as runs finish. The user never opens instances by hand.
- **Environment Picker (all user-selectable, nothing forced):** Field pack dropdown (discovered packs); **Field: None / 1/4 / 1/2 / Full**; **Ball Count: None / Few / Half / Full**; **Limelight: None / Analytical / Full (pixel)**; **Robots per Worker: 1 / 6**; **Mechanisms: On / Off** (drive-only); **Match Phase: Auto / Teleop / Full Match** + duration cap; **Start Pose Randomization** (position/heading jitter amount, seeded per worker, seed shown in results so a failing run reproduces exactly); **Battery: Fresh / Sagging**; **Sensor Noise: Off / On** (gyro drift, encoder noise — engine-wide model, see below); robot folder / robot code exe picker and start pose/station.
- **Optional Per-Worker Sweep Variable [Locked: optional, never required]:** Fleet can deliver a different value to each worker — as an environment variable read at robot-code startup, or an NT value set before enable — so e.g. 20 workers test 20 auto variants or shooter speeds, with the variant recorded next to each result. Robot code decides what the value means; Fleet only delivers it. Leaving it unset runs identical workers, which is the default.
- **Sensor Noise (engine-wide) + Calibrator Fit [Locked]:** Noise (gyro drift, encoder noise, and peers) is an engine feature shared by Main, headless, and Fleet — not a Fleet-only hack — with parameters in the calibrated overlay. The calibration configurator gains the ability to fit noise parameters from BananaSimRecorder recordings (e.g. gyro drift from stationary segments, encoder noise from residuals), labeled measured vs preset prior like every other calibrated value; Fleet's Sensor Noise toggle uses those fitted parameters when present. **Generic across every game/season [Locked]:** field fractions and ball counts are derived from the loaded field pack (its dimensions, colliders, spawners/grids, and piece counts) — no hardcoded 2026 field size, piece count, or game element names anywhere in Fleet, headless flags, or benchmark. Few/Half are fractions of the pack's own piece total; 1/4 and 1/2 field keep the corresponding fraction of the pack's field area/colliders by a generic rule, not a 2026 layout.
- **Watched Worker:** Pick any one fleet member to render live at a user-picked render FPS independent of sim speed (e.g. 30 FPS at 20× = one rendered frame per ~0.67 s of sim time), running identical physics/lockstep as the headless workers.

### Component 4: Fleet Benchmark & Per-Machine Profile

#### [NEW] `FleetBenchmark.h` & `FleetBenchmark.cpp` *(under `FRCBananaSim/Source/Fleet/`)*
- **Selected-Environment Workload (no forced worst case) [Locked]:** Benchmark spawns workers against the active robot + field pack + **the environment exactly as the user selected it** (Field / Ball Count / Limelight / Robots per Worker / Mechanisms / Phase / Battery / Sensor Noise selections) — it never forces full field, all balls, or Full vision. With either the user's robot command or a synthetic lockstep load generator, for a fixed simulated duration per trial, measuring wall-clock duration, per-instance achieved `speedX`, aggregate `simSecondsPerWallSecond`, host CPU %, and working-set RAM MB. **The recommendation is valid only for that selection and is labeled with it** (e.g. "12 workers @ 10× — Field 1/2, Balls Few, Limelight Analytical, 1 robot/worker"); changing the environment re-labels/re-runs rather than silently reusing a stale number.
- **Auto-Recommend Sweep (First):** Probes instance counts (`1..50`) and finds the highest `totalSimSecPerWallSec` knee where every instance still achieves `>= minAcceptableSpeedX`, recording both the recommended `(instances, speedX)` and the throughput curve. The cap stays 50; the recommendation is advice and user override is always allowed.
- **Deferred v1 Modes:** Target Min Speed → Max Instances, and Target Min Instances → Fastest Speed, are added only if the auto-recommend sweep proves useful.
- **Per-Machine Persistence (`FRCBananaSim/Saved/fleet_profile.json`):**
  - Add `FRCBananaSim/Saved/` to `.gitignore`.
  - Stores CPU brand, core count, RAM, benchmark timestamp, sweep table, recommended `(instances, speedX)`, **the exact environment selection the recommendation was measured under (field pack, Field extent, Ball Count, Limelight mode, robots per worker, mechanisms, phase, battery, sensor noise)**, and user's saved overrides (`configuredInstances`, `configuredSpeedX`, `watchEnabled`, `watchRenderFps`, environment). GUI shows the label next to the recommendation; a different selection shows "not benchmarked for this environment" instead of applying the old number.

---

---

## Phased Execution Roadmap

| Phase | Focus | Gate / Deliverable |
|---|---|---|
| **8C-1** | **Lockstep Drive + Speed Control** | `StepLockstepSync()` wired into the headless loop; `--lockstep --speed --shm-name --ws-port --nt4-port --exit-after-sim-s --pose` + environment flags; end-to-end test with one real robot-code process at 1×/10×/20× with determinism check (identical result across speeds) and clean exit; DLL recopy step verified. |
| **8C-2** | **Match Roster UI in Main** | 6-slot roster panel on `ConfigureRobotSlot` (add/remove robot 1..6, folder picker, station, start pose, SHM/WS readouts, DS badge); 6-robot match setup from GUI alone; slot 0 behavior unchanged. |
| **8C-3** | **Fleet GUI App + FleetCoordinator** | Own Fleet executable (CMake-only) with count/speed/environment controls, Start/Pause/Resume/Stop, per-worker status + results; `FleetCoordinator` Job-Object spawn/teardown of 1–50 pairs with per-worker ports; watched member at independent render FPS; launch e.g. 10 workers at 10× + 1 watched at 30 FPS render, pause/resume/stop cleanly, zero orphan processes. |
| **8C-4** | **Fleet Benchmark + Per-Machine Profile** | Auto-recommend sweep + `Saved/fleet_profile.json`; benchmark on Asher's PC produces a recommendation, Fleet GUI defaults from the profile, overrides above the recommendation persist; docs synced before any Dev→main merge. |

---

## Verification Plan

### Automated Tests (CTest)
All new C++ runtime tests live under `Tests/` and register in `CMakeLists.txt` (`FRCBananaSim_Tests`), built and run via:
```bat
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```
New test suites:
1. `LockstepEndToEndTest` (`--lockstep-e2e`): Verifies one real robot-process pair (or synthetic lockstep client) at 1×/10×/20× produces identical results (determinism), and the ack-timeout failure path fails visibly instead of hanging.
2. `FleetCoordinatorTest` (`--fleet`): Tests `FleetCoordinator` Job-Object worker lifecycle (small N, synthetic workload), zero-orphan teardown on stop/crash, per-worker port allocation uniqueness, and pause/resume semantics.
3. `FleetBenchmarkTest` (`--fleet-benchmark`): Tests the auto-recommend sweep logic and `fleet_profile.json` save/load using a fast synthetic workload.
4. Existing suites stay green: `MultiRobotWorldTest` (`--multi-robot`), `SharedMemoryBridgeTest`, `SimDeviceLockstepTest`, and `FieldTest`.

### Manual Verification (User Acceptance)
1. **Lockstep & Speed (8C-1):** Run one robot code + headless sim at 20×: a 15 s auto completes in 0.75 s of wall time with the same result as the 1× run.
2. **Match Roster (8C-2):** Build a full 6-robot match from the roster panel alone (folders, stations, start poses), start it, and confirm slot 0 behavior is unchanged.
3. **Fleet GUI & Watched Member (8C-3):** From the Fleet GUI only, set worker count, speed, and environment (e.g. Field 1/2, Balls Few, Limelight Analytical), launch the fleet with one watched member rendering at a picked FPS, pause/resume/stop, and confirm no leftover processes in Task Manager and results collected in the table.
4. **Fleet Benchmark (8C-4):** Run the auto-recommend benchmark under a chosen environment, confirm the recommendation is labeled with that selection, `Saved/fleet_profile.json` persists, and the GUI defaults from it only for that same selection, then override above the recommendation (up to the 50 cap) and confirm the override persists.

### Risks / Open Questions
- **Instance ceiling is empirical.** Benchmark before trusting counts; IPC/memory may cap before CPU.
- **Robot-code launch contract:** How the Fleet GUI finds/launches a team's sim exe (path picker first; auto-detect later if needed).
- **Sweep variable format:** Optional per-worker variation via environment variable or NT value (user's choice in GUI), generic across seasons; unset = identical workers. Exact NT path/env-var name decided in the 8C-3 design.
- **Pause semantics for robot code:** Lockstep pause holds the robot clock; confirm no WPILib watchdog/DS timeout surprises at long pauses.
- **2027 timing:** Owned by recorder P1.5; 8C must not fork timing-unit handling.
