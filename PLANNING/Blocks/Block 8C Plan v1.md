# FRC Simulation — Block 8C Implementation Plan v2 (Lockstep, Fleet GUI App, Benchmark, Roster)

> **Rewritten 2026-12-20** after audit of Dev `5dc1637` and Asher's decisions below. The original v1 plan covered all six Block 8 pillars; pillars 1–4 (season packs/FieldBuilder, scoring/PieceManager, Practice/Match, 6-robot engine) are **done** (Blocks 8A/8B + later work), so this plan covers **Component 5 only**: lockstep drive, headless speed control, Fleet, benchmark, and the match roster UI.
>
> **Engineering standard:** no duct tape, no hardcoding to one robot/season/game. Never edit sidecar files or `field.json` (read-only; Asher alone touches those). One fix = one batched GitHub push. Docs updated before any Dev→main merge.

---

## Locked decisions (Asher, 2026-12-20)

| # | Decision |
|---|---|
| Q1 | **Fleet is its own GUI app, 100%** — not a panel in Main. Like MatchRecorder: separate executable, CMake-only target, never added to the VS Main project. |
| Q2 | **Worker cap is 50.** The auto-benchmark *recommends* a count (expected ~10 on Asher's PC); the recommendation never forbids going higher. |
| Q3 | **Max sim speed 20×** (not the old plan's 30×). Speed range 1×–20×. |
| Q4 | **Lockstep wiring first.** Nothing else in 8C matters until lockstep is actually driven end-to-end. |
| Q5 | **Fleet GUI controls the fleet:** worker count, sim speed, Start / Pause / Resume / Stop, per-worker status, results table. Asher never opens instances by hand. |
| Q6 | **Watched worker:** pick any one fleet member to render live. Render FPS is independent of sim speed (e.g. 30 FPS render at 20× sim = one rendered frame per ~0.67 s of sim time). The watched worker runs identical physics/lockstep as headless workers; it just also draws. |
| Q7 | **Environment picker** per fleet run, to save compute: full field / half field, ball count (none / few / full), field pack choice. Same environment for all workers in a run (per-worker variation only if a later need appears). |
| Q8 | **Analytical vision stays as-is:** fail-closed, opt-in only (`--allow-analytical-vision-headless`), for fleet/headless where rendering N cameras is impossible. Pixel vision (Block 11) remains the real path in Main and is off in fleet. |
| Q9 | **Recorder off by default in fleet runs.** Distinct NT4 port per worker regardless. |
| Q10 | **Roster UI is separate from Fleet:** Main slots 1–6 for 6-robot matches. |
| Q11 | **2027 timing belongs to recorder P1.5**, not 8C. 8C consumes whatever P1.5 establishes; do not duplicate. |

---

## Current state (audit, Dev `5dc1637`, 2026-12-20)

### Already done (old plan assumed not)
- **Protocol v4 + lockstep primitives:** `SharedMemoryProtocol.h` is v4; `simStepRequestSeq`/`clientStepAckSeq` handshake exists; `halsim_bananasim` reads `BANANASIM_SHM_NAME` + `BANANASIM_LOCKSTEP=1`, calls `HALSIM_PauseTiming`, runs a `LockstepLoop` thread doing `StepTiming` + ack. Timing-unit abstraction (`BANANASIM_STEP_UNIT`) is in.
- **Headless exe exists:** `FRCBananaSimHeadless` (`HeadlessRunnerMain.cpp`, no GL/GLFW) with `--field`, `--scenario`, `--seconds`, analytical-vision opt-in. The `halsim` scenario runs live SHM+WS transports.
- **Multi-robot engine (8B):** `SimulationWorld` has 6 slots, per-slot SHM name (`_slot<N>`) and WS port (3300+N), `MultiRobotWorldTest` in tree.
- **P2 runtime/render split:** `FRCBananaRuntime` + `FRCBananaRender` static libs — headless linking is already clean.
- **Analytical vision fail-closed:** Block 10 solver in `VisionSystem`, disabled by default, headless opt-in flag only.

### What's left (the real 8C)
1. **Lockstep is built but never driven.** `SharedMemoryBridge::StepLockstepSync()` has zero callers. Nothing pulses step requests, so `BANANASIM_LOCKSTEP=1` robot code would pause and wait forever. Single blocking gap.
2. **No speed control.** Headless `halsim` scenario is real-time paced. No `--speed`, `--lockstep`, `--mode`, `--shm-name`, `--ws-port`, `--exit-after-sim-s`, `--pose` on either exe. Engine has no time-scale concept.
3. **No FleetCoordinator / FleetBenchmark / Fleet GUI app.** No `Source/Fleet/`, no process spawning, no Job Objects, no benchmark, no `Saved/fleet_profile.json`.
4. **No match roster UI.** Main configures slot 0 only; no add/remove robots 1–6, station picker, or spawn UI.
5. **No fleet tests.** `SimDeviceLockstepTest` covers plant determinism, `SharedMemoryBridgeTest` covers the ack handshake in isolation — no end-to-end lockstep-vs-robot-process test, no `FleetBenchmarkTest`.

### Stale assumptions removed from v1
- Pillars 1–4 and phases 8-P1…P4 complete; day estimates meaningless.
- Calibration no longer needs fleet (BananaSimRecorder + configurator fit does it); match recording exists (MatchRecorder). Fleet's unique value is **parallel auto-routine / behavior rollouts**.
- Limelight HTTP servers bind fixed ports (5800/5801/5807, +10/camera) and NT4 defaults 5810 — N workers collide without per-worker offsets.
- 30× speed and 50-instance expectations replaced by Q2/Q3.

---

## Architecture

Each fleet worker is a **pair of processes**: one headless BananaSim (physics only, no rendering) + one copy of the team's robot code in WPILib sim mode, talking over shared memory with `halsim_bananasim` lockstep (`PauseTiming`/`StepTiming` inside the DLL, zero robot-code changes; works for Auto/Teleop/Test identically).

```
Fleet GUI app (own exe, CMake-only)
  │  count 1–50 · speed 1×–20× · environment · Start/Pause/Resume/Stop
  │  per-worker status · results table · benchmark
  ▼
FleetCoordinator (Source/Fleet/)
  │  spawns pairs via CreateProcess + Job Object (kill-on-close, zero orphans)
  │  per worker i: unique SHM name, WS port, NT4 port, vision port offset
  │  heartbeat: simTimeS, achievedSpeedX, score, pose, cpuMsPerStep
  ├── worker 0..N-1: FRCBananaSimHeadless --lockstep --speed X  +  robot code (BANANASIM_LOCKSTEP=1)
  └── watched worker (optional, one of the N): same lockstep, plus rendering
        at user-picked render FPS, independent of sim speed
```

**Lockstep contract:** sim pauses robot-code clock, advances exactly one robot loop of sim time, steps robot clock, waits for ack + new commands, repeats. Deterministic: same inputs → identical results at 1×/10×/20×.

**Per-worker port allocation** (base + worker index, all configurable, collision-checked at launch):
- SHM: `Local\BananaSimSharedStateV4_fleet_<i>`
- HALSim WebSocket: `3400 + i`
- NT4: `5900 + i` (recorder off by default; if enabled, recordings stay per-worker)
- Limelight HTTP (only if analytical vision opted in): base `5800/5801/5807` offset per worker; pixel vision never in fleet.

**Environment picker** (applies to every worker in the run):
- Field pack (dropdown of discovered packs)
- Field extent: full / half
- Ball count: none / few / full (exact counts from pack; fewer balls = much cheaper Jolt)
- Robot folder / robot code exe, start pose/station
- What varies per run (the sweep variable) and result fields to collect (score, final pose, logged values)

---

## Phases

### 8C-1 — Lockstep drive + speed control (small; unblocks everything)
- Wire `SharedMemoryBridge::StepLockstepSync()` into the headless loop; pulse step requests, wait on ack with timeout + clear failure (never hang forever silently).
- Headless flags: `--lockstep`, `--speed <1.0..20.0>`, `--shm-name`, `--ws-port`, `--nt4-port`, `--exit-after-sim-s`, `--pose <x,y,headingDeg>`, environment flags (`--field`, `--half-field`, `--balls none|few|full`).
- Engine/headless time-scale: remove real-time pacing in lockstep/accelerated mode; achieved-speed telemetry.
- Analytical vision remains fail-closed opt-in; recorder off by default.
- DLL recopy step verified/documented (`build_dll.bat`); stale DLL fails visibly by version/heartbeat mismatch.
- **Gate:** end-to-end test, one real robot-code process at 1×/10×/20×, determinism check (identical result across speeds), clean exit.

### 8C-2 — Match roster UI in Main (medium; independent of Fleet)
- Panel for slots 1–6 on existing `ConfigureRobotSlot`: add/remove robot, robot folder picker, alliance station (Red1–3/Blue1–3), start X/Y/heading, SHM name + WS port readouts, live DS badge.
- **Gate:** 6-robot match setup from GUI alone; slot 0 behavior unchanged.

### 8C-3 — Fleet GUI app + FleetCoordinator (medium)
- New own app (CMake-only target; **not** in VS Main project): count 1–50, speed 1×–20×, environment picker, robot code/field pickers, sweep variable, Start/Pause/Resume/Stop, per-worker status table, results table.
- `Source/Fleet/FleetCoordinator.{h,cpp}`: spawn N headless+robot pairs, Job Object teardown (zero orphans on stop/crash/exit), per-worker SHM/WS/NT4/vision ports, heartbeat status without throttling workers, pause/resume/stop semantics (pause = stop pulsing lockstep; workers hold state).
- Watched worker: pick one member, render at user-picked FPS independent of sim speed; identical lockstep/physics.
- **Gate:** launch e.g. 10 workers at 10× + 1 watched at 30 FPS render, pause/resume/stop cleanly, zero orphan processes, results collected.

### 8C-4 — Benchmark + per-machine profile (small)
- One auto-recommend sweep first: fixed workload, probe counts, find throughput knee where every worker still achieves minimum acceptable speed; record curve + recommended (instances, speedX). Cap stays 50; recommendation is advice, user override always allowed.
- Persist `Saved/fleet_profile.json` (git-ignored): CPU, cores, RAM, timestamp, sweep table, recommendation, user overrides (count, speed, watched on/off, render FPS, environment).
- Add the other two v1 modes (target speed → max instances; target instances → fastest speed) only if the first proves useful.
- **Gate:** benchmark on Asher's PC produces a recommendation; fleet GUI defaults from profile, overrides persist.

---

## Verification

### Automated tests
- `LockstepEndToEndTest`: real robot-process pair (or synthetic lockstep client), 1×/10×/20× determinism, ack timeout failure path.
- `FleetCoordinatorTest`: spawn/teardown lifecycle (small N, synthetic workload), Job Object zero-orphan check, port allocation uniqueness, pause/resume.
- `FleetBenchmarkTest`: sweep logic + `fleet_profile.json` save/load with synthetic workload.
- Existing suites stay green: `MultiRobotWorldTest`, `SharedMemoryBridgeTest`, `SimDeviceLockstepTest`, FieldTest.

### Manual (Asher)
1. 8C-1: one robot code + headless at 20×, auto runs in 1/20 wall time, same result as 1×.
2. 8C-2: build a 6-robot match from the roster panel.
3. 8C-3: fleet run from GUI only — count/speed/environment, watched worker at picked render FPS, pause/resume/stop, no leftover processes in Task Manager.
4. 8C-4: run benchmark, check recommendation vs feel, override above it, confirm profile persists.

### Docs
- New Fleet guide (setup, environment picker, watched worker, benchmark, port table, recorder-off note, analytical-vision opt-in) + README section, before any Dev→main merge. Link drop-in files at point of mention; explain jargon (lockstep) at first use.

---

## Risks / open questions
- **Instance ceiling is empirical.** Benchmark before trusting counts; IPC/memory may cap before CPU.
- **Robot-code launch contract:** how the GUI finds/launches a team's sim exe (path picker first; auto-detect later if needed).
- **Sweep variable format:** what per-run variation is expressed as (env var, NT value, file) — decide in 8C-3 design, generic across seasons.
- **Pause semantics for robot code:** lockstep pause holds robot clock; confirm no WPILib watchdog/DS timeout surprises at long pauses.
- **2027 timing:** owned by P1.5; 8C must not fork timing-unit handling.
