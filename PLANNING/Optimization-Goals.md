# Optimization Goals

Optimize like crazy. Right now BananaSim is too slow for Fleet to work well. Test each optimization individually with controlled A/B testing — one change at a time, measured, not guessed.

## Target Workload & Workflow
- **Primary Target:** High aggregate Fleet throughput (sim-sec/wall-sec across many parallel 1-robot headless workers), plus fast single-instance speed for interactive and full 6-robot matches.
- **Git & Benchmark Discipline:** Work on an optimization branch with **one commit per kept optimization** (revert any change that doesn't help or fails QA). Record every attempt—including reverted ones—in a persistent A/B benchmark & QA log.

## Step 0: Baseline Breakdown
- **Slice-Level Profiling** — measure a baseline headless Fleet slice breakdown (Jolt step vs. contact listener vs. 1 kHz robot pipeline vs. SHM/dispatcher vs. lockstep wait) and an interactive frame breakdown before making changes, so every A/B test targets the biggest real bottleneck first.

## Core Simulation & Physics
- **Physics Engine (~500 Balls — Build & Compare All 3 Levels)** — implement and A/B test all three tiers, plus build a **visual comparison demo** showcasing ball-to-ball contact, ball-to-field contact, ball-to-exterior robot geometry, and ball-to-interior robot geometry:
  1. **Level 1 — Pure Jolt Tuning + Lock-Free Contact Listener:** Eliminate `JoltContext` `ContactListenerImpl` lock contention (`materialMutex`, `subShapeMutex`, `compliantMutex`, `diagMutex`) and per-contact `std::string` / `std::unordered_map` material lookups, plus Jolt sleeping/broadphase/solver tuning.
  2. **Level 2 — Tiered / Hybrid Ball Simulation:** Full Jolt rigid bodies for active / near-robot / intake / shooter / flight balls, with lightweight or sleeping/pooled handling for distant/resting balls.
  3. **Level 3 — Custom Lightweight Sphere Physics Solver:** Move ~500 balls out of Jolt into a custom spatial-hash / SIMD sphere solver with analytical/queried field and robot (exterior + interior) collisions.
- **1 kHz Over-Stepping & Redundant Substep Work** — stop running 200 Hz-bound work at 1–2 kHz:
  - Gate `SwerveTerrainProbe` Jolt `CollideShape` queries and `BeamBreakComponent` raycasts to 200 Hz (when Jolt bodies actually move) instead of 1 kHz.
  - Eliminate duplicate `JointKinematicsSystem` and `UpdateNetTransforms` passes (currently running twice per 1 kHz substep).
  - Audit `CompositeMassSystem` and `attachedChassisSubShapes` (`BodyLockWrite` / `NotifyShapeChanged`) frequency.
- **ECS & Per-Tick Heap Allocations** — eliminate per-tick/per-substep allocations and hash lookups:
  - Avoid allocating `std::vector<Entity>` and hashing `std::type_index` on every `Scene::Query<Ts...>()` call (~25–30x per 1 kHz substep).
  - Reuse scratch buffers instead of allocating `std::vector` / `std::unordered_set` every tick in `ApplyInputs`, `JointKinematicsSystem`, `CompositeMassSystem`, `SwerveTerrainProbe`, `RollerContactSystem`, and `SyncManagedPieceStates`.

## Rendering & Vision
- **Renderer** — the main viewport only, nothing to do with Limelight.
  - Avoid running `RenderSystem::BuildSubmission` twice per frame, cache `glGetUniformLocation` calls, stop re-uploading unchanged lights every frame, and reuse GPU instance upload buffers.
- **Limelight Algorithms** — make camera rendering asynchronous on the main thread: submit the render to the GPU, keep running physics while it works, collect the response, submit the next GPU call. Never block the main thread waiting on the GPU. Remove redundant CPU row-flip / RGBA-to-Gray double copies in readback. Keep `FRCBananaSimHeadless` zero-OpenGL. Add three modes:
  1. **Fast (Analytical)** *(Main + Headless/Fleet)* — analytically solves the vision model with 100% precision: exact botpose/tx/ty from ground truth, no detector, no error.
  2. **Hybrid (Raycast + Analytical)** *(Main + Headless/Fleet)* — raycast each AprilTag against field elements and robots, drop occluded tags, solve analytically from the visible tags only. No render, no detector.
  3. **Vision Only** *(Main interactive only)* — real pixels, real detector, PnP, with 100% error precision: all error comes from the actual image pipeline.

## Transport, Headless & Fleet
- **Season-Code DLL Transport** — the `halsim_bananasim.dll` shared-memory path between the sim and robot code, including the lockstep handshake. Both sides are built and shipped together, so we can freely evolve the SHM protocol (`V4` -> `V5`):
  - Replace spin-yield (`std::this_thread::yield()`) lockstep loops in `SharedMemoryBridge` and `BananaSimHALSimExtension` with OS wait primitives (events/futexes) so idle Fleet workers stop burning CPU slices.
  - Stop `memcpy`ing the full 128-entry `CommandFrame` on every individual motor/brake `OnValueChanged` callback; batch command frames.
  - Replace per-slice `std::string` keys and `std::unordered_map` / `std::unordered_set` allocations in `ApplyFeedback` and `SimDeviceDispatcher` with indexed/integer handles.
- **Headless / Fleet Overhead** — strip non-headless waste from `FRCBananaSimHeadless` and `FleetCoordinator`:
  - Don't spawn unused `HALSimWebSocketServer` threads/sockets when SharedMemory is active.
  - Keep `std::cout << std::unitbuf` (required for Fleet coordinator pipe streaming).
  - Skip attaching visual `MeshComponent`s in headless mode, and reduce Fleet startup overhead (synchronous 60k-entry directory scan + per-worker JSON/shape re-parsing).
- **Multithreading for a Single Instance** — parallelize one sim instance while keeping lockstep deterministic (including unlocking multithreaded Jolt once contact listener locks are resolved).
- **Fleet Threading Strategies** — test different ways to run multithreading across the Fleet and deliver measured guidance.

## Build & Compiler Configuration
- **Release & Headless Build Flags** — rebuild `Jolt.lib` in clean Release mode (stripping `JPH_PROFILE_ENABLED`, `JPH_DEBUG_RENDERER`, `JPH_FLOATING_POINT_EXCEPTIONS_ENABLED`, and `JPH_OBJECT_STREAM` from Release/Headless builds), target **AVX2** as the minimum CPU requirement, and A/B test LTCG (`/GL`) and removing the global `/d2:-ssa-patterns-vect-` flag.

## QA — Nothing Breaks
Every optimization must prove it didn't break anything before it counts:
- **Test suite green** before and after; a failing or flaky test stops the optimization until understood.
- **Repeatable determinism** — each optimized build must be bit-for-bit repeatable with itself (same seed + same inputs = identical results at 1×/10×/20×, in Main and Fleet).
- **Physics behavior verified within tolerances** — robot driving, ball/intake/shooter interaction, scoring, and match flow verified against baseline tolerances (not just faster).
- **Vision accuracy verified per mode** — Fast (exact ground truth), Hybrid (occlusion/visibility), Vision Only (error distribution).
- **Fleet end-to-end** — workers start, run, pause/resume/stop, no orphan processes, results recorded.
- **Measured A/B log** — before/after numbers recorded for every change, including ones that didn't help.
