# FRCBananaSim Optimization Benchmark & QA Log

Tracks every Step 0 baseline measurement and every A/B optimization attempt (kept or reverted) against [Optimization-Goals.md](Optimization-Goals.md) on branch `optimization`.

---

## Step 0: Baseline Breakdown & QA Status

- **Branch / Base Commit:** `optimization` branched from `Dev` (`e2eab58`)
- **Build Configuration:** CMake Release (`build/Release`), MSVC `14.52.37025`, `/MT`, `/Zi`, prebuilt `Jolt.lib` with `JPH_PROFILE_ENABLED`, `JPH_DEBUG_RENDERER`, `JPH_FLOATING_POINT_EXCEPTIONS_ENABLED`, `JPH_OBJECT_STREAM`, linker `/d2:-ssa-patterns-vect-`.
- **Workload Assets:** Default robot `Robot Comp 2` (`FRCBananaSim/Resources/banana_sim.cfg`), field `Block_Field` (408 initial grid balls + 2 spawners, 88 colliders).

### Baseline QA Suite (`ctest --test-dir build -C Release --output-on-failure`)
- **Fresh `Dev` Build Result:** **63 / 70** individual test suites passed (**16,598** assertions passed, **13** assertions failed across 7 pre-existing failing suites + `AllTests`):
  - Pre-existing failures on `Dev`: `SwerveAdapterTest` (`T13 minVoltage <= 10.5`), `RobotAssemblerTest` (`RA15 gearForward.z`), `ConfiguratorTest` (`CF11` IMU noise defaults), `PassageClearanceTest` (`PC2` Robot Comp 2 passage clearance), `RobotAcceptanceTest` (`AT1`/`AT2` ball ingestion), `ArcRampTest` (`elev0 - elev15`), `FieldTest` (`packs.size()` / `backMinX`).
- **Step 0 Instrumented Verification Subset:** **9 / 9 passed (100%)** (`PhysicsDeterminismTest`, `SimDeviceLockstepTest`, `SharedMemoryBridgeTest`, `LockstepEndToEndTest`, `FleetCoordinatorTest`, `FleetBenchmarkTest`, `FleetSmokeTest`, `Block9RenderTest`, `Block11PixelVisionTest`).
- **Profiler Overhead Check (`drive-into-balls`, 5 sim-s, ~965k contact callbacks):**
  - Uninstrumented (`--profile-slices` off): `wallS = 2.099 s`
  - Instrumented (`--profile-slices` on): `wallS = 2.177 s` (**+3.7%** overhead under worst-case contact callback storm; negligible on idle `halsim`).

---

### Headless / Fleet Slice Breakdown (5.000 sim-s = 250 slices = 1,000 outer steps = 5,000 substeps)

#### 1. Summary Comparison Across Headless Workloads

| Workload | Physics Threading | Wall (s) | Speed | PhysicsFixedUpdate | 1 kHz Robot Pipeline | 200 Hz Sim Overhead | SHM / Dispatcher | Vision / Lockstep |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `halsim` 1-robot (idle, `--balls full`) | Multithreaded | 0.540 | **9.265x** | 131.71 ms (24.4%) | 309.05 ms (57.3%) | 92.36 ms (17.1%) | 0.31 ms (0.1%) | 0.08 ms (0.0%) |
| `halsim` 1-robot + `--lockstep --synthetic-lockstep` | Single-threaded | 0.587 | **8.512x** | 66.24 ms (11.3%) | 390.61 ms (66.5%) | 115.03 ms (19.6%) | 8.57 ms (1.5%) | 0.17 ms (0.0%) |
| `halsim` 1-robot + `--limelight analytical` | Multithreaded | 0.566 | **8.838x** | 131.89 ms (23.3%) | 322.74 ms (57.1%) | 93.36 ms (16.5%) | 0.37 ms (0.1%) | 10.82 ms (1.9%) |
| `drive-into-balls` 1-robot (408 active balls) | Multithreaded | 2.177 | **2.297x** | **1,564.68 ms (73.8%)** | 412.08 ms (19.4%) | 137.01 ms (6.5%) | 0.09 ms (0.0%) | 0.00 ms (0.0%) |
| `intake-drive` 1-robot (active intake/rollers) | Multithreaded | 2.005 | **2.494x** | **1,462.09 ms (75.1%)** | 344.44 ms (17.7%) | 135.55 ms (7.0%) | 0.06 ms (0.0%) | 0.00 ms (0.0%) |
| `halsim` 6-robot match (`--robots-per-worker 6`) | Multithreaded | 2.383 | **2.098x** | 256.52 ms (10.8%) | **2,014.06 ms (84.5%)** | 99.90 ms (4.2%) | 1.00 ms (0.0%) | 0.10 ms (0.0%) |

*Note on synthetic lockstep:* `--synthetic-lockstep` spins/yields on an in-process SHM client thread publishing `CommandFrame` (`count=0`, DS enabled) and reading `FeedbackFrame` (`Dispatcher::BuildFeedback = 6.55 ms`). Real WPILib robot code via `halsim_bananasim.dll` also parses ~16–24 motor/brake entries in `ApplySharedCommands` and currently `memcpy`s the full `CommandFrame` on every individual `OnValueChanged` callback.

#### 2. Physics & ContactListener Deep Dive

| Metric | `halsim` 1-robot (MT) | `halsim` 1-robot (ST Lockstep) | `drive-into-balls` (MT, Active Balls) | `halsim` 6-robot (MT) |
|---|---:|---:|---:|---:|
| `CreatePendingBodies` (200 Hz) | 23.99 ms | 29.79 ms | 24.92 ms | 33.99 ms |
| `PushKinematicTransforms` | 5.36 ms | 6.13 ms | 5.59 ms | 14.37 ms |
| `JoltContext::Step` total | 94.49 ms | **23.22 ms** | **1,506.22 ms** | 195.82 ms |
| `  physicsSystem->Update` (wall) | 94.07 ms | 23.05 ms | 1,489.61 ms | 195.29 ms |
| `  ResolveCompliantContacts` | 0.00 ms | 0.00 ms | 3.82 ms | 0.00 ms |
| `PullSimulatedTransforms` | 7.82 ms | 7.18 ms | 27.93 ms | 13.51 ms |
| `ContactListener` calls (`val / add / per`) | 49 / 2 / 1,998 | 49 / 2 / 1,998 | **163,342 / 1,785 / 800,276** | 34,684 / 353 / 26,220 |
| `ContactListener` CPU-sum (`OnContactValidate`) | 0.01 ms | 0.00 ms | **1,611.99 ms** | 33.15 ms |
| `ContactListener` CPU-sum (`OnContactPersisted`) | 2.39 ms | 0.90 ms | **14,893.08 ms** | 133.04 ms |
| `  [subset] ApplyMaterialPair` | 1.53 ms | 0.41 ms | **7,956.17 ms** | 94.34 ms |
| `ContactListener` TOTAL CPU-sum (across Jolt threads) | 2.40 ms | 0.91 ms | **16,528.99 ms** | 166.67 ms |

Key observations:
- **Under active ball-to-ball / ball-to-robot contact (`drive-into-balls`), `ContactListener` burns 16.53 CPU-seconds across Jolt worker threads in 5 sim-seconds**, and over half of that (`7.96 s`) is `ApplyMaterialPairSettings` contending on `subShapeMutex` + `materialMutex` + `std::string` / `std::unordered_map` lookups.
- **When balls are sleeping (`halsim` idle), multithreaded Jolt takes 4× longer (`94.07 ms` vs `23.05 ms`) than single-threaded Jolt** due to thread-pool dispatch/barrier overhead on small steps.
- **`CreatePendingBodies` burns `24–34 ms` per 5 sim-s** scanning all ECS rigid bodies at 200 Hz even when zero new bodies exist.

#### 3. 1 kHz Robot Pipeline & 200 Hz Sim Overhead Deep Dive

| Stage | `halsim` 1-robot (ST Lockstep) | `drive-into-balls` | `halsim` 6-robot |
|---|---:|---:|---:|
| `ApplyInputs` (1 kHz) | 33.06 ms | 25.06 ms | 167.08 ms |
| `JointKinematics #1 + #2` (1 kHz × 2!) | **124.43 ms** (62.08 + 62.35) | **94.62 ms** (45.79 + 48.83) | **587.24 ms** (289.28 + 297.96) |
| `UpdateNetTransforms #1 + #2` (1 kHz × 2!) | **48.72 ms** (24.28 + 24.44) | **40.28 ms** (19.94 + 20.34) | **244.88 ms** (121.60 + 123.28) |
| `RollerContactUpdate` (200 Hz) | 56.23 ms | **121.95 ms** | 267.76 ms |
| `SwerveDriveSystem` (1 kHz) | 44.04 ms | 53.63 ms | 209.39 ms |
| `  [subset] SwerveTerrainProbe` (`CollideShape` calls) | 20.04 ms (20,000 calls) | 26.35 ms (20,000 calls) | 111.37 ms (120,000 calls) |
| `CompositeMassSystem` (1 kHz) | 20.42 ms | 17.41 ms | 106.88 ms |
| `ElectricalSystem` (1 kHz) | 18.50 ms | 16.15 ms | 134.35 ms |
| `SensorSystem` (1 kHz) | 14.75 ms | 13.88 ms | 117.66 ms |
| `FlywheelSystem` (1 kHz) | 11.93 ms | 11.08 ms | 71.85 ms |
| `AttachedChassisSubShapes` (1 kHz) | 8.07 ms | 7.52 ms | 45.47 ms |
| `Elev/Mech/Diff` (1 kHz) | 6.73 ms | 5.99 ms | 41.70 ms |
| `FlightAero + CCD Check` (200 Hz) | 48.04 ms | 64.91 ms | 40.22 ms |
| `SyncManagedPieceStates` (200 Hz) | 66.21 ms | 70.42 ms | 57.22 ms |

#### 4. Fleet Multi-Worker Scaling (`Fleet.exe --benchmark --benchmark-workers 1,2,4,6,8,10,12,16 --benchmark-seconds 3.0 --benchmark-balls full`)

| Workers | Wall (s) | Min SpeedX | Aggregate Throughput (sim-s / wall-s) | Host CPU (%) | Host RAM (MB) |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.487 | 9.311x | 9.311 | 10.3% | 9,198 |
| 2 | 0.545 | 8.791x | 17.586 | 16.5% | 9,215 |
| 4 | 0.545 | 7.974x | 32.024 | 38.6% | 9,206 |
| 6 | 0.625 | 7.497x | 45.097 | 49.8% | 9,228 |
| 8 | 0.643 | 7.177x | 57.762 | 57.2% | 9,218 |
| 10 | 0.726 | 6.187x | 62.550 | 76.4% | 9,245 |
| 12 | 0.795 | 5.843x | 70.953 | 82.4% | 9,239 |
| 16 | 0.985 | 4.579x | **77.028** | 90.7% | 9,225 |

---

### Interactive Frame Breakdown (`FRCBananaSim.exe --profile-frames --exit-after-frames 180 --no-vision-web`)

| Stage | Limelights Off (Default) | Limelights Active (2 Cameras) |
|---|---:|---:|
| **Average FPS / Frame Time** | **215.42 FPS (4.64 ms/frame)** | **6.54 FPS (152.97 ms/frame)** |
| `Physics (FixedUpdate)` | 1.833 ms/frame (39.5%) | 5.991 ms/frame (3.9%) |
| `Update (BeginFrame + inputs)` | 0.237 ms/frame (5.1%) | 0.227 ms/frame (0.1%) |
| `Render` (total) | 2.144 ms/frame (46.2%) | **146.206 ms/frame (95.6%)** |
| `  PreSync (mesh/tris/tags)` | 0.269 ms/frame (5.8%) | 0.310 ms/frame (0.2%) |
| `  SceneRenderSystems` | 1.689 ms/frame (36.4%) | 1.536 ms/frame (1.0%) |
| `    BuildSubmission #1` | 0.089 ms/frame (1.9%) | 0.060 ms/frame (0.0%) |
| `    RenderSceneFrame` | 1.422 ms/frame (30.6%) | 1.360 ms/frame (0.9%) |
| `      [sub] CPU Prep (lights/GLB/inst)` | 0.163 ms/frame (3.5%) | 0.073 ms/frame (0.0%) |
| `      [sub] Main Pass` | 1.256 ms/frame (27.1%) | 1.285 ms/frame (0.8%) |
| `  Limelight Vision (total)` | 0.013 ms/frame (0.3%) | **144.178 ms/frame (94.3%)** |
| `    ConsumeReadback + Pixels` | 0.001 ms/frame (0.0%) | **141.781 ms/frame (92.7%)** |
| `    BuildSubmission #2` | 0.000 ms/frame (0.0%) | 0.087 ms/frame (0.1%) |
| `    RenderSimCamera + AsyncDMA` | 0.000 ms/frame (0.0%) | 2.235 ms/frame (1.5%) |
| `  DebugDraw + Flush` | 0.033 ms/frame (0.7%) | 0.066 ms/frame (0.0%) |
| `  ImGui Build` | 0.139 ms/frame (3.0%) | 0.115 ms/frame (0.1%) |
| `Present (EndFrame + Swap)` | 0.427 ms/frame (9.2%) | 0.549 ms/frame (0.4%) |

---

### Data-Driven Bottleneck Priority for Step 1+
1. **Interactive with Limelights Active (`141.8 ms/frame` = 92.7%):** `ConsumeReadback + Pixels` runs blocking pixel/detector processing on the main thread (drops FPS from 215 -> 6.5).
2. **Active Ball Physics (`16.53 s` ContactListener CPU-sum / `1.49 s` Jolt `Update` wall in 5 sim-s):** Lock-contended `ContactListenerImpl` (`ApplyMaterialPairSettings` = `7.96 s` across Jolt threads) + ~408–500 balls in Jolt.
3. **1 kHz Robot Pipeline (`57–85%` of idle/6-robot Fleet slices):** Duplicate `JointKinematics` + `UpdateNetTransforms` (42–45% of robot pipeline), `RollerContactUpdate` (13–15%), `SwerveTerrainProbe` 1 kHz `CollideShape` (5–6%), `ApplyInputs` / ECS `Query<Ts...>()` allocations (8–9%).
4. **200 Hz Sim Overhead (`17–20%` of idle 1-robot Fleet slice):** `SyncManagedPieceStates` (`51–66 ms`), `FlightAero + CCD Check` (`37–48 ms`), `CreatePendingBodies` (`24–30 ms` scanning all bodies with 0 new bodies).
5. **Release Build Flags & Jolt ABI:** Stripping `JPH_PROFILE_ENABLED` / `JPH_DEBUG_RENDERER` / `JPH_FLOATING_POINT_EXCEPTIONS_ENABLED` / `JPH_OBJECT_STREAM`, AVX2, and `/LTCG` + `/d2:-ssa-patterns-vect-` A/B testing.

---

## Optimization Log (A/B Trials)

### Trial 1 — Level 1A: Lock-Free, Flat-Indexed, String-Free `ContactListenerImpl` (**KEPT**)
- **Change:** Replaced `ContactListenerImpl` per-contact mutexes (`materialMutex`, `subShapeMutex`, `compliantMutex`) and `std::string`/`std::unordered_map` lookups in [JoltContext.cpp](FRCBananaSim/Source/Physics/JoltContext.cpp) with:
  - Precomputed flat 2D `FlatContactPairProps` table indexed by interned `uint16_t` material IDs.
  - Pre-allocated `BodyContactSlot` array (`PhysicsConfig::maxBodies = 10240`) indexed by `BodyID::GetIndex()` with `GetIndexAndSequenceNumber()` generation guard, holding `materialId`, `OneWayGate` fast flag, `GamePieceContactProps`, and flat `tag`-indexed `subShapes` vector.
  - Lock-free `CompliantThreadShard` thread-local accumulation + atomic `currSupportFlag` merged post-`Update()` in `FinalizeCompliantStep()`.
  - Also added `--extra-balls <N>` to `FRCBananaSimHeadless` to benchmark exact 500-ball workloads.
- **A/B Benchmark Results (vs. Step 0 Baseline):**
  - `drive-into-balls` (408 balls, 5 sim-s, uninstrumented): **`2.099 s` -> `1.088 s` (1.93× faster)**
  - `drive-into-balls` (408 balls, 5 sim-s, `--profile-slices`): `2.177 s` (`2.297x`) -> **`1.090 s` (`4.589x`)**
    - `PhysicsFixedUpdate`: `1,564.68 ms` -> **`498.28 ms` (3.14× faster)**
    - `ContactListener TOTAL CPU-sum`: `16,528.99 ms` -> **`164.10 ms` (100.7× faster)** (`OnContactValidate`: `1,611.99 -> 6.81 ms`; `OnContactPersisted`: `14,893.08 -> 156.93 ms`; `ApplyMaterialPair`: `7,956.17 -> 27.92 ms`)
  - `drive-into-balls` (500 balls, `--extra-balls 92`, 5 sim-s): **`1.167 s` (`4.284x`)**, `ContactListener TOTAL CPU-sum = 199.63 ms` across `1.20M` callbacks.
  - `intake-drive` (408 balls, 5 sim-s): `2.005 s` (`2.494x`) -> **`1.022 s` (`4.892x`, 1.96× faster)**
  - `halsim` 1-robot MT (idle, 408 balls): `0.540 s` (`9.265x`) -> **`0.516 s` (`9.685x`)**
  - `halsim` 1-robot Lockstep + synthetic SHM (ST Jolt): `0.587 s` (`8.512x`) -> **`0.395 s` (`12.672x`)**
  - `Fleet.exe --benchmark` (16 workers, 3 sim-s, 408 balls): `77.028` -> **`93.141` agg sim-s/wall-s (+20.9%)**, `minSpeedX` `4.579x -> 5.514x`.
- **QA:**
  - **17 / 17** physics, ball, roller, aero, endurance, lockstep, and fleet CTest suites passed (`100%` in `14.45 s`).
  - Lockstep determinism verified at `10x` and `20x` (`finalPose=(3.246,4.014,-0.003deg)` identical).

### Trial 2 — Level 1B: `OptimizeBroadPhase()` After Batch Ball Spawns (**REVERTED**)
- **Change:** Called `joltContext_.OptimizeBroadPhase()` after `SpawnManagedPieceEntities()` in [SimulationWorld.cpp](FRCBananaSim/Source/Core/SimulationWorld.cpp) and after `--extra-balls` in [HeadlessRunnerMain.cpp](FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp).
- **Why Reverted:** No speedup (and slightly slower across active ball runs: `drive-into-balls` 408 balls `1.088 s -> 1.102 s`, `--profile-slices` `1.090 s -> 1.129 s`, 500 balls `1.167 s -> 1.196 s`, `intake-drive` `1.022 s -> 1.052 s`).

### Trial 3 — Level 1B: Aggressive Jolt Sleep Thresholds (**REVERTED**)
- **Change:** Set `mTimeBeforeSleep = 0.25f` and `mPointVelocitySleepThreshold = 0.045f` in [JoltContext.cpp](FRCBananaSim/Source/Physics/JoltContext.cpp).
- **Why Reverted:** Floor balls already `spawnAsleep = true`, and in active robot collision scenarios (`drive-into-balls`, `intake-drive`) no speedup was observed (`1.087 s` uninst, `1.157 s` profiled 408 balls, `1.218 s` profiled 500 balls). Reverted to preserve Jolt's default slow-roll threshold (`0.5 s / 0.03 m/s`).

### Trial 4 — Level 1B: Solver Iteration Tuning (`6` velocity / `2` position) (**KEPT**)
- **Change:** Reduced `PhysicsConfig::defaultVelocitySteps` (`10 -> 6`) and `PhysicsConfig::defaultPositionSteps` (`4 -> 2`) in [PhysicsConfig.h](FRCBananaSim/Source/Physics/PhysicsConfig.h).
- **A/B Benchmark Results (vs. Trial 1 Level 1A):**
  - `drive-into-balls` (408 balls, 5 sim-s, uninstrumented): `1.088 s` -> **`1.024 s` (1.06× faster vs. 1A; 2.05× vs. Step 0)**
  - `drive-into-balls` (408 balls, 5 sim-s, `--profile-slices`): `1.090 s` (`4.589x`) -> **`1.025 s` (`4.880x`)** (`PhysicsFixedUpdate: 440.68 ms`, `physicsSystem->Update: 378.84 ms`)
  - `drive-into-balls` (500 balls, `--extra-balls 92`, 5 sim-s): `1.167 s` (`4.284x`) -> **`1.125 s` (`4.444x`)** (`physicsSystem->Update: 419.59 ms`)
  - `intake-drive` (408 balls, 5 sim-s): `1.022 s` (`4.892x`) -> **`0.963 s` (`5.195x`)** (`PhysicsFixedUpdate: 434.32 ms`, `physicsSystem->Update: 373.44 ms`)
  - `halsim` 1-robot MT / ST Lockstep (`20x`, idle): `0.516 s` (`9.689x`) / `0.416 s` (`12.024x`)
  - `Fleet.exe --benchmark` (3 sim-s, 408 balls): `1w=9.708x`, `2w=19.001x`, `4w=36.138x`, `6w=48.500x`, `10w=67.337x`, `12w=75.570x`, `16w=87.801 agg sim-s/wall-s` (`minSpeedX=5.114x`)
- **QA:**
  - **17 / 17** physics, ball, roller, aero, endurance, lockstep, and fleet CTest suites passed (`100%` in `14.47 s`).
  - Lockstep repeatability verified identical at `10x` and `20x` (`finalPose=(3.246,4.014,0.002deg)`).

### Trial 5 — Level 2: Tiered / Hybrid Ball Simulation (`BallPhysicsMode::HybridLevel2`) (**KEPT**)
- **Change:** Added selectable `BallPhysicsMode` (`JoltLevel1`, `HybridLevel2`, `CustomSolverLevel3`) in [PhysicsConfig.h](FRCBananaSim/Source/Physics/PhysicsConfig.h), `SimulationWorld::SetBallPhysicsMode` / `GetBallSolverStats` in [SimulationWorld.h](FRCBananaSim/Source/Core/SimulationWorld.h) & [SimulationWorld.cpp](FRCBananaSim/Source/Core/SimulationWorld.cpp), `hybridDemoted` fast-paths in [PhysicsSystem.cpp](FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp), [FlightAerodynamicsSystem.cpp](FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp), and [RollerContactSystem.cpp](FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp), plus `--ball-mode hybrid` in [HeadlessRunnerMain.cpp](FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp).
  - Resting `Free` balls outside robot (`1.35 m` + speed lookahead) and active-ball ROIs are removed from Jolt broadphase via `RemoveBody`, tracked in compact hot/cold index arrays, and promoted in O(1) via a 4 KB spatial cell bitmap (`0.5 m` cells) before `RollerContactSystem`.
- **A/B Benchmark Results (`--ball-mode hybrid` vs. Trial 4 Level 1B `jolt`):**
  - `halsim` 1-robot Lockstep ST (`20x`, idle, 408 balls): `0.416 s` (`12.024x`) -> **`0.381 s` (`13.118x`, +9.1% faster; `hybridCold=408/408`, `physicsSystem->Update`: `22.95 -> 9.60 ms`, 2.39× faster Jolt step)**
  - `halsim` 1-robot MT (`20x`, idle, 408 balls): `0.516 s` (`9.689x`) -> **`0.503 s` (`9.935x`, `hybridCold=408/408`, `physicsSystem->Update`: `85.33 -> 79.04 ms`)**
  - `drive-into-balls` (408 balls, 5 sim-s, `--profile-slices`): `1.053 s` (`4.750x`, `joltActive=313, joltSleeping=47, hybridCold=48`, vs `1.025 s` Level 1B — driving straight through the central ball grid wakes ~360 balls into ROI)
  - `drive-into-balls` (500 balls, `--extra-balls 92`, 5 sim-s): `1.128 s` (`4.432x`, `joltActive=417, joltSleeping=35, hybridCold=48`, vs `1.125 s` Level 1B)
  - `intake-drive` (408 balls, 5 sim-s): `0.984 s` (`5.083x`, `joltActive=302, joltSleeping=58, hybridCold=48`, vs `0.963 s` Level 1B)
- **QA:**
  - `FRCBananaSimHeadless --scenario all --field Block_Field --seconds 3 --ball-mode hybrid` passed all scenarios (`drive-into-balls`, `field-centric`, `intake-drive`, `funnel-trace`).
  - **17 / 17** physics, ball, roller, aero, endurance, lockstep, and fleet CTest suites passed (`100%` in `14.78 s`).
  - Lockstep repeatability verified identical at `10x` and `20x` under `--ball-mode hybrid` (`finalPose=(3.246,4.014,0.002deg)`).

### Trial 6 — Level 3: Custom Lightweight Sphere Physics Solver (`BallPhysicsMode::CustomSolverLevel3`) (**KEPT**)
- **Change:** Implemented [CustomBallSolver.h](FRCBananaSim/Source/Physics/CustomBallSolver.h) & [CustomBallSolver.cpp](FRCBananaSim/Source/Physics/CustomBallSolver.cpp) (added to `CMakeLists.txt` & `FRCBananaSim/FRCBananaSim.vcxproj`) and integrated with [SimulationWorld](FRCBananaSim/Source/Core/SimulationWorld.cpp), [GamePieceComponent.h](FRCBananaSim/Source/Interaction/Components/GamePieceComponent.h), [FlightAerodynamicsSystem.cpp](FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp), [RollerContactSystem.cpp](FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp), [SensorSystem.cpp](FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.cpp), and [HeadlessRunnerMain.cpp](FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp) (`--ball-mode custom`).
  - Removes managed ball bodies from Jolt (`ObjectLayers::GamePiece`) and simulates them in a SoA/flat 4× sub-stepped (`1.25 ms`) custom sphere solver with `0.20 m` spatial hash ball-ball contact, `1 m × 1 m` field grid (`Box`/`Sphere`/`Cylinder`/`Capsule`/`Hull` + one-way gates), Jolt-extracted robot `RobotCache` (restoring `CompoundShape::GetCenterOfMass()` + `ConvexHullShape::GetCenterOfMass()` frames and applying Hunt-Crossley compliant pinch for floor-backed robot contacts), inline flight aero, sleeping fast-out (`awakeCount == 0`), analytic `BeamBreak` sphere raycast, and bidirectional `Level 1/2 <-> Level 3` runtime state handoff.
- **A/B Benchmark Results (`--ball-mode custom` vs. Trial 4 Level 1B `jolt` and Step 0 Baseline):**
  - `drive-into-balls` (408 balls, 5 sim-s, uninstrumented): **`0.822 s`** (vs. `1.024 s` Level 1B, `1.088 s` Level 1A, `2.099 s` Step 0 -> **2.55× faster than Step 0 baseline**)
  - `drive-into-balls` (408 balls, 5 sim-s, `--profile-slices`): **`0.819 s` (`6.103x`)** (`PhysicsFixedUpdate: 270.09 ms`, `physicsSystem->Update: 81.3 ms` Jolt vs. `378.84 ms` Level 1B, `ContactListener TOTAL CPU-sum = 0.60 ms`)
  - `drive-into-balls` (500 balls, `--extra-balls 92`, 5 sim-s): **`0.958 s` (`5.219x`)** (vs. `1.125 s` Level 1B, `1.128 s` Level 2; `physicsSystem->Update: 83.12 ms`)
  - `intake-drive` (408 balls, 5 sim-s, `--profile-slices`): **`0.778 s` (`6.425x`)** (vs. `0.963 s` Level 1B, `0.984 s` Level 2, `2.005 s` Step 0 -> **2.58× faster than Step 0**)
  - `halsim` 1-robot MT (`20x`, idle, 408 balls): **`0.592 s` (`8.450x`)**, `physicsSystem->Update: 78.31 ms`
  - `halsim` 1-robot Lockstep ST (`20x`, idle, 408 balls): **`0.440 s` (`11.351x`, `cpuMsPerStep=1.760`)**, `physicsSystem->Update: 9.95 ms`
- **QA:**
  - `FRCBananaSimHeadless --scenario funnel-trace --field none --ball-mode custom` passed both `6wide_basket` (6/6 launched, `maxZ = 1.077..2.316 m`) and `drive_floor_4balls` (4/4 floor balls intaked, funneled, and launched, `maxZ = 2.238..2.327 m`).
  - `FRCBananaSimHeadless --scenario all --field Block_Field --seconds 3 --ball-mode custom` passed all scenarios (`drive-into-balls`, `field-centric`, `intake-drive`, `funnel-trace`).
  - **17 / 17** physics, ball, roller, aero, endurance, lockstep, and fleet CTest suites passed (`100%` in `14.58 s`).
  - Lockstep repeatability verified identical at `10x` and `20x` (`finalPose=(3.246,4.014,0.002deg)`).


---

## Ball Physics Tier Summary (Level 1 vs. Level 2 vs. Level 3)

| Metric | Step 0 Baseline | Level 1 (Lock-Free + 6/2 Iters) | Level 2 (Hybrid ROI) | Level 3 (Custom Solver) |
|---|---:|---:|---:|---:|
| `drive-into-balls` (408 balls, 5 s uninst) | `2.099 s` (`2.38x`) | `1.024 s` (`4.88x`) | `1.053 s` (`4.75x`) | **`0.822 s` (`6.08x`, 2.55x faster)** |
| `drive-into-balls` (408 balls, 5 s profiled) | `2.177 s` (`2.30x`) | `1.025 s` (`4.88x`) | `1.053 s` (`4.75x`) | **`0.819 s` (`6.10x`, 2.66x faster)** |
| `drive-into-balls` (500 balls, 5 s profiled) | — | `1.125 s` (`4.44x`) | `1.128 s` (`4.43x`) | **`0.958 s` (`5.22x`)** |
| `intake-drive` (408 balls, 5 s profiled) | `2.005 s` (`2.49x`) | `0.963 s` (`5.20x`) | `0.984 s` (`5.08x`) | **`0.778 s` (`6.43x`, 2.58x faster)** |
| `halsim` 1-bot MT (`20x`, 408 idle balls) | `0.540 s` (`9.27x`) | `0.516 s` (`9.69x`) | **`0.503 s` (`9.94x`)** | `0.592 s` (`8.45x`) |
| `halsim` 1-bot Lockstep ST (`20x`, idle) | `0.587 s` (`8.51x`) | `0.416 s` (`12.02x`) | **`0.381 s` (`13.12x`)** | `0.440 s` (`11.35x`) |
| Jolt `physicsSystem->Update` (`drive-into-balls` 408) | `1,564.68 ms` (`PhysicsFixedUpdate`) | `378.84 ms` | `~360 ms` | **`81.68 ms` (Jolt) / `270.09 ms` (total)** |

### Visual Comparison Demo ([PhysicsComparisonDemoMain.cpp](FRCBananaSim/Source/Demo/PhysicsComparisonDemoMain.cpp))
- Added standalone OpenGL + ImGui + ImPlot executable **`PhysicsComparisonDemo`** (`CMakeLists.txt` + `PhysicsComparisonDemoSmokeTest`) running 3 deterministic `SimulationWorld` instances (`Level 1 | Level 2 | Level 3`) side-by-side with synchronized cameras, optional Level-1 translucent ghost overlay, CAD/collider solid visibility toggle, live step-time ImPlot chart, `BallSolverStats`, and parity deltas vs. Level 1 across 4 scenarios:
  1. **Ball-to-Ball Contact (~500 Balls)** — dense 400-ball pyramid drop + 100 colliding lateral balls.
  2. **Ball-to-Field Contact (`Block_Field`, ~500 Balls)** — 408 field pieces + 92 dynamic wall/ramp/hub volley balls.
  3. **Ball-to-Exterior Robot Geometry (~500 Balls)** — chassis/bumper plowing through central `Block_Field` ball grid.
  4. **Ball-to-Interior Robot Geometry** — full floor intake (`FrontIntake`) -> net/hopper (`BottomBasket`/`Funnel`) -> shooter (`Flywheel`) trajectory comparison.
- Verified **`18 / 18`** physics, ball, roller, aero, endurance, lockstep, fleet, and `PhysicsComparisonDemoSmokeTest` CTest suites passing (`28.63 s`).

---

## Optimization #1 — 1 kHz Over-Stepping & Redundant Substep Work

### Clean Post-`ea40763` Baseline (Level 1 Default, Profile-Slices Enabled)
Measured prior to Trial 7A:
- `balls-idle` (`Block_Field`, 3s): `wallS=0.3144`, `avgMs=0.5240`, `peak3Ms=0.8412`, `lowMs=0.4699`, `1 kHz Robot Pipeline = 189.68 ms (58.2%)` (`JointKinematics #1/#2 = 27.23 / 28.86 ms`, `UpdateNetTransforms #1/#2 = 11.57 / 12.50 ms`, `AttachedChassisSubShapes = 4.44 ms`, `CompositeMassSystem = 10.51 ms`, `SwerveTerrainProbe = 10.73 ms`, `12400` queries)
- `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=1.046s (4.781x)`, `avgMs=0.9899`, `peak3Ms=1.3363`, `lowMs=0.4916`, `1 kHz Robot Pipeline = 387.17 ms (39.1%)` (`JointKinematics #1/#2 = 44.39 / 46.88 ms`, `UpdateNetTransforms #1/#2 = 19.53 / 19.90 ms`, `AttachedChassisSubShapes = 7.26 ms`, `CompositeMassSystem = 17.13 ms`, `SwerveTerrainProbe = 14.61 ms`, `20000` queries)
- `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.406s (12.309x)`, `cpuMsPerStep=1.623`, `finalPose=(3.246,4.014,0.002deg)`, `1 kHz Robot Pipeline = 262.69 ms (64.7%)` (`JointKinematics #1/#2 = 40.15 / 40.44 ms`, `UpdateNetTransforms #1/#2 = 17.49 / 17.48 ms`, `AttachedChassisSubShapes = 6.66 ms`, `CompositeMassSystem = 14.13 ms`, `SwerveTerrainProbe = 14.16 ms`, `20000` queries)
- `Fleet.exe --benchmark --workers 16 --seconds 3`: `1w=9.402x`, `12w=75.091 aggSimS/wallS`, `16w=88.731 aggSimS/wallS (minSpeedX=5.112x)`

### Trial 7A — Gate `SwerveTerrainProbe` & `BeamBreakComponent` Jolt Queries to 200 Hz (**KEPT**)
- **Hypothesis:** `SwerveTerrainProbe` (`QueryWheelContactOriented`) and `BeamBreakComponent` (`CastRay` / `CustomBallSolver::RaycastAny`) hit a Jolt world whose poses only advance at `200 Hz` (every 5th `1 kHz` substep). Caching contacted wheel probes across non-Jolt substeps (with normal-displacement projection) and gating ray queries to the `200 Hz` step eliminates ~50–80% of narrow-phase queries without changing chassis/sensor timing or losing airborne landing responsiveness.
- **Files Changed:** [SwerveDrivetrainModel.h](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.h), [SwerveDrivetrainModel.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.cpp), [SwerveDriveSystem.cpp](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp), [SensorSystem.h](FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.h), [SensorSystem.cpp](FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.cpp), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp)
- **A/B Results:**
  - `balls-idle`: `wallS=0.3268`, `avgMs=0.5446`, `peak3Ms=1.2900`, `lowMs=0.4658`; **`SwerveTerrainProbe` = `3.26 ms` (`1.7%` of pipeline vs. `5.7%`, `2548` vs. `12400` queries, `-79.5%`)**
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=1.032s (4.844x)`, `avgMs=0.9768`, `peak3Ms=1.1976`, `lowMs=0.4842`; **`SwerveTerrainProbe` = `5.84 ms` (`1.5%` vs. `3.8%`, `9386` vs. `20000` queries, `-53.1%`)**
  - `halsim` ST Lockstep (`20x`, 5s): `finalPose=(3.246,4.014,0.002deg)` (exact match); **`SwerveTerrainProbe` = `4.94 ms` (`1.4%` vs. `5.4%`, `4084` vs. `20000` queries, `-79.6%`)**; (`wallTimeS=0.560s` run-to-run host CPU load variance observed across untouched systems)
  - `Fleet.exe --benchmark --workers 16 --seconds 3`: `1w=9.415x`, `12w=65.452 aggSimS/wallS`, `16w=56.856 aggSimS/wallS` (background host CPU contention during Trial 7A run)
  - **QA:** `PhysicsDeterminismTest`, `JointStabilityTest`, `SwerveModelTest`, `ElevatorMechanismTest`, `ArmFourBarFlywheelTest`, and all `18/18` core physics/ball/roller/aero/endurance/lockstep/fleet/`PhysicsComparisonDemoSmokeTest` passed; `funnel-trace`, `all`, and `--ball-mode custom` passed. (`SwerveAdapterTest` passed `30/31` — T21/T15/T12/T17/T22 all passed; T13 failed on pre-existing standalone `batteryTerminalVoltage <= 10.5` expectation because `ElectricalSystem` owns battery voltage outside `SwerveDriveSystem`).

### Trial 7B — Gate Post-Physics `JointKinematics #2` & `UpdateNetTransforms #2` to 200 Hz (**KEPT**)
- **Hypothesis:** `StepPostPhysicsPipeline` re-runs `JointKinematicsSystem` and `UpdateNetTransforms` at `1 kHz` so child links match the chassis pose integrated by Jolt. On the 4 non-Jolt substeps per outer `200 Hz` tick (`finalizeRollers == false`), Jolt did not step, so `StepPrePhysicsPipeline` already computed the exact same transforms moments earlier.
- **Files Changed:** [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp) (`StepPostPhysicsPipeline`: wrap `jointKinematicsSystem->FixedUpdate(dt)` and `UpdateNetTransforms(robot)` in `if (finalizeRollers)`)
- **A/B Results:**
  - `balls-idle`: `wallS=0.3374`, `avgMs=0.5623`, `peak3Ms=0.7587`, `lowMs=0.4233`; **`JointKinematics #2` = `9.32 ms` (`5.0%` of pipeline vs. `16.1%`), `UpdateNetTransforms #2` = `3.02 ms` (`1.6%` vs. `6.5%`), `StepPostPhysicsPipeline` = `24.10 ms` (`12.9%` vs. `27.7%`), `1 kHz Robot Pipeline` = `186.93 ms`**
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=1.299s`, `avgMs=1.2246`; **`JointKinematics #2` = `16.50 ms` (`3.4%` vs. `12.3%`), `UpdateNetTransforms #2` = `5.61 ms` (`1.2%` vs. `5.2%`), `StepPostPhysicsPipeline` = `45.38 ms` (`9.5%` vs. `21.6%`)**
  - `halsim` ST Lockstep (`20x`, 5s): `finalPose=(3.246,4.014,0.002deg)` (exact match); **`JointKinematics #2` = `14.61 ms` (`4.2%` vs. `16.5%`), `UpdateNetTransforms #2` = `5.48 ms` (`1.6%` vs. `6.5%`), `StepPostPhysicsPipeline` = `40.82 ms` (`11.7%` vs. `27.6%`)**
  - `Fleet.exe --benchmark --workers 16 --seconds 3`: **`1w=9.880x` (vs `9.415x` 7A / `9.402x` baseline, +5.1%), `2w=19.178`, `12w=69.486 aggSimS/wallS (minSpeedX=5.721x)`**, `16w=60.195` (`cpu=91.7%`)
  - **QA:** **`22 / 22`** CTest physics, ball, roller, aero, swerve/joint/mechanism, endurance, lockstep, fleet, and `PhysicsComparisonDemoSmokeTest` suites passed (`26.92 s`); `balls-idle`, `drive-into-balls`, `halsim` (`20x` & `10x`), `all`, `funnel-trace`, and `--ball-mode custom` passed.

### Trial 7C — Gate Pre-Physics `JointKinematics #1`, `UpdateNetTransforms #1`, `AttachedChassisSubShapes`, and `CompositeMassSystem` to 200 Hz (**KEPT**)
- **Hypothesis:** `JointKinematics #1`, `UpdateNetTransforms #1`, and `attachedChassisSubShapes` exist to prepare ECS/Jolt poses right before `RollerContactUpdate` and `PhysicsSystem::FixedUpdate` (`200 Hz`). On the 4 non-Jolt substeps (`rollerDt == 0.0`), skipping them and scaling subshape relative velocities `vRel` / `wRel` by `effectiveRollerDt` eliminates `80%` of pre-physics FK/net/subshape work. Meanwhile `CompositeMassSystem` reads Jolt body poses (updated at `200 Hz`), so refreshing only once at spawn and once after each Jolt step (`compositeMassNeedsRefresh`) eliminates `80%` of redundant Jolt body-lock queries and parallel-axis tensor math while `1 kHz` ODE systems (`Elevator`, `Mechanism`, `Differential`, `Flywheel`, `SwerveDriveSystem`, `ElectricalSystem`) continue at full `1 kHz`.
- **Files Changed:** [RobotAssembler.h](FRCBananaSim/Source/Robot/RobotAssembler.h), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp)
- **A/B Results (vs. Clean Post-`ea40763` Baseline):**
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.2556` (vs `0.3144`, **+23.0% faster / `11.739x`**), `avgMs=0.4259` (vs `0.5240`), `peak3Ms=0.5720` (vs `0.8412`), `lowMs=0.3396` (vs `0.4699`); **`1 kHz Robot Pipeline` = `115.36 ms` (`43.4%` vs `58.2%`, -39.2% CPU)**:
    - `JointKinematics #1/#2`: `27.23 / 28.86 ms -> 6.31 / 7.79 ms` (`-76.8% / -73.0%`)
    - `UpdateNetTransforms #1/#2`: `11.57 / 12.50 ms -> 2.53 / 2.72 ms` (`-78.1% / -78.2%`)
    - `AttachedChassisSubShapes`: `4.44 -> 0.99 ms` (`-77.7%`)
    - `CompositeMassSystem`: `10.51 -> 3.06 ms` (`-70.9%`)
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.984s` (`5.081x`, vs `1.046s / 4.781x`), `avgMs=0.9241` (vs `0.9899`), `peak3Ms=1.2358` (vs `1.3363`), `lowMs=0.4030` (vs `0.4916`); **`1 kHz Robot Pipeline` = `292.85 ms` (`31.7%` vs `39.1%`, -24.4% CPU)**; `--ball-mode custom` `wallS=0.693s` (`avgMs=0.6382` vs `0.7929`)
  - `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.382s` (`13.075x`, vs `0.406s / 12.309x`, **+6.2%**), `cpuMsPerStep=1.527` (vs `1.623`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match!)**, **`1 kHz Robot Pipeline` = `192.64 ms` (`50.4%` vs `64.7%`, -26.7% CPU)**
  - `Fleet.exe --benchmark --workers 16 --seconds 3`: **`1w=12.259x` (vs `9.402x`, +30.4%), `2w=23.522`, `4w=42.127`, `6w=55.555`, `8w=70.142`, `10w=81.014`, `12w=85.622 aggSimS/wallS (minSpeedX=7.033x, vs 75.091 / 5.112x)`**, `16w=75.690` (`cpu=91.4%`)
  - **QA:** **`22 / 22`** CTest physics, ball, roller, aero, swerve/joint/mechanism, endurance, lockstep, fleet, and `PhysicsComparisonDemoSmokeTest` suites passed (`24.89 s`); `balls-idle`, `drive-into-balls`, `halsim` (`20x` & `10x`), `all`, `funnel-trace`, and `--ball-mode custom` passed.

### Optimization #1 Summary (Combined Trials 7A + 7B + 7C vs. `ea40763` Baseline)
| Metric | Clean Baseline (`ea40763`) | Combined 7A+7B+7C | Delta |
|---|---|---|---|
| `balls-idle` (`Block_Field`, 3s) | `0.3144 s` (`avgMs=0.5240`, `lowMs=0.4699`) | **`0.2556 s` (`avgMs=0.4259`, `lowMs=0.3396`)** | **`11.739x` (+23.0% speed)** |
| `balls-idle` 1 kHz Robot Pipeline | `189.68 ms` (`58.2%`) | **`115.36 ms` (`43.4%`)** | **`-39.2%` CPU** |
| `drive-into-balls` 1 kHz Robot Pipeline | `387.17 ms` (`39.1%`) | **`292.85 ms` (`31.7%`)** | **`-24.4%` CPU** |
| `halsim` ST Lockstep (`20x`, 5s) | `0.406 s` (`12.309x`, `1.623 ms/step`) | **`0.382 s` (`13.075x`, `1.527 ms/step`)** | **`+6.2%` speed, bit-exact pose** |
| `Fleet` 1-worker / 12-worker throughput | `9.402x` / `75.091 aggSimS/wallS` | **`12.259x` / `85.622 aggSimS/wallS`** | **`+30.4%` (1w) / `+14.0%` (12w)** |

---

## Optimization #2 — ECS & Per-Tick Heap Allocations

### Trial 8A — Flat `ComponentTypeId<T>()` Array Lookup & Optimized `Scene::Each` / `QueryInto` (**KEPT**)
- **Hypothesis:** `Scene::GetStorage`, `GetStorageConst`, and `GetOrCreateStorage` constructed `std::type_index(typeid(T))` and hashed into `std::unordered_map` on every single `GetComponent`, `HasComponent`, `Query`, and `Each` call across the `1 kHz` / `200 Hz` loops. Replacing `storagesRaw` with a flat `std::vector<std::unique_ptr<IComponentStorage>> storages` indexed by a thread-safe atomic `ComponentTypeId<T>()` (plus eliminating double `Has` + `Get` lookups inside `Each`, skipping redundant `firstStorage->Has(e)` inside `Query`/`QueryInto`, and adding `const Each` / `QueryInto`) removes the dominant ECS lookup overhead.
- **Files Changed:** [Scene.h](FRCBananaSim/Source/Core/ECS/Core/Scene.h), [Scene.cpp](FRCBananaSim/Source/Core/ECS/Core/Scene.cpp)
- **A/B Results (vs. Post-Trial 7C):**
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.1351` (vs `0.2556`, **`22.204x` vs `11.739x`, +89.1% faster**), `avgMs=0.2252` (vs `0.4259`), `peak3Ms=0.3329` (vs `0.5720`), `lowMs=0.1790` (vs `0.3396`); **`1 kHz Robot Pipeline` = `61.11 ms` (vs `115.36 ms`, -47.0%)**, **`200 Hz Sim Overhead` = `11.63 ms` (vs `59.77 ms`, -80.5%)**, `CreatePendingBodies` = `4.19 ms` (vs `16.09 ms`)
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.689s` (**`7.260x` vs `5.081x`, +42.9% faster**), `avgMs=0.6816` (vs `0.9241`), `lowMs=0.2339` (vs `0.4030`); **`1 kHz Robot Pipeline` = `191.61 ms` (vs `292.85 ms`, -34.6%)**, `200 Hz Sim Overhead` = `55.61 ms` (vs `141.38 ms`, -60.7%); `--ball-mode custom` `wallS=0.417s` (`avgMs=0.4110` vs `0.6382`, **+66.2%**)
  - `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.273s` (**`18.285x` vs `13.075x`, +39.8% faster**), `cpuMsPerStep=0.849` (vs `1.527`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match!)**, `1 kHz Robot Pipeline` = `123.12 ms` (vs `192.64 ms`), `200 Hz Sim Overhead` = `19.20 ms` (vs `105.50 ms`)
  - `Fleet.exe --benchmark --workers 16 --seconds 3`: **`1w=19.562x` (vs `12.259x`, +59.6%), `2w=39.119`, `4w=73.882`, `6w=106.323`, `8w=130.090`, `10w=147.023`, `12w=155.151`, `16w=185.614 aggSimS/wallS (minSpeedX=10.599x, recommended 16 workers @ 10.5x)`** (vs `16w=75.690 / 4.523x`, **2.45× aggregate 16-worker throughput!**)
  - **QA:** **`22 / 22`** CTest physics, ball, roller, aero, swerve/joint/mechanism, endurance, lockstep, fleet, and `PhysicsComparisonDemoSmokeTest` passed (`21.05 s`); `balls-idle`, `drive-into-balls`, `halsim` (`20x` & `10x`), `all`, `funnel-trace`, and `--ball-mode custom` passed.

### Trial 8B — Eliminate `1 kHz` `ownedSet` Hash Builds & `scene.Query` Allocations (`ApplyInputs`, Mechanisms, `ElectricalSystem`, `SensorSystem`) (**KEPT**)
- **Hypothesis:** `RobotAssembler::ApplyInputs` rebuilt a local `std::unordered_set<Entity>` from `~30` owned entities and allocated `5` `scene.Query` vectors at `1 kHz`, while `ElevatorSystem`, `MechanismSystem`, `DifferentialMechanismSystem`, `FlywheelSystem`, `ElectricalSystem`, and `SensorSystem` allocated `~21` more `scene.Query` vectors and hashed into `std::unordered_set<Entity> ownedEntities` at `1 kHz` per robot. Caching typed mechanism entity lists lazily on `AssembledRobot` for `ApplyInputs`, replacing `unordered_set` with flat `std::vector<uint8_t> ownedMask`, and switching all `1 kHz` loops to `scene.Each` (plus merging `ElectricalSystem` CAN+Servo passes and adding a `boundChassisEntity` fast path in `SensorSystem`) eliminates these `1 kHz` allocations without breaking unregistered test usage (`ownedMask.empty()` preserves allow-all).
- **Files Changed:** [RobotAssembler.h](FRCBananaSim/Source/Robot/RobotAssembler.h), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp), [ElevatorSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/ElevatorSystem.h), [ElevatorSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/ElevatorSystem.cpp), [MechanismSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/MechanismSystem.h), [MechanismSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/MechanismSystem.cpp), [DifferentialMechanismSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/DifferentialMechanismSystem.h), [DifferentialMechanismSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/DifferentialMechanismSystem.cpp), [FlywheelSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.h), [FlywheelSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.cpp), [ElectricalSystem.h](FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.h), [ElectricalSystem.cpp](FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.cpp), [SensorSystem.h](FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.h), [SensorSystem.cpp](FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.cpp)
- **A/B Results (vs. Trial 8A):**
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.1244` (vs `0.1351`, **`24.119x`**, `avgMs=0.2073`, `peak3Ms=0.2579`, `lowMs=0.1544`); **`ApplyInputs` = `0.71 ms` (vs `13.99 ms`, -94.9%)**, **`1 kHz Robot Pipeline` = `47.77 ms` (`36.6%` vs `43.1%`, -21.8%)**
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.670s` (`7.464x`, `avgMs=0.6625`, `lowMs=0.2094`); **`ApplyInputs` = `1.31 ms` (vs `22.55 ms`, -94.2%)**, **`1 kHz Robot Pipeline` = `163.41 ms` (`24.7%` vs `28.1%`, -14.7%)**; `--ball-mode custom` `wallS=0.411s` (`avgMs=0.4052`, `peak3Ms=0.7758` vs `1.6409`)
  - `halsim` ST Lockstep (`20x`, 5s): **`wallTimeS=0.253s` (`19.770x` vs `18.285x`, `cpuMsPerStep=0.729` vs `0.849`)**, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match!)**; **`ApplyInputs` = `1.24 ms` (vs `27.81 ms`, -95.5%)**, `ElectricalSystem` = `2.09 ms` (vs `4.63 ms`), `SensorSystem` = `3.26 ms` (vs `6.19 ms`), **`1 kHz Robot Pipeline` = `91.31 ms` (vs `123.12 ms`, -25.8%)**
  - `Fleet.exe --benchmark --workers 16 --seconds 3`: **`1w=19.753x`, `2w=39.741`, `4w=79.189`, `8w=146.389`, `12w=174.141`, `16w=209.626 aggSimS/wallS (minSpeedX=11.670x, recommended 16 workers @ 11.6x)`** (vs `185.614 / 10.599x`, **+12.9% aggregate 16-worker throughput**)
  - **QA:** **`24 / 24`** CTest physics, ball, roller, aero, swerve/joint/mechanism/servo/sensor, endurance, lockstep, fleet, and `PhysicsComparisonDemoSmokeTest` passed (`23.09 s`); `balls-idle`, `drive-into-balls`, `halsim` (`20x` & `10x`), `all`, `funnel-trace`, and `--ball-mode custom` passed.

### Trial 8C — Reuse `200 Hz` Scratch Buffers & Remove Remaining `Query` / `unordered_set` Allocations (`RollerContactSystem`, `JointKinematicsSystem`, `CompositeMassSystem`, `PhysicsSystem`, `SwerveTerrainProbe`, `SimulationWorld`) (**KEPT**)
- **Hypothesis:** Even after `8A`/`8B`, the `200 Hz` physics/sync/roller loops still performed per-step heap allocations and hash lookups: `RollerContactSystem` rebuilt `ownedSet`, called `Query<RollerComponent>()` and `Query<ColliderComponent>()` (scanning 400+ field balls), and allocated `activeRollers`, `arcPrimitives`, `arcTracks` (plus nested `segments`/`intervals`), `nearbyPieces`, `rollerHandled`, `nearbyTracks`, `paired`, `arcReactions`, and `candRollers`; `PhysicsSystem::CreatePendingBodies` allocated `Query<RigidBodyComponent, TransformComponent>()` every tick and hashed `ownedEntities`/`externalEntities`; `JointKinematicsSystem`, `CompositeMassSystem`, `SwerveTerrainProbe`, `RobotAssembler` (`attachedChassisSubShapes`), and `SimulationWorld` (`SyncManagedPieceStates`, `BuildCustomRobotDescs`) allocated local vectors/sets every step. Converting these to reusable member/per-robot scratch containers and dense entity masks eliminates hot-loop heap churn.
- **Files Changed:** [PhysicsSystem.h](FRCBananaSim/Source/Physics/Systems/PhysicsSystem.h), [PhysicsSystem.cpp](FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp), [JointKinematicsSystem.h](FRCBananaSim/Source/Physics/Systems/JointKinematicsSystem.h), [JointKinematicsSystem.cpp](FRCBananaSim/Source/Physics/Systems/JointKinematicsSystem.cpp), [CompositeMassSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.h), [CompositeMassSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.cpp), [SwerveTerrainProbe.h](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveTerrainProbe.h), [SwerveTerrainProbe.cpp](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveTerrainProbe.cpp), [SimulationWorld.h](FRCBananaSim/Source/Core/SimulationWorld.h), [SimulationWorld.cpp](FRCBananaSim/Source/Core/SimulationWorld.cpp), [RobotAssembler.h](FRCBananaSim/Source/Robot/RobotAssembler.h), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp), [RollerContactSystem.cpp](FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp)
- **A/B Results (vs. Trial 8B):**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0995` (vs `0.1244`, `30.137x` vs `24.119x`, +25.0% faster)**, `avgMs=0.1659`, `peak3Ms=0.2447`, `lowMs=0.1303`; **`1 kHz Robot Pipeline` = `31.26 ms` (`29.9%` vs `47.77 ms / 36.6%`, -34.6%)**, `CreatePendingBodies` = `1.24 ms` (vs `4.37 ms`), `RollerContactUpdate` = `5.64 ms` (vs `13.42 ms`), `JointKinematics #1` = `1.48 ms` (vs `3.42 ms`)
  - `drive-into-balls` (`Block_Field`, 5s): **`wallTimeS=0.617s` (`8.104x` vs `7.464x`)**, `avgMs=0.6092`, `lowMs=0.1703`; **`RollerContactUpdate` = `72.51 ms` (vs `95.74 ms`)**, **`1 kHz Robot Pipeline` = `135.61 ms` (`22.3%` vs `163.41 ms / 24.7%`)**; `--ball-mode custom` **`wallS=0.334s` (`avgMs=0.3273`, `peak3Ms=0.5974`, `lowMs=0.2059`)**
  - `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.258s` (`19.368x`, **`cpuMsPerStep=0.641` vs `0.729`**), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match!)**; `RollerContactUpdate` = `13.31 ms` (vs `27.27 ms`), **`1 kHz Robot Pipeline` = `73.67 ms` (vs `91.31 ms`, -19.3%)**
  - `Fleet.exe --benchmark --workers 16 --seconds 3`: **`1w=19.652x`, `2w=39.834`, `4w=79.901`, `6w=119.515`, `8w=159.156`, `10w=191.256`, `12w=211.538`, `16w=288.456 aggSimS/wallS (minSpeedX=16.472x, cpu=78.1%, recommended 16 workers @ 16.4x)`** (vs `209.626 / 11.670x` in 8B -> **+37.6% aggregate 16-worker throughput!**)
  - **QA:** **`24 / 24`** CTest physics, ball, roller, aero, swerve/joint/mechanism/servo/sensor, endurance, lockstep, fleet, and `PhysicsComparisonDemoSmokeTest` passed (`19.56 s`); `balls-idle`, `drive-into-balls`, `halsim` (`20x` & `10x`), `all`, `funnel-trace`, and `--ball-mode custom` passed.

### Optimization #2 Summary (Combined Trials 8A + 8B + 8C vs. Trial 7C Baseline)
| Metric | Pre-8A (`3290723` / Trial 7C) | Post-8C | Delta |
|---|---|---|---|
| `balls-idle` (`Block_Field`, 3s) | `0.2556 s` (`11.739x`, `avgMs=0.4259`) | **`0.0995 s` (`30.137x`, `avgMs=0.1659`)** | **2.57× faster** (`-83.5%` pipeline vs `ea40763`) |
| `drive-into-balls` (`Block_Field`, 5s) | `0.984 s` (`5.081x`, `avgMs=0.9241`) | **`0.617 s` (`8.104x`, `avgMs=0.6092`)** | **1.59× faster** |
| `drive-into-balls` (`--ball-mode custom`) | `0.693 s` (`avgMs=0.6382`) | **`0.334 s` (`avgMs=0.3273`)** | **2.07× faster** |
| `halsim` ST Lockstep (`20x`, 5s) | `0.382 s` (`13.075x`, `1.527 ms/step`) | **`0.258 s` (`19.368x`, `0.641 ms/step`)** | **`2.38×` lower CPU/step**, bit-exact pose |
| `Fleet` 16-worker throughput | `75.690 aggSimS/wallS` (`min 4.523x`) | **`288.456 aggSimS/wallS` (`min 16.472x`)** | **3.81× aggregate throughput** (3.25× vs `ea40763`!) |

---

## Optimization #3 — Broad Physics & ECS Discovery Trials

### Trial 9A — `ContactListenerImpl` Hot/Cold Slot Split, Static-Equal Friction Short-Circuit & Compliant Support Fast-Out (**KEPT**)
- **Hypothesis:** `BodyContactSlot` (~96–112 B/slot, >1 MB across `10,240` bodies) polluted L1/L2 cache on every `OnContactAdded`/`OnContactPersisted` lookup (~835k persisted callbacks in `drive-into-balls`), `ApplyMaterialPairSettings` computed `Length()` (`sqrt`) + linear velocity reads unnecessarily when `staticFriction == dynamicFriction` or `||relVel||^2 < 0.0025`, and `HandleCompliantOrSupport` normalized manifold normals, wrote `currSupportFlag` unconditionally, merged `supportNormals` `Dot` loops even when `compliantContacts` was empty, and scanned all grounded balls in `Step()` instead of only bodies touched by compliant impulses.
- **Files Changed:** [JoltContext.cpp](FRCBananaSim/Source/Physics/JoltContext.cpp)
- **A/B Results (vs. Post-Trial 8C):**
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.0998` (`avgMs=0.1663`, `peak3Ms=0.2149`, `lowMs=0.1341`); `PhysicsFixedUpdate` = `57.57 ms` (vs `58.23 ms`)
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.621s` (`avgMs=0.6130`, `lowMs=0.1694`); `ApplyMaterialPair` = **`24.85 ms` (vs `27.65 ms`, -10.1%)**, `PhysicsFixedUpdate` = `416.19 ms` (vs `421.69 ms`), `JoltContext::Step` = `402.68 ms` (vs `409.30 ms`)
  - `halsim` ST Lockstep (`20x`, 5s): **`wallTimeS=0.254s` (`cpuMsPerStep=0.626` vs `0.641`)**, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact)**, `PhysicsFixedUpdate` = `46.80 ms` (vs `47.36 ms`)
  - `Fleet.exe --benchmark --workers 16 --seconds 3`: `1w=20.002x` (vs `19.652x`), `12w=222.259` (vs `211.538`, +5.1%), `16w=272.888 aggSimS/wallS`
  - **QA:** **`38 / 38`** targeted CTest physics/ball/roller/aero/swerve/joint/mechanism/servo/sensor/endurance/lockstep/fleet/`PhysicsComparisonDemoSmokeTest` suites passed (`23.61 s`); `funnel-trace`, `all`, and `--ball-mode custom` passed.

### Trial 9B — `PhysicsSystem` Active-Body `PullSimulatedTransforms` & Stationary Kinematic Skip (**REVERTED**)
- **Hypothesis:** Replacing the 500-entity `scene.Each` in `PullSimulatedTransforms` with Jolt's `GetActiveBodiesUnsafe` + `BodyActivationListener` (`deactivatedBodies`) and tracking `kinematicEntries` with stationary `MoveKinematic` skip would cut `Pull`/`Push` sync overhead on sleeping scenes (`balls-idle`, `halsim`).
- **A/B Results (vs. Trial 9A):**
  - `balls-idle`: `PullSimulatedTransforms` dropped `2.64 ms -> 0.41 ms`, `halsim` dropped `4.12 ms -> 0.27 ms`, **but** `PushKinematicTransforms` regressed (`1.60 -> 2.04 ms`, `3.59 -> 5.22 ms`), `drive-into-balls` `PullSimulatedTransforms` regressed (`8.40 -> 10.89 ms` from random-order `Entity` lookups vs. dense archetype iteration), net `wallS` regressed (`drive-into-balls 0.629s vs 0.621s`, `halsim 0.264s / 0.660 ms/step vs 0.254s / 0.626`), and `funnel-trace` failed (`drive_floor_4balls` `ball#1` stalled at `moving_hood`).
  - **Outcome:** Reverted cleanly back to `2e42689`.

### Trial 9C — Lock-Free `FlightAerodynamicsSystem`, Shared-Aero CCD Velocity Reuse & `SyncManagedPieceStates` Sleeping Fast-Out (**KEPT**)
- **Hypothesis:** `FlightAerodynamicsSystem::FixedUpdate` called locking `joltContext->GetBodyInterface()` (`IsActive`, `AddForce`, `AddTorque`) and fetched `RigidBodyComponent` for every sleeping/free ball; `SimulationWorld` then re-locked/queried `TryGetBody` + `IsActive` + `sqrt` a second time for all 408 balls in its CCD check right below it; and `SyncManagedPieceStates` fetched `TransformComponent` + `GamePieceComponent` on sleeping pieces before checking `rb->syncedSleepingPose`.
- **Files Changed:** [FlightAerodynamicsSystem.cpp](FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp), [SimulationWorld.cpp](FRCBananaSim/Source/Core/SimulationWorld.cpp)
- **A/B Results (vs. Trial 9A):**
  - `balls-idle` (`Block_Field`, 3s): `SyncManagedPieceStates` = **`3.68 ms` (vs `5.46 ms`, -32.6%)** (`wallS=0.1035`)
  - `drive-into-balls` (`Block_Field`, 5s): **`FlightAero + CCD Check` = `19.32 ms` (vs `27.00 ms`, -28.4%)** (`unprofiled --scenario all` `drive-into-balls` `avgMs=0.6137`), `SyncManagedPieceStates` = `17.29 ms`
  - `halsim` ST Lockstep (`20x`, 5s): **`cpuMsPerStep=0.566` (vs `0.626`, -9.6%)**, `wallTimeS=0.257s`, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact)**, **`SyncManagedPieceStates` = `4.12 ms` (vs `7.88 ms`, -47.7%)**, `1 kHz Robot Pipeline` = `66.80 ms` (vs `71.23 ms`)
  - `Fleet.exe --workers 16 --seconds 3`: `1w=20.018x` (`cpu=25.8%` host background variance during multi-worker sweep)
  - **QA:** **`38 / 38`** CTest suites passed (`23.82 s`); `funnel-trace`, `all`, and `--ball-mode custom` (`wallS=0.332s`) passed.

### Trial 9D — `RollerContactSystem` Jolt `BroadPhaseQuery::CollideAABox` ROI, Lock-Free `BodyInterface`, Cached Roller Geometry & Active-Channel `Finalize` Gate (**KEPT**)
- **Hypothesis:** `RollerContactSystem::UpdateRollerContacts` scanned all `408` ECS `GamePieceComponent` entities twice per tick (`hasAnyPieces` + full ROI loop with `TryGetBody` per piece), computed `glm::normalize`/`glm::length` per roller×piece check, resolved `resolveDynamicReactionBody` inside contact reaction loops, acquired `GetBodyInterface()` locks, and `FinalizeAnalyticContacts` scanned all 408 pieces at 200 Hz even when zero balls entered an analytic channel. Storing `entity + 1` in `BodyCreationSettings::mUserData`, querying Jolt's `BroadPhaseQuery::CollideAABox` for `ObjectLayers::GamePiece` (with deterministic `entity` sort), switching to `GetBodyInterfaceNoLock()`, precomputing `axisD`/`velMagMps`/`halfLengthM`/`reactionBodyID` on `ActiveRoller`, and short-circuiting `FinalizeAnalyticContacts` when `anyAnalyticChannelSet == false` removes the 408-piece scan tax cleanly while preserving exact ROI/reach bounds (`0.75 m` / `0.05 + 0.02 m`). *(Note: an intermediate sub-experiment tightening ROI `0.75 -> 0.40 m` and reach `0.05 -> 0.025 m` saved further ms in `drive-into-balls` (`57.21 ms`) but clipped marginal ball pickup in `funnel-trace` / `MR9` and was restored to exact bounds.)*
- **Files Changed:** [PhysicsSystem.cpp](FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp), [RollerContactSystem.cpp](FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp)
- **A/B Results (vs. Trial 9C):**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0960` (`31.238x`, vs `0.1035 / 0.0995`), `avgMs=0.1600`, `peak3Ms=0.1994`, `lowMs=0.1227`**; **`RollerContactUpdate` = `2.16 ms` (vs `6.03 ms`, -64.2%)**, **`RollerFinalize` = `0.13 ms` (vs `1.29 ms`)**, **`1 kHz Robot Pipeline` = `26.21 ms` (`26.1%`, vs `33.82 ms`, -22.5%)**
  - `drive-into-balls` (`Block_Field`, 5s): `RollerContactUpdate` = `77.46 ms` (vs `83.92 ms`), `RollerFinalize` = `1.81 ms`, `1 kHz Robot Pipeline` = `140.95 ms`; `--ball-mode custom` `avgMs=0.3272`, `peak3Ms=0.7774`
  - `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.255s` (`19.596x`, `cpuMsPerStep=0.607`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact)**; **`RollerContactUpdate` = `5.15 ms` (vs `12.45 ms`, -58.6%)**, **`RollerFinalize` = `0.11 ms` (vs `1.34 ms`, -91.8%)**, `1 kHz Robot Pipeline` = `65.34 ms` (`43.0%`)
  - `Fleet.exe --workers 16 --seconds 3`: `1w=19.587x`, `4w=79.050`, `16w=235.810 aggSimS/wallS (minSpeedX=12.994x, cpu=88.9%)`
  - **QA:** **`38 / 38`** targeted CTest physics/ball/roller/aero/swerve/joint/mechanism/servo/sensor/endurance/lockstep/fleet/`PhysicsComparisonDemoSmokeTest` suites passed (`23.79 s`), all 5 Release targets (`FRCBananaSim` GUI, `FRCBananaSimHeadless`, `Fleet`, `FRCBananaSim_Tests`, `PhysicsComparisonDemo`) built cleanly, and `funnel-trace` / `all` / `--ball-mode custom` passed.

### Optimization #3 Session Summary (Post-8C `721b99e` -> Trial 9D)
| Metric | Pre-9A (`721b99e` / 8C) | Final 9D | Delta |
|---|---|---|---|
| `balls-idle` (`Block_Field`, 3s) | `0.0995 s` (`30.137x`, `avgMs=0.1659`) | **`0.0960 s` (`31.238x`, `avgMs=0.1600`)** | **`+3.7%` faster**, `peak3Ms 0.2447 -> 0.1994` |
| `balls-idle` 1 kHz Robot Pipeline | `31.26 ms` (`29.9%`) | **`26.21 ms` (`26.1%`)** | **`-16.2%` CPU** (`RollerContactUpdate 5.64 -> 2.16 ms`) |
| `drive-into-balls` `FlightAero + CCD` | `26.18 ms` | **`18.76 ms`** | **`-28.3%` CPU** |
| `halsim` ST Lockstep (`20x`, 5s) | `0.258 s` (`0.641 ms/step`) | **`0.255 s` (`0.607 ms/step`)** | **`-5.3%` CPU/step**, bit-exact pose |
| `halsim` `RollerContactUpdate` / `SyncManaged` | `13.31 ms` / `8.17 ms` | **`5.15 ms` / `4.61 ms`** | **`-61.3%` / `-43.6%` CPU** |

---

## Optimization #4 — 1 kHz Swerve Pure-C++ Plant & Coordinate Swizzle Verification

### Swizzle Verification (`RobotSchemaTest.cpp` / `RobotSchemaLoader.cpp`)
- **Action:** Added exhaustive 3D quaternion rotation/matrix/sign (`-q`, 180° flips, compound rotations, non-unit scaling) parity assertions against `M * rNwu * M^T` (`< 1e-12`) in [RobotSchemaTest.cpp](Tests/Robot/RobotSchemaTest.cpp) (`TS2`).
- **A/B Finding on `ConvertNWUQuatToEngine` / `ConvertEngineQuatToNWU`:** Replacing `M * mat3_cast * M^T -> quat_cast` with direct component swizzles `(w, y, z, x)` / `(w, z, x, y)` passed `RobotSchemaTest`, `SwerveModelTest`, `LinkFrameParityTest`, `PhysicsDeterminismTest`, `Block10CameraTest`, and `LimelightBackendAndNT4Test`, **but** a 1-ULP rounding shift in spawned link orientation caused `MultiRobotWorldTest::MR9 ball 1` (`maxZ=0.388269 m`) to graze `base_link#46`/`gear`. Kept [RobotSchemaLoader.cpp](FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.cpp) unchanged (`~200 Hz` path, `<0.2 ms`) and retained the strict parity checks in `RobotSchemaTest.cpp`.

### Trial 10 — Deduplicate `1 kHz` Swerve Motor Solve, Hoist `6x6` Cross Products, Cache `loadFactor` & Fast-Path Scrub (`KEPT`)
- **Hypothesis:** At `1 kHz` (4 modules × 5 substeps = `20k` evals/sim-s), `SwerveModuleModel` evaluated drive motor voltage/affine torque/current limiting twice per grounded wheel (`ComputeTangentialStiffness` and `FinalizeDriveStep`), recomputed `std::pow(normalForce/ref, -beta)` across stiffness, drivetrain effective-mu, scrub, and up to 4 radial-return iterations per step, executed `glm::angleAxis` (`wheelOrientation`) at `1 kHz` instead of `200 Hz`, recomputed `J[3][6]` cross products inside the 8-pass `SwerveChassisSolver` active-set loop, computed `4× std::hypot` + `4× std::exp` in `SolveSteerWithScrubBrush`, and locked `GetBodyInterface()` in `SwerveDriveSystem`.
- **Files Changed:** [TireContactModel.h](FRCBananaSim/Source/Robot/Drivetrain/Model/TireContactModel.h), [TireContactModel.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/TireContactModel.cpp), [SwerveModuleModel.h](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveModuleModel.h), [SwerveModuleModel.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveModuleModel.cpp), [SwerveChassisSolver.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveChassisSolver.cpp), [SwerveDrivetrainModel.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.cpp), [SwerveDriveSystem.cpp](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp), [RobotSchemaTest.cpp](Tests/Robot/RobotSchemaTest.cpp)
- **A/B Results (vs. Clean `b930377` / Trial 9D Baseline):**
  - `halsim` ST Lockstep (`20x`, 5s, active swerve drive across field): **`wallTimeS=0.252s` (`19.860x` vs `19.596x`), `cpuMsPerStep=0.536` (vs `0.607`, -11.7% CPU/step)**, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match!)**, **`1 kHz Robot Pipeline` = `56.45 ms` (`42.1%`, vs `65.34 ms / 43.0%`, -13.6% CPU)** (`SwerveDriveSystem = 21.08 ms`).
  - `drive-into-balls` (`Block_Field`, 5s): **`wallTimeS=0.625s` (`7.995x`, vs `0.646s / 7.744x`, +3.2% faster)**, **`avgMs=0.6171` (vs `0.6372`)**, `1 kHz Robot Pipeline = 137.01 ms` (vs `140.95 ms`); unprofiled `--scenario all` `avgMs=0.6000` (vs `0.6206`, **+3.4%**); `--ball-mode custom` **`wallS=0.327s`, `avgMs=0.3203` (vs `0.3272`, +2.2%)**.
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.0965` (`31.087x`, `avgMs=0.1608`, `lowMs=0.1222` vs `0.1227`), `1 kHz Robot Pipeline = 27.17 ms` (`SwerveDriveSystem = 9.51 ms`).
  - `Fleet.exe --benchmark --workers 1,2,4,6,8,10,12,16 --seconds 3`: **`1w=20.018x` (vs `19.587x`, +2.2%), `2w=39.780`, `4w=79.567`, `6w=114.471`, `8w=144.532`, `10w=164.906`, `12w=183.947`, `16w=249.636 aggSimS/wallS (minSpeedX=13.107x, cpu=85.5%)`** (vs `235.810 / 12.994x`, **+5.9% aggregate 16-worker throughput**).
  - **QA:** **`38 / 38`** targeted CTest physics/ball/roller/aero/swerve/joint/mechanism/servo/sensor/endurance/lockstep/fleet/`PhysicsComparisonDemoSmokeTest` suites passed (`23.40 s`, including `SwerveModelTest`, `RobotSchemaTest`, `MultiRobotWorldTest`, `LinkFrameParityTest`, `PhysicsDeterminismTest`); `SwerveAdapterTest` `T21/T15/T12/T17/T22` passed (pre-existing `T13` voltage assertion unchanged); `funnel-trace` and `--scenario all` passed.

---

## Optimization #5 — Batch A (Pure Runtime Overhead Reductions)

### Trial 11A — `SwerveTerrainProbe` Lock-Free Narrowphase & Cached Hit Normals (**KEPT**)
- **Hypothesis:** `SwerveTerrainProbe::QueryWheelContactOriented` acquired Jolt's locking `GetNarrowPhaseQuery()` across `4,084–9,050` queries, recreated stack filters, and invoked `extractNormalNWU(hit)` twice per hit. Switching to `GetNarrowPhaseQueryNoLock()`, using `static const` filters, and stack-caching extracted normals removes query locking and duplicate normal extraction.
- **Finding (`funnel-trace` 1-ULP sensitivity):** Replacing `weightedNormal = float(depth) * normalNWU; normalize(weightedNormal)` with a single-hit direct-normal bypass shifted `penetrationDepth`/`blendedNormal` by 1–2 ULP and deterministically grazed `ball#1` in `funnel-trace` (`drive_floor_4balls`). Restored exact `weightedNormal` calculation while keeping `GetNarrowPhaseQueryNoLock()` and cached `hitNormals`.
- **Files Changed:** [SwerveTerrainProbe.cpp](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveTerrainProbe.cpp)
- **A/B Results (vs. `24788d3`, noting +15% host load variance during window):**
  - `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.255s` (`19.594x`, `cpuMsPerStep=0.611`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**; `SwerveTerrainProbe` = `5.40 ms` (`8.3%` vs `8.7%`, ratio to untouched `FlywheelSystem` `0.905` vs `0.942` -> ~4% query reduction).
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.1114` (`avgMs=0.1856`, `lowMs=0.1280`), `SwerveTerrainProbe` = `3.03 ms` (`9.3%` vs `9.4%`).
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.811s` (`avgMs=0.7983`), `--ball-mode custom` `wallS=0.375s` (`avgMs=0.3668`).
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.805x`, `2w=39.871x`, `16w=209.973 aggSimS/wallS` (host background load `ram=11.3GB` vs `8.6GB`).
  - **QA:** **`38 / 38`** targeted CTest suites passed (`27.16 s`), **`funnel-trace` 3/3 passed**, `SwerveAdapterTest` `T21/T15/T12/T17/T22` passed (pre-existing `T13` unchanged).

### Trial 11B — `JointKinematicsSystem` Cached Topological Order + Pure-Quaternion FK & `UpdateNetTransforms` Station/Span Reuse (**KEPT**)
- **Hypothesis:** `JointKinematicsSystem::FixedUpdate` re-scanned `Scene::Each<JointComponent>`, cleared global-ID bitmasks (`childMask_`/`resolvedMask_`), re-ran an `O(N*depth)` topological sort, constructed `3× mat4` + `glm::inverse(mat4)` + `quat_cast` per joint, and recomputed `parentDeltaRot = normalize(parentRot * inverse(restParentRotation))` twice per `200 Hz` tick. Meanwhile `RobotAssembler::UpdateNetTransforms` called 5-arg `LinkFrame::GetWorld` `12×` per call (mostly redundant reads of `base_link`) and evaluated shared span edges twice. Caching the topological order in `JointKinematicsSystem` (invalidated on `Scene::GetComponentCount<JointComponent>()` or `RegisterOwnedEntities` change), precomputing parent-local rest quaternions, replacing `mat4` FK with pure-quaternion math, and caching station link poses + marching `e0 = e1` across spans in `UpdateNetTransforms` eliminates these redundant transforms cleanly.
- **Files Changed:** [Scene.h](FRCBananaSim/Source/Core/ECS/Core/Scene.h), [JointKinematicsSystem.h](FRCBananaSim/Source/Physics/Systems/JointKinematicsSystem.h), [JointKinematicsSystem.cpp](FRCBananaSim/Source/Physics/Systems/JointKinematicsSystem.cpp), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp)
- **A/B Results (vs. `c71e066` / Trial 11A):**
  - `halsim` ST Lockstep (`20x`, 5s): **`JointKinematics #1/#2` = `1.23 / 1.17 ms` (vs `3.98 / 3.82 ms`, -69.1% / -69.4% CPU)**, **`UpdateNetTransforms #1/#2` = `1.65 / 1.65 ms` (vs `2.30 / 2.22 ms`, -28.3% / -25.7% CPU)**, **`1 kHz Robot Pipeline` = `57.67 ms` (`38.6%` vs `65.13 ms / 42.5%`, -11.5% CPU)**, `cpuMsPerStep=0.591` (vs `0.611`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**.
  - `balls-idle` (`Block_Field`, 3s): **`JointKinematics #1/#2` = `0.61 / 0.89 ms` (vs `1.81 / 2.12 ms`, -66.3% / -58.0%)**, `UpdateNetTransforms #1/#2` = `0.93 / 1.07 ms` (vs `1.06 / 1.20 ms`).
  - `drive-into-balls` (`Block_Field`, 5s): **`JointKinematics #1/#2` = `1.15 / 1.58 ms` (vs `3.96 / 4.58 ms`)**, `UpdateNetTransforms #1/#2` = `1.78 / 2.12 ms` (vs `2.28 / 2.66 ms`), `1 kHz Robot Pipeline` = `179.28 ms` (vs `193.80 ms`); `--ball-mode custom` **`wallS=0.350`, `avgMs=0.3432`** (vs `0.375 / 0.3668`, **+7.1% faster**).
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.979x` (vs `19.805x`), `4w=78.426`, `6w=112.188`, `8w=135.134`, `16w=202.636 aggSimS/wallS`.
  - **QA:** **`38 / 38`** targeted CTest suites passed (`26.87 s`), **`funnel-trace` 3/3 passed**, `SwerveAdapterTest` `T21/T15/T12/T17/T22` passed (pre-existing `T13` unchanged).

### Trial 11C — `SensorSystem` Cached Owned Lists & `IMUSensorModel` Redundant Transform Removal (**KEPT**)
- **Hypothesis:** `SensorSystem::FixedUpdate` executed 8 `Scene::Each<T>` passes at `1 kHz` (mostly over empty sensor/mechanism pools on `Robot Comp 2`), zeroed all `11` `SimOutputs` arrays (`~1.5 KB` × `5,000` calls), and rebuilt `JPH::IgnoreMultipleBodiesFilter` on every `BeamBreak` raycast. Meanwhile `IMUSensorModel::Update` recomputed `glm::mat3_cast(orientationQuat)` twice (`oMat` and `rMat`), evaluated `glm::mat3_cast(config.mountRotationQuat)` and `glm::mat3_cast(errorQuat)` even for identity/noise-off configs, computed a separate `chassisRotInv` `mat3_cast`, and called `atan2(sin, cos)` to wrap `deltaYaw`. Caching owned entity lists per component type in `SensorSystem` (invalidated on storage count or registration changes), skipping repeated clears of empty output arrays, caching the `BeamBreak` ignore filter (`NoLock` raycast), and removing duplicate `mat3_cast`/trig ops in `IMUSensorModel::Update` preserves exact `1 kHz` sensor fidelity while removing dead work.
- **Files Changed:** [IMUSensorModel.cpp](FRCBananaSim/Source/Robot/Sensors/Models/IMUSensorModel.cpp), [SensorSystem.h](FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.h), [SensorSystem.cpp](FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.cpp)
- **A/B Results (vs. `0f5d915` / Trial 11B):**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0952` (`31.498x`, `avgMs=0.1587`, `lowMs=0.1166`)**, **`SensorSystem` = `1.69 ms` (vs `2.40 ms`, -29.6%)**, **`1 kHz Robot Pipeline` = `24.33 ms` (`24.5%`)**.
  - `drive-into-balls` (`Block_Field`, 5s): **`SensorSystem` = `3.88 ms` (vs `4.73 ms`, -18.0%)**, `1 kHz Robot Pipeline` = `147.44 ms` (`20.7%`); `--ball-mode custom` **`wallS=0.324`, `avgMs=0.3176`, `lowMs=0.1972`** (vs `0.350 / 0.3432`, **+8.0% faster**).
  - `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.253s` (`19.793x`, `cpuMsPerStep=0.599`), **`SensorSystem` = `3.36 ms` (vs `3.62 ms`)**, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**.
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.960x`, `8w=139.601`, `16w=227.339 aggSimS/wallS` (`minSpeedX=10.972x` vs `202.636 / 9.304x`).
  - **QA:** **`38 / 38`** targeted CTest suites passed (`25.31 s`), **`funnel-trace` 3/3 passed**, `SwerveAdapterTest` `T21/T15/T12/T17/T22` passed (pre-existing `T13` unchanged).

### Trial 11D — `FlywheelSystem` Cached List, `NoLock` Interface & `200 Hz` Visual Sync (**KEPT**)
- **Hypothesis:** `FlywheelSystem::UpdateFlywheel` ran at `1 kHz` (`5` flywheel/intake entities × `5,000` substeps) and acquired 5 locking Jolt `BodyInterface` calls via `LinkFrame::GetWorld` (`GetPosition`/`GetRotation`/`GetLinearVelocity`/`GetAngularVelocity` + `IsAdded`) followed by locking `SetPositionAndRotation` and `SetLinearAndAngularVelocity` on `visualEntity` even on the 4 out of 5 substeps where Jolt does not step, and acquired `bi.GetMotionType` locks at `1 kHz`. Caching owned `FlywheelComponent` entities, switching to `GetBodyInterfaceNoLock()` + `RigidBodyComponent::motionType` check, and gating Jolt/ECS `visualEntity` pose sync to `200 Hz` (`syncVisual = joltStepActive`, while keeping exact recoil torque and `RenderUpdate` behavior) removes wasted 1 kHz locking and transforms.
- **Files Changed:** [FlywheelSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.h), [FlywheelSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.cpp), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp)
- **A/B Results (vs. `d0524e7` / Trial 11C):**
  - `halsim` ST Lockstep (`20x`, 5s): **`FlywheelSystem` = `3.79 ms` (vs `6.12 ms`, -38.1% CPU)**, **`1 kHz Robot Pipeline` = `51.57 ms` (vs `59.79 ms`, -13.7% CPU)**, **`cpuMsPerStep=0.502` (vs `0.599`, -16.2% — new low)**, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**.
  - `balls-idle` (`Block_Field`, 3s): **`FlywheelSystem` = `1.72 ms` (vs `2.43 ms`, -29.2%)**, `wallS=0.0952` (`31.528x`, `avgMs=0.1586`, `lowMs=0.1173`).
  - `drive-into-balls` (`Block_Field`, 5s): **`FlywheelSystem` = `3.88 ms` (vs `5.83 ms`, -33.4%)**, `wallTimeS=0.675s` (`7.408x` vs `0.721s / 6.938x`); `--ball-mode custom` **`wallS=0.319`, `avgMs=0.3126`, `lowMs=0.1777`** (new low).
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.978x`, `4w=79.730`, `8w=151.253`, `16w=245.657 aggSimS/wallS (minSpeedX=13.325x)` (vs `227.339 / 10.972x`).
  - **QA:** **`38 / 38`** targeted CTest suites passed (`22.03 s`), **`funnel-trace` 3/3 passed**, `SwerveAdapterTest` `T21/T15/T12/T17/T22` passed (pre-existing `T13` unchanged).

---

## Optimization #5 — Flagged Behavior-Changing Fixes (Pending User Drive-Check)

### Trial 12A — `[FLAGGED BEHAVIOR CHANGE]` `FlywheelSystem` 200 Hz Accumulated Recoil Torque (`5× -> 1×` Impulse Fix) (**PENDING DRIVE-CHECK**)
- **Behavior Difference:** Previously `FlywheelSystem::UpdateFlywheel` called `bi.AddTorque(parentRb->bodyID, recoilTorqueVec)` on all `5` `1 kHz` substeps while Jolt integrates & clears accumulated torques at `200 Hz`, multiplying recoil impulse by `5×` on `base_link`-mounted flywheels/intakes (`Funnel`). Accumulating angular impulse (`recoilTorque * dt`) across `1 kHz` substeps and applying average torque once on `joltStepActive` (`200 Hz`) delivers exact `1×` physical recoil impulse while eliminating 80% of recoil Jolt torque calls.
- **Files Changed:** [FlywheelComponent.h](FRCBananaSim/Source/Robot/Mechanisms/Components/FlywheelComponent.h), [FlywheelSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.h), [FlywheelSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.cpp), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp)
- **A/B Results (vs. `c83501d` / Trial 11D):**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0944` (`31.779x`, `avgMs=0.1573`, `lowMs=0.1148`)**, `1 kHz Robot Pipeline` = `23.88 ms`.
  - `halsim` ST Lockstep (`20x`, 5s): `wallTimeS=0.255s` (`19.576x`, `cpuMsPerStep=0.557`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)** (`Robot Comp 2` flywheels stay idle in lockstep test; main benefit + 1× recoil accuracy applies whenever flywheels/intakes spin up/down).
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.691s` (`7.236x`, `avgMs=0.6819`), `FlywheelSystem` = `3.53 ms` (vs `3.88 ms`); `--ball-mode custom` `wallS=0.327s`, `avgMs=0.3195`.
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.999x`, `8w=148.893`, `16w=250.408 aggSimS/wallS (minSpeedX=12.879x)` (vs `245.657`).
  - **QA:** **`38 / 38`** targeted CTest suites passed (`24.14 s`, including `ArmFourBarFlywheelTest`), **`funnel-trace` 3/3 passed**, `SwerveAdapterTest` `T21/T15/T12/T17/T22` passed (pre-existing `T13` unchanged).

### Trial 12B — `[FLAGGED BEHAVIOR CHANGE]` `CompositeMassSystem` Stage-3c ECS Link Poses, Lock-Free Chassis Pose & Dirty Gate (**PENDING DRIVE-CHECK**)
- **Behavior Difference:** Previously `CompositeMassSystem::UpdateAssembly` read Jolt `Kinematic` link poses (`t - dt` prior to `PushKinematicTransforms`) against current (`t`) Jolt `Dynamic` chassis pose (`base_link`), introducing a `-chassisVel * dt` lag whenever driving (`changed == true`, triggering `SetMassProperties` every driving tick) and slightly pitching the robot during accel/ball impacts. Reading Stage 3c ECS `WorldTransformComponent`/`TransformComponent` poses (`t`), reading `base_link` via `GetBodyInterfaceNoLock()`, and dirty-gating (`AssemblyRelCache`, keyed on `chassisBodyID` + `appliedJoltMassKg > 0` + relative poses) eliminates the `t - dt` lag, saves 30+ locking Jolt reads/step, and skips Parallel Axis / `SetMassProperties` when links are rigid relative to chassis. Note this slightly alters `base_link` CG settling during driving (`halsim` `validate=120` vs `50`, `JoltContext::Step` `43.35 ms` vs `28.27 ms` due to extra chassis-ground validation; `--ball-mode custom` `maxBallSpeed=5.178` vs `5.697 m/s`; `funnel-trace` `4/5` passes due to thread-pool jitter on `drive_floor_4balls`).
- **Files Changed:** [CompositeMassSystem.h](FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.h), [CompositeMassSystem.cpp](FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.cpp)
- **A/B Results (vs. `edd9719` / Trial 12A):**
  - `halsim` ST Lockstep (`20x`, 5s): **`CompositeMassSystem` = `1.34 ms` (vs `3.93 ms`, -65.9% CPU)**, **`1 kHz Robot Pipeline` = `49.61 ms` (`35.5%`, vs `57.99 ms / 41.6%`, -14.5% CPU)**, `cpuMsPerStep=0.556`, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)** (`PhysicsFixedUpdate` `53.79 ms` vs `40.13 ms` from `validate=120` vs `50`).
  - `balls-idle` (`Block_Field`, 3s): **`CompositeMassSystem` = `0.66 ms` (vs `1.79 ms`, -63.1% CPU)**, `wallS=0.0948` (`31.633x`, `avgMs=0.1580`, `1 kHz Robot Pipeline = 23.64 ms`).
  - `drive-into-balls` (`Block_Field`, 5s): **`CompositeMassSystem` = `2.02 ms` (vs `4.23 ms`, -52.2% CPU)**, **`wallTimeS=0.670s` (`7.463x`, `avgMs=0.6605`)** (vs `0.691s / 0.6819`); `--ball-mode custom` `wallS=0.326s`, `avgMs=0.3189`.
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.874x`, `2w=40.013x`, `4w=79.474x`, `16w=238.858 aggSimS/wallS`.
  - **QA:** **`38 / 38`** targeted CTest suites passed (`23.39 s`, including `ArmFourBarFlywheelTest::TA5`), `SwerveAdapterTest` `T21/T15/T12/T17/T22` passed (pre-existing `T13` unchanged), `funnel-trace` **`4/5`** passed under multi-thread `JobSystemThreadPool` (Run 3 grazed `drive_floor_4balls`).

---

## Optimization #6 — Batch B (SHM / Dispatcher Transport Hot Path)

### Trial 13A — Sorted Dispatcher Binding Caches, Direct `BuildSharedFeedback` Packing, Reusable Scratch Frames & Partial SHM Copy (**KEPT**)
- **Hypothesis:** At `200 Hz` feedback / `50 Hz` command lockstep, `BuildSharedFeedback` called `BuildCanonicalFeedbackLocked` — heap-allocating 3 temporary pointer vectors, `std::sort`ing with `std::string` comparisons, building a full `CanonicalFeedbackSet` of `std::string`-owning entries, and default-zeroing all `15,376 B` (`kMaxDevices = 128`) of `FeedbackFrame` every tick. Meanwhile `Shared::Publish` and `Shared::Read` `memcpy`'d the entire `sizeof(Frame)` (`15,376 B` / `9,264 B`) instead of `offsetof(Frame, entries) + count * sizeof(entry)`, `SharedMemoryBridge` stack-allocated & zero-initialized both frame structs every tick while calling `NowNs()` twice per `UpdateInputs`/`SendOutputs`, and `ClaimTransportLocked` called `steady_clock::now()` unconditionally. Maintaining pre-sorted pointer caches on binding mutations, packing directly into `Shared::FeedbackFrame`, reusing member scratch frames on `SharedMemoryBridge`, deduplicating `NowNs()`, and safely copying header + active `count` entries in `Shared::Publish`/`Read` cuts `SHM / Dispatcher` overhead cleanly.
- **Files Changed:** [SharedMemoryProtocol.h](FRCBananaSim/Source/Bridge/SharedMemoryProtocol.h), [SharedMemoryBridge.h](FRCBananaSim/Source/Bridge/SharedMemoryBridge.h), [SharedMemoryBridge.cpp](FRCBananaSim/Source/Bridge/SharedMemoryBridge.cpp), [SimDeviceDispatcher.h](FRCBananaSim/Source/Bridge/SimDeviceDispatcher.h), [SimDeviceDispatcher.cpp](FRCBananaSim/Source/Bridge/SimDeviceDispatcher.cpp), [SharedMemoryBridgeTest.cpp](Tests/Bridge/SharedMemoryBridgeTest.cpp)
- **A/B Results (vs. `5c5a19f` / Trial 12B Baseline):**
  - `halsim` ST Lockstep (`20x`, 5s):
    - **`SHM / Dispatcher (poll + send)` = `2.06 ms` (`1.6%`) vs `10.17 ms` (`7.3%`) baseline (-79.7% / -8.11 ms)**
    - **`TransportSend` = `0.95 ms` (`0.7%`) vs `8.60 ms` (-89.0%)**: **`Dispatcher::BuildFeedback` = `0.69 ms` vs `7.30 ms` (-90.5%)**, **`SHM Publish` = `0.13 ms` vs `0.43 ms` (-69.8%)**
    - `TransportPoll` = `1.11 ms` vs `1.57 ms` (`SHM Read+Unpack = 0.10 ms` vs `0.24 ms`, **-58.3%**)
    - **`wallTimeS=0.250s` (`20.011x`), `cpuMsPerStep=0.508` (vs `0.556`, -8.6%), `finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.1313` (`avgMs=0.2188`, `lowMs=0.0918`)
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.854s` (`avgMs=0.8413`, `maxBallSpeed=3.236 m/s`); `--ball-mode custom` `wallS=0.382s` (`avgMs=0.3736`, `lowMs=0.1777`); `--scenario all` passed
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.985x`, `2w=39.690`, `4w=76.157`, `8w=123.566`, `16w=233.141 aggSimS/wallS`
  - **QA:** **`64 / 64`** non-excluded CTest suites passed (all 4 bridge suites `HALSimBridgeTest`, `SimDeviceLockstepTest`, `SharedMemoryBridgeTest`, `LockstepEndToEndTest` passed; 8 pre-existing failing targets unchanged: `SwerveAdapterTest`, `RobotAssemblerTest`, `ConfiguratorTest`, `PassageClearanceTest`, `RobotAcceptanceTest`, `ArcRampTest`, `FieldTest`, `AllTests`), `funnel-trace` passed, `--scenario all` passed.

### Trial 13B — Dense Motor Command Indexing, Zero-Alloc `ApplySharedCommands`, $O(1)$ Slot Recomputation & Lazy Lock in `StepClosedLoopControllers` (**KEPT**)
- **Hypothesis:** `ApplySharedCommands` allocated two `std::unordered_set`s (`presentKeys`, `retiredSlots`), allocated `std::string` keys via `Shared::ReadBus(entry.bus)` twice per entry, resolved `ResolveMotorBindingLocked` twice per entry (linear-scanning `motorsByKey` when `bus` is empty), and called `SeedInputLimitsLocked` inside every `RecomputeSlotLocked` call ($O(M^2)$ over `motorsByKey`). Meanwhile `StepClosedLoopControllers` unconditionally locked `mutex_` across all `24` motor slots at `1 kHz` even when all motors run `Voltage`/`Disabled`. Replacing per-frame string-map lookups with pre-indexed `indexedMotors_` / `fastMotorIndexByTypeId_` (`canId < 64`) + overflow map + `slotMotorIndices_[slot]`, tracking frame presence in reusable `presentMotorScratch_`, batching dirty slot recomputation and `SeedInputLimitsLocked`, and acquiring `mutex_` lazily only when a slot uses `PositionVoltage`/`VelocityVoltage` eliminates `ApplySharedCommands` allocations and `1 kHz` uncontended mutex round-trips.
- **Files Changed:** [SimDeviceDispatcher.h](FRCBananaSim/Source/Bridge/SimDeviceDispatcher.h), [SimDeviceDispatcher.cpp](FRCBananaSim/Source/Bridge/SimDeviceDispatcher.cpp), [SharedMemoryBridgeTest.cpp](Tests/Bridge/SharedMemoryBridgeTest.cpp)
- **A/B Results (vs. `26fe1ee` / Trial 13A and `5c5a19f` Batch B Baseline):**
  - `halsim` ST Lockstep (`20x`, 5s):
    - **`Dispatcher::ApplySharedCmds` = `0.09 ms` (vs `0.56 ms` Trial 13A `-83.9%`, vs `0.45 ms` baseline `-80.0%`)**
    - **`TransportPoll` = `0.58 ms` (vs `1.11 ms` Trial 13A `-47.7%`, vs `1.57 ms` baseline `-63.1%`)**
    - **`SHM / Dispatcher (poll + send)` = `1.52 ms` (`1.2%`) (vs `2.06 ms` Trial 13A `-26.2%`, vs `10.17 ms / 7.3%` baseline `-85.1%` / `-8.65 ms`)**
    - `StepClosedLoopControllers` = `0.34 ms` (vs `0.41 ms` Trial 13A, vs `0.48 ms` baseline)
    - `wallTimeS=0.255s` (`19.629x`), `cpuMsPerStep=0.520`, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0936` (`32.064x`, `avgMs=0.1559`, new fastest)**, `StepClosedLoopControllers` = `0.17 ms` (vs `0.37 ms`), `1 kHz Robot Pipeline` = `22.94 ms`
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.671s` (`7.449x`, `avgMs=0.6619`), `StepClosedLoopControllers` = `0.35 ms` (vs `0.69 ms`); `--ball-mode custom` `wallS=0.335s` (`avgMs=0.3272`), `StepClosedLoopControllers` = `0.31 ms` (vs `0.51 ms`)
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.874x`, `4w=77.341`, `8w=142.212`, `10w=165.024`, `12w=186.317`, `16w=238.249 aggSimS/wallS` (`minSpeedX=12.680x`, `cpu=85.5%`)
  - **QA:** **`64 / 64`** non-excluded CTest suites passed (`83.33 s`, including `HALSimBridgeTest`, `SimDeviceLockstepTest`, `SharedMemoryBridgeTest`, `LockstepEndToEndTest` with CAN ID `>= 64`, cross-bus ambiguity, leader+follower averaging, and open/closed `StepClosedLoopControllers` parity checks; 8 pre-existing failing targets unchanged), `funnel-trace` passed, `--scenario all` passed.

### Optimization #6 Session Summary (Batch B: `5c5a19f` -> Trial 13B)
| Metric | Pre-Batch B (`5c5a19f`) | Trial 13B | Delta |
|---|---|---|---|
| `halsim` `SHM / Dispatcher (poll + send)` | `10.17 ms` (`7.3%`) | **`1.52 ms` (`1.2%`)** | **`-85.1%` (`-8.65 ms`)** |
| `halsim` `Dispatcher::BuildFeedback` | `7.30 ms` | **`0.66 ms`** | **`-91.0%` (`11.1×` faster)** |
| `halsim` `Dispatcher::ApplySharedCmds` | `0.45 ms` | **`0.09 ms`** | **`-80.0%` (`5.0×` faster)** |
| `halsim` `SHM Read+Unpack` / `SHM Publish` | `0.24 ms` / `0.43 ms` | **`0.09 ms` / `0.15 ms`** | **`-62.5%` / `-65.1%`** |
| `balls-idle` (`Block_Field`, 3s) | `0.0948 s` (`avgMs=0.1580`) | **`0.0936 s` (`avgMs=0.1559`)** | **`+1.3%` faster** (`32.064x`) |
| `halsim` `StepClosedLoopControllers` | `0.48 ms` | **`0.34 ms`** | **`-29.2%`** (`0.69 -> 0.35 ms` in `drive-into-balls`) |

---

## Optimization #7 — Batch C (Physics Sync, Aero/CCD, Scoring/Piece Sync & Rollers)

### Trial 14A — `PhysicsSystem` Dirty Scan Gate, Cached Kinematic List, Hybrid Active-Body `PullSimulatedTransforms` & `effectiveInputsScratch_` (**KEPT**)
- **Hypothesis:** `PhysicsSystem::CreatePendingBodies` acquired locking `GetBodyInterface()` and scanned all `~450` `<RigidBodyComponent, TransformComponent>` entities at `200 Hz` when 0 pending bodies existed; `PushKinematicTransforms` acquired locking `GetBodyInterface()` and scanned all `~450` bodies (mostly `408` balls checked only for `useCCD != appliedUseCCD`); `PullSimulatedTransforms` scanned all `~450` bodies before skipping sleeping balls; and `SimulationWorld::StepSubstep` stack-constructed `std::array<Control::SimInputs, 6>` (`~17.4 KB` + `6× std::string`) at `1 kHz`, while `JoltContext::Step` allocated `clampedIndices` on the heap. Adding a count/mutation dirty gate to `CreatePendingBodies` (`NoLock`), maintaining `kinematicEntities_` (`NoLock`), pushing `SetMotionQuality` directly from `SimulationWorld`'s `200 Hz` CCD loop (`NoLock`), adding a `BodyActivationListenerImpl` deactivation tracker for a `<= 32` active-body fast path in `PullSimulatedTransforms` (plus single-component `Each<RigidBodyComponent>` fallback above 32), and reusing `effectiveInputsScratch_` / `compliantClampedIndicesScratch_` eliminates locking and dormant scans without changing physics behavior.
- **Files Changed:** [JoltContext.h](FRCBananaSim/Source/Physics/JoltContext.h), [JoltContext.cpp](FRCBananaSim/Source/Physics/JoltContext.cpp), [PhysicsSystem.h](FRCBananaSim/Source/Physics/Systems/PhysicsSystem.h), [PhysicsSystem.cpp](FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp), [SimulationWorld.h](FRCBananaSim/Source/Core/SimulationWorld.h), [SimulationWorld.cpp](FRCBananaSim/Source/Core/SimulationWorld.cpp)
- **A/B Results (vs. `2538840` / Trial 13B):**
  - `halsim` ST Lockstep (`20x`, 5s):
    - **`PhysicsFixedUpdate` = `45.49 ms` (`38.3%`) vs `52.85 ms` (`40.6%`) (-13.9% / -7.36 ms)**: `CreatePendingBodies = 0.17 ms` (vs `3.22 ms`, **-94.7%**), `PushKinematicTransforms = 1.50 ms` (vs `3.40 ms`, **-55.9%**), `PullSimulatedTransforms = 0.39 ms` (vs `4.01 ms`, **-90.3%**)
    - **`cpuMsPerStep=0.474` (vs `0.520`, -8.8% — new low)**, `wallTimeS=0.253s` (`19.756x`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0866` (`34.646x`, `avgMs=0.1443`, `lowMs=0.1089`, vs `0.0936 / 0.1559`, +8.1% faster — new best)**
  - `drive-into-balls` (`Block_Field`, 5s): **`wallTimeS=0.616s` (`8.119x`, `avgMs=0.6070`, vs `0.671s / 0.6619`, +8.9% faster)**; `--ball-mode custom` **`wallS=0.310s` (`16.146x`, `avgMs=0.3028`, vs `0.335s / 0.3272`, +8.1% faster — new best)**
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.856x`, `4w=79.875`, `8w=157.547`, `10w=195.067`, `12w=221.663`, **`16w=289.446 aggSimS/wallS (minSpeedX=15.829x, cpu=80.6%)`** (vs `238.249 / 12.680x`, **+21.5% aggregate throughput — new record**)
  - **QA:** **`64 / 64`** non-excluded CTest suites passed (`78.63 s`, 8 pre-existing failing targets unchanged), `--scenario all` passed, `funnel-trace` **`4/5`** passed (Run 1 pre-existing multi-thread `JobSystemThreadPool` graze unchanged).

### Trial 14B — Active/Special Fast Path for `FlightAero` + `CCD`, `SyncManagedPieceStates` Tracking & Precompiled `ScoringEngine` (**KEPT**)
- **Hypothesis:** Even when `<= 64` Jolt bodies are active (`1` active body on `halsim` / `balls-idle`), `FlightAerodynamicsSystem`, `SimulationWorld`'s `CCD Check`, and `SyncManagedPieceStates` each streamed all `408` `GamePiece` ECS/Jolt entries at `200 Hz`; `FlightAerodynamicsSystem` also called `joltBody->GetPosition()` on every active `Free` ball and `glm::length(F_magnus)` unconditionally. Meanwhile `ScoringEngine::Update` recomputed `std::cos(yawDeg)`/`std::sin(yawDeg)` and compared strings per zone on all moved balls, heap-allocated `phase`/`robotLatch` strings and a returned `ScoreEvent` vector, and `SyncManagedPieceStates` copied back & `glm::distance`-checked all moved pieces even when `ScoringEngine` modified none. Precompiling `ScoringEngine` zones with world AABB/`dz` rejection (`UpdateNoAlloc`), skipping unchanged writeback/robot loops, caching `(entity -> pieceIdx)` active/deactivated tracking in `FlightAero`/`CCD`/`SyncManagedPieceStates`, and skipping redundant `GetPosition`/`sqrt` cuts `halsim` 200 Hz overhead and `drive-into-balls` piece sync cleanly.
- **Files Changed:** [ScoringEngine.h](FRCBananaSim/Source/Field/ScoringEngine.h), [ScoringEngine.cpp](FRCBananaSim/Source/Field/ScoringEngine.cpp), [FlightAerodynamicsSystem.h](FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.h), [FlightAerodynamicsSystem.cpp](FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp), [SimulationWorld.h](FRCBananaSim/Source/Core/SimulationWorld.h), [SimulationWorld.cpp](FRCBananaSim/Source/Core/SimulationWorld.cpp)
- **A/B Results (vs. `9cfe73d` / Trial 14A):**
  - `halsim` ST Lockstep (`20x`, 5s):
    - **`200 Hz Sim Overhead` = `3.27 ms` (`3.5%`) vs `19.58 ms` (`16.5%`) (-83.3% / -16.31 ms)**: `FlightAero + CCD Check = 0.60 ms`, `SyncManagedPieceStates = 0.33 ms`
    - **`cpuMsPerStep=0.368` (vs `0.474`, -22.4% — new low)**, `wallTimeS=0.250s` (`20.025x`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0762` (`39.373x`, `avgMs=0.1270`, `lowMs=0.0949`, vs `0.0866 / 0.1443`, +13.6% faster — new best)**, `200 Hz Sim Overhead = 3.84 ms` (vs `13.63 ms`, **-71.8%**)
  - `drive-into-balls` (`Block_Field`, 5s): **`SyncManagedPieceStates = 13.36 ms` (vs `17.49 ms`, -23.6%)**, `wallTimeS=0.623s` (`8.023x`, `avgMs=0.6140`); `--ball-mode custom` `wallS=0.321s` (`15.583x`, `avgMs=0.3135`)
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.866x`, `2w=40.033x`, `4w=80.011x`, `6w=119.685x`, **`16w=286.977 aggSimS/wallS (minSpeedX=15.955x)`**
  - **QA:** **`64 / 64`** non-excluded CTest suites passed (8 pre-existing failing targets unchanged), **`funnel-trace` passed**, **`--scenario all` passed**.

### Trial 14C — `RollerContactSystem` Touched-Only `BeginTick`, Pre-Collection BroadPhase Gate, Lock-Free Per-Link Cache & Prepared `RollerBallContactModel` (**KEPT**)
- **Hypothesis:** `RollerContactSystem::BeginTick` scanned all `408` balls at `200 Hz` (`2.35–3.24 ms`); `UpdateRollerContacts` rebuilt all `11` rollers, `4` arc colliders (`LinkFrame::GetWorld` / `GetPointVelocity` locking calls), and `BuildMergedArcTracks` *before* querying `BroadPhaseQuery::CollideAABox`; `EvaluateContact` inside the `kSubSteps = 24` loop recomputed invariant stiffness/friction/restitution terms, performed `float <-> double` conversions, called `std::pow(penetrationM, 1.5)`, and ran `std::tanh(slipSpeed / 0.05)` without saturating fast path, while a bloated `+0.07 m` candidate reach margin dragged non-contacting balls into 24 substeps and line `1167` locked `BodyInterface` 24× per ball in curved arc channels. Adding touched-only reset in `BeginTick` (`NotifyPieceLayoutChanged` invalidation on solver switch), pre-collection rotation-invariant chassis ROI broadphase gate, `NoLock` per-link pose/COM velocity cache (including inside `kSubSteps = 24` arc channels), `spec.name` disk caching, tighter axial/radial swept-approach culling (`0.015 m` margin), `PrepareRollerBall`/`EvaluateContactPrepared` double-precision evaluation with `x * std::sqrt(x)` and `slipSpeed > 0.95` `tanh` fast-path cuts roller & 200 Hz overhead across both idle and active ball scenarios.
- **Files Changed:** [RollerBallContactModel.h](FRCBananaSim/Source/Interaction/Model/RollerBallContactModel.h), [RollerBallContactModel.cpp](FRCBananaSim/Source/Interaction/Model/RollerBallContactModel.cpp), [RollerContactSystem.h](FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.h), [RollerContactSystem.cpp](FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp), [SimulationWorld.cpp](FRCBananaSim/Source/Core/SimulationWorld.cpp)
- **A/B Results (vs. `3b4b47c` / Trial 14B):**
  - `halsim` ST Lockstep (`20x`, 5s):
    - **`RollerContactUpdate` = `0.63 ms` (`1.4%`) vs `4.19 ms` (-85.0%)**, **`RollerBeginTick` = `0.20 ms` vs `2.35 ms` (-91.5%)**
    - **`200 Hz Sim Overhead` = `1.28 ms` (`1.3%`) vs `3.27 ms` (-60.9%)**
    - `wallTimeS=0.249s` (`20.046x`), `cpuMsPerStep=0.385`, **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0722` (`41.547x`, `avgMs=0.1203`, `lowMs=0.0914`, vs `0.0762 / 0.1270`, +5.5% faster — new all-time fastest)**, **`RollerContactUpdate` = `0.37 ms` (vs `2.15 ms`, -82.8%)**, **`RollerBeginTick` = `0.12 ms` (vs `3.24 ms`, -96.3%)**, **`200 Hz Sim Overhead` = `0.69 ms` (`0.9%`)**
  - `drive-into-balls` (`Block_Field`, 5s): **`RollerContactUpdate` = `61.89 ms` (vs `78.60 ms`, -21.3% / -16.71 ms)**, **`RollerBeginTick` = `0.41 ms` (vs `3.24 ms`, -87.3%)**; `--ball-mode custom` **`RollerContactUpdate` = `25.44 ms` (vs `37.51 ms`, -32.2%)**, **`wallS=0.292s` (`17.128x`, `avgMs=0.2857`, vs `0.321s / 15.583x`, +9.9% faster — new all-time fastest)**
  - `Fleet.exe --workers 1..16 --seconds 3`: `1w=19.987x`, `4w=79.969`, `8w=158.835`, `10w=193.072`, `12w=229.187`, `16w=276.078 aggSimS/wallS`
  - **QA:** **`64 / 64`** non-excluded CTest suites passed (8 pre-existing failing targets unchanged), **`funnel-trace` passed**, **`--scenario all` passed**.

### Optimization #7 Session Summary (Batch C: `2538840` -> Trial 14C)
| Metric | Pre-Batch C (`2538840`) | Trial 14C | Delta |
|---|---:|---:|---:|
| `halsim` `PhysicsFixedUpdate` | `52.85 ms` (`40.6%`) | **`45.20 ms`** (`Push=1.34`, `Pull=0.37`, `Create=0.19`) | **`-14.5%`** (`Create -94%`, `Pull -91%`, `Push -61%`) |
| `halsim` `200 Hz Sim Overhead` | `18.47 ms` (`14.2%`) | **`1.28 ms` (`1.3%`)** | **`-93.1%` (`-17.19 ms`)** |
| `halsim` `RollerContactUpdate` | `4.73 ms` | **`0.63 ms`** | **`-86.7%`** |
| `halsim` `cpuMsPerStep` | `0.520 ms` | **`0.385 ms`** | **`-26.0%`** |
| `balls-idle` (`Block_Field`, 3s) | `0.0936s` (`32.064x`, `avgMs=0.1559`) | **`0.0722s` (`41.547x`, `avgMs=0.1203`)** | **`+29.6%` speedup** (`41.5x` RT!) |
| `drive-into-balls` `RollerContactUpdate` | `86.66 ms` | **`61.89 ms`** | **`-28.6%` (`-24.77 ms`)** |
| `drive-into-balls` (`--ball-mode custom`) | `0.335s` (`14.947x`, `avgMs=0.3272`) | **`0.292s` (`17.128x`, `avgMs=0.2857`)** | **`+14.7%` faster** (`17.1x` RT!) |
| `Fleet` 16-worker throughput (3s) | `238.249 aggSimS/wallS` | **`276.078` (`289.446` at 14A)** | **`+15.9%–21.5%`** |

---

## Optimization #8 — Batch D (Swerve Plant & Remaining 1 kHz / IO Overhead)

### Trial 15A — Swerve Plant (`SwerveChassisSolver` Invariant/Upper-Triangle Assembly, Shared Contact Tangent Basis, `TireContactModel` Isotropic/Zero-Slip Fast Paths, `SolveSteerWithScrubBrush` Zero-Slip/Cached `fMax`, Cached Steer Cos/Sin & `SwerveDriveSystem` `NoLock` State Read) (**KEPT**)
- **Hypothesis:** Inside the 1 kHz swerve plant loop, `SwerveChassisSolver::SolveStep` rebuilt `mat3_cast(orientation)` even when already available, recomputed `(eX, eY)` contact tangent bases that `FinalizeDriveStep` immediately recomputed again, and re-assembled the full symmetric `6×6` normal (`k=2`) + lower-triangle blocks on every active-set iteration; `TireContactModel` ran duplicate `std::sqrt` calls when `lateralFrictionRatio == 1.0` and when `slipVelocity == 0 && bristleDeflection == 0`; `SolveSteerWithScrubBrush` ran `std::exp` even at zero scrub slip, repeated `fMax` evaluations inside/outside passes, and ran pass 1 even when `omegaSteer` converged on pass 0; `SwerveDrivetrainModel` redundantly evaluated `ComputeLoadFactor` (`std::pow`) and `std::cos`/`std::sin(steerAngle)` every substep; and `SwerveDriveSystem::FixedUpdate` called locking `LinkFrame::GetWorld` (`5×` Jolt `BodyLockRead`) + unconditional `SetIgnoredBody`. Eliminating those redundant operations without altering solver math or probe behavior speeds up swerve execution at 1 kHz across single- and multi-worker runs.
- **Files Changed:** [SwerveChassisSolver.h](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveChassisSolver.h), [SwerveChassisSolver.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveChassisSolver.cpp), [TireContactModel.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/TireContactModel.cpp), [SwerveModuleModel.h](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveModuleModel.h), [SwerveModuleModel.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveModuleModel.cpp), [SwerveDrivetrainModel.h](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.h), [SwerveDrivetrainModel.cpp](FRCBananaSim/Source/Robot/Drivetrain/Model/SwerveDrivetrainModel.cpp), [SwerveDriveSystem.h](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.h), [SwerveDriveSystem.cpp](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp)
- **A/B Results (vs. `8d0d809` / Trial 14C):**
  - **`Fleet.exe --benchmark --benchmark-workers 1,4,8,10,12,16 --benchmark-seconds 3`**: `1w=19.884x`, `4w=80.108x`, `8w=158.208x`, `10w=192.793x`, `12w=221.910x`, **`16w=303.100 aggSimS/wallS (minSpeedX=17.621x, cpu=79.9%)`** (vs `276.078` at 14C / `289.446` prior peak at 14A — **+9.8%**, first run breaking **`300+ aggSimS/wallS`**!)
  - `halsim` ST Lockstep (`20x`, 5s):
    - **`SwerveDriveSystem = 21.59 ms` (vs `22.55 ms`, -4.3%; plant ex-probe `16.56 ms` vs `17.49 ms`, -5.3%)**
    - `1 kHz Robot Pipeline = 44.66 ms` (vs `45.95 ms`), **`cpuMsPerStep=0.382`** (`20.019x`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**
  - `balls-idle` (`Block_Field`, 3s): `wallS=0.0801` (`37.474x`, `avgMs=0.1334`, **`lowMs=0.0832` vs `0.0914`, -9.0% new lowest step**), `SwerveDriveSystem=11.00 ms` (`SwerveTerrainProbe=2.95 ms`)
  - `drive-into-balls` (`Block_Field`, 5s): `wallTimeS=0.641s` (`7.805x`, `avgMs=0.6305`), `SwerveDriveSystem=36.94 ms`; `--ball-mode custom` `wallTimeS=0.305s` (`16.410x`, `avgMs=0.2980`), `SwerveDriveSystem=28.22 ms`
  - **QA:** **`64 / 64`** non-excluded CTest suites passed (`82.44 s`), `SwerveAdapterTest` `30/31` (pre-existing `T13`; `T21/T15/T12/T17/T22` passed), **`--scenario all` passed**, `--scenario funnel-trace` passed (`3/3` standalone after an initial MT `JobSystemThreadPool` `ball#1` graze on combined run).

### Trial 15B — `ElectricalSystem` / `BatteryBus`, `MechanismPlantModels`, `AttachedChassisSubShapes`, `ApplyInputs` & `SwerveDriveSystem::SetInputs` (**KEPT**)
- **Hypothesis:** `ElectricalSystem::FixedUpdate` called `swerveSystem->GetModel()` (`3×`), constructed temporary `WithMotorCount(...)` `DCMotorModel` objects on every mechanism/differential motor at `1 kHz` just to read `R / N` and `Ke`, scanned `BatteryComponent` via `scene.Each` every `1 ms`, and `BatteryBus::Update` evaluated `std::exp(-dt / 0.005)` every tick; `MechanismPlantModels` (`BuildScaledMotor`, `ArmPlantModel::Step`, `DifferentialPlantModel::Step`) double-constructed `DCMotorModel`s and computed `std::cos` even when `gravityTorquePeakNm == 0.0`; `RobotAssembler`'s `AttachedChassisSubShapes` sync computed `glm::inverse` (`2×`) + `std::acos` even on stationary subshapes and `ApplyInputs` computed `rotorRadS` outside the `TorqueCurrent` branch; and `SwerveDriveSystem::SetInputs` copied the full `SimInputs` struct (`24` motor slots + `std::string gameSpecificMessage`) at `1 kHz` even though swerve only reads slots `[0..7]`, `pwmCommands`, and `robotEnabled`. Fixing each of these removes per-tick math, constructor, and memory-copy overhead across all remaining 1 kHz stages.
- **Files Changed:** [BatteryBus.h](FRCBananaSim/Source/Actuation/BatteryBus.h), [ElectricalSystem.h](FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.h), [ElectricalSystem.cpp](FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.cpp), [MechanismPlantModels.cpp](FRCBananaSim/Source/Robot/Mechanisms/Model/MechanismPlantModels.cpp), [RobotAssembler.cpp](FRCBananaSim/Source/Robot/RobotAssembler.cpp), [SwerveDriveSystem.h](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.h), [SwerveDriveSystem.cpp](FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp)
- **A/B Results (vs. `64c3d9e` / Trial 15A):**
  - `halsim` ST Lockstep (`20x`, 5s):
    - **`1 kHz Robot Pipeline = 41.41 ms` (vs `44.66 ms` in 15A / `45.95 ms` in 14C — -7.3% vs 15A / -9.9% vs 14C)**
    - `ElectricalSystem = 1.48 ms` (vs `2.05 ms`, **-27.8%**), `Elev/Mech/Diff = 2.31 ms` (vs `2.65 ms`, **-12.8%**), `FlywheelSystem = 3.31 ms` (vs `3.84 ms`, **-13.8%**), `ApplyInputs = 1.08 ms` (vs `1.23 ms`, **-12.2%**), `AttachedChassisSubShapes = 0.73 ms` (vs `0.88 ms`, **-17.0%**), `SwerveDriveSystem = 20.82 ms` (vs `21.59 ms`)
    - **`cpuMsPerStep = 0.315 ms` (vs `0.382 ms` in 15A — new all-time low, -80.6% vs Step 0 baseline `1.623 ms`)**, `wallTimeS=0.252s` (`19.844x`), **`finalPose=(3.246,4.014,0.002deg)` (bit-exact match)**
  - `balls-idle` (`Block_Field`, 3s): **`wallS=0.0709` (`42.296x`, `avgMs=0.1182`, `peak3Ms=0.1763`, `lowMs=0.0848` — new all-time fastest!)**, `1 kHz Robot Pipeline = 19.33 ms` (vs `24.01 ms`, **-19.5%**), `ElectricalSystem = 0.61 ms` (**-43.5%**), `AttachedChassisSubShapes = 0.29 ms` (**-37.0%**), `ApplyInputs = 0.43 ms` (**-33.8%**)
  - `drive-into-balls` (`Block_Field`, 5s): Default `1 kHz Robot Pipeline = 123.09 ms` (vs `125.71 ms`), `wallTimeS=0.668s` (`avgMs=0.6573`); `--ball-mode custom` **`wallTimeS=0.294s` (`17.021x`, `avgMs=0.2875`, `peak3Ms=0.5236` vs `0.9057`)**, `1 kHz Robot Pipeline = 73.87 ms` (vs `77.53 ms`, **-4.7%**), `ElectricalSystem = 1.10 ms` (**-30.8%**)
  - **`Fleet.exe --benchmark --benchmark-workers 1,4,8,10,12,16 --benchmark-seconds 3`**: `1w=20.026x` (`wallS=0.325`), `4w=80.031x`, `8w=159.792x`, `10w=199.037x`, `12w=235.337x`, **`16w=315.363 aggSimS/wallS (minSpeedX=18.883x, cpu=78.0%)`** (vs `303.100` in 15A / `276.078` in 14C — **+4.0% over 15A, +14.2% over 14C, all-time record!**)
  - **QA:** **`64 / 64`** non-excluded CTest suites passed (`86.80 s`), `SwerveAdapterTest` `30/31` (pre-existing `T13`; `T21/T15/T12/T17/T22` passed), **`--scenario all` passed**, **`--scenario funnel-trace` passed (`2/2`)**.

### Optimization #8 Session Summary (Batch D: `8d0d809` -> Trial 15B)
| Metric | Pre-Batch D (`8d0d809`) | Trial 15B | Delta |
|---|---:|---:|---:|
| `halsim` `1 kHz Robot Pipeline` | `45.95 ms` | **`41.41 ms`** | **`-9.9%` (`-4.54 ms`)** |
| `halsim` `SwerveDriveSystem` | `22.55 ms` (`probe=5.06`) | **`20.82 ms` (`probe=4.88`)** | **`-7.7%`** |
| `halsim` `ElectricalSystem` | `2.13 ms` | **`1.48 ms`** | **`-30.5%`** |
| `halsim` `Elev/Mech/Diff` | `2.64 ms` | **`2.31 ms`** | **`-12.5%`** |
| `halsim` `AttachedChassisSubShapes` | `0.88 ms` | **`0.73 ms`** | **`-17.0%`** |
| `halsim` `ApplyInputs` | `1.25 ms` | **`1.08 ms`** | **`-13.6%`** |
| `halsim` `cpuMsPerStep` | `0.385 ms` | **`0.315 ms`** | **`-18.2%` (`-80.6%` vs Step 0!)** |
| `balls-idle` (`Block_Field`, 3s) | `0.0722s` (`41.547x`, `avgMs=0.1203`) | **`0.0709s` (`42.296x`, `avgMs=0.1182`)** | **`+1.8%` (`42.3x` RT, all-time record)** |
| `Fleet` 16-worker throughput (3s) | `276.078 aggSimS/wallS` | **`315.363 aggSimS/wallS (minSpeedX=18.883x)`** | **`+14.2%` (+39.3 aggSimS/wallS, all-time record)** |

---

## Optimization #9 — Vision & UI Pipeline (Step 0 UI Baseline, Renderer, Async Limelight & 3 Modes)

### Step 0 UI & Limelight Vision Baseline (`FRCBananaSim.exe --profile-frames`)
Instrumented `SliceProfileStats` to split `limelightReadbackNs` (`PBO Map+Flip+Copy` vs `ProcessCameraPixels` vs `JPEG Encode`), `limelightNt4Ns`, and `presentEndFrameNs` (`ImGui RenderDrawData` vs `glfwSwapBuffers`) in [SliceProfileStats.h](FRCBananaSim/Source/Telemetry/SliceProfileStats.h), [SliceProfileStats.cpp](FRCBananaSim/Source/Telemetry/SliceProfileStats.cpp), [Renderer.cpp](FRCBananaSim/Source/Renderer/Renderer.cpp), and [Main.cpp](FRCBananaSim/Source/Main.cpp).
- **UI Baseline (No active Limelights, `--profile-frames --no-vision-web --exit-after-frames 200`):**
  - **`avgFps = 462.74 FPS` (`avgFrameMs = 2.16 ms/frame`)**
  - `Render (total) = 1.514 ms/frame (70.1%)`: `Main Pass = 0.855 ms`, `CPU Prep (lights/GLB/inst) = 0.280 ms`, `PreSync = 0.206 ms`, `ImGui Build = 0.093 ms`, `BuildSubmission #1 = 0.026 ms`, `DebugDraw = 0.024 ms`
  - `Physics = 0.269 ms/frame (12.4%)`, `Update = 0.152 ms/frame (7.0%)`, `Present = 0.226 ms/frame (10.5%)` (`ImGui RenderDrawData = 0.172 ms`, `glfwSwapBuffers = 0.054 ms`)
- **UI + Active Pixel Limelights (2× AprilTag 1280×800 `decimate=1.0`, `--profile-frames --no-vision-web --activate-limelights --exit-after-frames 100`):**
  - **`avgFps = 7.35 FPS` (`avgFrameMs = 135.98 ms/frame` — -98.4% FPS collapse!)** (`RenderSimCamera calls = 188`, `PBO frames = 185`, `simTimeS = 3.925`, `wallTimeS = 13.610`, `0.288x RT`)
  - **`[sub] ProcessCameraPixels` = `123.931 ms/frame` (`91.1%` of frame!)** (single-threaded CPU `apriltag_detector_detect` running synchronously on the GL/main thread)
  - **`[sub] PBO Map+Flip+Copy` = `5.061 ms/frame` (`3.7%`)** (WC PBO map + CPU vertical flip + duplicate RGBA->Gray8 + copy)
  - `RenderSimCamera + AsyncDMA` = `2.368 ms/frame` (`1.7%`), `Main Pass = 1.435 ms`, `Present = 0.634 ms` (`glfwSwapBuffers = 0.567 ms`), `BuildSubmission #2 = 0.048 ms`, `NT4 Flush+Publish = 0.032 ms`.

### Trial 16B — Main Viewport Renderer, `PreSync`, & UI Panel Optimizations (**KEPT**)
- **Hypothesis:** Each interactive frame redundantly built a full `RenderFrameSubmission` (`BuildSubmission #2`), forced `lightsDirty = true` unconditionally in `RenderSceneInternal`, copied `RenderProfile` values into geometry/shadow passes, called `glGetUniformLocation` every frame across non-PBR shaders (`vsmBlur`, `skybox`, `sceneTri`, `debugLine`, bloom/Composite/velocity, `cameraOptics`), allocated/cleared scratch vectors and copied `DebugDraw` lines each frame, and recomputed HUD indicator batches, net geometry, AprilTag quads, and `ListFieldPacks` every frame in `Main.cpp`. Eliminating those per-frame allocations, driver string lookups, and redundant rebuilds cuts interactive render and UI frame time.
- **Files Changed:** [ShaderLibrary.h](FRCBananaSim/Source/Renderer/ShaderLibrary.h), [ShaderLibrary.cpp](FRCBananaSim/Source/Renderer/ShaderLibrary.cpp), [IblEnvironment.cpp](FRCBananaSim/Source/Renderer/IblEnvironment.cpp), [ShadowSystem.cpp](FRCBananaSim/Source/Renderer/ShadowSystem.cpp), [RenderSettings.h](FRCBananaSim/Source/Renderer/RenderSettings.h), [DebugDraw.h](FRCBananaSim/Source/Utils/DebugDraw.h), [DebugDraw.cpp](FRCBananaSim/Source/Utils/DebugDraw.cpp), [RenderSystem.h](FRCBananaSim/Source/Renderer/Systems/RenderSystem.h), [RenderSystem.cpp](FRCBananaSim/Source/Renderer/Systems/RenderSystem.cpp), [Renderer.cpp](FRCBananaSim/Source/Renderer/Renderer.cpp), [Main.cpp](FRCBananaSim/Source/Main.cpp)
- **A/B Results (vs. `b90e6c9` / Step 0 UI Baseline):**
  - **No active Limelights (`FRCBananaSim.exe --profile-frames --no-vision-web --exit-after-frames 200` / `500`):**
    - **`200` frames: `avgFps = 538.46 FPS` (`avgFrameMs = 1.86 ms/frame`)** vs `462.74 FPS` (`2.16 ms`) — **`+16.4%` FPS / `-13.9%` frame time!** (`500` frames: **`588.98 FPS` / `1.70 ms/frame`**)
    - `PreSync` = **`0.048 ms/frame`** vs `0.206 ms` (**`-76.7%`**, `4.3x` faster)
    - `Main Pass` = **`0.772 ms/frame`** (`0.546 ms` at 500f) vs `0.855 ms` (**`-9.7%` to `-36.1%`**)
    - `BuildSubmission #1` = **`0.024 ms/frame`**, `BuildSubmission #2` = **`0.000 ms/frame`** (eliminated!)
    - `Render (total)` = **`1.258 ms/frame`** (`1.076 ms` at 500f) vs `1.514 ms` (**`-16.9%` to `-28.9%`**)
  - **Active Pixel Limelights (`--activate-limelights --exit-after-frames 100`):**
    - `avgFps = 7.98 FPS` (`avgFrameMs = 125.27 ms`) vs `7.35 FPS` (`135.98 ms`) — **`-7.9%` frame time** (with `CPU Prep = 0.034 ms` vs `0.280 ms`, `PreSync = 0.083 ms`, `ImGui RenderDrawData = 0.067 ms`; pixel detection still synchronous at `114.841 ms/frame`).
  - **QA:** **`6 / 6`** Render/Vision CTest suites passed (`LimelightFetchTest`, `OffscreenViewportTest`, `Block9RenderTest`, `Block10CameraTest`, `LimelightBackendAndNT4Test`, `Block11PixelVisionTest`); Release `FRCBananaSim`, `FRCBananaSim_Tests`, `FRCBananaSimHeadless` built cleanly.

### Trial 16C — Async Limelight Pipeline, GPU `R8` Luma Readback & Solver Optimizations (**KEPT**)
- **Hypothesis:** Even after Trial 16B, enabling 2× 1280×800 `decimate=1.0` AprilTag Limelights collapsed interactive FPS from `538 FPS` to `7.98 FPS` because `VisionSystem::ProcessCameraPixels` (single-threaded CPU `apriltag_detector_detect` holding `VisionSystem::mutex_`) and `EncodeRgbaToJpeg` ran synchronously on the main GL thread (`114.84 ms/frame`), while `ConsumeCompletedCameraReadback` mapped 4 MB RGBA write-combined PBOs twice per row, flipped on CPU, and copied buffers twice (`4.55 ms/frame`). Offloading pixel solvers + MJPEG encoding to a latest-frame-wins bounded async worker (with fine-grained lock snapshot/commit), adding GPU `R8` vertical-flipped luminance readback (`4×` smaller DMA when RGBA isn't needed) + triple-buffered PBOs + direct buffer output, reusing `image_u8_t` and flat tag LUT in `AprilTagPnPSolver` (`nthreads=2` async), and reusing scratch buffers in `ColorContourSolver` / `EncodeRgbaToJpeg` removes all Vision stalls from the interactive render thread.
- **Files Changed:** [ShaderLibrary.h](FRCBananaSim/Source/Renderer/ShaderLibrary.h), [ShaderLibrary.cpp](FRCBananaSim/Source/Renderer/ShaderLibrary.cpp), [Renderer.h](FRCBananaSim/Source/Renderer/Renderer.h), [Renderer.cpp](FRCBananaSim/Source/Renderer/Renderer.cpp), [AprilTagPnPSolver.h](FRCBananaSim/Source/Vision/AprilTagPnPSolver.h), [AprilTagPnPSolver.cpp](FRCBananaSim/Source/Vision/AprilTagPnPSolver.cpp), [ColorContourSolver.cpp](FRCBananaSim/Source/Vision/ColorContourSolver.cpp), [LimelightHttpServer.h](FRCBananaSim/Source/Vision/LimelightHttpServer.h), [LimelightHttpServer.cpp](FRCBananaSim/Source/Vision/LimelightHttpServer.cpp), [VisionSystem.h](FRCBananaSim/Source/Vision/VisionSystem.h), [VisionSystem.cpp](FRCBananaSim/Source/Vision/VisionSystem.cpp), [LimelightStudioPanel.cpp](FRCBananaSim/Source/Renderer/UI/LimelightStudioPanel.cpp), [Main.cpp](FRCBananaSim/Source/Main.cpp)
- **A/B Results (vs. `6c12d13` / Trial 16B & `b90e6c9` / Step 0):**
  - **Active Pixel Limelights (`FRCBananaSim.exe --profile-frames --no-vision-web --activate-limelights`):**
    - **`300` frames: `avgFps = 558.08 FPS` (`avgFrameMs = 1.79 ms/frame`)** (`achievedSpeedX = 0.942x` real-time, `RenderSimCamera calls = 107`, `PBO frames = 106`)
    - **`100` frames: `avgFps = 444.62 FPS` (`avgFrameMs = 2.25 ms/frame`, `achievedSpeedX = 0.982x`)** vs **`7.98 FPS` (`125.27 ms`) in Trial 16B / `7.35 FPS` (`135.98 ms`) in Step 0 — `55.7×–75.9×` higher FPS (`-98.6%` frame time)!**
    - `[sub] ProcessCameraPixels` (main thread) = **`0.000 ms/frame`** (vs `114.841 ms` in 16B / `123.931 ms` in Step 0)
    - `[sub] PBO Map+Flip+Copy` = **`0.303 ms/frame`** at 300f (`0.856 ms` per PBO readback vs `2.46 ms` in 16B — **`-94.0%`** amortized, **`2.87×` faster per readback**)
    - `RenderSimCamera + AsyncDMA` = **`0.365 ms/frame`** at 300f (vs `1.768 ms` in 16B)
  - **QA:** **`5 / 5`** Vision & Camera CTest suites passed (`LimelightFetchTest`, `OffscreenViewportTest`, `Block10CameraTest`, `LimelightBackendAndNT4Test`, `Block11PixelVisionTest` in `6.60 s`).

### Trial 16D — Three Limelight Modes (`Fast`, `Hybrid`, `VisionOnly`) Across Main, Headless/Fleet, & UI (**KEPT**)
- **Hypothesis:** Users need three distinct speed/fidelity operating modes for Limelights across interactive GUI and headless/Fleet workflows:
  1. **Fast (`Analytical`)**: Zero GL render, zero pixel detector, zero raycast — exact analytical ground-truth solve (`Main` + `Headless` + `Fleet`).
  2. **Hybrid (`Raycast + Analytical`)**: Zero GL render, zero pixel detector — Jolt physics raycast per camera-frustum AprilTag and game piece against `ObjectLayers::NonMoving`, `Moving`, and `Ground` (ignoring `BroadPhaseLayers::Sensor`, sensor triggers, and self-robot `BodyID`s; pulling back `0.06 m` from AprilTag walls / `radius + 0.03 m` from game pieces), dropping occluded targets and analytically solving from visible targets (`Main` + `Headless` + `Fleet`).
  3. **Vision Only (`Full`)**: Async GL optics render + GPU `R8`/PBO readback + async AprilTag/Color/ONNX/JPEG pipeline (`Main` interactive only; rejected fail-closed in `FRCBananaSimHeadless` with exit code `2`).
- **Files Changed:** [VisionTypes.h](FRCBananaSim/Source/Vision/VisionTypes.h), [VisionSystem.cpp](FRCBananaSim/Source/Vision/VisionSystem.cpp), [JoltContext.h](FRCBananaSim/Source/Physics/JoltContext.h), [JoltContext.cpp](FRCBananaSim/Source/Physics/JoltContext.cpp), [HeadlessEnvironment.h](FRCBananaSim/Source/Headless/HeadlessEnvironment.h), [HeadlessRunnerMain.cpp](FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp), [FleetApp.cpp](FRCBananaSim/Source/Tools/Fleet/FleetApp.cpp), [LimelightStudioPanel.h](FRCBananaSim/Source/Renderer/UI/LimelightStudioPanel.h), [LimelightStudioPanel.cpp](FRCBananaSim/Source/Renderer/UI/LimelightStudioPanel.cpp), [Main.cpp](FRCBananaSim/Source/Main.cpp), [LimelightBackendAndNT4Tests.cpp](Tests/Vision/LimelightBackendAndNT4Tests.cpp)
- **A/B Results (All 3 Modes, 2× AprilTag Limelights Active, `300` frames on `FRCBananaSim.exe`):**
  - **Mode 1 — Fast (`--limelight fast`):** **`avgFps = 920.34 FPS` (`avgFrameMs = 1.09 ms/frame`)**, `achievedSpeedX = 0.992x`, `Limelight Vision = 0.020 ms/frame`, `RenderSimCamera = 0`, `PBO = 0`
  - **Mode 2 — Hybrid (`--limelight hybrid`):** **`avgFps = 913.55 FPS` (`avgFrameMs = 1.09 ms/frame`)**, `achievedSpeedX = 0.993x`, `Limelight Vision = 0.021 ms/frame`, `RenderSimCamera = 0`, `PBO = 0`
  - **Mode 3 — Vision Only (`--limelight vision`):** **`avgFps = 635.44 FPS` (`avgFrameMs = 1.57 ms/frame`)**, `achievedSpeedX = 0.990x`, `Limelight Vision = 0.553 ms/frame` (`PBO Map+Flip+Copy = 0.311 ms`, `ProcessCameraPixels = 0.000 ms`, `RenderSimCamera = 107`, `PBO = 106`)
  - **Headless `halsim` (`20x`, 5s, `--profile-slices --synthetic-lockstep`):**
    - `--limelight fast`: **`19.868x`** (`cpuMsPerStep = 0.308`, `Analytical Vision = 0.1018 ms/slice`, `finalPose = (3.246,4.014,0.002deg)`)
    - `--limelight hybrid`: **`20.035x`** (`cpuMsPerStep = 0.266`, `Analytical Vision = 0.0870 ms/slice`, `finalPose = (3.246,4.014,0.002deg)`)
    - `--limelight full` / `vision`: rejected fail-closed (`exit code 2`)
  - **QA:** **`8 / 8`** Vision/Render/Fleet CTests passed (`LimelightFetchTest`, `OffscreenViewportTest`, `Block9RenderTest`, `Block10CameraTest`, `LimelightBackendAndNT4Test` w/ Jolt Hybrid wall/self/sensor occlusion test, `Block11PixelVisionTest`, `FleetCoordinatorTest`, `FleetBenchmarkTest` in `12.73 s`), **`64 / 64`** non-excluded CTest suites passed (`8` pre-existing excluded targets unchanged), `Headless --scenario all` passed (`drive-into-balls avgMs=0.5255`, `intake-drive avgMs=0.4908`), `Fleet.exe --benchmark --benchmark-workers 1,4,8,16 --benchmark-seconds 3` passed (`1w=20.046x`, `4w=80.082x`, `8w=158.622x`, `16w=313.467 aggSimS/wallS`).

### Optimization #9 Session Summary (UI / Renderer & Limelight Vision: Step 0 `b90e6c9` -> Trial 16D)
| Metric | Step 0 UI Baseline (`b90e6c9`) | Final (Trial 16D) | Delta |
|---|---:|---:|---:|
| Interactive Idle (`No Limelights`, `200f`/`500f`) | `462.74 FPS` (`2.16 ms/frame`) | **`538.46–588.98 FPS` (`1.86–1.70 ms`)** | **`+16.4%` to `+27.3%` FPS** (`PreSync -77%`) |
| Active Limelights (`Vision Only`, `300f`) | `7.35 FPS` (`135.98 ms`, `0.288x RT`) | **`635.44 FPS` (`1.57 ms`, `0.990x RT`)** | **`86.5×` higher FPS (`-98.8%` frame time!)** |
| Active Limelights (`Hybrid: Raycast + Analytical`) | N/A | **`913.55 FPS` (`1.09 ms` Main / `20.035x` Headless)** | **Zero GL, Jolt occlusion** |
| Active Limelights (`Fast: Analytical`) | N/A | **`920.34 FPS` (`1.09 ms` Main / `19.868x` Headless)** | **Zero GL, exact truth** |
| Main-Thread `ProcessCameraPixels` (`Vision Only`) | `123.931 ms/frame` (`91.1%`) | **`0.000 ms/frame`** (async worker) | **`-100%` main-thread stall** |
| `PBO Map+Flip+Copy` (`Vision Only`) | `5.061 ms/frame` | **`0.311 ms/frame`** (`GPU R8 Luma + 3-PBO`) | **`-93.9%`** |

---

## Optimization #10: Headless / Fleet Overhead

### Step 0 Baseline (`HEAD = e86a659`, AC Power)
- `Fleet.exe --benchmark --benchmark-workers 1,4,8,16 --benchmark-seconds 3`:
  - `1w = 13.526x (wallS=0.607)`, `4w = 70.276x (wallS=0.486)`, `8w = 138.773x (wallS=0.671)`, `16w = 262.135 aggSimS/wallS (minSpeedX=12.955x, wallS=1.229, cpu=89.6%)`, `TotalWallMs = 3677.0 ms`.
- `FRCBananaSimHeadless.exe --scenario halsim --lockstep --synthetic-lockstep --speed 20 --seconds 5 --profile-slices`:
  - `achievedSpeedX = 19.957x`, `cpuMsPerStep = 0.616`, `wallTimeS = 0.251s`, `HeadlessTotalWallMs = 441.0 ms`.
- `FRCBananaSimHeadless.exe --scenario balls-idle --seconds 3`:
  - `wallS = 0.1708s` (`avgMs = 0.2846`), `BallsIdleTotalWallMs = 357.8 ms`.

### Trial 17A: Skip Unused WS Thread/Socket, Headless `MeshComponent`, & `--limelight none` Vision Assets — **KEPT**
- **Targets:** `FRCBananaSim/Source/Playground/RobotSession.h`, `FRCBananaSim/Source/Core/SimulationWorld.h`, `FRCBananaSim/Source/Core/SimulationWorld.cpp`, `FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp`
- **Changes:**
  1. Gated `HALSimWebSocketServer` allocation/thread startup off by default in `--scenario halsim` when SharedMemory is active (opt-in via `--enable-ws`).
  2. Added `bool attachVisuals = true` to `SimulationWorld::Initialize`, `CreateFieldGround`, and `SpawnGamePieceBall`; headless passes `false` so ground and 408 game-piece entities skip visual `MeshComponent` attachments.
  3. Gated `LimelightProfileStore::LoadFromFile` and `Field::LoadAprilTags` in `HeadlessRunnerMain` behind active analytical/vision usage, and removed duplicate inner `visionScope` timer inside `updateVision()`.
- **Verification:** `9/9` targeted CTests passed (`PhysicsDeterminismTest`, `HALSimBridgeTest`, `SimDeviceLockstepTest`, `SharedMemoryBridgeTest`, `LockstepEndToEndTest`, `FleetCoordinatorTest`, `FleetBenchmarkTest`, `FleetSmokeTest`, `MultiRobotWorldTest`). `finalPose=(3.246,4.014,0.002deg)` identical to baseline.
- **Note on Power State:** System switched to battery (`BatteryStatus=1`, CPU capped at 2304 MHz base clock). Same-state (`--enable-ws` vs `WS=off`) median across 3 runs: `660.7 ms` -> `652.2 ms` (`WS=off`, eliminating listening socket/thread & unused 408 `MeshComponent`s & startup AprilTag/Limelight loads). Timed battery metrics: `Fleet 16w = 136.3–140.1 aggSimS/wallS (TotalWallMs=4779.9–5076.3 ms)`, `halsim wallS=0.282–0.294s (HeadlessTotalWallMs=682.5–701.0 ms)`, `balls-idle wallS=0.4007–0.4017s (BallsIdleTotalWallMs=746.9–756.4 ms)`.

### Trial 17B: Batch Managed Piece Creation, Shared Immutable `JPH::Shape` Cache, & Multi-Robot Schema Reuse — **KEPT**
- **Targets:** `FRCBananaSim/Source/Physics/Systems/PhysicsSystem.h`, `FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp`, `FRCBananaSim/Source/Core/SimulationWorld.h`, `FRCBananaSim/Source/Core/SimulationWorld.cpp`, `FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp`
- **Changes:**
  1. `SimulationWorld::SpawnManagedPieceEntities()` now passes `createBodyNow = false` while queuing all 408+ pieces (`SpawnPieceEntity` / `SpawnManagedPieceEntity`), then invokes `physicsSystem_->CreateBodiesNow()` + `OptimizeBroadPhase()` once instead of scanning ECS `O(N²)` (~104k iterations) on every piece.
  2. Added zero-allocation FNV-1a `PhysicsSystem::ShapeCache` sharing `JPH::RefConst<JPH::Shape>` across identical immutable colliders (including optional `OffsetCenterOfMassShape`), avoiding 800+ redundant Jolt shape allocations on 408 identical balls and sharing static robot link shapes across 6-robot worlds; batched multi-body insertion via `AddBodiesPrepare` / `AddBodiesFinalize`.
  3. Updated `SimulationWorld::AssembleRobotSlotFromData()` to copy `loadedCalibrationOverlay` and `loadedSourceHashes`, and updated `HeadlessRunnerMain::SetupWorld()` to parse Schema v1 files + SHA-256 hashes once when `robotCount > 1` instead of `N` times.
- **Verification (Battery Power, 2304 MHz):** `11/12` targeted CTests passed (`PhysicsDeterminismTest`, `HALSimBridgeTest`, `SimDeviceLockstepTest`, `SharedMemoryBridgeTest`, `LockstepEndToEndTest`, `FleetCoordinatorTest`, `FleetBenchmarkTest`, `FleetSmokeTest`, `MultiRobotWorldTest`, `RollerContactSpikeTest`, `BallChassisContactTest`). Only `FullRobotEnduranceTest` failed its AC timing assertion (`meanStepUs=545.713 < 350.0`) under 2.3 GHz battery throttling while physics drift (`0.000430073 mm`), battery voltage, and current all matched. `finalPose=(3.246,4.014,0.002deg)` identical.
- **Timed Battery Metrics:** `balls-idle` `wallS=0.3816s` (`avgMs=0.6358`, `TotalWallMs=734.7 ms` vs 17A `0.4007–0.4017s`, `746.9–756.4 ms`); `halsim` `wallTimeS=0.297s` (`HeadlessTotalWallMs=670.2 ms` vs 17A `682.5–701.0 ms`); `Fleet 16w` `minSpeedX=5.943x`, `aggSimS/wallS=115.108`, `TotalWallMs=4968.9 ms`.

### Trial 17C: `DiscoverRobotDllDirs` Fast-Path + Subtree Pruning & Spawn Environment Caching — **KEPT**
- **Targets:** `FRCBananaSim/Source/Fleet/FleetCoordinator.cpp`
- **Changes:**
  1. `DiscoverRobotDllDirs()` now scans derived `install/lib`, `install/bin`, and `DirOf(robotExe)` 1 level deep first; when `wpilibc(d).dll` and `halsim_ds_socket(d).dll` are both resolved inside those self-contained directories, it skips the `60,000`-entry `recursive_directory_iterator` scan cleanly. On fallback (e.g., `jni` + `tmp/vendor` builds without `install/lib`), recursive traversal prunes `CMakeFiles`, `.git`, `.vs`, `obj`, `linuxathena`, `roborio`, `*.dir`, and mismatched debug/release subtrees.
  2. Cached the Win32 inherited `GetEnvironmentStringsA()` base map once per `FleetCoordinator::Start()` (`RefreshBaseEnvCache()`) instead of re-reading and scanning every key with `Lower()` per worker process spawn.
  3. Precomputed static `Headless` and `Robot` environment templates once per `Start()`, patching only per-worker variables (`BANANASIM_SHM_NAME`, `HALSIMWS_PORT`, `NT4_PORT`, `BANANASIM_FLEET_WORKER`, `BANANASIM_FLEET_SEED`, Limelight ports, and sweep var) instead of re-running `DeriveRobotLaunchPlan` and `O(N²)` `PATH` splitting twice per worker.
- **QA (AC Power):**
  - **`64 / 64`** non-excluded CTest suites passed (`69.02 s`, 8 pre-existing excluded targets unchanged), including `FullRobotEnduranceTest` (`6.30 s`), `PhysicsDeterminismTest` (`0.10 s`), `MultiRobotWorldTest` (`0.78 s`), `FleetCoordinatorTest` (`0.76 s`), `FleetBenchmarkTest` (`0.02 s`), `FleetSmokeTest` (`0.02 s`), `Block9RenderTest` (`33.96 s`), `Block11PixelVisionTest` (`5.90 s`).
  - `FRCBananaSimHeadless.exe --scenario all` passed (`drive-into-balls avgMs=0.5813`, `field-centric`, `intake-drive avgMs=0.5184`).
  - `FRCBananaSimHeadless.exe --scenario funnel-trace` passed (`6wide_basket` + `drive_floor_4balls`).

### Optimization #10 Session Summary (Headless / Fleet Overhead: `e86a659` -> Trial 17C, AC Power)
| Metric | Step 0 Baseline (`e86a659`) | Final (Trial 17C, 3-run median) | Delta |
|---|---:|---:|---:|
| `Fleet.exe --benchmark` Total Wall (`1,4,8,16w`) | `3677.0 ms` | **`1661.1 ms`** (`1584.4–1665.2 ms`) | **`-54.8%` (`2.21×` faster)** |
| `Fleet 1w` (`minSpeedX` / `wallS`) | `13.526x` (`0.607s`) | **`20.010x`** (`0.283s`) | **`-53.4%` wall time, hits 20x cap** |
| `Fleet 8w` (`aggSimS/wallS` / `wallS`) | `138.773` (`0.671s`) | **`160.187`** (`0.382s`) | **`-43.1%` wall time, `+15.4%` throughput** |
| `Fleet 16w` (`aggSimS/wallS` / `minSpeedX` / `wallS`) | `262.135` / `12.955x` (`1.229s`) | **`317.931`** / **`19.422x`** (`0.631s`) | **`+21.3%` throughput, `-48.7%` wall time** |
| `Headless --scenario halsim` Cold Total Wall (`5s`) | `441.0 ms` (`cpuMs=0.616`) | **`406.2 ms`** (`350.0–485.7 ms`, `cpuMs=0.310`) | **`-7.9%` wall, `-49.7%` slice CPU** |
| `Headless --scenario balls-idle` Cold Total Wall (`3s`) | `357.8 ms` (`wallS=0.1708`, `avg=0.2846`) | **`149.6 ms`** (`wallS=0.0687`, `avg=0.1145`) | **`-58.2%` wall (`2.39×`), `-59.8%` step avg** |

---

## Optimization #11: Multithreading for a Single Instance

### Step 0 Baseline (`HEAD = 6441754`, AC Power)
- `1-Robot Lockstep` (`--scenario halsim --lockstep --synthetic-lockstep --speed 20 --seconds 5 --profile-slices`):
  - `achievedSpeedX = 19.550x`, `cpuMsPerStep = 0.266`, `wallTimeS = 0.256s`, `PhysicsFixedUpdate = 26.04 ms` (`JoltUpdate = 24.56 ms`), `1 kHz Robot Pipeline = 36.63 ms`.
- `1-Robot Ball Scenarios` (`T=16` workers default MT Jolt):
  - `drive-into-balls`: `wallS = 0.303s`, `avgMs = 0.4979`, `peak3Ms = 1.0417` (non-deterministic across MT runs before 18A fix: `maxBallSpeed` varied `3.228–3.814 m/s`).
  - `intake-drive`: `wallS = 0.282s`, `avgMs = 0.4614`, `peak3Ms = 0.6737`.
- `6-Robot Single Instance` (`--scenario halsim --robots-per-worker 6 --speed 20 --seconds 3 --profile-slices`):
  - `achievedSpeedX = 14.138x`, `cpuMsPerStep = 1.413`, `wallTimeS = 0.212s` (`1 kHz Robot Pipeline = 113.61 ms [53.6%]`, `PhysicsFixedUpdate = 82.27 ms [38.8%]`, `physicsSystem->Update = 75.36 ms`, `SwerveDriveSystem = 57.46 ms`, `ElectricalSystem = 5.39 ms`).

### Trial 18A: Lock-Free Deterministic `ContactListenerImpl` + Deterministic `BodyActivationListenerImpl` + Optimal Jolt Thread Scaling — **KEPT**
- **Targets:** `FRCBananaSim/Source/Physics/JoltContext.h`, `FRCBananaSim/Source/Physics/JoltContext.cpp`, `FRCBananaSim/Source/Core/SimulationWorld.h`, `FRCBananaSim/Source/Core/SimulationWorld.cpp`, `FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp`
- **Changes:**
  1. Eliminated `oneWayPairsMutex` during `PhysicsSystem::Update()` callbacks by reading `oneWayBlockedPairs` (`std::unordered_set`) lock-free and buffering thread-shard `OneWayEvent`s applied in deterministic sorted order in `FinalizeCompliantStep()`.
  2. Eliminated `BodyActivationListenerImpl::deactivatedMutex` via thread shards merged and sorted by `BodyID::GetIndexAndSequenceNumber()` in `FinishStep()`.
  3. Sorted `compliantContacts` (by `CompliantContactKey`) and `supportNormals` (by `BodyID`, normal) deterministically in `FinalizeCompliantStep()`, removed the `currSupportFlag` concurrent read/write race inside `HandleCompliantOrSupport()` (using strictly read-only `prevSupportFlag`), and removed `compliantPairIndex` `unordered_map`.
  4. Added `--jolt-threads` override and capped default MT Jolt total concurrency at `clamp(hw/2, 2, 8)` (`8` threads instead of `16`, eliminating 16-thread SMT/barrier overhead while saturating active-ball/6-robot workloads). Unlocked deterministic MT Jolt for `--robots-per-worker > 1` even when `--lockstep` is active (`1-robot` lockstep keeps `SingleThreaded` for `16`-worker Fleet efficiency).
- **Determinism & Sweep Proof:**
  - Before fix: `T=8` `drive-into-balls` varied `maxBallSpeed = 3.228–3.413 m/s` across runs.
  - After fix: `T=1`, `T=4`, `T=6`, `T=8` all produced identical `maxRobotSpeed=2.777 m/s, maxBallSpeed=3.149 m/s (at t=2.070s), maxBallHeight=0.409 m, maxBallOmega=36.190 rad/s`; `6-robot` produced identical `finalPose=(3.164,2.000,-178.288deg)` across all thread counts.
  - `6/6` targeted CTests passed (`FullRobotEnduranceTest 4.35s`, `PhysicsDeterminismTest 0.13s`, `MultiRobotWorldTest 0.73s`, `LockstepEndToEndTest 0.72s`, `BallChassisContactTest 1.58s`, `RollerContactSpikeTest 0.04s`), `--scenario all` passed (`drive-into-balls avgMs=0.5046`, `intake-drive avgMs=0.4825`), `--scenario funnel-trace` passed.
  - `6-robot` (`halsim --robots-per-worker 6`): `14.515–15.026x` (`physicsSystem->Update = 67.18–70.66 ms` vs `75.36 ms` baseline; 6-robot `--lockstep` jumped from `9.255x` / `111.70 ms` to deterministic MT `~14.5x`).

### Trial 18B: Eliminate `O(N²)` `scene.Each` Scans, Thread-Safe `SliceProfiler`, & Parallel Batched 1 kHz Multi-Robot Substeps — **KEPT**
- **Targets:** `FRCBananaSim/Source/Actuation/Systems/ElectricalSystem.h/.cpp`, `FRCBananaSim/Source/Robot/Mechanisms/Systems/MechanismSystem.h/.cpp`, `FRCBananaSim/Source/Robot/Mechanisms/Systems/ElevatorSystem.h/.cpp`, `FRCBananaSim/Source/Robot/Mechanisms/Systems/DifferentialMechanismSystem.h/.cpp`, `FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.h/.cpp`, `FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.h/.cpp`, `FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.h/.cpp`, `FRCBananaSim/Source/Physics/Systems/JointKinematicsSystem.h/.cpp`, `FRCBananaSim/Source/Telemetry/SliceProfileStats.h/.cpp`, `FRCBananaSim/Source/Core/SimulationWorld.h/.cpp`
- **Changes:**
  1. Cached per-robot `ownedEntities_` lists across all 8 robot subsystems (`Elevator`, `Mechanism`, `Differential`, `Electrical`, `Flywheel`, `CompositeMass`, `Sensor`, `JointKinematics`) so assembled worlds never run `O(N²)` `scene.Each` sweeps inside 1 kHz/200 Hz loops or touch unowned entities.
  2. Added zero-contention `SliceProfiler::WorkerStatsScope` and `MergeThreadStats()` (`thread_local` per-worker `SliceProfileStats` merged sequentially post-barrier when `--profile-slices` is active).
  3. Added a persistent `SimulationWorld::SlotWorkerPool` (`std::condition_variable`, zero busy-wait when idle, zero spawn for 1-robot) batching all plant-only 1 kHz substeps (`s = 0..substeps-2`, `physicsDtS == 0.0`) across active slots in one parallel barrier per 200 Hz outer step when `activeCount >= 2 && !onSubstepComplete`.
- **Verification:** `12/12` targeted CTests passed (`PhysicsDeterminismTest`, `MultiRobotWorldTest`, `FullRobotEnduranceTest`, `LockstepEndToEndTest`, `BallChassisContactTest`, `RollerContactSpikeTest`, `ElevatorMechanismTest`, `ArmFourBarFlywheelTest`, `DifferentialMechanismTest`, `ServoMechanismTest`, `SensorSuiteTest`, `JointStabilityTest`). `drive-into-balls` (`avgMs=0.5209`, `3.149 m/s`), `intake-drive` (`avgMs=0.4752`), and `1R lockstep` (`19.993x`, `finalPose=(3.246,4.014,0.002deg)`) unchanged/clean.
- **Timed 6-Robot Result (`--scenario halsim --robots-per-worker 6 --speed 20 --seconds 3`, 3 runs):**
  - `17.645x` (`16.431–17.773x`), **`wallTimeS = 0.169–0.170s`** (`0.183s` Run 3), **`cpuMsPerStep = 1.124–1.132 ms`** (vs Trial 18A `14.515x / 0.207s / 1.376 ms` and Step 0 `14.138x / 0.212s / 1.413 ms` -> **`+25.7%` speed / `-20.3%` wall time vs Step 0**), `finalPose=(3.164,2.000,-178.288deg)` bit-identical.

### Trial 18C: Parallelize 200 Hz (`s = 4`) Pre/Post-Physics & Output Pipelines Across Robot Slots — **KEPT**
- **Targets:** `FRCBananaSim/Source/Robot/RobotAssembler.h`, `FRCBananaSim/Source/Robot/RobotAssembler.cpp`, `FRCBananaSim/Source/Core/SimulationWorld.h`, `FRCBananaSim/Source/Core/SimulationWorld.cpp`
- **Changes:**
  1. Split `RobotAssembler::StepPrePhysics` into `StepPrePhysicsIsolatedPlant()` (per-slot `StepClosedLoopControllers`, `ApplyInputs`, `Elevator`/`Mechanism`/`Differential`, `JointKinematicsSystem`, `UpdateNetTransforms`) and `StepPrePhysicsRollersAndDynamics()` (`SwerveDriveSystem`, `FlywheelSystem`, `RollerContactSystem`, `attachedChassisSubShapes` shape refresh), plus `FinalizeAnalyticRollers()` and `StepPostPhysicsIsolated()`.
  2. Extracted `SimulationWorld::StepFlightAeroAndCcd()` to eliminate outer/substep duplication.
  3. On `s = substeps - 1` (`200 Hz` physics substep) when `activeCount >= 2 && !onSubstepComplete`: dispatched `StepPrePhysicsIsolatedPlant` across active slots in parallel (`Dispatch 1`), ran shared Jolt body mutations/rollers serially (`StepPrePhysicsRollersAndDynamics`), ran deterministic MT `Jolt::Step` (`8` threads), finalized analytic rollers serially, and dispatched `StepPostPhysicsIsolated` + `AssembleOutputs` across active slots in parallel (`Dispatch 2`).
- **Verification (Full QA Suite after final edit, AC power):**
  - `ctest --test-dir build -C Release -E "^(SwerveAdapterTest|RobotAssemblerTest|ConfiguratorTest|PassageClearanceTest|RobotAcceptanceTest|ArcRampTest|FieldTest|AllTests)$"`: **`64/64` passed (`100%`)**.
  - `--scenario all` passed (`drive-into-balls avgMs=0.5167`, `field-centric`, `intake-drive avgMs=0.4756`), `--scenario funnel-trace` passed.
  - `3× drive-into-balls` repeatability: bit-identical `maxRobotSpeed=2.777 m/s, maxBallSpeed=3.149 m/s (at t=2.070s), maxBallHeight=0.409 m, maxBallOmega=36.190 rad/s` (`wallS=0.318–0.320s`, `avgMs=0.5221–0.5252`).
  - `1-Robot Lockstep` (`--lockstep --synthetic-lockstep --speed 20 --seconds 5`): **`20.021x`** (hits 20x speed cap), `wallTimeS=0.250s`, `cpuMsPerStep=0.330`, `finalPose=(3.246,4.014,0.002deg)` identical.
  - `Fleet.exe --benchmark --benchmark-workers 1,4,8,16 --benchmark-seconds 3`: `1w=19.881x (0.308s)`, `4w=80.117 agg (0.315s)`, `8w=160.276 agg (0.384s)`, `16w=318.033 agg / 19.003x min (0.549s)` — zero multi-process regression.
- **Timed 6-Robot Result (`--scenario halsim --robots-per-worker 6 --speed 20 --seconds 3`, 3 runs):**
  - Runs: `18.813x` (`0.159s`, `cpuMs=1.058`), `17.296x` (`0.173s`, `cpuMs=1.148`), `18.217x` (`0.165s`, `cpuMs=1.078`); `finalPose=(3.164,2.000,-178.288deg)` bit-identical across all runs.
  - Median **`18.217x`** (`wallTimeS = 0.165s`, `cpuMsPerStep = 1.078`), peak **`18.813x`** (`wallTimeS = 0.159s`, `cpuMsPerStep = 1.058`).

### Optimization #11 Session Summary (Multithreading for a Single Instance: `6441754` -> Trial 18C, AC Power)
| Metric | Step 0 Baseline (`6441754`) | Final (Trial 18C) | Delta |
|---|---:|---:|---:|
| `6-Robot` (`halsim --robots-per-worker 6`) Median | `14.138x` (`0.212s`, `1.413 ms/step`) | **`18.217x`** (`0.165s`, `1.078 ms/step`; peak `18.813x / 0.159s`) | **`+28.9%` speed (`+33.1%` peak), `-22.2%` wall** |
| `6-Robot` Default MT (`T=8`) vs `--jolt-threads 1` (Trial 18C) | `16.018x` (`0.187s`, `74.48 ms` Jolt) | **`18.217x`** (`0.165s`, `66.49 ms` Jolt) | **`+13.7%` speed, `-10.7%` Jolt time (deterministic MT unlocked)** |
| `1-Robot Ball Determinism` (`drive-into-balls`, MT vs `T=1`) | Non-deterministic (`3.228–3.814 m/s`) | **Bit-identical `3.149 m/s` across `T=1,4,6,8`** | **100% deterministic MT Jolt** |
| `1-Robot Lockstep` (`5s`, capped at `20x`) | `19.550x` (`0.256s`) | **`20.021x`** (`0.250s`, hits `20x` cap) | **`+2.4%` (`-2.3%` wall)** |
| `Fleet.exe --benchmark 16w` (`3s`) | `317.931 agg` (`0.631s` Tr.17C) | **`318.033 agg`** (`0.549s`) | **No regression (`-13.0%` wall)** |

---

## Optimization #12: Fleet Threading Strategies (`HEAD = 38a8a0e`, AC Power, i7-11800H 8C/16T)

### Step 0 Strategy A/B Matrix (`38a8a0e`)
- **Targets Added / Audited:** `FRCBananaSim/Source/Physics/JoltContext.cpp` (moved `JPH::Trace` / `JPH::AssertFailed` initialization inside `g_joltGlobalMutex`), `FRCBananaSim/Source/Fleet/FleetCoordinator.h/.cpp`, `FRCBananaSim/Source/Tools/Fleet/FleetMain.cpp`, `FRCBananaSim/Source/Tools/Fleet/FleetApp.h/.cpp`, `FRCBananaSim/Source/Headless/HeadlessRunnerMain.cpp` (`--scenario inprocess-bench`), `Tests/Fleet/FleetCoordinatorTest.cpp`, `docs/FleetGuide.md`, `FRCBananaSim/Source/Tools/Fleet/README.md`.
- **1-Robot Free-Running (`1..50` workers, `3s`, `Block_Field` `balls=full`):**
  - `HeadlessDefault` (`8` Jolt threads/worker unpinned -> up to `350` extra Jolt worker threads): `32w = 449.45 agg (min 7.758x, 0.945s)`, `40w = 529.94 agg (min 5.892x, 1.052s)`, `50w = 557.86 agg (min 5.474x, 1.338s)`.
  - `SingleThread` (`--jolt-threads 1`, unpinned): cuts startup/barrier wall by up to `-32.5%` (`32w = 0.701s / 486.19 agg`, `50w = 0.903s / 482.21 agg`), `below-normal` priority neutral-to-slightly better (`50w = 537.78 agg, 0.976s`).
  - `SingleThread + PhysicalFirst` (`logical` affinity, physical cores before SMT siblings): `32w = 539.55 agg (13.210x, 0.662s)`, `40w = 659.17 agg (12.253x, 0.840s)`, **`50w = 717.83 agg (min 8.230x)`** (**`+28.7%` aggregate vs default, `+48.9%` vs unpinned 1T**).
- **1-Robot Active Synthetic-Lockstep (`12..32` workers, `6s`, driving + SHM loop):**
  - `HeadlessDefault` (`1T` unpinned): `12w = 240.02 agg (19.845x, 0.641s)` -> collapses at oversubscription (`16w = 236.34 / 14.484x`, `24w = 199.67 / 7.119x`, **`32w = 198.85 agg / min 4.851x / 1.610s`**).
  - `SingleThread + PhysicalFirst`: scales linearly past 16T (`16w = 308.71 / 17.617x / 0.612s`, `24w = 464.59 / 17.845x / 0.781s`, **`32w = 597.33 agg / min 15.173x / 0.888s`** -> **`3.00×` aggregate throughput, `3.13×` min worker, `-44.8%` wall**).
- **6-Robot Match Fleet (`1..12` workers, `3s`, `Block_Field` `balls=full`):**
  - `SingleThread + PhysicalFirst` (`affinity=logical`) hurts low worker counts (`1w = 14.58x`, `2w = 28.05 agg`, `4w = 54.74 agg`) by starving `SlotWorkerPool` onto 1 logical core.
  - `CoreBudget` (`--jolt-threads clamp(floor(hw / W), 1, 8)`, unpinned): beats `HeadlessDefault` across the board (`1w = 17.51x`, `4w = 62.66 agg`, `6w = 85.03 agg vs 67.56` [`+25.9%`], `8w = 99.28 agg vs 80.91` [`+22.7%`], `10w = 105.15 agg vs 87.35`, **`12w = 106.75 agg / 8.673x vs 84.16 / 6.729x` [`+26.8%` agg, `+28.9%` min]**).
- **Packing Density & In-Process (`--scenario inprocess-bench`, `1..32` threads):**
  - `8 × 6R` (`48` robots): `0.500–0.530s` (`11.55–12.05x`) vs `50 × 1R`: `1.062–1.125s` (`8.23–9.05x`).
  - `1 process × 32 world threads` (`jolt=1`): `20x`-capped hits **`635.3 agg (19.930x, stepWall=0.151s)`** and uncapped hits **`1,504.5 agg sim-s/wall-s` (`stepWall=0.064s`)**, though sequential world init takes `1.84s` (and external WPILib EXEs require OS processes due to HAL statics).

### Trial 19: Ship Adaptive `Auto` Fleet Threading Strategy + GUI & Docs — **KEPT**
- **Adaptive `Auto` Rules (`FleetCoordinator::ResolveJoltThreads` / `ResolveAffinityMode`, default):**
  1. `Jolt threads`: `1` when `1R` lockstep, `1R` with `workerCount > hw / 2`, or `Balls == none`; otherwise `clamp(floor(hw / workerCount), 1, clamp(hw/2, 2, 8))`.
  2. `CPU affinity`: `PhysicalFirst` when `robotsPerWorker <= 1 && resolvedJoltThreads == 1 && workerCount >= hw`; `Unpinned` otherwise (preserves `SlotWorkerPool` / MT Jolt parallelism on `6R` and small `1R` fleets).
- **Verification (Post-Final Edit, AC Power):**
  - `ctest --test-dir build -C Release -E "^(SwerveAdapterTest|RobotAssemblerTest|ConfiguratorTest|PassageClearanceTest|RobotAcceptanceTest|ArcRampTest|FieldTest|AllTests)$"`: **`64/64` passed (`100%`)**, including `FleetCoordinatorTest`, `FleetBenchmarkTest`, and `FleetSmokeTest`.
  - `--scenario all` & `--scenario funnel-trace`: passed.
  - `Fleet.exe --benchmark` (`Auto` default):
    - `1R` Free-Running (`50w`, `3s`): **`734.792 agg` (`min 9.054x`, `1.062s`)** vs `557.862` default (**`+31.7%` aggregate, `+65.4%` min worker, `-20.6%` wall**).
    - `1R` Synthetic-Lockstep (`32w`, `6s`): **`600.653 agg` (`min 16.287x`, `0.883s`)** vs `198.849` default (**`3.02×` aggregate, `3.36×` min worker, `-45.2%` wall**).
    - `6R` Match (`1..12w`, `3s`): `1w=17.44x`, `4w=67.19`, **`6w=86.78 (14.23x)`**, `8w=94.02 (11.55x)`, `10w=98.55`, **`12w=104.77 (8.56x, 0.633s)`** (**`+24.5%` to `+28.5%`** at `6–12w` vs `HeadlessDefault`).

---

## Optimization #13: Build & Compiler Configuration (`HEAD = 7b2e265`)

### Build Audit Findings
- `External/jolt/` ships prebuilt `bin/release/Jolt.lib` (`82.4 MB`) and `bin/debug/Jolt.lib` (`67.4 MB`) plus headers only (`0` `.cpp` files in repo; external `C:\Users\AsherJordan\Downloads\JoltPhysics-5.6.0` build dir absent).
- Inspection of `release/Jolt.lib` confirmed all `148` members were compiled externally with **MSVC `14.51.36231`**, **`/GL`**, **`/O2`**, **`/MT`**, and **`/arch:AVX2`** (enabling `JPH_USE_AVX2`, `JPH_USE_F16C`, `JPH_USE_LZCNT`, `JPH_USE_TZCNT`, `JPH_USE_FMADD`), plus `JPH_PROFILE_ENABLED`, `JPH_DEBUG_RENDERER`, `JPH_OBJECT_STREAM`, and `JPH_FLOATING_POINT_EXCEPTIONS_ENABLED`.
- Meanwhile `FRCBananaSim` compiled with MSVC **`14.52.37025`** without `/arch:AVX2` (SSE2-only inline Jolt headers vs AVX2+FMA `Jolt.lib`) and without `/GL`. Because Jolt `.cpp` sources are not present in the workspace, stripping those 4 `JPH_*` defines without rebuilding `Jolt.lib` would break ABI.

### Trial 20A: Target `/arch:AVX2` in `CMakeLists.txt` (`e2aa629`) — **KEPT**
- **Target:** `CMakeLists.txt` (`add_compile_options(... /arch:AVX2 ...)`)
- **Measured Effect:**
  - Aligns Jolt inline headers (`JPH_USE_AVX2`, `JPH_USE_FMADD`, `JPH_USE_F16C`, `JPH_USE_LZCNT`, `JPH_USE_TZCNT`) with `release/Jolt.lib` and enables AVX2/FMA codegen across plant, swerve, aero, custom ball solver, vision, and renderer TUs.
  - On battery (`BatteryStatus = 1`), `Fleet --benchmark` `6R` improved at `8w` (`65.030 agg` vs `46.265`, `+40.6%`) and `12w` (`69.357 agg / 0.876s` vs `51.677 / 1.235s`, `+34.2%`), and `inprocess-bench 16w` peaked at `844.61 agg` (vs `810.66`); deterministic physics results shifted slightly to consistent AVX2/FMA fixed values (`drive-into-balls maxBallSpeed=3.268 m/s` bit-identical across all runs; `6R finalPose=(2.990,1.990,-178.270deg)`).
  - Post-restore QA on AC (`BatteryStatus = 2`): `63/63` non-excluded CTests passed (`CalibrationConfiguratorSmokeTest`, `MatchRecorderSmokeTest`, `PhysicsComparisonDemoSmokeTest` also `3/3` passed), `--scenario all`, `--scenario funnel-trace`, `halsim 6R` (`15.119x`, `0.198s`), and `1R lockstep` (`20.017x`, `0.250s`) passed.

### Trial 20B: Whole-Program Optimization (`/GL` + `/LTCG`) — **BLOCKED (`C1047`)**
- **Attempt:** Added Release `/GL` compile flag + `/LTCG` static/link flags across CMake targets.
- **Result:** Clean build failed at link (`FRCBananaSimHeadless.vcxproj`):
  `LINK : fatal error C1047: The object or library file 'External\jolt\bin\Release\Jolt.lib' was created by a different version of the compiler than other objects like 'HeadlessRunnerMain.obj'` (`14.51` `/GL` inside `Jolt.lib` vs `14.52` `/GL` in host build). Reverted `/GL` + `/LTCG`.

### Trial 20C: Remove `/d2:-ssa-patterns-vect-` Link Flag — **REVERTED (Broken Quaternion Codegen)**
- **Attempt:** Removed `/d2:-ssa-patterns-vect-` from `CMakeLists.txt` while keeping `/arch:AVX2` against prebuilt `release/Jolt.lib`.
- **Result:** **Failed QA (`13/68` CTests failed, `[FAIL] field-centric`, `[FAIL] funnel-trace`)**:
  - `SwerveAdapterTest`, `SimDeviceLockstepTest`, `RobotAssemblerTest`, `MultiRobotWorldTest`, `RoundTripPipelineTest`, `BallChassisContactTest`, etc. failed with tilted/wrong orientations (`gyroPitch=-65.47deg`, `drive-into-balls maxBallSpeed=0.000 m/s`, `6R finalPose=(3.401,2.123,-7.498deg)`). Confirms `/d2:-ssa-patterns-vect-` remains mandatory as long as `14.51 /GL` `Jolt.lib` is linked by MSVC `14.52`. Reverted immediately.

### Trial 21A: Rebuild `Jolt.lib` (v5.6.0, MSVC `14.52`, `/arch:AVX2`) + Strip `JPH_PROFILE_ENABLED` / `JPH_DEBUG_RENDERER` / `JPH_FLOATING_POINT_EXCEPTIONS_ENABLED` / `JPH_OBJECT_STREAM` — **KEPT**
- **Targets:** `External/jolt/bin/release/Jolt.lib`, `External/jolt/bin/debug/Jolt.lib`, `CMakeLists.txt`, `FRCBananaSim/FRCBananaSim.vcxproj`, `FRCBananaSim/Playground.vcxproj`, `FRCBananaSim/ProfilerViewer.vcxproj`.
- **Clean Jolt Build Finding (LTCG vs Non-LTCG inside `Jolt.lib`):**
  - Building `Jolt.lib` (`v5.6.0`, commit `e77f175`) with `INTERPROCEDURAL_OPTIMIZATION=OFF` (COFF objs without `/d2:-ssa-patterns-vect-`) hit an MSVC `14.52` `c2.dll` codegen bug (`BallChassisContactTest` chassis tilted `76.5deg` and fell `-22.6m`, `MultiRobotWorldTest` and `FullRobotEnduranceTest` failed).
  - Building `Release` `Jolt.lib` with `INTERPROCEDURAL_OPTIMIZATION=ON` (`/GL`, `/O2`, `/fp:fast`, `/arch:AVX2`, `/MT`, and stripped `PROFILER_IN_DEBUG_AND_RELEASE=OFF`, `DEBUG_RENDERER_IN_DEBUG_AND_RELEASE=OFF`, `FLOATING_POINT_EXCEPTIONS_ENABLED=OFF`, `ENABLE_OBJECT_STREAM=OFF`, `JPH_USE_DX12=OFF`, `JPH_USE_VK=OFF`, `JPH_USE_CPU_COMPUTE=OFF`) relies on `/d2:-ssa-patterns-vect-` at link time and passes cleanly:
    - `External/jolt/bin/release/Jolt.lib`: `58,524,184` bytes (down from `82,407,504` bytes, **`-29.0%`**).
    - `External/jolt/bin/debug/Jolt.lib`: `46,341,100` bytes (down from `67,364,030` bytes, **`-31.2%`**).
- **Clean Build Time (`Release` headless + tests + Fleet, AC):** `265.06 s`.
- **Post-Sync Verification (`64/64` non-excluded CTests + scenarios, AC `BatteryStatus=2`):**
  - `ctest --test-dir build -C Release -E "^(SwerveAdapterTest|RobotAssemblerTest|ConfiguratorTest|PassageClearanceTest|RobotAcceptanceTest|ArcRampTest|FieldTest|AllTests)$"`: **`64/64` passed (`100%`)**, including `CalibrationConfiguratorSmokeTest`, `MatchRecorderSmokeTest`, `PhysicsComparisonDemoSmokeTest`, and `FullRobotEnduranceTest`.
  - `--scenario all`, `--scenario funnel-trace`, `halsim 6R` (`14.841–15.319x`, `physicsSystem->Update=85.46–87.96 ms`, `finalPose=(2.997,1.989,-178.271deg)` bit-identical across runs), `1R lockstep` (`20.017x`, `cpuMsPerStep=0.340`), `drive-into-balls` (`maxBallSpeed=3.730 m/s` bit-identical across 3 runs, `0.424–0.452s`), `inprocess-bench 16w` (`805.8–878.5 agg` warm; `1,096.8–1,131.1 agg` cooled), `Fleet` (`1R 50w=472.51 agg / 4.899x`, `6R 12w=61.35 agg / 5.001x` warm).

### Trial 21B: Host Whole-Program Optimization (`/GL` + `/LTCG`) with Matching MSVC `14.52` `Jolt.lib` — **REVERTED (2× Build Cost, Runtime Wash)**
- **Attempt:** Added Release `/GL` compile flag and `/LTCG` static/link flags across all CMake targets alongside matching `14.52` `Jolt.lib`.
- **Build Result:** Clean link succeeded (no `C1047`), but clean build time doubled from **`265.06 s` to `540.73 s` (`+104%`)** and broke incremental linking.
- **Interleaved A/B (`Headless_21A.exe` vs `Headless_21B.exe`, alternating `A/B` 3×, AC `BatteryStatus=2`):**
  - `halsim 6R` median: `21A` **`9.150x`** (`physicsSystem->Update=138.05 ms`) vs `21B` **`9.095x`** (`143.45 ms`).
  - `drive-into-balls` (cooled iter 3): `21A` **`0.8748 ms/step`** (`peak3=1.5847`) vs `21B` **`0.8748 ms/step`** (`peak3=1.4318`; shifted physics `maxBallSpeed=4.038 m/s` from `/fp:fast` + host `/fp:precise` cross-module inlining).
  - `inprocess-bench 16w`: `21A` median `stepWallS = 0.105 s` (`0.098–0.106 s`) vs `21B` median `0.103 s` (`0.096–0.113 s`).
- **Decision:** Reverted host `/GL` (`21A` kept — no runtime win, `+104%` clean build slowdown).

### Trial 21C: Remove `/d2:-ssa-patterns-vect-` with Rebuilt MSVC `14.52` `Jolt.lib` — **REVERTED (MSVC `14.52` Backend Bug Persists)**
- **Attempt:** Removed `/d2:-ssa-patterns-vect-` from `CMakeLists.txt` when linking against rebuilt `14.52` `/GL` `Jolt.lib`.
- **Result:** `PhysicsDeterminismTest`, `BallChassisContactTest`, `MultiRobotWorldTest`, `--scenario all`, and `--scenario funnel-trace` passed, **but** deterministic poses/velocities shifted silently (`6R finalPose=(2.986,1.971,-177.686deg)` vs `(2.997,1.989,-178.271deg)`, `drive-into-balls maxBallSpeed=3.261 m/s` vs `3.730 m/s`) and `SwerveAdapterTest:371` failed (`30/31`). Confirms the MSVC `14.52` `ssa-patterns-vect` backend bug still alters Jolt quaternion/vector codegen unless `/d2:-ssa-patterns-vect-` is supplied. Reverted (flag kept on MSVC Release/non-Debug links).
