# FRC Simulation — Block 8 Implementation Plan (Field, Scoring, Practice/Match Modes, Multi-Robot, & Fleet Benchmark)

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

---

### Component 1: Shared-Memory Protocol v4, WebSocket Parity, & 2027 SystemCore DS Support

Upgrades transport boundaries to carry full Driver Station state (match time, alliance station, FMS attached, match type, game-specific message) and deterministic lockstep handshaking for Fleet mode.

#### [MODIFY] [SimControlBoundary.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Control/SimControlBoundary.h)
- Extend `SimInputs` with full DS telemetry fields (preserving existing defaults):
  ```cpp
  enum class AllianceStation : uint8_t {
      Red1 = 0, Red2 = 1, Red3 = 2,
      Blue1 = 3, Blue2 = 4, Blue3 = 5,
      Unknown = 255
  };
  enum class MatchType : uint8_t {
      None = 0, Practice = 1, Qualification = 2, Elimination = 3
  };
  // Inside SimInputs:
  bool testMode = false;
  bool eStopped = false;
  bool dsAttached = false;
  bool fmsAttached = false;
  bool matchTimeValid = false;
  AllianceStation allianceStation = AllianceStation::Unknown;
  MatchType matchType = MatchType::None;
  std::string gameSpecificMessage; // e.g., "R" or "B" in 2026 REBUILT
  ```

#### [MODIFY] [SharedMemoryProtocol.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Bridge/SharedMemoryProtocol.h)
- Bump `kVersion = 4` and `kMappingName = "Local\\BananaSimSharedStateV4"`.
- Add DS flags and fields to `CommandFrame`:
  - `kDsMatchTimeValid = 1U << 5`, `kDsFmsAttached = 1U << 6`, `kDsGameDataValid = 1U << 7`
  - `double matchTime = -1.0;` (DS-reported time in seconds; negative if unknown/disabled)
  - `uint8_t allianceStation = 255;` (`0..5` = Red1..Blue3)
  - `uint8_t matchType = 0;` (`MatchType`)
  - `char gameSpecificMessage[16]{};`
- Add lockstep coordination fields to `State` (outside `CommandFrame`/`FeedbackFrame` so 1 kHz motor loops stay zero-overhead when lockstep is disabled):
  - `std::atomic<uint32_t> lockstepEnabled{0};` (`1` when extension booted with `BANANASIM_LOCKSTEP=1`)
  - `std::atomic<uint64_t> simStepRequestSeq{0};` (incremented by BananaSim to advance robot code by `simStepDurationNs`)
  - `std::atomic<uint64_t> simStepDurationNs{20000000ULL};` (e.g., 5 ms or 20 ms step slice)
  - `std::atomic<uint64_t> clientStepAckSeq{0};` (incremented by `halsim_bananasim` once `HALSIM_StepTiming` finishes and fresh commands are published)

#### [MODIFY] [BananaSimHALSimExtension.cpp](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Extension/BananaSimHALSimExtension.cpp)
- **Configurable SHM name** for multi-robot & Fleet isolation:
  - Read `BANANASIM_SHM_NAME` environment variable on `OpenSharedMemory()`. If unset, default to `kMappingName` (`Local\BananaSimSharedStateV4`); on POSIX map `"/" + sanitizedName`.
- **Full DS Symbol Resolution** (best-effort `Resolve()` so any missing symbol degrades safely):
  - `HALSIM_GetDriverStationMatchTime` (`double(*)()`)
  - `HALSIM_GetDriverStationAllianceStationId` (`int32_t(*)()`) — maps WPILib `HAL_AllianceStationID` (`kRed1=1..kBlue3=6` or `0..5` depending on HAL enum; explicitly normalize `HAL_AllianceStationID` `1..6` → `0..5`, `0` → `Unknown=255`).
  - `HALSIM_GetDriverStationFmsAttached` (`int32_t(*)()`)
  - `HALSIM_GetMatchInfo` (`void(*)(HAL_MatchInfo*)`) — extract `gameSpecificMessage` (up to 15 chars) and `matchType`. (Verify exact `HAL_MatchInfo` struct layout against WPILib `2026.2.1` header `hal/DriverStationTypes.h` during implementation).
- **2027 FIRST Driver Station (SystemCore) Compatibility Layer**:
  - **DLL & Symbol Resolution:** Search both `wpiHal.dll`/`wpiHald.dll` and fallback `hal.dll`/`hald.dll` (and `.so` equivalents) in `Resolve()`, checking `HALSIM_GetDriverStationMatchTime`, `HALSIM_GetDriverStationAllianceStationId`, `HALSIM_GetDriverStationFmsAttached`, `HALSIM_GetMatchInfo`, and `HALSIM_PauseTiming`/`HALSIM_StepTiming`.
  - **Timing Unit Guard (`BANANASIM_STEP_UNIT=auto|us|ns`):** WPILib 2026 `HALSIM_StepTiming(uint64_t)` takes **microseconds**, whereas WPILib 2027 SystemCore standardizes HAL timestamps on **nanoseconds**. Expose explicit env override `BANANASIM_STEP_UNIT` alongside auto-detection so `StepTiming` advances exact sim slices on both 2026 and 2027 HALs.
  - **Coexistence with 2026 NI DS vs. 2027 FIRST DS:** Because `halsim_bananasim` only *reads* `HALSIM_GetDriverStation*` and never overwrites DS state:
    - **2026 NI FRC Driver Station (Practice Mode):** Teams include `wpi.sim.addDriverstation()` (`halsim_ds_socket`) + `halsim_bananasim` in their robot project.
    - **2027 FIRST Driver Station (Match Mode / SystemCore):** Legacy `halsim_ds_socket` is a no-op in 2027 Alpha 6+, where DS state arrives natively via WPILib's `/Dscomm/*` (`ProtobufControlData`) transport into HAL `DriverStationData` — `halsim_bananasim` reads those exact same HAL getters transparently. Document both setups in `Docs/SharedMemoryTransport.md` & `Docs/RobotIntegration.md`.
- **Lockstep Mode (`BANANASIM_LOCKSTEP=1`)**:
  - Resolve `HALSIM_PauseTiming`, `HALSIM_ResumeTiming`, `HALSIM_StepTiming`, `HALSIM_IsTimingPaused`.
  - When `BANANASIM_LOCKSTEP=1`: call `HALSIM_PauseTiming()`, set `g_state->lockstepEnabled.store(1)`, and run a dedicated `LockstepLoop()` waiting on `simStepRequestSeq > lastHandledSeq`:
    1. Apply latest `FeedbackFrame` into HAL (`ApplyFeedback`).
    2. Call `HALSIM_StepTiming(stepDelta)` (so robot periodic/notifiers/command scheduler execute deterministically for that slice).
    3. Poll PWM & flush `PublishCommandsLocked()`.
    4. Store `clientStepAckSeq.store(targetSeq)` so the waiting BananaSim worker advances immediately (zero 1 ms sleep overhead — enabling up to 30× speed).

#### [MODIFY] [SharedMemoryBridge.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Bridge/SharedMemoryBridge.h) & `SharedMemoryBridge.cpp`
- Expose `MatchTime()`, `MatchTimeValid()`, `GetAllianceStation()`, `FmsAttached()`, `GetMatchType()`, `GameSpecificMessage()`.
- Add lockstep host methods: `IsClientLockstepEnabled()`, `StepLockstepSync(uint64_t stepDurationNs, std::chrono::milliseconds timeout)`.
- Update `UpdateInputs` to populate `inputs.matchTime`, `inputs.matchTimeValid`, `inputs.allianceStation`, `inputs.fmsAttached`, `inputs.matchType`, `inputs.gameSpecificMessage`, `inputs.testMode`, `inputs.eStopped`, `inputs.dsAttached`.

#### [MODIFY] [HALSimWebSocketServer.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Bridge/HALSimWebSocketServer.h) & `HALSimWebSocketServer.cpp`
- Parse `>station` (`"Red1"`..`"Blue3"`), `>game_data` (string), `>match_time` (double), and `>fms` (bool) in `"DriverStation"` messages and expose them in `UpdateInputs` and `BridgeDiagnosticsSnapshot`.
- Add optional `StepLockstepSync` over WebSocket (`{"type":"SimStep","data":{"deltaUs":...}}`) for fallback robot processes when shared memory isn't used, while keeping Shared Memory as the primary high-speed Fleet IPC.

---

### Component 2: Season Packs, Engine `.glb` Rendering, Fusion Field Export, & Field Builder GUI

Moves `.glb` loading into the core engine, extends `FusionAddin` with a dedicated **Field Export** mode, introduces the `FieldManifest` schema (`FRCBananaPlant`), and builds the `FieldBuilder` GUI tool.

#### [NEW] `GlbMeshLoader.h` & `GlbMeshLoader.cpp` *(under `FRCBananaSim/Source/Renderer/`)*
#### [MODIFY] [DualViewport3D.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/CalibrationConfigurator/DualViewport3D.h) & `DualViewport3D.cpp`
- Extract the binary glTF 2.0 (`.glb`) parser & submesh data structure (`LoadedGlbModel` with positions, normals, indices, `baseColorFactor` per material/primitive, bounding box) out of `DualViewport3D.cpp` into `Renderer::GlbMeshLoader` (CPU-side parsing callable from both `Renderer` and `FieldBuilder` / headless bounds validation).
- Refactor `DualViewport3D` to call `Renderer::GlbMeshLoader` instead of keeping a private duplicate parser.

#### [MODIFY] [MeshComponent.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/Components/MeshComponent.h), [Renderer.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/Renderer.h) & `Renderer.cpp`, `RenderSystem.cpp`
- Add `PrimitiveShape::GlbMesh` (plus `std::string glbAssetPath` / cached handle) to `MeshComponent`.
- Add a GPU mesh cache (`LoadOrGetGlbModel(path)`) and a clean **basic lit shader** (single directional key light + sky/ground hemisphere ambient + per-primitive glTF `baseColorFactor` + optional wireframe/alpha tint) to `Renderer`. This renders the official field `.glb` visually in Block 8 while leaving Cook-Torrance PBR, shadow maps, and camera lens shaders cleanly for Blocks 9–10.

#### [NEW] `FieldSchema.h` & `FieldSchema.cpp` *(under `FRCBananaSim/Source/Field/`, linked into `FRCBananaPlant`)*
- Defines the Season Pack format (`Resources/Fields/<SeasonPack>/field.json`, schema `"1.0.0"`), using **WPILib Blue-Origin NWU** meters (`x` = Blue→Red length, `y` = South→North width, `z` = Up, `headingDeg` CCW from `+X`) converted via one shared `FieldCoords::WpiNwuToEngine()` helper so `field.json`, `apriltags.json`, PathPlanner coordinates, and Practice Mode `(X, Y, Heading)` match 1:1:
  ```json
  {
    "schemaVersion": "1.0.0",
    "seasonName": "REBUILT 2026",
    "gameRulesId": "rebuilt_2026",
    "fieldLengthM": 16.54,
    "fieldWidthM": 8.21,
    "coordinateFrame": "WPILibBlueOriginNWU",
    "visualGlb": "visual.glb",
    "aprilTagLayout": "apriltags.json",
    "fallbackStaticManifest": "",
    "carpetMaterial": "bilinear_carpet",
    "matchTiming": {
      "autoDurationS": 20.0,
      "postAutoGraceS": 3.0,
      "teleopDurationS": 140.0,
      "segments": [
        { "name": "Auto", "phase": "Auto", "startS": 0.0, "endS": 20.0, "rule": "BothActive" },
        { "name": "PostAutoGrace", "phase": "AutoGrace", "startS": 20.0, "endS": 23.0, "rule": "AutoGraceOnly" },
        { "name": "Transition", "phase": "Teleop", "startS": 23.0, "endS": 33.0, "rule": "BothActive" },
        { "name": "Shift1", "phase": "Teleop", "startS": 33.0, "endS": 58.0, "rule": "AutoWinnerInactive" },
        { "name": "Shift2", "phase": "Teleop", "startS": 58.0, "endS": 83.0, "rule": "AutoWinnerActive" },
        { "name": "Shift3", "phase": "Teleop", "startS": 83.0, "endS": 108.0, "rule": "AutoWinnerInactive" },
        { "name": "Shift4", "phase": "Teleop", "startS": 108.0, "endS": 133.0, "rule": "AutoWinnerActive" },
        { "name": "Endgame", "phase": "Endgame", "startS": 133.0, "endS": 163.0, "rule": "BothActive" }
      ]
    },
    "colliders": [
      { "name": "PerimeterWallNorth", "shape": "Box", "centerM": [8.27, 8.26, 0.25], "halfExtentsM": [8.32, 0.05, 0.25], "yawDeg": 0.0, "material": "polycarbonate" }
    ],
    "gamePieceTypes": [
      { "id": "fuel", "shape": "Sphere", "diameterM": 0.150, "massKg": 0.220, "friction": 0.65, "restitution": 0.35, "complianceK": 45000.0, "material": "game_piece_foam", "colorRgb": [1.0, 0.78, 0.10] }
    ],
    "pieceSpawns": [
      { "typeId": "fuel", "positionM": [8.27, 4.10, 0.08] }
    ],
    "scoringZones": [
      {
        "id": "blue_hub",
        "alliance": "Blue",
        "type": "PieceEntersZone",
        "shape": "Cylinder",
        "centerM": [4.62, 4.10, 1.83],
        "radiusM": 0.53,
        "halfHeightM": 0.30,
        "entryPlaneNormal": [0.0, 0.0, -1.0],
        "requireEntryDirection": true,
        "gatedByTimeline": true,
        "points": { "auto": 1, "teleop": 1, "endgame": 1 },
        "onScorePieceAction": "TeleportToExit",
        "exitPositionM": [4.0, 4.10, 0.40],
        "exitVelocityMps": [-1.5, 0.0, 0.2]
      },
      {
        "id": "blue_tower_l3",
        "alliance": "Blue",
        "type": "RobotInZone",
        "shape": "Box",
        "centerM": [1.05, 4.10, 1.00],
        "halfExtentsM": [0.75, 0.90, 1.00],
        "minRobotZHeightM": 0.76,
        "evalAtEndOfPhase": true,
        "gatedByTimeline": false,
        "points": { "auto": 15, "teleop": 0, "endgame": 30 }
      }
    ],
    "allianceStations": {
      "Blue1": { "xM": 3.50, "yM": 6.00, "headingDeg": 0.0 },
      "Blue2": { "xM": 3.50, "yM": 4.10, "headingDeg": 0.0 },
      "Blue3": { "xM": 3.50, "yM": 2.20, "headingDeg": 0.0 },
      "Red1":  { "xM": 13.04, "yM": 2.20, "headingDeg": 180.0 },
      "Red2":  { "xM": 13.04, "yM": 4.10, "headingDeg": 180.0 },
      "Red3":  { "xM": 13.04, "yM": 6.00, "headingDeg": 180.0 }
    }
  }
  ```

#### [MODIFY] [export_command.py](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FusionAddin/lib/fusion/export_command.py), `fusion_reader.py`, `mesh_reader.py`, `FRCBananaExporter.py`
- Add **Export Mode** selector in Fusion exporter dialog:
  1. `Robot Assembly (Full Physics + Sidecar)` (existing flow, unchanged).
  2. `Field Visuals (GLB + AprilTags, No Joints/Mass)` — traverses visible assembly occurrences (`isLightBulbOn` / `isVisible` pruning), skips `PhysicalProperties` inertia & joint-graph checks (no E230 single-root error), tessellates visual submeshes grouped by material/appearance into `visual.glb`, detects any occurrences named `AprilTag_<ID>` / `Tag_<ID>` to emit `detected_apriltags.json` in WPILib coordinates, and optionally writes static collider proxies only if the user checks *"Include static fallback manifest (last resort)"*.
- Add Python unit tests in `FusionAddin/tests/test_field_export.py`.

#### [NEW] `FieldBuilderApplication.cpp`, `FieldBuilderState.h`, `FieldBuilderState.cpp` *(under `FRCBananaSim/Source/Tools/FieldBuilder/`)*
- New executable target `FieldBuilder` in `CMakeLists.txt` (same Dear ImGui + GLFW + GLAD pattern as `SidecarConfigurator`, reusing `Renderer::GlbMeshLoader` for 3D backdrop display).
- **GUI Capabilities (zero JSON typing):**
  - **Season Pack Manager:** New / Open / Duplicate Season Pack under `Resources/Fields/<name>/`, load `visual.glb` backdrop, import WPILib `apriltags.json` (renders numbered AprilTag markers in 3D + populates field dimensions).
  - **Collider Authoring:** Add/move/rotate/scale Box, Cylinder, Capsule, and Ramp/Wedge static colliders snapped visually onto the `.glb` backdrop, `Mirror X` / `Mirror XY` symmetry buttons for Blue ↔ Red parity, assign material from `materials.json`, or attach a last-resort static `manifest.json` collider file.
  - **Scoring Zone & Rule Primitives Editor:** Add `PieceEntersZone` and `RobotInZone` boxes/cylinders, toggle directional entry plane arrow, configure Auto/Teleop/Endgame point values, `TeleportToExit` return chute vectors, `minRobotZHeightM` for climb zones, and timeline shift-gating flags.
  - **Game Piece Spawner Layout:** Place individual pieces or grids/lines (with mirror button) for `field.json` `pieceSpawns`.
  - **Match Timing & Alliance Station Editor:** Set `autoDurationS` (e.g., 20 s or 15 s), `postAutoGraceS`, `teleopDurationS`, named timeline segments (`AutoWinnerInactive`, `BothActive`, etc.), and Blue 1–3 / Red 1–3 starting poses.
  - **Live Validator:** Flags invalid/overlapping zones, missing timeline coverage, and out-of-bounds coordinates before saving `field.json`.
  - Keep `FieldBuilderState` decoupled from GLFW/OpenGL so `FieldBuilderTest` runs headlessly in `FRCBananaSim_Tests`.

---

### Component 3: Data-Driven Scoring Engine, `PieceManager`, & Match / Practice Controller

Implements `FieldLoader`, `PieceManager`, `ScoringEngine`, `IGameRulesHook`, and `MatchController` inside `SIM_RUNTIME_SOURCES` so windowed `FRCBananaSim`, headless `--headless` workers, and `FRCBananaSim_Tests` execute identical logic.

#### [NEW] `FieldLoader.h` & `FieldLoader.cpp` *(under `FRCBananaSim/Source/Field/`)*
- Discovers Season Packs in `Resources/Fields/` (selected via `--field <name|dir>`, `BANANASIM_FIELD`, `field=` in `banana_sim.cfg`, or HUD dropdown).
- Spawns carpet floor (`ObjectLayers::Ground`), field colliders (`BodyMotionType::Static`, `ObjectLayers::NonMoving`, `MaterialLibrary` material), visual `.glb` entity (`PrimitiveShape::GlbMesh`, no collider), optional static fallback manifest colliders, and AprilTag debug markers.

#### [NEW] `PieceManager.h` & `PieceManager.cpp` *(under `FRCBananaSim/Source/Field/`)*
- Owns the season's game piece pool (`std::vector<ManagedPiece>`).
- **Dynamic CCD & Sleeping:**
  - Configures `allowSleeping = true` at rest so stationary field pieces cost minimal solver time.
  - Wire `RigidBodyComponent::useCCD` + dynamic `bodyInterface.SetMotionQuality(bodyID, speed > ccdSpeedThresholdMps ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete)` in `PhysicsSystem` / `PieceManager::FixedUpdate` (default threshold `2.5 m/s`, plus always `LinearCast` while `Launched` / `Intaking`).
- **Pool & Reset:**
  - `ResetToStartingLayout()` clears any active robot `Stored`/`Engaged` piece bindings, wakes bodies, moves all pieces back to `field.json` `pieceSpawns` with zero velocity (`SetPositionAndRotation`), and recovers out-of-bounds pieces.
  - Preserves ad-hoc `SpawnBall()` in Practice Mode.

#### [NEW] `ScoringEngine.h`, `ScoringEngine.cpp`, & `GameRules.h` *(under `FRCBananaSim/Source/Field/`)*
- **Rule Primitives Evaluation (`200 Hz`):**
  - `PieceEntersZone`: tracks previous-tick vs current-tick piece center against zone Box/Cylinder volume and optional `entryPlaneNormal` (`dot(p_t - p_{t-1}, normal) > 0` plane crossing). Applies per-piece cooldown (`cooldownS`) and executes `onScorePieceAction` (`Despawn` / `TeleportToExit` / `Keep`).
  - `RobotInZone`: checks each `AssembledRobot` slot's chassis center + lowest wheel/link Z height (`minRobotZHeightM`) against climb/park zones (continuously or at phase end).
- **Timeline & Shift Gating:**
  - **Practice Mode:** every zone is always active; point values follow `DS == Auto ? zone.points.auto : zone.points.teleop`.
  - **Match Mode:** active `TimelineSegment` determines whether `Auto`, `AutoGrace`, `Teleop`, or `Endgame` points apply, and which alliance's zones are `Active` vs `Inactive` (`BothActive`, `AutoWinnerInactive`, `AutoWinnerActive`, `AutoGraceOnly`). Tracks `autoWinner` from Auto fuel/point count (with seeded tiebreak).
- **`IGameRulesHook` Extension Point:** Optional C++ hook registered by `gameRulesId` (e.g., `"rebuilt_2026"`) for custom tiebreakers, ranking points, or multi-step game logic beyond primitives.
- **Scoreboard & Event Log:** Exposes `BlueScore`, `RedScore`, per-phase breakdown, per-zone breakdown, active/inactive hub status, and timestamped `ScoreEvent` log.

#### [NEW] `MatchController.h` & `MatchController.cpp` *(under `FRCBananaSim/Source/Field/`)*
- **Practice Mode:**
  - Unlimited time (`practiceElapsedS`).
  - Holds `PracticePoseConfig` (`xM`, `yM`, `headingDeg`, `gyroBehavior`: `RezeroAtPose` vs `KeepFieldHeading`).
  - `TeleportRobot(slotIndex)` & `ResetField()` (resets pieces to starting layout + teleports robot(s) to last configured pose, **preserving** current score). `ClearScore()` resets score & event log.
  - **`NT4SessionBridge` (Client-First, Collision-Free):** Connects as an **NT4 Client** to the robot/DS NT4 server (`127.0.0.1:5810` by default, configurable via `--nt4-host`/`--nt4-port`, with optional `--nt4-server` fallback on port `5815` so it never collides with WPILib's `5810` or 2027 FIRST DS `/Dscomm/*` + `6767`/`6768`). Publishes `/BananaSim/PoseReset/{seq, x_m, y_m, heading_deg, timestamp_s}` whenever a teleport or field reset occurs so user robot code can optionally subscribe and reset odometry without any required helper file.
- **Match Mode:**
  - Pre-match configuration: editable `autoDurationS` (initialized from `field.json`), `postAutoGraceS`, `teleopDurationS`, and per-slot starting `(X, Y, HeadingDeg)` + `AllianceStation`.
  - **DS-Following Match Clock & A-Stop Support:** Observes DS transitions (`!autoEnabled -> autoEnabled` starts `Auto`; `auto -> disabled -> teleop` enters `AutoGrace` then `Teleop`; syncs remaining time with `inputs.matchTime` when `matchTimeValid` is true). Explicitly handles **2027 FIRST DS A-Stop** (when `enabled` drops to `false` mid-Auto while `matchTime` keeps ticking): motors disable via `ApplyEnableGate`, Auto clock continues running, airborne Auto pieces still score, and `MatchController` transitions cleanly to `Teleop` when the DS switches modes rather than prematurely ending the match.
  - **Timing Mismatch Warning:** If DS reports a match time whose phase duration differs from the Season Pack (`autoDurationS` / `teleopDurationS`), surfaces a non-blocking HUD warning with instructions, without ever fighting or overriding the DS.

---

### Component 4: Full 6-Robot Multi-Robot Engine Refactor

Removes all single-robot assumptions from the engine so 1–6 `AssembledRobot` instances run cleanly in one `Scene` and one `JoltContext`.

#### [NEW] `SimulationWorld.h` & `SimulationWorld.cpp` *(under `FRCBananaSim/Source/Core/`)*
- Central world owner holding:
  - `Core::ECS::Core::Scene`, `Physics::JoltContext`
  - **One** world-owned `Physics::Systems::PhysicsSystem` (steps Jolt **once** per outer tick, manages all robot bodies, field colliders, and `PieceManager` pieces)
  - **One** `Interaction::Systems::FlightAerodynamicsSystem`, `Field::PieceManager`, `Field::ScoringEngine`
  - `std::array<RobotSlot, 6>` where each active `RobotSlot` owns `slotIndex` (`0..5`), `AllianceStation`, start `(X, Y, HeadingDeg)`, `RobotPaths`, `Robot::AssembledRobot`, `SimInputs`/`SimOutputs`, `Session::TransportSession`, `SharedMemoryBridge` (`"Local\\BananaSimSharedStateV4"` for single-robot or `"Local\\BananaSimSharedStateV4_slot<N>"`), and `HALSimWebSocketServer` (`3300 + N`).
- **`TeleportRobot(slotIndex, posWpiNWU, headingRad, rezeroGyro)`:**
  1. Converts `(x, y, heading)` to Engine frame and moves root chassis Jolt body (`SetPositionAndRotation`) with zeroed velocities (`SetLinearAndAngularVelocity(0, 0)`).
  2. Resets `SwerveDrivetrainModel` chassis motion state & clears `velocityDeltaLin`/`velocityDeltaAng` (`SwerveDriveSystem::ResetPose`).
  3. Resets `IMUSensorModel::Reset(newQuat)` (re-zeroed relative yaw or field-absolute heading per toggle).
  4. Releases any `Intaking`/`Stored`/`Engaged` pieces bound to that robot back to `Free`, and updates link kinematic transforms immediately.

#### [MODIFY] Scene-Wide Robot Systems (Entity Ownership Scoping)
Every system instantiated per `AssembledRobot` filters strictly to entities belonging to its robot (`RobotOwnershipComponent{ uint32_t slotIndex; }` + `ownedEntities` sets):
1. **[MODIFY] [RobotAssembler.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/RobotAssembler.h) & [RobotAssembler.cpp](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/RobotAssembler.cpp):**
   - Accept optional `Physics::Systems::PhysicsSystem* externalPhysicsSystem` and `uint32_t robotSlotIndex = 0`. When `externalPhysicsSystem != nullptr`, register `result.ownedEntities` with it instead of creating a duplicate `PhysicsSystem`.
   - Assign `rb.collisionGroupID = 1 + robotSlotIndex;` (`1..6`) instead of hardcoded `1`, ensuring **bumper-to-bumper collisions between Robots 0..5 work physically** while each robot's internal links still ignore self-collisions via `GroupFilterTable`.
   - Scope `ApplyInputs(robot, inputs, scene)` to `robot.ownedEntities` (eliminating `scene.Query<...>()` cross-talk across robots).
2. **[MODIFY] [SwerveDriveSystem.h](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.h) & [SwerveDriveSystem.cpp](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp):**
   - Bind to the owning robot's `chassisEntity` (instead of `chasses[0]`) and add `ResetPose(posNWU, yawRad)`.
3. **[MODIFY] `ElectricalSystem.cpp`, `SensorSystem.cpp`, `ElevatorSystem.cpp`, `MechanismSystem.cpp`, `DifferentialMechanismSystem.cpp`, `FlywheelSystem.cpp`, `CompositeMassSystem.cpp`, `RollerContactSystem.cpp`, `JointKinematicsSystem.cpp`:**
   - Scope every component query (`batteryEntities`, mechanisms, sensors, rollers, joints) to `robotSlotIndex` / `ownedEntities` so each robot's battery sag, motor loads, beam breaks, and kinematics remain 100% isolated.

---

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

### Component 6: Reference Content & Documentation Sync

#### [NEW] Synthetic Test Pack (`Tests/Fixtures/Fields/SyntheticTestField/field.json`)
- Minimal deterministic field (`10 m × 6 m` walled box, 1 directional `PieceEntersZone` goal, 1 elevated `RobotInZone` climb zone, 20 s Auto + 2×10 s alternating shifts, 4 starting balls) used across CTest suites.

#### [NEW] 2026 REBUILT Season Pack (`FRCBananaSim/Resources/Fields/REBUILT_2026/`)
- `field.json` (20 s Auto, 3 s PostAutoGrace, 10 s Transition, 4×25 s Alternating Shifts with `AutoWinnerInactive`, 30 s Endgame; Blue/Red HUB `PieceEntersZone` + return chute exit vectors; Blue/Red TOWER climb `RobotInZone` with `minRobotZHeightM`; FUEL ball specs & starting layout; perimeter walls, bumps, trenches, depot/outpost colliders).
- `apriltags.json` (WPILib 2026 REBUILT AprilTag layout).
- `visual.glb` (generated from official 2026 field CAD via the new Fusion **Field Export Mode**, then snapped/verified in `FieldBuilder`).

#### Documentation & Mirror Sync
- Update [Docs/FusionAddinGuide.md](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/Docs/FusionAddinGuide.md) & [FusionAddin/README.md](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FusionAddin/README.md) (Field Export Mode).
- Update [Docs/SharedMemoryTransport.md](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/Docs/SharedMemoryTransport.md) (Protocol v4, `BANANASIM_SHM_NAME`, `BANANASIM_LOCKSTEP`, NI DS & 2027 SystemCore DS setup).
- Update [Docs/RobotIntegration.md](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/Docs/RobotIntegration.md) & [FRCBananaSim/Resources/RobotIntegration/README.md](file:///c:/Game%20Dev/C%2B%2B/Projects/FRCBananaSim/FRCBananaSim/Resources/RobotIntegration/README.md) (`/BananaSim/PoseReset` NT4 subscription & DS notes).
- Create `Docs/FieldBuilderAndMatchGuide.md`.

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
