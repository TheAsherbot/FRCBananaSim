# Multi-Robot `SimulationWorld` Architecture (Block 8B)

[`SimulationWorld`](../FRCBananaSim/Source/Core/SimulationWorld.h) is the multi-robot simulation host that allows 1 to 6 full `AssembledRobot` instances (`kMaxRobots = 6`) to run simultaneously inside one shared physics world.

## World Ownership & Physics Pipeline

Instead of letting each robot allocate and step its own `PhysicsSystem`, `SimulationWorld` owns:

- **One ECS `Scene`** and **one `JoltContext`**.
- **One world-owned `PhysicsSystem`** (stepped once per 200 Hz outer step, managing field colliders, managed/free game pieces, and all active robot bodies).
- **One `Interaction::Systems::FlightAerodynamicsSystem`**.
- **Field & Match state** (`Field::FieldManifest`, static field colliders, `Field::PieceManager`, `Field::MatchController`, and `Field::ScoringEngine`).
- **6 `RobotSlot` entries (`0..5`)**, each holding an optional `Robot::AssembledRobot`, `Control::SimInputs` / `Control::SimOutputs`, `Session::TransportSession`, `Bridge::SharedMemoryBridge`, and `Bridge::HALSimWebSocketServer`.

When assembling a robot inside `SimulationWorld`, `RobotAssembler` injects the world's `PhysicsSystem` and `FlightAerodynamicsSystem` (`usesExternalPhysics = true`, `usesExternalFlightAero = true`), assigns each slot a distinct Jolt collision group (`collisionGroupID = 1 + robotSlotIndex`), and steps each robot via `StepPrePhysicsPipeline` (before the world `PhysicsSystem::FixedUpdate`) and `StepPostPhysicsPipeline` (after Jolt steps). This enables true robot-to-robot and bumper-to-bumper Jolt collisions while each robot's internal `GroupFilterTable` still suppresses self-collisions across its own links.

## Per-Robot Isolation

All per-robot systems scope their ECS queries to their owning robot rather than scanning the entire scene:

- **Ownership tagging:** Every entity created by `RobotAssembler` for a robot is recorded in `AssembledRobot::ownedEntities` and tagged with `RobotOwnershipComponent { uint32_t slotIndex; }`.
- **Chassis binding:** `SwerveDriveSystem` and `SensorSystem` bind explicitly to the robot's `chassisEntity` (`SetChassisEntity(...)`), removing global `chasses[0]` lookups.
- **Scoped updates & inputs:** `RobotAssembler::ApplyInputs` and `RegisterOwnedEntities` scope `ElectricalSystem`, `ElevatorSystem`, `MechanismSystem`, `DifferentialMechanismSystem`, `FlywheelSystem`, `CompositeMassSystem`, `SwerveDriveSystem`, `SensorSystem`, and `RollerContactSystem` strictly to each robot's own entities.
- **Game-piece ownership:** `GamePieceComponent::ownerRobotSlot` (`-1` when unowned) prevents a robot's rollers from manipulating or double-capturing pieces owned by another slot.

## Per-Slot IPC & Starting Poses

- **Shared-Memory & WebSocket channels:**
  - Slot `0`: `Local\BananaSimSharedStateV4` and `:3300` (preserves single-robot defaults).
  - Slots `1..5`: `Local\BananaSimSharedStateV4_slot1` .. `Local\BananaSimSharedStateV4_slot5` and `:3301` .. `:3305` (overridable via `RobotSlotConfig::shmMappingName` and `RobotSlotConfig::wsPort`).
- **Disconnected obstacle/defender slots:** Slots can remain active without an external WPILib process connected (or be driven directly via `SetSlotDirectInputs`).
- **Station start poses:** When `RobotSlotConfig::hasExplicitStartPose` is `false` and a `FieldManifest` is loaded with a matching `allianceStations` entry (`"Red1"`..`"Blue3"`), `SimulationWorld` seeds the robot's initial pose from that station automatically.

## `TeleportRobot`

`SimulationWorld::TeleportRobot(slotIndex, posWpiNWU, headingRad, rezeroGyro)`:

1. Moves the slot's root chassis Jolt body to the new Engine-frame pose and zeroes linear/angular velocity.
2. Resets `SwerveDriveSystem` chassis motion state and velocity deltas (`ResetPose(posNWU, yawRad)`).
3. Resets `SensorSystem` / `IMUSensorModel` (`rezeroGyro = true` zeroes yaw at the new pose; `rezeroGyro = false` sets field-absolute NWU `headingRad`).
4. Releases any `GamePieceComponent` pieces owned by `slotIndex` back to free state and propagates link transforms immediately.

## Verification & Scope Notes

- Verified by `MultiRobotWorldTest` (`FRCBananaSim_Tests.exe --multi-robot`), covering 6 concurrent full `AssembledRobot` instances in one world, bumper-to-bumper collision impulse, isolated electrical/input/sensor state, and `TeleportRobot`.
- Fleet coordination remains Block 8C-3/8C-4; the 6-slot Match roster GUI landed in Block 8C-2 (below), and the headless runner (`Source/Headless/HeadlessRunnerMain.cpp`) drives lockstep workers (Block 8C-1, see [HeadlessLockstepGuide.md](HeadlessLockstepGuide.md)). Lockstep headless workers use deterministic single-thread Jolt so results reproduce across speeds/machines; parallelism comes from many workers, not threads inside one worker.
- Block 9 rendering (Visual & Lighting Studio, five fidelity tiers / five venue presets, per-preset `render_profiles.json`, AprilTag atlas quads in Main, **Draw AprilTag Debug Overlays** for wireframes only) and Block 10/11 Limelight vision are Main-app features: vision is configured from the loaded (primary) robot's sidecar `cameras[]` and publishes NT4/MJPEG/web/REST for that robot — there is no per-slot Limelight publishing for slots 1..5, and headless vision is likewise slot-0 only. Limelight `botpose*` is solved pixel-only (AprilTag detector + PnP on rendered frames, no ground-truth peeking) and published through the latency ring buffer at the capped pipeline FPS; see [LimelightGuide.md](LimelightGuide.md).
- Robot-to-robot contact uses the same two-way model as single-robot: mechanism links and net segments are subshapes of each robot's one dynamic chassis body (mutable compound), ground-backed pieces use implicit compliant Hunt-Crossley contact, and internal ball forces cancel on the chassis. Indicator lights / manual **START MATCH** are field/match state owned by the world (`MatchController`), shared across slots.

## Step rates

- **1 kHz plant substep:** Phoenix closed-loop controllers,
  motor plants, swerve chassis solver, mechanism systems,
  roller contact, flywheel, composite mass.
- **200 Hz outer step:** Jolt physics (chassis, field
  colliders, all game pieces), flight aero, CCD sync,
  transport poll/output, piece-state sync, match/scoring
  update, diagnostic logging.
- **50 Hz:** HALSim WebSocket publish to robot code.

## Match Roster UI in Main (Block 8C-2)

Main's **Match Roster** tab builds a full 6-robot match from the GUI alone:

- **Slot 0** is the launch robot (`--robot` / `banana_sim.cfg`): its folder is fixed at launch, but its alliance station and start pose are adjustable in the panel exactly like slots 1–5 (**Apply Pose**; Reset respawns it at the roster pose). It cannot be removed.
- **Slots 1–5**: pick a robot folder (**Browse...** or type a folder / `Resources/Robots/` name / `manifest.json` path; the folder must contain `manifest.json` + `sidecar.json`), pick an alliance station (`Blue1`–`Blue3` / `Red1`–`Red3`, duplicate stations warn), and pick the start pose — **Station pose** (from the field pack's `allianceStations`, with a visible warning when the pack defines none for that station), **Start line (slider)**, or **Custom pose** (X / Y / Heading in meters/degrees, seeded from the station pose). **Add Robot** assembles it with its own visuals and transports; **Apply / Rebuild** re-assembles after edits; **Remove** tears it down. Reset respawns roster robots at their roster poses.
- **Start-line slider**: click **Use start-line slider** instead of typing a position. The start line is derived from the loaded field pack — the alliance's enabled start zone if the pack defines one, otherwise the line through the alliance's station poses — so it works for any season's pack with no hardcoded field geometry. Two sliders place the robot, facing field center: **along line** moves it across the start line, and **forward/back** (±2 m) moves it perpendicular to the line — positive toward field center, negative behind the line, 0 = front bumper on the line when the pack defines a start-zone line (centered on the station-pose line otherwise). The robot live-moves while you drag, slot 0 included. The X / Y / Heading fields stay synced both ways: typing a pose moves both sliders to that pose's projection, and the next drag snaps the robot back onto the slider pose.
- **Setup mode (collision off)**: while you configure match start poses, robot collision is off — chassis bodies collide with the ground only (no robot/field/game-piece contact, roller contact off), so robots can overlap on the start line without pushing each other or exploding. It turns on automatically on **any** start-position edit — Add/Apply (slot 0's Apply Pose included), dragging either start-line slider, typing X/Y/Heading, changing station or pose mode, or **Use station pose values** — and the assembled robot live-moves to the pose being configured (slot 0 included; its config syncs so Reset respawns there). Via **Enter setup mode** in the roster tab too, with a visible banner while active; full collision is restored on **START MATCH**, **Restart Match**, or **Reset**.
- **Start-pose warnings**: each roster slot warns in the panel (and shows `[!]` in its header) when its start pose is clipping inside field geometry or another active robot's start footprint, outside the field boundary, not on the start line (front bumper past/behind the line, past the end of the line, or not facing field center), or violating the pack's start-zone rules. Touching is not clipping; floor tape/markings and overhead geometry are ignored.
- Each slot shows its shared-memory name and WebSocket port plus a live DS badge (`[EMPTY]`, `[DS: NO CODE]`, `[DS: DISABLED SHM]`, `[DS: ENABLED AUTO/TELEOP/TEST WS]`, `[DS: E-STOPPED ...]`). Start that slot's robot code with `BANANASIM_SHM_NAME` set to the slot's name (slot 0 keeps the default; slots 1–5 use the `_slot<N>` suffix), or point its HALSim WebSocket at the slot's port (`3300 + slot`).
- Limelight vision remains slot-0 only (see scope notes above); roster robots get physics, mechanisms, transports, and rendering, not per-slot cameras.
