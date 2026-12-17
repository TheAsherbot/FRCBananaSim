# Shared-memory transport

BananaSim publishes a named shared-memory block
(`Local\BananaSimSharedStateV4`, protocol version 4). The
`halsim_bananasim` HALSim extension DLL runs inside the robot-code
process (Java or C++), copies Phoenix/REV motor commands, brake mode,
PWM channel values, and DriverStation flags into that block, and
writes encoder/CANcoder/gyro/limit-switch feedback back into
SimDevices at 1 kHz. No WebSocket or JSON is involved.

This is the precision path: the steer loop stays in robot code and
BananaSim is the plant only. The HALSim WebSocket server
(`:3300/wpilibws`) remains as a fallback when the extension is not
loaded; do not enable the Sim Websockets Client at the same time as
the BananaSim extension.

Transport ownership is enforced in the dispatcher, not just by
convention: exactly one transport routes commands, publishes
feedback, and resets session state at a time. Shared memory preempts
WebSocket whenever the extension client is live; while it owns the
dispatcher, WebSocket frames route nowhere and the WebSocket server
publishes nothing. Ownership is released when the extension heartbeat
goes stale (250 ms) or the bridge stops, after which the WebSocket
fallback may claim it. Every ownership change clears retained
per-device commands so nothing stale leaks into the plant.

## Protocol notes (v3 additions, still current in v4)

- SparkFlex is a distinct device kind from SparkMax end to end
  (sidecar vendor `REV_SparkFlex`, `SPARK Flex [<id>]` SimDevice,
  shared-memory kind). The navX bracket id (`navX-Sensor[<id>]`) is
  honored as-is instead of being forced to 0.
- Every entry carries a bus identity string. HALSim SimDevice names
  do not encode a CAN bus, so the extension writes an empty bus
  ("unknown") for commands and BananaSim then requires a unique
  (kind, id) binding: the same CAN id on two buses fails closed
  (counted in dispatcher diagnostics) instead of guessing. Feedback
  entries carry the binding's bus, and the extension drops duplicate
  kind+id feedback the same way. Two SimDevices claiming the same
  kind+id in the robot process are likewise ambiguous and dropped.
- PWM channels travel as position/speed/pulse-width with presence
  flags. Servo-vs-motor is mechanism configuration and is never
  inferred from wire values.
- Brake mode (`brakeMode` / `Brake Mode`) is forwarded from robot
  code, and forward/reverse limit-switch states are fed back
  (`forwardLimit`/`reverseLimit`, `Forward Limit Switch`/
  `Reverse Limit Switch`).
- Overflow past 128 entries is dropped and counted
  (`droppedCount` in each frame, `clientDroppedCommands` /
  `clientAmbiguousDevices` in the shared state, dispatcher
  diagnostics on the BananaSim side); a frame claiming more than 128
  entries is rejected whole. Nothing overwrites another device.
- There is no older-version compatibility path: rebuild BananaSim
  and recopy the extension DLL together (`build_dll.bat`). A stale
  DLL fails visibly by heartbeat absence (different mapping name)
  instead of misrouting.
- A demand-valid flag (added in v3): a device discovered through brake
  mode alone carries no voltage demand and cannot force 0 V over a
  live command. Command frames are full snapshots, so a device or
  PWM channel absent from a frame is retired and its slot demand
  cleared. The same freshness rule covers both transports:
  ownership changes, disconnects, reconnects, and WebSocket silence
  past the 0.5 s packet-age watchdog clear retained motor demands
  instead of letting stale commands keep driving.

## Build

Build the normal BananaSim targets; CMake also builds `halsim_bananasim`
(`halsim_bananasim.dll` on Windows). Copy that DLL to a stable path
(e.g. `C:\FRC\Libs\halsim_bananasim.dll`) — not under the robot project's
`build/jni`, which Gradle regenerates.

## Robot project setup

`HALSIM_EXTENSIONS` replaces the whole extension list, so it must list
all three full paths: the BananaSim DLL, the Sim GUI DLL, and the
DriverStation socket DLL. Listing only the BananaSim DLL breaks the
Sim GUI and Driver Station connection.

In the robot project's `build.gradle` (debug build shown; release uses
`halsim_gui.dll` / `halsim_ds_socket.dll` under `.../release/lib`):

```groovy
wpi.sim.envVar("HALSIM_EXTENSIONS",
    "C:\\FRC\\Libs\\halsim_bananasim.dll;" +
    "${buildDir}/install/frcUserProgram/windowsx86-64/debug/lib/halsim_guid.dll;" +
    "${buildDir}/install/frcUserProgram/windowsx86-64/debug/lib/halsim_ds_socketd.dll")
```

Then, in Simulate Robot Code: check **Sim GUI** and **Use Real
DriverStation**, and uncheck **Sim Websockets Client**. Start BananaSim
first, then start robot simulation. BananaSim logs "Shared-memory bridge
ready" and prefers shared memory automatically when the extension
heartbeat is present.

Also required for correct behavior (see the Configuration & Calibration
Guide, §5E): sidecar CAN IDs/bus, CANcoder offsets, and inversions must
match robot code (e.g. `TunerConstants`), and non-X60 TalonFX motors
(e.g. Kraken X44 steer motors) need `SetMotorType(...)` in robot sim
setup, because Phoenix sim defaults to Kraken X60 and no HALSim
MotorType key exists.

## Success signals

- HAL Extensions load lines in the robot sim output, with no load failure.
- Driver Station shows comms.
- BananaSim shows the shared-memory heartbeat/connected state.
- Swerve modules hold heading instead of drifting or spinning.

## Common failures

- **Error 126**: wrong DLL path, or a debug/release DLL mismatch
  (`halsim_guid.dll` vs `halsim_gui.dll`, etc.).
- **Failed to load extension**: check the extension was built against the
  matching `wpiHal.dll` (release) / `wpiHald.dll` (debug).
- **PDB locked when rebuilding the DLL**: the robot sim is still running
  and holding it — stop the sim first, then rebuild and recopy.
- **No Sim GUI / no Driver Station**: `HALSIM_EXTENSIONS` listed only the
  BananaSim DLL; add the Sim GUI and DriverStation socket DLLs back.
- **No shared-memory heartbeat after updating BananaSim**: the copied
  extension DLL is from an older protocol version (different mapping
  name); rebuild and recopy it with `build_dll.bat` (current: v4).

Protocol: `FRCBananaSim/Source/Bridge/SharedMemoryProtocol.h`
(magic/version checked, sequence-locked command/feedback frames,
client/server heartbeats, drop/ambiguity counters).

## Protocol v4 (Block 8A)
Mapping `Local\BananaSimSharedStateV4`; rebuild/recopy DLL via
`build_dll.bat`. Adds DS match time, alliance station, FMS, match
type, game-specific message, and lockstep fields
(`BANANASIM_LOCKSTEP=1`, `BANANASIM_SHM_NAME`, `BANANASIM_STEP_UNIT=auto|us|ns`).
2026 NI DS: `halsim_ds_socket` + `halsim_bananasim`. 2027 FIRST DS:
legacy ds_socket is a no-op; DS state arrives via `/Dscomm/*` into HAL
getters, which the extension reads unchanged. 2027 verification needs
SystemCore toolchain installed.

## Multi-robot slots (Block 8B)

`FRCBananaSim::Core::SimulationWorld` supports up to 6 concurrent robot slots (`0..5`, `kMaxRobots = 6`), each with its own `SharedMemoryBridge` and `HALSimWebSocketServer`:

| Slot | Default Shared-Memory Mapping | Default WebSocket Fallback |
| :--- | :--- | :--- |
| `0` | `Local\BananaSimSharedStateV4` | `:3300/wpilibws` |
| `1`..`5` | `Local\BananaSimSharedStateV4_slot1` .. `Local\BananaSimSharedStateV4_slot5` | `:3301` .. `:3305` |

On the robot-code side, set `BANANASIM_SHM_NAME` in a non-zero slot's process environment (for example `Local\BananaSimSharedStateV4_slot1`) so `halsim_bananasim.dll` connects to that slot's block instead of slot 0. Explicit overrides (`RobotSlotConfig::shmMappingName` and `RobotSlotConfig::wsPort`) are also supported via `SimulationWorld`.

## Not carried over shared memory

Block 10/11 Limelight vision does not use this transport: sidecar
`cameras[]` results publish over NT4 (`/<ntTableName>/*`, BananaSim as
NT4 client to robot code by default) with embedded MJPEG/web/REST
servers, independent of which slot/transport owns motor commands.
`botpose*` there is solved pixel-only from rendered frames (AprilTag
detector + PnP, no ground-truth peeking) and delivered through the
latency ring buffer at the capped pipeline FPS, so `tl`/`cl` reflect
modeled delivery delay — see
[LimelightGuide.md](LimelightGuide.md). Block 9 rendering settings
(fidelity tiers, venue presets, per-preset `render_profiles.json`)
are local Main-app state and likewise never travel over shared memory.
