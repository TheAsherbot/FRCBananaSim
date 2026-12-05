# Shared-memory transport

BananaSim publishes a named shared-memory block
(`Local\BananaSimSharedStateV1`). The `halsim_bananasim` HALSim extension
DLL runs inside the robot-code process (Java or C++), copies Phoenix/REV
motor commands into that block, and writes encoder/CANcoder/gyro feedback
back into SimDevices at 1 kHz. No WebSocket or JSON is involved.

This is the precision path: the steer loop stays in robot code and
BananaSim is the plant only. The HALSim WebSocket server (`:3300/wpilibws`)
remains as a fallback when the extension is not loaded; do not enable the
Sim Websockets Client at the same time as the BananaSim extension.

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

Protocol: `FRCBananaSim/Source/Bridge/SharedMemoryProtocol.h`
(magic/version checked, sequence-locked command/feedback frames,
client/server heartbeats).
