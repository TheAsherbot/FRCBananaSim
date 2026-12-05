# Shared-memory transport

BananaSim publishes a named shared-memory block
(`Local\BananaSimSharedStateV1`). The `halsim_bananasim` HALSim extension
DLL runs inside the robot-code process (Java or C++), copies Phoenix/REV
motor commands into that block, and writes encoder/CANcoder/gyro feedback
back into SimDevices at 1 kHz. No WebSocket or JSON is involved.

## Build

Build the normal BananaSim targets; CMake also builds `halsim_bananasim`
(`halsim_bananasim.dll` on Windows).

## Robot project setup

1. Copy `halsim_bananasim.dll` somewhere stable.
2. In the WPILib simulation launch, add it as a HALSim extension
   (the same list where Sim GUI / HALSim WebSocket appear), or set
   `HALSIM_EXTENSIONS` to its full path before launching simulation.
3. Start BananaSim, then start robot simulation. BananaSim logs
   "Shared-memory bridge ready" and prefers shared memory automatically
   when the extension heartbeat is present; the WebSocket path remains
   as fallback when the extension is not loaded.

Do not enable the HALSim WebSocket client at the same time as the
BananaSim extension for the same robot: BananaSim ignores WebSocket
inputs while shared memory is connected, but duplicate feedback paths
are not supported.

Protocol: `FRCBananaSim/Source/Bridge/SharedMemoryProtocol.h`
(magic/version checked, sequence-locked command/feedback frames,
client/server heartbeats).
