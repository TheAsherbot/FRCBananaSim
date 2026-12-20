# Headless Lockstep & Environment Guide (Block 8C-1)

`FRCBananaSimHeadless` is the no-window simulation worker. Block 8C-1
wires **lockstep** into it and adds speed control plus an environment
picker, so one worker can run a robot-code process faster than real
time, deterministically. This is the foundation the Fleet GUI app
(Block 8C-3) will spawn many of.

**Lockstep** means the robot code's clock is paused and only advances
when the sim tells it to: the sim pulses one 20 ms robot-loop slice,
the `halsim_bananasim` extension steps the robot clock, the robot code
runs one loop and publishes motor commands, the extension acks, and
only then does physics advance by that slice. Because slice size and
order never change, a run at 1×, 10×, or 20× produces identical
results — speed only changes how long the sim sleeps between slices.
Every wait is bounded: if the robot code hangs or never connects, the
worker fails with a clear message instead of hanging forever.

## Running one lockstep worker

Robot code side (WPILib sim with the `halsim_bananasim` extension —
see [SharedMemoryTransport.md](SharedMemoryTransport.md)):

```bat
set BANANASIM_LOCKSTEP=1
set BANANASIM_SHM_NAME=Local\BananaSimSharedStateV4_fleet_0
```

Sim side:

```bat
FRCBananaSimHeadless.exe --lockstep --speed 20 --exit-after-sim-s 15 ^
  --shm-name Local\BananaSimSharedStateV4_fleet_0 --ws-port 3400 --nt4-port 5900
```

`--lockstep` implies `--scenario halsim`. A 15 s auto at 20× takes
0.75 s of wall time if the PC keeps up; the telemetry lines report
what was actually achieved (`achievedSpeedX`, `simTimeS`,
`cpuMsPerStep`, `ackWaitMsPerStep`) and a final `[HeadlessResult]`
line carries the final pose and score.

After updating BananaSim, recopy the extension DLL into the robot
project (`build_dll.bat`). A stale DLL fails visibly at connect time
(the worker reports how many lockstep clients connected) rather than
silently dropping lockstep frames.

## Flags

| Flag | Meaning |
|---|---|
| `--lockstep` | Pulse 20 ms slices, wait for client ack each slice |
| `--speed <1..20>` | Sim speed multiplier (pacing only; out of range is an error) |
| `--shm-name <name>` | Shared-memory name, slot 0 (further slots get `_slot<N>`) |
| `--ws-port <port>` | HALSim WebSocket port, slot 0 (further slots +N) |
| `--nt4-port <port>` | NT4 port for analytical Limelight publish (default 5810) |
| `--exit-after-sim-s <s>` | Stop after this many sim seconds |
| `--pose <x,y,headingDeg>` | Start pose, WPILib NWU meters/degrees |
| `--lockstep-ack-timeout-ms <ms>` | Per-slice ack timeout (default 5000) |
| `--lockstep-connect-timeout-s <s>` | Client connect wait (default 30) |

## Environment picker

All selections are user-chosen, nothing is forced, and fractions are
derived from the loaded field pack (its dimensions, colliders, and
piece layout) — no season or field size is hardcoded, so the same
flags work every year.

| Flag | Meaning |
|---|---|
| `--field <name\|path>` | Field pack (existing flag) |
| `--field-extent none\|quarter\|half\|full` | Kept fraction of the pack field, Blue side: half = Blue half, quarter = Blue quarter-length strip. Colliders/zones/spawners/pieces whose center is outside are dropped (in memory only; `field.json` is never edited) |
| `--balls none\|few\|half\|full` | Kept fraction of the pack's placed pieces (few = 1/8), evenly spaced through the layout; spawner stock/capacity scale too, `none` disables spawners |
| `--limelight none\|analytical\|full` | `none` (default, fail-closed) binds no vision. `analytical` is the explicit opt-in for headless workers (same as `--allow-analytical-vision-headless`). `full` is Block 11 pixel vision, which needs a GL renderer and fails visibly here — use Main or the watched fleet member |
| `--robots-per-worker 1\|6` | 6 = full match in one worker (Blue1..3/Red1..3 slots, station start poses from the pack) |
| `--mechanisms on\|off` | `off` = drive-only: mechanism/flywheel/roller stages skipped, links hold pose, mass still counts |
| `--phase auto\|teleop\|full` | Duration from the pack's match timing (unless `--exit-after-sim-s` is set); Driver Station mode is commanded over WebSocket. SHM robot code owns its DS state — a mismatch is warned, never forced |
| `--pose-jitter <posM,headingDeg>` | Seeded uniform start-pose randomization (±) |
| `--seed <n>` | Jitter/noise seed (default 2352). The seed and the exact jittered pose are printed, so a failing run reproduces exactly |
| `--battery fresh\|sagging` | `fresh` = sidecar/calibrated model as-is. `sagging` = labeled preset derived from it (nominal −1.2 V, 2× internal resistance) to catch routines that only work at full voltage |
| `--sensor-noise off\|on` | Seeded IMU gyro/accel noise (sidecar parameters, preset defaults when zero). Encoder noise is quantization only and is reported as such. Default `off` for determinism |

The selected environment is printed at startup as `[HeadlessEnv]`
lines, including kept/total collider and piece counts, so a result
always says what it was measured under.

## Tests

`LockstepEndToEndTest` (`FRCBananaSim_Tests --lockstep-e2e`) drives
the shipped slice loop against a synthetic lockstep client and
verifies identical results at 1×/10×/20×, the bounded ack-timeout
failure, option validation, the generic environment transform, and
seeded jitter reproducibility.
