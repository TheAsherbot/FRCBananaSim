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

## Running one lockstep worker from VS Code

You run two programs: the headless sim (a terminal command) and your
robot code in WPILib simulation (from VS Code). They find each other
through two **environment variables** — settings passed to the robot
code process when it starts. You do not put these in robot code:

| Variable | Value | Meaning |
|---|---|---|
| `BANANASIM_LOCKSTEP` | `1` | Pause the robot clock; only advance when the sim pulses a slice |
| `BANANASIM_SHM_NAME` | `Local\BananaSimSharedStateV4_fleet_0` | Shared-memory name; must match the sim's `--shm-name` exactly |

Prerequisite: the `halsim_bananasim` extension is already set up in
your robot project (the `HALSIM_EXTENSIONS` lines in `build.gradle`),
exactly as for normal BananaSim use — see
[SharedMemoryTransport.md](SharedMemoryTransport.md). After updating
BananaSim, recopy the extension DLL into the robot project
(`build_dll.bat`); a stale DLL fails visibly at connect time instead
of silently dropping lockstep frames.

### Step 1 — Set the environment variables (pick ONE, matching how you launch)

**Option A: WPILib: Simulate Robot Code (the normal way).** This
launch does **not** read `launch.json`. Add these two lines to your
robot project's `build.gradle`, next to the existing
`wpi.sim.envVar("HALSIM_EXTENSIONS", ...)` lines:

```groovy
wpi.sim.envVar("BANANASIM_LOCKSTEP", "1")
wpi.sim.envVar("BANANASIM_SHM_NAME", "Local\\BananaSimSharedStateV4_fleet_0")
```

**Option B: F5 debug launch (WPILib Desktop Debug).** This launch
reads `.vscode/launch.json` in your robot project — the `.vscode`
folder at the project root, next to `build.gradle`. Add an `"env"`
block **inside** the `"WPILib Desktop Debug"` configuration (not the
roboRIO one), like this:

```json
{
  "version": "0.2.0",
  "configurations": [
    {
      "type": "wpilib",
      "name": "WPILib Desktop Debug",
      "request": "launch",
      "desktop": true,
      "env": {
        "BANANASIM_LOCKSTEP": "1",
        "BANANASIM_SHM_NAME": "Local\\BananaSimSharedStateV4_fleet_0"
      }
    }
  ]
}
```

Keep any other configurations your file already has — just add the
`"env"` block to the Desktop Debug one, and mind the commas between
entries. Note the double backslash `Local\\BananaSim...`: JSON and
Groovy both need `\\` to mean one real `\`. The sim's `--shm-name`
flag below takes a single `\`.

> **Warning:** while `BANANASIM_LOCKSTEP=1` is set, the robot clock
> stays paused until a lockstep sim drives it. If you go back to
> normal BananaSim (Main) with these still set, the robot code will
> look frozen. Remove/comment the two lines (Option A) or the `"env"`
> block (Option B) when you are done with lockstep.

### Step 2 — Build robot code first, then start the headless sim

Build your robot code in VS Code first (WPILib: Build Robot Code) so
the sim is not waiting on a compile. Then, in a terminal opened at
the FRCBananaSim repo root, start the headless sim **first**:

```bat
build_test\Release\FRCBananaSimHeadless.exe --lockstep --speed 20 --exit-after-sim-s 15 --shm-name Local\BananaSimSharedStateV4_fleet_0 --ws-port 3400 --nt4-port 5900
```

It prints `[Lockstep] waiting up to 30 s for 1 lockstep client(s)...`
and holds the sim at t=0. That 30 s is the **connect timeout**: if
your robot code has not connected by then, the sim exits with a
`[FAIL] Lockstep client connect timeout` message instead of hanging.
If starting robot code takes longer, add
`--lockstep-connect-timeout-s 120` to the command. (Starting robot
code first also works, but headless-first is the reliable order: the
sim is already waiting when the robot connects.)

`--lockstep` implies `--scenario halsim`. A 15 s auto at 20× takes
0.75 s of wall time if the PC keeps up.

### Step 3 — Start robot code in VS Code

If you want the robot to run autonomous, set the Driver Station to
**Autonomous** and click **Enable** *before* starting the robot code —
at 20× the whole run is over in under a second, so there is no time
to click after it connects. Then launch simulation:

- **Option A:** Ctrl+Shift+P → **WPILib: Simulate Robot Code**, with
  **Sim GUI** and **Use Real DriverStation** checked and
  **Sim Websockets Client** unchecked.
- **Option B:** Run and Debug view (Ctrl+Shift+D), pick
  **WPILib Desktop Debug** in the dropdown, press F5.

When it connects, the headless terminal prints
`[Lockstep] client(s) connected, clock paused; driving 20 ms slices
at 20x`, and `[HeadlessTelemetry]` lines follow with
`achievedSpeedX`, `simTimeS`, `cpuMsPerStep`, and `ackWaitMsPerStep`.
The run ends with one `[HeadlessResult]` line carrying `finalPose`,
`blueScore`/`redScore`, and the achieved speed. Afterwards, stop the
robot simulation in VS Code and Disable in the Driver Station — the
robot clock is still paused, so stop/restart the robot code for the
next run rather than reusing the same process.

### Step 4 — Compare speed 1 vs speed 20

Same setup, two runs. Only `--speed` changes; restart the robot code
between runs:

```bat
build_test\Release\FRCBananaSimHeadless.exe --lockstep --speed 1 --exit-after-sim-s 15 --shm-name Local\BananaSimSharedStateV4_fleet_0 --ws-port 3400 --nt4-port 5900
build_test\Release\FRCBananaSimHeadless.exe --lockstep --speed 20 --exit-after-sim-s 15 --shm-name Local\BananaSimSharedStateV4_fleet_0 --ws-port 3400 --nt4-port 5900
```

The 1× run takes ~15 s of wall time, the 20× run ~0.75 s if the PC
keeps up (`achievedSpeedX` in `[HeadlessResult]` says what you
actually got). `finalPose` and the scores should match between the
two runs — speed only changes how long the sim sleeps between
slices, never the slice size or order.

### If it does not connect

- **`[FAIL] Lockstep client connect timeout: 0/1 ...`** — the robot
  code never connected as a lockstep client. Check, in order: the
  variables are set for the launch you actually used (Simulate Robot
  Code reads `build.gradle`, F5 reads `launch.json` — setting one
  does nothing for the other); the SHM names match character for
  character; `halsim_bananasim.dll` was recopied with
  `build_dll.bat` after updating BananaSim.
- **Robot code frozen in normal Main sim** — lockstep variables are
  still set; remove them (see the warning in Step 1).
- **Terminal fallback:** launching robot code from a terminal
  instead of VS Code, set the variables in that terminal first:
  `set BANANASIM_LOCKSTEP=1` and
  `set BANANASIM_SHM_NAME=Local\BananaSimSharedStateV4_fleet_0`.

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
