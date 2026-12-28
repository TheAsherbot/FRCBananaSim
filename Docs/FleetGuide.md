# Fleet Guide (Block 8C-3/8C-4)

**Fleet** runs many copies of your robot simulation at the same time —
1 to 50 workers, each at 1× to 20× sim speed — from one window, so you
can test an autonomous routine (or a whole match) dozens of times in
the time one run used to take, instead of opening instances by hand.
Fleet is its own app (the `Fleet` executable), separate from BananaSim
Main. This guide explains what it does, what your robot code needs,
every setting, and what to check when something does not start.

Two words first, because everything else builds on them:

- A **worker** is one pair of programs: one headless BananaSim
  (`FRCBananaSimHeadless`, the sim with no window) plus one copy of
  your robot code running in WPILib simulation mode. Fleet starts,
  pauses, and stops all the pairs together. You never open them
  yourself.
- **Lockstep** means the robot code's clock is paused and only
  advances when the sim tells it to: the sim pulses one 20 ms
  robot-loop slice, the robot code runs one loop and publishes its
  motor commands, and only then does physics advance by that slice.
  Because the slice size and order never change, a run at 1×, 10×, or
  20× produces identical results — speed only changes how long the
  sim sleeps between slices. (Single-worker details and the exact
  handshake are in [HeadlessLockstepGuide.md](HeadlessLockstepGuide.md);
  Fleet just automates running many of those workers at once.)

## Build

From a terminal at the FRCBananaSim repo root:

```bat
cmake --build build_rel --config Release --parallel --target Fleet FRCBananaSimHeadless
```

That builds both executables Fleet needs: `Fleet` (the GUI) and
`FRCBananaSimHeadless` (the worker sim it spawns). With the command
above they land at:

```text
build_rel\Fleet.exe
build_rel\FRCBananaSimHeadless.exe
```

Fleet is a CMake-only target — it is not part of the Visual Studio
Main project, so building Main in VS does not build Fleet. If you use
a different build folder, swap `build_rel` for yours. The **Headless
exe** field in the Fleet window is pre-filled with the
`FRCBananaSimHeadless.exe` sitting next to `Fleet.exe`, so normally
you never touch it; only change it if you moved one of the two.

Use a **Release** build for Fleet work. A Debug headless worker is
far slower than real time with a full field (measured ~0.6× achieved
at 20× requested), which makes every fleet number meaningless.

## First run, step by step

1. Build Fleet + headless (above), in Release.
2. Build your robot code in Release and find the right `.exe`
   (next section — do not skip it; there are several copies and
   only one is correct for Fleet).
3. Launch `build_rel\Fleet.exe` normally (double-click is fine).
   Fleet sets up each robot-code process itself — DLL search path,
   `HALSIM_EXTENSIONS`, working directory — as explained in "What
   your robot code needs" below. No terminal setup needed.
4. In the Fleet window, fill in **Robot exe** (full path to your
   robot code `.exe`), leave **Robot args** empty, and pick your
   robot in the **Robot profile** dropdown (e.g. `Robot Comp 2`), or
   leave it on "(default from banana_sim.cfg)".
5. Pick the field pack and environment (below). For a first test:
   Workers 2, Speed 10, Duration 15, Phase auto, Balls few.
6. Set the Driver Station to **Autonomous** and click **Enable**
   (see the DS note below), then press **Start** in Fleet.
7. Watch the status table: each worker should go Running, sim time
   should climb, and **achieved speed** tells you what you really
   got. **Pause/Resume/Stop** control the whole fleet.

You only type all of that once. Fleet remembers every field in the
window — workers, speed, duration, the exe paths, robot profile,
field pack, the whole environment, sweep, watched member, and the
benchmark fields — in `Saved/fleet_last_run.json` (git-ignored, in
the same `Saved` folder as the benchmark profile). It auto-saves
whenever you change a setting and again when you press **Start** or
**Run benchmark**, and the next launch restores it all, so reopening
Fleet puts you right back at your last run. The note at the bottom
of the left panel says whether settings were restored or saved. To
start over from defaults, close Fleet and delete
`Saved/fleet_last_run.json`.

## What your robot code needs

Fleet launches your robot code itself, so it needs a **robot code
executable**: the built WPILib simulation program for your robot
project. Fleet does not build it for you and does not launch it
through VS Code or Gradle — it starts the `.exe` directly, once per
worker. So you build it once, find the file, and paste its full path
into the **Robot exe** field.

### Building the robot exe and finding the right one (C++ robot code)

This is the confusing part, so take it slowly. A WPILib C++ project
does not produce one `frcUserProgram.exe` — it produces **several
copies** of it, in different folders, for different purposes
(debug vs release, PC vs roboRIO, test vs sim). Picking the wrong
copy is the most common Fleet setup failure: workers die instantly
with a missing-DLL exit code, or quietly test robot code from days
ago. The steps below build the right copy and prove you picked it.

**Step 1 — build the Release simulation program.** Open a terminal
at your robot project root — the folder containing `gradlew.bat`
and `build.gradle`. That is not always the top folder of your repo;
if your robot project lives in a subfolder (for example
`2026_SeasonCode\Swerve Drive\`), the terminal goes in that
subfolder. Then run:

```bat
.\gradlew.bat simulateNativeRelease
```

`simulateNativeRelease` is the Gradle task that builds the
**Release** desktop (simulation) version of your robot code and
installs it together with its DLLs. If it also opens the sim GUI /
Driver Station when the build finishes, just close/stop that — the
built files stay on disk, and those files are what Fleet needs.

Why not just **WPILib: Build Robot Code** or **Simulate Robot
Code** in VS Code? Those normally build the **Debug** version.
That leaves you with a fresh debug exe and, if a release exe exists
at all, a **stale** one from whenever release was last built. A
stale release exe plus missing release DLLs is exactly the failure
where every worker exits with code `-1073741515` (`0xC0000135`,
DLL not found). Desktop/simulation support must be enabled in the
project, the same as for normal BananaSim sim.

**Step 2 — pick the right copy.** After the Release build, the
correct exe is at one of these two paths inside your robot project.
They are the same program; the first is preferred because its DLLs
(`wpilibc.dll`, `wpiHal.dll`, `ntcore.dll`, vendor DLLs, ...) sit
in the same folder as the exe:

```text
<your robot project>\build\install\frcUserProgram\windowsx86-64\release\lib\frcUserProgram.exe   <- preferred
<your robot project>\build\exe\frcUserProgram\windowsx86-64\release\frcUserProgram.exe           <- also correct
```

For example:

```text
C:\Rototics\FRC\2026\2026_SeasonCode\Swerve Drive\build\install\frcUserProgram\windowsx86-64\release\lib\frcUserProgram.exe
```

Reading a path piece by piece: `windowsx86-64` = built for your PC
(never pick `linuxathena` — that is the roboRIO build and cannot
run on your PC), `release` = the fast optimized build Fleet wants,
and `install\...\lib` = the folder Gradle installs the exe into
alongside its DLLs. The `build\exe\...` copy has no DLLs next to
it; Fleet searches the project `build` tree for them, which is why
that path also works — but the `install` path removes the guesswork.

**Step 3 — if you are not sure which copies exist, list them all.**
In a terminal at the robot project root (same folder as Step 1):

```bat
dir /s /b build\frcUserProgram.exe
```

This lists every copy under `build`. A typical result:

```text
...\build\exe\frcUserProgram\windowsx86-64\debug\frcUserProgram.exe
...\build\exe\frcUserProgram\windowsx86-64\release\frcUserProgram.exe
...\build\install\frcUserProgram\windowsx86-64\debug\lib\frcUserProgram.exe
...\build\install\frcUserProgram\windowsx86-64\release\lib\frcUserProgram.exe
```

How to read the list:

| Path contains | What it is | Use for Fleet? |
|---|---|---|
| `install\...\windowsx86-64\release\lib\` | Release sim exe with its DLLs beside it | **Yes — first choice** |
| `exe\...\windowsx86-64\release\` | Same Release exe, DLLs elsewhere in `build` | Yes, second choice |
| `windowsx86-64\debug` | Debug build (what VS Code Build/Simulate usually makes) | Avoid: much slower, and its DLLs are the debug variants (names end in `d`, e.g. `wpilibcd.dll`). Never mix a release exe with debug DLLs or vice versa |
| `linuxathena` | roboRIO build | Never — cannot run on your PC |
| `frcUserProgramTest` | Unit-test program, not robot code | Never |

If the list has **no `release` line at all**, Release has never
been built — go back to Step 1. If it has release lines but the
`install\...\release\lib` folder is missing, the exe was built
without installing its DLLs — also Step 1, which produces both.

**Step 4 — check the timestamp before trusting it.** In File
Explorer, look at the exe's **Date modified**, or in the terminal:

```bat
dir "<full path to frcUserProgram.exe>"
```

The timestamp must be from **after your last robot-code change**
(ideally minutes ago, from the Step 1 build). If it says days ago,
that copy is stale no matter how correct the path looks — you
built a different copy (usually debug) since then. Rebuild with
Step 1 and check again. Fleet runs the `.exe` on disk exactly as
it is, so a stale exe silently tests stale code.

**Step 5 — paste the path into Fleet.** Paste the full path into
**Robot exe**. Spaces in the path are fine; do not add quotes
around it. Leave **Robot args** empty — normal WPILib robot code
takes no command-line arguments. And repeat Step 1 after every
robot-code change before pressing Start, then re-check the
timestamp (Step 4) if anything looks off.

Java robot code has no `.exe` — it builds a `.jar` under
`build\libs\`. Fleet's Robot exe field expects a directly launchable
program, so Java teams would point it at `java.exe` with the jar in
Robot args; that path is not yet verified with Fleet. The verified
path today is C++ `frcUserProgram.exe`.

### The extension DLL (`HALSIM_EXTENSIONS`) — Fleet sets it for you

The `halsim_bananasim` extension DLL must load inside every
robot-code process; it is what connects robot code to its sim worker
and drives the lockstep clock. For normal sim, the
`wpi.sim.envVar("HALSIM_EXTENSIONS", ...)` lines in `build.gradle`
arrange that — **but those lines only apply when Gradle/VS Code
launches the sim. Fleet launches the `.exe` directly, so
`build.gradle` is never read.** Fleet therefore builds the launch
environment itself, derived from the Robot exe path you picked:

- **DLL search path (`PATH`)**: Fleet searches your robot
  project's whole `build` tree for `wpilibc.dll`, `wpiHal.dll`,
  `ntcore.dll`, and the vendor DLLs (`CTRE_Phoenix6_WPISim.dll`,
  ...) — Gradle puts them in different places depending on the
  project (`build\install\...\lib`, `build\jni\release`, vendor
  extraction folders), and the install folder may not exist if
  only the exe was built. Every folder that actually contains
  them goes on the worker's `PATH`, best match first, plus the
  derived candidates. The Worker log lists each candidate folder
  with `[exists]`/`[MISSING]`, each folder found and the DLLs in
  it, and the `PATH` dirs added — read those lines first when a
  worker dies with exit code `-1073741515` (`0xC0000135`, DLL not
  found). If `wpilibc.dll` is nowhere in the build tree, Start
  fails immediately naming the searched tree instead of spawning
  doomed workers: run `.\gradlew.bat simulateNativeRelease` at the
  robot project root so Gradle builds the Release exe and installs
  its DLLs (see "Building the robot exe" above), then Start again. Fleet also suppresses the missing-DLL dialogs, so a
  still-broken launch exits visibly in the status table instead
  of popping one modal per worker.
- **`HALSIM_EXTENSIONS`**: the `halsim_bananasim.dll` Fleet finds
  on disk (beside `Fleet.exe`/`FRCBananaSimHeadless.exe`, in the
  BananaSim build outputs, at `C:\Rototics\FRC\Libs` or
  `C:\FRC\Libs` — the stable copy locations — or in the robot
  install lib folder; an already-set `HALSIM_EXTENSIONS` in
  Fleet's own environment is honored first), plus
  `halsim_ds_socket.dll` from the robot project's install lib
  folder so the real Driver Station can enable/disable the
  workers. `halsim_gui.dll` is always dropped: it would open one
  Sim GUI window per worker. If no `halsim_bananasim.dll` is found
  anywhere, Start fails immediately and says so — run
  `build_dll.bat` (which copies it to `C:\Rototics\FRC\Libs`)
  and Start again. After updating BananaSim, recopy it; a stale
  DLL fails visibly at connect time instead of silently dropping
  lockstep frames. See
  [SharedMemoryTransport.md](SharedMemoryTransport.md).
- **Working directory**: your robot project root, so relative
  paths in robot code (deploy files etc.) behave as they do under
  Gradle.

**Driver Station note (current limitation):** Fleet does not yet
enable workers itself. The Phase setting controls run duration and
commands DS state over the WebSocket fallback, but lockstep robot
code owns its DS state through the extension — so today you set the
real Driver Station to Autonomous/Teleop and Enable before Start,
exactly like the single-worker lockstep guide, and every worker
hears the same DS. Per-worker automatic enable is not implemented
yet; until it is, treat multi-worker enable behavior as unverified
and check the status table's enabled/pose columns on your first run.

You do **not** put any Fleet settings in robot code. For each worker,
Fleet starts the robot process with these **environment variables**
(settings passed to a program when it starts) already set:

| Variable | Value (worker `i`, counting from 0) | Meaning |
|---|---|---|
| `BANANASIM_LOCKSTEP` | `1` | Pause the robot clock; only advance when the sim pulses a slice |
| `BANANASIM_SHM_NAME` | `Local\BananaSimSharedStateV4_fleet_<i>` | Shared-memory name pairing this robot code with its own sim worker — each worker gets a different one so pairs never cross-talk |
| `HALSIMWS_PORT` | `3400 + i` | HALSim WebSocket port for this worker |
| `NT4_PORT` | `5900 + i` | NetworkTables port for this worker, so each worker's NT data (including analytical Limelight) stays separate |

Fleet also passes each worker its seed (worker `i` gets
`seedBase + i`; the seed is shown with the results, so a failing run
reproduces exactly). Because the variables are set by Fleet per
process, you do **not** need the `build.gradle` / `launch.json`
lockstep lines from the single-worker guide for Fleet runs — and you
should remove those lines if you added them earlier, or normal
BananaSim (Main) runs will look frozen (the robot clock stays paused
waiting for a lockstep sim that is not there).

### Optional: per-worker sweep variable

If you want each worker to test a slightly different variant — say 20
workers trying 20 auto routines, or 20 shooter speeds — Fleet can
deliver a different value to each worker through one environment
variable **you name**. Set the variable name and a list of values in
the Fleet window; worker `i` receives `values[i mod count]` (the list
cycles if there are more workers than values), and the value each
worker got is recorded next to its result. Your robot code reads the
variable at startup (for example `System.getenv("AUTO_VARIANT")` in
Java) and decides what it means — Fleet only delivers it.

The same value can also (or instead) be delivered over
**NetworkTables**: set a Sweep NT topic, e.g.
`/BananaSim/Fleet/SweepValue`, and Fleet runs one NT4 client per
worker, connected to that worker's NT server (`127.0.0.1`, port
`5900 + i` — your robot code's NT server must listen there; Fleet
passes it as the `NT4_PORT` environment variable). The value is set
before robot code spawns and republished for the whole run, so it is
there before enable; read it with a normal NT subscriber/string
entry. Values that parse as numbers are also published as a double
at `<topic>Numeric`, and every NT-sweep worker also gets
`/BananaSim/Fleet/WorkerIndex` and `/BananaSim/Fleet/Seed`.

The sweep variable is **optional and never required**. Leave both
the env var and the NT topic unset and every worker runs identical
robot code, which is the default.

## Choosing the environment

Every worker in a run uses the same environment selection (except
start-pose jitter and the sweep variable). Nothing is forced: cheaper
selections run faster and fit more workers, so pick only what your
test actually needs. Fractions are derived from the loaded field
pack — its dimensions, colliders, and piece layout — never hardcoded
to one season, so the same settings work every year.

| Setting | Choices | Meaning |
|---|---|---|
| Field pack | pack name/path | Which field to load (e.g. `Block_Field`) |
| Field extent | None / ¼ / ½ / Full | Kept fraction of the pack's field, Blue side: ½ = Blue half, ¼ = Blue quarter-length strip. Colliders/zones/spawners/pieces outside the kept part are dropped **in memory only** — `field.json` is never edited. None loads no field at all (flat floor) |
| Balls | None / Few / Half / Full | Kept fraction of the pack's placed pieces (Few = ⅛), spread evenly through the layout; spawner stock scales too, None disables spawners |
| Limelight | None / Analytical / Full | None (default) binds no vision. Analytical is the explicit opt-in for headless workers and publishes botpose over that worker's NT4 port. Full is Block 11 pixel vision, which needs a GL renderer and **cannot run in a headless worker** — it fails visibly rather than silently running without vision; use Main (or watch one member, below) for pixel vision |
| Robots per worker | 1 / 6 | 1 = just your robot. 6 = a full match in each worker (Blue 1–3 / Red 1–3 slots, station start poses from the pack) |
| Mechanisms | On / Off | Off = drive-only testing: mechanism/flywheel/roller stages are skipped, links hold pose, mass still counts. Much cheaper when you only care about driving |
| Match phase | Auto / Teleop / Full | Which phase to run; duration comes from the pack's own match timing, capped by the run duration you set |
| Start-pose jitter | position (m) ±, heading (°) ± | Seeded random offset to each worker's start pose, so a routine that only works from one perfect spot gets caught. The seed and exact jittered pose are recorded, so any failure reproduces |
| Battery | Fresh / Sagging | Fresh = the sidecar/calibrated model as-is. Sagging = a labeled preset derived from it (lower voltage, higher resistance) to catch routines that only work at full voltage |
| Sensor noise | Off / On | Seeded IMU gyro/accel noise (encoder noise is quantization only). Default Off for determinism |

The selected environment is printed at worker startup, including
kept/total collider and piece counts, so a result always says what
it was measured under.

## Running a fleet

Every field in the left-hand config panel, top to bottom:

| Field | What to put |
|---|---|
| Workers | How many worker pairs to run, 1–50. Start small (2–4) until one run works end to end |
| Speed (x) | Requested sim speed, 1–20×. Achieved speed in the status table is what you really got |
| Duration (sim s) | How many sim seconds each worker runs before finishing (e.g. 15 for an auto) |
| Headless exe | Pre-filled with the `FRCBananaSimHeadless.exe` next to `Fleet.exe`. Leave it unless you moved the files |
| Robot exe | Full path to your Release robot code `.exe`, normally `build\install\frcUserProgram\windowsx86-64\release\lib\frcUserProgram.exe` in the robot project (see "Building the robot exe and finding the right one"). Empty = headless-only free-running workers with no robot code and no lockstep — only useful for physics/benchmark smoke tests |
| Robot args | Command-line arguments for robot code. Normally empty |
| Robot profile | Dropdown of the robot profiles discovered under `Resources/Robots/` (folders with `sidecar.json`/`manifest.json`, e.g. `Robot Comp 2`, `Reference2026`) — pick one, no typing. "(default from banana_sim.cfg)" uses the configured default robot. A profile labeled "(no manifest.json)" is missing its CAD manifest on this PC and workers will fail to load it until the manifest is present |
| Discovered packs / Field pack | Pick a discovered field pack from the dropdown, or type a pack name/path. This is the field the workers load |
| Environment dropdowns | Field / Balls / Limelight / Robots per worker / Mechanisms / Phase / jitter / Seed / Battery / Sensor noise — see "Choosing the environment" above |
| Sweep env var / Sweep NT topic / Sweep values | Optional per-worker variant delivery — see "Optional: per-worker sweep variable". All empty = off |
| Watch enabled / Watch index / Watch render FPS | Optional 2D watched member — see "Watched member" below. Index counts from 0 |

Then press **Start**. Fleet spawns every
worker pair, and the status table fills in per worker: state
(running/paused/finished/failed), sim time, achieved speed (what you
actually got — if the PC cannot keep up, this reads lower than
requested; the results are still correct, just slower), CPU and
ack-wait per step, pose, and score. When a worker finishes, its final
pose, scores, seed, and sweep value land in the results table.

- **Pause** suspends the headless sim processes. Because lockstep
  stops pulsing, every robot clock is held too — the whole fleet
  freezes mid-run, exactly where it is. **Resume** releases it and
  the run continues from the same slice; pausing changes nothing
  about the results, only wall-clock time.
- **Stop** terminates every child process. On Windows all workers
  belong to a Job Object with kill-on-close, so Stop, closing Fleet,
  or even Fleet crashing leaves **zero orphan processes** behind.
- Out-of-range settings (0 or 51 workers, speed above 20×, lockstep
  with no robot executable) are rejected with a message, never
  silently clamped to something you did not ask for.

### Watched member

You can pick **one** worker to watch live while the rest run
headless. The watched member runs the identical physics and lockstep
as every other worker; it just also draws. Its render rate is
independent of sim speed — 30 FPS render at 20× sim speed shows one
frame per ~0.67 s of sim time, so motion looks steppy at high speed
even though the sim itself is exact. Lower the speed (or raise the
render FPS) if you want to follow the motion closely.

Honest limitation: the watched view is a **2D top-down view** (pose,
heading, score, status), not the full 3D renderer from Main, and it
does not give you Block 11 pixel-vision camera feeds. It answers
"where is the robot and what is it doing" at fleet scale; for 3D
visuals or real camera pipelines, run that one robot in Main.

## Benchmark and the machine profile

How many workers your PC can actually run depends on your CPU and on
the environment you selected, so Fleet can measure it. Set the
environment (and Robot exe, if you want robot code included in the
measurement — benchmark workers are the same worker pairs as a normal
run) exactly as you plan to run it, then **Run benchmark**. Its three
fields:

| Field | Meaning |
|---|---|
| Min acceptable speed (x) | Slowest per-worker achieved speed you still consider useful (default 5×). Only probe counts whose every worker achieves at least this can be recommended (if none do, the best measured is shown labeled below-floor) |
| Max probe (workers) | Highest worker count the sweep tries, up to the 50 cap. Lower it (e.g. 16) for a faster benchmark |
| Trial duration (sim s) | Sim seconds per probe count. Longer is steadier but slower; 15 s matches an auto |

**Cancel benchmark** stops the sweep and keeps whatever trials
finished. The benchmark probes several worker counts under **the
environment exactly as you selected it** — it never forces full
field, all balls, or full vision to make a worst case. The one thing
it does **not** take from your current settings is the Speed slider:
every probe requests 20× so the achieved speed measures what your PC
can actually sustain (probing at, say, 1.2× would cap every achieved
speed at 1.2× and measure nothing). Your current Workers value is
likewise ignored. For each probe it records wall time, per-worker
achieved speed, and aggregate throughput (total sim seconds per wall
second), then recommends the count at the throughput knee: the highest
total throughput where every worker still achieves at least the
minimum acceptable speed. Past the knee, more workers only add
contention. The recommended speed is the slowest worker's measured
achieved speed at that count (rounded down to 0.1×) — e.g. "4 workers
@ 5.6×" means 4 workers each sustained about 5.6×, not that you
should request 20× and hope.

The recommendation is saved to `Saved/fleet_profile.json`
(git-ignored, per-machine) together with your CPU, core count, RAM,
the probe table, and — importantly — a **label naming the environment
it was measured under**, e.g. "8 workers @ 10× — Field half, Balls
few, Limelight analytical, 1 robot/worker, mechanisms on, phase auto,
battery fresh, noise off, pack Block_Field". That label is the
contract:

- If your current selection matches the label, Fleet defaults the
  worker count/speed from the profile.
- If you change the environment, the old number is **not** silently
  reused — the GUI shows "not benchmarked for this environment" until
  you re-run the benchmark under the new selection. A count measured
  with no balls says nothing about a full-field run.
- The recommendation is advice only. The cap stays 50, and your
  override always wins: set 50 workers on a machine benchmarked for 8
  and Fleet will run 50 (achieved speed will just read lower).
  Overrides are saved in the profile too, so they persist.

## Threading & CPU Scheduling Guidance (Measured on 8C/16T)

Under **Threading & CPU scheduling**, Fleet defaults both **Jolt threads** and **CPU affinity** to **Auto**:

- **1-Robot Workers (`1 robot/worker`):** Lockstep workers and fleets larger than half your hardware threads (`workerCount > hw / 2`, or Balls `none`) automatically force `--jolt-threads 1`. At saturation (`workerCount >= hw`), `Auto` also pins single-thread workers **physical-core-first** before SMT siblings, avoiding Windows cross-core migration and straggler starvation without choking multi-threaded pools on low worker counts. Measured gains vs. unpinned headless default (`8` Jolt threads/worker):
  - **Active synthetic lockstep (`32` workers, `6 s`):** `597.3 agg sim-s/wall-s` (`15.17x` slowest worker, `0.888 s` wall) vs. `198.8 agg` (`4.85x`, `1.610 s`) unpinned (**3.0× aggregate throughput, 3.1× slowest-worker speed**).
  - **Free-running full-ball (`50` workers, `3 s`):** `717.8 agg sim-s/wall-s` (`8.23x` min) vs. `557.9` default (`-32%` process startup wall when cutting unused Jolt thread pools).
- **6-Robot Match Workers (`6 robots/worker`):** Multi-robot worlds run a per-slot worker pool alongside deterministic MT Jolt. Never pin `1..6` `6-robot` workers to single logical cores; instead `Auto` / `Core budget` splits `--jolt-threads = clamp(floor(hw / workerCount), 1, 8)` unpinned (`8, 8, 4, 2, 1` threads across `1, 2, 4, 8, 12` workers on 16T). At `6–12` `6-robot` workers, `Core budget` improves throughput by **`+20.4%` to `+26.8%`** (`106.8 agg`, `8.67x` min at `12` workers = 72 simultaneous robots) over fixed `8`-thread workers.
- **Packing Density (`1` vs `6` robots/worker):** When simulations do not require isolated robot fields, packing `8 × 6-robot` workers (48 robots total) completes in `0.500 s` (`12.05x` min) vs. `1.125 s` for `50 × 1-robot` (`8.23x` min).
- **Multi-Process Fleet vs. In-Process Threads:** External WPILib robot binaries (`frcUserProgram.exe`) carry process-global HAL statics and require separate OS processes (`FleetCoordinator`). For pure C++ headless sweeps with no external robot process (`FRCBananaSimHeadless --scenario inprocess-bench`), independent `SimulationWorld` instances on `32` threads scale to `1,504 agg sim-s/wall-s` uncapped (`19.93x` paced at `20x`).
- **Priority (`Below-normal`):** Optional checkbox for background runs so interactive desktop/IDE work stays responsive without measurable throughput loss.

## Ports and names (per worker)

Worker `i` (0-based) gets collision-free resources, checked at
launch, so 50 workers never fight over a port:

| Resource | Worker `i` | Worker 0 example |
|---|---|---|
| Shared-memory name | `Local\BananaSimSharedStateV4_fleet_<i>` | `Local\BananaSimSharedStateV4_fleet_0` |
| HALSim WebSocket port | `3400 + i` | 3400 |
| NT4 port | `5900 + i` | 5900 |
| Limelight port base | `6800 + 100·i` (HTTP/web/REST offsets inside that block; clear of the NT4 range) | 6800 |
| Seed | `seedBase + i` | 2352 (default base) |

Limelight ports are only bound when Limelight is Analytical or Full;
None binds no vision ports. Note the fleet ranges sit away from the
single-instance defaults (WS 3300, NT4 5810, Limelight 5800), so a
Main session and a fleet can coexist — except worker 0's Limelight
base, which is why you should not run a Main Limelight web UI and a
vision-enabled fleet at the same time.

## Troubleshooting

- **Workers RUNNING at sim 0.00, no telemetry.** Read the
  **Detail** column first, then the **Worker log** panel under the
  Workers table (pick the worker in the dropdown). The log tail
  shows both processes, prefixed `[fleet]` (the exact exe paths,
  SHM name, and `HALSIM_EXTENSIONS` Fleet launched with), `[sim]`
  (headless), and `[robot]` (robot code). Usual readings:
  *waiting for lockstep client (Ns of 30s)* means the headless sim
  is up but robot code's extension has not connected yet — check
  the `[robot]` lines for a crash or extension-load error;
  *robot code exited (code N) before connecting* means the robot
  process died (missing DLL, stale build, crash on startup) and
  Fleet fails the worker immediately instead of waiting out the
  connect timeout. A disabled robot is **not** a stuck worker:
  lockstep advances sim time while disabled, DS enable only
  controls motion. If the log shows the client connected and
  telemetry lines, the worker is running and the table updates
  from those lines.
- **Workers fail immediately / "port in use".** Something else is
  holding a fleet port: a previous Fleet or headless worker still
  running, or another app on the same port. Stop the other
  program and Start again. Fleet checks allocations at launch and
  tears down everything it already started if any worker fails to
  spawn, so a half-started fleet is never left behind.
- **Leftover processes after closing Fleet.** By design there should
  be none: the Windows Job Object kills every child when Fleet exits
  or crashes. If you do see stray `FRCBananaSimHeadless` or robot
  processes in Task Manager, they came from something else (a manual
  headless run, a VS Code sim launch) — end those, and if a Fleet run
  genuinely orphaned workers, that is a bug worth reporting with the
  worker count and speed you used.
- **Robot code never connects / connect timeout.** Check, in order:
  the Robot exe path points at a current Release sim build —
  `build\install\frcUserProgram\windowsx86-64\release\lib\frcUserProgram.exe`
  (not `linuxathena`, not `debug`) with a **Date modified** after
  your last code change; if the timestamp is old, rebuild with
  `.\gradlew.bat simulateNativeRelease` (see "Building the robot
  exe" above);
  `halsim_bananasim.dll` was recopied with
  `build_dll.bat` after updating BananaSim (a stale DLL fails
  visibly at connect instead of dropping frames). The worker log
  names the SHM name it is waiting on — it must match the
  `BANANASIM_SHM_NAME` Fleet set for that worker.
- **Worker robot code exits instantly / missing DLL
  (`-1073741515`).** Read the Worker log's `dll candidate` /
  `dll dir` / `PATH dirs added` lines: they name every folder
  checked, whether it exists, and where `wpilibc.dll` was (or was
  not) found in the project `build` tree. Usual cause: only the
  Debug build exists (VS Code Build/Simulate), so the release exe
  is stale and its release DLLs were never installed. Fix: run
  `.\gradlew.bat simulateNativeRelease` at the robot project root,
  point **Robot exe** at
  `build\install\frcUserProgram\windowsx86-64\release\lib\frcUserProgram.exe`,
  confirm its Date modified is fresh, and Start again (see
  "Building the robot exe" above).
- **Workers run but the robot never moves / never enables.** The
  Driver Station was not set to the right mode and Enabled before
  Start, or `halsim_ds_socket.dll` is missing from the robot
  project's install lib folder (Fleet adds it to
  `HALSIM_EXTENSIONS` itself when present). See the Driver
  Station note above — Fleet
  does not enable workers itself yet.
- **Robot code frozen in normal Main sim.** Lockstep variables from
  the single-worker setup are still set in `build.gradle` or
  `launch.json`. Fleet sets its own per process, so remove those
  lines (see "What your robot code needs").
- **Achieved speed far below requested.** The PC is saturated:
  fewer workers, a cheaper environment (fewer balls, mechanisms off,
  field extent ½), or run the benchmark and use its recommendation
  for that environment. Results stay deterministic — only wall time
  suffers.
- **`--limelight full` rejected.** Pixel vision needs a GL renderer
  and cannot run in headless workers. Use Analytical for the fleet,
  or Main for full vision.
- **A worker failed mid-run.** Its Detail column shows the failure
  reason and the Worker log panel has its last output lines from
  both processes; the rest of the fleet keeps running. The recorded seed (and
  sweep value) reproduces that worker exactly — re-run it alone at
  1×, or in Main, to debug.
