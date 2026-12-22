# Fleet GUI (Block 8C-3 / 8C-4)

Standalone ImGui app (its own window, not a Main panel) that runs
1–50 lockstep worker pairs through `FleetCoordinator`: each worker
is one `FRCBananaSimHeadless` process plus, optionally, one
robot-code process. CMake-only tool app — never add its sources to
the Visual Studio project (Main exe only).

## Files

- `FleetMain.cpp` — GLFW/ImGui entry point and `--smoke-test`
  (ImGui context + `FleetApp` construction + profile save/load
  round-trip in a temp file + worker-allocation uniqueness check;
  no window, exit 0/1).
- `FleetApp.h` / `FleetApp.cpp` — configuration panel, run
  control, benchmark/profile panel, worker/result tables, and the
  watched-member view.
- Coordinator and benchmark logic live in
  `FRCBananaSim/Source/Fleet/FleetCoordinator.h` and
  `FleetBenchmark.h`; this app only drives that API.

## Configuration

User-facing setup (finding the robot exe, `HALSIM_EXTENSIONS`,
first run, benchmark fields) is documented step by step in
[`Docs/FleetGuide.md`](../../../../Docs/FleetGuide.md). In short:
build robot code in WPILib VS Code, point **Robot exe** at
`<robot project>\build\exe\frcUserProgram\windowsx86-64\release\frcUserProgram.exe`,
launch Fleet from a terminal with `HALSIM_EXTENSIONS` set (the
`build.gradle` lines do not apply when Fleet launches the exe
directly), then Start.

- Workers 1–50 (hard cap; the benchmark only recommends), speed
  1–20x, per-worker duration in sim seconds.
- Headless exe defaults to `FRCBananaSimHeadless.exe` next to the
  Fleet exe. Robot exe + args are optional, and the robot profile
  is a dropdown of folders discovered under `Resources/Robots`
  (sidecar/manifest; passed as `--robot <name>`, default entry =
  `banana_sim.cfg` robot): with no robot exe the fleet runs headless-only
  (free-running, no lockstep, since there is no robot-code client
  to ack each 20 ms slice).
- Field pack: dropdown of packs discovered under
  `Resources/Fields` near the working directory or the exe, plus a
  text field for any pack name or path.
- Environment (applied to every worker, derived from the loaded
  pack — nothing season-specific): Field none/quarter/half/full,
  Balls none/few/half/full, Limelight none/analytical/full
  (full pixel vision needs a GL renderer and headless workers
  reject it), robots per worker 1/6, mechanisms on/off, phase
  auto/teleop/full, seeded pose jitter (position/heading), seed
  (worker *i* gets `seed + i`), battery fresh/sagging, sensor
  noise off/on.
- Threading & CPU scheduling: Jolt threads (`Auto`, `Core budget`,
  `1 thread/worker`, `Headless default`), CPU affinity (`Auto`,
  `Unpinned`, `Physical-first`, `Core-pair`), and optional
  below-normal worker priority. `Auto` uses 1T Jolt for 1R lockstep
  or `workerCount > hw/2`, scales `floor(hw/W)` Jolt threads unpinned
  for 6-robot matches (`+20-27%` at 6-12 workers), and pins 1R workers
  physical-core-first once `workerCount >= hw` (`3.0x` throughput at
  32 active lockstep workers on 8C/16T).
- Optional per-worker sweep variable: an environment-variable name
  plus a comma-separated value list; worker *i* gets
  `values[i % count]`. Off by default.
- Watched member: enable, worker index, and render FPS.

## Running

Start / Pause / Resume / Stop drive `FleetCoordinator`. Pause
suspends the headless workers, which stops lockstep pulsing and
holds every robot clock. The worker table shows live state, sim
time, achieved speed, CPU and ack-wait ms/step, pose, score, seed,
and sweep value; the results table lists finished workers with
exit code and final score. Configuration controls are disabled
while a fleet or benchmark is running.

## Benchmark and profile

"Run benchmark" sweeps probe counts (up to the max-probe setting)
on a background thread, running the environment exactly as
selected — no forced worst case — and can be cancelled. The knee
pick is the highest aggregate throughput whose every instance
achieved at least the min-acceptable speed. The recommendation is
labeled with the environment it was measured under; if the current
selection differs, the panel says "not benchmarked for this
environment" instead of reusing the number. "Apply
recommendation" copies it into the worker/speed controls; manual
override always wins and the cap stays 50.

The profile persists to `Saved/fleet_profile.json` (git-ignored),
resolved as `FRCBananaSim/Saved` under the working directory, or
under the exe's parent directory when the exe lives in a build
folder. It loads on startup (saved worker/speed/watch overrides
seed the controls) and is written after a benchmark or via "Save
overrides".

Every GUI field also persists to `Saved/fleet_last_run.json`, in
the same `Saved` folder as the profile. It auto-saves on change
(debounced), immediately on Start / Run benchmark, and on close,
and is restored on startup over the profile seeding, so the window
reopens exactly as it was left. Dropdowns are stored as label
strings, and a missing/corrupt file falls back to defaults without
being overwritten until a setting changes.

## Watched view

A 2D top-down canvas (ImGui draw list), labeled as such — it is
not a 3D render. The field rectangle uses `fieldLengthM` /
`fieldWidthM` parsed read-only from the selected pack's
`field.json` when the pack is found, otherwise a generic 2:1
rectangle (the label says which). The watched robot is a dot with
a heading tick and a pose trail, sampled and redrawn at the watch
render FPS, independent of sim speed.
