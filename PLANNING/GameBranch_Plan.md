# Game Branch: Playable BananaSim Showcase (.exe, Zero Setup)

## Goal

Bring back a **game branch** whose only job is a fun, playable, zero-setup
showcase of the BananaSim physics engine:

- Double-click one `.exe`, drive the real robot on the real field, intake,
  shoot, score, play a full match against the clock. No WPILib, no driver
  station, no configurators, no setup.
- Field pack, robot files (sidecar/manifest/visuals), and everything else
  needed are **baked into the bundle** (`package_release.py`-style packaging).
- Robot logic is **ported into the game branch as plain C++ modules** driving
  the sim plant directly. No WPILib, no Phoenix, no season code in the exe.
- Good UI: menus, pause/restart, HUD, camera choices, keyboard + controller.

This is a showcase/game, not a calibration or robot-code-testing tool. Main
and Dev keep their existing rules; the game branch gets exactly one relaxed
rule (duct tape, below) and nothing else changes.

### Decisions locked in (Asher, 2026-12-19)

| # | Topic | Decision |
|---|---|---|
| Q1 | Purpose | Fun playable game with good UI; show what the physics engine can do, with no setup. |
| Q2 | Packaging | Field + robot files + everything baked into a `.exe` bundle (extend `package_release.py`). |
| Q3 | Robot code | Ported into the game branch as plain C++ modules driving the sim plant directly. **No WPILib/Phoenix/season code in the exe**, no in-process season code. |
| Q4 | Input | Keyboard + controller. WASD drive, arrow keys rotate, **Shift = intake, Space = shoot, E = lift intake**. |
| Q5 | Drive frame | **Field-centric is the main/default** mode; robot-centric available as a toggle. |
| Q6 | Duct tape | Allowed **only on the game branch**, **only after asking Asher first**, and only to fix things. **Robot-logic modules: no duct tape at all.** |
| Q7 | Field fixes | Fix "bump not working" and "depot not working" (see reproduction note below). |
| Q8 | Limelight | **Analytical system** (Block 10 style): no rendering, no pixel detection. Computes camera pose/botpose from the robot's true pose with modeled latency/noise and hands it to auto-aim. |
| Q9 | Auto-aim | Turret auto-aim with **180-degree hard stops**, hood + shooter velocity auto-adjust for the correct shot, and **shoot-on-the-move**. Written properly, no duct tape. |
| Q10 | HUD | Only: game timer, shift timer, points on each side, current phase. **No balls-held counter.** |
| Q11 | Cameras | 3 driver-station locations; follow-robot facing red-to-blue; follow-robot facing blue-to-red. |
| Q12 | Match flow | Menus / pause / restart; match runs on the existing timeline + scoring systems. |

---

## User Review Required

> [!IMPORTANT]
> **Branch strategy.** The game lives on its own long-lived branch (working
> name `Game`) cut from `main`. Game-only code, baked assets, and any approved
> duct tape stay on that branch. Fixes that are real engine/field fixes
> (bump/depot root causes, if they turn out to be engine bugs) are made
> properly and cherry-picked back to Dev; game glue never merges back.

> [!WARNING]
> **Ported robot logic can drift from season code.** That is accepted by Q3:
> the game modules are a port, not the competition code. Auto-aim/SOTM math
> should be written so the *algorithms* (geometry, compensation, limits) are
> the same ones season code would use, even though the plumbing differs.

> [!NOTE]
> Per project rules, nobody edits `sidecar.json` / `field.json` by hand for
> this. The game bundles copies of the existing robot/field packs as-is; any
> tuning changes go through the configurators/FieldBuilder on Dev first, then
> get re-baked.

### Bump / depot: reproduce before fixing

Bump physics was previously confirmed working (ridge 0.170 m); the "ginormous
box" was a Main debug-wireframe bug, fixed in `86947c5`. Depot Channel strips
were verified as real walls. So "not working" in gameplay is most likely
**feel/traversal**, not missing colliders: e.g. robot beaching or losing
traction on the bump at game speeds, balls not feeding out of the depot,
intake unable to pick from the depot, or spawner behavior. Phase 4 starts by
reproducing exactly what fails in the game build, with numbers, before any
fix — and any fix that is duct tape needs Asher's OK first (Q6).

---

## Architecture

Reuse, don't rebuild. The game is a new front-end over existing systems:

```mermaid
flowchart LR
  subgraph Game["Game exe (Game branch only)"]
    IN["Input: keyboard + controller"]
    UI["Menus / HUD / cameras"]
    BOT["RobotLogic modules (ported, no duct tape)"]
    AIM["AutoAim + SOTM"]
    LL["Analytical Limelight"]
  end
  subgraph Engine["Existing BananaSim systems"]
    WORLD["SimulationWorld (1 kHz plant / 200 Hz Jolt)"]
    MATCH["MatchController + timeline"]
    SCORE["ScoringEngine + PieceManager"]
    RENDER["Renderer (PBR, tiers)"]
    FIELD["FieldLoader / field pack"]
    ROBOT["RobotAssembler + sidecar/manifest"]
  end
  IN --> BOT
  LL --> AIM --> BOT
  BOT --> WORLD
  WORLD --> SCORE --> MATCH
  MATCH --> UI
  WORLD --> RENDER --> UI
  FIELD --> WORLD
  ROBOT --> WORLD
```

Key reuse points:

- **`SimulationWorld`** — plant, Jolt, balls, net, rollers, contact. The game
  steps it exactly like Main does (same substep/Jolt scheduling; no special
  game timestep).
- **`MatchController` + field timeline** — auto/teleop/shifts/endgame, gated
  scoring zones, indicator lights. The HUD phase/shift timer read from here.
- **`ScoringEngine` / `PieceManager`** — scoring, spawners (depot!), piece
  reset. Points per side read from here.
- **`Renderer`** — existing PBR renderer and quality tiers; game picks a
  sensible default preset and exposes a simple quality setting.
- **`Playground` input + `SwerveIk.h`** — starting point for keyboard driving
  and swerve IK in the game layer (IK stays out of the engine, per existing
  architecture rule).
- **Analytical vision path** — Block 10-style analytical botpose still exists
  behind the headless opt-in (`VisionSystem::SetAllowAnalyticalHeadless`);
  the game uses that model (true pose → visible tags → botpose with modeled
  latency/noise), with **no camera rendering and no NT publishing** — the
  result is handed directly to auto-aim in-process.
- **`package_release.py`** — extended to produce the game bundle: exe +
  baked field pack + robot pack + runtime DLLs, one folder/zip, no install.

New code is confined to a game directory so the branch diff stays readable
and cherry-picking engine fixes back to Dev stays clean:

- `FRCBananaSim/Source/Game/` — app, input, HUD/menus, cameras.
- `FRCBananaSim/Source/Game/RobotLogic/` — ported robot modules + auto-aim.
  **No duct tape in this folder, ever (Q6).**

---

# Phase 1: Branch + exe skeleton, input, driving

Cut `Game` from `main`. Prove the loop: launch → menu → drive on the field.

#### [NEW] `FRCBananaSim/Source/Game/GameMain.cpp`, `GameApp.{h,cpp}`
- Owns window + `Renderer`; loads baked field pack + robot pack from paths
  relative to the exe (no pickers, no config).
- Fixed-step loop stepping `SimulationWorld` with Main's scheduling.
- Minimal menu (Play / Quit), pause (Esc), restart match.

#### [NEW] `FRCBananaSim/Source/Game/GameInput.{h,cpp}`
- Keyboard: WASD drive, arrow keys rotate, Shift intake, Space shoot,
  E lift intake, camera keys, pause.
- Controller: sticks drive/rotate, triggers/buttons mapped to the same
  actions (exact mapping = open question).
- **Field-centric default**, robot-centric toggle; field-centric reference
  follows the active camera/alliance side (open question).

#### [NEW] `FRCBananaSim/Source/Game/RobotLogic/DriveModule.{h,cpp}`
- Swerve IK (from Playground `SwerveIk.h`), field/robot-centric transform,
  speed/accel limits that feel good without lying about the plant.
- Commands go to the sim plant the same way Main/Playground drive it.

#### [MODIFY] `CMakeLists.txt`
- New `BananaGame` exe target linking `FRCBananaRuntime` + `FRCBananaRender`.
  CMake-only target (not added to the VS Main project).

**Done when:** double-click exe → menu → Play → drive around the full field
field-centric with keyboard and controller, pause/restart work, 60+ FPS on
Asher's PC at the default quality preset.

---

# Phase 2: Mechanisms, analytical Limelight, auto-aim, shoot-on-the-move

#### [NEW] `RobotLogic/IntakeModule.{h,cpp}`, `ShooterModule.{h,cpp}`, `TurretModule.{h,cpp}`
- Ported mechanism logic: intake pivot + rollers (Shift run, E lift),
  funnel/basket feed, flywheel spin-up, hood servo angle.
- Real limits and interlocks in the module (e.g. no shoot until flywheel at
  speed and turret on target, within a tolerance) — proper code, no duct
  tape, no gating that exists only to hide a physics problem.

#### [NEW] `FRCBananaSim/Source/Game/AnalyticalLimelight.{h,cpp}`
- From true robot pose + sidecar camera mount: which tags are visible
  (FOV/range), botpose estimate with modeled latency (ring buffer) and
  noise, tv/tx/ty equivalents for the auto-aim. No rendering, no NT.
- Latency/noise numbers come from the calibrated values where available;
  anything estimated is labeled as an estimate in code/settings.

#### [NEW] `RobotLogic/AutoAim.{h,cpp}`
- Target = hub (alliance-aware). Turret angle from botpose, clamped to the
  **180-degree hard stops**; when the target is outside turret range, the
  module says so (and optionally suggests/uses chassis rotation assist —
  open question).
- Hood angle + flywheel velocity solved from distance (projectile model
  fitted to the sim's ball aero, verified by script/harness, not guessed).
- **Shoot-on-the-move:** compensate aim point and shot velocity for chassis
  velocity (virtual target / velocity subtraction), verified by harness
  shots at several speeds/directions.
- Space = shoot: auto-aim runs while held (or toggled — open question),
  fires when on-target and at speed.

**Done when:** from anywhere in turret range, holding Space puts balls in the
hub while stationary and while driving; shots outside turret range fail
honestly (no magic wrap-around); harness numbers back the aim model.

---

# Phase 3: HUD, cameras, menus, match flow

#### [NEW] `FRCBananaSim/Source/Game/Hud.{h,cpp}`, `GameMenus.{h,cpp}`
- HUD **only**: game timer, shift timer, blue points, red points, current
  phase. Nothing else (Q10 — no balls-held counter).
- Menus: main menu, pause, match-end results, restart, quality setting,
  controls screen. Good-looking, not debug panels.

#### [NEW] `FRCBananaSim/Source/Game/GameCameras.{h,cpp}`
- 3 driver-station cameras (station poses from the field pack).
- Follow-robot facing red-to-blue; follow-robot facing blue-to-red.
- Smooth transitions between cameras; field-centric drive reference updates
  to match the view (or stays alliance-fixed — open question).

#### [MODIFY] match wiring in `GameApp`
- Full match: countdown, auto (drive disabled or scripted — open question),
  teleop shifts with hub gating + indicator lights, endgame, final score,
  restart resets field/pieces/robot.

**Done when:** a full match plays start to finish with correct phase/shift
timers, gated scoring, all 5 cameras, and a clean restart.

---

# Phase 4: Bump + depot fixes

- **Reproduce first** in the game build: drive the bump at game speeds from
  several angles; try to intake from the depot and score depot balls.
  Record what actually fails (beaching, traction, ball feed, spawner,
  geometry) with numbers/video.
- Root-cause fix in the proper layer:
  - Engine/field-data bug → fix properly, cherry-pick to Dev.
  - Game-feel issue (speeds, accel, intake reach in game tuning) → tune in
    game layer.
  - Anything that is duct tape → **ask Asher first** (Q6), document it in
    code with a `GAME-DUCT-TAPE:` comment naming what it papers over.
- RobotLogic modules stay duct-tape-free regardless.

**Done when:** bump is traversable at game speed without beaching, depot
balls can be intaked and scored reliably, and Asher confirms both feel right.

---

# Phase 5: Packaging + polish

#### [MODIFY] `package_release.py`
- Game bundle: `BananaGame.exe` + baked field/robot packs + DLLs in one
  folder/zip. No installer, no first-run setup, no writes outside the
  folder except optional settings.
- Asset paths resolved relative to the exe; missing-asset error is a clear
  message, not a crash.

#### Polish
- Default quality preset that holds 60 FPS on a typical gaming PC; quality
  setting in menus; loading screen (no white window).
- Sound (optional, open question), controller rumble on score (optional).
- README in the bundle: controls, cameras, how to restart.

**Done when:** unzip on a clean machine (no BananaSim checkout), double-click,
play a full match.

---

## Risks

| Risk | Mitigation |
|---|---|
| Ported robot logic drifts from season code | Accepted (Q3); keep algorithms identical, plumbing thin. |
| Game branch diverges; engine fixes hard to cherry-pick | Game code confined to `Source/Game/`; engine fixes made on Dev first when possible, cherry-picked to Game. |
| Duct tape creep | Q6 enforced: ask first, `GAME-DUCT-TAPE:` comments, never in RobotLogic. |
| Aim model doesn't match sim ball physics | Fit/verify projectile model against the sim by harness before tuning by feel. |
| Performance with full field + balls + PBR | Existing tiers/presets; default preset chosen by measured FPS, not vibes. |
| Baked assets go stale vs Dev tuning | Re-bake step in packaging; bundle stamps field/robot pack versions. |
| Controller variance | Standard XInput-style mapping via GLFW; keyboard always works. |

## Verification

| Phase | Check |
|---|---|
| 1 | Launch from bundle folder, drive full field KB + controller, field/robot-centric toggle, pause/restart, FPS noted. |
| 2 | Harness: aim solution vs simulated shots (stationary + moving, several ranges/speeds); in-game: Space scores from turret-range positions, honest failure outside range. |
| 3 | Full match start→finish: timers, phase, shift gating, score both sides, 5 cameras, restart resets everything. |
| 4 | Bump traversals + depot intake/score repeated runs; before/after numbers. |
| 5 | Clean-machine unzip → play; missing-asset message; settings persist. |

Every phase builds all existing targets cleanly on the Game branch too —
the game must not break Main/Playground/configurators on its own branch.

## Open questions for Asher

1. Alliance: play as blue, red, or pick in menu? (Affects field-centric
   reference, hub target, camera defaults.)
2. Auto period: sit still, scripted auto, or skip straight to teleop?
3. Shoot control: hold Space to aim+fire, or toggle aim and tap to fire?
4. Turret out of range: just can't shoot, or chassis auto-rotate assist?
5. Controller mapping preference (which buttons for intake/shoot/lift)?
6. Opponent: empty field (solo scoring), parked robots, or simple AI?
7. Sound/music: yes/no, and any style in mind?
8. Game name for the exe/window title?
