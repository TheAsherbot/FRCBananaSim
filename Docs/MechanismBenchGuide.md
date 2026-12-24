# FRC Banana Simulator — MechanismBench Guide

> **Other copy:** [FRCBananaSim/Source/Tools/MechanismBench/README.md](../FRCBananaSim/Source/Tools/MechanismBench/README.md) (keep both copies in sync).

**MechanismBench** is a standalone 3D physics test bench for isolating and testing **1, 2, 3, or N robot mechanisms** independently—without the rest of the robot colliding with or obstructing them, with or without WPILib robot code, and with a fully configurable multi-shape game-element spawner.

---

## Key Capabilities

1. **Multi-Mechanism Isolation**:
   - Load any robot folder (`manifest.json` + `sidecar.json` + `materials.json`) and check **1..N mechanisms** to test together (e.g., `IntakePivot` + `IntakeRoller`, or `Turret` + `Hood` + `Flywheel`).
   - Optionally include **Coupled & Child Parts** (power couplings, elevator cascades, four-bar loops, rollers, sensors, and child-link mechanisms) automatically.
   - Toggle **Include Root/Base Colliders**, **Include Bumpers**, **Per-Link Overrides**, **Carpet Floor (`y = 0`)**, **Pin Base Rigidly**, and adjust **Mount Offset / Tilt** in real time.
2. **Create or Edit Mechanism Sidecars (`SidecarConfigurator`)**:
   - Click **Launch SidecarConfigurator** directly from MechanismBench to open `SidecarConfigurator` on the active CAD folder (passing `--no-swerve` automatically when no `sidecar.json` exists yet).
   - Use **Auto-Generate Mech-Only** in `SidecarConfigurator` to build a swerve-free sidecar and save; MechanismBench automatically watches and reloads `sidecar.json` on save.
3. **Manual Control + Optional WPILib Robot Code**:
   - Run standalone without robot code using per-mechanism **Voltage**, **Closed-Loop Target (deg / m / RPM)**, **Step Input**, **Sine Sweep**, **Servo PWM**, **Differential Pitch/Roll**, and **Brake/Coast** controls.
   - Connect WPILib robot code at any time over **Shared Memory** or **HALSim WebSocket (`ws://127.0.0.1:3300/wpilibws`)**—selected mechanisms retain their original CAN/PWM IDs while commands for unselected mechanisms and swerve are safely ignored.
4. **Configurable Game Element Spawner (Not Just Balls)**:
   - Choose from **Built-in Presets** (`6" Foam Ball`, `2024 Note (Torus)`, `2025 Coral (Cylinder)`, `2025 Algae`, `2023 Cube`, `2023 Cone`), load `PieceType`s from any **`field.json` pack**, or customize shape (`Sphere`, `Box`, `Cylinder`, `Capsule`, `Cone`, `Torus`, `Compound`), size, mass, friction, restitution, squishiness `complianceK`, and color.
   - Place spawners with **`Shift + Left-Click`** in the 3D viewport or XYZ sliders, aim via **Speed + Azimuth/Elevation** or **Vx/Vy/Vz** + **Spin RPM**, and toggle **Apply Gravity** (`gravityFactor = 0.0` for straight-line feeds) and **Air Drag & Magnus Lift**.
   - Supports multiple spawners, burst/auto-feed, `Space` quick-fire, and 3D ballistic trajectory preview.
5. **Full Field Reference (Visuals + Colliders)**:
   - In the **Field Reference** window, pick a discovered `Resources/Fields` pack and click **Load Field**, or **Browse field.json...** for any pack. This uses the same shared field renderer and static collider bodies as Main/MatchRecorder, so spawned pieces and shots collide with the real field geometry (hub, ramps, walls) while you judge shooter performance against it.
   - The field is centered on the bench origin; use **Mount Offset** to place the mechanism where it would sit on the field, and **Focus Field** to frame mechanism + field. Loading from the Field Reference window focuses the camera once; loading a preset does not move it.
   - Field pieces are **not** auto-spawned and scoring/match logic does not run — the bench spawner owns pieces. Loading a field also selects that pack in the spawner and applies its first piece type. **Unload Field** removes the visuals and collider bodies.
   - While a field is loaded it replaces the bench carpet floor (no double ground); unloading restores the Carpet Floor toggle. The loaded field is saved in `.bench.json` presets; old presets without a field load as before.
6. **Simulation Transport + Live Velocities**:
   - The **Simulation** window pauses/resumes (**P** key), single-steps one 5 ms tick or ten ticks (**.** key steps once), and sets sim speed from 0.05x to 4x with preset buttons. Speed changes how many fixed steps run per tick, never the step size, so slow motion is the same physics.
   - **Show All Colliders** draws robot, game-piece, roller, and loaded-field colliders together.
   - The same window shows the newest game element's linear velocity, speed, angular velocity, and spin RPM, plus every selected mechanism's velocity.
7. **Direct Value Entry on Every Slider**:
   - Right-click (or double-click / Ctrl+Click) any numeric slider in the left or right panels to type an exact value, including unit expressions like `4in`, `45deg`, or `(12in + 4cm)/2`, exactly like the SidecarConfigurator. Both tools share the same widget code.
8. **Live ImPlot Telemetry & Bench Presets**:
   - Real-time plots for mechanism position/angle, velocity/RPM, and motor current, live beam-break/limit-switch/encoder states, projectile exit speed & carry distance, and `.bench.json` preset save/load.

---

## Building and Launching

```powershell
cmake --build build --config Release --target MechanismBench SidecarConfigurator
.\build\Release\MechanismBench.exe
```

### CLI Options
- `--robot <name|dir>` / `--manifest <path>` / `--sidecar <path>` / `--materials <path>`: Pre-select a robot or CAD folder on launch.
- `--preset <file.bench.json>`: Restore a saved MechanismBench preset on startup.
- `--smoke-test`: Run a headless initialization, isolation, non-ball spawn, and preset round-trip check.
