# FRC Banana Simulator — Sidecar Configurator & CAD Ingestion Suite

> **Other copy:** [FRCBananaSim/Source/Tools/Configurator/README.md](../FRCBananaSim/Source/Tools/Configurator/README.md) (keep both copies in sync).

The **Sidecar Configurator** is a dedicated graphical application designed for FRC robot teams to ingest exported CAD robot assemblies, inspect 3D kinematics, configure actuator and motor controllers, tune electrical and mechanical physics, and validate simulator schemas in real time.

---

## Table of Contents
1. [Core Architectural Concept: Manifest vs Sidecar](#1-core-architectural-concept-manifest-vs-sidecar)
2. [Building and Launching](#2-building-and-launching)
3. [Quickstart Guide](#3-quickstart-guide)
4. [Robot Project Management](#4-robot-project-management)
   - [Opening Robot Folders](#opening-robot-folders)
   - [Recent Robots History (Last 3 MRU)](#recent-robots-history-last-3-mru)
   - [Sample Robots](#sample-robots)
   - [One-Click Starter Sidecar Bootstrap](#one-click-starter-sidecar-bootstrap)
   - [Saving and Exporting](#saving-and-exporting)
5. [3D CAD Viewport & Camera Navigation](#5-3d-cad-viewport--camera-navigation)
   - [Viewport Controls & Navigation Presets](#viewport-controls--navigation-presets)
   - [Coordinate Frame & 3D Axes Convention](#coordinate-frame--3d-axes-convention)
   - [Camera Settings Modal](#camera-settings-modal)
   - [Gold Selection Highlighting & HUD Overlay](#gold-selection-highlighting--hud-overlay)
6. [CAD Hierarchy Panel](#6-cad-hierarchy-panel)
7. [Subsystem Inspector Panels](#7-subsystem-inspector-panels)
   - [Three-Line Segmented Navigation Bar](#three-line-segmented-navigation-bar)
   - [CAD Selection & Collider Inspector (Boxes, Cylinders, Convex Hulls & Arced Ramps)](#cad-selection--collider-inspector-boxes-cylinders-convex-hulls--arced-ramps)
   - [Swerve Drivetrain Panel](#swerve-drivetrain-panel)
   - [Mechanisms Panel (1-DOF Mechanisms & 2-DOF Differentials)](#mechanisms-panel-1-dof-mechanisms--2-dof-differential-wrists)
   - [Parametric FRC Bumpers Panel](#parametric-frc-bumpers-panel)
   - [Mechanical Couplings & Linkages Panel](#mechanical-couplings--linkages-panel)
   - [Sensor Suite Panel (IMUs, CANcoders, Beam Breaks, Limit Switches, Analog)](#sensor-suite-panel-imus-cancoders-beam-breaks-limit-switches-analog)
   - [Mass Reconciliation & Ballast Calibration](#mass-reconciliation--ballast-calibration)
   - [Nets & Flexible Covers Panel](#nets--flexible-covers-panel)
   - [Cameras & Vision Panel](#10-cameras--vision-panel-sidecarcameras)
8. [Real-Time Diagnostic Schema Linter](#8-real-time-diagnostic-schema-linter)
9. [Engineering Reference & FAQs](#9-engineering-reference--faqs)

---

## 1. Core Architectural Concept: Manifest vs Sidecar

FRC Banana Simulator enforces a strict architectural boundary between CAD mechanical structure and simulation physics:

```
[CAD Software (Fusion 360 / Onshape)]
                  │
                  ▼ Export via Banana Fusion Add-in
         ┌───────────────────┐
         │   manifest.json   │  <-- Mechanical Geometry & Kinematics
         └───────────────────┘
                  │
                  ▼ Ingested by SidecarConfigurator
         ┌───────────────────┐
         │   sidecar.json    │  <-- Physics, Motors, CAN IDs, Gear Ratios
         └───────────────────┘
                  │
                  ▼ Loaded by FRCBananaSim Engine
        [High-Speed Physics & HAL Simulation]
```

- **`manifest.json` (Read-Only CAD Data)**: Produced directly by your CAD exporter (e.g., Fusion 360 add-in). Defines the assembly link tree, mesh geometry files, collision primitives, physical joint constraints (revolute, prismatic, continuous, fixed), mass, center of mass, and 3x3 inertia tensors.
- **`sidecar.json` (Simulation & Electrical Sidecar)**: Defines everything that does not live in CAD: CAN bus IDs, motor controller models (`TalonFX`, `SPARK MAX`), gear reductions, mechanical efficiencies, Coulomb and viscous friction, battery/stator current limits, wheel radius calibration, and sensor mappings.

> [!NOTE]
> By separating the two, you can iterate on your CAD models (changing pocketing, lightening holes, or bracket dimensions) and re-export without ever losing your tuned motor PID constants, CAN bus mappings, or gear ratios!

---

## 2. Building and Launching

### Prerequisites
- Windows 10/11 64-bit
- CMake 3.20+
- Visual Studio 2022 (MSVC with C++20 support)
- OpenGL 3.3 compatible graphics card

### Build Commands
From the repository root:
```powershell
# 1. Generate CMake build tree
cmake -B build -S .

# 2. Build the Configurator in Release mode
cmake --build build --config Release --target SidecarConfigurator

# 3. Launch the application
.\build\Release\SidecarConfigurator.exe
```

---

## 3. Quickstart Guide

Getting your robot configured and ready for simulation takes just a few steps:

1. **Launch the Application**:
   ```powershell
   .\build\Release\SidecarConfigurator.exe
   ```
2. **Open Your Robot**:
   - Select **`Reference2026`** from the **Samples:** dropdown (or click **Browse...** to choose an exported CAD directory containing `manifest.json`).
3. **Generate Starter Sidecar**:
   - Click **Auto-Generate Starter** on the top toolbar. This automatically provisions a 4-module swerve drive, all 1-DOF mechanisms (elevators/arms), and an IMU.
4. **Tune Subsystems**:
   - Use the 3-row navigation bar on the right (`Swerve Drive`, `Mechanisms`, `Couplings`, `Sensors`, `Cameras & Vision`, `Bumpers`, `Nets`, `Mass & Scale`) to set motor types, gear ratios, CAN IDs, and sensors.
5. **Check Linter & Save**:
   - Ensure the bottom **Diagnostic Schema Linter** dock shows **0 Errors**.
   - Click **Save sidecar.json** on the top toolbar.
6. **Verify in Physics**:
   - Run the automated test suite to confirm your configuration loads and runs cleanly:
     ```powershell
     .\build\Release\FRCBananaSim_Tests.exe --round-trip
     ```

---

## 4. Robot Project Management

The top toolbar provides complete project loading, discovery, and saving operations:

```
[ CAD Folder: C:/Game Dev/.../Reference2026 ] [Open] [Browse...] | Recent: [ 1. Reference2026 v ] | Samples: [ Reference2026 v ] | [Camera Settings] [Auto-Generate Starter] [Auto-Generate Mech-Only] [Save sidecar.json] [Clear]
```

### CLI Arguments
- `--folder <dir>` / `--robot <dir>`: Open a CAD folder directly on launch.
- `--manifest <path>` / `--sidecar <path>`: Load explicit schema files on launch.
- `--no-swerve`: When opening a CAD folder without an existing `sidecar.json`, auto-generate a **Mechanism-Only** starter sidecar (0 swerve modules) ready for `MechanismBench`.

### Opening Robot Folders
- **Manual Path Entry**: Type or paste any relative or absolute path into the `CAD Folder:` box and click **Open**.
- **Native Windows Folder Browser**: Click **Browse...** to open a native Windows folder dialog and select the folder containing your robot's `manifest.json`.

### Recent Robots History (Last 3 MRU)
- The application automatically tracks the **last 3 opened robots**.
- The **Recent:** dropdown lets you switch between your recent robots in **one click** without re-typing long paths.
- Hovering over any item in the Recent dropdown displays its full disk path in a tooltip.
- The history list is persisted in `FRCBananaSim/Resources/Config/configurator_settings.json` under `"recentRobots"`.
- If a robot is already in your recent history, opening it re-promotes it to position 1 without duplicating entries.

### Sample Robots
- The **Samples:** dropdown lists ready-to-test robot assemblies packaged in `FRCBananaSim/Resources/Robots`:
  - **`Reference2026`**: Complete reference robot featuring a 4-module swerve drivetrain, 2-stage elevator, shoulder arm, intake, and IMU.
  - **`TestAssembly2026`**: CAD assembly used for stress-testing small component inertia tensors, wheel colliders, and optical beam-break rays.

### One-Click Starter Sidecar Bootstrap
- Clicking **Auto-Generate Starter** analyzes the loaded CAD `manifest.json` and automatically provisions:
  1. A complete 4-module Swerve Drivetrain binding front-left, front-right, back-left, and back-right modules based on coordinate geometry.
  2. 1-DOF Elevator mechanisms for all `prismatic` joints.
  3. 1-DOF Arm or Wrist mechanisms for all `revolute` / `continuous` joints (detecting turret/azimuth joints automatically).
  4. An IMU sensor bound to the base chassis link.
- Clicking **Auto-Generate Mech-Only** seeds all non-swerve joints as mechanisms starting from CAN ID 1 with **0 swerve modules** and disabled bumpers—ideal for standalone mechanism CAD assemblies tested in **MechanismBench**.
- To turn swerve off on an existing sidecar, uncheck **Swerve Drive Enabled** at the top of the Swerve Drive panel. That clears the module list (mechanism-only); checking it again in the same session restores your previous modules.
- Provides an immediate, valid baseline with zero linter errors.

### Saving and Exporting
- Clicking **Save sidecar.json** validates the configuration against the schema linter and formats/writes `sidecar.json` directly into the open robot directory.

---

## 5. 3D CAD Viewport & Camera Navigation

The center panel renders an interactive OpenGL 3D preview of your robot assembly, with real-time lighting, grid floor, coordinate axes, and selection highlighting.

### Viewport Controls & Navigation Presets
Navigate the 3D scene using mouse controls:

| Navigation Preset | Orbit | Pan | Zoom |
| :--- | :--- | :--- | :--- |
| **Fusion 360 (Default)** | <kbd>Shift</kbd> + Middle Mouse Button | Middle Mouse Button Drag | Mouse Scroll Wheel |
| **Blender** | Middle Mouse Button Drag | <kbd>Shift</kbd> + Middle Mouse Button | Mouse Scroll Wheel |
| **CAD Standard** | Left Mouse Button Drag | Right Mouse Button Drag | Mouse Scroll Wheel |

### Coordinate Frame & 3D Axes Convention

Across the entire Sidecar Configurator application, all 3D viewports, sliders, offset editors, and numeric inspector readouts follow a **unified, human-intuitive Robot Coordinate System**:

| Axis | Vector Direction | Robot Relative Meaning | Viewport Color & Triad Label |
| :---: | :---: | :--- | :--- |
| **$+X$** | Positive X | **Right side of the robot** ($-X$ is Left) | 🔴 **Red Arrow** (`+X (Right)`) |
| **$+Y$** | Positive Y | **Up towards ceiling** ($-Y$ is Down towards carpet) | 🟢 **Green Arrow** (`+Y (Up)`) |
| **$+Z$** | Positive Z | **Front / Forward of the robot** ($-Z$ is Back / Reverse) | 🔵 **Blue Arrow** (`+Z (Front)`) |

```
                 +Y (Up / Ceiling) [Green]
                 ▲
                 │
                 │   ▲ +Z (Front / Forward) [Blue]
                 │  /
                 │ /
                 └────────► +X (Right Side) [Red]
```

- **In-Scene Triad & Status Bar**:
  - The 3D viewport toolbar dynamically reminds you: `Axes: +X Right (Red) | +Y Up (Green) | +Z Front (Blue)`.
  - In-scene 3D origin arrows render billboarded arrowhead text labels (`+X (Right)`, `+Y (Up)`, `+Z (Front)`).
- **Physical Consistency Across All Panels**:
  - Link Center of Mass coordinates ($X, Y, Z$), Collider bounding box dimensions & origins, and Joint motion axes are automatically presented in this Robot Coordinate Frame.
  - When you adjust any $X, Y, Z$ offset (e.g. Swerve Module positions, Sensor mounts, or Ballast locations), positive values always move the component **Right ($+X$)**, **Up ($+Y$)**, or **Forward ($+Z$)**.

### Interactive 3D Orientation Gizmo & Canonical Orthogonal Snapping

In the bottom-left corner of the CAD viewport is a Blender/Fusion-style **3D Orientation Gizmo**:
- **Interactive Stalks & Axis Bubbles**:
  - **`+X` (Red)**: Snaps camera to the **Right View (+X)**.
  - **`-X` (Dark Red)**: Snaps camera to the **Left View (-X)**.
  - **`+Y` (Green)**: Snaps camera to the **Top View (+Y)** (Front $+Z$ oriented upward, Right $+X$ oriented rightward).
  - **`-Y` (Dark Green)**: Snaps camera to the **Bottom View (-Y)**.
  - **`+Z` (Blue)**: Snaps camera to the **Front View (+Z)**.
  - **`-Z` (Dark Blue)**: Snaps camera to the **Back View (-Z)**.
- **One-Click Orthographic Auto-Switch**:
  - Clicking any gizmo axis bubble automatically snaps the viewport camera to the exact canonical view and **switches projection to Orthographic (Ortho)** mode, providing a crisp, distortion-free technical drawing projection.
- **Hover Highlights & Tooltips**:
  - Hovering over any bubble illuminates a white highlight ring and displays a tooltip describing the viewpoint and action (e.g. `Right View (+X) - Click to snap [Orthographic]`).
- **Gimbal Lock Protection**:
  - The view matrix computation handles top-down and bottom-up vertical singularities seamlessly by auto-switching reference up-vectors, preventing numerical instability or flips.

### Orthographic vs. Perspective Projection Modes

- **Viewport Toolbar Toggle**:
  - A small button `[Projection: Perspective (P)]` / `[Projection: Ortho (O)]` on the CAD viewport header toggles between 3D perspective and 2D orthographic projection at any time.
- **Keyboard Shortcuts**:
  - <kbd>O</kbd>: Switch to Orthographic projection.
  - <kbd>P</kbd>: Switch to Perspective projection.
  - <kbd>1</kbd> / <kbd>Numpad 1</kbd>: Snap to Front view (+Z) [Ctrl+1 for Back (-Z)].
  - <kbd>3</kbd> / <kbd>Numpad 3</kbd>: Snap to Right view (+X) [Ctrl+3 for Left (-X)].
  - <kbd>7</kbd> / <kbd>Numpad 7</kbd>: Snap to Top view (+Y) [Ctrl+7 for Bottom (-Y)].
  - <kbd>5</kbd> / <kbd>Numpad 5</kbd>: Toggle Orthographic / Perspective projection.
- **Camera Preferences Persistence**:
  - All camera preferences—including `isOrthographic`, `cameraYaw`, `cameraPitch`, `cameraDistance`, `cameraTarget`, navigation preset, scroll zoom inversion, orbit inversions, sensitivities, and FOV—are automatically persisted to `configurator_settings.json` upon interaction and cleanly restored whenever the application launches.

### Camera Settings Modal
Click **Camera Settings** in the top toolbar to adjust:
- **Navigation Preset**: Switch between Fusion 360, Blender, or CAD Standard.
- **Projection & Optics**: Checkbox to toggle Orthographic projection directly.
- **Invert Mouse Wheel Zoom**: Toggle zoom direction to match personal preference.
- **Invert Orbit Direction (Horizontal X & Vertical Y)**: Customize horizontal turntable and vertical tilt orbit directions.
- **Field of View (FOV)**: Adjust between 20° and 90° (default 45°).
- **Orbit, Pan, and Zoom Sensitivities**: Fine-tune mouse tracking speed.
- All camera settings and positions are automatically saved across sessions in `configurator_settings.json`.

### Gold Selection Highlighting & HUD Overlay
- When you click any **Link**, **Joint**, or **Mechanism** in the hierarchy panel or the inspector, the viewport instantly draws that component highlighted in **Gold Wireframe & Silhouette**.
- The bottom-left of the 3D viewport displays a live **HUD Overlay** detailing:
  - Active Mechanism role and name.
  - Bound CAD Target Joint and kinematic type.
  - Bound Parent Link.

### Optical Beam Break 3D Line-of-Sight Rays
- When viewing sensors or authoring optical beam breaks, the 3D viewport renders real-time line-of-sight rays between the emitter and receiver:
  - **Beam Break Ray**: Rendered in **Emerald Green** (`#32CD32`) with endpoint markers (`emitterM` and `receiverM`).
  - **Occlusion Feedback**: Turns **Vibrant Amber/Gold** (`#FFD700`) when a dynamic game piece intersects the line of sight.
- Endpoints move and pitch rigidly in 3D screen space alongside their parent CAD link, allowing instant visual alignment with CAD mechanism throats and intake mouths.

---

## 6. CAD Hierarchy Panel

The left panel displays the structural tree ingested from `manifest.json`:
- **Links Tree**: Displays all rigid bodies with their mass (kg), collision shapes (boxes, cylinders, spheres, convex hulls), and visual meshes. Clicking any link highlights it in the 3D viewport and populates the CAD Selection tab.
- **Joints Tree**: Shows all kinematic joints, their parent/child link relationships, joint types (`revolute`, `prismatic`, `continuous`, `fixed`), and physical limits ($rad$ or $m$).
- **Subsystems Quick Jump**: Direct shortcuts to inspect the **Swerve Drivetrain**, **Mechanisms**, **Sensors**, or **Couplings**.

---

## 7. Subsystem Inspector Panels

The right panel features a clean **three-line segmented navigation bar** giving rapid access to all robot subsystems without text truncation or cramped single-line clipping:
- **Line 1 (Kinematics & Actuation)**: `[ CAD Selection ]` `[ Swerve Drive ]` `[ Mechanisms ]`
- **Line 2 (Linkages, Sensors & Vision)**: `[ Couplings ]` `[ Sensors ]` `[ Cameras & Vision ]`
- **Line 3 (Covers & Calibrations)**: `[ Bumpers ]` `[ Nets ]` `[ Mass & Scale ]`
- **Line 4 (Power)**: `[ Electrical / Battery ]`

### Unified Single-Control Numeric Sliders & Automatic Unit Conversion
Every numeric parameter across all inspector panels uses a **single unified control widget** (no redundant side-by-side duplicate boxes):
- **Click & Drag**: Drag horizontally with the left mouse button to smoothly scrub/slide values.
- **In-Place Direct Typing**: **Double-click**, **Ctrl+Click**, or **Right-click** on the box to enter text-edit mode in place.
- **CAD-Style Intelligent Unit Entry**: You can type values in whichever unit you are measuring or thinking in, and pressing <kbd>Enter</kbd> (or clicking away) will automatically convert the value into the field's target unit:

- **Distance / Dimension Fields (e.g. `Wheelbase (m)`, `Trackwidth (m)`, `Pos X (m)`, `Offset X (m)`)**:
  - Type `24"` or `24 in` $\implies$ automatically converts to `0.6096 m`.
  - Type `2.5 ft` or `2.5'` $\implies$ automatically converts to `0.7620 m`.
  - Type `600 mm` $\implies$ automatically converts to `0.6000 m`.
  - Type `60 cm` $\implies$ automatically converts to `0.6000 m`.
  - Type `0.884` or `0.884 m` $\implies$ stays `0.8840 m`.
- **Caliper Diameter Inputs**:
  - In `Caliper Diam (in)`: type `100 mm` $\implies$ converts to `3.937 in`.
  - In `Caliper Diam (mm)`: type `4"` or `4 in` $\implies$ converts to `101.6 mm`.
- **Mass Fields (e.g. `Bench Scale Mass (kg)`, `Ballast Mass (kg)`, individual component overrides)**:
  - Type `120 lbs` or `120#` $\implies$ converts to `54.431 kg`.
  - Type `54.4 kg` $\implies$ stays `54.400 kg`.
- **Angle Fields (e.g. `Magnet Offset (rad)`, `Travel Range (deg)`)**:
  - In `(rad)` fields: type `90 deg` or `90°` $\implies$ converts to `1.5708 rad`.
  - In `(deg)` fields: type `3.14159 rad` $\implies$ converts to `180.0 deg`.
- **Torque Fields (e.g. `Stall Torque (N*m)`)**:
  - Type `20 kg*cm` $\implies$ converts to `1.961 N*m`.
  - Type `15 in-lb` $\implies$ converts to `1.695 N*m`.
  - Type `10 ft-lb` $\implies$ converts to `13.558 N*m`.
- **Speed Fields (e.g. `Speed (s/60 deg)` vs `Free Speed (RPM)`)**:
  - In `(s/60 deg)`: type `100 rpm` $\implies$ converts to `0.100 s/60`.
  - In `(RPM)`: type `0.100 s/60` $\implies$ converts to `100 RPM`.
- **Mathematical Fractions & Gear Reductions**:
  - Type `1/9` into a coupling **velocity ratio** $\implies$ calculates `0.111111`. (Gear *reduction* fields are different: a 9:1 gearbox is entered as `9`, not `1/9` — see the FAQ.)
  - Type `24/2"` into wheelbase/trackwidth $\implies$ evaluates `12"` and converts to `0.3048 m`.
- **Mixed-Unit Arithmetic**: Terms can be combined with `+ - * /`, parentheses, fractions, and `pi`, each term carrying its own unit:
  - `1ft+2in`, `0.195m + 2"`, `(12in + 4cm)/2`, `(0.2m+5mm)` in a `(m)` field.
  - `1/4rad + 72deg` or `pi/2 rad` in a `(deg)` field; `90deg`, `90°`, or `0.5rad` likewise convert into whichever angle unit the field uses.
  - A bare number with no unit is taken in the field's own unit (e.g. `0.35` in a `(m)` field is 0.35 m; `30` in a `(deg)` field is 30°).
  - Dimensions must match the field: typing a length into an angle field (or an unknown unit) is rejected, the old value is kept, and an error tooltip explains why. Accepted values are clamped to the slider's range.

### CAD Selection & Collider Inspector (Boxes, Cylinders, Convex Hulls & Arced Ramps)
When you select any link in the **CAD Hierarchy** tree or click **`[ CAD Selection ]`** on the top navigation bar, the Inspector presents full physical and collision properties for that link:
- **Mass Properties**: Mass ($kg$), Center of Mass $[X, Y, Z]$, and $3 \times 3$ Rotational Inertia Tensor ($kg\cdot m^2$).
- **Collision Shapes**: Displays every attached collision shape (`box`, `cylinder`, `sphere`, `convex_hull`, or `arc_ramp`) exported from CAD.
- **Interactive Collision Overrides & Custom Colliders (Sidecar)**:
  - **`[+ Add Arc Ramp Collider]` Button**: Adds a brand-new parametric curved ramp collider directly to the selected link without needing to re-export CAD!
  - **`[+ Add Cylinder Collider]` Button**: Adds a custom cylinder collider (e.g. a roller/wheel proxy) to the link.
  - **`[+ Add Box Collider]` Button**: Adds a custom rectangular collider box to the link.
  - **Collision Mode Dropdown**: Toggle collision behavior for the selected link:
    - `auto_hulls`: Uses exported CAD colliders + any custom extra colliders.
    - `custom_proxy`: **Truly overrides the manifest** — every CAD collider on the link is dropped and only the custom extra colliders collide (legacy alias `manual`). There is no fallback to CAD geometry. With **zero extra colliders the link has no colliders at all** (its body becomes a non-colliding sensor), and the linter warns: *"'custom_proxy' with no custom extra colliders, so it has no collision. Add extra colliders or switch back to auto_hulls."* The one exception is virtual bumpers: if this link is the bumper target and bumpers are enabled, the bumper boxes are still added — so a `custom_proxy` chassis with no extras collides **only** through its bumpers. Add at least one extra collider (or switch back to `auto_hulls`) unless that is really what you want.
    - `none`: Drops the CAD colliders **and** the custom extra colliders. Virtual bumpers still apply if this link is the bumper target and bumpers are enabled (useful for internal mounting plates, electronic decks, or pass-through covers that nothing touches).
  - **Live 3D Viewport Preview**: Any added arc ramp or box immediately renders in the 3D CAD viewport as an interactive wireframe (highlighted in gold when selected). As you drag sliders or enter values, the wireframe updates in real time!
  - **Parametric Controls & Semantic Roles**:
    - **`Semantic Role`**: Dropdown specifying the collision behavior of the shape against game elements:
      - **`structure`**: Solid to all objects (game pieces, other robots, field elements).
      - **`ball_guide`**: Low-friction surface designed for guiding game pieces (ramps, funnels, hoods).
      - **`roller_housing`**: Ignored by game pieces in Jolt so they enter intake/flywheel rollers without rigid jamming, while still colliding with other robots and the field.
      - **`ignore_ball`**: Completely passes through game pieces (balls, notes, cones) while still being solid to robots and the field (ideal for mounting plates around throat/turret openings).
      - **`bumper`**: Outer bumper perimeter collision.
    - **`Material`**: Dropdown specifying physics material (`polycarbonate`, `aluminum_6061`, `steel`, `delrin`, `rubber_nitrile`, `bumper_fabric`).
    - **`Radius (m)`**, **`Sweep Angle (deg)`**, **`Start Angle (deg)`**, **`Extrusion Width (m)`**, **`Plate Thickness (m)`** (for Arc Ramps).
    - **`Curvature Axis Preset`**: Dropdown selecting the axis of rotation (`Robot Left-Right / Pitch`, `Robot Up-Down / Yaw`, `Robot Front-Back / Roll`, or custom).
    - **`Local Offset (+X=Right, +Y=Up, +Z=Front)`**: Position sliders to place the collider anywhere on the robot in intuitive robot coordinates.
    - **`[Delete Collider]`**: Remove any custom collider with one click.
  - **Sidecar JSON Persistence (`collisionOverrides.extra`)**: Saved directly to `sidecar.json` upon <kbd>Ctrl+S</kbd>:
    ```json
    {
      "link": "intake_link",
      "mode": "auto_hulls",
      "extra": [
        {
          "name": "intake_feeder_arc",
          "type": "arc_ramp",
          "origin_m": [0.0, 0.40, 0.17],
          "rotation_quat": [1.0, 0.0, 0.0, 0.0],
          "radius_m": 0.38,
          "sweep_angle_deg": 65.0,
          "start_angle_deg": 15.0,
          "width_m": 0.28,
          "thickness_m": 0.00635,
          "axis": [0.0, 1.0, 0.0],
          "material": "polycarbonate",
          "role": "ball_guide"
        }
      ]
    }
    ```

### Swerve Drivetrain Panel
- **Mechanism-Only Mode (0 Swerve Modules)**: Valid sidecars may have `0` swerve modules for mechanism-only CAD exports and **MechanismBench** testing. Use **Clear Swerve Modules (Switch to Mechanism-Only Mode)** to strip swerve from a sidecar, or **Create 4 Default Modules** to re-enable full-robot swerve.
- **Chassis Link Binding**: Dropdown selecting the main robot frame/chassis link from the CAD manifest.
- **COTS Module Presets**:
  - Swerve Drive Specialties: **MK4**, **MK4i**, **MK4n**, **MK5i**, **MK5n** (supporting **L1**, **L2**, and **L3** / **R1**, **R2**, **R3** gear ratios).
  - WestCoast Products: **SwerveX**, **SwerveX2** (supporting Standard, High-Speed, and Flipped configurations).
  - REV Robotics: **MAXSwerve** (supporting 12T, 13T, 14T pinion variations).
  - **Automatic Preset Recognition on Load**: When loading a sidecar, the configurator inspects the drive and steer ratios and wheel radius against all COTS presets. If a match is found (e.g. Reference2026 matches SDS MK5n R3), the module family and ratio dropdowns automatically default to that preset, displaying green `[COTS Preset Active]` confirmation (or orange `[Custom / Modified]` if custom ratios are used).
  - **Custom**: Full parametric override of drive and steer gear ratios.
- **Actuators (CAN DC Motor vs PWM Servo)**:
  - Toggle between industrial brushless CAN motors (Kraken X60, Falcon 500, NEO, NEO Vortex, CIM) and PWM Servos.
  - **GoBILDA & Custom Servo Presets**: Pre-configured specs for GoBILDA Super Speed (300 RPM), Speed (115 RPM), Torque (60 RPM), Swyft Speed (200 RPM), Balanced (115 RPM), Swyft Torque (60 RPM), or **Custom**.
  - **Custom Servo Specs**: Direct input for Operating Voltage ($V$), Stall Torque ($kg\cdot cm$), Speed ($s/60^\circ$ and automatic RPM conversion), Stall/Free Currents ($A$), and Travel Range ($^\circ$).
- **Wheel Caliper Wear Calculator**:
  - Enter physical caliper measurements (diameter in $mm$ or radius in $m$) of worn or brand-new tread wheels (e.g. 98.5 mm).
  - Automatically calculates the exact effective radius ($m$) and applies it to all modules.
- **4-Module Matrix (Front-Left, Front-Right, Back-Left, Back-Right)**:
  - **Symmetrical Axle Geometry Helper**: Enter **Wheelbase (Z / Front-Back)** ($m$) and **Trackwidth (X / Left-Right)** ($m$) to automatically place all 4 modules symmetrically:
    - **FL**: $(-X\text{ Left}, +Z\text{ Front})$
    - **FR**: $(+X\text{ Right}, +Z\text{ Front})$
    - **BL**: $(-X\text{ Left}, -Z\text{ Back})$
    - **BR**: $(+X\text{ Right}, -Z\text{ Back})$
  - **Per-Module Position Sliders (+X=Right, +Y=Up, +Z=Front)**:
    - `Pos X (Left [-] / Right [+]) (m)`
    - `Pos Y (Elevation / Up [+]) (m)`
    - `Pos Z (Back [-] / Front [+]) (m)`
  - Drive Motor CAN ID & Steer Motor CAN ID.
  - CAN Bus Assignment: **`roboRIO (rio)`** vs **`CANivore (canivore)`**.
  - Inversion toggles for drive and steer motors.
  - Absolute steering encoder offset ($rad$ or $deg$).

### Mechanisms Panel (1-DOF Mechanisms & 2-DOF Differential Wrists)
Configure arms, elevators, flywheels, intakes, wrists, turrets, and differentials:
- **Mechanism Roles**:
  - `elevator`: Prismatic motion along an axis.
  - `arm`: Revolute joint operating against gravity.
  - `wrist`: Revolute joint mounted on an arm or carriage.
  - `turret`: Azimuth yaw rotation perpendicular to gravity.
  - `flywheel`: High-speed spinning wheel for shooting game pieces.
  - `intake`: Roller or deployable intake joint.
  - `differential`: 2-DOF differential wrist driving coupled pitch and roll motions.
- **Mechanism Nickname**: Custom code/telemetry identifier (e.g., `shooter_hood`, `coral_elevator`, `diff_wrist`).
- **Dynamic CAD Joint Filtering**:
  - Choosing `elevator` restricts the Target Joint dropdown to only **prismatic** joints.
  - Choosing `arm`, `wrist`, `turret`, `flywheel`, or `intake` restricts the dropdown to **revolute** and **continuous** joints.
  - Choosing `differential` presents dual joint pickers (`Pitch Joint` and `Roll Joint`) strictly populated with **revolute** joints.
- **2-DOF Differential Mechanism Topology (2 Outputs & 2 Inputs)**:
  - **2 Kinematic Outputs (Joint Kinematics)**:
    - Pitch Joint and Roll Joint dynamic pickers populated strictly with CAD revolute joints.
    - Differential Types: `symmetric_bevel`, `custom_matrix`, `core_xy`, `coupled_arm`.
    - Independent Pitch ($G_p$) and Roll ($G_r$) gear reduction inputs, or full 2x2 coupling matrix ($M_{00}, M_{01}, M_{10}, M_{11}$).
    - Independent Coulomb friction and viscous damping parameters for each output joint.
  - **2 Actuation Inputs (Input Power Sources)**:
    - **Input Power Source 1 (Motor / Actuator A)**:
      - Independent Actuator Type: Industrial CAN DC Motor vs PWM Servo.
      - Motor / Servo Preset: Kraken X60, Falcon 500, NEO, NEO Vortex, CIM, GoBILDA presets, or Custom specs.
      - Primary Hardware Controller: Model (`CTRE_TalonFX`, `CTRE_TalonSRX`, `REV_SPARK_MAX`, `REV_SPARK_Flex`), CAN ID, CAN Bus (`rio` vs `canivore`), Invert flag.
      - Electrical Limits: Independent Stator Current Limit ($A$) and Supply Current Limit ($A$).
    - **Input Power Source 2 (Motor / Actuator B)**:
      - Independent Actuator Type: Industrial CAN DC Motor vs PWM Servo.
      - Motor / Servo Preset: Kraken X60, Falcon 500, NEO, NEO Vortex, CIM, GoBILDA presets, or Custom specs.
      - Primary Hardware Controller: Model, CAN ID, CAN Bus, Invert flag.
      - Electrical Limits: Independent Stator Current Limit ($A$) and Supply Current Limit ($A$).
    - **Follower Controllers Table**:
      - For heavy differential mechanisms (e.g. dual-motor-per-side differential wrists), add arbitrary follower motor controllers mapped to either Input A or Input B.
- **Multi-Controller Hardware Matrix**:
  - ImGui table managing the primary **Leader** controller and arbitrary **Follower** controllers.
  - Controller Model: `CTRE_TalonFX`, `CTRE_TalonSRX`, `REV_SPARK_MAX`, `REV_SPARK_Flex`.
  - CAN ID and CAN Bus (`roboRIO (rio)` vs `CANivore (canivore)`).
  - Individual controller Invert (`Inv`) flags.
- **Electrical Current Limits**:
  - Stator Current Limit ($A$) and Supply Current Limit ($A$).
- **Transmission Dynamics**:
  - Gear Reduction Ratio ($G:1$).
  - Mechanical Efficiency ($\eta \in [0.5, 1.0]$).
  - Coulomb Friction ($N\cdot m$) and Viscous Damping ($N\cdot m \cdot s / rad$).
- **Role-Specific Parameters**:
  - Flywheel: Rotor moment of inertia ($kg\cdot m^2$), shooter wheel mount offset ($X=\text{Right}, Y=\text{Up}, Z=\text{Front}$ in meters), and spin axis vector ($+X=\text{Right}, +Y=\text{Up}, +Z=\text{Front}$).
  - Driven Rollers & Shafts (Flywheel & Intake): Per-shaft radius/length, surface material, **Compliance Stiffness** ($N/m^{1.5}$), **Solid Core Radius** ($m$, `0` = auto 45% impenetrable inner hub), and **High-RPM Centrifugal Wheel Expansion** (**Max Diameter Expansion** in $m$ and **Expansion Ref Speed** in $\text{RPM}$, with an outer expansion preview ring rendered in the 3D viewport). When an `intake` mechanism has `coulombFriction = 0` and `viscousDamping = 0`, the runtime seeds a baseline passive bearing/belt drag floor in Coast mode rather than allowing frictionless freewheeling.
  - Elevator: Drum radius ($m$), carriage mass ($kg$), constant spring assist force ($N$).

### Parametric FRC Bumpers Panel

Configure physical FRC bumpers parametrically without needing them modeled in CAD. This enables realistic chassis-to-chassis impacts, field boundary collisions, center-of-mass shift, and bumper zone legality verification:

- **Bumper Enable Toggle**: Instantly activate or deactivate virtual bumper physics colliders and visual wireframes.
- **Target Link Binding**: Dropdown selecting the rigid link where bumpers mount (defaults to `base_link` chassis).
- **Parametric Bumper Shapes**:
  - **`perimeter` (Standard FRC Box Frame)**: 4 individual rectangular bumper colliders enclosing the entire robot perimeter (Front, Back, Left, Right).
  - **`u_shape` (Intake Cutout)**: 3-sided bumper frame (Left, Right, Back) with a front opening cutout of width $W_{\text{cutout}}$ for ground-pickup intakes.
  - **`box`**: Single solid bounding box enclosing the robot outer footprint.
- **Parametric Dimensions & Offsets (+X=Right, +Y=Up, +Z=Front)**:
  - **Outer Width (X / Left-Right)** ($m$ or $in$): Total lateral span of bumper exterior.
  - **Outer Length (Z / Front-Back)** ($m$ or $in$): Total longitudinal span of bumper exterior.
  - **Bumper Height (Y / Up-Down)** ($m$ or $in$): Vertical height of the bumper wood and pool noodle structure (Standard FRC rule is $5.0\text{ inches} = 0.127\text{ m}$).
  - **Wall Thickness** ($m$ or $in$): Thickness of plywood backing plus foam noodles (Standard FRC rule is $3.25\text{ inches} = 0.08255\text{ m}$).
  - **Front Cutout Width (X / Left-Right)** ($m$ or $in$): Width of the front opening for `u_shape` intake frames.
  - **Center Offset X (Left [-] / Right [+])** ($m$): Lateral centering offset.
  - **Center Offset Y (Elevation / Up [+])** ($m$): Height of the bumper centerline above the robot floor plane.
  - **Center Offset Z (Back [-] / Front [+])** ($m$): Longitudinal centering offset.
- **Real-Time FRC Bumper Zone Legal Verification**:
  - Evaluates the bumper's bottom edge elevation $Y_{\text{bottom}} = \text{offset}_Y - \text{height}_Y / 2$ and top edge elevation $Y_{\text{top}} = \text{offset}_Y + \text{height}_Y / 2$ above the carpet floor ($Y=0$).
  - Displays instant visual badges:
    - 🟢 `[LEGAL in 0.5" - 7.5" Zone (Y Above Floor)]`: Both bottom and top edges remain inside the legal FRC bumper zone ($0.0127\text{ m}$ to $0.1905\text{ m}$).
    - 🔴 `[ILLEGAL: Bumpers exceed 0.5" - 7.5" FRC Bumper Zone!]`: Warns when bumper elevation violates competition rules.
    - 🟢 `[LEGAL Mass (<= 15 lbs)]` vs 🔴 `[ILLEGAL Mass (> 15 lbs / 6.804 kg)]`: Monitors total bumper assembly weight.
- **One-Click Helpers**:
  - **`Fit to Swerve Module Footprint`**: Calculates maximum module absolute $(X, Z)$ positions, adds standard wheel radius plus $3.25\text{ inch}$ bumper thickness margin, and sizes Outer Width ($X$) and Outer Length ($Z$) automatically.
  - **COTS Thickness & Height Shortcuts**: One-click buttons to set standard FRC 5" height and 3.25" thickness.
- **Physics Collider & Inertia Ingestion**:
  - When enabled, `RobotAssembler` constructs exact oriented Jolt collision boxes for each perimeter segment and adds composite mass and rotational inertia to the chassis body.
  - Viewport renders a real-time colored wireframe (Blue, Red, or Black) matching bumper placement.
- **JSON Schema in `sidecar.json`**:
  ```json
  "bumpers": {
    "enabled": true,
    "targetLink": "base_link",
    "shape": "perimeter",
    "length_m": 0.884,
    "width_m": 0.884,
    "height_m": 0.127,
    "thickness_m": 0.08255,
    "cutoutWidth_m": 0.400,
    "offset_m": [0.0, 0.090, 0.0],
    "mass_kg": 6.804,
    "material": "bumper_fabric",
    "color": "blue"
  }
  ```

### Mechanical Couplings & Linkages Panel
Dedicated subsystem inspector for mechanical transmissions between joints and kinematic loop closures:
- **Power Transmission Couplings (`power_coupling`)**:
  - Connect a driver (Master) joint to a driven (Slave) joint.
  - Transmission Type: `gear`, `belt`, `chain`, `cable`, or `virtual_fourbar`.
  - Velocity ratio ($\omega_{\text{slave}} / \omega_{\text{master}}$) with direct input and slider.
  - Inverted direction checkbox.
  - Mechanical efficiency ($\eta \in [0.5, 1.0]$) and backlash/deadband ($rad$).
- **Multi-Stage Elevator Cascades (`elevator_cascade`)**:
  - Couples multi-stage linear lift travel ($x_k = k \cdot x_1$).
  - Stage table with `+ Add Cascade Stage`, dynamic joint dropdowns filtered strictly to `prismatic` joints, and individual ratio multipliers ($k$).
- **Four-Bar Kinematic Loops (`four_bar_loop`)**:
  - Models closed planar four-bar linkages without expensive physics solver iterations.
  - Joint Chain: Crank joint (driven), Coupler joint, and Follower joint (all from CAD).
  - Loop Closures: Closure parent link, closure child link, 3D parent anchor point ($X=\text{Right}, Y=\text{Up}, Z=\text{Front}$ in meters), 3D child anchor point ($X=\text{Right}, Y=\text{Up}, Z=\text{Front}$ in meters), and closure rotation axis vector.
- **Solver Modes**:
  - `analytic_coupled`: Direct high-speed closed-form constraint solver running at 100x real-time speed.
  - `jolt_constraint`: Jolt multi-body constraint fallback.

### Sensor Suite Panel (IMUs, CANcoders, Beam Breaks, Limit Switches, Analog)
Author and calibrate all sensory instrumentation for autonomous navigation, mechanism feedback, and physical game piece detection:
- **CTRE Pigeon 2.0 (`imu_pigeon2`)**:
  - 6-axis IMU reporting yaw, pitch, roll, angular rates, and 3-axis linear accelerations.
  - CAN ID and CAN Bus assignment (`roboRIO (rio)` vs `CANivore (canivore)`).
  - Rigid mounting to any CAD parent link with 3D offset coordinates ($+X=\text{Right}, +Y=\text{Up}, +Z=\text{Front}$ in meters).
  - Real-world stochastic noise modeling: Gyro noise standard deviation ($rad/s$), gyro bias random walk ($rad/s^2$), and accelerometer noise ($m/s^2$).
- **Kauai Labs navX2 (`imu_navx`)**:
  - 6-axis IMU supporting `SPI (Onboard)`, `I2C (Onboard)`, or `I2C (MXP Extension)` bus interfaces.
  - Mount parent link and 3D offset coordinates ($+X=\text{Right}, +Y=\text{Up}, +Z=\text{Front}$ in meters).
  - Drift and noise parameters.
- **CTRE CANcoder (`cancoder`)**:
  - Absolute magnetic angular encoder over CAN (`rio` vs `canivore`).
  - Dynamic CAD target joint binding filtered strictly to revolute and continuous joints.
  - Sensor-to-mechanism gear ratio, absolute magnet offset calibration in radians and degrees, inversion flag, and CPR (4096).
- **Optical Beam Break (`beam_break`)**:
  - roboRIO Digital I/O (DIO) channel assignment $[0..31]$.
  - Physical ray-cast line segment (`emitterM` and `receiverM`) defined relative to parent CAD link frame.
  - Real-time Jolt narrow-phase optical occlusion query (`NarrowPhaseQuery::CastRay`) against dynamic `GamePiece` bodies.
  - Normally Closed (NC) vs Normally Open (NO) switch logic and debounce filter duration in milliseconds.
- **Limit Switch (`limit_switch`)**:
  - Hardware connection routing: **roboRIO DIO Channel** $[0..31]$ or **Hard-Wired to Motor Controller CAN ID**.
  - Limit direction: `forward` vs `reverse`.
  - Dynamic target joint binding with physical trigger range band (`Trigger Min` and `Trigger Max` in radians or meters).
  - Normally Closed (NC) logic and debounce filter duration in milliseconds.
- **Analog Input (`analog_input`)**:
  - roboRIO Analog Input channel assignment $[0..7]$.
  - Dynamic joint binding for continuous analog potentiometers and pressure transducers.
  - Direct 0V to 5V linear span calibration (`Min Value @ 0V` to `Max Value @ 5V`).
- **LaserCAN (`laser_can`) & Color Sensor V3 (`color_sensor`)**:
  - Grapple LaserCAN TOF distance sensing with CAN ID, CAN bus, and 3D link offset ($+X=\text{Right}, +Y=\text{Up}, +Z=\text{Front}$).
  - REV Color Sensor V3 over I2C (`Onboard` vs `MXP`) with 7-bit device address.
- **REV Through Bore Encoder (`rev_through_bore`, REV-11-1271)**:
  - Dual-mode absolute and optical quadrature rotary shaft encoder.
  - **Absolute Mode (PWM Duty Cycle)**: 10-bit/12-bit absolute position readout ($0$ to $2\pi\text{ rad}$) routed through either a single roboRIO DIO channel (`dioChannel` $[0..31]$) or plugged directly into a SPARK MAX / SPARK Flex data port via 10-pin ribbon cable (`attachToControllerCanId`).
  - **Relative Quadrature Mode (A/B)**: Optical quadrature with 2048 cycles/revolution ($8192\text{ CPR}$ with 4x decoding) requiring dual roboRIO DIO channels (`dioChannel` for Channel A and `secondaryDioChannel` for Channel B $[0..31]$).
  - Target joint binding (revolute/continuous), gear reduction ratio, zero offset calibration (radians with degrees readout), and counting inversion.
- **AndyMark LIDAR-Lite v3 / CAN Lidar (`andymark_lidar3`, am-3829 / am-5684)**:
  - Multi-interface optical Time-of-Flight (ToF) distance rangefinder.
  - **CAN Bus Mode (am-5684 CAN Lidar)**: Communicates over `rio` or `canivore` CAN bus with configurable CAN ID (default 35).
  - **I2C Mode (am-3829 LIDAR-Lite v3)**: Communicates over `i2c_onboard` or `i2c_mxp` with 7-bit device address (default `0x62` / 98 decimal).
  - **DIO PWM Mode (am-3829 PWM Mode)**: High-resolution pulse width measurement ($10\ \mu\text{s/cm}$) on roboRIO DIO $[0..31]$.
  - Rigid link mounting with 3D translation offset in Robot Frame ($+X=\text{Right}, +Y=\text{Up}, +Z=\text{Front}$ in meters) and 5-way pointing presets (Front $+Z$, Rear $-Z$, Left $-X$, Right $+X$, Down $-Y$).
  - Configurable minimum and maximum ranging bounds ($0.03\text{ m}$ to $40.0\text{ m}$), measurement noise standard deviation, and one-click AndyMark device presets.
- **Diagnostic Sensor Linter Rules**:
  - Real-time detection of duplicate CAN IDs across swerve, mechanisms, and sensors.
  - Real-time detection of duplicate DIO channels across beam breaks, limit switches, LIDAR PWM, and dual-channel REV Through Bore encoders (including Channel A vs Channel B self-collision).
  - Real-time detection of duplicate Analog channels across analog transducers.
  - Instant validation of target joints, parent links, sensor ray endpoints, attached motor controller CAN IDs, and LIDAR ranging bounds ($R_{\text{min}} < R_{\text{max}}$).

### Mass Reconciliation & Ballast Calibration
Reconcile the difference between your theoretical CAD model weight and the real-world scale weight without modifying CAD files:
- **Scale Weight Input**: Input the robot's physical weight as measured on inspection scales ($kg$ or $lbs$) and see real-time weight deficit or surplus.
- **Mode A (Proportional Robot Scaling)**: Uniformly scales all link masses and rotational inertia tensors by a global multiplier ($M_{\text{effective}} = M_{\text{cad}} \times \text{multiplier}$).
- **Mode B (Unmodeled Ballast Offset)**: Injects concentrated point masses (e.g. 12V battery, radio, wire harness, brass ballast weights) onto a specific target link at 3D offset coordinates ($+X=\text{Right}, +Y=\text{Up}, +Z=\text{Front}$ in meters):
  - `Offset X (Left [-] / Right [+]) (m)`
  - `Offset Y (Down [-] / Up [+]) (m)`
  - `Offset Z (Back [-] / Front [+]) (m)`
  - Updates center of mass and parallel-axis inertia without phantom collider shapes.
- **Mode C (Individual Component Mass Overrides)**: Directly override the mass of specific individual links (e.g. fabricated parts differing from CAD). Individual overrides scale that link's rotational inertia proportionally ($I_{\text{new}} = I_{\text{cad}} \times (m_{\text{new}} / m_{\text{cad}})$) while leaving all other links governed by Mode A or raw CAD.

### Electrical / Battery Panel
Configure the robot's battery bus and regulated servo rail under `sidecar.electrical`:
- **Battery Presets**: One-click buttons to switch between **`FRC Standard (12.6V, 0.023 ohm)`** and **`FTC Standard (12.0V, 0.120 ohm)`** (matching `BatteryModel::FRCStandard()` and `BatteryModel::FTCStandard()`).
- **Battery Bus & Brownout**: Tune `openCircuitVoltage_V`, `internalResistance_Ohm`, `quiescentCurrent_A`, and Schmitt-trigger brownout thresholds (`brownoutWarning_V`, `brownoutShutoff_V`, `brownoutRecovery_V`).
- **Regulated Servo Power Rail**: Configure `servoRailVoltage_V`, `servoRailCurrentLimit_A`, and `servoRailBuckEfficiency`.

### Nets & Flexible Covers Panel
Model a fabric net or cover stretched over the robot (for example over the
basket, dipping down before the shooter, and out to the top of the intake)
without CAD geometry. Open the **Nets** tab and click **Add Net**; a starter
net with three stations (Start / Middle / End, seeded on the selected or
first link) appears in the viewport. Each net has a name, an **Enabled**
toggle, and a **Delete Net** button; net names must be unique.

A net is a strip through **ordered anchor stations**. Each station is a
left/right pair of points pinned to links, and the fabric runs station to
station in order:

- **Stations**: **Add Station** (copies the last station — re-pin it),
  **Delete Station** (disabled below two stations; a net needs at least
  two), and **Move Up / Move Down** to reorder. Two stations make a
  straight cover; three or more let the fabric change height or direction
  along its run (basket top -> low dip -> intake top). The two ends of one
  station may pin to different links.
- **Anchor link + point**: Pick the link each end is pinned to and set its
  point in link-local robot coordinates ($+X=\text{Right}, +Y=\text{Up},
  +Z=\text{Front}$, meters; unit expressions like `6in`, `1ft+2in`, or
  `30cm` are accepted). The anchor follows that link wherever its joint
  moves it, so a station on the intake travels with the intake as it
  deploys and folds. (In `sidecar.json` the point is stored as `point_m`
  in the link's NWU frame; the panel converts for display.)
- **Pick vertex in 3D view**: Each anchor has a **Pick vertex in 3D view**
  button. Click it, then click a highlighted vertex of any collider in the
  3D viewport (box corners, convex-hull/mesh points, cylinder/capsule rim
  and end-center points, arc-ramp edge points, sphere extremes). The anchor
  point moves to that vertex. The anchor's link does **not** change: the
  vertex position is converted into the anchor's existing link frame, so
  you can pick a corner on a different part than the link the anchor is
  pinned to. It is a one-time snapshot, not an attachment: if the picked
  collider later moves, the anchor point does not follow it (it still
  follows its own link as usual). Esc, right-click, the **Cancel** button,
  or leaving the Nets tab cancels picking.
- **Segments per span**: Collider boxes between consecutive stations
  (1–32, default 4). More segments follow sag and curves more closely; 3-5
  per span is plenty for ball deflection.
- **Thickness (m) / Sag (m) / Material**: Collider thickness, how far each
  span droops below the station-to-station line at mid-span (parabolic,
  zero at the stations), and the contact material — one of
  `bumper_fabric` (default), `polycarbonate`, `hdpe`, `neoprene_black`,
  `aluminum_6061`.

In simulation there is no cloth solver and the net is **not** a row of
kinematic bodies: each segment is a subshape of the one dynamic chassis
body's **mutable compound shape** (the same mechanism as non-root link
colliders; their original tracker bodies do not collide), re-posed from the
live anchor positions every physics step. Ball forces on the net therefore
react two-way on the robot and cancel against the basket/intake surfaces
instead of pushing balls one-way. Net subshapes ignore the ground, the
field, and other robots, and the robot's own links never collide with the
net (same body), so anchors can sit inside panels without fighting them —
in practice only game pieces collide with it. In Main the net renders as
black strands (longitudinal + cross cords), not a solid sheet. The
configurator viewport preview draws the station cross-edges and strip
outline at CAD rest pose (orange), with station names while the Nets tab
is active.

Example setup for a basket-to-intake net: station 1 pinned to the two basket
side panels at their top edge, station 2 pinned low on the frame right
before the shooter, station 3 pinned to the top of the intake link. When the
intake folds, the last span stretches and follows it automatically.

**JSON Schema in `sidecar.json`** (`nets[]`; written only when at least one
net exists):

```json
"nets": [
  {
    "name": "basket_net",
    "enabled": true,
    "segmentsPerSpan": 4,
    "thickness_m": 0.01,
    "sag_m": 0.0,
    "material": "bumper_fabric",
    "stations": [
      { "name": "Start",
        "left":  { "link": "basket_left",  "point_m": [0.0, 0.3, 0.8] },
        "right": { "link": "basket_right", "point_m": [0.0, -0.3, 0.8] } },
      { "name": "End",
        "left":  { "link": "intake", "point_m": [0.4, 0.3, 0.5] },
        "right": { "link": "intake", "point_m": [0.4, -0.3, 0.5] } }
    ]
  }
]
```

(`point_m` above is link-local NWU — X forward, Y left, Z up — not the
robot-frame values shown in the panel.)

---

## 8. Real-Time Diagnostic Schema Linter

The bottom dock hosts the continuous schema linter. As you edit parameters, the linter validates the entire robot topology on every frame:

| Severity | Diagnostic Check | Description |
| :--- | :--- | :--- |
| 🛑 **Error** | **CAN ID Collision** | Two controllers share the same CAN ID on the same bus (`rio` or `canivore`). |
| 🛑 **Error** | **PWM Channel Collision** | Two servos share the same PWM channel. |
| 🛑 **Error** | **Orphan Joint Reference** | Mechanism references a target joint that does not exist in `manifest.json`. |
| 🛑 **Error** | **Orphan Link Reference** | Chassis or ballast references a link missing from `manifest.json`. |
| 🛑 **Error** | **Differential Joint Invalid** | Differential coupling targets a joint that is not revolute/continuous. |
| 🛑 **Error** | **Beam Break Missing Parent Link** | Beam break sensor references a parent link not found in `manifest.json`. |
| 🛑 **Error** | **Beam Break Zero Length Ray** | Beam break emitter and receiver coordinates are identical ($\|\mathbf{p}_{\text{emitter}} - \mathbf{p}_{\text{receiver}}\| < 1\text{ mm}$). |
| ⚠️ **Warning** | **High Stator Current** | Aggregate stator limits exceed 400A (potential brownout risk). |
| 🛑 **Error** | **Unknown AprilTag Family** | An `apriltag` pipeline's `tagFamily` is not one of the 8 preset families (see Cameras & Vision). |
| ⚠️ **Warning** | **Custom Proxy With No Colliders** | A link is `custom_proxy`/`manual` with zero extra colliders, so it has no collision (virtual bumpers aside). |
| ⚠️ **Warning** | **SystemCore CM5 CPU Load** | A `systemcore_usb` camera runs vision on the SystemCore CM5 CPU; elevated when ≥2 are enabled. |
| ⚠️ **Warning** | **Rolling Shutter AprilTag** | Enabled rolling-shutter camera running `apriltag` without calibration intrinsics/distortion. |
| ⚠️ **Warning** | **Missing ONNX Model File** | A `detector`/`classifier` pipeline specifies a non-empty `.onnx` `modelPath` not found on disk (runtime falls back to HSV+circularity). |
| ⚠️ **Warning** | **Missing Joint Limits** | Joint targeted by a mechanism has no physical stop limits defined in CAD. |

The status bar and tab badge display error counts. If errors exist, the linter details the exact subsystem, controller, and conflicting ID with actionable instructions.

---

## 9. Engineering Reference & FAQs

### Q: Why is a Turret its own role rather than an Arm?
**A:** Both are 1-DOF rotational mechanisms driven through gear reductions, but their **gravity dynamics are fundamentally different**:
- An **Arm** rotates about a horizontal pitch axis and fights gravity ($\tau_g = mgr\cos\theta$). Holding an arm at $0^\circ$ requires continuous holding torque from the motor.
- A **Turret** rotates about a vertical yaw axis ($Z$ in NWU / $Y$ in simulation). Because the gravity vector is parallel to the rotation axis, gravitational torque is **zero** ($\tau_g = 0$). The turret motor works solely against rotational inertia ($J\alpha$), friction, and damping. Modeling a turret as an arm would inject artificial gravitational droop.

### Q: How do Servo Speed specifications ($s/60^\circ$) convert to RPM?
**A:** High-torque servos (like GoBILDA Dual-Mode Servos) specify rotational speed in seconds per 60 degrees. To convert to standard revolutions per minute:
$$\text{RPM} = \frac{1 \text{ rev}}{\Delta t} = \frac{360^\circ}{6 \times 60^\circ \times (s/60^\circ)} = \frac{60 \text{ s}}{6 \times (s/60^\circ)} = \frac{10}{s/60^\circ}$$

*Examples:*
- $0.100\text{ s}/60^\circ \implies 10 / 0.100 = \mathbf{100\text{ RPM}}$
- $0.050\text{ s}/60^\circ \implies 10 / 0.050 = \mathbf{200\text{ RPM}}$
- $0.170\text{ s}/60^\circ \implies 10 / 0.170 = \mathbf{58.8\text{ RPM}}$

The Configurator automatically computes and displays this equivalent RPM value in real time.

### Q: What is the difference between `roboRIO (rio)` and `CANivore (canivore)`?
- **`roboRIO (rio)`**: Standard 1 Mbps CAN 2.0B bus routed through the roboRIO CAN terminals. Supports Talon FX, Talon SRX, SPARK MAX, SPARK Flex, CANcoders, and Pigeon 2.
- **`CANivore (canivore)`**: High-speed CAN FD bus (up to 5-8 Mbps) using a dedicated USB-to-CANivore adapter. Allows offloading high-bandwidth CTRE devices to prevent bus utilization saturation.
- Device CAN IDs must be unique **per bus** (CAN ID 1 on `rio` and CAN ID 1 on `canivore` do not conflict).

### Q: What are Stator Current vs Supply Current, and where do I find them?
**A:** Modern brushless motor controllers (like Talon FX and SPARK MAX) regulate two distinct electrical currents:

1. **Supply Current ($I_{\text{supply}}$) — The Battery & Breaker Limit**:
   - This is the current drawn from the 12V battery through your PDP / PDH breaker.
   - **Purpose**: Prevents tripping the 40A circuit breakers and prevents battery voltage sag (brownouts).
   - **Where to find it in your robot code**:
     - CTRE Phoenix 6: `CurrentLimitsConfigs.SupplyCurrentLimit` (usually set to `35.0`–`40.0` A).
     - REVLib: `spark.setSecondaryCurrentLimit(...)`.
   - **Standard Default**: **35A – 40A** (matches standard continuous PDP/PDH breaker ratings).

2. **Stator Current ($I_{\text{stator}}$) — The Motor Winding & Torque Limit**:
   - Inside the motor controller, the H-bridge switching acts like a DC-to-DC buck converter. At low speeds and high loads, the current through the motor windings (stator current) can be **much higher** than the supply current drawn from the battery (e.g. 70A stator while only drawing 20A supply!).
   - **Purpose**: Stator current directly sets **motor output torque** ($\tau = K_t \cdot I_{\text{stator}}$). Clamping stator current limits peak torque to protect gears, belts, and tread from shredding, prevents wheel slip, and keeps motors from overheating under stall.
   - **Where to find it in your robot code**:
     - CTRE Phoenix 6: `CurrentLimitsConfigs.StatorCurrentLimit` (typically `60.0`–`80.0` A for drive/arm, `40.0` A for steer).
     - REVLib: `spark.setSmartCurrentLimit(...)` (typically `40`–`60` A).
   - **Standard Defaults**:
     - **Swerve Drive**: 60A – 80A
     - **Swerve Steer**: 30A – 40A
     - **Elevator / Heavy Arm**: 60A – 80A
     - **Intake / Rollers**: 30A – 40A
     - **Shooter Flywheels**: 60A – 80A

#### Where to find them in the Sidecar Configurator:
- **Swerve Modules**: Click **`[ Swerve Drive ]`** in the inspector $\to$ scroll down to **Electrical Current Limits**:
  - `Drive Stator Limit (A)` & `Drive Supply Limit (A)`
  - `Steer Stator Limit (A)` & `Steer Supply Limit (A)`
- **Mechanisms (Arms, Elevators, Intakes, Flywheels)**: Click **`[ Mechanisms ]`** in the inspector $\to$ expand any mechanism $\to$ see **Electrical Current Limits**:
  - `Stator Limit (A)`
  - `Supply Limit (A)`
- **Differential Wrists**: Click **`[ Mechanisms ]`** in the inspector $\to$ expand your differential mechanism $\to$ see independent `Stator Limit (A)` and `Supply Limit (A)` inputs under **Input Power Source 1** and **Input Power Source 2**.

> [!TIP]
> If you don't know your robot's exact software settings yet, clicking **Auto-Generate Starter** automatically fills in standard, safe FRC defaults (60A Stator / 40A Supply for heavy loads, 40A Stator for steer/intakes). You can safely leave those defaults as-is!

### Q: What does Inverted (`Inv`) mean for CTRE (Kraken/Falcon) vs. REV (NEO/Vortex) motors?

**A:** CTRE and REV define motor rotation conventions from **different physical viewpoints**, which means their default directions are opposite when viewing the shaft face:

1. **CTRE (Kraken X60, Falcon 500, Talon FX — Phoenix 6)**:
   - **Point of View**: Looking directly at the **front face** of the motor (with the shaft tip pointing towards you / closer to you).
   - **Normal (`Inv = false` / `CounterClockwise_Positive`)**: Positive voltage/command rotates the shaft **Counter-Clockwise (CCW)** when looking directly at the shaft tip.
   - **Inverted (`Inv = true` / `Clockwise_Positive`)**: Positive voltage/command rotates the shaft **Clockwise (CW)** when looking directly at the shaft tip.

2. **REV Robotics (NEO, NEO Vortex, SPARK MAX, SPARK Flex — REVLib)**:
   - **Point of View**: Looking from the **back / rear** of the motor (looking forward along the motor body, so the shaft tip is farthest away from you).
   - **Normal (`Inv = false`)**: Positive voltage/command rotates **Counter-Clockwise (CCW)** looking from the rear. When viewed from the **front shaft face**, this is **Clockwise (CW)**!
   - **Inverted (`Inv = true`)**: Positive voltage/command rotates **Clockwise (CW)** looking from the rear. When viewed from the **front shaft face**, this is **Counter-Clockwise (CCW)**!

| Motor Family | Controller / Library | Viewpoint | Normal (`Inv = false`) at Shaft Face | Inverted (`Inv = true`) at Shaft Face |
| :--- | :--- | :--- | :--- | :--- |
| **CTRE Kraken X60 / Falcon 500** | Talon FX (Phoenix 6) | Looking at **front face** (shaft closer to you) | **Counter-Clockwise (CCW)** | **Clockwise (CW)** |
| **REV NEO / NEO Vortex** | SPARK MAX / Flex (REVLib) | Looking from **rear back** (shaft farthest from you) | **Clockwise (CW)** | **Counter-Clockwise (CCW)** |

#### How Gearboxes Affect Direction:
- **Single Spur Gear Stage**: Inverts rotation (motor CCW $\to$ driven gear CW).
- **Two Spur Gear Stages / Idler**: Preserves motor rotation (motor CCW $\to$ driven gear CCW).
- **Planetary Gearboxes (MAXPlanetary / VersaPlanetary)**: Preserves motor rotation.
- **Timing Belts & Roller Chains**: Preserves motor rotation.

> [!TIP]
> In the Sidecar Configurator, whenever you hover over the **`Inv`** checkbox or the **`(?)`** help marker in the Hardware Controllers table, the tooltip dynamically reminds you of the exact rotation direction for your chosen motor vendor!

### Q: How do I enter Gear Reductions into the Sidecar? If my gearbox is 9:1, do I enter 9 or 1/9?

**A:** You enter **`9` (or `9.0`)!** Do **NOT** enter `1/9` or `0.111111`.

In mechanical engineering and `FRCBananaSim`, **Gear Reduction** is defined as the ratio $G:1$, which is the number of motor shaft rotations needed to produce 1 rotation of the output mechanism:
$$G = \frac{\omega_{\text{motor}}}{\omega_{\text{joint}}} = \frac{\tau_{\text{joint}}}{\tau_{\text{motor}}}$$

- **Entering a number $G > 1$ (e.g. `9.0`, `25.0`, `64.0`)**:
  - **Multiplies motor torque** by $G$ ($\tau_{\text{delivered}} = G \cdot \eta \cdot \tau_{\text{motor}}$). A 9:1 gearbox delivers **$9\times$ more torque**!
  - **Divides mechanism speed** by $G$ ($\omega_{\text{joint}} = \omega_{\text{motor}} / G$). The mechanism spins at $1/9^{\text{th}}$ of motor speed.
- **What happens if you enter `1/9` (0.111111)?**:
  - The simulator will treat the gearbox as an **overdrive / step-up** (spinning the output 9 times faster than the motor, with only $1/9^{\text{th}}$ of the motor's torque). Your mechanism would have almost zero lifting torque and would stall immediately!

#### Quick Reference Table:
| Mechanism Type | Typical Gearbox | Value to Enter in Sidecar | Torque Multiplier | Speed Multiplier |
| :--- | :--- | :--- | :--- | :--- |
| **Intake Rollers** | 4:1 to 9:1 planetary | **`4.0` to `9.0`** | $4\times$ to $9\times$ | $1/4$ to $1/9$ |
| **Elevator Lift** | 12:1 to 36:1 reduction | **`12.0` to `36.0`** | $12\times$ to $36\times$ | $1/12$ to $1/36$ |
| **Shoulder Arm** | 60:1 to 150:1 reduction | **`60.0` to `150.0`** | $60\times$ to $150\times$ | $1/60$ to $1/150$ |
| **Swerve Drive (L2)** | 6.75:1 reduction | **`6.75`** | $6.75\times$ | $1/6.75$ |
| **Swerve Steer** | 21.43:1 reduction | **`21.43`** | $21.43\times$ | $1/21.43$ |
| **Shooter Flywheel (Step-Up)** | 1:1.5 Overdrive (spins faster) | **`0.667`** ($1/1.5$) | $0.667\times$ | $1.5\times$ |

### Q: How does Transmission Efficiency affect Couplings? If I set Efficiency to 0.5, does that make both the master and slave go 50% slower?

**A: NO!** Transmission efficiency ($\eta$) does **NOT** alter the kinematic speed ratio of either joint.

1. **Kinematics (Speed Ratio)**:
   The relative speed between the master and slave joint is strictly governed by the **Velocity Ratio** ($R$):
   $$\omega_{\text{slave}} = \pm R \cdot \omega_{\text{master}}$$
   Because gears, belts, and chains are mechanically meshed (teeth engaging teeth), 1 tooth rotation on the driver forces exactly 1 tooth rotation on the driven element. Speed is kinematically locked — setting efficiency to 0.5 cannot cause the gears to slip or spin at half speed.

2. **Dynamics (Power Loss & Reaction Torque)**:
   Transmission efficiency ($\eta \in [0.0, 1.0]$) governs **power and torque conservation**:
   $$P_{\text{out}} = \eta \cdot P_{\text{in}}$$
   When mechanical power is transmitted through the coupling, a fraction ($1 - \eta$) is lost as friction and heat. To deliver a given torque $\tau_{\text{couple}}$ to the slave joint, the master joint experiences a reaction torque:
   $$\tau_{\text{reaction}} = -\frac{\tau_{\text{couple}}}{R \cdot \eta}$$
   - **At $\eta = 1.0$ (100% efficient)**: Ideal lossless transmission.
   - **At $\eta = 0.5$ (50% efficient)**: Half of the transferred mechanical energy is lost to friction. The master motor must exert **$2\times$ more reaction torque** to drive the slave!

> [!NOTE]
> If that extra friction load causes your master motor to hit its stator current limit or stall torque limit, the motor will decelerate (or stall) under the heavier load. But the slave joint will still spin at **exact lockstep ratio $R$** relative to the master joint!

### Q: On Mass & Scale, can I redefine the mass of individual components, or is it only for the whole robot?

**A: YES, you can do both!** The Mass & Scale inspector panel provides three complementary modes to calibrate physics without ever altering your original CAD manifest files:

1. **Whole-Robot Scaling (Mode A — Proportional Link Scaling)**:
   - Scales the mass and inertia tensors of **all links** uniformly by a single multiplier ($M_{\text{effective}} = M_{\text{cad}} \times \text{multiplier}$).
   - Perfect when the overall physical robot is heavier than CAD (e.g., due to fasteners, wiring, and grease distributed throughout the machine).
   - Clicking **`Compute Multiplier from Bench Scale`** calculates the exact multiplier ($M_{\text{bench}} / M_{\text{cad}}$) automatically.

2. **Targeted Lumped Mass (Mode B — Unmodeled Ballast)**:
   - Injects a concentrated point-mass onto an **individual target link** (such as `base_link` or an arm stage) at a specific 3D coordinate $[X, Y, Z]$.
   - Ideal for heavy discrete components that were not modeled in CAD, like the 12V SLA battery (~6.0 kg), radio, main breaker, or lead ballast plates.
   - Automatically computes composite center of mass and injects parallel-axis rotational inertia ($I_{\text{ballast}} = m ((\mathbf{r}\cdot\mathbf{r})\mathbf{I} - \mathbf{r}\mathbf{r}^T)$) without creating physical collision shapes.

3. **Individual Component Overrides (Mode C — Link Mass Overrides)**:
   - Allows directly overriding the exact mass of **specific individual components / links** (e.g. fabricated carbon fiber plates, weighted rollers, or modified brackets).
   - Select any link from the dropdown, input its measured weight in kilograms or pounds (e.g. `4.2kg` or `9.25lbs`), and click **`Set Override`**.
   - That link's mass is locked to your override, and its rotational inertia tensor scales proportionally ($I_{\text{new}} = I_{\text{cad}} \times (m_{\text{new}} / m_{\text{cad}})$).
   - Any links without an individual override continue to follow Mode A or raw CAD mass. When inspecting links in the CAD Selection tab, overridden components clearly display their active override mass.

---

## 10. Cameras & Vision Panel (`sidecar.cameras[]`)

The **Cameras & Vision** inspector tab configures onboard vision
coprocessors and cameras in `sidecar.json` without modifying
`manifest.json`. Quick-add buttons create a camera with a default AprilTag
pipeline (slot 0, MegaTag2 on): **+ Dedicated Limelight (LL3G/LL4)**
(`limelight_3g` preset), **+ SystemCore USB (limelightsc0..3)** (next free
port, `arducam_ov9281` preset), or **+ Driver USB Camera**
(`generic_usb_webcam` preset, no pipeline). Select a camera in the list to
edit it; **Remove Selected Camera** deletes it.

### Camera Kinds & Hardware Presets

- **Camera Kind** (`cameraKind`):
  - `limelight_hw`: Dedicated Limelight coprocessor publishing on its NT4
    table (`ntTableName`, defaulting to the camera name, e.g. `/limelight`).
  - `systemcore_usb`: SystemCore USB-as-Limelight; **SystemCore USB Port
    (0..3)** maps to NT4 tables `limelightsc0`–`limelightsc3`.
  - `driver_usb`: Passive driver webcam stream — no NT4 table field and no
    pipelines editor.
- **Hardware Preset** (`hardwarePreset`) — all 11 entries in the dropdown:
  `limelight_2_plus`, `limelight_3`, `limelight_3a`, `limelight_3g`,
  `limelight_4`, `arducam_ov9281`, `arducam_ov9782`, `arducam_ov2311`,
  `innomaker_ov9281`, `generic_usb_webcam`, `custom`.
  Picking a preset in the dropdown only changes the stored preset name;
  click **Apply Preset Specs** to actually overwrite resolution, FOV,
  focal lengths, distortion (reset to zero), shutter mode/readout, and
  target FPS with that preset's values (`custom` applies nothing, keeping
  your hand-edited values). Preset intrinsics are **approximate**: `fx`/`fy`
  are derived from the nominal FOV, `cx`/`cy` are the image center, and
  distortion is zero — good enough to simulate, not a calibration of your
  real lens (see Calibration Import below). On load, the preset is applied
  first and any explicit `intrinsics`/`optics`/`targetFps` in the sidecar
  then override it, so saved explicit values always win.
- Also editable here: **Camera Name** (must be unique), **Enabled**,
  **NT4 Table Name** (vision kinds; must be unique), **Target FPS**, and
  **Active Pipeline** (0–9).

### Mounting Pose (NWU)

Unlike most panels (robot frame: +X Right, +Y Up, +Z Front), camera pose is
in the **NWU frame of the parent link**: **X Forward**, **Y Left**,
**Z Up**, stored as `mountOffset_m` [x, y, z] plus `mountRotationQuat`
[w, x, y, z]. **Parent Link** picks the CAD link the camera rides on
(empty in JSON defaults to the chassis/root link);
**Keep World Pose on Parent Change** recomputes the offset/rotation so the
camera stays put in the robot when you re-parent it, instead of keeping the
same numbers relative to the new link.

The pose fields are unit-expression sliders like the rest of the
configurator (double-click / Ctrl+click / right-click to type):
- Offsets **X Forward (m) / Y Left (m) / Z Up (m)** accept e.g. `12"`,
  `6in`, `1ft+2in`, `2.5'`, `30cm`, `150mm`, `(0.2m+5mm)`, or a bare number
  in meters.
- **Roll / Pitch / Yaw (deg)** accept e.g. `30`, `30deg`, `30°`, `0.5rad`,
  `pi/6 rad`, or `1/4rad + 72deg`; the result is stored as the quaternion.

When the **Cameras & Vision** tab is active, the 3D viewport draws every
camera's NWU mount triad (+X Forward, +Y Left, +Z Up) and FOV frustum
pyramid (`horizontalFovDeg` × `verticalFovDeg`, 1.2 m reach) on its parent
link, with the selected/hovered camera highlighted.

### Calibration & Optics

- **Resolution (W x H)**, **Horizontal/Vertical FOV (deg)** (unit
  expressions accepted, e.g. `0.5rad`), focal lengths `fx, fy` and
  principal point `cx, cy` (px), and Brown-Conrady distortion
  `k1, k2, k3, p1, p2`.
- **Camera Intrinsics Calibration import (optional)**: hardware presets
  already include approximate intrinsics, so only import if you calibrated
  your real camera. Type the path into **Intrinsics Calibration JSON Path**
  and click **Import Camera Intrinsics Calibration JSON**. Accepted
  sources: the **Limelight web UI** calibration page download, a
  **PhotonVision** calibration export (including its `calibrations[]`
  wrapper), or an **OpenCV** `camera_matrix` / `distortion_coefficients`
  JSON (flat `fx/fy/cx/cy` + `k1..p2` also works). A successful import
  replaces resolution, `fx/fy/cx/cy`, FOV (derived from focal lengths), and
  distortion, and reports the loaded resolution; a failure shows the reason
  and leaves the camera unchanged. This is lens calibration — it is **not**
  the robot mechanism `calibrated.json` overlay, and importing does not
  write any file until you save the sidecar.
- **Optics**: **Shutter Mode** `global` vs `rolling` (with **Rolling
  Readout (ms)** when rolling), **Exposure (ms)**, **Gain**,
  **Black Level**, **Sensor Noise StdDev**, **Bloom Intensity**.
- **Latency & Jitter Profile**:
  - **Latency Preset** (`latencyPreset`): `ideal_zero`,
    `hardware_typical`, `systemcore_loaded`, or `custom`.
  - **Extra Pipeline Delay (ms)** (`extraPipelineDelayMs`, `0.0–200.0`),
    **Latency Jitter (ms)** (`latencyJitterMs`, `0.0–50.0`), and **Frame
    Drop (%)** (`frameDropPct`, `0.0–95.0`). Editing any numeric value
    automatically switches `latencyPreset` to `custom`.
  - **Pipeline FPS Cap**: the panel displays the read-only **Estimated
    Pipeline FPS Cap** (Hz) computed from `hardwarePreset`, `targetFps`,
    resolution, pipeline type, and decimate (`EstimatePipelineFpsCap`).
    Sidecar carries `hardwarePreset` and sensor `targetFps`; your real
    camera's measured **Pipeline FPS Cap** (`cameras.<name>.pipelineFpsCap`)
    is tuned in **CalibrationConfigurator** and saved to `calibrated.json`.

### Pipelines (0..9)

Vision cameras (`limelight_hw` / `systemcore_usb`) get pipeline slots:
enter a slot number and **+ Add Pipeline Slot** (existing slots are not
duplicated), edit each slot, or **Delete Slot**. Per slot: **Name**,
**Type**, **JSON Dump Enabled**, **Min/Max Area (%)**, and
**Crop [xMin,xMax,yMin,yMax]**. Types: `apriltag`, `detector`, `color`,
`classifier`, `python_snapscript`.

- `apriltag`: **Tag Family** is a preset dropdown (no free text) with
  exactly these 8 families: `tag36h11` (labeled "(FRC)" — the FRC family),
  `tag16h5`, `tag25h9`, `tagCircle21h7`, `tagCircle49h12`,
  `tagCustom48h12`, `tagStandard41h12`, `tagStandard52h13`. An unknown
  family already in the sidecar stays visible as
  "`<value>` (unknown - pick a preset)" and the linter errors until you pick
  a preset. Also **Decimate** (1–8), **Enable MegaTag2**, **IMU Mode**.
- `detector` / `classifier`: **Target Classes (csv)**, **ONNX Model (.onnx)**
  (`modelPath`), **Labels (.txt)** (`labelsPath`), **Confidence Threshold**
  (`confidenceThreshold`, `0.01–0.99`, default `0.50`), and **NMS IoU
  Threshold** (`nmsIouThreshold`, `0.05–0.95`, default `0.45`). When
  `modelPath` is empty (or missing on disk), runtime automatically uses a
  pure-pixel HSV + circularity fallback.
- `color`: HSV min/max thresholds (`hsvMin`, `hsvMax`), **Erosion Steps**
  (`erosionSteps`, `0–8`, default `1`), **Dilation Steps**
  (`dilationSteps`, `0–8`, default `1`), **Min/Max Aspect Ratio**
  (`minAspectRatio` / `maxAspectRatio`, `0.01–50.0`), **Min Fullness**
  (`minFullness`, `0.0–1.0`), and **Sort Mode** (`sortMode`: `largest`,
  `smallest`, `leftmost`, `rightmost`, `closest`).

### Linter Checks & Warnings

Errors: duplicate camera name or NT4 table, empty NT4 table on a vision
camera, duplicate/out-of-range SystemCore USB port, missing parent link,
non-positive resolution/FPS/exposure, FOV outside (5°, 175°), invalid
shutter mode, non-finite mount pose, active/pipeline index outside 0–9,
duplicate pipeline index, unknown `tagFamily`. Warnings: every
`systemcore_usb` camera warns that vision runs on the SystemCore CM5 CPU
(with an elevated warning when ≥2 are enabled at once), an enabled
rolling-shutter camera running an `apriltag` pipeline without calibration
intrinsics/distortion warns about rolling-shutter pose error, and a
`detector`/`classifier` pipeline whose non-empty `modelPath` `.onnx` file
does not exist on disk warns that runtime will fall back to HSV+circularity.

### `cameras[]` JSON Schema

Written only when at least one camera exists (`parentLink`, `pipelines`,
`targetClasses`, `modelPath`, and `labelsPath` omitted when empty):

```json
"cameras": [
  {
    "name": "limelight",
    "enabled": true,
    "cameraKind": "limelight_hw",
    "hardwarePreset": "limelight_3g",
    "systemcoreUsbPort": -1,
    "ntTableName": "limelight",
    "parentLink": "base_link",
    "mountOffset_m": [0.25, 0.0, 0.35],
    "mountRotationQuat": [1.0, 0.0, 0.0, 0.0],
    "targetFps": 90.0,
    "activePipeline": 0,
    "intrinsics": {
      "widthPx": 1280, "heightPx": 800,
      "fx": 736.2, "fy": 749.1, "cx": 640.0, "cy": 400.0,
      "horizontalFovDeg": 82.0, "verticalFovDeg": 56.2,
      "k1": 0.0, "k2": 0.0, "k3": 0.0, "p1": 0.0, "p2": 0.0
    },
    "optics": {
      "shutterMode": "global", "rollingShutterReadoutS": 0.0,
      "exposureTimeMs": 4.0, "gain": 1.0, "blackLevel": 0.0,
      "sensorNoiseStdDev": 0.015, "bloomIntensity": 0.15,
      "latencyPreset": "hardware_typical", "extraPipelineDelayMs": 15.0,
      "latencyJitterMs": 2.5, "frameDropPct": 0.0
    },
    "pipelines": [
      {
        "index": 0, "name": "AprilTag", "type": "apriltag",
        "jsonDumpEnabled": false, "tagFamily": "tag36h11",
        "decimate": 1.0, "enableMegaTag2": true, "imuMode": 0,
        "minAreaPct": 0.02, "maxAreaPct": 100.0,
        "hsvMin": [20.0, 100.0, 100.0], "hsvMax": [38.0, 255.0, 255.0],
        "cropRect": [-1.0, 1.0, -1.0, 1.0],
        "confidenceThreshold": 0.5, "nmsIouThreshold": 0.45,
        "erosionSteps": 1, "dilationSteps": 1,
        "minAspectRatio": 0.1, "maxAspectRatio": 10.0,
        "minFullness": 0.1, "sortMode": "largest"
      }
    ]
  }
]
```

(The loader also accepts the legacy aliases `mountOffsetM` and
`mountRotation_quat`.)

### Runtime Overrides: `limelight_profiles.json` (Non-Destructive)

The sidecar holds the camera **defaults**; live tuning done later in the
simulator (Limelight Studio panel) or the Limelight web UI is saved
separately to `FRCBananaSim/Resources/Config/limelight_profiles.json`,
keyed by robot + camera name. Overrides can cover active pipeline,
exposure, gain, black level, sensor noise, bloom, shutter mode/readout,
mount pose, and per-pipeline settings. They are merged over the sidecar
values at runtime and **never modify `sidecar.json`, `manifest.json`, or
`calibrated.json`**; **Reset to Sidecar Defaults** (in the simulator/web
UI) clears a camera's override. So if a camera's pose or exposure in the
simulator does not match what you set here, check for a stale profile
override before re-editing the sidecar. Only the Sidecar Configurator
writes `sidecar.json`, and only when you explicitly save.
