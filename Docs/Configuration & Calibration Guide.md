# FRCBananaSim Robot Configuration & Calibration Guide

> [!NOTE]
> **Status:** Block 2, Block 3 & Block 7 Verified — 6-DOF Analytic Swerve Dynamics, Jolt Rigid Body Chassis, Tire Contact Model, Battery Electromechanics, Robot Data Schema v1 (`manifest.json`, `sidecar.json`, `materials.json`), `calibrated.json` v2 Overlay, Robot-Driven Calibration Recording (`BananaSimRecorder` C++, NT4 `/BananaSim` v3, passive `CalibrationConfigurator`; Java recorder mirror included), Embedded 1 kHz Sim Engine + `.glb` CAD Rendering in `CalibrationConfigurator`, `DifferentialPlantModel`/`CoupledPlantModel` 1 kHz Auto-Fitters, Per-Robot Offline Run Archive (`calibration_runs/` + non-destructive `backups/`), 3-Column Prior/Auto-Fit/Draft Manual Comparison + Manual Compare Mode, and Editable Materials & Material Pairs.
>
> This document is the living reference guide for modeling, measuring, configuring, and calibrating robots in **FRCBananaSim**. It covers the complete modeling pipeline from **Fusion 360 CAD authoring**, to physical workbench measurements, to configuration file dictionaries for **Block 2 Standalone Swerve (`robot_swerve.json`)** and **Block 3 Full-Robot Schema v1 (`manifest.json`, `sidecar.json`, `materials.json`)**.

---

## 1. System Overview & Configuration Architecture

**FRCBananaSim** supports two configuration and simulation tiers:

### A. Block 2 Standalone Swerve Configuration (`robot_swerve.json`)
All standalone swerve drivetrain configuration data resides in:  
📁 [`FRCBananaSim/Resources/Robots/robot_swerve.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/robot_swerve.json)

When launched in standalone swerve mode, `RobotSpawner::SpawnFromJsonFile` and `SwerveDrivetrainConfig::LoadFromJsonString` parse this JSON file into physical entities:
1. **Chassis Rigid Body**: A single dynamic Jolt physics body with 6 degrees of freedom (surge, sway, heave, roll, pitch, yaw), custom mass, and custom $3 \times 3$ inertia tensor.
2. **Analytic Swerve Drivetrain**: 4 module contact points evaluating tire brush friction, Stribeck transitions, and normal force load transfers.
3. **Electromechanical Actuation**: DC motor torque curves, gear ratios, drivetrain friction, and buck-converter battery sag models.
4. **Shared-Memory HALSim Extension**: Translates CTRE Phoenix 6 / REVLib signals to and from your robot code at 1 kHz; the HALSim WebSocket bridge is the fallback (see §5E).

```
┌────────────────────────────────────────────────────────┐
│                   robot_swerve.json                    │
└───────────────────────────┬────────────────────────────┘
                            │
            ┌───────────────┴───────────────┐
            ▼                               ▼
  [RobotSpawner.cpp]               [SwerveParams.cpp]
  • Chassis Jolt Rigid Body        • 6-DOF Analytic Dynamics
  • Battery Component              • Motor Torque/Back-EMF
  • Visual Scene Hierarchy         • Tire Brush Friction Model
            │                               │
            └───────────────┬───────────────┘
                            ▼
              [halsim_bananasim extension / WebSocket fallback]
              • CAN 0,2,4,6  Drive Motors
              • CAN 1,3,5,7  Steer Motors
              • CAN 20..23   Steer CANcoders
              • CAN 24       Pigeon 2 IMU
```

### B. Block 3 Full-Robot Schema v1.0.0 (`manifest.json`, `sidecar.json`, `materials.json`)
For complete multi-mechanism robots, configuration data is partitioned into three modular JSON files loaded by `RobotSchemaLoader` and assembled by `RobotAssembler::AssembleFromFiles`:
* 📁 [`FRCBananaSim/Resources/Robots/Reference2026/manifest.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/Reference2026/manifest.json) — Physical CAD hierarchy (links, masses, CoMs, full $3 \times 3$ inertia tensors, colliders, joints, and optical beam-break sensors).
* 📁 [`FRCBananaSim/Resources/Robots/Reference2026/sidecar.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/Reference2026/sidecar.json) — Electromechanical actuation, swerve parameters, mechanism controllers, kinematic couplings, differential transmissions, and hardware sensors.
* 📁 [`FRCBananaSim/Resources/Config/materials.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Config/materials.json) — Surface friction, restitution, density, and pairwise contact overrides.
* 📁 [`FRCBananaSim/Resources/Config/simdevice_keymap.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Config/simdevice_keymap.json) — Configurable vendor property key aliases for `SimDeviceDispatcher`.

```
┌───────────────────────────┐   ┌───────────────────────────┐   ┌───────────────────────────┐
│       manifest.json       │   │       sidecar.json        │   │      materials.json       │
└─────────────┬─────────────┘   └─────────────┬─────────────┘   └─────────────┬─────────────┘
              └───────────────────────────────┼───────────────────────────────┘
                                              ▼
                                 [RobotSchemaLoader.cpp]
                          NWU (+X Fwd, +Y Left, +Z Up) ──► Engine (+X Left, +Y Up, +Z Fwd)
                                              │
                                              ▼
                                   [RobotAssembler.cpp]
                                              │
       ┌──────────────────────────────────────┴──────────────────────────────────────┐
       ▼                                                                             ▼
  [9-Stage 200 Hz FixedUpdate Pipeline]                                 [HALSim Bridge]
  1. ElectricalSystem              (Supply current & V_bus sag)         • Shared-memory extension (precision)
  2. ElevatorSystem                (Slider forces, reflected mass)      • SimDeviceDispatcher
  3. MechanismSystem               (Arms, wrists, 4-bars, couplings)    • HALSimWebSocketServer (:3300, fallback)
  4. DifferentialMechanismSystem   (Coupled 2x2 semi-implicit diffs)    • OnControllerPIDModel (1 kHz)
  5. FlywheelSystem                (800 Hz 1D ODE, parent recoil)
  6. CompositeMassSystem           (Dynamic CG/inertia -> Swerve)
  7. SwerveDriveSystem             (6-DOF analytic swerve + Jolt)
  8. PhysicsSystem                 (Jolt 5 ms step + CoM sync)
  9. SensorSystem                  (Encoders, 6-axis IMU, DIOs)
```

> **Multi-Robot World Execution (Block 8B):** When running inside `SimulationWorld` (`FRCBananaSim/Source/Core/SimulationWorld.h`), all `1..6` active robots share one ECS `Scene`, one `JoltContext`, one world-owned `PhysicsSystem`, and one `FlightAerodynamicsSystem`, enabling physical bumper-to-bumper collisions (`collisionGroupID = 1..6`). Every per-robot subsystem (`ElectricalSystem`, `ElevatorSystem`, `MechanismSystem`, `DifferentialMechanismSystem`, `FlywheelSystem`, `CompositeMassSystem`, `SwerveDriveSystem`, `SensorSystem`, and `RollerContactSystem`) filters to its owning robot's `ownedEntities` and `RobotOwnershipComponent` (`slotIndex`), and slot transports default to `Local\BananaSimSharedStateV4` (`_slot1`..`_slot5`) and WebSocket `:3300`..`:3305`. See [Docs/MultiRobotWorld.md](MultiRobotWorld.md).

---

## 2. CAD Authoring & Fusion 360 Standards (The CADder's Guide)

> [!IMPORTANT]
> **Why CAD accuracy matters:**  
> BananaSim does not guess mass or balance. It calculates total weight, center of gravity ($X, Y, Z$), and tip resistance directly from Fusion 360. If parts are left on default materials, your aluminum robot will weigh 350 lbs in the sim. If joints have no limits, your elevator will shoot through the ceiling. Follow this contract strictly during CAD authoring.

### A. The 3 Golden Rules for CADders
1. **Always assign Physical Materials, not just Appearances.** (Appearances are only paint; Physical Materials give parts real weight).
2. **Use real Joints with Limits for moving mechanisms.** (Elevators need Slider joints with max travel; arms need Revolute joints with min/max angles).
3. **Names in CAD must match `sidecar.json`.** (If you name an arm joint `arm_shoulder_hinge` in Fusion, use the exact same name in your config).

---

### B. Our Team's Coordinate System in Fusion 360 & Sidecar Configurator

Across CAD authoring, the Sidecar Configurator, and BananaSim simulation, our team adheres to this exact human-intuitive Robot Coordinate Orientation:

| Direction | Coordinate Axis | Robot Relative Meaning |
| :--- | :--- | :--- |
| **Front / Intake** | **$+Z$** | Front / Forward of the robot (intake side; $-Z$ is Back / Reverse) |
| **Right Side** | **$+X$** | Right side of the robot ($-X$ is Left side) |
| **Top / Up** | **$+Y$** | Top of the robot (pointing up to the ceiling; $-Y$ is Down towards floor) |

```
               +Y (Up / Ceiling)
               ▲
               │
               │   ▲ +Z (Forward / Front)
               │  /
               │ /
               └────────► +X (Robot Right Side)
```

```mermaid
flowchart LR
    CAD["Fusion 360 CAD<br>+Z = Front, +X = Right, +Y = Up"] -->|"Fusion Exporter<br>(x_NWU = z_F, y_NWU = -x_F, z_NWU = y_F)"| NWU["Schema v1 manifest.json<br>WPILib NWU Standard<br>+X = Fwd, +Y = Left, +Z = Up"]
    NWU -->|"RobotSchemaLoader / Configurator<br>(x_Rob = -y_NWU, y_Rob = z_NWU, z_Rob = x_NWU)"| Engine["Sidecar Configurator & Engine<br>Robot Frame / OpenGL<br>+X = Right, +Y = Up, +Z = Front"]
```

> [!TIP]
> **Unified Coordinates Throughout Sidecar Configurator:**  
> All 3D viewport triads, offset fields (Swerve modules, Ballast offsets, Sensor mounts), and inspector readouts adhere to this exact frame: **+X is Right**, **+Y is Up**, and **+Z is Front**. What you see in the viewport aligns 100% with your physical robot intuition!

---

### C. Setting Up the Robot Origin & Grounding
1. **Floor Origin:**
   * Model your robot so that the CAD origin `(0, 0, 0)` is located at the **geometric center of your drivetrain frame rails, on the carpet floor plane ($Y = 0$)**.
   * **If your origin is somewhere else:** Create a Construction Point in your top-level assembly at frame center on the floor and name it **`ROBOT_ORIGIN`**. The exporter will detect this point and offset all coordinates automatically.
2. **Ground the Chassis Base:**
   * Right-click your main drivetrain / bellypan component in the browser tree $\to$ **Ground**.
   * Exactly **one** component must be grounded. This marks the root chassis (`base_link`) in the simulation kinematic tree.

---

### D. Assigning Physical Materials (Don't Make a 350 lb Robot!)

> [!WARNING]
> In Fusion 360, **Appearance** (`A`) is only visual color. A part painted with "Anodized Blue Aluminum" that has no physical material defaults to **Structural Steel**, making your robot nearly three times heavier than reality!

#### How to Assign Physical Materials:
1. In Fusion 360, go to **Modify $\to$ Physical Material** (or right-click any body/component in the browser $\to$ **Physical Material**).
2. Drag and drop the physical material onto your parts:
   * **Aluminum 6061:** Box tubing, gussets, plate brackets, standoffs, planetary gearboxes.
   * **Polycarbonate:** Lexan panels, intake guide plates, bellypan covers.
   * **HDPE / Delrin:** Slide bearing blocks, wear pads.
   * **Steel 4140:** Hex shafts, sprockets, steel gears, large hardware.
3. **What to Assign to Motors:**
   * Real motors (Kraken X60, Falcon 500, NEO) are dense assemblies of copper windings, steel rotors, neodymium magnets, and aluminum casings.
   * Assign motor bodies **Steel 4140** (or create a custom material with density $\approx 4800\ \text{kg/m}^3$).
   * *Rule of thumb check:* A Kraken X60 or Falcon 500 should weigh about **$1.1\ \text{lbs}$ ($0.50\ \text{kg}$)** in Fusion, and a NEO should weigh about **$0.9\ \text{lbs}$ ($0.41\ \text{kg}$)**.
4. **Custom FRC Materials (Treads, Bumpers, Foam):**
   * If you need custom densities, duplicate any material in Fusion and name it:
     * `colson_performa` $\to 1100\ \text{kg/m}^3$ (Tread rubber)
     * `bumper_fabric` $\to 500\ \text{kg/m}^3$ (Bumper wood + foam + Cordura fabric)
     * `game_piece_foam` $\to 80\ \text{kg/m}^3$ (Foam notes/balls)

---

### E. Assembling Moving Mechanisms & Rigid Groups

`FRCBananaSim` combines parts bolted together into single moving links.

1. **Moving Joints (Must Have Limits):**
   * **Revolute Joint (`Hinge`):** For arms, wrists, four-bar links, and intake pivots.
   * **Slider Joint (`Prismatic`):** For elevator stages and linear climbers.
   * **Always check "Edit Joint Limits":** Set the real physical stops (e.g. Min: $0.0\text{ m}$, Max: $0.65\text{ m}$ for an elevator carriage; Min: $-10^\circ$, Max: $+95^\circ$ for an arm).
2. **Bolted / Fastened Parts (Rigid Groups):**
   * Do not put joints on parts that don't move relative to each other (motor brackets, gearbox plates, cross-braces).
   * Group them using **Assemble $\to$ Rigid Group** (or rigid joints). The exporter will merge them into one solid link with combined weight and inertia.

---

### F. Joint & Link Naming: How to Match `sidecar.json`

You do **not** have to memorize hardcoded names. You can name your joints anything descriptive, as long as the name in Fusion matches `sidecar.json`:

```
Fusion 360 Joint Name                       sidecar.json Field
─────────────────────────────────────────────────────────────────────────────
"arm_shoulder_hinge"         ◄──────────►   "targetJoint": "arm_shoulder_hinge"
"elevator_stage1_slider"     ◄──────────►   "targetJoint": "elevator_stage1_slider"
"intake_fourbar_crank"       ◄──────────►   "crankJoint":  "intake_fourbar_crank"
"intake_fourbar_coupler"     ◄──────────►   "couplerJoint":"intake_fourbar_coupler"
```

* **Best Practice:** Use lower `snake_case` without spaces (`subsystem_part_type`).
* **Swerve Modules:** Name the 4 module component instances in your CAD tree `fl`, `fr`, `bl`, `br`. The exporter automatically folds their steer/drive joints into the chassis so our high-speed analytic swerve solver can run them.

---

### G. How to CAD Mechanically Linked Joints (1 Motor, 2 Pivots/Arms)

When a single motor drives two parallel mechanisms (e.g., left and right intake arms connected by a cross-shaft, timing belt, or gear pair):
1. **CAD Joints:** Model both joints as normal revolute hinges in CAD (e.g. `left_intake_pivot` and `right_intake_pivot`).
2. **Motor Placement:** You only need motor clearance and gearboxes on the **primary** side. The secondary side only needs bearing mounts and cross-shaft pulleys/sprockets.
3. **Simulation Link:** In `sidecar.json`, you tell the engine that the motor powers the primary joint, and link the secondary joint using `"power_coupling"`.

---

### H. CAD Modeling for 2-DOF Differential Wrists

When designing a 2-DOF differential wrist (where two motors mounted back on the arm drive both Pitch and Roll via a bevel gear cluster):
1. **Kinematic Chain in CAD:** Model the wrist as two distinct revolute joints in series:
   $$\text{Parent Link (Arm Tube)} \xrightarrow{\text{Pitch Joint}} \text{Intermediate Yoke Link} \xrightarrow{\text{Roll Joint}} \text{Distal Tool / End-Effector}$$
2. **Motor Placement & Grounding (Crucial for Realistic Mass):**
   * Real competitive teams (e.g., FRC 971, 1678, 254) statically mount both heavy drive motors back on the arm tube or carriage, drastically reducing the moving moment of inertia at the end-effector.
   * In Fusion 360, **both motor bodies must belong to the parent link rigid group** (arm tube or carriage). **Do NOT attach motor bodies to the moving yoke or distal tool**.
3. **Never Model Physics Colliders for Bevel Gear Teeth:**
   * In CAD, bevel gears mesh visually. However, in real-time physics engines, detailed gear tooth colliders cause severe geometry snagging, collision chatter, and numerical explosion.
   * **Rule:** Do NOT create `COL_*` collision proxies for bevel gear teeth or transmission pinions. BananaSim's analytical differential engine couples joint velocities and torques mathematically in `sidecar.json`. Model moving links with clean, simplified collision boxes or capsules representing only the outer structural frame and gripper pads.
4. **Joint Naming:** Name the two joints clearly (e.g. `arm_wrist_pitch_hinge` and `arm_wrist_roll_hinge`) to match `"targetJoints"` in `sidecar.json`.
5. **Set Physical Joint Limits:**
   * Always check **Edit Joint Limits** on both revolute joints in Fusion 360 (e.g., Pitch: $-90^\circ$ to $+90^\circ$, Roll: $-180^\circ$ to $+180^\circ$).
6. **Collision Filtering:** In `manifest.json`, the intermediate yoke and distal gripper should have simple colliders (`COL_*`) with `isSensor = true` or use collision group filtering so they don't produce false self-collision forces against the arm tube structure.

---

### I. Documenting External Reductions in CAD

Planetary gearboxes (e.g., MAXPlanetary, VersaPlanetary) are often followed by external sprockets, pulleys, or spur gears (e.g., 16T driving 32T).
* **CADder Practice:** Clearly note or dimension the tooth counts ($N_{\text{driver}}$ and $N_{\text{driven}}$) on the CAD assembly or drawings.
* The programming/sim team needs both the internal gearbox ratio ($G_{\text{box}}$) and external ratio ($G_{\text{ext}} = N_{\text{driven}} / N_{\text{driver}}$) to compute the true total reduction $G_{\text{total}} = G_{\text{box}} \times G_{\text{ext}}$ for `sidecar.json`.

---

### J. Custom Colliders (`COL_*`), Semantic Roles, & Native Arced Ramps (`COL_arc_*` / `COL_ramp_*`)

By default, the exporter creates bounding boxes or convex hulls around moving links. If a link has a complex shape (like a bumper frame, curved intake plate, ball funnel, or shooter hood) or components that should not collide with game pieces:

1. Inside that component, model a simplified solid body for collisions.
2. Name the body starting with **`COL_`** (e.g. `COL_bumper_box`, `COL_intake_guard`). Multiple `COL_*` bodies are supported per component and automatically merged into a compound collider.
3. The exporter uses this shape for physics, and **automatically excludes it from the robot's mass and visual rendering** so it won't double-count weight.

#### Semantic Collision Roles & Naming Conventions

When naming your `COL_*` collision bodies in CAD, BananaSim inspects keywords in the body name to assign a **Semantic Role** in Jolt physics. These roles govern how the part collides with game pieces (notes, balls, cones, etc.) versus other robots and the field:

| Semantic Role | CAD Keyword in Body Name | Collision Behavior | Typical Use Case |
| :--- | :--- | :--- | :--- |
| **`structure`** (default) | *(default if no keyword)* | Solid to everything: game pieces, robots, field barriers. | Chassis tubes, structural uprights, crossmembers. |
| **`ball_guide`** | `ballguide`, `ball_guide`, `ramp`, `hood`, `arc` | Solid to game pieces with low-friction continuous collision detection (CCD). | Polycarbonate intake ramps, feeder chutes, shooter hoods, funnels. |
| **`roller_housing`** | `rollerhousing`, `roller_housing` | **Ignored by game pieces** (passes straight through in Jolt); solid to other robots & field. | Intake roller shafts, flywheel hubs, cheek plates around spinning rollers (allows BananaSim's mathematical contact solver to handle roller squeeze forces without Jolt rigid jamming). |
| **`ignore_ball`** | `ignoreball`, `ignore_ball` | **Ignored by game pieces** (passes straight through in Jolt); solid to other robots & field. | Turret base mounting plates with ball pass-through holes, inner gearbox covers, internal bracketry that game pieces should pass through. |
| **`bumper`** | `bumper` | Solid to game pieces, robots, and field with bumper compliance. | Outer robot bumper perimeter. |

> [!NOTE]
> All game piece types (balls, Crescendo notes, cones, etc.) share the game piece layer in Jolt physics. Therefore, `roller_housing` and `ignore_ball` pass-through filters apply to **all** game elements, not just balls.

#### Completely Disabling Collision for a Body or Link
* **In CAD:** Any body without a `COL_` prefix does not generate dedicated proxy collision geometry.
* **In the Sidecar Configurator:** Select the link in the CAD Hierarchy panel and set **Collision Mode** to **`none`** to disable all collision on that link entirely.

#### Native Arced Ramps (`arc_ramp`) — No Manual Faceting Required!
In earlier versions, CADders had to manually slice curved ramps into multiple angled flat boxes. **BananaSim now natively detects and simulates true circular arced ramps!**

```
       Curved Shooter Hood / Intake Ramp (Analytic Arc):
       
                     ▲ +Y (Up)
                     │       _--"""--_   Arc Sweep (e.g. 75°)
                     │    .-"         "-.  Thickness T (e.g. 6.35 mm)
                     │  .'               '.
                     │ /     Radius R      \
                     │/  (e.g. 0.40 m)      \
       ──────────────┼───────────────────────► +Z (Forward)
                  Center / Axis
```

* **Contract for CAD Modeling:**
  * Model the ramp using **circular arcs** (extruded arc sketch, cylindrical shell, fillet, or revolve).
  * **Do NOT use non-uniform splines** — as long as the curvature uses constant-radius circular arcs, the exporter will mathematically extract the exact cylinder parameters!
  * Name the body with **`COL_arc_*`** or **`COL_ramp_*`** (or `COL_hood_*`).
* **What the Exporter Automatically Detects:**
  * **Cylindrical B-Rep Face:** Detects `CylinderSurfaceType` geometry.
  * **Axis Vector:** Curvature rotation axis (e.g., lateral pitch axis $[0, 1, 0]$ in NWU / $[1, 0, 0]$ in Robot frame).
  * **Radius ($R$):** Exact cylinder radius in meters.
  * **Arc Thickness ($T$):** Sheet metal / polycarbonate material thickness.
  * **Width ($W$):** Lateral width across the ramp throat.
  * **Start Angle & Sweep Angle ($\theta_{\text{start}}, \Delta\theta$):** Angular span bounding the arc.
  * Emits `"type": "arc_ramp"` and `"role": "ball_guide"` into `manifest.json`.

* **Universal Pitch, Yaw, and Roll Rotation in Sidecar Configurator:**
  * **Unified Euler Controls:** Every collider (`box`, `cylinder`, `capsule`, `arc_ramp`) and sensor (`andymark_lidar3`, `laser_can`, `imu_pigeon2`, `imu_navx`) is configured using human-intuitive **Pitch, Yaw, and Roll sliders in degrees** ($[-180.0^\circ, +180.0^\circ]$) with direct numeric typing via `SliderWithDirectInput`.
  * **Robot Coordinate Frame Reference:**
    * **Pitch (X) (deg):** Rotation about $+X$ (Robot Right). Tilts hoods, intake rollers, or sensors up/down.
    * **Yaw (Y) (deg):** Rotation about $+Y$ (Robot Up). Steers turrets, angled funnels, or horizontal sensor aiming left/right.
    * **Roll (Z) (deg):** Rotation about $+Z$ (Robot Front). Banks chutes, centering guides, or roller tilts.
  * **Canonical $0^\circ, 0^\circ, 0^\circ$ Defaults:**
    * **Cylinders & Capsules:** Axle / height axis aligned with **$+X$ (Robot Left-Right)** by default (matching standard horizontal intake rollers, shooter wheels, and cross-shafts).
    * **Arc Ramps:** Curvature axis aligned with **$+X$ (Robot Left-Right)** by default (curling in the $Y-Z$ vertical plane from floor up towards shooter).
    * **Boxes:** Aligned with Robot coordinate axes ($+X$ Right, $+Y$ Up, $+Z$ Front).
    * **Sensors:** Laser beam / emitter pointing along **$+Z$ (Robot Front)** by default.
  * **Backward Compatibility:** When adjusting Pitch, Yaw, and Roll, the Configurator automatically updates the underlying NWU quaternion (`rotationQuat` / `mountRotationQuat`) and derives `col.axis` so legacy files and external scripts remain 100% interoperable.

* **Multi-Unit Mathematical Expression Calculator in Numeric Sliders:**
  * **Direct In-Place Evaluation:** Every numeric slider throughout the Sidecar Configurator (CAD Inspector, Swerve, Mechanisms, Couplings, Sensors, Bumpers, Mass Reconciliation) supports multi-unit compound mathematical calculations.
  * **Interaction:** Double-click, Ctrl+Click, or Right-click any slider to enter direct typing mode.
  * **Compound Mixed-Unit Arithmetic:** Enter expressions with mixed physical units, fractions, and parentheses in a single calculation:
    * `1/4rad + 72deg`: Adds $0.25\text{ rad}$ ($14.32^\circ$) and $72^\circ \to 86.32^\circ$.
    * `0.195m + 2"`: Adds $0.195\text{ m}$ and $2\text{ in} (0.0508\text{ m}) \to 0.2458\text{ m}$.
    * `(12in + 4cm)/2`: Evaluates parentheses first, adds $12" + 4\text{ cm}$, divides by scalar $2 \to 6.787"$.
    * `pi/2 rad`: Supports constants `pi` / `PI` and evaluates $(\pi / 2)\text{ rad} \to 90.0^\circ$.
    * `2 * 3in`: Scalar multiplication with dimensional quantities $\to 6"$.
    * `3/8"` or `1' + 6"`: Shop fractions and standard quotation symbols (`"` for inches, `'` for feet, `#` for pounds, `°` for degrees).
  * **Bare Number Field Inheritance:** In additive expressions, bare numbers automatically inherit the target field's native unit (e.g. entering `0.195 + 2"` into a meter field treats `0.195` as meters). In multiplication and division, bare numbers act as pure dimensionless scalars.
  * **Error Trapping & Explanatory Tooltips:** If an invalid calculation is entered (e.g. dimensional mismatch like `2m + 90deg`, division by zero `1/0 in`, or syntax error `(2in + 3`), the edit is cleanly cancelled, the previous valid value is preserved, and a red explanatory tooltip appears showing the exact error.
* **Physics Engine Execution (Zero Force Injection):**
  * Jolt Physics requires convex shapes for moving articulated links.
  * The BananaSim engine internally discretizes the analytic arc into **$N=16$ overlapping tangential convex boxes** wrapped in a compound collider.
  * **Precision:** Geometric chord sagitta error is **less than $0.16\text{ mm}$**, creating an ultra-smooth contact surface for balls and game pieces with continuous collision detection (CCD) and zero seam jamming.
* **Visibility Rule for Colliders:**
  * **If visible (eye ON):** Exported immediately **without question**.
  * **If hidden (eye OFF):** The exporter will **prompt you during export** to confirm whether to include it, preventing accidental exclusion of hidden collision geometry.

---

### K. Sensor & Trigger Zones (`ZONE_<role>_*`)

To define where a game piece gets detected or grabbed:

1. In the component that holds the sensor (e.g. intake roller plate or shooter tunnel), create a simple box covering the trigger area.
2. Name the solid body starting with **`ZONE_<role>_<name>`**:
   * `ZONE_intake_capture_zone`: Area where rollers grab a game piece.
   * `ZONE_shooter_engagement_zone`: Tunnel where flywheel compresses the piece.
   * `ZONE_indexer_beam_break`: Optical beam-break laser path.
3. The exporter turns these into non-colliding trigger zones (`ObjectLayers::SENSOR`). They do not add any mass or visual clutter.
4. **Visibility Rule for Sensor Zones:**
   * **If visible (eye/lightbulb ON):** Exported immediately **without question**.
   * **If invisible / hidden (eye/lightbulb OFF):** If a `ZONE_*` trigger body is hidden in CAD, the exporter will **ask you if it should be exported**, ensuring you never accidentally omit sensor zones or export old prototype boxes.

---

### L. Fast Flywheels & Shooter Rollers (Why They Are Special)

* **Why we don't simulate 6,000 RPM wheels as raw physics bodies:**  
  A shooter wheel turns 100 times every second. In a 200 Hz physics simulation ($5\text{ ms}$ steps), the wheel jumps 180 degrees between two frames. If standard physics tries to bounce a ball off something jumping 180° instantaneously, the ball violently glitches through the wheel or gets launched at infinite speed.
* **How BananaSim handles it:**  
  BananaSim uses continuous mathematical differential equations (running at 800 Hz) to calculate motor torque, RPM sag, and compression grip smoothly.
* **What the CADder does:**  
  Model the flywheel on its axle joint normally! The exporter extracts its 3D visual mesh so you can see it spin on screen, while leaving the high-speed physics to the specialized math solver.

---

### M. Closed-Loop Mechanisms (Four-Bar Intakes)

When modeling a four-bar linkage:
1. Model all 4 joints in CAD:
   * Crank ground pivot on chassis (e.g. `intake_crank_pivot`)
   * Follower ground pivot on chassis (e.g. `intake_follower_pivot`)
   * Coupler joint between crank and intake plate (e.g. `intake_coupler_joint`)
   * Loop closure joint between follower and intake plate
2. **Avoid Flat Singularity at Stow:**  
   Do not align all 4 pivots in a dead-straight flat line at $0^\circ$ stow. Keep a slight vertical or horizontal offset (e.g. $1\text{--}2\text{ cm}$) between the crank and follower pivot heights so the linkage never gets stuck in a geometric dead-center lock.

---

### N. Visibility & Branch Pruning (Excluding Test Rigs, Field Props & Prototypes)

The Fusion exporter strictly respects CAD visibility and uses **hierarchical branch pruning**:

> [!IMPORTANT]
> **Branch Pruning Rule:**  
> The exporter only looks at **visible** objects. If you hide a component or subassembly in Fusion 360 (click the eye or lightbulb icon off in the browser tree), the exporter **skips that entire component branch and will not even look at its children**.

* **What this means for CADders:**
  * You can keep prototype mechanisms, experimental intake arms, field game pieces, or test benches inside your CAD model!
  * As long as you turn off the visibility eye icon on their parent component, they are 100% ignored by the exporter. None of their child components, sub-assemblies, bodies, colliders, or joints will leak into `manifest.json` or `Meshes/*.glb`.
  * For visible components, individual hidden structural bodies are skipped silently.
  * **Special Rule for Collision & Sensor Proxies (`COL_*` & `ZONE_*`):**
    * **If visible:** Exported immediately **without question**.
    * **If invisible / hidden:** The exporter will **prompt you to ask whether they should be exported**, protecting you from accidentally dropping intended collision geometry or sensor zones that were hidden for visual clarity during modeling.

---

### O. Pre-Export CAD Checklist

Before exporting your assembly for simulation:
- [ ] **Timeline Clean:** No red or yellow warning markers in the Fusion 360 timeline.
- [ ] **Home / Zero Position:** Mechanism joints set to their resting/stowed position (Elevator down at $0.0\text{ m}$, Arm at $0^\circ$).
- [ ] **No Pending Movement:** Click **Capture Position** or **Revert** in Fusion so no floating parts are active.
- [ ] **Hide Experimental / Unused Branches:** Turn off visibility (click eye off) on any test rigs, alternate mechanisms, or field obstacles.
- [ ] **Collision & Sensor Proxies:** Desired `COL_*` and `ZONE_*` shapes can be left visible (exported without question) or hidden (the exporter will prompt you during export to confirm whether to include each one).
- [ ] **Hardware Suppressed / Hidden:** Hide or suppress small screws, nuts, washers, and zip ties (they bloat 3D mesh polygon counts without helping physics).
- [ ] **Total Mass Sanity Check:** Check assembly **Properties $\to$ Mass**. If a 125 lb robot shows 300+ lbs, find which parts were left on default Steel and change them to Aluminum!

---

## 3. Parameter Extraction from CAD (Block 2 Swerve & Chassis)

Extract these values directly from your robot CAD assembly. Every value listed here maps directly into [`robot_swerve.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/robot_swerve.json) (and into `"base_link"` / `"swerve"` in Schema v1).

### A. Chassis Frame Geometry
* **Where to find it in CAD:** Measure the outer frame perimeter and module centers with the CAD tape/measure tool.
* **Exact JSON Targets in `robot_swerve.json` (`"chassis"` object):**
  * `"trackwidth_m"`: Distance between the center of the left wheels and right wheels along the robot's lateral axis (e.g. `0.56`).
  * `"wheelbase_m"`: Distance between the center of the front wheels and back wheels along the robot's longitudinal axis (e.g. `0.56`).
  * `"width_m"`: Outer bumper/frame width along the lateral axis (e.g. `0.70`).
  * `"length_m"`: Outer bumper/frame length along the longitudinal axis (e.g. `0.70`).
  * `"height_m"`: Height of the chassis frame box (e.g. `0.15`).
* **Config Snippet:**
  ```json
  "chassis": {
    "width_m": 0.70,
    "height_m": 0.15,
    "length_m": 0.70,
    "wheelbase_m": 0.56,
    "trackwidth_m": 0.56
  }
  ```

### B. Center of Mass & Inertia Tensor
* **Where to find it in CAD:** Select the top-level robot assembly (with battery, electronics, and bumpers modeled or mass-overridden) and open the CAD **Mass Properties** tool.
* **Exact JSON Targets in `robot_swerve.json` (`"chassis"` object):**
  * `"cgHeight_m"`: Vertical distance ($Z$) from the ground plane to the Center of Mass (e.g. `0.20`).
  * `"cgOffset_m"`: `[ dx, dy ]` horizontal offset of the Center of Mass from the geometric center of the drive base (e.g. `[ 0.0, 0.0 ]`).
  * `"inertiaTensor_kgm2"`: The $3 \times 3$ principal moments of inertia taken at the Center of Mass ($I_{xx}, I_{yy}, I_{zz}$).
* **Config Snippet:**
  ```json
  "chassis": {
    "cgHeight_m": 0.20,
    "cgOffset_m": [ 0.0, 0.0 ],
    "inertiaTensor_kgm2": [
      [ 2.1354, 0.0, 0.0 ],
      [ 0.0, 2.1354, 0.0 ],
      [ 0.0, 0.0, 4.0833 ]
    ]
  }
  ```

### C. Swerve Module Locations
* **Where to find it in CAD:** Measure the $(X, Y)$ coordinates of the steering axis of each module relative to the robot's center origin.
* **Exact JSON Targets in `robot_swerve.json` (`"modules"` array):**
  * `modules[i].location_m`: `[ X, Y ]` in meters.
* **Config Snippet:**
  ```json
  "modules": [
    { "index": 0, "name": "FrontLeft",  "location_m": [  0.28,  0.28 ] },
    { "index": 1, "name": "FrontRight", "location_m": [ -0.28,  0.28 ] },
    { "index": 2, "name": "BackLeft",   "location_m": [  0.28, -0.28 ] },
    { "index": 3, "name": "BackRight",  "location_m": [ -0.28, -0.28 ] }
  ]
  ```

### D. Module Gearing & Steer Column Geometry
* **Where to find it in CAD:** Inspect the gear tooth counts or module assembly models:
  * Motor shaft pinion $\to$ intermediate gears $\to$ wheel / azimuth ring gear.
* **Exact JSON Targets in `robot_swerve.json`:**
  * `"motors.drive.gearRatio"`: Total reduction from drive motor to wheel (e.g. `5.27` for MK4n / MK5n L3).
  * `"motors.steer.gearRatio"`: Total reduction from steer motor to azimuth ring (e.g. `26.0909` for MK4n / MK5n).
  * `"steerHousing.mass_kg"`: Mass of the turning steer assembly column (e.g. `0.45`).
  * `"steerHousing.radius_m"`: Radius of the turning steer column (e.g. `0.04`).
* **Config Snippet:**
  ```json
  "motors": {
    "steer": {
      "type": "KrakenX44",
      "gearRatio": 26.0909
    },
    "drive": {
      "type": "KrakenX60",
      "gearRatio": 5.27
    }
  },
  "steerHousing": {
    "mass_kg": 0.45,
    "radius_m": 0.04
  }
  ```

---

## 4. Physical Hardware Measurements & Calibration

Perform these physical checks on the real robot to calibrate parameters that differ from pure theoretical CAD.

### A. Total Mass Calibration
* **Tool:** Scale (or 4 corner scales summed together).
* **Condition:** Robot must be weighed with battery installed, main breaker on, and bumpers mounted.
* **JSON Fields:** `chassis.mass_kg` (in `robot_swerve.json`) or `links[i].mass_kg` and `massSummary.totalMass_kg` (in `manifest.json`).

### B. Wheel Radius (Tread Wear)
* **Tool:** Digital calipers.
* **Procedure:** Measure the outer diameter across the tread on all four wheels while mounted. Standard 4-inch wheels with fresh tread measure $101.6\text{ mm}$ ($r = 0.0508\text{ m}$), but worn nitrile/billet tread frequently wears down to $96 - 98\text{ mm}$ ($r = 0.0480 - 0.0490\text{ m}$).
* **JSON Fields:** `wheel.radius_m` (in `robot_swerve.json`) or `swerve.wheelRadius_m` (in `sidecar.json`).

### C. Battery Internal Resistance & Voltage
* **Tool:** Battery Beak or 12V battery analyzer.
* **Procedure:** Measure a fresh competition battery:
  * Open-circuit voltage ($V_{\text{nominal}}$, typically $12.60\text{ V} - 12.80\text{ V}$).
  * Internal resistance ($R_{\text{int}}$, typically $0.018 - 0.024\ \Omega$).
* **JSON Fields:**
  * `battery.nominalVoltage_V` / `electrical.openCircuitVoltage_V`
  * `battery.internalResistance_ohm` / `electrical.internalResistance_Ohm`

### D. Drivetrain & Mechanism Mechanical Friction Calibration
* **Setup:** Place the robot on blocks with wheels (or mechanism) unloaded in the air.
* **Procedure:** Command the motors to full speed ($12\text{ V}$) via Phoenix Tuner X or manual test code.
  * Measure steady-state velocity ($\text{RPS}$).
  * A Kraken X60 has a theoretical free speed of $\sim 6000\text{ RPM}$ ($100\text{ RPS}$). If the rotor reaches $94\text{ RPS}$ in the air, the drivetrain consumes $\sim 6\%$ in friction.
  * Measure the minimum breakaway voltage $V_{\text{break}}$ required to initiate motion from rest: $\tau_{\text{coulomb}} \approx G \eta \tau_{\text{stall}} (V_{\text{break}} / 12.0)$.
* **JSON Fields:**
  * `motors.drive.efficiency` / `mechanisms[i].efficiency` (typically $0.90 - 0.97$)
  * `driveModule.coulombFriction_Nm` / `mechanisms[i].coulombFriction` (typically $1.5 - 2.0\text{ Nm}$ for drive, $0.3 - 0.8\text{ Nm}$ for arms, $10 - 15\text{ N}$ for elevators)
  * `mechanisms[i].springAssist.force_N`: Measure constant-force spring pull on the elevator carriage with a fish/luggage scale (e.g. $45.0\text{ N}$).

## 4.2 Adding Game Elements

### 1. Official FIRST Documentation & CAD Geometry (Kickoff Morning)

Before conducting destructive or physical tests, extract the manufacturer baseline from official channels:

1. **The Game Manual (Game Piece Section):**
   * **Mass Specification & Tolerances:** Note the nominal mass and allowed variation (e.g., $235\text{ g} \pm 10\text{ g}$).
   * **Nominal Geometry:** Note outer diameter, inner diameter, thickness, and cord dimensions.
   * **Base Polymer Identification:** The manual defines the manufacturing classification (e.g., *"Integral-skin polyurethane foam"*, *"Inflatable vinyl playground ball"*, *"Rotomolded low-density polyethylene"*, or *"Extruded closed-cell EVA foam"*).
2. **Official Field CAD (STEP / SolidWorks):**
   * Download the official game piece CAD model from FIRST or AndyMark.
   * Open the file in Fusion 360 $\to$ open **Inspect $\to$ Mass Properties** to record the exact geometric volume ($V$) in $\text{cm}^3$.
3. **Supplier Product Page (AndyMark / WCP / REV):**
   * Check replacement parts listings for durometer ratings (e.g., Shore 25A or Shore 45C) and pressure ratings for pneumatic balls.

---

### 2. Physical Workbench Measurement Protocol (~15 Minutes)

Conduct these four workbench tests using standard team shop tools:

```
A. Density Scale          B. Drop Restitution          C. Incline Ramp Friction
   ┌─────────┐                 ┌───┐ Drop h1                Game Piece
   │ [235 g] │                 │ O │                        ┌──┐
   └────┬────┘                 └───┘                        │  │
   ─────┴───── Floor           ───┬─── Bounce h2            └──┴──────────
                              ════╪═══ Floor              ▲ θ (Angle)   /
                                                          └────────────/
```

#### A. Bulk Equivalent Density ($\rho$)
Game pieces (especially cellular foam or rotomolded shapes) have internal voids or varied skin density. Always calculate equivalent bulk density directly from physical mass and CAD volume:
1. Weigh 3–5 sample pieces on a digital gram scale and compute the average mass ($m_{\text{avg}}$).
2. Read the CAD volume ($V$) in $\text{cm}^3$ from the official STEP file.
3. Compute density:
   $$\rho = \frac{m_{\text{avg}}}{V} \quad \left(\frac{\text{g}}{\text{cm}^3}\right), \qquad \rho_{\text{SI}} = \rho \times 1000.0 \quad \left(\frac{\text{kg}}{\text{m}^3}\right)$$

#### B. Coefficient of Restitution ($e$ - Bounciness)
1. Mount a tape measure vertically against a wall or pit display.
2. Drop the game piece from a known release height $h_1$ ($1.00\text{ m}$ / $40\text{ in}$) onto the test surface (competition carpet or steel/polycarb plate).
3. Record the impact with a smartphone camera set to **Slow Motion (120 or 240 fps)**.
4. Read the peak rebound height of the first bounce ($h_2$).
5. Compute the restitution coefficient:
   $$e = \sqrt{\frac{h_2}{h_1}}$$
   *(Example: A foam note dropped from $100\text{ cm}$ rebounding to $16\text{ cm}$ yields $e = \sqrt{0.16} = 0.40$).*

#### C. Static Coefficient of Friction ($\mu_s$ - Incline Test)
1. Place a flat test substrate (polycarbonate sheet, aluminum plate, or bilinear carpet) on a workbench.
2. Rest the game piece on the substrate.
3. Slowly tilt one end of the board upward until the game piece **just begins to slip or roll**.
4. Measure the tilt angle $\theta$ using a digital angle gauge or smartphone level app.
5. Compute static friction:
   $$\mu_s = \tan(\theta)$$
   *(Example: If slip initiates at $35^\circ$, $\mu_s = \tan(35^\circ) \approx 0.70$).*

#### D. Dynamic Coefficient of Friction ($\mu_k$ - Sled Pull Test)
1. Place the game piece on the horizontal substrate.
2. Attach a digital hanging scale or spring gauge to the piece.
3. Pull horizontally at a steady, slow velocity ($v \approx 0.1\text{ m/s}$).
4. Record the sustained towing force ($F_{\text{pull}}$) during steady sliding.
5. Compute dynamic friction ($W = m \cdot g$):
   $$\mu_k = \frac{F_{\text{pull}}}{W}$$

#### E. Compressive Stiffness & Elastic Modulus ($E$)
1. For foam game pieces, place a flat plate of known area ($A$) on the piece.
2. Apply a known test weight ($F = 20\text{ N}$ to $50\text{ N}$).
3. Measure deflection $\Delta x$ relative to free thickness $x_0$.
4. Compute engineering Young's modulus:
   $$\sigma = \frac{F}{A}, \quad \epsilon = \frac{\Delta x}{x_0} \quad \implies \quad E = \frac{\sigma}{\epsilon}$$

---

### 3. Material Database Archetypes & Typical Parameters

When detailed lab instruments are unavailable, use these verified baseline archetypes (sourced from MatWeb polymer indices and historical FRC game piece testing):

| Property | Integral Skin PU Foam (e.g., 2024 Note) | Inflatable Vinyl (e.g., 2022 Cargo) | Rigid Polyethylene (e.g., 2023 Cone) | Closed-Cell EVA (e.g., 2023 Cube) |
| :--- | :--- | :--- | :--- | :--- |
| **Bulk Density ($\rho$)** | $80 - 160\ \text{kg/m}^3$ | $20 - 45\ \text{kg/m}^3$ (effective) | $930 - 960\ \text{kg/m}^3$ | $45 - 80\ \text{kg/m}^3$ |
| **Young's Modulus ($E$)**| $0.005 - 0.015\ \text{GPa}$ | $0.001 - 0.003\ \text{GPa}$ | $1.20 - 1.80\ \text{GPa}$ | $0.008 - 0.020\ \text{GPa}$ |
| **Poisson's Ratio ($\nu$)**| $0.20 - 0.28$ | $0.45 - 0.49$ | $0.38 - 0.42$ | $0.25 - 0.32$ |
| **Shear Modulus ($G$)** | $2.0 - 6.0\ \text{MPa}$ | $0.3 - 1.0\ \text{MPa}$ | $420 - 650\ \text{MPa}$ | $3.0 - 7.5\ \text{MPa}$ |
| **Damping Coeff ($\eta$)** | $0.35 - 0.50$ | $0.25 - 0.35$ | $0.04 - 0.06$ | $0.30 - 0.45$ |
| **Thermal Cond ($k$)** | $0.035\ \text{W}/(\text{m}\cdot\text{K})$ | $0.16\ \text{W}/(\text{m}\cdot\text{K})$ | $0.33\ \text{W}/(\text{m}\cdot\text{K})$ | $0.033\ \text{W}/(\text{m}\cdot\text{K})$ |
| **Specific Heat ($c_p$)** | $1.80\ \text{J}/(\text{g}\cdot^\circ\text{C})$ | $1.50\ \text{J}/(\text{g}\cdot^\circ\text{C})$ | $1.90\ \text{J}/(\text{g}\cdot^\circ\text{C})$ | $2.10\ \text{J}/(\text{g}\cdot^\circ\text{C})$ |
| **Thermal Exp ($\alpha$)** | $150\ \mu\text{m}/(\text{m}\cdot^\circ\text{C})$ | $180\ \mu\text{m}/(\text{m}\cdot^\circ\text{C})$ | $140\ \mu\text{m}/(\text{m}\cdot^\circ\text{C})$ | $160\ \mu\text{m}/(\text{m}\cdot^\circ\text{C})$ |
| **Restitution ($e$)** | $0.15 - 0.25$ | $0.65 - 0.80$ | $0.30 - 0.45$ | $0.20 - 0.35$ |

---

## 5. Electronics, CAN Bus & Sensor Configuration

BananaSim communicates directly with CTRE Phoenix 6 and REVLib devices through the shared-memory HALSim extension (`halsim_bananasim.dll`) — the precision path. The WPILib HALSim WebSocket protocol (`:3300/wpilibws`) remains as a fallback when the extension is not loaded. See §5E for the robot-code setup.

### A. Swerve & Reference 2026 CAN Bus ID Mapping
Verify that the CAN IDs in [`robot_swerve.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/robot_swerve.json) or [`sidecar.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/Reference2026/sidecar.json) match your physical robot:

| Component | Physical Device | `robot_swerve.json` Path | `sidecar.json` Path | Default ID | `SimInputs` Slot |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Front Left Steer** | Talon FX (v6) | `modules[0].steerCAN` | `swerve.modules[0].steerCanId` | `1` | `0` |
| **Front Right Steer** | Talon FX (v6) | `modules[1].steerCAN` | `swerve.modules[1].steerCanId` | `3` | `1` |
| **Back Left Steer** | Talon FX (v6) | `modules[2].steerCAN` | `swerve.modules[2].steerCanId` | `5` | `2` |
| **Back Right Steer** | Talon FX (v6) | `modules[3].steerCAN` | `swerve.modules[3].steerCanId` | `7` | `3` |
| **Front Left Drive** | Talon FX (v6) | `modules[0].driveCAN` | `swerve.modules[0].driveCanId` | `0` | `4` |
| **Front Right Drive** | Talon FX (v6) | `modules[1].driveCAN` | `swerve.modules[1].driveCanId` | `2` | `5` |
| **Back Left Drive** | Talon FX (v6) | `modules[2].driveCAN` | `swerve.modules[2].driveCanId` | `4` | `6` |
| **Back Right Drive** | Talon FX (v6) | `modules[3].driveCAN` | `swerve.modules[3].driveCanId` | `6` | `7` |
| **Elevator Leader / Follower**| Talon FX (v6) | — | `mechanisms[0].controllers` | `10`, `11` | `8` |
| **Arm Shoulder** | Talon FX (v6) | — | `mechanisms[1].controllers` | `12` | `9` |
| **Arm Wrist (or Diff Motor A)** | Talon FX / SPARK | — | `mechanisms[2].controllers[0]` | `13` (or `15`) | `10` |
| **Diff Motor B** | Talon FX (v6) | — | `mechanisms[2].controllers[1]` | `16` | `11` |
| **Intake Four-Bar Deploy** | Talon FX (v6) | — | `mechanisms[3].controllers` | `14` | `12` |
| **Shooter Flywheel L / F** | Talon FX (v6) | — | `mechanisms[4].controllers` | `17`, `18` | `13` |
| **Swerve Steer CANcoders** | CANcoder (v6) | `modules[0..3].canCoder` | `swerve.modules[0..3].cancoderId` | `20..23` | `CANcoder 0..3` |
| **Shoulder CANcoder** | CANcoder (v6) | — | `sensors[1].canId` | `12` | `CANcoder 4` |
| **IMU Gyro** | Pigeon 2 (v6) | Handled in Bridge | `sensors[0].canId` | `24` | IMU Output |

### B. Current Limits & Buck-Converter Supply Current
* **Where to find it:** Check your robot code's `CurrentLimitsConfigs` on the Talons and SPARKs.
* **How BananaSim models it:** Both `ElectricalSystem` and `SwerveDrivetrainModel` model motor controllers as PWM buck converters where battery supply current scales with duty cycle ($I_{\text{supply}} = \min(I_{\text{supply\_limit}}, |V_{\text{applied}} / V_{\text{bus}}| \cdot I_{\text{stator}})$) filtered through a $5\text{ ms}$ low-pass filter.
* **JSON Fields:**
  * `motors.drive.statorCurrentLimit_A`, `motors.steer.statorCurrentLimit_A`, `battery.statorCurrentLimit_A`, `battery.supplyCurrentLimit_A` (in `robot_swerve.json`)
  * `swerve.driveStatorLimit_A`, `swerve.driveSupplyLimit_A`, `swerve.steerStatorLimit_A`, `swerve.steerSupplyLimit_A`, `mechanisms[i].statorCurrentLimit_A`, `mechanisms[i].supplyCurrentLimit_A` (in `sidecar.json`)

### C. Vendor `SimDevice` Mapping Table (`SimDeviceDispatcher`)
`SimDeviceDispatcher` translates `SimDevice` frames (delivered by the shared-memory extension, or by the WebSocket fallback) using [`simdevice_keymap.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Config/simdevice_keymap.json):

| Vendor Device | `SimDevice` Pattern | Robot $\to$ Sim Keys (`<`) | Sim $\to$ Robot Keys (`>`) |
| :--- | :--- | :--- | :--- |
| **CTRE `TalonFX`** | `"TalonFX[<id>]"`, `"Talon FX[<id>]"`, `"TalonFX:<bus>[<id>]"` | `"<motorVoltage"` | `">supplyVoltage"` on CANMotor; `">rawPositionInput"`, `">velocity"` on the Rotor Sensor subdevice |
> **Non-X60 TalonFX motors:** Phoenix sim defaults every TalonFX to Kraken X60 and exposes no HALSim MotorType key. If a sidecar preset is KrakenX44/Falcon500, robot code must call `GetSimState().SetMotorType(...)` in simulation, or Phoenix current limiting will accelerate instead of brake. BananaSim logs a startup warning for these presets.

| **CTRE `CANcoder`** | `"CANcoder[<id>]"`, `"CANcoder:<bus>[<id>]"` | *(none)* | `">supplyVoltage"`, `">rawPositionInput"` (rot), `">velocity"` (RPS) |
| **CTRE `Pigeon2`** | `"Pigeon2[<id>]"`, `"Pigeon 2[<id>]"`, `"Pigeon2:<bus>[<id>]"` | *(none)* | `">supplyVoltage"`, `">rawYawInput"` (deg), `">pitch"` (deg), `">roll"` (deg), `">angularVelZ"` (deg/s) |
| **REV `SparkMax` / `SparkFlex`** | `"SPARK MAX [<id>]"`, `"SPARK Flex [<id>]"` | `"<Applied Output"` | `">Bus Voltage"`, `">Motor Current"`, `">Position"` (rot), `">Velocity"` (RPM) |
| **Kauai Labs `navX`** | `"navX-Sensor[0]"` | *(none)* | `">Connected"`, `">Yaw"` (deg, CW+), `">Pitch"`, `">Roll"`, `">Rate"` (deg/s, CW+), `">LinearWorldAccelX/Y/Z"` ($g$) |

### D. PWM Servo Mapping & Regulated Power Rail (FRC / FTC)
`FRCBananaSim` supports standard RC and smart servos across PWM channels `0` through `15` over the same HALSim bridge (shared-memory extension precision path, WebSocket fallback). Both FRC and FTC control topologies route through this unified bridge interface:

| Field | HALSim Key | Range | Description |
| :--- | :--- | :--- | :--- |
| **Servo Position** | `">position"` | $[0.0, 1.0]$ | Normalized command mapped to target angle $[-\pi, +\pi]$ (or custom `rangeRad`). |
| **Continuous Speed** | `">speed"` | $[-1.0, 1.0]$ | Normalized velocity demand for continuous rotation servos. |
| **Raw Pulse Width** | `">raw"` or `">pulse"` | $[500, 2500]\ \mu\text{s}$ | Direct microsecond pulse width command. |
| **PWM Channel Feedback** | `"<position"` / `"<speed"` | Float | Sim returns physical joint angle (rad) and angular velocity (rad/s). |

#### Regulated 6.0V Power Rail Architecture:
* **FRC Default Configuration:** The roboRIO internal buck regulator supplies nominal $6.0\text{ V}$ with a $2.2\text{ A}$ current limit and $\approx 88\%$ power efficiency.
* **Overload Droop:** When aggregate servo stall currents exceed the trip limit ($I_{\text{total}} > I_{\text{limit}}$), the rail linearly droops:
  $$V_{\text{rail}} = V_{\text{nominal}} \cdot \frac{I_{\text{limit}}}{I_{\text{total}}}$$
* **Battery Bus Sag Reflection:** The power demanded from the regulated rail is converted to battery supply current via energy conservation:
  $$P_{12\text{V}} = \frac{V_{\text{rail}} \cdot I_{\text{total}}}{\eta_{\text{buck}}} \implies I_{\text{supply, battery}} = \frac{P_{12\text{V}}}{V_{\text{battery}}}$$
* **Sidecar Customization:** Custom servo power boards (e.g. REV Servo Power Module or FTC battery rails) can be configured via `electrical.servoRailVoltage_V`, `electrical.servoRailCurrentLimit_A`, and `electrical.servoRailBuckEfficiency` in `sidecar.json`.

### E. Robot-Code Setup (Shared-Memory Extension)
The shared-memory HALSim extension is the precision path for real robot code; the WebSocket bridge is only a fallback. The steer loop stays in robot code — BananaSim is the plant only. Minimal setup for any team:

1. **Build and place the extension DLL.** Build BananaSim (CMake also builds `halsim_bananasim.dll`) and copy the DLL to a stable path, e.g. `C:\FRC\Libs\halsim_bananasim.dll`. Do not put it under the robot project's `build/jni`, which Gradle regenerates.
2. **List all three extensions in `build.gradle`.** `HALSIM_EXTENSIONS` replaces the whole extension list, so it must contain the BananaSim DLL **and** the Sim GUI DLL **and** the DriverStation socket DLL, all as full paths. Debug build:
   ```groovy
   wpi.sim.envVar("HALSIM_EXTENSIONS",
       "C:\\FRC\\Libs\\halsim_bananasim.dll;" +
       "${buildDir}/install/frcUserProgram/windowsx86-64/debug/lib/halsim_guid.dll;" +
       "${buildDir}/install/frcUserProgram/windowsx86-64/debug/lib/halsim_ds_socketd.dll")
   ```
   Release builds use `halsim_gui.dll` / `halsim_ds_socket.dll` under `build/install/frcUserProgram/windowsx86-64/release/lib` instead of the debug `halsim_guid.dll` / `halsim_ds_socketd.dll`.
3. **Launch options.** Start BananaSim first. Then Simulate Robot Code with **Sim GUI** and **Use Real DriverStation** checked, and **Sim Websockets Client** unchecked.
4. **Match the sidecar to robot code.** Sidecar CAN IDs, CAN bus, CANcoder offsets, and inversions must match robot code (e.g. `TunerConstants`); a mismatch here looks like a drivetrain bug, not a config bug.
5. **Set the Phoenix motor type.** Phoenix sim defaults every TalonFX to Kraken X60 and exposes no HALSim MotorType key. For non-X60 Talons (e.g. Kraken X44 steer motors), call `SetMotorType(...)` on the Talon's sim state in robot sim setup, or Phoenix current limiting will accelerate instead of brake.

**Success signals:** HAL Extensions load lines with no load failure, Driver Station comms, BananaSim shared-memory heartbeat/connected, and swerve modules holding heading.

**Selecting the robot:** no robot identity is hardcoded in the test station or Playground. Pass `--robot <name|dir>` (name under `Resources/Robots/`, a robot directory, or a `manifest.json` path) or `--manifest/--sidecar/--materials <path>`; otherwise `BANANASIM_ROBOT`, then `robot=` in `banana_sim.cfg` (working directory or `Resources/`), then single-complete-robot discovery under `Resources/Robots/`. With several complete robots and no selection, the test station exits listing the choices and the Playground robot scene reports the same error. `--help` prints the full usage.

**Plant rate and transports:** the outer loop is 200 Hz and the robot plant always substeps at a constant 1 kHz in both executables, whether robot code is on shared memory, the WebSocket fallback, Playground manual controls, or disconnected. Shared memory owns the session when connected: the WebSocket fallback is then neither polled nor sent outputs, and e-stop gates enable on both transports. Gyro/accel have one producer (the primary IMU model, fed plant orientation/angular velocity/linear acceleration); the swerve plant does not write gyro fields.

**Common failures:**
* **Error 126** — wrong DLL path, or a debug/release DLL mismatch (`halsim_guid.dll` vs `halsim_gui.dll`, etc.).
* **Failed to load extension** — the extension was built against the wrong HAL: check `wpiHal.dll` (release) vs `wpiHald.dll` (debug).
* **PDB locked when rebuilding the DLL** — the robot sim is still running and holding it; stop the sim first, then rebuild and recopy.
* **No Sim GUI / no Driver Station** — `HALSIM_EXTENSIONS` listed only the BananaSim DLL; add the Sim GUI and DriverStation socket DLLs back.

---

## 6. Configuring Block 3 Mechanisms & Couplings (`manifest.json` & `sidecar.json`)

### A. Links, Colliders & Visual Mesh Generation
* **Procedural Visual Meshes from Colliders:** When a link in `manifest.json` does not load an external `.glb` mesh, `RobotAssembler` generates procedural visual box/sphere/cylinder meshes from `colliders[0].origin_m` and `colliders[0].dimensions_m`. Always define a collider on every visible link (including four-bar crank and follower links).
* **Center-of-Mass Offset Alignment:** When `centerOfMass_m` is non-zero, `PhysicsSystem` automatically converts Jolt's CoM world position back to the link origin (`comPos - rot * localOffset`) so visual meshes and collider wireframes remain 100% aligned.

### B. Elevators (`SingleStage`, `Cascade`, `Continuous`)
* Configured via `"role": "elevator"` in `sidecar.json` (`"drumRadius_m"` converts motor torque into linear force and computes reflected linear rotor mass $m_{\text{reflected}} = N J_{\text{rotor}}(G/r_{\text{drum}})^2$).
* **Cascade Rigging (`"type": "elevator_cascade"`, `"solverMode": "analytic_coupled"`):** Stage 1 carries the full lumped mass and gravity load while upper stages track $x_k = k \cdot x_1$ analytically with zero drift.

### C. Arms, Wrists & Power Couplings
* Configured via `"role": "arm"` or `"role": "wrist"` in `sidecar.json`.
* **Active Motor Priority over Passive Coupling:** If a slave joint in a `"power_coupling"` entry (such as `shoulder_to_wrist_coupling`) also has its own motorized mechanism entry (such as `arm_wrist`), `MechanismSystem::UpdateCoupling` automatically yields to the independent motor controller so the wrist can articulate freely at any shoulder angle.

### D. Closed-Loop Four-Bar Linkages
* **Avoid Collinear Singularity:** Place the ground pivots (`fourbar_crank_hinge` and `fourbar_follower_hinge`) with both a longitudinal ($X$) and vertical ($Z$) offset above the bumper (e.g., crank at `[0.40, 0.0, 0.19]` and follower at `[0.28, 0.0, 0.25]`, delta `[-0.12, 0.0, +0.06]`), matching `"closureParentAnchor_m": [0.24, 0.0, 0.0]` and `"closureChildAnchor_m": [-0.12, 0.0, 0.06]`.
* **Follower Synchronization:** `MechanismSystem::UpdateFourBar` applies feed-forward + PD tracking torque to the follower bar during motion and locks both hinges in Jolt `Position` mode when stopped so the back bar never lags during folding.

### E. High-RPM Flywheels
* Configured via `"role": "flywheel"` in `sidecar.json`. Sub-stepped at $800\text{ Hz}$ ($\Delta t = 1.25\text{ ms}$) with equal-and-opposite Newton's 3rd Law recoil torque applied to `"parentLink"`, and rendered at `mountOffset` (`(0.0f, 0.06f, 0.06f)` on the wrist) via `FlywheelSystem::RenderUpdate`.

### F. Generic 2-DOF Differential Mechanisms (`"role": "differential"`)

* **Kinematic Decoupling Architecture:**
  Differential transmissions mechanically couple two actuators ($A, B$) to two physical joints ($q_1, q_2$, typically Pitch and Roll in a wrist, or $X, Y$ in a CoreXY gantry). The kinematic mapping between motor rotor angular velocities and joint coordinates is:
  $$\begin{bmatrix} \dot{\theta}_A \\ \dot{\theta}_B \end{bmatrix} = \mathbf{T}_{mq} \begin{bmatrix} \dot{q}_1 \\ \dot{q}_2 \end{bmatrix} = \begin{bmatrix} G_p & G_r \\ G_p & -G_r \end{bmatrix} \begin{bmatrix} \dot{q}_1 \\ \dot{q}_2 \end{bmatrix}$$
  Inverting the coupling matrix yields the joint forward kinematics:
  $$\begin{bmatrix} \dot{q}_1 \\ \dot{q}_2 \end{bmatrix} = \mathbf{T}_{mq}^{-1} \begin{bmatrix} \dot{\theta}_A \\ \dot{\theta}_B \end{bmatrix} = \begin{bmatrix} \frac{1}{2 G_p} & \frac{1}{2 G_p} \\ \frac{1}{2 G_r} & -\frac{1}{2 G_r} \end{bmatrix} \begin{bmatrix} \dot{\theta}_A \\ \dot{\theta}_B \end{bmatrix}$$

* **Torque Duality & Virtual Work:**
  By the principle of virtual work, motor output torques map to joint torques via the transpose $\boldsymbol{\tau}_q = \mathbf{T}_{mq}^T \boldsymbol{\tau}_m$:
  $$\begin{bmatrix} \tau_{q1} \\ \tau_{q2} \end{bmatrix} = \begin{bmatrix} G_p & G_p \\ G_r & -G_r \end{bmatrix} \begin{bmatrix} \tau_A \\ \tau_B \end{bmatrix} = \begin{bmatrix} G_p (\tau_A + \tau_B) \\ G_r (\tau_A - \tau_B) \end{bmatrix}$$
  Both motors combine their full stall torque into the primary axis (pure pitch: $V_A = V_B \implies \tau_1 = 2 G_p \tau_m$) while differentially sharing roll torque (pure roll: $V_A = -V_B \implies \tau_2 = 2 G_r \tau_m$).

* **Effective Reflected Inertia Matrix:**
  Rotor inertias reflect through $\mathbf{T}_{mq}$ onto the joint space as a full $2\times 2$ inertia tensor:
  $$\mathbf{M}_{\text{eff}} = \mathbf{T}_{mq}^T \begin{bmatrix} J_A & 0 \\ 0 & J_B \end{bmatrix} \mathbf{T}_{mq} = \begin{bmatrix} G_p^2 (J_A + J_B) & G_p G_r (J_A - J_B) \\ G_p G_r (J_A - J_B) & G_r^2 (J_A + J_B) \end{bmatrix}$$
  For identical motors ($J_A = J_B = J_{\text{rotor}}$), the off-diagonal inertial cross-coupling vanishes ($\mathbf{M}_{\text{eff}} = \text{diag}(2 G_p^2 J_{\text{rotor}}, 2 G_r^2 J_{\text{rotor}})$), but the reflected rotor inertia dominates Jolt's geometric link inertia by $> 30\times$.

* **Physics Integration & Velocity-Targeted Motor Mode:**
  Because the reflected inertia $M_{\text{eff}}$ vastly exceeds Jolt CAD link inertias ($I_{\text{CAD}} \approx 0.00125\text{ kg}\cdot\text{m}^2$ vs $M_{\text{eff}} \approx 0.042\text{ kg}\cdot\text{m}^2$), open-loop joint torque injection (`AddTorque`) leads to numerical divergence and high-frequency velocity explosion ($> 70,000^\circ/\text{s}$). `DifferentialMechanismSystem` solves this unconditionally by:
  1. Evaluating back-EMF damping: $D_{\text{bemf}} = \mathbf{T}_{mq}^T \text{diag}\left(\frac{k_t k_b}{R \eta}\right) \mathbf{T}_{mq}$.
  2. Inverting the semi-implicit system matrix: $\mathbf{A} = \frac{1}{\Delta t} \mathbf{M}_{\text{eff}} + D_{\text{bemf}} + \text{diag}(b_{\text{visc}})$.
  3. Computing stable target joint velocities: $\dot{\mathbf{q}}^{t+\Delta t} = \dot{\mathbf{q}}^t + \mathbf{A}^{-1} \boldsymbol{\tau}_{\text{net}}$.
  4. Driving both Jolt hinges using `JointMotorMode::Velocity` with maximum torque clamped to the stator current limit ($\tau_{\text{stator\_limit}}$).

* **Friction & Backdrive Calibration:**
  * **Breakaway Voltage:** Measure the minimum breakaway voltage $V_{\text{break}}$ under pure pitch ($V_A = V_B$) and pure roll ($V_A = -V_B$):
    $$\tau_{c,\text{pitch}} \approx 2 G_p \eta \tau_{\text{stall}} \left(\frac{V_{\text{break, pitch}}}{12.0}\right), \quad \tau_{c,\text{roll}} \approx 2 G_r \eta \tau_{\text{stall}} \left(\frac{V_{\text{break, roll}}}{12.0}\right)$$
  * Configure `coulombFriction: [tau_pitch, tau_roll]` and `viscousDamping: [b_pitch, b_roll]` directly in `sidecar.json`.

---

#### 1. Step-by-Step `sidecar.json` Configuration Recipes

##### Recipe A: 2-DOF Symmetric Bevel Wrist (`"differentialType": "symmetric_bevel"`)
For differential wrists where two stationary motors drive pitch and roll through an epicyclic bevel cluster:

```json
{
  "name": "wrist_differential",
  "role": "differential",
  "differentialType": "symmetric_bevel",
  "targetJoints": [
    "arm_wrist_pitch_hinge",
    "arm_wrist_roll_hinge"
  ],
  "gearRatios": [ 45.0, 30.0 ],
  "efficiency": 0.92,
  "coulombFriction": [ 0.35, 0.20 ],
  "viscousDamping": [ 0.05, 0.03 ],
  "statorCurrentLimit_A": 60.0,
  "supplyCurrentLimit_A": 40.0,
  "motorPreset": "KrakenX44",
  "controllers": [
    {
      "vendor": "CTRE_TalonFX",
      "canId": 15,
      "canBus": "canivore",
      "inverted": false,
      "role": "motor_a"
    },
    {
      "vendor": "CTRE_TalonFX",
      "canId": 16,
      "canBus": "canivore",
      "inverted": false,
      "role": "motor_b"
    }
  ]
}
```

* **`targetJoints`**: Must list exactly two revolute joints declared in `manifest.json`: `[pitchJoint, rollJoint]`.
* **`gearRatios`**: Total reductions from motor rotors to physical joint output shafts: `[Gp, Gr]`. Includes both the internal bevel gear ratio and any external planetary or belt stages.
* **`controllers`**: Exactly two controllers. Motor A drives Pitch ($+$) and Roll ($+$). Motor B drives Pitch ($+$) and Roll ($-$).

##### Recipe B: Custom Coupling Matrix & CoreXY Gantry (`"differentialType": "custom_matrix"`)
For CoreXY belt gantries, planar coupled arms, or asymmetric bevel differentials:

```json
{
  "name": "gantry_corexy",
  "role": "differential",
  "differentialType": "custom_matrix",
  "targetJoints": [
    "gantry_x_slider",
    "gantry_y_slider"
  ],
  "couplingMatrix": [
    [  52.493,  52.493 ],
    [  52.493, -52.493 ]
  ],
  "efficiency": 0.95,
  "coulombFriction": [ 0.40, 0.40 ],
  "viscousDamping": [ 0.08, 0.08 ],
  "statorCurrentLimit_A": 50.0,
  "supplyCurrentLimit_A": 35.0,
  "motorPreset": "NEOVortex",
  "controllers": [
    {
      "vendor": "REV_SparkMax",
      "canId": 17,
      "canBus": "rio",
      "inverted": false,
      "role": "motor_a"
    },
    {
      "vendor": "REV_SparkMax",
      "canId": 18,
      "canBus": "rio",
      "inverted": false,
      "role": "motor_b"
    }
  ]
}
```

* **`couplingMatrix`**: Explicit $2 \times 2$ transformation matrix $\mathbf{T}_{mq}$ where row 0 maps joint velocity to Motor A ($\omega_{mA} = T_{11}\dot{q}_1 + T_{12}\dot{q}_2$) and row 1 maps joint velocity to Motor B ($\omega_{mB} = T_{21}\dot{q}_1 + T_{22}\dot{q}_2$).
* **Flexible Friction & Damping**: `coulombFriction` and `viscousDamping` accept either an array of two values `[joint1, joint2]` or a single scalar applied identically to both axes.

---

#### 2. Robot Code Control Architecture & Mixing Recipes (WPILib / Phoenix 6 / REVLib)

In `FRCBananaSim`, differential mechanisms communicate seamlessly over the HALSim bridge (shared-memory extension precision path, WebSocket fallback). Your robot code declares two normal motor controllers (e.g., `TalonFX` CAN 15 and CAN 16) and uses standard kinematics without any special simulation hooks:

##### A. Open-Loop Voltage / Duty Cycle Control
To control pitch and roll independently:
* **Pitch Authority:** Apply equal voltage to both motors ($V_A = V_{\text{pitch}}, V_B = V_{\text{pitch}}$).
* **Roll Authority:** Apply differential voltage to both motors ($V_A = V_{\text{roll}}, V_B = -V_{\text{roll}}$).
* **Simultaneous Motion Mixing:**
  $$V_A = V_{\text{pitch}} + V_{\text{roll}}, \qquad V_B = V_{\text{pitch}} - V_{\text{roll}}$$

```cpp
// C++ WPILib Subsystem Example (Phoenix 6)
void WristSubsystem::SetPitchAndRollVoltage(units::volt_t pitchVolts, units::volt_t rollVolts)
{
    units::volt_t vA = pitchVolts + rollVolts;
    units::volt_t vB = pitchVolts - rollVolts;

    // Apply voltages directly to both differential actuators
    m_motorA.SetControl(ctre::phoenix6::controls::VoltageOut{vA});
    m_motorB.SetControl(ctre::phoenix6::controls::VoltageOut{vB});
}
```

##### B. Closed-Loop Position & Motion Magic Control
To drive the wrist to target joint angles $(\theta_p, \theta_r)$, map the desired joint coordinates to motor rotor targets using the forward kinematic matrix:
$$\theta_{mA} = G_p \theta_p + G_r \theta_r, \qquad \theta_{mB} = G_p \theta_p - G_r \theta_r$$

Command both motors using `PositionVoltage` or `MotionMagicVoltage`:
```cpp
void WristSubsystem::SetJointTargets(units::radian_t targetPitch, units::radian_t targetRoll)
{
    // Convert radians to motor rotor rotations
    units::turn_t rotorTargetA = (kGearRatioPitch * targetPitch + kGearRatioRoll * targetRoll) / (2.0 * std::numbers::pi);
    units::turn_t rotorTargetB = (kGearRatioPitch * targetPitch - kGearRatioRoll * targetRoll) / (2.0 * std::numbers::pi);

    m_motorA.SetControl(ctre::phoenix6::controls::MotionMagicVoltage{rotorTargetA});
    m_motorB.SetControl(ctre::phoenix6::controls::MotionMagicVoltage{rotorTargetB});
}
```

##### C. Reading Joint Telemetry from Motor Telemetry
To recover physical joint angles from the motor rotor feedback:
$$\theta_p = \frac{\theta_{mA} + \theta_{mB}}{2 G_p}, \qquad \theta_r = \frac{\theta_{mA} - \theta_{mB}}{2 G_r}$$

---

#### 3. Absolute Encoder (`CANcoder`) Integration on Differential Joints

Because motor rotors can exhibit mechanical backlash, belt stretch, or zero-position drift across boots, competitive robots mount external absolute encoders (`CANcoder`) directly on the physical Pitch and Roll output shafts.

##### How to Configure in `sidecar.json`:
Add entries in the `"sensors"` array targeting the physical joints:

```json
{
  "name": "wrist_pitch_cancoder",
  "type": "cancoder",
  "canId": 15,
  "canBus": "canivore",
  "targetJoint": "arm_wrist_pitch_hinge",
  "magnetOffset_rot": 0.125
},
{
  "name": "wrist_roll_cancoder",
  "type": "cancoder",
  "canId": 16,
  "canBus": "canivore",
  "targetJoint": "arm_wrist_roll_hinge",
  "magnetOffset_rot": 0.0
}
```

* **Ground-Truth Tracking:** `SensorSystem` measures the physical Jolt joint angles directly, applies `magnetOffset_rot`, and dispatches `<rawPosition` and `<velocity` to CTRE `CANcoder` `SimDevice` frames.
* **Robot Code Integration:** In robot code, read `wristPitchCANcoder.getAbsolutePosition()` and `wristRollCANcoder.getAbsolutePosition()` at startup to seed the motor rotor positions, or configure the `TalonFX` to use `FeedbackSensorSourceValue::RemoteCANcoder` for direct closed-loop joint tracking.

---

#### 4. Interactive Visual Testing in the Playground (`PlaygroundScene.cpp`)

`FRCBananaSim` includes a dedicated interactive visual testbed for differential mechanisms in [`PlaygroundScene.cpp`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Playground/PlaygroundScene.cpp). This lets you verify kinematic isolation, observe torque summation, and tune friction before connecting external robot code:

1. **Launch Playground Scene:**
   * Launch `FRCBananaSim` and select the **Playground** scene from the scene selector or startup configuration.
2. **Test Manual Voltage Sliders:**
   * Switch the control mode to **Manual Sliders**.
   * Drag the **Motor A Voltage** and **Motor B Voltage** sliders ($-12\text{ V}$ to $+12\text{ V}$):
     * **Pure Pitch Test:** Set Slider A = $+6.0\text{ V}$, Slider B = $+6.0\text{ V}$. The wrist should pitch up or down smoothly with zero roll angle deflection ($|\theta_{\text{roll}}| < 10^{-5}\text{ rad}$).
     * **Pure Roll Test:** Set Slider A = $+6.0\text{ V}$, Slider B = $-6.0\text{ V}$. The wrist tool should roll with zero pitch axis movement.
     * **Deceleration & Dynamic Braking:** Snap sliders to $0.0\text{ V}$ or reverse instantly from $+12\text{ V}$ to $-12\text{ V}$. Verify that velocity-targeted motor mode brings the wrist to a stable stop without numerical vibration or exploding velocities.
3. **Automated Diagnostic Modes:**
   * Select **Pure Pitch Sine Wave** or **Pure Roll Sine Wave** to drive the actuators with an automated oscillating waveform ($f = 0.75\text{ Hz}, V_{\text{mag}} = 6.0\text{ V}$).
   * Use **Step Response** and **Frequency Sweep** to inspect mechanical response times and verify decoupling across operating frequencies.
4. **Inspect Live Telemetry Readouts:**
   * **Joint Coordinates:** Displays current physical Pitch and Roll angles in degrees and angular velocities in $\text{deg/s}$.
   * **Delivered Tau:** Displays the net torque delivered to Jolt constraints ($\tau_{\text{pitch}}$ and $\tau_{\text{roll}}$), confirming constructive torque summation ($2 G_p \tau_m$).
   * **Actuator Telemetry:** Displays uncoupled motor rotor speeds (RPM), stator currents ($I_{\text{stator}}$ in Amps), and terminal voltages ($V$).
5. **Live Transmission & Friction Calibration:**
   * Open the **Transmission & Friction Tuning** collapsing header in ImGui.
   * Adjust **Gear Ratio Pitch**, **Gear Ratio Roll**, **Efficiency ($\eta$)**, **Coulomb Pitch [Nm]**, and **Coulomb Roll [Nm]** in real time until simulation behavior matches your bench measurements.
   * Copy the finalized parameters directly into your robot's `sidecar.json`.

### G. Total Gear Ratio Formula & Reflected Rotor Inertia
Whenever configuring a mechanism, the `"gearRatio"` field must represent the **TOTAL overall mechanical reduction** from the motor rotor to the joint output shaft:

$$G_{\text{total}} = G_{\text{gearbox}} \times G_{\text{external}} = G_{\text{gearbox}} \times \left(\frac{N_{\text{driven}}}{N_{\text{driver}}}\right)$$

*Example:* A $10:1$ planetary gearbox driving a 16T to 32T chain reduction ($2:1$) has a total reduction of $G = 10 \times 2 = \mathbf{20.0}$.

> [!WARNING]
> **Why forgetting external sprockets/gears breaks simulation physics:**  
> 1. **Output Torque:** Joint stall torque scales directly with reduction: $\tau_{\text{out}} = G \eta \tau_{\text{motor}}$. Omitting a 2:1 external reduction cuts your available joint torque in half, causing arms or elevators to stall.  
> 2. **Reflected Rotor Inertia:** The rotational inertia of the motor rotor reflects onto the joint scaled by **$G^2$**: $J_{\text{reflected}} = J_{\text{rotor}} \cdot G^2$. If you enter 10 instead of 20, the simulator calculates **$4\times$ less inertia** than the real robot, causing violent numerical PID oscillations that do not exist on the real robot!

### H. Multi-Joint Power Coupling Recipes & Dual-Motor Setup
When a single motor drives multiple joints via chains, belts, cables, or cross-shafts, power the primary joint in `"mechanisms"` and define the transmission in `"couplings"`:

#### Recipe 1: Parallel Intake / Cross-Shaft (1 Motor, 2 Arms)
```json
{
  "name": "intake_cross_shaft",
  "type": "power_coupling",
  "powerCoupling": {
    "transmissionType": "chain",
    "masterJoint": "left_intake_pivot",
    "slaveJoint": "right_intake_pivot",
    "ratio": 1.0,
    "inverted": false,
    "efficiency": 0.95,
    "backlashRad": 0.003
  }
}
```

#### Recipe 2: Horizon-Leveling Wrist Chain
```json
{
  "name": "shoulder_to_wrist_leveling",
  "type": "power_coupling",
  "powerCoupling": {
    "transmissionType": "chain",
    "masterJoint": "arm_shoulder_hinge",
    "slaveJoint": "arm_wrist_hinge",
    "ratio": 1.0,
    "inverted": true,
    "efficiency": 0.92,
    "backlashRad": 0.005
  }
}
```

#### Recipe 3: Dual-Motor Single-Joint Setup (Leader / Follower)
When two motors power a single mechanism shaft (e.g. dual Krakens on an elevator or arm), define **one mechanism entry** targeting the shared joint and put both motors in `"controllers"`:
```json
{
  "name": "elevator_drive",
  "role": "elevator",
  "targetJoint": "elevator_stage1_slider",
  "motorPreset": "KrakenX60",
  "gearRatio": 9.0,
  "controllers": [
    { "vendor": "CTRE_TalonFX", "canId": 10, "canBus": "canivore", "inverted": false, "role": "leader" },
    { "vendor": "CTRE_TalonFX", "canId": 11, "canBus": "canivore", "inverted": true,  "role": "follower" }
  ]
}
```

### I. The Actuation & Coupling Decision Matrix
Use this cheat sheet to choose how to configure any mechanism:

| Physical Mechanism Reality | What to use in CAD & `sidecar.json` |
| :--- | :--- |
| **1 Motor $\to$ 1 Joint**<br>*(e.g., standard single-joint arm, turret)* | **Standard 1-DOF Mechanism**<br>• `"role": "arm"` in `"mechanisms"` with `"targetJoint"`.<br>• 1 controller in `"controllers"`. |
| **2 Motors $\to$ 1 Joint**<br>*(e.g., dual Krakens on 1 elevator or arm shaft)* | **Standard 1-DOF Mechanism with 2 Controllers**<br>• `"targetJoint": "elevator_stage1_slider"`.<br>• 2 controllers in `"controllers"` (`leader` + `follower`). |
| **1 Motor $\to$ Multiple Joints**<br>*(e.g., cross-shaft driving left/right intake arms, leveling chain)* | **1 Mechanism + Power Coupling**<br>• Power primary joint in `"mechanisms"`.<br>• Connect secondary joint in `"couplings"` (`"power_coupling"`). |
| **2 Motors $\to$ 2 Coupled Joints**<br>*(e.g., differential wrist [pitch+roll], CoreXY gantry)* | **2-DOF Differential Mechanism**<br>• `"role": "differential"` in `"mechanisms"`.<br>• `"targetJoints": [joint1, joint2]`.<br>• `"controllers": [motorA, motorB]`. |
| **2 Motors $\to$ 2 Independent Joints**<br>*(e.g., Shoulder motor + separate Wrist motor)* | **2 Independent Mechanisms**<br>• 2 separate blocks in `"mechanisms"`.<br>• Each has its own `"targetJoint"` and its own CAN ID. |
| **Servo $\to$ Arm, Wrist, or Elevator**<br>*(e.g., camera pan/tilt, intake deploy, miniature lift)* | **Servo-Actuated Mechanism**<br>• `"actuatorType": "servo"` in mechanism definition.<br>• Target joint name in `"targetJoint"`.<br>• Servo specs & PWM channel in `"servo"`. |
| **Dual Servos $\to$ Differential Wrist**<br>*(e.g., FTC pitch/roll wrist)* | **2-DOF Differential Dual-Servo Mechanism**<br>• `"role": "differential"`, `"actuatorType": "servo"`.<br>• `"targetJoints": [pitchJoint, rollJoint]`.<br>• Configured via `"servoA"` and `"servoB"` blocks. |
| **Servos $\to$ Swerve Steer and/or Drive**<br>*(e.g., FTC miniature swerve drivetrain)* | **Servo-Actuated Swerve Drivetrain**<br>• `"steerActuatorType": "servo"`, `"driveActuatorType": "servo"`.<br>• Preset in `"steerServoPreset"` / `"driveServoPreset"`.<br>• PWM channels mapped per module. |

---

### J. Servo-Driven Mechanisms & Swerve Modules (FTC & FRC)

`FRCBananaSim` supports using standard RC or smart servos instead of DC brushless motors for:
1. **Arm & Wrist Pivots (`role: arm`, `role: wrist`)**: Rotational joints actuated by position-controlled or continuous servos.
2. **2-DOF Differential Mechanisms (`role: differential`)**: Coupled pitch/roll wrists powered by two servos with forward kinematics and reflected inertia.
3. **Linear Elevators (`role: elevator`)**: Rotary servo converted to linear motion via `drumRadius_m` and internal mechanical advantage.
4. **Swerve Modules (`swerve.steerActuatorType: "servo"` / `swerve.driveActuatorType: "servo"`)**: Azimuth rotation and wheel drive using high-torque continuous or positional servos (widely used in FTC miniature swerve drivetrains).

#### 1. Servo Configuration Recipes

##### Recipe A: 1-DOF Servo-Driven Intake Wrist / Arm
```json
{
  "name": "intake_deploy_servo",
  "role": "arm",
  "targetJoint": "intake_pivot_hinge",
  "actuatorType": "servo",
  "servo": {
    "preset": "GoBildaTorque",
    "pwmChannel": 0,
    "mode": "positional",
    "minPulseWidthUs": 500,
    "maxPulseWidthUs": 2500
  }
}
```

##### Recipe B: 2-DOF Differential Dual-Servo Wrist
```json
{
  "name": "wrist_differential_servo",
  "role": "differential",
  "differentialType": "symmetric_bevel",
  "targetJoints": [
    "arm_wrist_pitch_hinge",
    "arm_wrist_roll_hinge"
  ],
  "gearRatios": [ 1.0, 1.0 ],
  "actuatorType": "servo",
  "servoA": {
    "preset": "GoBildaTorque",
    "pwmChannel": 1,
    "mode": "positional"
  },
  "servoB": {
    "preset": "GoBildaTorque",
    "pwmChannel": 2,
    "mode": "positional"
  }
}
```

##### Recipe C: FTC Servo Swerve Module Drivetrain
```json
"swerve": {
  "steerActuatorType": "servo",
  "driveActuatorType": "servo",
  "steerServoPreset": "GoBildaTorque",
  "driveServoPreset": "GoBildaSpeed",
  "modules": [
    {
      "name": "FrontLeft",
      "location_m": [ 0.18, 0.18 ],
      "steerPwmChannel": 0,
      "drivePwmChannel": 4
    },
    {
      "name": "FrontRight",
      "location_m": [ 0.18, -0.18 ],
      "steerPwmChannel": 1,
      "drivePwmChannel": 5
    },
    {
      "name": "BackLeft",
      "location_m": [ -0.18, 0.18 ],
      "steerPwmChannel": 2,
      "drivePwmChannel": 6
    },
    {
      "name": "BackRight",
      "location_m": [ -0.18, -0.18 ],
      "steerPwmChannel": 3,
      "drivePwmChannel": 7
    }
  ]
}
```

#### 2. Supported Servo Presets

| Preset Name | Stall Torque | Max Free Speed | Range | Voltage | Common Use Case |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `"GoBildaTorque"` | $2.82\ \text{N}\cdot\text{m}$ ($400\ \text{oz}\cdot\text{in}$) | $5.23\ \text{rad/s}$ ($300^\circ/\text{s}$) | $5.235\ \text{rad}$ ($300^\circ$) | $6.0\ \text{V}$ | FTC swerve azimuth steering, heavy arms |
| `"GoBildaSpeed"` | $1.41\ \text{N}\cdot\text{m}$ ($200\ \text{oz}\cdot\text{in}$) | $10.47\ \text{rad/s}$ ($600^\circ/\text{s}$) | $5.235\ \text{rad}$ ($300^\circ$) | $6.0\ \text{V}$ | FTC swerve continuous drive wheels, intakes |
| `"GenericStandard"` | $0.686\ \text{N}\cdot\text{m}$ ($97\ \text{oz}\cdot\text{in}$) | $6.98\ \text{rad/s}$ ($400^\circ/\text{s}$) | $3.1415\ \text{rad}$ ($180^\circ$) | $6.0\ \text{V}$ | Standard FRC latch releases, camera gimbals |
| `"GenericMicro"` | $0.176\ \text{N}\cdot\text{m}$ ($25\ \text{oz}\cdot\text{in}$) | $10.47\ \text{rad/s}$ ($600^\circ/\text{s}$) | $3.1415\ \text{rad}$ ($180^\circ$) | $6.0\ \text{V}$ | Micro triggers, indicators |
| `"GenericContinuous"`| $0.49\ \text{N}\cdot\text{m}$ ($69\ \text{oz}\cdot\text{in}$) | $5.23\ \text{rad/s}$ ($50\ \text{RPM}$) | Continuous | $6.0\ \text{V}$ | Continuous feeding indexers |

---

### K. Physical Compliant Roller Mechanics & Ray-Cast Sensors

BananaSim models active intake rollers, flywheel shooters, and indexers using true physics compliance rather than artificial trigger boxes:
* **Dynamic Jolt Rigid Bodies:** Game elements remain dynamic rigid bodies inside Jolt Physics at all times.
* **Hunt-Crossley Compliant Contact (`RollerContactSystem`):** Penetration between rotating roller cylinders and game elements is resolved using Hunt-Crossley nonlinear spring-damper compliance:
  $$F_n = k_{\text{eff}} \delta^n (1 + \frac{3(1-e)}{2} \frac{\dot{\delta}}{v_{\text{app}}})$$
  * **Flywheels:** Treated with rigid wheels ($k_{\text{wheel}} = \infty$), so only the game piece foam/rubber compresses: $k_{\text{eff}} = k_{\text{piece}}$.
  * **Intakes:** Treated with compliant wheels in series with the game piece: $k_{\text{eff}} = \frac{k_{\text{piece}} k_{\text{wheel}}}{k_{\text{piece}} + k_{\text{wheel}}}$.
* **Newton's Third Law & Signed Motor Torques:** Normal and tangential forces exert equal and opposite reactions on the parent link body in Jolt, while the tangential grip force exerts a signed reaction load torque $\tau_{\text{load}} = ((\mathbf{R} \times \mathbf{F}_t) \cdot \hat{\mathbf{u}})$ on the mechanism motor.
* **Optical Ray-Cast Beam Breaks:** Optical beam break sensors cast true physical rays between `emitter_m` and `receiver_m` in Jolt Physics (`NarrowPhaseQuery::CastRay`) with 10 ms debouncing.

---

## 7. Master Configuration Dictionary for `robot_swerve.json` (Block 2)

This table lists every single property read by `RobotSpawner` and `SwerveDrivetrainConfig`:

| JSON Key | C++ Struct Target | Unit | Description & Calibration Source |
| :--- | :--- | :--- | :--- |
| **`chassis.mass_kg`** | `ChassisParams::mass` | $\text{kg}$ | Total robot mass with battery & bumpers (from scales). |
| **`chassis.width_m`** | `ChassisParams::dimensions.y` | $\text{m}$ | Frame width (lateral span). |
| **`chassis.length_m`** | `ChassisParams::dimensions.x` | $\text{m}$ | Frame length (longitudinal span). |
| **`chassis.height_m`** | `ChassisParams::dimensions.z` | $\text{m}$ | Chassis physical collision box height. |
| **`chassis.trackwidth_m`** | `SwerveChassisComponent::trackWidth` | $\text{m}$ | Lateral distance between left & right wheel centers. |
| **`chassis.wheelbase_m`** | `SwerveChassisComponent::wheelBase` | $\text{m}$ | Longitudinal distance between front & rear wheel centers. |
| **`chassis.cgHeight_m`** | `ChassisParams::centerOfMassHeight` | $\text{m}$ | Height of Center of Mass above carpet (from CAD). |
| **`chassis.cgOffset_m`** | `ChassisParams::centerOfMassOffset` | $\text{m}$ | `[dx, dy]` offset of Center of Mass from frame center. |
| **`chassis.inertiaTensor_kgm2`**| `ChassisParams::inertiaTensor` | $\text{kg}\cdot\text{m}^2$| $3\times3$ principal inertia matrix ($I_{xx}, I_{yy}, I_{zz}$). |
| **`chassis.friction`** | `RigidBodyComponent::friction` | — | Bumper/chassis contact friction against field obstacles. |
| **`battery.nominalVoltage_V`** | `BatteryModel::nominalVoltage` | $\text{V}$ | Open-circuit battery voltage (from Battery Beak). |
| **`battery.internalResistance_ohm`**| `BatteryModel::internalResistance` | $\Omega$ | Battery and power harness resistance (from Battery Beak). |
| **`battery.quiescentCurrent_A`**| `BatteryModel::quiescentCurrent` | $\text{A}$ | Robot idle current draw (electronics, radios, coprocessors). |
| **`battery.statorCurrentLimit_A`**| `BatteryModel::statorCurrentLimit`| $\text{A}$ | Motor controller stator current limit. |
| **`battery.supplyCurrentLimit_A`**| `BatteryModel::supplyCurrentLimit`| $\text{A}$ | Motor controller supply current limit. |
| **`battery.brownoutWarning_V`** | `BatteryModel::brownoutWarning` | $\text{V}$ | Voltage drop threshold triggering warning telemetry. |
| **`battery.brownoutCutoff_V`** | `BatteryModel::brownoutCutoff` | $\text{V}$ | roboRIO brownout voltage ($6.3\text{ V}$). |
| **`motors.drive.type`** | `DCMotorModel` factory | string | `"KrakenX60"`, `"KrakenX60FOC"`, `"Falcon500"`, `"NEO"`, etc. |
| **`motors.drive.gearRatio`** | `DCMotorModel::gearRatio` | ratio | Total drive reduction (motor rotations per wheel turn). |
| **`motors.drive.efficiency`** | `DCMotorModel::efficiency` | $0-1$ | Mechanical drivetrain transmission efficiency. |
| **`motors.steer.type`** | `DCMotorModel` factory | string | `"KrakenX44"`, `"KrakenX44FOC"`, `"Falcon500"`, `"NEO"`, etc. |
| **`motors.steer.gearRatio`** | `DCMotorModel::gearRatio` | ratio | Total steer reduction (motor rotations per azimuth turn). |
| **`motors.steer.efficiency`** | `DCMotorModel::efficiency` | $0-1$ | Steer module mechanical efficiency. |
| **`steerHousing.mass_kg`** | Housing inertia formula | $\text{kg}$ | Mass of rotating steer module column. |
| **`steerHousing.radius_m`** | Housing inertia formula | $\text{m}$ | Radius of rotating steer module column. |
| **`steerModule.steerHousingInertia_kgm2`**| `SteerParams::steerHousingInertia`| $\text{kg}\cdot\text{m}^2$| Direct override of steer rotational inertia. |
| **`steerModule.coulombFriction_Nm`** | `SteerParams::coulombFrictionTorque` | $\text{N}\cdot\text{m}$ | Coulomb friction torque opposing steer rotation. |
| **`steerModule.viscousDamping_Nms`** | `SteerParams::viscousDamping` | $\text{N}\cdot\text{m}\cdot\text{s}$ | Viscous damping opposing steer velocity. |
| **`driveModule.coulombFriction_Nm`** | `DriveParams::coulombFrictionTorque` | $\text{N}\cdot\text{m}$ | Coulomb friction torque in drive geartrain. |
| **`wheel.radius_m`** | `TireParams::wheelRadius` | $\text{m}$ | Radius of wheels accounting for tread wear. |
| **`wheel.width_m`** | `TireParams::wheelWidth` | $\text{m}$ | Tread contact width. |
| **`wheel.mass_kg`** | `TireParams::wheelMass` | $\text{kg}$ | Mass of one wheel and tread. |
| **`wheel.axleInertia_kgm2`** | `TireParams::wheelAxleInertia` | $\text{kg}\cdot\text{m}^2$| Rotational inertia of wheel around drive axle. |
| **`tire.mu_static`** | `TireParams::muStatic` | ratio | Static coefficient of friction on FRC carpet. |
| **`tire.mu_kinetic`** | `TireParams::muKinetic` | ratio | Kinetic/sliding coefficient of friction on FRC carpet. |
| **`tire.radialStiffness_Npm`** | `TireParams::radialStiffness` | $\text{N}/\text{m}$ | Vertical compliance rate of tire/tread ($120000\text{ N/m}$). |
| **`tire.radialDamping_Nspm`** | `TireParams::radialDamping` | $\text{N}\cdot\text{s}/\text{m}$ | Vertical damping rate of tire/tread ($1200\text{ N}\cdot\text{s/m}$). |
| **`tire.preSlide_m`** | `TireParams::preSlideDisplacement` | $\text{m}$ | Elastic deformation before full sliding slip ($0.001\text{ m}$). |
| **`tire.stribeckVelocity_mps`**| `TireParams::stribeckVelocity` | $\text{m}/\text{s}$| Velocity threshold transition between static & kinetic grip. |
| **`tire.loadSensitivityBeta`**| `TireParams::loadSensitivityBeta` | $1/\text{N}$ | Normal load sensitivity coefficient ($0.08$). |
| **`tire.rollingResistance`** | `TireParams::rollingResistance` | ratio | Dimensionless rolling resistance factor ($0.015$). |
| **`tire.lateralFrictionRatio`**| `TireParams::lateralFrictionRatio`| ratio | Lateral grip scale factor relative to longitudinal ($1.0$). |
| **`modules[i].name`** | `SwerveModuleConfig::name` | string | Identifier (`"FrontLeft"`, `"FrontRight"`, etc.). |
| **`modules[i].location_m`** | `SwerveModuleConfig::locationOnChassis` | $\text{m}$ | `[X, Y]` coordinates relative to chassis center. |
| **`modules[i].driveCAN`** | `SwerveModuleConfig::driveCANId` | int | CAN ID of Talon FX drive motor. |
| **`modules[i].steerCAN`** | `SwerveModuleConfig::steerCANId` | int | CAN ID of Talon FX steer motor. |
| **`modules[i].canCoder`** | `SwerveModuleConfig::canCoderId` | int | CAN ID of steer absolute CANcoder. |

---

## 8. Master Configuration Dictionary for Schema v1 (`manifest.json` & `sidecar.json`) (Block 3)

### A. [`manifest.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/Reference2026/manifest.json) Keys

| JSON Key | C++ Struct Target | Unit | Description |
| :--- | :--- | :--- | :--- |
| **`schemaVersion`** | `RobotManifest::schemaVersion` | string | Must be `"1.0.0"`. |
| **`coordinateSystem`** | `RobotManifest::coordinateSystem` | string | Must be `"NWU"` ($+X$ Fwd, $+Y$ Left, $+Z$ Up). |
| **`links[i].name`** | `LinkDef::name` | string | Unique link identifier referenced by joints and sidecar. |
| **`links[i].isRoot`** | `LinkDef::isRoot` | bool | `true` for `"base_link"` (chassis root). |
| **`links[i].mass_kg`** | `LinkDef::mass_kg` | $\text{kg}$ | Link mass ($> 0$). |
| **`links[i].centerOfMass_m`** | `LinkDef::centerOfMass_m` | $\text{m}$ | Local `[x, y, z]` CoM in NWU; converted to Engine via `NWUToEnginePos`. |
| **`links[i].inertiaTensor_kgm2`** | `LinkDef::inertiaTensor` | $\text{kg}\cdot\text{m}^2$ | Full $3\times 3$ inertia tensor (`ixx, iyy, izz, ixy, ixz, iyz`) about CoM. |
| **`links[i].colliders[j]`** | `ColliderDef` | $\text{m}$ | Collision shape (`box`, `sphere`, `cylinder`, `capsule`), `origin_m`, `dimensions_m`, and `material`. Also drives procedural visual mesh generation. |
| **`joints[i].type`** | `JointDef::type` | string | `"revolute"`, `"prismatic"`, `"continuous"`, or `"fixed"`. |
| **`joints[i].origin_m`** | `JointDef::origin_m` | $\text{m}$ | Joint anchor in parent link frame. |
| **`joints[i].axis`** | `JointDef::axis` | unit vec | Joint axis in NWU (`[0,0,1]` vertical slider, `[0,1,0]` pitching hinge). |
| **`joints[i].limits`** | `JointLimitsDef` | $\text{m}$ or $\text{rad}$ | `lower`, `upper`, `springFrequency_Hz` ($40\text{ Hz}$), `springDampingRatio` ($1.0$). |

### B. [`sidecar.json`](file:///C:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots/Reference2026/sidecar.json) Keys

| JSON Key | C++ Struct Target | Unit | Description |
| :--- | :--- | :--- | :--- |
| **`electrical.openCircuitVoltage_V`** | `ElectricalConfig::openCircuitVoltage_V` | $\text{V}$ | Nominal open-circuit battery voltage ($12.6\text{ V}$). |
| **`electrical.internalResistance_Ohm`** | `ElectricalConfig::internalResistance_Ohm` | $\Omega$ | Battery + main harness resistance ($0.023\ \Omega$). |
| **`electrical.servoRailVoltage_V`** | `ElectricalConfig::servoRailVoltage_V` | $\text{V}$ | Regulated servo bus voltage ($6.0\text{ V}$ default). |
| **`electrical.servoRailCurrentLimit_A`** | `ElectricalConfig::servoRailCurrentLimit_A` | $\text{A}$ | Regulated servo rail trip limit ($2.2\text{ A}$ default). |
| **`electrical.servoRailBuckEfficiency`** | `ElectricalConfig::servoRailBuckEfficiency` | ratio | Buck converter efficiency reflecting rail power to 12V bus ($0.88$ default). |
| **`swerve.*`** | `SwerveSidecarConfig` | SI | Motor presets, gear ratios, efficiencies, wheel radius, current limits, and 4 module `[x, y, z]` locations & CAN IDs. |
| **`swerve.steerActuatorType`** | `SwerveSidecarConfig::steerActuatorType` | string | `"dc_motor"` (default) or `"servo"`. |
| **`swerve.driveActuatorType`** | `SwerveSidecarConfig::driveActuatorType` | string | `"dc_motor"` (default) or `"servo"`. |
| **`swerve.steerServoPreset`** | `SwerveSidecarConfig::steerServoPreset` | string | Servo preset for steer azimuth (`"GoBildaTorque"`, `"GenericStandard"`). |
| **`swerve.driveServoPreset`** | `SwerveSidecarConfig::driveServoPreset` | string | Servo preset for continuous drive wheel (`"GoBildaSpeed"`). |
| **`swerve.modules[i].steerPwmChannel`** | `SwerveModuleConfig::steerPwmChannel` | int | PWM channel (0..15) when steer is servo-actuated. |
| **`swerve.modules[i].drivePwmChannel`** | `SwerveModuleConfig::drivePwmChannel` | int | PWM channel (0..15) when drive is servo-actuated. |
| **`mechanisms[i].role`** | `MechanismConfig::role` | string | `"elevator"`, `"arm"`, `"wrist"`, `"four_bar"`, `"flywheel"`, or `"differential"`. |
| **`mechanisms[i].actuatorType`** | `MechanismConfig::actuatorType` | string | `"dc_motor"` (default) or `"servo"`. |
| **`mechanisms[i].servo`** | `ServoConfig` | object | Preset, `pwmChannel` (0..15), `mode` (`"positional"` / `"continuous"`), and pulse limits. |
| **`mechanisms[i].servoA` / `servoB`** | `ServoConfig` | object | Dual servo configurations for differential wrists/mechanisms. |
| **`mechanisms[i].targetJoint`** | `MechanismConfig::targetJoint` | string | Target joint name in `manifest.json` (for 1-DOF mechanisms; or `"parentLink"` for flywheels). |
| **`mechanisms[i].targetJoints`** | `MechanismConfig::targetJoints` | array | Array of 2 target joint names in `manifest.json` for `"differential"` mechanisms (`[joint1, joint2]`). |
| **`mechanisms[i].differentialType`** | `MechanismConfig::differentialType` | string | Differential kinematic topology (`"symmetric_bevel"`, `"corexy"`, `"coupled_arm"`, or `"custom_matrix"`). |
| **`mechanisms[i].motorPreset`** | `MechanismConfig::motorPreset` | string | Motor type preset (`"KrakenX60"`, `"KrakenX44"`, `"NEO"`, etc.). |
| **`mechanisms[i].gearRatio`** | `MechanismConfig::gearRatio` | ratio | Single total gearbox reduction $G$ for 1-DOF mechanisms. |
| **`mechanisms[i].gearRatios`** | `MechanismConfig::gearRatios` | array | Array of 2 gear reductions (`[gearRatioPitch, gearRatioRoll]`) for differential mechanisms. |
| **`mechanisms[i].coulombFriction`** | `MechanismConfig::coulombFriction` | float/array | Single scalar Coulomb friction ($\text{N}\cdot\text{m}$ / $\text{N}$) for 1-DOF mechanisms, or array of 2 values `[pitch, roll]` for differential mechanisms. |
| **`mechanisms[i].viscousDamping`** | `MechanismConfig::viscousDamping` | float/array | Single scalar viscous damping ($\text{N}\cdot\text{m}\cdot\text{s}$) for 1-DOF mechanisms, or array of 2 values `[pitch, roll]` for differential mechanisms. |
| **`mechanisms[i].drumRadius_m`** | `MechanismConfig::drumRadius_m` | $\text{m}$ | Sprocket/drum pitch radius for linear elevators ($0.01905\text{ m}$). |
| **`mechanisms[i].springAssist`** | `SpringAssistConfig` | $\text{N}$ or $\text{N}\cdot\text{m}$ | `"constant_force"` (`force_N`), `"torsion"`, or `"cosine_gas"`. |
| **`mechanisms[i].controllers`** | `ControllerConfig` | — | Array of `vendor`, `canId`, `canBus`, `inverted`, and `role`. Number of controllers sets `motorCount` (length 2 for differential mechanisms: `[motor_a, motor_b]`). |
| **`couplings[i].type`** | `CouplingConfig::type` | string | `"elevator_cascade"`, `"elevator_continuous"`, `"four_bar_loop"`, or `"power_coupling"`. |
| **`sensors[i].type`** | `SensorConfig::type` | string | `"imu_pigeon2"`, `"cancoder"`, `"limit_switch"`, `"beam_break"`, `"analog_input"`, or `"laser_can"`. |
| **`bumpers.enabled`** | `BumperSidecarConfig::enabled` | bool | Toggle parametric FRC bumper colliders & mass ingestion. |
| **`bumpers.targetLink`** | `BumperSidecarConfig::targetLink` | string | Target chassis link for rigid bumper mounting (e.g. `"base_link"`). |
| **`bumpers.shape`** | `BumperSidecarConfig::shape` | string | Bumper collider topology: `"perimeter"` (4-sided frame), `"u_shape"` (3-sided with front cutout), or `"box"` (bounding box). |
| **`bumpers.width_m`** | `BumperSidecarConfig::width_m` | $\text{m}$ | Outer bumper width along Robot X-axis (Left-Right span). |
| **`bumpers.length_m`** | `BumperSidecarConfig::length_m` | $\text{m}$ | Outer bumper length along Robot Z-axis (Front-Back span). |
| **`bumpers.height_m`** | `BumperSidecarConfig::height_m` | $\text{m}$ | Bumper vertical height along Robot Y-axis (Standard FRC: $5.0\text{"} = 0.127\text{ m}$). |
| **`bumpers.thickness_m`** | `BumperSidecarConfig::thickness_m` | $\text{m}$ | Bumper wall thickness including plywood and foam noodles (Standard FRC: $3.25\text{"} = 0.08255\text{ m}$). |
| **`bumpers.cutoutWidth_m`** | `BumperSidecarConfig::cutoutWidth_m` | $\text{m}$ | Front intake opening cutout width along X-axis for `"u_shape"`. |
| **`bumpers.offset_m`** | `BumperSidecarConfig::offset_m` | $\text{m}$ | `[X, Y, Z]` mounting offset relative to target link origin (+X Right, +Y Up, +Z Front). |
| **`bumpers.mass_kg`** | `BumperSidecarConfig::mass_kg` | $\text{kg}$ | Total bumper assembly mass (FRC max limit: $15.0\text{ lbs} \approx 6.804\text{ kg}$). |
| **`bumpers.material`** | `BumperSidecarConfig::material` | string | Surface contact material key in `materials.json` (e.g. `"bumper_fabric"`). |
| **`bumpers.color`** | `BumperSidecarConfig::color` | string | Viewport visualization wireframe color (`"blue"`, `"red"`, `"black"`). |
| **`cameras[i]`** | `RobotCameraConfig` | object | Limelight/SystemCore/driver cameras: `name`, `enabled`, `cameraKind` (`limelight_hw`/`systemcore_usb`/`driver_usb`), `hardwarePreset`, `systemcoreUsbPort`, `ntTableName`, `parentLink`, `mountOffset_m` (NWU), `mountRotationQuat` (`[w,x,y,z]`), `targetFps`, `activePipeline`, `intrinsics`, `optics`, `pipelines[]`. Configure in the Sidecar Configurator CameraPanel — full guide: [Docs/LimelightGuide.md](LimelightGuide.md). |

---

## 9. Calibration Configurator Guide (`CalibrationConfigurator`, `BananaSimRecorder` & `/BananaSim` v3)

### A. Overview: Robot-Driven Recording, Passive Configurator

Calibration is **robot-driven**. C++ robot code registers every mechanism once with the header-only `BananaSimRecorder`, calls `recorder.Update()` in `RobotPeriodic()`, and writes each test as plain code in `TestPeriodic()`. Each Test-mode enable becomes one labeled recording that streams live over NT4 `/BananaSim` v3 to `CalibrationConfigurator`, which is a **passive listener**: it shows the mechanism check and recordings list, replays real vs. 1 kHz sim in 3D + plots, fits by sidecar role, and saves the `calibrated.json` overlay. It never commands motors — the only desktop-to-robot messages are back-fill / bundle-download requests for the most recent recording.

1. **Real Robot (Team # or Host `:5810`)**: Connect to the recorder stream, check the **mechanism check** (registered names/roles vs. the sidecar, report only — nothing is written to the sidecar), then enable Test mode on the robot. The recording appears live in the **recordings list**; on disable the configurator back-fills frame gaps, downloads and SHA-256-verifies the final bundle, saves `<robotDir>/calibration_runs/<label>_<utc>/` (`recording.json` + `frames.csv`), and optionally auto-fits.
2. **Embedded Simulated Robot (`127.0.0.1:5810` + HALSim SharedMemory / WebSocket `:3300`)**: Desktop season code using `BananaSimRecorder` streams over localhost NT exactly like a real robot, so tests can be rehearsed against the embedded engine before any real-robot logs exist.
3. **Past / Offline Recordings**: Load v3 recording folders from disk or archived v3 runs from the per-robot archive, compare **Real Log** vs **1 kHz Sim Replay** side-by-side in 3D + ImPlot, run **Joint Multi-Run Auto-Fit**, and use **Manual Comparison Mode** before saving `<robotDir>/calibrated.json`. Old v2 bundles are no longer loaded. `--fit-headless` accepts v3 recording folders.

> [!IMPORTANT]
> **Schema Immutability Rule:** `manifest.json` and `sidecar.json` are strictly **read-only** inputs during calibration, and global `FRCBananaSim/Resources/Config/materials.json` is never modified. All calibrated parameters and material overrides are written atomically to `<robotDir>/calibrated.json` (v2.0.0) with per-subsystem SHA-256 provenance digests so stale calibration overlays are automatically flagged if `sidecar.json` or `manifest.json` changes.

> [!WARNING]
> **Safety is robot code's job.** The recorder never commands motors and cannot stop them. There is no desktop preflight, heartbeat watchdog, FMS lockout of your test code, argument bounds, or position-limit auto-stop. Your `TestPeriodic()` code owns soft limits and stop conditions, exactly like teleop code. `SetSoftLimits()` only flags breaches in the recording and UI; it never enforces them.

> [!NOTE]
> **Java:** Java teams use the Java `BananaSimRecorder` mirror — same v3 protocol. The recorder targets WPILib / Phoenix 6 / REVLib **2026**.

---

### B. Registering Mechanisms & Writing Tests in Season Robot Code (C++)

Drop `BananaSimRecorder.h` + `BananaSimRecorderVersion.h` (and optionally `BananaSimRecorderCTRE.h` / `BananaSimRecorderREV.h` one-liner adapters) into your WPILib 2026 C++ robot project. See [Docs/RobotIntegration.md](RobotIntegration.md) for the complete drop-in guide; the shape is:

```cpp
// Robot.h
#include "BananaSimRecorder.h"
#include "BananaSimRecorderCTRE.h"
bs::BananaSimRecorder m_recorder{"Banana2027"};

// Robot.cpp — register every mechanism once, under sidecar names, before Start()
Robot::Robot() {
  m_recorder.AddBattery();
  bs::ctre::AddSwerve(m_recorder, "Swerve", m_drivetrain);  // CTRE drivetrain, one line
  bs::ctre::AddElevator(m_recorder, "Elevator", m_elevatorLead, {&m_elevatorFollow});
  bs::ctre::AddArm(m_recorder, "IntakePivot", m_leftPivot, {{&m_rightPivot, true}});
  m_recorder.SetPoseSource([this] { return m_drivetrain.GetState().Pose; });
  m_recorder.AddLimelight("limelight-front");
  m_recorder.Start();
}
void Robot::RobotPeriodic() { frc2::CommandScheduler::GetInstance().Run(); m_recorder.Update(); }

void Robot::TestInit() {
  m_recorder.SetTestLabel("elevator_quasistatic_up");
  m_recorder.SetActive({"Elevator"});
  m_t0 = frc::Timer::GetFPGATimestamp();
}
void Robot::TestPeriodic() {               // your test, your safety/soft limits
  auto t = (frc::Timer::GetFPGATimestamp() - m_t0).value();
  auto v = units::volt_t{std::min(0.5 * t, 6.0)};
  m_elevatorLead.SetVoltage(v);  // your soft limits here
}
```

- **Vendor adapters**: `BananaSimRecorderCTRE.h` / `BananaSimRecorderREV.h` are optional one-liner registration helpers for mechanisms on CTRE TalonFX / REV SparkMax/SparkFlex controllers: they read applied volts, currents, encoder position/velocity, and control mode/setpoint (main-thread snapshot) so you write no getter boilerplate. Use one when the mechanism runs on that vendor's controllers; skip it for custom/external sensors, servos, other vendors, or fused state, and write a `MechSample` getter instead — the core recorder works completely without either adapter (with/without examples in [Docs/RobotIntegration.md](RobotIntegration.md)). Adapters stream **raw motor rotations** (schema `unitKind: "motorRotations"`); the desktop converts to mechanism SI from the sidecar (`gearRatio`, plus `drumRadius_m` for elevators) before fitting/plotting, labeled, with a clear error if a sidecar value is missing. Hand-written getters are the fallback (custom sensors/servos/other vendors) and stream mechanism SI by default, or motor rotations with `SampleUnits::MotorRotations`.
- **Registration**: `AddBattery`, `AddSwerve`, `AddElevator`, `AddArm` (arm/hood/wrist/turret/four-bar), `AddFlywheel`, `AddRoller`, `AddDifferential`, `AddCoupling`, `AddLimelight`, `SetPoseSource`, `SetSoftLimits` — all before `Start()` (registering after `Start()` is rejected, because the schema hash must stay stable). Mechanism names must match sidecar mechanism names; the configurator's mechanism check flags unknown names and role mismatches.
- **Streaming**: everything registered is always streamed — 50 Hz in `Update()` while enabled, 10 Hz while disabled, opt-in `EnableHighRate(5_ms)` Notifier sampling up to 200 Hz (getters then run on the Notifier thread and must be thread-safe; the CTRE/REV adapters cache on the main thread). `SetActive({...})` (default: all) only marks what gets **fitted**; the fitter is chosen from the mechanism's sidecar role, not a test-type enum. Record both measured `appliedVolts` and `command` (mode + setpoint) — see replay input policy in §9C. Unknown values stream as NaN ("missing"), never as made-up zeros.
- **Test boundaries**: 1 Test-mode enable = 1 recording. `SetTestLabel()` in `TestInit` names it, else it auto-names `test_001`, `test_002`, … per boot; renameable in the configurator. `MarkEvent("hit top")` adds an optional timeline marker. Disabling finalizes a SHA-256-verified bundle (schema + all frames) that the desktop downloads as a safety net after back-filling live gaps; if robot code dies mid-test, the desktop finalizes from live frames on alive-timeout, marked unverified but still fittable.
- **FMS / event bandwidth**: while FMS is connected the recorder publishes state only (schema + `State` at ~2 Hz, no frames) unless robot code explicitly calls `SetStreamOnFms(true)` — recording at an event requires that deliberate opt-in. Frames still enter the RAM ring buffer (default 10 min at 50 Hz, `SetBufferSeconds()`). Back-fill/bundle transfers never run while FMS-enabled, and all desktop requests are ignored while FMS-enabled.
- **Vision pages**: registering a Limelight with `AddLimelight("limelight-front")` is what enables the configurator's Vision pages (its botpose/report channels stream with every frame); sidecar cameras alone do not create pages.

#### `/BananaSim` v3 Protocol Reference

| Topic | Type | Dir | Content |
| :--- | :--- | :--- | :--- |
| `/BananaSim/ProtocolVersion` | string, retained | R→D | `"3.0.0"` |
| `/BananaSim/Schema` | string JSON, retained | R→D | `{robotName, bootId, schemaHash, frameLayoutVersion, channelCount, mechanisms:[{name, kind, channels:[{key, unit, unitKind, index}]}], poseSource:{type, channels}, limelights:[{name, table, channels}], channels:[flat index/key/unit/unitKind/mechanism]}` |
| `/BananaSim/Frames` | raw, `sendAll`, pollStorage 1024 | R→D | 1..N frames per message (N > 1 in high-rate mode) |
| `/BananaSim/State` | string JSON, retained, on change + ~2 Hz | R→D | `{aliveCounter, mode, enabled, fms:{connected,event,matchType,matchNum,alliance}, streamOnFms, highRate, recording:{state: IDLE/RECORDING/READY, id, label, active[], firstSeq, lastSeq, bundleAvailable, bundleAcked, events[]}, bufferFirstSeq, nextSeq, softLimitFlags[], softLimitLatched[]}` |
| `/BananaSim/Request` | string JSON, `sendAll` | D→R | `{reqId, type: "BACKFILL" with ranges:[{fromSeq,toSeq}] / "REQUEST_BUNDLE" / "BUNDLE_ACK" with optional sha256, recordingId}` |
| `/BananaSim/Backfill` | raw, `sendAll` | R→D | Frames, same encoding as `Frames` |
| `/BananaSim/Transfer/Meta`, `/Transfer/Chunk` | string retained / raw `sendAll` | R→D | Final bundle metadata (incl. SHA-256, frame counts, `truncated`) + 16 KiB chunks |

Frame encoding (little-endian, 28-byte header + f32 values): `u16 magic 0xBA5E | u8 layoutVer (=1) | u8 flags (enabled, test, auto, teleop, fms, highRate) | u32 schemaHash | u32 seq (wraps; compare within a recording) | u32 recordingId (0 = not in a Test recording; high 16 bits from the random per-Start() boot id, low 16 a per-boot counter) | f64 fpgaTimeS (sample time — when the getters ran, never publish/arrival time) | f32 matchTimeS (NaN when no match) | f32 values[channelCount] (NaN = missing; order defined by Schema)`. Every `MechSample` expands to 7 channels: `appliedV, cmdMode, cmdDemand, pos, vel, statorA, supplyA`. Frames whose `schemaHash` does not match the current schema are rejected, so a retained schema from a previous boot/code version never matches new frames.

Bundle payload: `"BSB1" | u32 schemaJsonLen | schema JSON | u32 metaJsonLen | meta JSON | concatenated encoded frames`, transferred in 16-byte-header chunk frames (`u32 bundleSeq (= recordingId) | u32 chunkIndex | u32 numChunks | u32 payloadBytes | payload (≤16384 B)`); `Transfer/Meta` carries the SHA-256 of the whole payload, and a `BUNDLE_ACK` whose `sha256` does not match does not ack it. Request rules: only the most recent recording is honored, back-fill is capped at 2000 frames per request and one honored back-fill per 100 ms, bundle resends one per second, and requests are ignored while FMS-enabled. Nothing in the protocol can command motors, so the worst case for a bogus request is bounded bandwidth.

---

### C. Recordings, Fit Gates, Replay Input & Auto-Fit Workflow

1. **Recordings list & archive (`<robotDir>/calibration_runs/<label>_<utc>/`)**:
   - Each Test enable auto-creates an entry: `LIVE` badge while running, editable label (rename re-saves in place), active set, frame count, gap spans, bundle verified/unverified, finalized-by, fit-gate failures with reasons, and an **include in fit** checkbox. **Load for replay** loads it into the split-view; **Delete** is delete-to-backup under `calibration_runs/backups/` (never erased). Saved recordings are `recording.json` (meta, schema, gaps, events) + `frames.csv` (wide table: `t, seq, mode, <channel keys…>`), written atomically.
   - Archived-run backup/restore batches remain available for runs archived from v3 recordings; old v2 runs in the archive are ignored.
2. **Fit gates** (per recording, per mechanism, before fitting): excitation check (position/velocity/command actually spanned a usable range), saturation check (fraction of samples at current/voltage limits), and gap check (dropped spans inside the active window). Failing a gate flags the recording in the UI with the reason and excludes it from auto-fit — auto-fit never fits garbage silently — and **Override fit gates for this recording** re-includes it deliberately. `SetActive` default-all is fit candidacy, not a promise everything gets fitted.
3. **Replay input policy** (per mechanism, **Replay input**: `Auto` / `Applied V (measured, no re-sag)` / `Command`): both measured applied voltage and command (mode + setpoint) are recorded, and the configurator picks per fit. Recorded applied voltage already includes real battery sag, so applied-voltage replay drives it as-is and the fitter's battery model does not sag it a second time (clamping to bus voltage still applies as a sanity bound); command replay keeps the battery model, since a setpoint has no sag baked in. A closed-loop command (`PositionVoltage` / `VelocityVoltage` / `MotionMagic`) would replay as 0 V, so command replay warns; `Auto` (default) picks applied voltage when that channel exists and is not all NaN, or when the command mode is closed-loop, otherwise command. The fit report states which rule was used.
4. **Joint Multi-Run Auto-Fit & Holdout Validation**:
   - **Run Joint Multi-Run Auto-Fit** groups the recordings checked **include in fit** by active mechanism name and dispatches each group by sidecar role to the existing fitters (`FitElevator` / `FitArm` / `FitFlywheel` / `FitDifferential` / `FitCoupled` / `FitSwerve*` / `FitBattery`). For swerve, the sub-type (steer scrub / drive coast / full swerve) is inferred from which channels carry commands and can be overridden in the UI.
   - `StagedCalibrator` fits bounded MAP Levenberg-Marquardt with Huber robust loss (`huberDelta = 3.0`) across **all selected runs jointly**, leaving the trailing `25%` (`holdoutFraction = 0.25`) of each run as an out-of-sample check.
   - Review per-run RMS breakdown (`runId: before -> after`) and cross-run standard deviation (`spread`) plus Jacobi SVD condition number and parameter posterior uncertainty ($\sigma$) before accepting.
   - Reliability guidance still applies: fewer than 3 runs per mechanism is severely under-constrained, 5+ is recommended, 10+ gives tight uncertainty bands.

---

### D. Prior / Auto-Fit / Draft Manual Table & Manual Comparison Mode

1. **Persistent 3-Column Comparison Table**: Every parameter row shows **Prior** (from `sidecar.json` / `manifest.json`), **Auto-Fit** (with one-click `Use`), and interactive **Draft Manual** (with one-click `Discard` back to Prior). Hover any row for full description, allowed range, and quick-measure hint. The Prior column is an estimate, not a measurement; fitted values come from recordings.
2. **Manual Comparison Mode (A/B Verification)**:
   - Click **Enter Manual Comparison Mode** to snapshot the current candidate state as **Baseline-Sim**.
   - Adjust **Draft Manual** sliders; ImPlot overlays **Real Log (Cyan)**, **Baseline-Sim (Purple)**, and **Candidate-Sim (Gold)** simultaneously.
   - A live **green `CLOSER to Real (dRMS < 0)`** or **red `FARTHER from Real (dRMS > 0)`** badge reports exact RMS improvement or regression.
   - Click **Keep Manual Changes** to lock in improvements, or **Discard Manual Changes** to snap back cleanly.
3. **Atomic Save & Revert**: **Accept & Save calibrated.json** atomically writes `<robotDir>/calibrated.json` via a temp file; **Revert to Saved** restores the on-disk overlay.

---

### E. Complete Parameter Reference Dictionary (Every Modifiable Variable)

Every variable in `CalibrationParameterRegistry` appears in the Configurator right panel with its unit, allowed bounds, tooltip description, and quick-measure hint. Below is the complete reference with all **five required sections**: Plain-Language Meaning, Units & Allowed Range, Real-World Physical Effect, Simulation Effect & Failure Modes (Too Low vs Too High), and Practical Measurement / Auto-Fit Method (plus GUI location).

#### 1. Electrical & Battery (`Electrical & Battery` Page — `electrical.*`)
- **`electrical.openCircuitVoltageV`** (`V`, `[10.5, 13.8]`):
  1. *Meaning*: Resting unloaded battery terminal voltage.
  2. *Range*: $10.5$ to $13.8\text{ V}$.
  3. *Real Effect*: Shifts every open-loop speed and stall torque proportionally across all motors.
  4. *Too Low vs Too High*: Too low makes every mechanism sluggish and over-predicts brownouts; too high makes simulated acceleration and peak flywheel RPM faster than reality.
  5. *Measure & GUI*: Read DriverStation voltage while disabled for 5 s; auto-fit in `Electrical & Battery -> FitBattery`.
- **`electrical.internalResistanceOhm`** ($\Omega$, `[0.005, 0.120]`):
  1. *Meaning*: Combined series resistance of battery cells, breaker, Andersons, and wiring to PDB.
  2. *Range*: $0.005$ to $0.120\ \Omega$.
  3. *Real Effect*: Governs voltage sag $\Delta V = I R_{\text{int}}$ under heavy drive or elevator surges.
  4. *Too Low vs Too High*: Too low under-predicts voltage sag during sprints (robot holds impossible power); too high triggers premature brownout shutoffs and sluggish multi-motor transients.
  5. *Measure & GUI*: Battery Beak / Load Tester or step current draw ($\Delta V / \Delta I$); auto-fit in `Electrical & Battery`.
- **`electrical.quiescentCurrentA`** (`A`, `[0.1, 8.0]`):
  1. *Meaning*: Baseline bus draw from roboRIO, VRM, radio, Limelights/coprocessors, and CAN bus when idle.
  2. *Range*: $0.1$ to $8.0\text{ A}$.
  3. *Real Effect*: Sets continuous baseline drop even when motors are stopped.
  4. *Too Low vs Too High*: Too low misses idle sag; too high slightly inflates total bus current and heat-up droop.
  5. *Measure & GUI*: Read PDH/PDP total current with robot enabled and all motors at 0 V; edit in `Electrical & Battery`.
- **`electrical.brownoutWarningV`**, **`electrical.brownoutShutoffV`**, **`electrical.brownoutRecoveryV`** (`V`, `[5.5..8.5]`, `[5.0..7.5]`, `[6.0..10.5]`):
  1. *Meaning*: Voltage thresholds where brownout warnings trigger, motors shut off, and power recovers.
  2. *Range*: Warning $5.5\text{--}8.5\text{ V}$, Shutoff $5.0\text{--}7.5\text{ V}$, Recovery $6.0\text{--}10.5\text{ V}$.
  3. *Real Effect*: Determines exact timing of roboRIO stage-1/stage-2 brownout lockouts under heavy load.
  4. *Too Low vs Too High*: Too low masks real-robot brownout stalls; too high falsely interrupts sprints.
  5. *Measure & GUI*: Use WPILib/roboRIO spec (`6.8 / 6.3 / 7.5 V`) unless using custom roboRIO brownout config; edit in `Electrical & Battery`.
- **`electrical.regulatedRailVoltageV`**, **`electrical.regulatedRailCurrentLimitA`**, **`electrical.regulatedRailEfficiency`**:
  1. *Meaning*: 6V/5V buck converter rail voltage (`[3.0, 9.0] V`), current limit (`[0.5, 15.0] A`), and buck efficiency (`[0.40, 1.00]`).
  2. *Real Effect*: Controls servo speed/torque ceiling and how servo current load reflects back onto the 12V battery.
  3. *Too Low vs Too High*: Too low starves servo actuators; too high hides servo stall brownouts.
  4. *Measure & GUI*: Measure 6V rail with voltmeter + REV SPM / roboRIO datasheet (`6.0 V, 2.2 A, 0.88`); edit in `Electrical & Battery`.

#### 2. Swerve Steering (`Swerve: Steering` Page — `swerve.steer.*`)
- **`swerve.steer.coulombFrictionTorqueNm`** (`Nm`, `[0.0, 15.0]`):
  1. *Meaning*: Constant dry friction torque resisting azimuth rotation in bearings and bevel gears.
  2. *Real Effect*: Creates deadband/stiction before wheel azimuth starts turning and adds steady torque loss.
  3. *Too Low vs Too High*: Too low makes steer snap too sharply with zero deadband; too high delays small angle corrections.
  4. *Measure & GUI*: Torque wrench turn-away torque $\times G_{\text{steer}}$ OR ramp voltage until azimuth moves; auto-fit in `Swerve: Steering` (lifted off ground first!).
- **`swerve.steer.viscousDampingNmsPerRad`** (`Nms/rad`, `[0.0, 5.0]`):
  1. *Meaning*: Speed-proportional resistive torque ($\tau = b \omega$) inside seals and grease.
  2. *Real Effect*: Caps peak steer angular velocity and damps overshoot.
  3. *Too Low vs Too High*: Too low overshoots/oscillates fast azimuth snaps; too high sluggishly caps steer slew rate.
  4. *Measure & GUI*: Compare steady-state free speed at $6\text{ V}$ and $12\text{ V}$; auto-fit in `Swerve: Steering`.
- **`swerve.steer.housingInertiaKgM2`** ($\text{kg}\cdot\text{m}^2$, `[0.0005, 0.25]`):
  1. *Meaning*: Rotational inertia of swerve fork + wheel about the vertical steer kingpin axis.
  2. *Real Effect*: Governs initial angular acceleration ($\alpha = \tau / J$) on step steer commands.
  3. *Too Low vs Too High*: Too low makes simulated steer accelerate unrealistically fast; too high lags fast transients.
  4. *Measure & GUI*: CAD inertia about Z-axis (`manifest.json`) or step-response fit in `Swerve: Steering`.
- **`swerve.steer.scrubEffectiveRadiusM`** (`m`, `[0.0, 0.08]`) & **`swerve.steer.scrubStaticToKineticRatio`** (`[0.5, 2.5]`):
  1. *Meaning*: Effective radius of contact patch resisting stationary twist on carpet, and breakaway static/kinetic scrub multiplier.
  2. *Real Effect*: Increases steer torque needed when pivoting stationary wheels on FRC carpet vs lifted in air.
  3. *Too Low vs Too High*: Too low under-predicts stationary steer sag/lag on carpet; too high locks modules at small errors on carpet.
  4. *Measure & GUI*: Compare lifted-air steer test vs on-carpet stationary scrub test in `Swerve: Steering`.
- **`swerve.steer.efficiency`** (`[0.40, 1.00]`):
  1. *Meaning*: Mechanical gearbox efficiency between steer motor rotor and fork output.
  2. *Too Low vs Too High*: Too low over-predicts current draw per unit torque; too high exaggerates available torque.
  3. *Measure & GUI*: Gearbox manufacturer rating ($0.85\text{--}0.95$); edit in `Swerve: Steering`.

#### 3. Swerve Driving & Tires (`Swerve: Driving & Tires` Page — `swerve.drive.*`, `swerve.tire.*`)
- **`swerve.drive.coulombFrictionTorqueNm`** (`Nm`, `[0.0, 20.0]`), **`viscousDampingNmsPerRad`** (`Nms/rad`, `[0.0, 8.0]`), **`efficiency`** (`[0.40, 1.00]`):
  1. *Meaning*: Drive gearbox dry friction, speed damping, and efficiency per wheel.
  2. *Too Low vs Too High*: Too low lets wheels spin freely too long during lifted coast-down; too high slows top speed and wastes battery current.
  3. *Measure & GUI*: Lifted wheels-in-air coast-down test -> auto-fit in `Swerve: Driving & Tires`.
- **`swerve.tire.rollingResistanceCoeff`** (`Crr`, `[0.001, 0.15]`):
  1. *Meaning*: Dimensionless hysteresis drag of rubber tread rolling on FRC carpet ($\tau_{rr} = C_{rr} N R$).
  2. *Too Low vs Too High*: Too low causes robot to coast much farther than real robot when disabled/neutral-coast; too high stops prematurely and inflates steady cruise current.
  3. *Measure & GUI*: Coast-down test on carpet from $3\text{ m/s}$ ($C_{rr} \approx a_{\text{decel}} / g$); auto-fit in `Swerve: Driving & Tires`.
- **`swerve.tire.muStatic`** (`[0.2, 2.5]`) & **`swerve.tire.muKinetic`** (`[0.15, 2.2]`):
  1. *Meaning*: Peak static tire-carpet grip coefficient before breakaway, and sustained kinetic grip while sliding.
  2. *Too Low vs Too High*: Too low causes early wheelspin under full-throttle launch and wide skidding turns; too high lets robot pull impossible pushing/braking forces without wheel slip.
  3. *Measure & GUI*: Pulling scale / pushing force ($F_{\max} / (mg)$) or full-throttle acceleration traction test in `Swerve: Driving & Tires`.
- **`swerve.tire.lateralFrictionRatio`** (`[0.4, 1.5]`), **`wheelRadiusM`** (`m`, `[0.025, 0.085]`), **`loadSensitivity`** (`[0.0, 0.5]`), **`stribeckVelocityMps`** (`m/s`, `[0.01, 1.0]`):
  1. *Meaning*: Cross-tread vs rolling-direction grip anisotropy (`lateralFrictionRatio`), effective loaded radius (`wheelRadiusM`, directly sets odometry $m/\text{rev}$), tire load-sensitivity exponent $\beta$, and Stribeck static->kinetic slip speed.
  2. *Too Low vs Too High*: Wrong `wheelRadiusM` directly skews driven distance vs encoder rotations; low `lateralFrictionRatio` makes high-speed cornering drift excessively; wrong `loadSensitivity` / `stribeckVelocityMps` alters breakaway snap under weight transfer.
  3. *Measure & GUI*: Measure loaded axle height or push robot $10\text{ m}$ and divide by wheel revolutions; edit/fit in `Swerve: Driving & Tires`.

#### 4. Flywheel & Shooter (`Shooter: <name>` Page — `mechanisms.<name>.*`)
- **`momentOfInertiaKgM2`** ($\text{kg}\cdot\text{m}^2$, `[1e-5, 0.5]`):
  1. *Meaning*: Total rotational inertia of shooter wheels, shafts, pulleys, and reflected rotor.
  2. *Too Low vs Too High*: Too low causes unrealistically instant spin-up and severe RPM droop per ball; too high makes spin-up sluggish.
  3. *Measure & GUI*: Step voltage spinup + free coast-down test in `Shooter` page (`FitFlywheel`).
- **`coulombFrictionTorqueNm`** (`Nm`, `[0.0, 5.0]`), **`viscousDampingNmsPerRad`** (`Nms/rad`, `[0.0, 0.5]`), **`efficiency`** (`[0.40, 1.00]`):
  1. *Meaning*: Constant bearing/belt drag, windage/grease damping at high RPM, and belt transmission efficiency.
  2. *Too Low vs Too High*: Too low predicts unrealistically slow coast-down; too high predicts faster slowdown and higher steady-state current than real shooter.
  3. *Measure & GUI*: High-RPM coast-down to zero (`coulomb` + `viscous`) & loaded steady-state current (`efficiency`) in `Shooter` page.
- **`gearRatio`** (`[0.1, 100.0]`):
  1. *Meaning*: Motor rotations per shooter wheel rotation (motor/wheel pulley ratio).
  2. *Measure & GUI*: Count pulley teeth ($N_{\text{wheel}} / N_{\text{motor}}$); match `sidecar.json` and tune only if pulley ratio changed.

#### 5. Intake (`Intake: <name>` Page — `mechanisms.<name>.*` + Grouped Child `rollers.<r>.*`)
- **`mechanisms.<name>.momentOfInertiaKgM2`**, **`coulombFrictionTorqueNm`**, **`viscousDampingNmsPerRad`**, **`efficiency`**:
  1. *Meaning*: Dedicated rotational inertia, dry bearing/belt friction, viscous drag, and transmission efficiency of the intake roller assembly (modeled separately from Shooter so intake calibration never overwrites shooter parameters).
  2. *Too Low vs Too High*: Wrong values mis-predict intake spin-up lag and belt stall current when capturing a game piece.
  3. *Measure & GUI*: Run open-loop intake spin-up + coast-down; tune in the dedicated `Intake: <name>` page.

#### 6. Child Rollers (`rollers.<name>.*`, Grouped Under Owning Intake / Shooter Page)
- **`rollers.<name>.complianceK`** (`N/m`, `[1000, 500000]`):
  1. *Meaning*: Effective radial compression spring stiffness between roller/tread + hood and the game piece.
  2. *Too Low vs Too High*: Too low lets balls pass right through the intake without enough pinch; too high causes violent bouncy ejection or stalling at tight compression.
  3. *Measure & GUI*: Press game piece into roller gap with luggage scale ($F / \Delta x$); tune on owning Intake/Shooter page with `Spawn Game Piece` in Live Sim Engine!
- **`rollers.<name>.frictionMu`** (`[0.05, 3.0]`):
  1. *Meaning*: Tangential surface grip coefficient transferring roller tangential speed into ball pull/launch velocity.
  2. *Too Low vs Too High*: Too low makes rollers slip on the ball cleanly instead of intaking; too high imparts instant full surface velocity even under light touch.
  3. *Measure & GUI*: Drag game piece against locked roller with scale ($\mu = F_{\text{slip}} / F_{\text{normal}}$); edit under `Child Roller` on Intake/Shooter page.
- **`rollers.<name>.restitutionE`** (`[0.0, 1.0]`):
  1. *Meaning*: Bounce factor (0 = dead stop, 1 = elastic rebound) when the game piece hits the spinning roller.
  2. *Too Low vs Too High*: Too low deadens impacts; too high makes balls bounce back out of the intake mouth instead of getting pulled in.
  3. *Measure & GUI*: Drop ball onto non-spinning roller and check rebound ratio $e = \sqrt{h_1/h_0}$; edit under `Child Roller`.
- **`rollers.<name>.speedRatio`** (`[0.05, 20.0]`):
  1. *Meaning*: Surface/roller shaft speed multiplier relative to the driving mechanism joint.
  2. *Measure & GUI*: Count stage belt pulley teeth ($N_{\text{motorPulley}} / N_{\text{rollerPulley}}$); edit under `Child Roller`.
- **`rollers.<name>.maxDiameterExpansionM`** (`m`, `[0.0, 0.05]`):
  1. *Meaning*: Maximum centrifugal outer diameter growth (e.g., `0.0127 m` = `+0.5 in`) reached at or above `expansionRefRadPerSec` via quadratic scaling ($\Delta r \propto \omega^2$).
  2. *Too Low vs Too High*: Too low misses high-RPM nip compression and surface-speed boost on compliant intake/shooter wheels; too high over-compresses balls or causes premature contact.
  3. *Measure & GUI*: Measure outer wheel diameter at operating RPM with a strobe/high-speed camera minus static diameter; configure in Sidecar Configurator (`Max Diameter Expansion`) or tune under `Child Roller`.
- **`rollers.<name>.expansionRefRadPerSec`** (`rad/s`, `[10.0, 2000.0]`):
  1. *Meaning*: Roller shaft angular velocity (in $\text{rad/s}$; `157.08 rad/s` = `1500 RPM`) at which full centrifugal diameter expansion is reached (`expansionRefRpm` in `sidecar.json`).
  2. *Measure & GUI*: Convert operating roller RPM to rad/s ($\text{RPM} \cdot \pi / 30$); edit under `Child Roller`.
- **`rollers.<name>.coreRadiusM`** (`m`, `[0.0, 0.15]`):
  1. *Meaning*: Solid impenetrable inner hub/axle radius inside compliant rollers (`0` auto-derives ~45% of outer radius). Prevents balls from phasing through the shaft during pileups or hard braking.
  2. *Measure & GUI*: Measure solid plastic hub / hex shaft sleeve radius inside compliant spokes or flaps; configure in Sidecar Configurator or `Child Roller`.

#### 7. Arm / Hood / Wrist / Turret / Four-Bar (`Arm / Joint: <name>` Page — `mechanisms.<name>.*`)
- **`effectiveInertiaKgM2`** ($\text{kg}\cdot\text{m}^2$, `[0.001, 25.0]`):
  1. *Meaning*: Combined arm link + end-effector inertia about pivot plus reflected rotor inertia.
  2. *Too Low vs Too High*: Too low causes overly twitchy/oscillatory closed-loop response; too high makes arm feel heavy and slow to reach setpoint.
  3. *Measure & GUI*: CAD inertia + $J_{\text{rotor}} G^2$, or sine-wave sweep fit (`FitArm`).
- **`gravityTorquePeakNm`** (`Nm`, `[0.0, 200.0]`) & **`comAngleOffsetRad`** (`rad`, `[-\pi, +\pi]`):
  1. *Meaning*: Maximum horizontal gravity torque ($m g L_{\text{CoM}}$) and angle offset where CoM sits horizontal ($\tau_{\text{grav}} = -\tau_{\text{peak}} \cos(\theta + \theta_{\text{offset}})$). Note: Turrets set peak $\approx 0$.
  2. *Too Low vs Too High*: Wrong values tilt hold voltage (`kG`), letting simulated arm droop when held horizontal or drift upward at zero volts.
  3. *Measure & GUI*: Hold arm steady at horizontal with closed-loop voltage ($k_G$) and read $\tau = k_T G I_{\text{hold}}$; auto-fit in Arm page.
- **`coulombFrictionTorqueNm`** (`Nm`, `[0.0, 40.0]`) & **`viscousDampingNmsPerRad`** (`Nms/rad`, `[0.0, 30.0]`):
  1. *Meaning*: Pivot/gearbox dry breakaway torque and velocity damping.
  2. *Measure & GUI*: Quasi-static slow ramp up/down hysteresis (`(V_up - V_down)/2` = Coulomb, velocity slope = viscous); auto-fit in Arm page.
- **`springStiffnessNmPerRad`** (`Nm/rad`, `[0.0, 150.0]`) & **`springZeroAngleRad`** (`rad`, `[-\pi, +\pi]`):
  1. *Meaning*: Counterbalance torsion/bungee/surgical-tubing spring rate and relaxed equilibrium angle.
  2. *Measure & GUI*: Move arm without power to rest angle (`springZeroAngleRad`), hang known weight at known angle to find Nm/rad slope.
- **`efficiency`** (`[0.3, 1.0]`) & **`gearRatio`** (`[1.0, 500.0]`):
  1. *Meaning*: Total transmission efficiency and overall gearbox reduction from motor to pivot.

#### 8. Elevator (`Elevator: <name>` Page — `mechanisms.<name>.*`)
- **`effectiveMassKg`** (`kg`, `[0.2, 80.0]`):
  1. *Meaning*: Moving carriage + stage inertial mass (plus cascade stage factor $\sum k^2 m_k$ and reflected rotor inertia).
  2. *Too Low vs Too High*: Too low accelerates upward too quickly on step voltage; too high lags upward response.
  3. *Measure & GUI*: Weigh moving carriage + stages + `J_rotor * G^2 / r^2` or fit step response in `Elevator` page.
- **`gravityScale`** (`[0.0, 2.0]`):
  1. *Meaning*: Effective gravity multiplier ($\sin(\theta_{\text{tilt}})$ for angled elevators, or `0` if fully constant-force counterbalanced).
  2. *Too Low vs Too High*: Too low under-predicts upward hold current and downward fall speed; too high stalls climbing.
  3. *Measure & GUI*: $\sin(\text{elevator angle from horizontal})$; fit with up+down slow sweep in `Elevator` page.
- **`staticFrictionN`** (`N`, `[0.0, 120.0]`), **`viscousDampingNsPerM`** (`N*s/m`, `[0.0, 200.0]`), **`drumRadiusM`** (`m`, `[0.008, 0.08]`), **`efficiency`** (`[0.3, 1.0]`), **`gearRatio`** (`[1.0, 200.0]`):
  1. *Meaning*: Linear rail/bearing stiction force, linear viscous drag, winch drum/sprocket pitch radius, efficiency, and gearbox reduction.
  2. *Measure & GUI*: Check up vs down slow hold force difference (`2 * F_static`) and divide measured travel by drum rotations (`2*pi*r = travel/rev`).

#### 9. Differential Mechanisms (`Differential: <name>` Page — `mechanisms.<name>.*`)
- **`coulombFrictionANm` / `coulombFrictionBNm`** (`Nm`, `[0.0, 25.0]`) & **`viscousDampingANmsPerRad` / `viscousDampingBNmsPerRad`** (`Nms/rad`, `[0.0, 20.0]`):
  1. *Meaning*: Independent Coulomb friction and viscous drag along Axis A (e.g. Pitch) and Axis B (e.g. Roll).
- **`crossAxisFrictionCoupling`** (`[0.0, 1.0]`) & **`crossAxisViscousDragNmsPerRad`** (`Nms/rad`, `[-10.0, 10.0]`):
  1. *Meaning*: Cross-axis normal-load friction (`crossAxisFrictionCoupling * |tau_B|` added to Axis A stiction) and off-diagonal viscous shear coupling $D_{01}$ between differential axes.
  2. *Too Low vs Too High*: Too low ignores how heavily loading pitch stiffens bevel roll; too high over-couples pure single-axis motions.
- **`meshEfficiencyLoss`** (`[0.0, 0.50]`):
  1. *Meaning*: Additional bevel gear mesh power loss fraction subtracted from base efficiency.
- **`backlashRad`** (`rad`, `[0.0, 0.15]`):
  1. *Meaning*: Free mechanical gear tooth deadband play on direction reversals.
- **`efficiency`**, **`inertiaAKgM2`**, **`inertiaBKgM2`**:
  1. *Meaning*: Base transmission efficiency and effective axis A/B inertias (`FitDifferential` fits all coupled parameters jointly from excited A+B trajectories!).

#### 10. Couplings & Coaxial Shafts (`Coupling: <name>` Page — `couplings.<name>.*`)
- **`efficiency`** (`[0.30, 1.00]`), **`couplingDampingNmsPerRad`** (`Nms/rad`, `[0.0, 10.0]`), **`backlashRad`** (`rad`, `[0.0, 0.25]`):
  1. *Meaning*: Chain/belt/gear transfer efficiency, torsional damping across elastic coupling, and deadband slop.
- **`coaxialBearingDragNm`** (`Nm`, `[0.0, 15.0]`) & **`coaxialViscousCouplingNmsPerRad`** (`Nms/rad`, `[0.0, 10.0]`):
  1. *Meaning*: Coulomb and viscous shear torque transmitted across nested coaxial shafts (proportional to relative speed $\omega_A - \omega_B$).
  2. *Real & Sim Effect*: Explains why spinning an inner shaft slowly drags or speeds up a freewheeling coaxial outer tube!
- **`loadTransferFrictionCoeff`** (`[0.0, 0.50]`):
  1. *Meaning*: Additional bearing/sleeve Coulomb drag induced proportional to active shaft torque (`coeff * |tau_driver|`).
- **`cascadeSlipRatio`** (`[0.50, 1.50]`):
  1. *Meaning*: Effective stage multiplier trimming real vs ideal cascade ratio due to cable stretch.

#### 11. Materials & Surface Contact Pairs (`Materials & Surface Pairs` Page — `materials.*`)
- **`materials.<name>.densityKgM3`** (`kg/m^3`, `[10, 20000]`): Bulk mass density (`mass / CAD volume`); scales link weight if overriding uncalibrated density.
- **`materials.<name>.friction`** (`[0.0, 3.0]`): Default surface friction used when no explicit contact pair matches.
- **`materials.<name>.restitution`** (`[0.0, 1.0]`): Default bounciness (0 = inelastic thud, 1 = elastic rebound).
- **Contact Pair Overrides (`materialA <-> materialB`)**: Explicit measured **Static $\mu_s$**, **Dynamic $\mu_k$**, **Restitution $e$**, and **Rolling Resistance $C_{rr}$** evaluated live in **Jolt `ContactListener`** and `MaterialLibrary::ResolveContactProperties` (e.g. `game_piece_foam <-> polycarbonate`, `colson_performa <-> bilinear_carpet`).

---

### F. Material & Material Pair Measurement Guide (Mapped to GUI)

Follow these simple pit-bench experiments and enter the results directly into **Calibration Pages -> Materials & Surface Pairs**:

1. **Measure Pair Static Friction ($\mu_s$) — Ramp Tilt Test**:
   - Place a flat sample of Material A (e.g., polycarbonate plate or game piece) on Material B.
   - Slowly tilt the ramp until the top object *just begins to slide* at angle $\theta_{\text{slip}}$.
   - Calculate $\mu_s = \tan(\theta_{\text{slip}})$ (e.g., $37^\circ \Rightarrow \mu_s \approx 0.75$). Enter in **`Static mu`** for that pair (or `Apply Pair Override` under `+ Add / Override Contact Pair`).
2. **Measure Pair Kinetic Friction ($\mu_k$) — Constant-Speed Pull Test**:
   - Hook a digital luggage/fish scale to object A (mass $m$ kg) resting on flat Material B. Pull horizontally at steady walking speed and read steady scale force $F_{\text{pull}}$ (Newtons = $\text{kgf} \times 9.81$, or $\text{lbf} \times 4.448$).
   - Calculate $\mu_k = \frac{F_{\text{pull}}}{m g}$. Enter in **`Dynamic mu`**.
3. **Measure Pair Restitution ($e$) — Drop Bounce Test**:
   - Drop object (e.g., `game_piece_foam`) from height $h_0 = 1.00\text{ m}$ onto rigidly backed Material B (e.g., `polycarbonate`). Record rebound peak height $h_1$ on video.
   - Calculate $e = \sqrt{h_1 / h_0}$ (e.g., $0.05\text{ m}$ bounce from $1.00\text{ m} \Rightarrow e \approx 0.22$). Enter in **`Restitution`**.
4. **Measure Rolling Resistance ($C_{rr}$) — Gentle Roll Coast Test**:
   - Roll ball or wheel at initial speed $v_0$ along level surface and measure stopping distance $d$: $C_{rr} \approx \frac{v_0^2}{2 g d}$. Enter in **`Rolling Res`**.
5. **Save Workflow**:
   - By default, all edited materials & pairs save into `<robotDir>/calibrated.json` (reversible anytime via **Reset Material Overrides**).
   - If you want those measurements baked into the robot's local `materials.json`, click **Save to Robot materials.json** (global `Resources/Config/materials.json` is always left untouched).

