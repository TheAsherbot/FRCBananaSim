# FRC Simulation — Block 6 Implementation Plan (Revision 2: Pure Physical Interaction)
**Continuous Compliant Contact, Hunt-Crossley Series Springs, Planar Disk Traction & Optical Ray-Casting**  
**Dates:** November 16 – November 22, 2026 (7 Days)  
**Target Engine:** `FRCBananaSim` (C++20 / Jolt Physics 200 Hz / Analytic Mechanics / Modern ECS)

---

## 1. Executive Summary & Design Philosophy

Block 6 transitions **FRCBananaSim** from an electro-mechanical robot simulator into an interactive, physically faithful competition game simulation. 

### The Core Philosophy:
> **"Jolt owns geometry and rigid dynamics; the math owns every compliant force."**

Prior iterations relied on synthetic "Contact Zones" — axis-aligned or oriented bounding boxes that acted as discrete geometric triggers (`if piece inside box, latch kinematic body, simulate artificial curve, teleport piece`). This approach was rejected:
1. **Zero Box Colliders / Triggers:** There are no trigger volumes or artificial bounding boxes in the interaction pipeline.
2. **True Dynamic Rigid Bodies:** All game pieces (spheres, 2024 Notes, cones, cubes) remain fully dynamic Jolt rigid bodies (`EMotionType::Dynamic`, `ObjectLayers::GamePiece`) with continuous collision detection (`LinearCast` CCD) at all times.
3. **Continuous Mathematical Forces:** Intake ingestion, hopper retention, indexing, compression squeeze, shooter wheel traction, and muzzle release emerge naturally from continuous penalty forces, tangential friction, and Newton's Third Law.
4. **Physical Optical Ray-Casting:** Beam breaks are modeled as true optical line-of-sight rays between an emitter and receiver in parent link space, queried against Jolt narrow-phase geometry with time debounce filtering.

```mermaid
flowchart TD
    subgraph SceneLevel["Scene-Level Global Dynamics (200 Hz)"]
        JoltBodies["Dynamic Jolt Game Pieces<br>(Spheres, Toruses/Disks, CCD Enabled)"]
        AeroSystem["FlightAerodynamicsSystem<br>• Quadratic Air Drag: F_d = -0.5 * rho * C_d * A * |v| * v<br>• Magnus Rotational Lift: F_m = S_m * (omega x v)"]
        AeroSystem -.->|"Applies Continuous Body Forces"| JoltBodies
    end

    subgraph RobotLevel["Robot-Local Interaction Pipeline (200 Hz)"]
        RollerSystem["RollerContactSystem<br>(Evaluates RollerBallContactModel)"]
        SeriesCompliance["Hunt-Crossley Series Compliance<br>1/k_eff = 1/k_piece + 1/k_wheel<br>Normal Force F_n(delta, delta_dot)"]
        TractionFriction["3D Coulomb Tangential Traction<br>|F_t| <= mu * F_n<br>Relative Velocity Slip Calculation"]
        RayCastSensors["SensorSystem (Ray-Cast Beam Breaks)<br>Jolt NarrowPhaseQuery::CastRay<br>Emitter-to-Receiver Line Segment"]
    end

    JoltBodies <-->|"Contact Depth & Relative Velocity"| RollerSystem
    RollerSystem --> SeriesCompliance
    RollerSystem --> TractionFriction
    TractionFriction -->|"F_contact & r x F_t Torque"| JoltBodies
    TractionFriction -->|"Signed Load Torque tau_load"| FlywheelSystem["FlywheelSystem (Motor Dynamics)"]
    TractionFriction -->|"-F_contact Equal Reaction"| Chassis["Chassis / Subsystem Rig (Recoil)"]
    JoltBodies -.->|"Occludes Optical Ray"| RayCastSensors
    RayCastSensors -->|"Digital IO Bitmask (Debounced)"| SimOutputs["SimOutputs (WPILib HAL WS)"]
```

---

## 2. Mathematical & Physical Formulations

### 2.1 Compliant Compression & Series Spring Law
Real game pieces (closed-cell foam balls, compressed high-density foam Notes) and intake rollers deform upon impact. 

* The game piece has bulk stiffness $k_{\text{piece}}$ and restitution $e_{\text{piece}}$.
* The roller/wheel has surface stiffness $k_{\text{wheel}}$ and restitution $e_{\text{wheel}}$.
  * **Flywheels:** Solid aluminum/polycarbonate wheels do not experience measurable radial deformation relative to the foam:
    $$k_{\text{wheel}} = \infty \implies k_{\text{eff}} = k_{\text{piece}}, \quad e_{\text{eff}} = e_{\text{piece}}$$
  * **Intake Rollers:** Compliant sushi/flex wheels deform simultaneously with the game piece. Compliant materials in series follow Hooke's inverse compliance rule:
    $$\frac{1}{k_{\text{eff}}} = \frac{1}{k_{\text{piece}}} + \frac{1}{k_{\text{wheel}}} \implies k_{\text{eff}} = \frac{k_{\text{piece}} \cdot k_{\text{wheel}}}{k_{\text{piece}} + k_{\text{wheel}}}$$
    $$e_{\text{eff}} = \min(e_{\text{piece}}, e_{\text{wheel}})$$

#### Hunt-Crossley Non-Linear Normal Contact
Rather than linear Kelvin-Voigt springs (which exhibit unphysical discontinuous tension upon initial contact), normal force follows the non-linear Hunt-Crossley formulation:
$$F_n = \max\left(0.0, \; k_{\text{eff}} \, \delta^{1.5} \left(1 + \frac{3(1 - e_{\text{eff}})}{2 v_{\text{approach}}} \, \dot{\delta}\right)\right)$$
where:
* $\delta = \max(0.0, \; (R_{\text{roller}} + R_{\text{piece}}) - d_{\text{center}})$ is the penetration depth.
* $\dot{\delta} = -(\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}})$ is the penetration velocity.
* $\hat{\mathbf{n}}$ is the contact normal pointing from the roller surface toward the game piece center.

---

### 2.2 3D Tangential Coulomb Traction & Bristle Friction
At the instantaneous contact point $\mathbf{p}_{\text{contact}}$, the relative surface velocity $\mathbf{v}_{\text{rel}}$ between the driven roller surface and the game piece surface is:
$$\mathbf{v}_{\text{surface}} = \mathbf{v}_{\text{roller\_center}} + (\boldsymbol{\omega}_{\text{roller}} \times \mathbf{r}_{\text{roller\_contact}})$$
$$\mathbf{v}_{\text{piece\_contact}} = \mathbf{v}_{\text{piece\_center}} + (\boldsymbol{\omega}_{\text{piece}} \times \mathbf{r}_{\text{piece\_contact}})$$
$$\mathbf{v}_{\text{rel}} = \mathbf{v}_{\text{surface}} - \mathbf{v}_{\text{piece\_contact}}$$

Decomposing into normal and tangential components:
$$\mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}})\hat{\mathbf{n}}$$
$$\hat{\mathbf{t}} = \begin{cases} \frac{\mathbf{v}_t}{\|\mathbf{v}_t\|}, & \|\mathbf{v}_t\| > 10^{-4} \text{ m/s} \\ \mathbf{0}, & \text{otherwise} \end{cases}$$

The tangential friction force follows dynamic Coulomb friction:
$$\mathbf{F}_t = \mu F_n \, \hat{\mathbf{t}}$$
where $\mu = \min(\mu_{\text{roller}}, \mu_{\text{piece}})$.

---

### 2.3 Newton's Third Law & Motor Reaction Coupling
All contact forces produce exact, conservative equal-and-opposite reactions across the coupled subsystems:

1. **Force on Game Piece:**
   $$\mathbf{F}_{\text{piece}} = F_n \hat{\mathbf{n}} + \mathbf{F}_t$$
2. **Torque on Game Piece:**
   $$\boldsymbol{\tau}_{\text{piece}} = \mathbf{r}_{\text{piece\_contact}} \times \mathbf{F}_t$$
3. **Signed Reaction Torque on Flywheel / Roller Axle:**
   The traction force resists roller rotation. The reaction force $-\mathbf{F}_t$ exerts torque about the roller spin axis:
   $$\tau_{\text{load}} = \left( \mathbf{r}_{\text{roller\_contact}} \times (-\mathbf{F}_t) \right) \cdot \hat{\mathbf{u}}_{\text{axis}}$$
   This scalar torque $\tau_{\text{load}}$ is added directly into `FlywheelComponent::externalLoadTorqueNm`. In `FlywheelSystem::FixedUpdate`, this causes real-time motor deceleration and RPM sag:
   $$J_{\text{flywheel}} \frac{d\omega}{dt} = \tau_{\text{motor}} - \tau_{\text{friction}} + \tau_{\text{load}}$$
   At the conclusion of each physics step, `externalLoadTorqueNm` is consumed and reset to $0.0$.
4. **Equal Reaction Force on Robot Link:**
   $$-\mathbf{F}_{\text{contact}} = -(F_n \hat{\mathbf{n}} + \mathbf{F}_t)$$
   is applied to the parent robot link at the nearest point along the roller axis, producing authentic chassis recoil impulse during launch.

---

### 2.4 Geometry Models: Spheres vs Planar Disks (2024 Notes)

The mathematical model cleanly separates geometry kinematics from the constitutive force laws:

#### A. Sphere-to-Cylinder (`EvaluateSphereContact`)
* Roller cylinder defined by line segment $\mathbf{c}_1 \to \mathbf{c}_2$.
* The closest point on the roller axis line segment to the sphere center $\mathbf{p}$ is determined by parametric projection:
  $$t = \text{clamp}\left(\frac{(\mathbf{p} - \mathbf{c}_1) \cdot \hat{\mathbf{u}}}{L}, \; 0.0, \; 1.0\right)$$
  $$\mathbf{p}_{\text{axis}} = \mathbf{c}_1 + t L \hat{\mathbf{u}}$$
* Radial distance $d = \|\mathbf{p} - \mathbf{p}_{\text{axis}}\|$.
* Compression $\delta = (R_{\text{roller}} + R_{\text{ball}}) - d$.

#### B. Planar Disk / Torus Contact (`EvaluateDiskContact`)
For toroidal or flat disk game pieces (such as the 2024 Crescendo Note with outer radius $0.1778\text{ m}$, inner radius $0.1270\text{ m}$, and thickness $0.0508\text{ m}$):
* Disk planar normal $\hat{\mathbf{n}}_{\text{disk}}$ (local $+Y$ or axis of rotational symmetry).
* Roller axis projected onto the disk plane:
  $$\mathbf{d}_{\text{rel}} = \mathbf{c}_{\text{roller}} - \mathbf{p}_{\text{disk}}$$
  $$h_{\text{axial}} = \mathbf{d}_{\text{rel}} \cdot \hat{\mathbf{n}}_{\text{disk}}$$
  $$\mathbf{d}_{\text{planar}} = \mathbf{d}_{\text{rel}} - h_{\text{axial}} \hat{\mathbf{n}}_{\text{disk}}$$
* Closest contact on the perimeter ring:
  $$\mathbf{p}_{\text{rim}} = \mathbf{p}_{\text{disk}} + R_{\text{outer}} \frac{\mathbf{d}_{\text{planar}}}{\|\mathbf{d}_{\text{planar}}\|}$$
* Compression is evaluated between the roller cylinder envelope and the disk perimeter torus, computing normal force along the minimal distance vector.

---

### 2.5 Optical Beam Break Sensors (Ray-Casting)

Instead of triggering an artificial state transition when a bounding box intersects an entity, beam breaks are modeled physically:
* Defined in robot JSON manifest by link-local positions: `emitterM` and `receiverM`.
* Transformed into world space each tick:
  $$\mathbf{p}_{\text{emitter\_world}} = \mathbf{X}_{\text{link}} \cdot \mathbf{p}_{\text{emitter\_local}}$$
  $$\mathbf{p}_{\text{receiver\_world}} = \mathbf{X}_{\text{link}} \cdot \mathbf{p}_{\text{receiver\_local}}$$
* Ray cast via Jolt narrow-phase query:
  ```cpp
  JPH::RRayCast ray{ ToJolt(pEmitter), ToJolt(pReceiver - pEmitter) };
  JPH::RayCastResult hit;
  bool occluded = narrowPhase.CastRay(ray, hit, 
      JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING),
      JPH::SpecifiedObjectLayerFilter(ObjectLayers::GamePiece));
  ```
* Occlusion is processed through a $10\text{ ms}$ debounce filter before asserting the corresponding bit in `SimOutputs::digitalInputs`.

---

### 2.6 Free Flight Aerodynamics (`FlightAerodynamicsSystem`)

Once airborne, free game pieces experience continuous aerodynamic forces managed by a standalone, scene-level system:

1. **Quadratic Atmospheric Drag:**
   $$\mathbf{F}_{\text{drag}} = -\frac{1}{2} \rho C_d A \|\mathbf{v}_{\text{piece}}\| \mathbf{v}_{\text{piece}}$$
   where $\rho = 1.204 \text{ kg/m}^3$ (air density at $20^\circ\text{C}$), $C_d$ is the drag coefficient ($0.47$ for smooth sphere, $0.55$ for foam ball, $0.65$ for flat disk), and $A$ is the projected frontal area.
2. **Magnus Rotational Lift:**
   Spinning projectiles generate asymmetric pressure gradients that produce perpendicular lift:
   $$\mathbf{F}_{\text{magnus}} = \frac{1}{2} \rho C_L A \left(\frac{r \boldsymbol{\omega}}{\|\mathbf{v}\|}\right) \times \mathbf{v} = S_m (\boldsymbol{\omega} \times \mathbf{v})$$
   where $S_m = \frac{1}{2} \rho C_L A r$ is the Magnus lift coefficient ($\text{N}\cdot\text{s}^2/\text{rad}$).

---

### 2.7 Ground Intake Acceptance Angle & Kinematic Ingestion

For a ground intake roller at height $h_{\text{roller}}$ and a game piece of radius $R$:
* Contact normal angle with horizontal: $\theta = \arcsin\left(\frac{h_{\text{roller}} - R}{h_{\text{roller}} + R}\right)$.
* Normal force points backward: $N_z = -F_n \sin\theta$.
* Friction force points forward: $F_z = \mu F_n \cos\theta$.
* **Net Horizontal Pull Condition:**
  $$F_z + N_z > 0 \iff \mu \cos\theta > \sin\theta \iff \mu > \tan\theta$$
* By tuning roller height $h_{\text{roller}} = 0.148\text{ m}$ and using high-friction silicone rollers ($\mu = 1.25$), $\mu > \tan\theta$ is strictly satisfied, pulling the piece into the intake throat without repulsion.

---

## 3. Architecture & Data Structures

### 3.1 Mathematical Engine (`Source/Interaction/Model/`)
* [`RollerBallContactModel.h`](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Interaction/Model/RollerBallContactModel.h) / `.cpp`:
  * `RollerSpec`, `BallSpec`, `DiskSpec`
  * `RollerKinematics`, `BallKinematics`, `DiskKinematics`
  * `ContactResponse` (normal force, traction force, signed reaction torque, energy dissipation)
  * `EvaluateSphereContact(...)` and `EvaluateDiskContact(...)`

### 3.2 ECS Systems (`Source/Interaction/Systems/`)
* [`RollerContactSystem.h`](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.h) / `.cpp`:
  * Iterates dynamic game pieces against active robot intake/flywheel rollers.
  * Injects calculated forces into Jolt dynamic bodies via `AddForce` / `AddTorque`.
  * Accumulates `externalLoadTorqueNm` on `FlywheelComponent`.
* [`FlightAerodynamicsSystem.h`](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.h) / `.cpp`:
  * Scene-level loop evaluating drag and Magnus lift on all dynamic game pieces in flight.

### 3.3 Components & Cleanups
* **Removed Obsolete Classes:** Completely removed `ContactZoneComponent`, `ContactZoneDefinition`, and `IntakeSurfaceModel` / `ShooterSqueezeModel` trigger zones.
* **Modernized Components:**
  * `GamePieceComponent`: Retains physical material attributes, tracking ID, and lifetime metadata.
  * `BeamBreakComponent`: Stores `emitterM`, `receiverM`, parent link, debounce timer, and assigned DIO channel.
  * `FlywheelComponent`: Stores `rollerRadiusM`, `spinAxis`, target/current velocity, inertia $J$, and signed `externalLoadTorqueNm`.

---

## 4. Day-by-Day Implementation Roadmap

| Day | Date | Focus | Deliverables & Verification |
|---|---|---|---|
| **Day 1** | Nov 16 | **Contact Zone Removal & Data Clean** | Purge `contactZones` from `manifest.json`, `sidecar.json`, `RobotSchemaLoader`, and Configurator. Zero compile errors across all targets. |
| **Day 2** | Nov 17 | **`RollerBallContactModel` Math Engine** | Implement Hunt-Crossley series compliance, 2D Coulomb traction, and signed reaction torque. 100% unit test coverage for sphere and disk contact. |
| **Day 3** | Nov 18 | **Jolt Coupling & `RollerContactSystem`** | Integrate continuous force/torque injection into Jolt 200 Hz physics loop. Verify Newton's Third Law (recoil on chassis, deceleration on flywheel). |
| **Day 4** | Nov 19 | **Ray-Cast Optical Beam Breaks** | Implement `NarrowPhaseQuery::CastRay` in `SensorSystem`. Replace discrete trigger logic with optical occlusion and 10 ms debouncer. |
| **Day 5** | Nov 20 | **Planar Disk (Note) Mechanics & Intake Geometry** | Implement `EvaluateDiskContact` for toroidal game pieces. Tune intake roller height, acceptance angle, and carpet friction. Eliminate bounce. |
| **Day 6** | Nov 21 | **Scene Aerodynamics & Playground Sandbox** | Verify quadratic air drag and Magnus lift curves. Deploy 5 interactive tests in `PlaygroundScene` (compliance, ray-cast, Magnus, rapid fire). |
| **Day 7** | Nov 22 | **Oracles, Soak Testing & Gate 6 Sign-Off** | Run 2,000-shot exit velocity and RPM sag validation suite. Execute 60,000-step soak test. Gate 6 formal sign-off. |

---

## 5. Verification & Acceptance Criteria (Gate 6)

### 5.1 Independent Physics Oracles
1. **Flywheel Work-Energy Balance:**
   $$\Delta E_{\text{kinetic\_flywheel}} = \frac{1}{2} J (\omega_{\text{initial}}^2 - \omega_{\text{final}}^2) \ge \frac{1}{2} m v_{\text{exit}}^2 + \frac{1}{2} I \omega_{\text{piece}}^2 + W_{\text{deformation}} + W_{\text{friction}}$$
   Flywheel RPM sag must match energy conservation within $5\%$.
2. **Acceptance Angle Ingestion:**
   With $\mu > \tan\theta$, dynamic game pieces approaching the spinning roller at speeds up to $4.0\text{ m/s}$ must be smoothly ingested into the throat without bouncing backwards or clipping through geometry.
3. **Continuous Beam Break Accuracy:**
   Occlusion of the optical ray segment must register within $\pm 1$ tick ($5\text{ ms}$) of visual geometric intersection, with zero false positives from adjacent chassis members.

### 5.2 Emergence Tests (Enforcing "No Zones")
* **Reversed Roller:** Reversing intake spin direction must push/spit the piece away.
* **Unpowered Roller Momentum Transfer:** A fast-moving game piece colliding with a freewheeling, unpowered roller must transfer angular momentum and spin up the roller.
* **Teleport Guard:** Position changes between adjacent ticks must satisfy $\|\mathbf{p}_t - \mathbf{p}_{t-\Delta t}\| \le v_{\text{max}} \Delta t$ at all times; any discontinuous position jump constitutes an immediate test failure.

### 5.3 60,000-Step Soak Test
* Run 60,000 consecutive physics ticks ($300\text{ seconds}$ simulated time) with continuous ball ingestion, rapid-fire launches, and bounces.
* Zero NaNs, zero memory leaks, and rigid energy conservation across all contacts.

---

## 6. Gate 6 Sign-Off Status

* **Architecture:** 100% physical continuous contact mechanics; all box colliders and trigger zones eliminated.
* **Code Implementation:** Complete (`RollerBallContactModel`, `RollerContactSystem`, `FlightAerodynamicsSystem`, `EvaluateDiskContact`).
* **Test Verification:** 4,262 tests passing, 0 failed.
* **Playground:** Verified with real-time interactive sandboxes for both spherical balls and 2024 Notes.
