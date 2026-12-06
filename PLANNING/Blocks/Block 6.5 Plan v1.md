# FRC Simulation — Block 6.5 Implementation Plan (Revision 1: CAD-to-Physics Pipeline Hardening)
**Make "Export CAD → Configure Sidecar → Run" actually true: collision geometry, link frames, declarative rollers, and a robot-agnostic acceptance suite**  
**Dates:** November 23 – December 1, 2026 (9 Days)  
**Target Engine:** `FRCBananaSim` (C++20 / Jolt Physics 200 Hz / Schema v1.0.0 → v1.1 additive / FusionAddin Python exporter)  
**Status:** PARTIALLY IMPLEMENTED (updated 2026-12-06, Dev `5721dd3`). Explicit rollers and Playground `RobotSession`/shared-memory parity are implemented; see `../Architecture Baseline 2026-12-06.md`. Not complete: Playground visual duplication remains, and Flywheel/Funnel/BackIntake still lack explicit rollers. Remaining items in this plan stay open unless individually verified.

---

## 1. Executive Summary & Design Philosophy

Block 6 passed Gate 6 (4,262 assertions, 23/23 CTest) and **Comp 2 still cannot move a ball from the carpet to the flywheel.** Both statements are true because Block 6 verified the *math* (Hunt-Crossley, traction, Magnus, recoil) on idealized test rigs. It never verified the *pipeline that feeds the math from a real CAD export*. No test in `Tests/Interaction/` loads Comp 2; the only tests that touch Comp 2 (`ConfiguratorTest`, `RobotAssemblerTest`, `ServoMechanismTest`) never put a ball through it.

The Comp 2 Playground scene then papered over every gap with hand-written C++: hand-placed boxes for visuals, hand-placed colliders, spatial `AddForce` zones to move the ball, and a `SetLinearVelocity` at the flywheel. That is exactly the "contact zone / trigger box" design that Block 6 Revision 2 rejected. Each time the user spotted a wrong detail, the fix was another hand edit to the *scene*, not a fix to the *engine*, which is why the same class of problem keeps coming back.

### The Core Philosophy:
> **"The robot is whatever the CAD export plus the sidecar say it is. If the sim is wrong, the data pipeline is wrong, and a test must catch it before a human has to look at it."**

1. **No robot-specific code in the engine or in scenes.** No CAD link names, no hand-placed coordinates, no per-robot `if` branches.
2. **Collision geometry comes from data**, authored once (auto-generated, CAD-proxy, or Configurator-edited) and stored in the manifest/sidecar.
3. **One authority for "where is this link in the world".** Every system (physics, rollers, sensors, flywheel, renderer, debug draw) asks the same function.
4. **Every roller is declared**, with axis, radius, length and driver, and spins from the real joint state.
5. **Ball transit emerges from geometry + roller contact.** No spatial force zones. No velocity teleports.
6. **Acceptance is automated and robot-agnostic.** "Does a ball get through this robot?" is a test that runs headless on any export.

---

## 2. Root-Cause Findings (Evidence from the Repo)

| # | Finding | Evidence | Effect on Comp 2 |
|---|---|---|---|
| **F1** | The exporter's only collision output is one axis-aligned bounding box per link. | `FusionAddin/lib/banana_core/manifest_builder.py:230` emits `"{link}_auto_box"`. `Robot Comp 2/manifest.json`: all 16 links have exactly one `*_auto_box`. | `base_link` (54.3 kg, merged chassis, ramp, walls, shooter mounts) is a single **1.065 × 0.692 × 0.521 m** solid box. There is no curved ramp, no hopper cavity, no ball-passage geometry anywhere in the data. |
| **F2** | Everything not on a movable joint collapses into `base_link`. | Export warning **W230**: "No occurrence is marked Grounded." 230 joints in the CAD, 15 in the tree. | The static structure that guides the ball is invisible to physics as separate geometry. |
| **F3** | The engine's `ColliderShape` is Box / Sphere / Cylinder / Capsule only. No convex hull, no mesh. | `Physics/Components/ColliderComponent.h`. | A curved ramp cannot be represented. **Correction:** Jolt supports hulls and meshes, but *our wrapper does not expose them*. The ramp in the current Playground is 8 hand-placed boxes. |
| **F4** | Roller identity, size and axis are hard-coded by CAD *name* inside the generic system. | `RollerContactSystem.cpp`: `name.find("hex_shaft")`, `name.find("25_hub_sprocket")`, radii `0.025 / 0.028`, lengths `0.46 / 0.48`, axis fixed to local X, center = link body position, mechanism names `"BottomBasket"/"FrontIntake"/"BackIntake"` special-cased. Same pattern in `RobotAssembler.cpp` (`"bumper"`, `"chassis_box"`). | Works for Comp 2 by coincidence, fails for any other robot, and a CAD rename silently breaks it. The squish wheels and green roller are not rollers to the engine at all. |
| **F5** | The ball collides with *every* robot link body, and rollers are *also* solid boxes. | `ObjectLayers` has only `NonMoving / Moving / Sensor`; ball and robot links are both `Moving`; `groupFilterTable` only disables robot-vs-robot. Block 6 Rev 2 promised `ObjectLayers::GamePiece`; it does not exist. | Roller shafts are thin rigid bars *and* math rollers, double counting. Structure that should not touch the ball (external brackets, cable runs) does. |
| **F6** | "Where is this link?" is re-derived ad hoc in ≥ 10 places with the same fragile condition (`collider && !IsCompound() && !hasCustomCenterOfMass`). | `PhysicsSystem.cpp` (5 sites), `SwerveDriveSystem.cpp` (2), `FlywheelSystem.cpp`, `SensorSystem.cpp`, `RollerContactSystem.cpp`. | The same link has different effective positions in different systems depending on collider shape and CoM override. This is the leading cause of "stuff not in the correct position". |
| **F7** | The Comp 2 Playground bypasses the engine instead of exercising it. | `PlaygroundScene.cpp`: spatial `AddForce` boxes per stage; `bi.SetLinearVelocity(launchDir * targetSpeed)` at the nip; `comp2IntakeFoldAngleDeg` slider instead of the real `intake_1_Revolute 21` joint; `fiFw->angularVelocityRadPerSec = V/12*2800RPM` instead of motor/joint state; hood angle slider instead of hood servo; chassis collider overwritten. | The scene proves nothing about the engine, and its own bugs (phantom flywheel thrust at Y = 8.86 m) were mistaken for engine bugs. |
| **F8** | Per-link single material drives friction. | `RobotAssembler.cpp` assigns `rb.friction` from `link.material`. `massByMaterial`: `steel_4140` 60.15 kg of 66.66 kg. | Ball-on-hopper-floor and ball-on-ramp friction use *steel*, regardless of the real surface. |
| **F9** | Gate 4 numbers are untrustworthy. | Report: exported 66.66 kg vs "Fusion" 310.07 kg (**78.5 % error**, FAIL). Warning **W292**: 312 hidden branches excluded but Fusion's whole-design properties may still count them. | The 78 % is very likely a measurement artifact, but the report cannot say so. `linkMassMultiplier = 0.8148` is then a guess layered on a guess. |
| **F10** | Mesh budget blown, no per-body structure. | **W280**: `base_link` = 3,717,148 triangles (budget 150,000); total 4.33 M. One mesh per link. | Blocks any per-body collision generation and will hurt Block 9 rendering. |
| **F11** | Tests passed on idealized rigs. | `IntakeCaptureTest`, `NipSandboxTest`, `ShooterSqueezeTest` build synthetic rigs. | Gate 6 was green while Comp 2 was broken. |
| **F12** | Band-aids from earlier fix attempts hide root causes. | `FlightAerodynamicsSystem.cpp`: Magnus lift clamp ≤ 0.45 G. With correct inputs (ω = 60 rad/s, v = 14 m/s, C<sub>Lα</sub> = 0.12, r = 0.0762 m) Magnus is ≈ 0.035 G, so the original 7.7 G came from uninitialized fallback parameters, not from the formula. | The clamp masks a parameter-propagation bug and would mask a real one. |

---

## 3. Architecture of the Fix

```mermaid
flowchart TD
    subgraph CAD["CAD and Configuration (load time)"]
        Exp["FusionAddin exporter: per-body records, COL_ proxy bodies, strict mass check, radial fit of rotating links"]
        Side["sidecar.json v1.1: rollers, collisionOverrides, ballPath"]
        Conf["Configurator: Auto Collision (V-HACD), primitive editor, roller editor, passage linter, debug preview"]
        Exp --> Man["manifest.json v1.1: links, bodies, collisionGeometry"]
        Conf --> Side
    end

    Man --> Asm["RobotAssembler (data-driven only)"]
    Side --> Asm

    subgraph Engine["Engine (runtime)"]
        Frame["LinkFrame authority: one function for world transform of any link / roller / sensor"]
        Coll["ColliderComponent: Box, Sphere, Cylinder, Capsule, ConvexHull + sub-shape role and material"]
        Layer["ObjectLayers::GamePiece + role-aware contact validation"]
        Roll["RollerComponent: link, axis, center, radius, length, driver joint, surface material"]
        Contact["RollerContactSystem (generic, no names)"]
    end

    Asm --> Frame
    Asm --> Coll
    Asm --> Roll
    Frame --> Contact
    Roll --> Contact
    Coll --> Layer

    subgraph Verify["Verification (headless, robot-agnostic)"]
        Lint["Passage clearance lint: sweep ball sphere along ballPath"]
        Accept["RobotAcceptanceTest: N randomized ball feeds through any export"]
        Insp["Generic Robot Inspector scene: no robot-specific C++"]
    end

    Layer --> Lint
    Contact --> Accept
    Frame --> Insp
```

---

## 4. Design Decisions

### 4.1 Collision authoring: three layers, one data format
Collision geometry is stored in the manifest/sidecar as a list of primitives and convex hulls per link. How it gets there is a layered fallback:

1. **CAD proxy bodies (highest priority).** Any Fusion body whose name starts with `COL_` is exported as the collision shape for its link (box/cylinder detected, otherwise convex hull). Zero new dependencies; the user controls exactly what is solid.
2. **Auto convex decomposition (default).** The Configurator runs vendored **V-HACD** (header-only, permissive license) on the per-body meshes of each link, with a decimation pre-pass, and writes the resulting hulls into the sidecar. Done at config time, so runtime load is fast and deterministic.
3. **Hand-edit.** Configurator primitive editor (box/cylinder/capsule/hull) with live debug preview, for the 5 % that auto-generation gets wrong.

`*_auto_box` remains only as a last-resort for links with a single small body, and the linter warns when it is used on a link with more than one body.

> [!NOTE]
> A curved ramp becomes a compound of convex hulls (6–12 slices of the arc, generated automatically). Jolt `MeshShape` is **not** used for robot links because Jolt mesh shapes cannot be dynamic. Static field geometry (Block 8) may use meshes later.

### 4.2 Roller ↔ ball contact: decided by a spike, not by opinion
Three candidate designs for how a driven roller interacts with a ball. Day 6 runs all three on the same ball-through-three-rollers testbed and picks one.

| | Design | Normal force | Traction | Risk |
|---|---|---|---|---|
| **A** | Math-only (current) | Hunt-Crossley (math) | Coulomb (math) | Tunneling: at 14.5 m/s the ball moves $v\,\Delta t = 14.5 \times 0.005 = 7.25$ cm per step, more than a roller diameter. |
| **B** | Jolt cylinder collider + math traction | Jolt (rigid) with math compliance overlay | Coulomb (math) | Double-counting friction unless Jolt friction on that pair is zeroed. |
| **C** | Jolt cylinder collider + `ContactSettings` relative surface velocity | Jolt | Jolt friction against the commanded surface velocity (conveyor-belt style) | Compliance and load-torque reaction must be added in the contact listener. |

**Selection criteria (all measured):** zero tunneling at 14.5 m/s; ingestion of 6" ball at 1.0–4.0 m/s; exit speed within 5 % of the Block 6 oracle; flywheel RPM sag within 10 %; per-step cost under 5 µs per roller-ball pair. Whichever wins replaces the current path *and* the shaft-as-box colliders (F5).

### 4.3 Collision roles and the `GamePiece` layer
- Add `ObjectLayers::GamePiece` (promised in Block 6 Rev 2): collides with `NonMoving`, robot `Moving` bodies, and other `GamePiece`.
- Each collider carries a `role`: `structure` (ball collides), `ball_guide` (ball collides, low friction), `roller_housing`, `ignore_ball` (external brackets, bumper fabric interior), `bumper`.
- Roles are stored as Jolt sub-shape user data and enforced in `ContactListener::OnContactValidate`. Single body per link is preserved, so swerve and joints are unaffected.
- Collider `material` is per collider, falling back to the link material (fixes F8).

### 4.4 Single link-frame authority
`Robot::LinkFrame::GetWorld(scene, linkEntity)` returns the CAD-frame world transform of a link regardless of collider shape, compound offset, or CoM override. `GetWorld(scene, linkEntity, localOffset)` is the one way to place a roller, sensor, beam-break, flywheel center, or debug line. The ad-hoc compensation blocks are deleted. A CTest grep gate fails the build if the pattern `hasCustomCenterOfMass` appears outside `LinkFrame.cpp` and the body builder.

---

## 5. Schema v1.1 (Additive, Backward Compatible)

Existing v1.0.0 files still load. New fields are optional and the loader falls back to v1.0 behavior with a linter warning.

**manifest.json** (exporter output):
```json
"links": [{
  "name": "base_link",
  "bodies": [
    { "name": "Ramp:1", "occurrence": "turret_feeding_mech:1+Ramp:1",
      "material": "aluminum_6061", "mass_kg": 0.31,
      "aabb_m": [[..],[..]], "meshNode": "base_link/Ramp_1", "isProxy": false }
  ],
  "collisionGeometry": [
    { "name": "COL_FunnelRamp_0", "type": "convex_hull", "points_m": [[..]],
      "role": "ball_guide", "material": "aluminum_6061", "source": "cad_proxy" }
  ]
}]
```

**sidecar.json** (user-edited via Configurator):
```json
"rollers": [
  { "name": "IntakeGreen", "link": "side_plates_2", "mechanism": "FrontIntake",
    "axisLocal": [0,1,0], "centerLocal_m": [0.0, 0.0, 0.0],
    "radius_m": 0.0508, "length_m": 0.46,
    "surface": "silicone_green", "rigid": false }
],
"collisionOverrides": [
  { "link": "base_link", "mode": "auto_hulls", "excludeBodies": ["Bumper:1"],
    "extra": [{ "type": "box", "role": "ignore_ball", "...": "..." }] }
],
"ballPath": {
  "pieceSpec": "Ball6Inch",
  "waypoints_m": [[..],[..],[..]],
  "expectedBeamBreaks": ["intake_beam_break", "shooter_beam_break"],
  "exitMechanism": "Flywheel"
}
```

---

## 6. Phases & Deliverables

| Phase | Days | Focus | Deliverables |
|---|---|---|---|
| **P0** | 0.5 | Red tests first | `RobotAcceptanceTest` skeleton and the **failing** Comp 2 end-to-end test (captures where the ball stops). `PassageClearanceTest` that fails on the current `auto_box`. A tracked list of band-aids (F12) to remove in P7. |
| **P1** | 1.5 | Link-frame authority (F6) | `LinkFrame` API; migrate all ≥ 10 call sites; FK parity test; grep gate. |
| **P2** | 1.5 | Engine collision capability (F3, F5, F8) | `ColliderShape::ConvexHull`, compound hulls in `PhysicsSystem` body builder, debug draw; `ObjectLayers::GamePiece`; sub-shape roles and `OnContactValidate`; per-collider material; schema v1.1 loader and serializer. |
| **P3** | 1.5 | Collision authoring from CAD (F1, F2, F9, F10) | Exporter: per-body records, per-body GLB nodes, `COL_` proxy export, **strict Gate-4 mode** (visible bodies only, both sides). Configurator: Auto Collision (V-HACD), primitive editor, live preview. |
| **P4** | 1.5 | Declarative rollers (F4, F5) | Day-6 contact-design spike and decision; `RollerComponent`; sidecar `rollers`; exporter radial fit (max radial distance of a rotating link's mesh from its joint axis gives radius and length); roller velocity from real joint state; delete all name matching. Configurator roller editor + linter. |
| **P5** | 1.0 | Mechanism fidelity (F7) | Intake fold driven by the real pivot joint; hood as a real collider on the real hood joint; shooter exit emerges from flywheel/hood squeeze; generic **Robot Inspector** scene; delete `SpawnComp2RunthroughRig` hand geometry and spatial zones. |
| **P6** | 1.0 | Acceptance & lint (F11) | `ballPath` + passage clearance lint (also surfaced in Configurator); full Comp 2 end-to-end suite; spawn-overlap guard; stuck-ball diagnostics. |
| **P7** | 0.5 | Cleanup & sign-off | Remove band-aids (Magnus clamp after fixing parameter propagation, flywheel velocity set); schema docs; update `Block 6 Plan v2` status notes; Gate 6.5 sign-off. |

---

## 7. Day-by-Day Roadmap

| Day | Date | Work |
|---|---|---|
| 1 | Nov 23 | P0 (red tests, baseline numbers) and start P1 (`LinkFrame` API + FK reference implementation). |
| 2 | Nov 24 | Finish P1: migrate every call site, FK parity test across TestAssembly2026 / Reference2026 / Comp 2, add grep gate. |
| 3 | Nov 25 | P2: `ConvexHull` shape, compound hull builder, debug draw, `GamePiece` layer. |
| 4 | Nov 26 | Finish P2 (roles, `OnContactValidate`, per-collider material, schema v1.1 I/O). Start P3 (exporter per-body records, `COL_` proxies, strict Gate 4). |
| 5 | Nov 27 | P3: Configurator Auto Collision (V-HACD), primitive editor, preview. |
| 6 | Nov 28 | P4: **contact-design spike (A/B/C), pick one**, then `RollerComponent` and sidecar `rollers`. |
| 7 | Nov 29 | Finish P4 (radial fit, joint-driven velocity, delete name matching). Start P5 (real intake pivot joint, hood collider). |
| 8 | Nov 30 | Finish P5 (shooter exit from squeeze, generic Inspector, delete hand rig). Start P6 (`ballPath`, clearance lint). |
| 9 | Dec 1 | Finish P6 (end-to-end Comp 2 suite, soak). P7 cleanup and Gate 6.5 sign-off. |

---

## 8. Verification & Acceptance Criteria (Gate 6.5)

1. **Link frame parity.** For TestAssembly2026, Reference2026 and Comp 2, at 20 randomized chassis poses and at joint zero/limit poses, `LinkFrame` matches analytic forward kinematics from the manifest joint chain within 0.1 mm / 0.01°. Grep gate: zero ad-hoc CoM compensation outside `LinkFrame.cpp`.
2. **Collision from data.** Comp 2 loads with convex-hull collision geometry; no link with more than one body relies on `*_auto_box`. The old `auto_box` configuration **fails** `PassageClearanceTest` (negative control proves the test works).
3. **Passage clearance.** A sphere of radius $r = 0.0762$ m swept along the declared `ballPath` has ≥ 3 mm clearance everywhere at rest and with the intake deployed.
4. **No hard-coded robots.** Grep gate: no CAD link-name literals (`hex_shaft`, `sprocket`, `bumper`, `chassis_box`, `Comp 2`) in `Source/` outside tests. Changing a roller's `radius_m` in the sidecar changes the measured traction in a test.
5. **End-to-end Comp 2, 100 randomized feeds** (lateral ±0.25 m, 1.0–4.0 m/s, deployed through the real pivot joint):
   - ≥ 95 % are ingested and exit the shooter; every failure produces a "stuck at (x, y, z) touching X" diagnostic.
   - `intake_beam_break` (DIO 2) asserts before `shooter_beam_break` (DIO 3) in every success.
   - Exit speed within 10 % of the oracle for the measured flywheel RPM (RPM sag within 10 %).
   - **Zero** spawns overlapping robot geometry (spawn overlap query); teleport guard passes; zero NaNs.
6. **No velocity teleports.** Grep gate: no `SetLinearVelocity` on a `GamePieceComponent` body outside reset/spawn code and tests.
7. **No tunneling.** A 14.5 m/s ball fired at the flywheel housing and the hood never passes through either (1,000 randomized shots).
8. **Inspector is generic.** The Playground Robot Inspector loads any manifest, contains zero robot-specific coordinates, and draws collision hulls, rollers, joint axes and beam-breaks from data.
9. **Gate 4 strict mode.** Mass within 0.5 % and CoM within 5 mm when both sides count only visible bodies.
10. **Soak.** 60,000-step run with continuous Comp 2 feed/shoot cycles: zero NaN, zero leaks.
11. **Regression.** All 23 existing CTest targets still pass.

---

## 9. Schedule Impact (Honest Accounting)

Block 6.5 is part of the plan's **"never cut"** group (the importer and the interaction layer). It is 9 days. The v5.1 plan was already about 1.5 days over, with no slack.

| Item | Days |
|---|---|
| v5.1 baseline overrun | +1.5 |
| Block 6.5 | +9.0 |
| **Overrun if nothing is traded** | **+10.5** (consumes nearly the whole Dec 28 – Jan 8 buffer) |

**Proposed trades (using the plan's own existing fallbacks wherever possible):**

| Trade | Days recovered | Cost |
|---|---|---|
| Block 7: manual tuning panel + single-stage fits instead of staged Levenberg-Marquardt (existing Gate 7 fallback) | 2.0 | Less automatic calibration. |
| Block 8: cap Fleet at 6–8 processes, skip the 4/8/12/16–20 benchmark sweep (existing Gate 8 fallback) | 1.5 | Fleet throughput not optimized. |
| Block 9: glTF loader is faster because the exporter now emits per-body GLB nodes and roles | 1.0 | None expected. |
| Block 11: AprilTag validation depth moved past the cutoff (existing cut-order item 6) | 2.0 | Less validation before Dec 27. |
| P3: skip V-HACD auto-collision; use `COL_` proxies + primitive editor only | 1.0 | More CAD/Configurator manual work per robot. |
| **Total recovered** | **7.5** | |

Net result: about **+3 days** into the pre-kickoff buffer, which is the plan's designated overflow.

> [!WARNING]
> Doing nothing is not a neutral choice. Every future robot, every ball, and every Block 8 field element will hit the same F1–F8 problems, and each one costs more to find by eye in a scene than it costs to prevent here.

---

## 10. Explicitly Out of Scope (Already Planned Elsewhere)

| Topic | Where it lives |
|---|---|
| glTF mesh loader, PBR, lighting (replacing primitive-only rendering) | Block 9 |
| Carpet friction regions, field geometry, scoring sensors | Block 8 |
| Calibrating ball/roller friction, restitution, compliance to real measurements | Block 7 |
| HALSim / NT4 bridge, Fleet, Match mode | Blocks 8, 10, 11 |

**Not out of scope, but kept minimal:** the Inspector's data-driven wireframe view (hulls, roller cylinders, joint axes). It reuses `PhysicsDebugDrawSystem`, is not a rendering feature, and is the only way to *see* what physics sees until Block 9. Estimated 0.5 day inside P5.

---

## 11. User Actions Required in CAD (Cannot Be Fixed in the Engine)

1. **Ground the chassis occurrence** in Fusion (clears W230; removes the "everything is `base_link`" ambiguity).
2. **Delete, do not hide,** unused occurrences before export, or accept strict-mode Gate 4 (clears W292).
3. **Check materials.** The export reports 60 kg of `steel_4140`; most of the robot is aluminum. Mass comes from Fusion so total mass is right, but friction lookups use the link label.
4. **(If using `COL_` proxies)** model simple solid bodies for the funnel ramp, hopper floor and shooter backing and prefix them `COL_`.
5. **Remove the duplicate** `Resources/Robots/Comp 2 Robot EDITED/` folder (or declare which one is canonical) so there is one source of truth.

---

## 12. Risks

| Risk | Likelihood | Mitigation |
|---|---|---|
| V-HACD on 3.7 M triangles is slow or produces poor hulls | High | Per-body meshes (not per-link), vertex-clustering decimation first, cache results in sidecar, `COL_` proxies override. |
| No contact design (A/B/C) meets all criteria | Medium | Fall back to B with friction zeroed on roller-ball pairs. The spike is time-boxed to 0.5 day. |
| Jolt sub-shape contact validation costs too much at 200 Hz | Low | Only compounds with `ignore_ball` shapes use it. Measure in P2. |
| Schema v1.1 destabilizes the frozen v1.0 loaders | Low | All new fields optional; the existing `RobotSchemaTest` and `SchemaSerializationTest` must pass unchanged. |
| Schedule overrun | High | Section 9 trades; P3 auto-collision is the first cut. |
