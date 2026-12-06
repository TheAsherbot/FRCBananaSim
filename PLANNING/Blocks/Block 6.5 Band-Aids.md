# Block 6.5 Tracked Band-Aids & Technical Debt Inventory

**Status:** TRACKED FOR REMOVAL (Target Phase: P5 & P7); per-item status updated 2026-12-06 below.  
**Reference:** `Block 6.5 Plan v1.md` (§2 Findings F1–F12, §6 Phases P5 & P7)

This document tracks all temporary band-aids, ad-hoc workarounds, hardcoded CAD names, and artificial triggers introduced in earlier phases that papered over simulation gaps. Each item below will be systematically removed or replaced by data-driven engine systems during Block 6.5.

## Status update — 2026-12-06 (Dev `5721dd3`)

| Item | Status | Note |
|---|---|---|
| B1 Magnus clamp | Open | Not verified removed. |
| B2 Muzzle collision masking | Open | Not verified removed. |
| B3 Hardcoded link names in RollerContactSystem | Partial | Explicit-roller architecture supersedes implicit synthesis; Flywheel/Funnel/BackIntake still lack explicit rollers. |
| B4 Hardcoded mechanism names in RollerContactSystem | Partial | Same as B3. |
| B5 Hardcoded collider filters | Open | Not verified removed. |
| B6 Ad-hoc COM/LocalOffset compensation | Open | Not verified removed. |
| B7 Hand-placed Playground rigs/visual boxes | Partial | `RobotSession`/shared-memory parity implemented; visual duplication remains, bypass removal not proven. |
| B8 Spatial AddForce trigger boxes | Open | Session parity does not prove removal. |
| B9 Nip velocity teleportation | Open | Session parity does not prove removal. |
| B10 Manual UI sliders bypassing joints/actuators | Open | Session parity does not prove removal. |

---

## 1. Interaction & Aerodynamics Band-Aids

### B1: Magnus Lift Force Artificial Clamp
* **Location:** `FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp:156-163`
* **Code:**
  ```cpp
  float magForceLen = glm::length(F_magnus);
  float maxAeroLift = static_cast<float>(pieceMass * 9.80665 * 0.45);
  if (magForceLen > maxAeroLift && magForceLen > 1e-4f)
  {
      F_magnus = (F_magnus / magForceLen) * maxAeroLift;
  }
  ```
* **Root Cause:** When `GamePieceSpec` had uninitialized or fallback values (`Cd = 0.45`, `area = 0.045`, `ClAlpha = 1.20`, `rPiece = 0.1778`), Magnus rotational lift produced unphysical accelerations of ~7.7 G. Instead of properly propagating game piece parameters from the sidecar/manifest, a hard 0.45 G clamp was applied.
* **Removal Phase:** **P7** (Remove clamp after verifying correct aerodynamic parameters in P6/P7).

### B2: Muzzle Collision Masking Countdown
* **Location:** `FRCBananaSim/Source/Interaction/Systems/FlightAerodynamicsSystem.cpp:97-115`
* **Code:**
  ```cpp
  if (piece->muzzleCollisionMaskTicks > 0)
  {
      piece->muzzleCollisionMaskTicks--;
      if (piece->muzzleCollisionMaskTicks == 0) { ... }
  }
  ```
* **Root Cause:** Ball spawned inside or near shooter hood/flywheel geometry penetrated the robot links, causing explosive ejection or snagging. Masking mutual collision for 15 ms bypassed the lack of a proper GamePiece collision layer and sub-shape role filtering.
* **Removal Phase:** **P2 / P7** (Replaced by `ObjectLayers::GamePiece` and sub-shape roles `ball_guide` / `ignore_ball`).

---

## 2. Hardcoded Robot & CAD Name Literals

### B3: Hardcoded Link Names in Generic RollerContactSystem
* **Location:** `FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp:270-272, 298-312`
* **Code:**
  ```cpp
  bool isBasketShaft = (name.find("hex_shaft") != std::string::npos);
  bool isIntakeRoller = (name.find("25_hub_sprocket") != std::string::npos);
  rSpec.radiusM = isBasketShaft ? 0.025 : 0.028;
  rSpec.lengthM = isBasketShaft ? 0.460 : 0.480;
  rKin.axis = glm::normalize(lRot * glm::vec3(1.0f, 0.0f, 0.0f));
  ```
* **Root Cause:** Roller dimensions, spin axes, and drive flywheel connections were hardcoded by string-matching CAD link names instead of being declared in the sidecar and driven by real joints.
* **Removal Phase:** **P4** (Replaced by declarative `RollerComponent` and sidecar `rollers` array).

### B4: Hardcoded Mechanism Names in RollerContactSystem
* **Location:** `FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp:168-189`
* **Code:**
  ```cpp
  if (mechName == "BottomBasket" || mechName == "FrontIntake" || mechName == "BackIntake")
  {
      continue;
  }
  ```
* **Root Cause:** Special-casing mechanism names to prevent double-evaluating rollers.
* **Removal Phase:** **P4** (Deleted; all rollers evaluated uniformly from `RollerComponent`).

### B5: Hardcoded Collider Filters in RobotAssembler
* **Location:** `FRCBananaSim/Source/Robot/RobotAssembler.cpp:368-372`
* **Code:**
  ```cpp
  if (isBumperColliderTarget &&
      (cDef.name.find("bumper") != std::string::npos ||
       cDef.name.find("chassis_box") != std::string::npos ||
       cDef.material == "bumper_fabric"))
  ```
* **Root Cause:** String searching for CAD proxy names to replace with virtual bumpers.
* **Removal Phase:** **P3 / P4** (Replaced by Schema v1.1 collision roles: `role == "bumper"`).

---

## 3. Link Transform & Frame Derivation Fragility

### B6: Ad-Hoc Center-of-Mass & LocalOffset Compensation Sites
* **Locations:**
  1. `FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp:311-315` (Spawn transform compensation)
  2. `FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp:411-415` (Kinematic update compensation)
  3. `FRCBananaSim/Source/Physics/Systems/PhysicsSystem.cpp:462-466` (Transform readback compensation)
  4. `FRCBananaSim/Source/Robot/Drivetrain/Systems/SwerveDriveSystem.cpp:192, 235`
  5. `FRCBananaSim/Source/Robot/Mechanisms/Systems/CompositeMassSystem.cpp:91`
  6. `FRCBananaSim/Source/Robot/Mechanisms/Systems/FlywheelSystem.cpp:259`
  7. `FRCBananaSim/Source/Robot/Sensors/Systems/SensorSystem.cpp:381`
  8. `FRCBananaSim/Source/Interaction/Systems/RollerContactSystem.cpp:211-216`
  9. `FRCBananaSim/Source/Robot/RobotAssembler.cpp:1101, 1109`
* **Pattern:**
  ```cpp
  if (collider && !collider->IsCompound() && !rigidBody->hasCustomCenterOfMass)
  {
      worldRot = worldRot * glm::inverse(collider->localRotation);
      worldPos -= worldRot * collider->localOffset;
  }
  ```
* **Root Cause:** Non-compound shapes shifted the Jolt body position away from the entity CAD origin.
* **Removal Phase:** **P1** (Replaced by single authoritative `LinkFrame::GetWorld(...)` API).

---

## 4. Playground Scene Artificial Bypasses

### B7: Hand-Placed Collision Rigs & Visual Boxes in PlaygroundScene
* **Location:** `FRCBananaSim/Source/Playground/PlaygroundScene.cpp:3616-3720` (`SpawnComp2RunthroughRig`)
* **Code:** Hand-placed ramp boxes, custom collider overrides, and mock visual shapes bypassing the robot assembler.
* **Removal Phase:** **P5** (Deleted; replaced by generic Robot Inspector scene loading pure data).

### B8: Spatial AddForce Trigger Boxes
* **Location:** `FRCBananaSim/Source/Playground/PlaygroundScene.cpp:4235-4268`
* **Code:**
  ```cpp
  // Stage 1: Funnel -> Basket Push
  bi.AddForce(rb->bodyID, JPH::Vec3(-pos.x * 4.0f, 2.4f * scale, 4.8f * scale));
  // Stage 2: Basket Centering
  bi.AddForce(rb->bodyID, JPH::Vec3(0.0f, 0.2f, -5.0f));
  // Stage 3: Up the Ramp into Nip
  bi.AddForce(rb->bodyID, JPH::Vec3(-pos.x * 5.0f, 7.2f * scale, 1.2f * scale));
  ```
* **Root Cause:** Ball could not physically move through the robot geometry because the hopper had no cavity and the ramp was not a real collider. Spatial force volumes were added to push the ball along.
* **Removal Phase:** **P5** (Deleted entirely; ball transit emerges from geometry and driven roller contact).

### B9: Nip Velocity Teleportation
* **Location:** `FRCBananaSim/Source/Playground/PlaygroundScene.cpp:4270-4275`
* **Code:**
  ```cpp
  bi.SetLinearVelocity(rb->bodyID, JPH::Vec3(
      targetVelocity.x + distToCenter.x * 0.8f,
      targetVelocity.y,
      targetVelocity.z
  ));
  ```
* **Root Cause:** Shooter exit velocity was overwritten instead of emerging from flywheel and hood squeeze.
* **Removal Phase:** **P5** (Deleted entirely; velocity emerges from Hunt-Crossley normal squeeze + traction).

### B10: Manual UI Sliders Bypassing Kinematic Joints & Actuators
* **Location:** `FRCBananaSim/Source/Playground/PlaygroundScene.cpp:4030-4050`
* **Details:** `comp2IntakeFoldAngleDeg` slider animating vertices instead of driving `intake_1_Revolute 21`, and hood angle slider instead of driving `moving_hood_1_Revolute 15`.
* **Removal Phase:** **P5** (Driven by real joint actuators and sidecar mechanisms).
