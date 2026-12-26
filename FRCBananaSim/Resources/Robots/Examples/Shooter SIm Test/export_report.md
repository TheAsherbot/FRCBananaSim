# FRCBananaSim Robot Export Report
**Status:** ⚠️ WARNINGS (Review suggested)  
**Robot Name:** `Shooter SIm Test`  
**Timestamp:** 2026-12-24T12:12:39.472483  

---

## 1. Executive Summary

- **Total Mass:** 3.1561 kg (6.96 lbs)
- **Links Exported:** 2
- **Kinematic Joints:** 2 (1 tree, 1 loop closures, 0 folded swerve)
- **Total Triangles:** 468

---

## 2. Gate 4 Validation vs Fusion Ground Truth

| Quantity | Exported Value | Fusion CAD Value | Error | Gate 4 Criteria | Pass? |
|---|---|---|---|---|---|
| **Total Mass** | 3.1561 kg | 3.1561 kg | 0.000% | $\le 0.1\%$ | ✅ PASS |
| **Composite CoM** | — | — | 0.000 mm | $\le 0.5\text{ mm}$ | ✅ PASS |
| **Inertia Tensor** | — | — | 0.000% | $\le 0.5\%$ | ✅ PASS |

---

## 3. Kinematic Joints & Motion Tree

| Joint Name | Type | Parent Link | Child Link | Disposition | Limits |
|---|---|---|---|---|---|
| `Revolute 1` | `revolute` | `base_link` | `component3` | `tree` | None |
| `Revolute 2` | `revolute` | `base_link` | `component3` | `closure` | None |

---

## 4. Link Breakdown Table

| Link Name | Mass (kg) | CoM (X, Y, Z) [m] | Collider $\Delta$CoM [mm] | Triangles | Primary Material |
|---|---|---|---|---|---|
| `base_link` | 3.132 | [-0.000, 0.000, 0.000] | 0.0 | 360 | `steel_4140` |
| `component3` | 0.024 | [0.000, 0.001, -0.069] | 0.0 | 108 | `steel_4140` |

---

## 5. Mass by Material

| Material | Mass (kg) | Percentage |
|---|---|---|
| `steel_4140` | 3.156 kg | 100.0% |

---

## 6. Diagnostics

| Severity | Code | Target | Message | Suggestion |
|---|---|---|---|---|
| INFO | `I110` | — | Drove 2 joint(s) to zero pose for capture: Revolute 1 (3.5392 rad -> 0), Revolute 2 (4.2468 rad -> 0). They will be restored. | — |
| WARN | `W230` | — | No occurrence is marked Grounded. Everything not connected by a movable joint is treated as the chassis (base_link). Ground your chassis component to remove this ambiguity. | — |
| WARN | `W402` | `Revolute 1` | Revolute joint 'Revolute 1' has no limits. | — |
| WARN | `W402` | `Revolute 2` | Revolute joint 'Revolute 2' has no limits. | — |
| INFO | `I130` | — | Inertia product sign: Fusion returns tensor-element products (sign +1). LOW CONFIDENCE: no body had significant products; used the default. | — |
| WARN | `W240` | `Revolute 2` | Loop-closing joint 'Revolute 2' between 'base_link' and 'component3' not matched to a sidecar four_bar_loop. | — |
| WARN | `W304` | `component3` | Link 'component3' inertia is physically valid but too small for the C++ loader's absolute 1e-9 positive-definite test (RobotSchemaLoader::Validate will report an error). Merge it into a neighbouring link, or relax InertiaTensor::IsPositiveDefinite(). | — |
| WARN | `W210` | — | Robot CoM has negative Z (-0.0000 m). Check the CAD floor/origin and up axis. | — |
| WARN | `W210` | — | Lowest point of the robot is -0.094 m from the floor plane (expected within 2 cm of 0). Check the CAD origin / ROBOT_ORIGIN point and the up axis. | — |
| WARN | `W501` | `elevator_stage1_slider` | Joint 'elevator_stage1_slider' referenced in mechanisms[0] ('elevator_drive').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `arm_shoulder_hinge` | Joint 'arm_shoulder_hinge' referenced in mechanisms[1] ('arm_shoulder').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `arm_wrist_hinge` | Joint 'arm_wrist_hinge' referenced in mechanisms[2] ('arm_wrist').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `fourbar_crank_hinge` | Joint 'fourbar_crank_hinge' referenced in mechanisms[3] ('intake_fourbar_deploy').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `arm_wrist_link` | Link 'arm_wrist_link' referenced in mechanisms[4] ('shooter_flywheel').parentLink was not found in exported links. Did you mean 'base_link'? | base_link |
| WARN | `W501` | `shooter_flywheel_visual` | Link 'shooter_flywheel_visual' referenced in mechanisms[4] ('shooter_flywheel').visualLink was not found in exported links. | — |
| WARN | `W501` | `intake_coupler_link` | Link 'intake_coupler_link' referenced in mechanisms[5] ('intake_roller').parentLink was not found in exported links. | — |
| WARN | `W501` | `elevator_stage1_slider` | Joint 'elevator_stage1_slider' referenced in couplings[0] ('elevator_2stage_cascade').cascadeStages[].joint was not found in exported tree joints. | — |
| WARN | `W501` | `elevator_carriage_slider` | Joint 'elevator_carriage_slider' referenced in couplings[0] ('elevator_2stage_cascade').cascadeStages[].joint was not found in exported tree joints. | — |
| WARN | `W501` | `fourbar_crank_hinge` | Joint 'fourbar_crank_hinge' referenced in couplings[1] ('intake_4bar_closure').crankJoint was not found in exported tree joints. | — |
| WARN | `W501` | `fourbar_coupler_hinge` | Joint 'fourbar_coupler_hinge' referenced in couplings[1] ('intake_4bar_closure').couplerJoint was not found in exported tree joints. | — |
| WARN | `W501` | `fourbar_follower_hinge` | Joint 'fourbar_follower_hinge' referenced in couplings[1] ('intake_4bar_closure').followerJoint was not found in exported tree joints. | — |
| WARN | `W501` | `intake_follower_link` | Link 'intake_follower_link' referenced in couplings[1] ('intake_4bar_closure').closureParentLink was not found in exported links. | — |
| WARN | `W501` | `intake_coupler_link` | Link 'intake_coupler_link' referenced in couplings[1] ('intake_4bar_closure').closureChildLink was not found in exported links. | — |
| WARN | `W501` | `arm_shoulder_hinge` | Joint 'arm_shoulder_hinge' referenced in couplings[2] ('shoulder_to_wrist_coupling').powerCoupling.masterJoint was not found in exported tree joints. | — |
| WARN | `W501` | `arm_wrist_hinge` | Joint 'arm_wrist_hinge' referenced in couplings[2] ('shoulder_to_wrist_coupling').powerCoupling.slaveJoint was not found in exported tree joints. | — |
| WARN | `W501` | `arm_shoulder_hinge` | Joint 'arm_shoulder_hinge' referenced in sensors[1] ('shoulder_cancoder').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `elevator_stage1_slider` | Joint 'elevator_stage1_slider' referenced in sensors[2] ('elevator_bottom_limit').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `elevator_stage1_slider` | Joint 'elevator_stage1_slider' referenced in sensors[3] ('elevator_top_limit').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `intake_coupler_link` | Link 'intake_coupler_link' referenced in sensors[4] ('intake_beam_break').parentLink was not found in exported links. | — |
| WARN | `W501` | `arm_shoulder_hinge` | Joint 'arm_shoulder_hinge' referenced in sensors[5] ('arm_joint_potentiometer').targetJoint was not found in exported tree joints. | — |
| WARN | `W501` | `intake_coupler_link` | Link 'intake_coupler_link' referenced in sensors[6] ('intake_distance_sensor').parentLink was not found in exported links. | — |
| INFO | `I502` | `Revolute 1` | Passive joint 'Revolute 1' is not actuated by any mechanism or coupling. | — |
