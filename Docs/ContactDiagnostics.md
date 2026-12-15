# Contact Diagnostics Log

Opt-in recording for "something is pushing the robot and it shouldn't be
able to." It rides the existing diagnostic flow in Main: **Start
Recording** → run 10–20 s → **Stop Recording** → **Export Log CSV**.
The same `banana_sim_log.csv` (written to the working directory the
sim was launched from; the status line shows the absolute path) gains
contact columns alongside the existing drivetrain columns. Nothing is
recorded, and contact callbacks early-out, when not recording.

## Playground procedure (no controller / season code needed)

In the Playground robot runthrough scene (Whole-Robot Test Bench):

1. **Solid-Foam Ball Properties & Carpet Spawner → Fill Basket
   (18 Balls)** — drops 18 balls in a loose grid above the chassis
   center; let them settle into the basket under the net.
2. **Contact Diagnostics Recording → Start Recording**.
3. Sit still ~5 s (Robot Enabled, no WASD input) — this isolates
   trapped-ball force.
4. Drive / try to hold position ~10 s with WASD + K/L.
5. **Stop Recording → Export Log CSV**. Same `banana_sim_log.csv`
   format and columns as Main (DriverStation test column is always
   false in Playground; everything else is filled from the playground
   robot state). Switching scenes or reloading the robot stops the
   recording automatically; captured samples are kept for export.

The instrumentation itself does not change physics. One physics rule
came out of the first log; see "Interior hull contact rejection"
below.

## Frames and estimates

- Engine frame: x = width (left), y = up, z = length (forward-ish).
  NWU columns are the usual x = forward, y = left, z = up.
- `worstN_point_robot_*` is in the chassis body frame (engine axes,
  origin at chassis body origin).
- Jolt does not expose solver impulses through the contact listener.
  Every `*_impulse_est_ns` column is an **estimate** from manifold
  penetration, relative velocity at the contact point, and effective
  (reduced) mass:
  - `approach_impulse_est_ns` — closing-speed part.
  - `penetration_impulse_est_ns` — positional-correction part
    (reduced mass × penetration ÷ dt). This is an upper-bound style
    estimate; the solver applies a Baumgarte fraction of it. A contact
    that re-penetrates every step pays a fraction of it *every step*,
    which is the continuous-force signature.
  - `friction_impulse_est_ns` — combined friction × total normal.
  - `net_impulse_est_engine_*` — vector sum on the focus chassis
    (chassis categories) or on the game piece (piece categories).
    Direction = which way that category shoves the robot/ball.

## Key columns

- `chassis_vel_before_*` is the velocity the swerve plant commanded
  into the Jolt step (midpoint handoff); `chassis_vel_after_*` is
  post-contact. `chassis_dv_*` / `chassis_dangvel_*` is therefore what
  contacts did to the robot that step (chassis gravity and damping are
  zero). `plant_delta_*` separates plant-commanded motion.
- `contact_<category>_count/points/penetration_sum_m/penetration_max_m`
  plus the impulse estimates, per category:
  - `piece_chassis` — balls vs chassis. The only ball category whose
    reaction reaches the plant directly.
  - `piece_own_link`, `piece_own_net` — balls vs kinematic links/net.
    Reaction is absorbed by infinite-mass bodies and never reaches
    the plant.
  - `piece_other_robot`, `piece_field`, `piece_ground`, `piece_piece`.
  - `chassis_field`, `chassis_ground`, `chassis_other_robot`.
- `balls_inside_robot_count`, `balls_inside_max_speed_mps`,
  `balls_inside_max_penetration_m` — pieces whose centers are inside
  the union bounds of the robot's own bodies.
- `contact_piece_chassis_rejected_interior_count` — piece-vs-chassis
  contacts rejected/sensored that step as interior-hull contacts
  (below). Rejected contacts do not appear in the category
  aggregates.
- `worst1..4_*` — deepest contacts involving the chassis or balls
  against the own robot: category, penetration, both body identities
  (`kind:name`, e.g. `robot_link:sidepannel`, `net_segment:...`,
  `field:hub_wall`), subshape role flags, normal, robot-frame point,
  ball velocity, relative normal velocity, impulse estimate.
- `contact_step_index` repeats when a log sample fell between physics
  steps; deduplicate on it for per-step analysis.

## Interior hull contact rejection

The first Playground log (24 balls in the basket, no drive input,
robot crept 73 mm with a 0.26 m/s spike) named the source:
`piece_chassis` averaged 29 manifolds/step with worst penetration
mean 36.6 mm / max 72.1 mm against `chassis:base_link` subshapes,
while `piece_own_net` penetration maxed at 1.9 mm and
`piece_own_link` was ~0. The chassis collider is convex hulls
(`auto_hulls`), which fill the basket cavity solid — balls resting
in the basket are deep inside the chassis hull even though the
kinematic link/net colliders contain them correctly. The
solver ejected them every step and the reaction shoved the plant.

Fix: a game-piece vs robot-chassis contact (either body order, any
robot slot) is rejected in `OnContactValidate`, and sensored out in
`OnContactPersisted` (validate is not re-called for a persisting
pair), when both hold:

- penetration > 12 mm — genuine surface contacts penetrate a few mm
  (observed max 1.9 mm); interior hull contacts penetrate tens of
  mm (observed mean worst 36.6 mm). 12 mm separates the populations
  with margin on both sides.
- closing speed along the normal < 1.5 m/s — a fast ball shot at
  the robot can penetrate past 12 mm in one 5 ms step (10 m/s =
  50 mm/step) and must still collide rather than tunnel in.
  Interior/resting balls close slowly; separating contacts are
  always rejected when deep.
- regardless of normal direction. A supporting-contact exemption
  (keep deep mostly-up-normal contacts solid as basket floor
  support) was tried in `af9906e` because rejecting everything let
  ~10-11 of 19 balls fall through the hull floor to the carpet
  (`piece_ground` mean 10.29, creep fixed: chassis dv mean
  0.0458 -> 0.00019 m/s/step, speed max 0.0044 m/s). It caused
  catastrophic ejection in Asher's next two logs — chassis speed
  14.8 and 17.0 m/s, yaw 2246 deg and 10298 deg, ball speeds
  62-74 m/s, robot meters from origin — and was reverted. The
  remaining problem (basket floor support without ejection) is
  briefed in `Docs/BallChassisContactHandoff.md`.

Everything else is untouched: surface piece-vs-chassis contacts keep
full two-way reaction, and piece-vs-link/net/field/ground/piece and
chassis-vs-field/ground/other-robot contacts are never rejected by
this rule. The decision is the pure function
`ShouldRejectInteriorPieceChassisContact` in
`Physics/ContactDiagnostics.h`, unit-tested in
`DrivetrainLoggerTest`.

## What each suspect looks like

- **Balls squeezed between kinematic surfaces (net/basket/rollers),
  ejected into the chassis:** sustained high
  `piece_own_link`/`piece_own_net` penetration sum and
  penetration-impulse estimate while sitting still, matched by
  `piece_chassis` impulse and nonzero `chassis_dv` in a consistent
  direction; `balls_inside_max_penetration_m` stays large;
  `worst*` names the link/net segment and ball. Drive currents climb
  as the plant fights the repeated dv.
- **Ball-vs-chassis friction/normal drag:** `piece_chassis` dominates
  with friction estimate comparable to normal, dv aligned with ball
  motion, worst points on bumper/floor subshapes (`subshape_role`).
- **Field wedging:** `chassis_field` count/penetration sustained,
  worst body2 names the field collider, dv points away from it,
  ball categories quiet.
- **Roller contact forces:** rollers act through analytic forces, not
  Jolt manifolds, so they do not appear as contact categories. If
  `chassis_dv` is large while all contact categories are quiet and
  balls inside are fast, look at roller/motor load columns instead.
- **Plant ingestion amplification:** `chassis_dv` small but plant
  velocity (`chassis_velocity_nwu_*`) or `plant_delta_*` large —
  the contact step is innocent and the handoff is the problem.
