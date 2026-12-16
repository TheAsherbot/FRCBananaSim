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

1. **Fill Basket** (count slider 1–48, default 24) — places
   balls under the whole net profile (basket span first, then
   the intake slope spans) using computed hex packing from the
   live net station geometry, bottom layer first, zero-velocity
   spawn; candidates intersecting robot link/roller colliders
   are rejected. The status line reports how many fit. The
   Playground ball pool is 64 (`kMaxProjectiles`).
2. **Contact Diagnostics Recording → Start Recording**.
3. Sit still ~5 s (Robot Enabled, no WASD input) — this isolates
   trapped-ball force.
4. Drive / try to hold position ~10 s with WASD + K/L.
5. **Stop Recording → Export Log CSV**. Same `banana_sim_log.csv`
   format and columns as Main (DriverStation test column is always
   false in Playground; everything else is filled from the playground
   robot state). Switching scenes or reloading the robot stops the
   recording automatically; captured samples are kept for export.

The instrumentation itself does not change physics. Ball contact
is fully two-way: mechanism links and net segments are subshapes
of the one dynamic chassis body, and ground/field-backed pieces
against the robot use implicit Hunt-Crossley compliant contact
with equal-and-opposite impulses, so internal ball forces cancel
on the robot.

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
  - `piece_own_link`, `piece_own_net` — balls vs own mechanism
    links/net segments (subshapes of the chassis body, so their
    reaction reaches the plant and cancels against the other
    internal surfaces).
  - `piece_other_robot`, `piece_field`, `piece_ground`, `piece_piece`.
  - `chassis_field`, `chassis_ground`, `chassis_other_robot`.
  - `other` — everything that fits no category above.
- `balls_inside_robot_count`, `balls_inside_max_speed_mps`,
  `balls_inside_max_penetration_m` — pieces whose centers are inside
  the union bounds of the robot's own bodies.
- `contact_piece_chassis_rejected_interior_count` — reserved telemetry
  column, always 0: interior piece-vs-chassis contact rejection
  was removed entirely; all piece-vs-chassis contacts use full
  two-way reaction (mutable-compound subshapes + compliant
  Hunt-Crossley contact for ground/field-backed pieces, nets
  stay rigid). Kept in the CSV so old log parsers keep working.
- `worst1..4_*` — deepest contacts involving the chassis or balls
  against the own robot: category, penetration, both body identities
  (`kind:name`, e.g. `robot_link:sidepannel`, `net_segment:...`,
  `field:hub_wall`), subshape role flags, normal, robot-frame point,
  ball velocity, relative normal velocity, impulse estimate.
- `contact_step_index` repeats when a log sample fell between physics
  steps; deduplicate on it for per-step analysis.

## What each suspect looks like

- **Balls squeezed between robot surfaces (net/basket/rollers),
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
