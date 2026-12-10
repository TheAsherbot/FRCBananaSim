# FieldBuilder & Match Guide (Block 8A)

Season packs live in `FRCBananaSim/Resources/Fields/<Season>/`:
`field.json` (schema 1.0.0, WPILib Blue-origin NWU meters), optional
`visual.glb`, WPILib `apriltags.json`. Select with `--field`,
`BANANASIM_FIELD`, `field=` in `banana_sim.cfg`, or a single pack.

FieldBuilder exe edits colliders (Box/Cylinder/Capsule/Ramp, Mirror
X/XY), scoring zones (PieceEntersZone directional entry, RobotInZone
min Z height, Auto/Teleop/Endgame points, timeline gating), piece
spawns, match timing segments, and alliance station poses. Validator
flags invalid zones/timings before save.

Practice Mode: unlimited time, exact (X, Y, Heading) teleport,
Reset Field (pieces + pose, score preserved), Clear Score, all zones
active, DS-mode point values. Match Mode: season auto/grace/teleop
timing, shift gating (AutoWinnerInactive/Active), DS-following clock,
A-Stop safe, timing-mismatch warning (never overrides DS).

Fusion: Field Visuals export mode writes visual.glb +
detected_apriltags.json (AprilTag_<ID>/Tag_<ID> occurrences), no
joint/mass checks. REBUILT_2026 visual.glb still needs official field
CAD export in Fusion; apriltags.json is a placeholder layout to
replace with the official WPILib layout.
