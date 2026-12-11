# FieldBuilder & Match Guide (Block 8A)

## What a field pack is

A season pack is a folder under `FRCBananaSim/Resources/Fields/<Season>/`:

- `field.json` — everything BananaSim needs: field size, colliders,
  game pieces and spawn points, scoring zones, match timing, alliance
  station start poses.
- `visual.glb` (optional) — field visuals exported from Fusion 360.
- `apriltags.json` (optional) — WPILib AprilTag layout.

All positions in `field.json` are meters in WPILib field coordinates:
origin at the Blue alliance wall corner, +X toward the Red wall,
+Y to the left when facing Red, +Z up. Heading 0 faces Red (+X).

The included pack is `REBUILT_2026`. Its colliders/zones/timing are
starting values, `visual.glb` is not included yet (needs official field
CAD exported from Fusion), and `apriltags.json` is a placeholder.

## Building and opening FieldBuilder

```
cmake --build build --config Release --target FieldBuilder
build\Release\FieldBuilder.exe
```

It opens `FRCBananaSim/Resources/Fields/REBUILT_2026` by default.
To open another pack, type its folder path in **Pack dir** and click
**Open**, or pass the path on the command line:
`FieldBuilder.exe FRCBananaSim/Resources/Fields/MySeason`.

## Editing a pack

Four windows:

- **Season Pack** — pack path, Open/Save, season name, field size,
  validator warnings. Fix validator warnings before saving; they mean
  a zone or timing value is invalid.
- **Colliders** — physical field geometry (walls, bumps, structures).
  Each collider has a center and half extents (half its size in each
  axis, meters) and a yaw. **Add Box** adds one. **Mirror X** copies
  it to the other alliance end; **Mirror XY** also flips it across
  the field width. Use mirroring instead of typing the Red copy by
  hand — most field elements are symmetric.
- **Scoring Zones** — where points happen. Two types:
  - `PieceEntersZone`: a game piece entering the zone scores (hub).
    Points per phase (auto/teleop/endgame), optional entry-direction
    requirement (piece must cross moving along the entry plane normal,
    e.g. downward into a hub), optional timeline gating (zone only
    active during its alliance's active shifts).
  - `RobotInZone`: robot inside the zone scores (tower/climb).
    `minRobotZHeightM` is the minimum robot height that counts.
- **Pieces & Timing** — piece spawn points (**Add spawn**), match
  timing (auto duration, post-auto grace, teleop duration), and
  alliance station start poses (X, Y, heading per station).

Click **Save** in Season Pack when done. That writes `field.json`
back into the pack folder. There is no undo — copy the pack folder
first if you are experimenting.

## Making a new season pack

1. Copy `Resources/Fields/REBUILT_2026` to
   `Resources/Fields/<NewSeason>`.
2. Open it in FieldBuilder. In **Season Pack**, set the season name,
   field length/width, and visual GLB filename. Then edit colliders,
   zones, spawns, timing, and stations in their windows. Everything
   is edited in the GUI; you never edit `field.json` by hand.
3. Mirror Blue elements to Red instead of retyping.
4. Save, fix any validator warnings, save again.

## Using a pack in the sim

BananaSim picks the pack in this order: `--field <name|path>`,
`BANANASIM_FIELD` environment variable, `field=` line in
`banana_sim.cfg`, or the single pack under `Resources/Fields/`.
If several packs exist and none is selected, no pack loads and the
Practice / Match tab says "no field pack found" — select one.

## Practice and Match modes

In BananaSim, open the **Practice / Match** tab. It shows the loaded
season name when a pack is found.

- **Practice**: unlimited time, all zones active. Enter X, Y, heading
  and teleport the robot to an exact pose. Reset Field restores
  pieces and robot pose but keeps the score; Clear Score zeroes it.
- **Match**: uses the pack's timing (auto, grace, teleop shifts,
  endgame) and follows the Driver Station clock. It never overrides
  the DS; if DS timing disagrees with the pack it warns.

## Known gaps

- Field colliders and pieces are not yet spawned as physics bodies in
  the main sim scene; scoring/match logic and the HUD work, full
  scene integration is still pending.
- FieldBuilder has no 3D preview yet; it is numeric editors only.
- REBUILT_2026 needs the official `visual.glb` and AprilTag layout.
