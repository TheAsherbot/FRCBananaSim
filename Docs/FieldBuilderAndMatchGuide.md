# Field Setup Guide — automatic first

You should not hand-build a field. Export it from Fusion, import it,
then edit only the game rules CAD cannot know.

## 1. Export from Fusion 360 (automatic)

1. Open the field CAD in Fusion.
2. Run the BananaSim exporter. If the document name contains "field"
   it asks to use **Field mode** — say yes. (Or set
   `"exportMode": "field"` in the exporter config.)
3. It writes `field_import.json` (every visible occurrence's bounding
   box + detected AprilTags named `AprilTag_<id>`/`Tag_<id>`) into
   `Resources/Fields/<FieldName>/`. No joints, mass, or sidecar checks.

## 2. Import in FieldBuilder (one click)

```
cmake --build build --config Release --target FieldBuilder
build\Release\FieldBuilder.exe
```

Paste the export folder into **Fusion export folder**, click
**Import Fusion Export**. Automatically done for you:

- Colliders from occurrence bounding boxes (carpet/floor/visual-only
  parts skipped)
- AprilTags detected and copied into the pack
- Field length/width inferred from the CAD extent
- Pack folder created under `Resources/Fields/`, `field.json` written,
  `visual.glb` copied if the export has one
- Primitive field preview shown immediately (colliders gray, zones
  red/blue, spawns yellow, stations white)

## 3. Edit only what automation cannot know

Seeded with defaults, marked in the GUI — this is your part:

- **Scoring Zones**: seeded blue/red zones. Set real positions, points
  per phase, entry direction, timeline gating. Add/Delete/Mirror.
- **Pieces & Timing**: piece type size/mass/friction, spawn positions,
  auto/grace/teleop durations, alliance station start poses.
- **Colliders**: rename, adjust center/size/yaw, Mirror, Delete, Add.
- **Season Pack**: season name, field size, visual GLB filename.

Everything is edited in the GUI. Never edit `field.json` by hand.
Click **Save** when done (no undo — copy the pack folder to experiment).

Coordinates are meters, WPILib Blue-origin: +X toward Red wall,
+Y left facing Red, +Z up, heading 0 faces Red.

## 4. Use it in the sim

BananaSim selects the pack via `--field <name|path>`,
`BANANASIM_FIELD`, `field=` in `banana_sim.cfg`, or the single pack
under `Resources/Fields/`. Practice / Match tab shows the season name
when loaded. Practice: unlimited time, exact pose teleport, Reset
Field keeps score. Match: pack timing following the DS clock.

## What still cannot be automated, and why

- Scoring rules, piece counts, timing, start poses: game rules are not
  in CAD geometry, so they are seeded defaults for you to set.
- Rotated/angled structures become axis-aligned boxes from their
  bounding box; adjust yaw/size in Colliders if needed.
- `visual.glb` field tessellation in Fusion export is not wired yet;
  the primitive preview does not need it.
- Field colliders/pieces are not yet spawned as physics bodies in the
  main sim scene; scoring/match logic and HUD work.
