# Field Setup Guide — automatic first

You should not hand-build a field. The whole process is two exports
from the official field CAD — one simplified for colliders, one
detailed for visuals — then one import click, then edit only the game
rules CAD cannot know.

## Overview

| Export | Source tab | Format | Becomes |
|---|---|---|---|
| Colliders | **Block CAD** | STEP → Fusion exporter Field mode | `field_import.json` → colliders, AprilTags, field size |
| Visuals | **FE-2026: REBUILT™ Playing Field** (full field) | GLB | `visual.glb` in the pack |

Both exports must share the **same origin and orientation** or the
colliders will not line up with the visuals. Export both tabs as-is
from the same document; do not move anything in either one.

## 1. Open the official field document (Onshape)

Open the official FE-2026 REBUILT Playing Field document. The tabs
that matter:

- **Block CAD** — one simplified assembly of basic blocks. This is
  what colliders are made from. Simple geometry = clean colliders.
- **FE-2026: REBUILT™ Playing Field** — the detailed full field
  (45 instances: perimeter, Outposts, Bumps, Trenches, Hubs, Towers,
  Depots, tape, Fuel). This is what visuals are made from.
- Team Test Elements / Event Test Area / Team Practice Field are
  practice versions. Do not use them for the sim field.

## 2. Export Block CAD for colliders (STEP)

1. Open the **Block CAD** tab.
2. Export tab → format **STEP**. Download the file.

## 3. Run the Fusion exporter in Field mode

1. Open the STEP file in Fusion 360.
2. **Rename the document so the name contains "field"**, for example
   `REBUILT Field Block`. This is how the exporter knows it is a
   field, not a robot.
3. Run the BananaSim exporter. It asks to use **Field mode** — say
   yes. (Or set `"exportMode": "field"` in the exporter config.)
4. It writes `field_import.json` (every visible occurrence's bounding
   box + detected AprilTags named `AprilTag_<id>`/`Tag_<id>`) into
   `Resources/Fields/<FieldName>/`. No joints, mass, or sidecar
   checks.

**Robot-mode trap:** if the exporter dialog says "Export robot" and
the destination is under `Resources\Robots\`, cancel. The document
name does not contain "field" — rename it and run again. If it still
says robot after renaming, your installed add-in is old: pull Dev
(`git pull`) and update/reinstall the Fusion add-in, then retry.

## 4. Export the full field for visuals (GLB, not GLTF)

1. Open the **FE-2026: REBUILT™ Playing Field** tab.
2. Set the configurations first:
   - **Level of detail: High Performance** if offered — the sim does
     not need fabrication detail.
   - **Without Fuel** if offered — game pieces are spawned by the
     sim; baked-in Fuel would be permanent decoration you cannot
     pick up. (If only "With Fuel" exists, export anyway and accept
     the static pieces, or hide the Fuel instances before exporting.)
   - **Welded perimeter**, **Gates Closed** — match the real field.
3. Export tab → format **GLB**. Not GLTF: GLTF can split into
   separate `.gltf` + `.bin` + texture files that get separated;
   GLB is one self-contained binary file, which is what the pack
   stores as `visual.glb`.
4. Resolution/tessellation: if the export dialog offers a resolution
   or quality setting, pick **medium/coarse**, not fine/high. Field
   structures are big flat shapes; fine tessellation only adds
   triangles, file size, and frame cost. Medium is plenty at sim
   viewing distance. If there is no setting, the default is fine.

## 5. Import in FieldBuilder (one click)

```
git pull
cmake --build build --config Release --target FieldBuilder
build\Release\FieldBuilder.exe
```

Easiest: the **Field pack dropdown** at the top lists every pack and
every un-imported Fusion export folder under `Resources/Fields/`
(marked **(import)**). Pick the "(import)" one and it imports
automatically and switches to the new pack. Or paste the export
folder into **Fusion export folder** and click **Import Fusion
Export**. Automatically done for you:

- Colliders from occurrence bounding boxes (carpet/floor/visual-only
  parts skipped)
- AprilTags detected and copied into the pack
- Field length/width inferred from the CAD extent
- Pack folder created under `Resources/Fields/`, `field.json` written,
  `visual.glb` copied if the export has one
- 3D field preview shown immediately in the center panel: drag to
  look around, **WASD+Q/E** to fly, mouse wheel to set fly
  speed, **Reset View** to reframe. Colliders
  are gray 3D boxes with real height, zones red/blue, spawns yellow,
  stations white, AprilTags shown when loaded. If the pack has
  `visual.glb`, the real field model is rendered instead of the
  primitive boxes (zones/spawns/stations/tags still drawn over it)
- Import report: colliders created, parts skipped, tags found

Then place the visuals: copy the GLB from step 4 into the pack folder
(`Resources/Fields/<FieldName>/`) renamed to **`visual.glb`**, and
make sure the Season Pack window's visual GLB filename says
`visual.glb`.

Sanity-check the preview against the real field: colliders should sit
on the structures, nothing offset by half a field or rotated 90°.
If everything is shifted/rotated, the two exports did not share an
origin — re-export both tabs without moving anything.

## 6. AprilTags: one button, any season

AprilTags are the black-and-white squares on the field. The sim needs
one file that says where each tag is. You never download or hunt for
that file: WPILib already installed every season's official layout on
your computer, packed inside its library archives. FieldBuilder finds
them for you.

1. Open your pack in FieldBuilder (step 5).
2. Click **Import AprilTags from WPILib**.
3. It lists every official layout it found in your WPILib install
   (all seasons, welded and AndyMark). Click **Use** next to the one
   for your season and perimeter — welded is the normal competition
   field, AndyMark only if you picked that perimeter in step 4.
4. Done. It writes `apriltags.json` into your pack folder.

That is the whole step, this season and every season after: install
the new WPILib, click the button, pick the new layout. If it says no
layouts found, WPILib is not installed (or is somewhere unusual —
set `BANANASIM_WPILIB_ROOT` to your `wpilib` folder and retry).

REBUILT 2026 also ships with its official layout already in the pack,
so for that field you can skip this step entirely.

## 7. Edit only what automation cannot know

Seeded with defaults, marked in the GUI — this is your part:

Every entry in the right-panel tabs (colliders, scoring zones,
piece types, spawns, stations) is a **collapsible header** like
Sidecar Configurator, showing its name, collapsed by default so
long lists stay readable. Click a header to expand/collapse it,
or use **Expand All / Collapse All** at the top of each tab.
Clicking a collider/zone/spawn in the 3D preview expands and
scrolls to its entry. Each entry has a **name** field inside:
rename it to something you understand (e.g. "Blue Hub Wall",
"Center Fuel 1") and press Enter or click away — the name is
saved in the pack. Duplicate names in the same tab get a
" (2)", " (3)" suffix automatically so headers stay distinct;
empty names are rejected. Zone/piece ids stay stable underneath
(renaming changes the label, not the id).

- **Colliders**: **Add Collider** and **Duplicate Selected** are
  pinned at the top of the Colliders tab. Add creates an editable
  box at field center, selected and expanded; Duplicate copies the
  selected collider offset slightly. Both are one undo step.
- **Scoring Zones**: seeded blue/red zones. Each zone has an
  **Alliance (side)** picker (Blue/Red), a **Scores when** picker
  (PieceEntersZone / RobotInZone), and a **Shape** picker:
  **Box** (cube - half-size X/Y/Z, full size is 2x), **Cylinder**
  (radius + half height), **Wedge** (ramped zone: high edge toward
  the yaw direction, slope falls to zero height opposite; yaw 0 =
  high edge toward Red), **Sphere** (radius). Yaw rotates Box/Wedge
  around Z up. Scoring checks the real shape - a piece above the
  low end of a wedge zone does not score. Set positions, points per
  phase, entry direction, timeline gating. Add/Delete/Mirror.
- **Game Pieces**: configure each piece type here (name, shape
  Sphere/Box/Cylinder/Capsule, diameter, size X/Y/Z, mass,
  friction, restitution, color, intended count). The sim spawns
  pieces from exactly this config (shape and size included, not
  diameter only). Calibrate mass/friction/restitution later in
  the calibration app. If intended count and placed spawns
  disagree, a yellow count warning shows - fix the count or the
  spawns. **Spawn grids**: pick a type, click **Add Grid**. The
  grid is one persistent editable object (collapsible named
  entry), not a pile of individual spawns: edit its name, piece
  type, anchor (Center = position is the grid center, Corner =
  position is the first piece), position, yaw, spacing X/Y and
  count X/Y any time. Preview and sim expand it to pieces at
  load. Old individual spawns still work alongside grids.
  Spawn Z <= 0 means resting height (diameter/2 for a ball).
  **Spawn pieces on load** (left panel, default on): turn off
  to load the field as bare geometry with no game pieces.
  **Compound pieces**: Preset Cone / Preset Indented Prism, or
  Add sub-shape (Box/Sphere/Cylinder/Cone/Frustum/Wedge with
  offset/size/radius). Physics is a compound body, so gripper
  contact uses the indents. Importing a piece mesh GLB with
  automatic convex decomposition is not supported - build the
  piece from primitives.
  **Piece Spawners**: in the Game Pieces tab, pick a piece
  type and click **Add Piece Spawner**, place it, then mirror
  it across a mirror plane for the other alliance (blue/red in
  the event names swaps automatically; see Mirror planes below). A spawner is a
  stocked section: firing its **Add event** puts one piece
  into stock up to **Capacity** (0 = unlimited; **Starting
  stock** is what it begins with), and firing its **Spawn
  event** releases one piece at the spawn position. Velocity
  is whatever the caller passes when firing
  (`FireFieldEvent(name, velocity)`, default zero) - if the
  piece should roll out, build a ramp under the spawner. A
  blocked spawn point waits with stock untouched. Reset
  Field restores starting stock.
  **Fuel (REBUILT 2026)**: name Fuel, Sphere, diameter/size
  0.150 m (approx 5.91 in), mass 0.22 kg, friction 0.65,
  restitution 0.35, color yellow (1, 0.78, 0.10), intended
  count 12 with 12 spawns. These are documented estimates,
  editable in this tab - not official manual measurements.
- **Timing & Stations**: auto/grace/teleop durations, alliance
  station start poses, and each station's **driver-station camera**
  (position, height, heading, pitch, FOV — saved in the pack).
  "View from this camera" previews exactly that view. To set one
  by eye: fly the preview to where the driver stands (below),
  then click **Set alliance camera to current view** in that
  station's entry - position, heading, pitch, and FOV are captured
  into the pack in one undoable step.
- **Preview camera/layers**: free-fly camera, no orbiting.
  Drag = look around from where the camera is, wheel = fly
  speed, FOV slider, Reset View / Top / per-station cam preset
  buttons set the camera pose. **WASD flies** while the mouse is over the
  preview (W/S forward/back along where you look, A/D strafe,
  E/Space up, Q down, Shift = fast, Alt = slow); it does nothing
  while you are typing in a text field. Layer checkboxes toggle Visuals (GLB), Colliders
  (shown translucent over the GLB, depth-sorted so overlaps blend
  correctly), Zones, Pieces, Tags, Stations, Labels independently.
  **Click a collider, zone, or spawn in the preview** to select it:
  it highlights yellow, the right panel jumps to its tab and
  scrolls to its entry. Labels declutter automatically (zones and
  stations win over AprilTags; overlapping labels move or hide,
  which matters most at driver-station camera views).
- **Colliders**: rename, adjust center/size/yaw/pitch/roll, Mirror,
  Delete, Add. Pitch positive raises the +X side (a ramp rising
  toward yaw), roll positive raises the +Y side; both are saved
  in the pack (`pitchDeg`/`rollDeg`, absent = 0 in old packs) and
  used by preview, picking, and physics.
  **Mirroring** uses mirror planes (see "Mirror planes" below):
  select colliders (shift/ctrl multi-select, in the list or the
  preview), then **Mirror Selected Across Plane** or **Mirror
  All Across Plane** in the Mirror Planes tab. The old
  Mirror Red<->Blue / Left<->Right buttons are gone — define
  the plane you want (e.g. field-center plane for the other
  alliance side); name/alliance tokens swap when the copy
  lands on the other half. Every mirror is one undo step.
  **Rotate All Colliders** (top of the Colliders tab) turns the whole
  collider set 90 degrees around **any** axis, one undoable step.
  Field axes are NWU (X = length Blue->Red, Y = width
  South->North, Z = up - not engine Y-up), and the buttons say so:
  **Roll** around the length axis (width <-> height), **Pitch**
  around the width axis (length <-> height), **Yaw** around up
  (90 CW / 90 CCW / 180; yaw quarter turns swap field
  length/width). Roll/pitch are for an import that came in
  standing on end or on its side: field size stays, content
  re-centers and re-grounds on the carpet. Colliders keep their
  shape and full yaw/pitch/roll through the tip; zones (yaw-only)
  may become bounding boxes, named in an orange warning. Tick "Also rotate zones/spawns/stations" to turn those
  together with the colliders instead of colliders only.
- **Season Pack**: season name, field size, visual GLB filename.
- **Undo/redo**: Ctrl+Z / Ctrl+Y (or the toolbar buttons), up to
  100 steps. Covers editor edits including add/delete/mirror/grid
  generate; loading or importing a pack starts a fresh history.

Everything is edited in the GUI. Never edit `field.json` by hand.
Click **Save** when done. If validation fails, Save is refused and
**every** error is listed in the left panel, not just the first -
fix them all, then save again.

Coordinates are meters, WPILib Blue-origin: +X toward Red wall,
+Y left facing Red, +Z up, heading 0 faces Red.

## 8. Use it in the sim

BananaSim selects the pack via `--field <name|path>`,
`BANANASIM_FIELD`, `field=` in `banana_sim.cfg`, or the single pack
under `Resources/Fields/`. Practice / Match tab shows the season name
when loaded. Practice: unlimited time, exact pose teleport, Reset
Field keeps score. Match: pack timing runs from the manual
**START MATCH** button (see Match/practice runtime below) —
Driver Station auto enable is not required to start the clock.

**AprilTags in Main:** the pack's `apriltags.json` tags are
always rendered in the main sim view from the mipmap-safe
texture atlas (0.206 m quad with white margin, 0.1651 m black
border = PnP tag size) at their loaded poses, so you can
visually check tag placement against the field model. **Draw
AprilTag Debug Overlays** toggles only the wireframe overlays —
it never hides the tags from Limelight vision, which detects
this same tag set pixel-only (see Docs/LimelightGuide.md).

## Troubleshooting

- **Exporter says "Export robot" / `Resources\Robots\`** — document
  name lacks "field". Cancel, rename (e.g. `REBUILT Field Block`),
  rerun. Still robot mode → pull Dev and update the add-in.
- **No `field_import.json` after export** — you ran robot mode, or
  looked in `Resources\Robots\` instead of `Resources\Fields\`.
- **FieldBuilder says no field pack / cannot open field.json** — build
  is old; `git pull` and rebuild FieldBuilder (exact command in
  step 5). Run the exe from the repo so it can find `Resources\`.
- **Colliders offset or rotated vs visuals** — the STEP and GLB
  exports did not share an origin/orientation. Re-export both tabs
  untouched from the same document.
- **"Legacy scrambled import" warning / field like 3.06 x 22.55 m** —
  the pack was imported before the coordinate-frame fix. Loading it
  auto-repairs the axes (grounded, not mirrored) as one undoable
  step; click Save to keep the repair. Do not Roll/Yaw it by hand
  to compensate - if colliders were already rotated and saved that
  way, re-import the Fusion export (pick the `(import)` entry in
  the dropdown) for a clean pack.
- **Import report shows 0 colliders** — the Block CAD occurrences
  were hidden or named like carpet/floor/visual-only parts, which are
  skipped. Unhide them in Fusion and re-export.
- **AprilTags missing or wrong** — do not rely on CAD name detection
  (`AprilTag_<id>` / `Tag_<id>`). Click **Import AprilTags from
  WPILib** in FieldBuilder and pick your season/perimeter (step 6).
  There is no loose layout file to find by searching.
- **Whole field visuals offset sideways** — the GLB contains
  outlier geometry (scoring table beside the field). Alignment
  centers the dense field cluster and ignores the table; if a
  residual offset remains, dial **Visual offset** X/Y/Z and
  **Visual yaw** in the left panel and Save.
- **Visuals huge / sim slow** — re-export GLB at medium/coarse
  resolution with the High Performance configuration, Without Fuel.
- **Baked-in game pieces in visuals** — exported With Fuel. Re-export
  Without Fuel if offered; the sim spawns its own pieces.

## What still cannot be automated, and why

- Scoring rules, piece counts, timing, start poses: game rules are not
  in CAD geometry, so they are seeded defaults for you to set.
- Rotated/angled structures become axis-aligned boxes from their
  bounding box; adjust yaw/size in Colliders if needed.
- `visual.glb` field tessellation in Fusion export is not wired yet;
  export GLB from Onshape as in step 4. The 3D primitive preview
  does not need it.
- Field colliders ARE physics bodies in the main sim scene:
  opening Practice / Match creates static Jolt bodies for every
  collider (box/wedge/cylinder, including composite pieces).
  **Two-Way Ramp**: select a box collider, click **Convert
  to Two-Way Ramp** - it becomes ONE object (two wedges
  meeting at a ridge) edited by parameters, not two separate
  pieces: **Ridge offset X** moves the ridge along the slope
  direction, **Ridge height** sets how tall the ridge is,
  **Flat top width** adds a flat section at the top. Editing
  a parameter or the half-size regenerates the parts live;
  the object mirrors/moves/renames/deletes as one thing.
  Slope runs along local X; yaw turns it. If you need to
  hand-edit the pieces, **Split into parts** turns it into
  ordinary grouped wedges (still mirroring/moving together
  as a group). There are no game-specific preset
  conversions - structures are built from the generic
  shapes (Box/Wedge/Cylinder/Bar/Capsule/Sphere/Hull/
  Compound), Boolean Cut, and Generate Collider. Colliders
  already in a pack, including grouped pieces from older
  versions, are unaffected and keep working as they are.
Any collider
  can be Box/Wedge/Cylinder/Bar/Capsule/Sphere/Hull; Cylinder and
  Capsule are vertical (axis Z up), Bar is horizontal (axis
  along local Y, turned by yaw). A wedge slopes down toward
  yaw+180. **Hull** is a convex hull of stored vertices for
  weird-shaped pieces no primitive fits - like the hub's
  wire-shaped back covers: generate one per cover from its
  faces (below), then mirror it across a mirror plane for
  the others; the mirror reflects the outline, so a left
  cover becomes a true right cover. Hulls render solid with
  wireframe edges, collide in Practice/Match as a real Jolt
  convex hull, and move/rotate/measure like any collider.
  The editor shows vertex/face count and volume; editing
  half-size scales the vertices. Convex only: concave
  notches in the outline are filled in, so a cover with a
  real notch needs two hulls.
  **Boolean Cut (subtract)** (Colliders tab): yes, a ramp can
  have a cylinder cut out of the middle. Select the base
  collider (the ramp), pick a cutter collider in the Cutter
  dropdown (make a Cylinder/Box/Sphere collider first and
  position it where the hole goes), set **Segments** (hole
  roundness; more = rounder, more pieces), and **Apply
  Boolean Cut**. The base becomes ONE **Compound**
  collider entry whose sub-hull parts surround the cutout
  - the hole is real physics, balls fall or roll through
  it, and the entry mirrors/moves/renames/deletes as one
  (one physics body). Old grouped pieces from earlier
  cuts merge into one Compound with **Merge selected
  group into ONE Compound** under the Boolean panel. With
  **Keep originals hidden** the base + cutter stay in the
  list ghosted with no physics, so you can unhide, adjust,
  and cut again; uncheck it to delete both originals.
  Ctrl+Z undoes the whole cut. The cutter is drawn
  **magenta** in the preview with a CUTTER label, and
  every collider it overlaps is drawn **orange** and
  listed under the cutter with its shared volume - if the
  list is empty, the cutter touches nothing, so move or
  resize it. If the selected base is not in that list,
  the panel says so instead of failing after Apply; use
  **Select base** next to a listed collider, or **Cut All
  Overlapping** to cut every overlapped collider into one
  Compound entry in one undo step (e.g. one hub cutter
  through all the hub hull segments at once). Any collider
  can be a **Hidden** checkbox ghost with no physics body.
  **Hull Simplifier** (same panel): condense a selected
  Hull/Compound or all of them. Parameters: tolerance
  (max surface move, mm), max vertices per part, coplanar
  angle (drop vertices on near-flat faces), min edge
  (cluster closer vertices), and merge touching parts
  (only when the merged hull adds no more than
  tolerance-worth of volume, so a Boolean hole is not
  filled). The preview line shows parts/vertices/faces
  and volume before -> after plus the worst surface move;
  **Apply Hull Simplifier** is one undo step.
  **One-way colliders**: check **One-way** on any collider
  to make it a gate - bodies moving along the allowed
  direction pass through it, bodies moving against it
  collide. The preview draws a green arrow through the
  collider showing the allowed travel direction. Set it
  with **One-way yaw** (0 = toward Red, 90 = toward
  North) and **One-way pitch** (-90 = straight down,
  0 = level, 90 = up), or the preset buttons. Hub
  deposit: put a box across the hub opening, One-way on,
  pitch -90 (Allow down) - balls drop in, but a ball shot
  from the deposit side hits the gate and cannot score
  back out. **Applies to** chooses Pieces only (the robot
  still collides both ways) or Pieces + robot. Make the
  gate thick enough that a fast ball cannot step over it
  in one physics tick (a few cm at shot speeds). Pair it
  with the scoring zone's **Require entry direction**
  (Scoring Zones tab, entry direction 0,0,-1 = dropping
  in) so even a ball that gets in the wrong way does not
  score. Jolt has no native one-way shape; BananaSim
  rejects the contact when the approach velocity is along
  the allowed direction, and latches a blocking contact
  until separation so a rebound cannot slip through.
  Editor numbers are labeled by axis: X = Blue->Red
  (field length), Y = South->North (width), Z = up; collider
  size is half-size, so full size is 2x the number. Every
  number box accepts a math expression - type `0.901700 / 2`,
  `(1.2 + 0.3) * 2`, or `pi / 4` and press Enter (or click
  away) to evaluate; `+ - * / % ^`, parentheses, and `pi`
  work. Invalid math turns red on Enter so you can fix it;
  clicking away reverts to the old value.
- **Alignment**: **Move All Colliders** (top of Colliders tab)
  translates colliders by step buttons or a typed delta, with an
  option to also move zones/spawns/stations/grids. The left-panel
  **Visual offset** moves only the GLB visuals - independent.
  **Measure Faces** (above the preview): click any two faces -
  visual, collider, scoring zone, spawn/piece, spawn-grid
  piece, station (post, heading, or DS camera), or AprilTag,
  in any pair and any order (face 1 magenta, face 2 green;
  each click takes the nearest face). Layer toggles are
  respected: a hidden layer is not pickable, so turn a layer
  off to measure behind it. Both faces are labeled, and it
  shows face separation along face 1's normal, center-to-center
  distance, click-to-click distance, and the delta XYZ, with
  copy buttons for each. For a collider+visual pair it also
  shows the snap axis + signed amount first: snap moves ONLY
  along the face normal (one axis for a flat axis-aligned
  face) - where on each face you clicked does not matter.
  **Snap visuals** moves the GLB face onto the other face.
  **Move <item> onto other face** moves just that collider,
  zone, spawn, spawn grid, or station onto the other face
  (normal component only). Two visual faces are measure-only. AprilTag + visual face
  shows tag center, face center, and center-to-center delta,
  with **Align ALL AprilTags to face center** and **Align ALL
  AprilTags to clicked point** (use clicked point when the
  CAD face is large — its center is not where the tag sits);
  X/Y/Z checkboxes mask axes. Tag moves are in Ctrl+Z undo. One undo step per move.
  Clicking a visual face also groups the whole CAD face (all
  connected coplanar triangles highlight green, yellow marker =
  face center) and shows its triangle count, area, face center
  (area-weighted centroid), bounds center, and the align delta.
  **Align collider center to face center** moves the clicked
  collider so its center sits on the face center; uncheck X/Y/Z
  to align only some axes (e.g. X+Y keeps the collider height).
  One undo step. The **Align to Face** button (next to Measure
  Faces) goes straight to this: click the collider and the
  visual face, in either order.
- **Generate Collider** (above the preview, next to Measure
  Faces): click visual GLB faces to select them (plain click
  adds the whole CAD face, Shift/Ctrl+click toggles it off,
  **Clear selection** empties). With **Include surrounding
  geometry** on, the fit also uses the connected triangles
  around your selection, tightly bounded by distance from the
  selection and stopping at sharp feature edges (where one
  part ends and the assembly it touches begins), so one face
  must not swallow a whole hub - an orange warning appears if
  it still grabs thousands of triangles; uncheck it then.
  That is how clicking one facet of a climb bar still finds
  the whole bar. The **Hull** candidate always follows the
  faces you selected only, never the surrounding geometry. It fits Box, Wedge, vertical
  Cylinder, vertical Capsule (also the sphere approximation;
  there is no Sphere collider shape), and Bar (horizontal
  cylinder - axis figured from the surface normals, which are
  perpendicular to a cylinder's axis, plus the point spread),
  and **Hull**: the convex hull of the selected vertices,
  following the exact outline of a weird-shaped piece (the
  hub back covers). The **Hull simplification** slider
  (0-50 mm) trades vertex count for outline accuracy; an
  exact-ish hull at 1 mm is listed too when simplification
  loses vertices, both capped at 64 vertices. Clicking one
  flat cover face extrudes its polygon to a thin solid
  (12 mm), so a single face is enough. A clean primitive
  still ranks above a hull of itself; the hull wins when the
  outline is genuinely weird. When the selection is concave
  or curved (a funnel segment, an L), a **Hull xN compound**
  candidate also appears: the selection split into
  overlapping hull parts that hug the notch one convex hull
  would fill. Generating it creates all parts as one group,
  so mirror/move carry them together.
  Candidates are listed best-first with RMS surface error,
  coverage, and volume; the chosen one shows as a cyan ghost.
  Each candidate names its axis: Cylinder/Capsule are vertical
  (Z up - a short one is a flat disc, and says so), Bar is the
  horizontal one along a climb bar.
  **Automatically rotate to fit selection** (on by default)
  lets the fit rotate in full yaw/pitch/roll from the face
  normals / point spread: clicking a sloped ramp face offers a
  Wedge whose slope angle matches the face (usually best) and
  a pitched Box slab. Uncheck it for axis-aligned candidates
  only - the ghost and candidate list update live when you
  toggle it.
  Pick an alternative if the best guess is wrong, then
  **Generate collider** creates it in the Colliders tab
  (undoable, edit freely after). Limits: Cylinder/Capsule
  candidates stay vertical (Bar may incline); if the surrounding
  expansion grabs a whole frame instead of one part, uncheck
  it and select the part's faces by hand. High RMS / low
  coverage means the selection is not one primitive - split it.
  Game pieces: opening Practice / Match spawns the
  pack's pieces with their configured shape/size/mass/friction/
  restitution/color, and Reset Field respawns them at the pack
  layout. A piece type with an intended count but no placed spawns
  gets that many pieces in a centered grid; a count/spawn mismatch
  is warned about, never silently topped up.

## Mirror planes, multi-select, and preview layers

- **Mirror Planes tab** (right side): create planes by offset
  from a face, between two faces, at an angle from a face or
  edge, offset from another plane, custom point+normal, or
  field center. The Create Plane GUI only shows the inputs the
  selected mode needs (Select Face 1 / Face 2 / Edge buttons arm
  the next preview click). Mirroring replaces the old
  Mirror Red<->Blue / Left<->Right buttons: select items
  (shift-click range, ctrl-click toggle, in the list or the 3D
  preview; plain click single-selects), then **Mirror Selected
  Across Plane**. Options: replace existing counterpart
  (never overwrites a source piece), mirror in place (no
  copy), and Mirror All (optionally including
  zones/spawns/grids/spawners). Name/alliance/event tokens
  swap when the copy lands on the other field half.
- **AprilTags** section in the same tab: move all tags by
  X/Y/Z offset and yaw about field center; saved to
  `apriltags.json` on pack Save with a timestamped backup.
- Preview layer toggles include **Planes** and **Carpet**;
  measured-face highlights respect their layer toggle.
- Entry headers collapse only via the arrow; clicking the
  header body selects.
- Numeric fields accept units and expressions (`7"`,
  `5mm + 7"`, `1/4rad + 72deg`).
- Import folders never appear in the pack dropdown, and
  importing over an existing pack backs up `field.json` to a
  timestamped `.bak` first.

## Match/practice runtime

- The field pack auto-loads at Main startup (configured pack
  from `banana_sim.cfg` `field=`, else first pack); switch
  packs with the dropdown in Practice / Match.
- Station cameras are always defined; robot start poses are
  optional per station (`hasStartPose`, saved in field.json)
  and the runtime start pose is picked in Practice / Match.
- **Start zones** are enforced in Match mode (violations block
  Teleport, shown red) and warn-only in Practice (yellow).
- **Timeline segments** are generic and may overlap/stack
  (e.g. a points-multiplier overlay on top of a hub shift);
  overlaps and gaps are yellow warnings, saving is allowed.
  A scoring zone with "Gated by match timeline" checked only
  scores when an applicable segment allows its alliance;
  points multiplier is the product over covering segments.
- **Piece spawners** are generic (stock, capacity, spawn/add
  events, spawn area with yaw/pitch/roll); no game-specific
  human-player logic.
- Pieces spawn asleep and Jolt runs multithreaded, so a full
  field of pieces settles instead of exploding.
- **START MATCH**: Match mode has a manual **START MATCH**
  button (plus Stop/Restart and a live status line showing
  running/stopped, elapsed time, phase, and current
  timeframe). The match clock, shifts, scoring gates, and
  indicator lights run from Start — Driver Station auto
  enable is not required.

## Indicator lights

Scoring Zones tab, "Indicator lights" section: place a glowing
strip/box on a field element (e.g. the hub), pick **which
hub** (Blue/Red) and **on during timeframes** (checkboxes
for any match-timing segments like Transition Shift / Shift
1; none picked = always on). Optionally also require a
chosen gated scoring zone to be active — the light is on
only when a picked timeframe **and** that zone are both
active. Geometry is its own box, or **Pick face** and click
visual-mesh or collider faces in the preview: each whole
connected coplanar face (not one triangle) becomes part of
the light, picking is additive across multiple faces, and
no duplicate box is drawn. Set **Flash last (s)** +
**Flash speed (Hz)**. In Main it glows bright while on,
flashes at the set speed during the last X seconds before
the timeframe/zone ends, and goes dim (12%) outside it.
Practice = lit. Mirror across plane flips the hub color,
reflects the picked faces/box, swaps the gated-zone token,
and keeps the timeframes.
