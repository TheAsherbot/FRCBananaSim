# FRCBananaExporter: Autodesk Fusion 360 Robot Exporter Add-In

> **Other copy:** [Docs/FusionAddinGuide.md](../Docs/FusionAddinGuide.md) (keep both copies in sync).

`FRCBananaExporter` is an Autodesk Fusion 360 Python add-in that exports jointed FRC/FTC robot CAD assemblies directly into **FRCBananaSim Robot Data Schema v1.0.0** (`manifest.json`, binary `.glb` visual meshes, and diagnostic report).

---

## 1. Quick Start: How to Install in Fusion 360

1. Open **Autodesk Fusion 360**.
2. Press **`Shift + S`** (or navigate to **Utilities $\to$ ADD-INS $\to$ Scripts and Add-Ins**).
3. Select the **Add-Ins** tab.
4. Click the green **`+`** (Add) icon next to "My Add-Ins".
5. Browse to and select this repository's folder:
   ```
   C:\Game Dev\C++\Projects\FRCBananaSim\FusionAddin
   ```
6. Select **`FRCBananaExporter`** in the list and click **Run**.
   *(Optional: Check **"Run on Startup"** to keep the tool ready whenever Fusion opens).*
7. You will now see the **"Export Robot to BananaSim"** button in Fusion's **Utilities $\to$ Add-Ins** toolbar panel!

---

## 2. Running Diagnostic API Probes (P1 – P5)

Before exporting a full robot for the first time, you can verify Fusion's internal API properties:
1. Open any model or test part in Fusion.
2. Press **`Shift + S`** $\to$ select the **Scripts** tab.
3. Click the green **`+`** icon and select:
   ```
   C:\Game Dev\C++\Projects\FRCBananaSim\FusionAddin\probes
   ```
4. Select **`run_probes`** and click **Run**.
5. Fusion will display a popup verifying:
   * **P1 (Units):** Length in cm, mass in kg, angles in radians.
   * **P2 (Proxy Coordinate Space):** Occurrence world transforms and native-to-proxy mapping.
   * **P3 (Inertia Product Sign):** Determines `FUSION_PRODUCT_SIGN`.
   * **P4 (Revolute Semantics):** Rotation axes and motion limits.
   * **P5 (Mesh Calculator):** TriangleMesh coordinates align with bounding boxes.

---

## 3. The CAD Authoring Contract

BananaSim calculates weight, CoM ($X, Y, Z$), and tip resistance directly from CAD. Follow these standards:

### A. Coordinate System Alignment
* **Front / Intake:** Fusion **$+Z$** (Forward of the robot; $-Z$ is Back)
* **Right Side:** Fusion **$+X$** (Right side of the robot; $-X$ is Left)
* **Top / Up:** Fusion **$+Y$** (Up towards the ceiling; $-Y$ is Down towards the floor)
* *Tip:* Our team's Robot & Configurator coordinate frame ($+X$ Right, $+Y$ Up, $+Z$ Forward) maps seamlessly into the Sidecar Configurator and BananaSim engine, ensuring 100% geometric alignment with zero axis distortion!

### B. Robot Origin & Grounding
* By default, position the design origin `(0,0,0)` at **frame center on the floor plane ($Y = 0$)**.
* If your origin is elsewhere, create a Construction Point named **`ROBOT_ORIGIN`** at frame center on the floor.
* **Ground the chassis:** Exactly **one** base component must be grounded (Right-click chassis $\to$ **Ground**). This marks the root `base_link`.

### C. Physical Materials (Avoid 350 lb Robots!)
* Always assign **Modify $\to$ Physical Material** (e.g. `Aluminum 6061`, `Polycarbonate`, `Steel 4140`).
* Real motors (Kraken X60, Falcon 500, NEO) are dense: assign motor bodies **Steel 4140** (should weigh $\sim 1.1\text{ lbs}$ / $0.50\text{ kg}$).

### D. Moving Mechanisms & Rigid Groups
* Elevators: **Slider Joint** with physical limits.
* Arms & Wrists: **Revolute Joint** with physical limits.
* Bolted/Rigid parts: Assemble using **Rigid Groups** (the exporter merges them into single links).

### E. Branch Pruning & Visibility (Hiding Components)
* The exporter uses **hierarchical recursive branch pruning**:
  * If a parent component is hidden (eye/lightbulb toggled **OFF** in Fusion's browser tree), the exporter **skips that entire branch** and will not inspect any of its children, bodies, or joints.
  * Use this to keep test fixtures, prototypes, or field obstacles in your CAD without having them leak into the sim.

### F. Colliders, Arced Ramps & Sensor Zones
* **`COL_<name>`:** Solid bodies for collision geometry (multiple `COL_*` bodies per component allowed; merged into compound colliders). Automatically excluded from mass and visual mesh rendering so weight is never double-counted.
* **Native Arced Ramps (`COL_arc_*`, `COL_ramp_*`, `COL_hood_*`):**
  * **No manual facet slicing needed!** Model curved shooter hoods, feeder funnels, and intake guide ramps using circular arcs (fillets, revolves, or extruded arc sketches).
  * **Rule:** Must be **circular arcs** (constant radius), not non-uniform splines.
  * The exporter automatically detects cylindrical B-Rep faces (`CylinderSurfaceType`), extracting:
    * Curvature axis vector (`axis`)
    * Cylinder radius (`radiusM`)
    * Sheet thickness (`thicknessM`)
    * Lateral throat width (`widthM`)
    * Angular span (`startAngleDeg` and `sweepAngleDeg`)
  * Emits `"type": "arc_ramp"` and `"role": "ball_guide"` into `manifest.json`.
  * The physics engine discretizes this into 16 tangential compound convex boxes for robot contact, while game pieces use an exact analytic curved-surface arc-ramp solver (the boxes are bypassed for pieces) for seamless ball transit.
* **`ZONE_<role>_<name>`:** Non-colliding trigger volumes (beam breaks, intakes, shooters).
* **Visibility Rule for Proxies:**
  * If visible (eye **ON**): Exported immediately without question.
  * If hidden (eye **OFF**): The exporter will prompt you during export to confirm whether each hidden proxy should be included!

### G. FRC Bumpers (CAD vs Sidecar)
* You do **not** need to model bumpers in CAD! The Sidecar Configurator includes a built-in **Parametric FRC Bumpers** generator that provisions legal perimeter or U-shaped bumper colliders, inertial mass, and viewport wireframes with one click.
* If you *do* model CAD bumpers, tag them with `COL_bumper_*` to exclude them from visual meshes while maintaining collision geometries.
  * If hidden (eye **OFF**): The exporter will prompt you during export to confirm whether each hidden proxy should be included!

---

## 3.5 Field Mode (exporting a field, not a robot)

If the document name contains "field" (or the config sets
`"exportMode": "field"`), the exporter offers **Field mode**:
it writes `field_import.json` (every visible occurrence's
bounding box plus detected AprilTags named
`AprilTag_<id>`/`Tag_<id>`) into `Resources/Fields/<FieldName>/`
— no joints, mass, or sidecar checks. FieldBuilder imports
that file into a field pack. See
[Docs/FieldBuilderAndMatchGuide.md](FieldBuilderAndMatchGuide.md)
for the full field workflow. If the dialog says "Export robot"
for a field document, the name lacks "field" or the installed
add-in is old.

## 4. Configuration (`config/exporter_config.example.json`)

To customize settings for your robot, create `config/exporter_config.json`:
```json
{
  "configVersion": "1.0.0",
  "robotName": "auto",
  "outputDir": "C:/Game Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/Robots",
  "sidecarPath": "./sidecar.json",
  "materialMapPath": "./material_map.json",
  "fusionUp": "+Y",
  "fusionForward": "+Z",
  "robotOrigin": "ROBOT_ORIGIN",
  "revoluteAxisSignShim": true,
  "includeHidden": false,
  "hiddenProxyAction": "prompt",
  "foldJoints": ["fl_*", "fr_*", "bl_*", "br_*"],
  "keepSeparate": [],
  "linkNames": { "Wrist Assembly:1": "arm_wrist_link" },
  "jointOverrides": {
    "arm_shoulder_hinge": { "springFrequency_Hz": 40.0, "springDampingRatio": 1.0 }
  },
  "detachedVisualJoints": ["shooter_flywheel_axle"],
  "noCollider": ["shooter_flywheel_visual"],
  "meshQuality": "normal",
  "meshExclude": ["*Screw*", "*Nut*", "*Rivet*", "*Washer*"],
  "floatSignificantDigits": 9
}
```

---

## 5. Exporting Your Robot

1. Open your robot assembly in Fusion 360.
2. Ensure mechanisms are at or near their home/resting position.
3. Click **Export Robot to BananaSim** in the **Utilities** tab.
4. The add-in will:
   * Safely normalize joints to $0.0$ via `ZeroPoseGuard`.
   * Prune hidden subassembly branches.
   * Prompt for any hidden `COL_*` / `ZONE_*` proxies.
   * Cluster rigid links, construct the BFS kinematic tree, and fold swerve modules into `base_link`.
   * Cross-check `sidecar.json` with difflib "did-you-mean" suggestions.
   * Tessellate visible link meshes into binary `.glb` files.
   * Compute Gate 4 validation checks against Fusion's own whole-assembly mass properties.
   * Restore all joints back to their original positions.
5. Review the resulting **`export_report.md`** and launch `FRCBananaSim`!
