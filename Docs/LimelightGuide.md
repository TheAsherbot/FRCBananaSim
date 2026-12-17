# Limelight / Camera Configuration Guide

BananaSim simulates Limelight-style vision cameras defined in the
robot sidecar (`cameras[]`). Configure them in the GUI — never
hand-edit `sidecar.json`. At runtime Main publishes Limelight
NetworkTables (NT4) topics, serves an MJPEG stream, a web UI, and
a REST API per camera, and renders the camera view with optics
(distortion, exposure, motion blur, sensor noise, bloom).

Detection in GPU simulation mode is **100% pixel-based**: rendered through
openGL 3.3 PBR (with mipmap-safe `tag36h11` 0..586+ AprilTag boards,
shadows, arena glare, distortion, motion blur, and rolling shutter),
transferred via non-stalling async double-buffered `GL_PIXEL_PACK_BUFFER`
readback even when the preview window is closed, and solved strictly from
camera pixels:

- **AprilTag (`apriltag`):** Real `AprilRobotics/apriltag` C detector +
  distortion-aware C++ `solvePnP` (`IPPE-Square` single-tag ambiguity,
  multi-tag Levenberg-Marquardt PnP, gyro-assisted MegaTag2, dynamic
  `stddevs`).
- **Color (`color`):** Pixel-space RGB -> OpenCV HSV thresholding,
  3x3 erosion/dilation morphology, 8-connected contour extraction,
  aspect/fullness filtering & sorting, plus live Binary HSV Mask Preview.
- **Neural Detector / Classifier (`detector` / `classifier`):** Real
  ONNX Runtime C++ CPU inference for user `.onnx` + `labels.txt`, with a
  built-in pure-pixel HSV + circularity/solidity fallback when no `.onnx`
  is attached.
- **Headless (No-GL) Fail-Closed Policy:** `FRCBananaSimHeadless` has no
  OpenGL context; vision is disabled by default unless
  `--allow-analytical-vision-headless` is explicitly passed.

## 1. Add a camera (Sidecar Configurator)

Open your robot in the Sidecar Configurator and go to the
**CAMERAS & VISION (LIMELIGHT / SYSTEMCORE)** panel. Quick-add
buttons:

- **+ Dedicated Limelight (LL3G/LL4)** — `limelight_hw`, preset
  `limelight_3g`, NT table = camera name (`limelight`, then
  `limelight_1`, …), mount offset (0.25, 0, 0.35) m, default
  AprilTag pipeline in slot 0.
- **+ SystemCore USB (limelightsc0..3)** — `systemcore_usb`, next
  free USB port 0–3, NT table `limelightsc<port>`, preset
  `arducam_ov9281`, mount offset (0.20, 0.10, 0.30) m. These run
  on the simulated SystemCore CM5 CPU budget: enough load
  throttles effective FPS and adds latency (see §7).
- **+ Driver USB Camera** — `driver_usb`, preset
  `generic_usb_webcam`, no NT table, no pipelines, no vision
  results. Passive view only.

Then edit the selected camera:

1. **Hardware & NT4 Settings** — Camera Name, Enabled, Camera
   Kind, Hardware Preset + **Apply Preset Specs** (changing the
   dropdown alone does not change specs; Apply fills resolution,
   FOV, distortion=0, shutter, and target FPS), SystemCore USB
   Port (systemcore only; renames the NT table to match), NT4
   Table Name, Target FPS, Active Pipeline (0–9).
2. **Mounting Pose (NWU)** — Parent Link (empty/root link if
   unset), **Keep World Pose on Parent Change**, and
   X Forward / Y Left / Z Up (m) plus Roll/Pitch/Yaw (deg)
   relative to the parent link. These fields accept
   **unit expressions**: double-click / Ctrl+click / right-click
   and type e.g. `12"`, `1ft+2in`, `30cm`, `(0.2m+5mm)`,
   `1/4rad + 72deg`, `pi/4`. Values are converted to the field's
   unit (m or deg) and clamped to the slider range.
3. **Calibration & Optics** — resolution, horizontal/vertical
   FOV, `fx/fy/cx/cy`, Brown-Conrady distortion
   (`k1,k2,k3,p1,p2`), optional intrinsics import (§4), shutter
   mode (global/rolling + readout ms), exposure, gain, black
   level, sensor noise, bloom.
4. **Pipelines (0..9)** — add slots, set name/type and per-type
   options (§5). Not shown for driver cameras.
5. **Remove Selected Camera** at the bottom.

Save the sidecar from the configurator as usual. Validation
rejects duplicate camera names, duplicate NT tables (vision
cameras), duplicate SystemCore ports, unknown parent links,
non-positive resolution/FPS/exposure, FOV outside (5, 175)°,
active pipeline outside 0–9, duplicate pipeline slots, and
unknown AprilTag families.

If the sidecar defines no cameras, Main's Limelight studio
(§6) offers **Enable Virtual Limelight Fallback (/limelight)**:
a temporary `limelight_3g` at (0.25, 0, 0.35) m pitched −15°
for testing. It is not saved to the sidecar. Note the web/
MJPEG/REST servers only start if the sidecar had at least one
camera at launch, so the fallback camera gets NT4 topics but
no web ports.

## 2. Sidecar `cameras[]` schema (reference)

Written by the configurator; listed here so you can read a
sidecar, not edit it by hand.

| Field | Meaning |
|---|---|
| `name` | Unique camera name |
| `enabled` | Disabled cameras publish nothing |
| `cameraKind` | `limelight_hw`, `systemcore_usb`, `driver_usb` |
| `hardwarePreset` | One of the 11 presets in §3 |
| `systemcoreUsbPort` | 0–3 for `systemcore_usb`, else −1 |
| `ntTableName` | NT4 table, e.g. `limelight` → `/limelight/...` |
| `parentLink` | Manifest link the mount pose is relative to (omitted = root) |
| `mountOffset_m` | `[x, y, z]` NWU meters in parent-link frame (x fwd, y left, z up) |
| `mountRotationQuat` | `[w, x, y, z]` NWU orientation |
| `targetFps` | Evaluation rate cap |
| `activePipeline` | 0–9 |
| `intrinsics` | `widthPx`, `heightPx`, `fx`, `fy`, `cx`, `cy`, `horizontalFovDeg`, `verticalFovDeg`, `k1`, `k2`, `k3`, `p1`, `p2`. `fx/fy` ≤ 0 derive from FOV; `cx/cy` ≤ 0 default to image center |
| `optics` | `shutterMode` (`global`/`rolling`), `rollingShutterReadoutS`, `exposureTimeMs`, `gain`, `blackLevel`, `sensorNoiseStdDev`, `bloomIntensity` |
| `pipelines[]` | `index`, `name`, `type`, `jsonDumpEnabled`, `tagFamily`, `decimate`, `enableMegaTag2`, `imuMode`, `targetClasses`, `minAreaPct`, `maxAreaPct`, `hsvMin`, `hsvMax`, `cropRect` |

A vision camera with no pipelines gets a default AprilTag
pipeline (slot 0, `tag36h11`, MegaTag2 on) at runtime.

## 3. Hardware presets

**Apply Preset Specs** fills resolution, FOV, shutter, and FPS
(distortion zeroed, focal lengths derived from FOV). Preset
intrinsics are **approximate** — good enough to develop against,
not a substitute for calibrating your real camera (§4).

| Preset | Resolution | FOV H×V | Shutter | FPS |
|---|---|---|---|---|
| `limelight_2_plus` | 640×480 | 59.6°×45.7° | rolling 12 ms | 90 |
| `limelight_3` | 1280×960 | 62.5°×48.9° | rolling 12 ms | 90 |
| `limelight_3a` | 1280×800 | 54.5°×42.0° | global | 90 |
| `limelight_3g` | 1280×800 | 82.0°×56.2° | global | 90 |
| `limelight_4` | 1280×800 | 82.0°×56.2° | global | 120 |
| `arducam_ov9281` | 1280×800 | 70.0°×46.0° | global | 120 |
| `arducam_ov9782` | 1280×800 | 75.0°×50.0° | global | 100 |
| `arducam_ov2311` | 1600×1300 | 75.0°×62.0° | global | 60 |
| `innomaker_ov9281` | 1280×800 | 70.0°×46.0° | global | 120 |
| `generic_usb_webcam` | 640×480 | 60.0°×46.0° | rolling 16 ms | 30 |
| `custom` | — (Apply changes nothing) | | | |

## 4. Camera intrinsics calibration import (optional)

Only if you calibrated your real camera. In **Calibration &
Optics**, paste the path into **Intrinsics Calibration JSON
Path** and click **Import Camera Intrinsics Calibration JSON**.
Accepted sources:

- **Limelight web UI** calibration page — download the
  calibration result JSON from your real Limelight.
- **PhotonVision** calibration export (`calibrations[]` wrapper;
  the entry matching the current resolution is picked, else the
  first).
- **OpenCV-style** JSON: `camera_matrix` (or `cameraMatrix`,
  `cameraIntrinsics`, `K`, `intrinsics`) + `distortion_coefficients`
  (or `distortionCoefficients`, `distCoeffs`, `distortion`, `D`,
  in OpenCV order k1,k2,p1,p2,k3), or flat `fx/fy/cx/cy` +
  `k1..k3/p1/p2`, with `width`/`height` (or `image_width`/
  `image_height`, `resolution`).

Import overwrites resolution, fx/fy/cx/cy, FOV (recomputed),
and distortion for that camera. This is lens calibration, not
robot mechanism calibration (`calibrated.json` is unrelated —
see Docs/CalibrationConfiguratorGuide.md).

## 5. Pipelines: supported vs schema-only

Pipeline types in the dropdown: `apriltag`, `detector`,
`color`, `classifier`, `python_snapscript`. Slots 0–9; switch
live via NT `pipeline`, the web UI, REST, or the studio panel.

- **`apriltag` — supported.** Detects field AprilTags
  (from the field pack's `apriltags.json`) within 0.08–14 m,
  facing the camera, inside crop, unoccluded (Jolt raycast,
  toggleable), area within min/max %. Options: **Tag Family**
  dropdown — `tag36h11` (FRC), `tag16h5`, `tag25h9`,
  `tagCircle21h7`, `tagCircle49h12`, `tagCustom48h12`,
  `tagStandard41h12`, `tagStandard52h13` (preset list only, no
  free text; an unknown value already in the sidecar stays
  visible and is flagged by the linter until you pick a preset).
  Note: the family is validated/stored, but detection treats
  every loaded field tag as a 6.5 in tag regardless of family.
  **Decimate** (1–8) raises the motion-blur dropout threshold
  and lowers SystemCore CPU cost. **Enable MegaTag2** gates the
  `botpose_orb*` topics. **IMU Mode** is stored but currently
  has no effect on results.
- **`detector` — supported** for game pieces: projects live
  field pieces, optional **Target Classes (csv)** filter
  against piece type ids, area/crop/occlusion filtering.
  Publishes `tclass`, `rawdetections`, `tcornxy`.
- **`color` — partially supported.** Same game-piece
  projection as detector (no target-class filter); the
  HSV min/max fields are stored but **not used** — there is no
  color thresholding. Treat it as detector without classes.
- **`classifier` — schema-only.** Configurable and counted in
  the SystemCore CPU model, but produces no detections:
  `tv=0` always.
- **`python_snapscript` — schema-only.** No script execution;
  `tv=0` always.

Common options: Min/Max Area (%), Crop
`[xMin,xMax,yMin,yMax]` in normalized −1..1 coordinates,
JSON Dump Enabled (publishes the `json` NT topic).

## 6. Running in Main

CLI flags (Main):

```
--nt4-host <ip>    Robot NT4 server IP in client mode (default 127.0.0.1)
--nt4-port <port>  NT4 port (default 5810)
--nt4-server       Run embedded standalone NT4 server instead of client
--no-vision-web    Disable Limelight Web UI / MJPEG / REST servers
```

By default Main is an NT4 **client** connecting to your robot
code's NT server (sim robot code on the same machine:
127.0.0.1:5810), like a real Limelight. Use `--nt4-server` to
run a standalone NT server instead (e.g. no robot code; point
Shuffleboard/Glass at this machine).

**Every Limelight starts inactive (OFF) when the sim starts.**
An inactive Limelight does not render, detect, stream MJPEG, or
publish detections — robot code sees one cleared state
(`tv=0`, zeroed `botpose*`) so no stale pose lingers. Turn each
Limelight on individually with its **Turn On** button at the top
of the Camera & Vision Studio panel (or the Turn On button /
`POST /config {"active":true}` in its web UI/REST); **Turn Off**
clears it again the same way. Power state is runtime-only and
never saved — the sidecar `enabled` field only defines that the
camera exists, and every sim start begins with all Limelights
off. (Headless exception: `--allow-analytical-vision-headless`
is the explicit opt-in and turns cameras on, since there is no
button to click.)

In Main, open **Limelight & Camera Optics** (menu or the
Limelight button) for the studio panel: NT4 host/port/reconnect,
Jolt Occlusion toggle, per-camera web UI link, live preview
with 2D detection overlay, tv/tx/ty/ta/tid/cl/tl readout, MT1/
MT2 botpose readout, and live profile tuning (§8).

AprilTags are also drawn in the main 3D view (Visuals & Camera
tab → **Draw AprilTags**, on by default) so you can check tag
placement against what the camera should see.

## 7. NT4 topics

Per vision camera, under `/<ntTableName>/` (driver cameras
publish nothing). Published:

| Topic | Type | Meaning |
|---|---|---|
| `tv` | double | 1 = valid target, 0 = none |
| `tx`, `ty` | double | Target angles (deg, distortion-applied) |
| `txnc`, `tync` | double | Target angles (deg, no distortion) |
| `ta` | double | Target area % of image |
| `tid` | double | Best AprilTag ID (−1 none) |
| `tclass` | string | Best detector/color class (piece type id) |
| `getpipe` | double | Active pipeline index |
| `getpipetype` | string | Active pipeline type |
| `cl` | double | Capture latency ms (claimed, see Caveats) |
| `tl` | double | Pipeline latency ms (claimed, see Caveats) |
| `hb` | double | Frame counter heartbeat |
| `t2d` | double[17] | Limelight t2d summary array |
| `tcornxy` | double[] | Pixel corners, 8 per target |
| `rawfiducials` | double[] | 7 per tag: id, txnc, tync, ta, distToCam, distToRobot, ambiguity |
| `rawdetections` | double[] | 12 per detection: classId, txnc, tync, ta, 8 corner coords |
| `botpose` | double[11] | MT1 pose, field-center origin |
| `botpose_wpiblue` | double[11] | MT1 pose, WPILib blue origin |
| `botpose_wpired` | double[11] | MT1 pose, WPILib red origin |
| `botpose_orb`, `botpose_orb_wpiblue`, `botpose_orb_wpired` | double[11] | MegaTag2 poses (only when MegaTag2 enabled and a tag is seen) |
| `stddevs` | double[12] | MT1[6] + MT2[6] standard deviations |
| `camerapose_robotspace` | double[6] | Camera mount pose (fwd, right, up, roll, pitch, yaw deg) |
| `camerapose_targetspace`, `targetpose_cameraspace`, `targetpose_robotspace`, `botpose_targetspace` | double[6] | Best-tag relative poses |
| `json` | string | Results JSON (only when pipeline JSON dump is enabled) |

Botpose arrays are `[x, y, z, roll, pitch, yaw, latencyMs,
tagCount, tagSpan, avgTagDist, avgTagArea]` (meters/degrees).

Subscribed (robot code → sim), same table:

| Topic | Effect |
|---|---|
| `pipeline` | Switch active pipeline (0–9) |
| `robot_orientation_set` | `[yaw, yawRate, pitch, pitchRate, roll, rollRate]` — MegaTag2 heading (§9) |
| `camerapose_robotspace_set` | `[fwd, right, up, roll, pitch, yaw]` mount override |
| `crop` | `[xMin, xMax, yMin, yMax]` crop override |
| `fiducial_id_filters_set` | Only detect these tag IDs |
| `fiducial_downscale_set` | Stored; affects nothing yet |
| `imu_mode_set` | Stored; affects nothing yet |
| `ledMode`, `camMode`, `stream`, `snapshot` | Stored; no visible effect yet |

## 8. Web UI, MJPEG, REST, and `limelight_profiles.json`

Unless `--no-vision-web`, each camera (index `i` in sidecar
order, driver cameras included) gets three localhost servers:

| Service | Port | Notes |
|---|---|---|
| MJPEG stream | `5800 + 10*i` | `http://127.0.0.1:5800/stream.mjpg` for camera 0 |
| Web UI | `5801 + 10*i` | `http://127.0.0.1:5801/` — feed, results, pipeline/exposure controls, camera switcher |
| REST JSON | `5807 + 10*i` | Endpoints below |

REST endpoints: `GET /status` (camera list with ports, FPS,
cl/tl, SystemCore load), `GET /results` (same payload as the
`json` topic), `GET /config`, `POST /config` (patch
`activePipeline`, `exposureTimeMs`, `gain`, `blackLevel`,
`sensorNoiseStdDev`, `bloomIntensity`, `shutterMode`,
`mountOffset_m`, `mountRpyDeg`, `pipelinePatch{index,type,
tagFamily,decimate,enableMegaTag2,jsonDumpEnabled}`),
`POST /reset` (back to sidecar defaults).

Runtime tuning from the web UI, REST, or studio panel is saved
to **`limelight_profiles.json`** (in
`FRCBananaSim/Resources/Config/`, resolved relative to the
launch directory) as per-robot, per-camera overrides: active
pipeline, exposure, gain, black level, sensor noise, bloom,
shutter, mount pose, and pipeline overrides. Overrides are
merged over the sidecar at startup and **never modify
`sidecar.json`**. Reset (web UI / REST `/reset` / studio
**Reset to Sidecar Defaults**) clears that camera's override.
If tuning seems to "stick" after editing the sidecar, reset the
profile first.

SystemCore cameras share a CPU budget model: pipeline type,
resolution, decimate, and FPS set the load; above ~45% load,
effective FPS scales down and latency penalty grows. Dedicated
Limelight hardware cameras are not throttled.

## 9. MegaTag2 orientation

With **Enable MegaTag2** on an AprilTag pipeline, the
`botpose_orb*` topics use your robot's heading instead of
solving yaw from tags: publish `robot_orientation_set`
(`[yaw, yawRate, pitch, pitchRate, roll, rollRate]`, yaw in
degrees, WPILib blue-origin field frame) from robot code each
loop, exactly as with a real Limelight. MT2 position noise is
modeled at 0.55× the MT1 sigma, and `stddevs` reports MT2 yaw
sigma 0.5° when orientation is being received. If you never
publish orientation, MT2 falls back to the MT1 yaw (and MT1 yaw
sigma) — it does not go invalid.

## 10. Studio Tabs, Latency Ring Buffer, Pipeline FPS Cap & Caveats

- **Studio (`Camera & Vision Studio`):**
  1. **Live Preview & Telemetry:** Live GPU feed + 2D overlays, MegaTag2 IMU
     (`robot_orientation_set`) heartbeat badge, live MT1 & MT2 vs. ground-truth
     error (`cm` / `deg`), Latency Ring Buffer readout (`cl`, `tl`, jitter,
     dropped frames, sensor vs. capped vs. publish FPS), and 3D Ghost Robot Pose
     wireframe toggle in the arena.
  2. **Camera Visuals:** Per-camera render tier + post/optics tuning, saved to
     `limelight_profiles.json` (sidecar untouched). **Render Tier** defaults to
     **Follow Main**: the camera renders at the main viewport tier through the full
     HDR optics chain (bloom, motion blur, distortion, noise, ACES tonemap) — this
     is exactly the historical default, and the preview shows the same output
     texture the detector reads, not the main viewport's Legacy look. Pick
     Ultra/High/Medium/Diagnostic Clay to pin a tier, or **Legacy** for a cheap
     LDR render straight to the output (no HDR/bloom/velocity/optics passes;
     post/optics controls gray out because they no longer apply). Everything the
     camera pass does is tunable: exposure/gain/black level, auto-normalize +
     reference exposure, exposure compensation, sensor/shot/monochrome noise,
     bloom on/off + threshold + intensity, tone mapping, gamma, lens distortion,
     motion blur on/off + samples, rolling shutter + readout. **Reset Visuals to
     Default** restores Follow Main + factory optics.
  3. **Pipeline & Latency Tuning:** Latency/jitter presets (`ideal_zero`,
     `hardware_typical`, `systemcore_loaded`, `custom`), HSV thresholding +
     erosion/dilation + **Live Binary HSV Mask Preview**, ONNX `.onnx`/`.txt`
     paths + confidence/NMS, and optics/decimate controls persisted to
     `limelight_profiles.json`.
  4. **Validation & Stress Suite:** Automated Distance (`0.5–8.0 m`), Grazing
     Angle (`0–75°`), Spin Motion Blur (`0–540 deg/s`), and Arena Glare sweeps
     with live `ImPlot` error/detection curves and CSV/JSON export.
- **Pipeline FPS Cap (`calibrated.json`):** `effectiveFps = min(sensorFps, pipelineFps)`.
  Hardware presets seed a realistic estimate (e.g., LL3 ~23 FPS at full res
  `decimate=1`), and teams can enter their real camera's measured FPS in
  **CalibrationConfigurator** (`cameras.<name>.pipelineFpsCap` -> `calibrated.json`).
  Changing pipeline type, resolution, or decimate re-derives the preset estimate
  until re-calibrated.
- **Fetch from Limelight (CalibrationConfigurator):** Vision camera pages only
  appear when the season code registers limelight calibration (the
  `limelight_report` test from the RobotIntegration template, synced over NT);
  cameras in the sidecar alone do not create pages. On a Vision camera page,
  enter the real Limelight's host/IP (default `limelight.local`) and click
  **Fetch from Limelight**. It reads lens calibration from `:5807/cal-file`
  (fallback `/cal-eeprom`, then factory `/cal-default`, with the source shown),
  samples `/results` + `/status` for ~10 s to average pipeline FPS and
  `cl`/`tl` latency, and reads active-pipeline exposure/gain. Everything is
  stored as `cameras.<name>.*` in `calibrated.json` (sidecar untouched) and
  applied by Main over the sidecar preset: intrinsics/distortion, FPS cap,
  latency-model seeding (measured `cl`/`tl`), and exposure/gain optics.
- **Latency Ring Buffer:** Frames are stamped at physics shutter capture time
  and queued through `LatencyRingBuffer` (PBO readback + CPU compute +
  `extraPipelineDelayMs` + deterministic jitter + `frameDropPct`), publishing
  matching `cl`, `tl`, `t2d[2]`, and `botpose[6]` timestamps for WPILib
  `SwerveDrivePoseEstimator`.
- **Accuracy Aims:** Simulation accuracy targets (`< 3–5 cm` MT1 `< 3 m`,
  `< 3 cm` MT2) are provisional aims pending comparison against real Limelight
  bench/field recordings; genuine single-tag `IPPE-Square` flips, motion-blur
  dropouts, and arena glare blowouts occur naturally from rendered pixels.
