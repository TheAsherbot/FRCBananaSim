# Block 10 Implementation Plan: Camera Optics, Sidecar Vision Configurator, SystemCore Cameras, Limelight NT4 Backend & Web UI

> [!IMPORTANT]
> **Block 10 vs. Block 11 Dual-Path Boundary (Strictly Annotated):**
> In Block 10, camera rendering and NT4 vision output use an explicit **dual path**:
> 1. **GPU Optics Path:** Each enabled camera renders an offscreen FBO at its configured hardware resolution with exact camera intrinsics (`fx, fy, cx, cy`), Brown-Conrady lens distortion (`k1, k2, k3, p1, p2`), physics-velocity motion blur, optional rolling-shutter readout skew, exposure, gain, bloom, and sensor noise—driving the in-simulator **Camera & Vision Preview** panel and the embedded **MJPEG stream (`:5800`)**.
> 2. **Analytical NT4 Backend Path (Temporary for Block 10):** NT4 Limelight outputs (`tv`, `tx`, `ty`, `txnc`, `tync`, `ta`, `tid`, `t2d`, `rawfiducials`, `rawdetections`, `stddevs`, `botpose*`, `botpose_orb*`, `json`) are computed analytically from scene camera frustums, Jolt raycast occlusion against field/robot geometry, and an optical blur/distance noise model.
>
> **Mandatory Code Comment Convention:** Every analytical target-projection, occlusion, noise, and synchronous texture-readback hook introduced in Block 10 **MUST** carry a prominent `// TODO(Block 11): ...` comment documenting exactly what Block 11 will replace (async `GL_PIXEL_PACK_BUFFER` readback, latency ring buffer, mipmap-safe AprilTag textures, and real C++ AprilTag `solvePnP` detection on rendered pixels).

---

## Goal Description

Following Block 9's OpenGL 3.3 Core PBR pipeline and `tag36h11` AprilTag rendering (`FRCBananaSim/Source/Main.cpp`), Block 10 adds end-to-end camera and vision simulation across four integrated layers:

1. **Sidecar Schema & Sidecar Configurator Support:** Add a dedicated top-level `cameras` configuration to `RobotSidecar` and a new **Cameras & Vision** inspector tab + 3D frustum gizmo in `SidecarConfigurator`, supporting dedicated Limelight hardware (`LL2+`, `LL3`, `LL3A`, `LL3G`, `LL4`), **SystemCore USB-as-Limelight** (`limelightsc0`–`limelightsc3`, with curated/generic USB sensor presets and CPU-usage warnings), and passive driver USB cameras.
2. **GPU Camera Optics Pipeline:** Add offscreen camera FBOs and a GLSL 3.30 optics post-process pass (intrinsics projection, Brown-Conrady distortion, global/rolling-shutter motion blur from Jolt velocities, exposure, gain, bloom, and sensor noise).
3. **Full Limelight NT4 & Pipeline Backend:** Link `FRCBananaNT4` into `FRCBananaEngine` / `FRCBananaSim` as an **NT4 Client by default** (`127.0.0.1:5810` connecting to WPILib robot code's server, with a toggleable **Standalone NT4 Server** fallback), simulating pipeline slots `0..9` (AprilTag MegaTag1/MegaTag2, Game-Piece Neural Detector, Color/Retroreflective), bidirectional NT4 controls (`pipeline`, `robot_orientation_set`, `camerapose_robotspace_set`, `fiducial_id_filters_set`, `crop`, `ledMode`, `camMode`), full outputs (`t2d`, `rawfiducials`, `stddevs`, `botpose_wpiblue`, `botpose_orb_wpiblue`, `json`, etc.), and SystemCore CM5 CPU latency/FPS throttling.
4. **Embedded Limelight Web UI, MJPEG Stream & REST Server:** Host a lightweight WinSock2 HTTP/MJPEG/REST server (`localhost:5801` Web UI with SystemCore-style camera switcher, `:5800` MJPEG stream via `stb_image_write.h`, `:5807` `/results` & `/status` JSON, incrementing by `+10` per camera), persisting live browser edits non-destructively to `FRCBananaSim/Resources/Config/limelight_profiles.json`.

---

## User Review Required

> [!WARNING]
> **Protected File & Non-Destructive Persistence Rules (`GEMINI.md`):**
> - `FRCBananaSim` and the embedded Limelight Web UI **will never edit `sidecar.json`, `manifest.json`, or `calibrated.json`**.
> - Live tuning done inside the simulator or browser Web UI (`localhost:5801`) saves to `FRCBananaSim/Resources/Config/limelight_profiles.json` (mirroring Block 9's `render_profiles.json` pattern), with an explicit "Reset to Sidecar Defaults" action. Only `SidecarConfigurator` writes `sidecar.json` when the user explicitly saves.

> [!IMPORTANT]
> **Key Architectural Decisions Locked In:**
> 1. **Dual-Path Block 10 / Block 11 Boundary:** GPU renders real distorted/blurred camera FBOs for preview and MJPEG; NT4 vision results use analytical frustum + raycast occlusion + noise models until Block 11 swaps in async PBO readback + real AprilTag `solvePnP`.
> 2. **NT4 Topology:** Client-by-default (`127.0.0.1:5810`) so unmodified `./gradlew simulateNative` / `simulateJava` robot code keeps hosting its standard NT4 server on port `5810`, plus a CLI/UI toggle (`--nt4-server`) for standalone simulation/tests.
> 3. **New Third-Party Header:** Vendors single-header `External/stb/stb_image_write.h` (public domain / MIT, companion to existing `External/stb/stb_image.h`) to encode JPEG frames for `:5800` MJPEG streaming without external codec dependencies.
> 4. **Schema Backwards Compatibility:** Existing `sidecar.json` files without `"cameras"` remain valid (defaulting to empty `cameras`). Adding `"cameras"` bumps optional feature coverage cleanly under schema `1.1.0`.

---

## System Architecture Overview

```mermaid
flowchart TD
    subgraph Config ["Configuration & Non-Destructive Overrides"]
        SIDECAR["sidecar.json\n(cameras[] via SidecarConfigurator)"]
        PROFILE["limelight_profiles.json\n(Live Browser / Sim Overrides)"]
    end

    subgraph Sim ["FRCBananaEngine Core (200 Hz)"]
        ECS["ECS WorldTransform +\nJolt Body Velocities"]
        FIELD["AprilTagLayout +\nPieceManager + Field Colliders"]
    end

    subgraph GPU ["GPU Optics Pipeline (Camera FBOs)"]
        FBO["Offscreen HDR Camera FBO\n(Intrinsics Proj + Scene Render)"]
        OPTICS["GLSL 3.30 Optics Post-Pass\n(Motion Blur, Rolling Shutter,\nBrown-Conrady, Exposure/Noise)"]
        PREVIEW["In-Sim Camera & Vision Preview\n(ImGui + Pipeline Overlay)"]
        MJPEG["stb_image_write JPEG -> :5800 MJPEG\n// TODO(Block 11): async PBO"]
    end

    subgraph Backend ["Analytical Limelight Backend (TODO Block 11)"]
        SYS["VisionSystem\n(Frustum + Jolt Raycast + Blur/Noise\n+ SystemCore CPU Throttle)"]
        PIPE["Pipelines 0..9\n(AprilTag MT1/MT2, Detector, Color)"]
        NT4["LimelightNT4Bridge\n(Client 127.0.0.1:5810 / Server Fallback)"]
        HTTP["LimelightHttpServer\n(:5801 Web UI | :5807 REST)"]
    end

    SIDECAR --> SYS
    PROFILE <--> HTTP
    HTTP <--> SYS
    ECS --> FBO
    ECS --> SYS
    FIELD --> FBO
    FIELD --> SYS
    FBO --> OPTICS --> PREVIEW
    OPTICS --> MJPEG
    SYS --> PIPE --> NT4
    PIPE --> PREVIEW
    NT4 -->|"pipeline, robot_orientation_set,\ncamerapose_robotspace_set,\nfiducial_id_filters_set"| SYS
```

---

## Proposed Changes

### Component 1: Robot Sidecar Camera & Vision Schema

Extend `RobotSidecar` with a dedicated `cameras` collection modeling mounting pose, hardware/SystemCore sensor presets, optical calibration, shutter/exposure, and pipeline slots `0..9`.

#### [MODIFY] [RobotSidecar.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/Schema/RobotSidecar.h)
- Add new structs inside `FRCBananaSim::Robot::Schema` (naming `RobotCameraConfig` to avoid collision with `Tools::Configurator::CameraConfig` in `CADViewportPanel.h`):
  - `struct CameraIntrinsicsConfig`:
    - `uint32_t widthPx = 1280`, `uint32_t heightPx = 960`
    - `double fx = 0.0`, `fy = 0.0`, `cx = 0.0`, `cy = 0.0` (when `<= 0`, derived cleanly from `horizontalFovDeg` & resolution)
    - `double horizontalFovDeg = 62.5`, `verticalFovDeg = 48.9`
    - Brown-Conrady distortion: `k1 = 0.0`, `k2 = 0.0`, `k3 = 0.0`, `p1 = 0.0`, `p2 = 0.0`
  - `struct CameraOpticsConfig`:
    - `std::string shutterMode = "global"` (`"global"` or `"rolling"`)
    - `double rollingShutterReadoutS = 0.0` (non-zero for rolling-shutter USB/LL2+ cameras, e.g. `0.016`)
    - `double exposureTimeMs = 4.0`, `double gain = 1.0`, `double blackLevel = 0.0`
    - `double sensorNoiseStdDev = 0.015`, `double bloomIntensity = 0.15`
  - `struct VisionPipelineConfig`:
    - `int index = 0` (`0..9`)
    - `std::string name = "AprilTag"`
    - `std::string type = "apriltag"` (`"apriltag"`, `"detector"`, `"color"`, `"classifier"`, `"python_snapscript"`)
    - `bool jsonDumpEnabled = false`
    - AprilTag params: `std::string tagFamily = "tag36h11"`, `double decimate = 1.0` (`1.0`/`1.5`/`2.0`/`3.0`/`4.0`), `bool enableMegaTag2 = true`, `int imuMode = 0`
    - Detector/Color params: `std::vector<std::string> targetClasses`, `double minAreaPct = 0.02`, `double maxAreaPct = 100.0`, `std::array<double, 3> hsvMin`, `std::array<double, 3> hsvMax`
    - Cropping: `std::array<double, 4> cropRect = { -1.0, 1.0, -1.0, 1.0 }`
  - `struct RobotCameraConfig`:
    - `std::string name = "limelight"`
    - `bool enabled = true`
    - `std::string cameraKind = "limelight_hw"` (`"limelight_hw"`, `"systemcore_usb"`, `"driver_usb"`)
    - `std::string hardwarePreset = "limelight_3g"` (`"limelight_2_plus"`, `"limelight_3"`, `"limelight_3a"`, `"limelight_3g"`, `"limelight_4"`, `"arducam_ov9281"`, `"arducam_ov9782"`, `"arducam_ov2311"`, `"innomaker_ov9281"`, `"generic_usb_webcam"`, `"custom"`)
    - `int systemcoreUsbPort = -1` (`0..3` when `cameraKind == "systemcore_usb"`, maps to `limelightsc0..limelightsc3`)
    - `std::string ntTableName = "limelight"` (auto-defaulted to `"limelightsc<port>"` for `systemcore_usb` unless overridden)
    - `std::string parentLink` (NWU link frame, defaults to chassis/root link)
    - `glm::dvec3 mountOffsetM = { 0.0, 0.0, 0.0 }` (NWU meters in `parentLink` frame)
    - `glm::dquat mountRotationQuat = { 1.0, 0.0, 0.0, 0.0 }` (NWU orientation; Configurator also edits Roll/Pitch/Yaw deg)
    - `double targetFps = 90.0`
    - `int activePipeline = 0`
    - `CameraIntrinsicsConfig intrinsics;`
    - `CameraOpticsConfig optics;`
    - `std::vector<VisionPipelineConfig> pipelines;`
  - Helper factory `ApplyCameraHardwarePreset(RobotCameraConfig& cam, const std::string& preset)` populating authentic sensor resolutions, FOVs, shutter mode (`global` vs `rolling`), and max FPS (e.g., LL3G `1280x800` global 90 FPS, LL4 `1280x800` global 120 FPS w/ built-in IMU, OV9281 `1280x800` global, generic webcam `640x480` rolling 30 FPS).
- Add `std::vector<RobotCameraConfig> cameras;` and `FindCamera(...)` to `RobotSidecar`.

#### [MODIFY] [RobotSchemaLoader.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.h) & [RobotSchemaLoader.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/Schema/RobotSchemaLoader.cpp)
- Parse optional `"cameras"` array in `LoadSidecarFromJson()` with strict finite-value checks and preset fallback filling only missing optional optics fields.
- Validate in `Validate()` (fail-closed per `Architecture Baseline 2026-12-06.md`):
  - Unique non-empty `camera.name`
  - Valid `cameraKind` (`limelight_hw`, `systemcore_usb`, `driver_usb`)
  - Non-empty, collision-free `ntTableName` across vision-enabled cameras
  - For `systemcore_usb`: `systemcoreUsbPort` in `[0, 3]` and unique across cameras
  - `parentLink` exists in `RobotManifest` (if non-empty)
  - Positive finite resolution (`widthPx > 0`, `heightPx > 0`), `horizontalFovDeg` in `(5, 175)`, `exposureTimeMs > 0`, `targetFps > 0`
  - Pipeline indices in `[0, 9]` and unique per camera; `activePipeline` in `[0, 9]`.

#### [MODIFY] [RobotSidecarSerializer.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Robot/Schema/RobotSidecarSerializer.cpp)
- Serialize `sidecar.cameras` (omitting empty arrays or writing cleanly when cameras exist; preserving clean JSON formatting matching existing sections).

#### [MODIFY] [sidecar_check.py](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FusionAddin/lib/banana_core/sidecar_check.py)
- Add recognized `cameras` top-level key / `cameraKind` / `hardwarePreset` constants so Fusion export sidecar cross-check does not flag valid `cameras[]` configurations as unknown/unexpected.

---

### Component 2: Sidecar Configurator "Cameras & Vision" Tab, 3D Frustum Gizmo & Linter

#### [MODIFY] [ConfiguratorState.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/Configurator/ConfiguratorState.cpp)
- Add `"cameras"` to `kKnownTopLevelKeys` so `MergeUnknownFields()` treats `cameras` as an owned schema section.
- Extend `RunLinter()` with camera diagnostics:
  - **Errors:** Duplicate camera names, duplicate `ntTableName`, `systemcore_usb` port outside `[0..3]` or duplicate USB port, invalid `parentLink`, invalid FOV/resolution/pipeline index.
  - **Warnings (SystemCore CPU & Optics):**
    - Explicit warning whenever `cameraKind == "systemcore_usb"`: *"SystemCore USB-as-Limelight runs vision pipelines on the SystemCore CM5 CPU; not recommended for heavy workloads—consider dedicated Limelight hardware."*
    - Elevated warning when `>= 2` `systemcore_usb` vision pipelines are enabled simultaneously (noting simulated CPU latency inflation & FPS throttling).
    - Warning when a generic rolling-shutter webcam (`shutterMode == "rolling"`) is paired with an `apriltag` pipeline without calibration intrinsics (`fx == 0` / zero distortion).

#### [NEW] [CameraPanel.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/Configurator/Panels/CameraPanel.h) & [CameraPanel.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/Configurator/Panels/CameraPanel.cpp)
- Add dedicated **Cameras & Vision** configurator panel:
  - Camera list + quick-add buttons: **+ Dedicated Limelight (LL3G/LL4)**, **+ SystemCore USB Camera (`limelightsc0..3`)**, **+ Driver USB Camera**.
  - Prominent yellow/amber warning banner when editing a `systemcore_usb` camera explaining SystemCore CM5 CPU execution vs dedicated Limelight coprocessor.
  - Hardware & NT4 section: `cameraKind`, `hardwarePreset` dropdown (with "Apply Preset Specs" button), `systemcoreUsbPort` (`0..3`), `ntTableName` (auto-suggested `limelightsc<port>` or `limelight`), `targetFps`.
  - Mounting section (NWU): `parentLink` dropdown, `mountOffsetM` (`X Forward, Y Left, Z Up`), Roll/Pitch/Yaw (deg) synced bidirectionally with `mountRotationQuat`.
  - Calibration & Optics section: resolution, `horizontalFovDeg` / `verticalFovDeg`, `fx/fy/cx/cy`, Brown-Conrady `k1, k2, k3, p1, p2`, "Import Limelight Calibration JSON" file picker, shutter mode (`global` vs `rolling` + readout ms), exposure/gain/noise/bloom.
  - Pipelines (`0..9`) table & detail editor: add/remove/edit slots, type (`apriltag`, `detector`, `color`, `classifier`), MegaTag2 toggle, `json` dump toggle, tag decimation, HSV bounds / detector class filters.

#### [MODIFY] [InspectorPanel.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/Configurator/Panels/InspectorPanel.h) & [InspectorPanel.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/Configurator/Panels/InspectorPanel.cpp)
- Register `std::unique_ptr<CameraPanel> cameraPanel;` and add a `"Cameras & Vision"` tab alongside `Sensors`, `Bumpers`, and `Nets`.

#### [MODIFY] [CADViewportPanel.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/Configurator/Panels/CADViewportPanel.cpp)
- Draw each configured camera's mount frame triad (`+X` optical axis / `+Y` left / `+Z` up) and translucent/wireframe FOV frustum pyramid (`horizontalFovDeg` x `verticalFovDeg` out to ~1.2 m) in the 3D CAD viewport, highlighting the selected camera in `CameraPanel`.

---

### Component 3: GPU Offscreen Camera FBOs & Optics Post-Process Pipeline

#### [NEW] [CameraOptics.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/CameraOptics.h) & [CameraOptics.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/CameraOptics.cpp)
- `BuildIntrinsicsProjection(const CameraIntrinsicsConfig& intrinsics, float nearPlane, float farPlane)`: constructs exact off-center OpenGL perspective projection matrix matching `(fx, fy, cx, cy, widthPx, heightPx)`.
- `CameraOpticsUniforms`: packs Brown-Conrady `(k1, k2, k3, p1, p2)`, normalized `(fx, fy, cx, cy)`, normalized image-plane linear/angular velocity delta (`velPx`, `rotVelRad`), `exposureScale`, `gain`, `blackLevel`, `sensorNoiseStdDev`, `bloomIntensity`, `shutterMode`, `rollingShutterReadoutS`, and `frameSeed`.
- Compute per-camera world-space motion vector from rigid body `linearVelocity` + `angularVelocity x r_cam` across `exposureTimeMs` (and `rollingShutterReadoutS` per scanline `v` when `shutterMode == "rolling"`).

#### [MODIFY] [ShaderLibrary.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/ShaderLibrary.h) & [ShaderLibrary.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/ShaderLibrary.cpp)
- Compile and cache a dedicated GLSL 3.30 `cameraOptics` post-process program:
  1. **Rolling Shutter Skew (when enabled):** shifts UV sampling along the scanline-dependent camera velocity vector `v * rollingShutterReadoutS` before blur/distortion.
  2. **Velocity-Driven Motion Blur:** multi-tap integration (`8–16` taps) along local pixel blur vector derived from camera linear + angular velocity * `exposureTimeMs`.
  3. **Brown-Conrady Distortion:** forward/inverse radial (`k1 r^2 + k2 r^4 + k3 r^6`) + tangential (`p1, p2`) UV warp around `(cx, cy)` with black vignette outside valid sensor circle.
  4. **Exposure, Gain, Bloom & Sensor Noise:** applies exposure/gain multiplier, adds bloom buffer contribution, tone-maps/clamps to `[0, 1]`, adds deterministic-per-frame Gaussian-approximated sensor read/shot noise, and applies `blackLevel`.

#### [MODIFY] [Renderer.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/Renderer.h) & [Renderer.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Renderer/Renderer.cpp)
- Add `CameraRenderTarget` management keyed by camera ID:
  - Offscreen `hdrColorFbo` + depth renderbuffer + `ldrOutputFbo` (sized to camera `widthPx x heightPx`, lazily reallocated on resolution change).
- Add `RenderCameraView(const std::string& cameraId, const RenderFrameSubmission& submission, const glm::mat4& viewMatrix, const glm::mat4& projMatrix, const CameraOpticsUniforms& optics, const std::vector<glm::vec3>& aprilTagTrianglesWhite, const std::vector<glm::vec3>& aprilTagTrianglesBlack, ...)` (or extract a shared `DrawWorldPass(...)` helper used by both main viewport and offscreen camera views so field, robots, pieces, shadows, and AprilTags render identically without duplicating draw logic).
- Expose `GetCameraLdrTextureId(cameraId)` for zero-copy ImGui preview rendering, plus `ReadCameraLdrRgb(cameraId, outRgb)` for MJPEG encoding:
  - Annotate `ReadCameraLdrRgb` with `// TODO(Block 11): Upgrade synchronous glReadPixels to double-buffered async GL_PIXEL_PACK_BUFFER readback feeding the latency ring buffer and AprilTag detector.`

---

### Component 4: Limelight Backend, Pipelines, SystemCore CPU Model & NT4 Bridge

#### [MODIFY] [CMakeLists.txt](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/CMakeLists.txt)
- Link `FRCBananaNT4` (and `${NTCORE_LIBS}` / `ws2_32`) into `FRCBananaEngine` / `FRCBananaSim`.
- Add `Vision/*.cpp`, `CameraPanel.cpp`, `CameraOptics.cpp` to their respective target source lists.

#### [NEW] [LimelightProfileStore.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/LimelightProfileStore.h) & [LimelightProfileStore.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/LimelightProfileStore.cpp)
- Persists live browser Web UI / sim runtime tweaks (active pipeline, pipeline parameters, exposure/gain/black-level, camera pose overrides) to `FRCBananaSim/Resources/Config/limelight_profiles.json` keyed by `(robotKey, cameraName)`—never modifying `sidecar.json`.

#### [NEW] [VisionSystem.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/VisionSystem.h) & [VisionSystem.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/VisionSystem.cpp)
- Maintains runtime state per `RobotCameraConfig` (`CameraRuntimeState`):
  - World pose computed from parent link's ECS `WorldTransformComponent` + `mountOffsetM` / `mountRotationQuat` (with optional NT4 `camerapose_robotspace_set` override when non-zero).
  - Linear/angular velocity from parent Jolt rigid body.
  - **SystemCore CPU Budget & Throttling:** Sums active vision demand across all enabled `systemcore_usb` cameras (`limelightsc0..3`), computing simulated CPU utilization `%`, extra pipeline latency `tl` (ms), and effective frame interval throttling when CM5 CPU is oversubscribed.
  - **Analytical Pipeline Solver (`// TODO(Block 11): Replace entire analytical projection/occlusion/noise solver with real AprilTag solvePnP on async PBO readback frames`):**
    1. **`apriltag` pipeline:** Projects every `AprilTag` in `Field::AprilTagLayout` through exact camera intrinsics + crop rect; checks facing normal (`dot(tagNormal, toCam) > 0`), frustum bounds, `fiducial_id_filters_set`, and Jolt raycast occlusion against field colliders & robot bodies. Applies motion-blur dropout (when angular/linear blur exceeds configurable pixel threshold) and distance/angle-scaled pose/corner noise. Computes:
       - Primary target metrics (`tv`, `tx`, `ty`, `txnc`, `tync`, `ta`, `tid`, `tcornxy`)
       - `t2d` (17-double array)
       - `rawfiducials` (7 doubles per visible tag: `id, txnc, tync, ta, distToCamera, distToRobot, ambiguity`)
       - **MegaTag1 (`botpose`, `botpose_wpiblue`, `botpose_wpired`)**: 11-double array `[x, y, z, roll, pitch, yaw, totalLatencyMs, tagCount, tagSpan, avgTagDist, avgTagArea]`
       - **MegaTag2 (`botpose_orb`, `botpose_orb_wpiblue`, `botpose_orb_wpired`)**: consumes `robot_orientation_set` `[yaw, yawRate, pitch, pitchRate, roll, rollRate]` to constrain robot yaw and solve refined field translation (or falls back gracefully if orientation not yet pushed)
       - `stddevs` (12-double MT1 + MT2 stddevs scaling with tag count, distance, and motion blur)
       - `camerapose_targetspace`, `targetpose_cameraspace`, `targetpose_robotspace`, `botpose_targetspace`
    2. **`detector` pipeline:** Projects active `FREE` / field game pieces from `PieceManager` into camera space with occlusion -> populates `rawdetections`, `tv`, `tx`, `ty`, `ta`, `tclass`.
    3. **`color` pipeline:** Evaluates retroreflective / color targets (including game pieces or field color regions matching HSV range) -> populates `tv`, `tx`, `ty`, `ta`, `tcornxy`.
    4. **JSON Results Builder:** Serializes full Limelight `Results` JSON string when active pipeline's `jsonDumpEnabled` is true (or for `:5807/results` & Web UI live telemetry).

#### [NEW] [LimelightNT4Bridge.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/LimelightNT4Bridge.h) & [LimelightNT4Bridge.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/LimelightNT4Bridge.cpp)
- Wraps `nt::NetworkTableInstance`:
  - **Default mode (`Client`):** `StartClient4("FRCBananaSim-Limelight")` -> `SetServer("127.0.0.1", 5810)` (configurable host/port), auto-reconnecting seamlessly as robot code restarts.
  - **Fallback mode (`Server`):** `StartServer("", listenAddr, 0, 5810)` when `--nt4-server` or UI toggle is active.
- Per-camera table `/<ntTableName>/...` (skipping `driver_usb` cameras):
  - **Publishes:** `tv`, `tx`, `ty`, `txnc`, `tync`, `ta`, `tid`, `t2d`, `tcornxy`, `botpose`, `botpose_wpiblue`, `botpose_wpired`, `botpose_orb`, `botpose_orb_wpiblue`, `botpose_orb_wpired`, `camerapose_robotspace`, `camerapose_targetspace`, `targetpose_cameraspace`, `targetpose_robotspace`, `botpose_targetspace`, `stddevs`, `rawfiducials`, `rawdetections`, `getpipe`, `getpipetype`, `hb` (incremented per vision frame), `cl`, `tl`, `json`.
  - **Subscribes & Applies:** `pipeline`, `ledMode`, `camMode`, `stream`, `snapshot`, `crop`, `camerapose_robotspace_set`, `robot_orientation_set`, `fiducial_id_filters_set`, `fiducial_downscale_set`, `imu_mode_set`.

---

### Component 5: Embedded Limelight Web UI, MJPEG Stream & REST Server

#### [NEW] [stb_image_write.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/External/stb/stb_image_write.h)
- Standard public-domain/MIT `stb_image_write.h` for in-memory JPEG compression (`stbi_write_jpg_to_func`).

#### [NEW] [LimelightHttpServer.h](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/LimelightHttpServer.h) & [LimelightHttpServer.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Vision/LimelightHttpServer.cpp)
- Lightweight WinSock2 background server managing per-camera port triplets `(5800 + 10*i, 5801 + 10*i, 5807 + 10*i)`:
  - **Port `5800 + 10*i` (MJPEG Stream):** Serves `multipart/x-mixed-replace; boundary=limelightframe` from the latest optics-rendered camera JPEG frame (throttled cleanly to active stream clients; zero encoding cost when no browser/dashboard is connected).
  - **Port `5801 + 10*i` (Browser Web UI):** Serves a self-contained single-page HTML/CSS/JS Limelight-style dashboard with:
    - Top bar **SystemCore-style Camera Switcher** (on `5801`, allowing switching across all hardware Limelights and `limelightsc0..3`), NT4 connection badge, and SystemCore CPU load gauge.
    - Embedded `<img src="http://127.0.0.1:<mjpegPort>/stream.mjpg">` live camera feed with optional reticle/detection overlay.
    - **Pipelines (`0..9`)** selector & tabs: Input (Exposure, Gain, Black Level, Shutter/Blur preview), Thresholding/AprilTag (Family, Decimate, MegaTag2, `json` Dump toggle), 3D Robot-Space Pose (`X, Y, Z, Roll, Pitch, Yaw`), Output & Settings (`ntTableName`, Reset to Sidecar Defaults).
  - **Port `5807 + 10*i` (REST JSON API):** `GET /results`, `GET /status`, `GET /config`, `POST /config` (updates `VisionSystem` live and persists via `LimelightProfileStore`).

---

### Component 6: Simulator Integration, Live Preview UI & Mirrored Documentation

#### [MODIFY] [Main.cpp](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Main.cpp)
- Parse CLI options `--nt4-host <ip>`, `--nt4-port <port>`, `--nt4-server`, `--no-vision-web`.
- Initialize `VisionSystem`, `LimelightProfileStore`, `LimelightNT4Bridge`, and `LimelightHttpServer` when a robot with `cameras[]` is loaded (and provide a clean default/virtual camera fallback toggle if testing without cameras configured).
- In the render loop: render each enabled camera's offscreen FBO at its configured `targetFps` (respecting SystemCore CPU throttling) using the active optics pipeline, and push JPEG frames only when MJPEG subscribers are connected.
- Add a dockable **Camera & Vision Preview** ImGui window:
  - Camera dropdown (showing hardware/SystemCore kind + NT4 table name)
  - Live GPU texture preview (`GetCameraLdrTextureId`) with 2D overlay (crosshair, detected AprilTag bounding quads + IDs, game-piece boxes, `tx/ty/ta` & `botpose_wpiblue` readout)
  - NT4 connection mode toggle (Client `127.0.0.1:5810` vs Standalone Server)
  - SystemCore CPU utilization bar & per-camera `cl` / `tl` / effective FPS telemetry
  - Quick button/URL display to open `http://127.0.0.1:5801` in the browser.
- Add `// TODO(Block 11): ...` markers at the camera readback & analytical vision update call sites.

#### [MODIFY] Mirrored Documentation Pairs
- Update both copies in lockstep per `GEMINI.md`:
  - [SidecarConfiguratorGuide.md](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/Docs/SidecarConfiguratorGuide.md) <-> [README.md](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Source/Tools/Configurator/README.md) (document `cameras[]`, Cameras & Vision tab, 3D frustum gizmo, SystemCore CPU warnings).
  - [RobotIntegration.md](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/Docs/RobotIntegration.md) <-> [README.md](file:///c:/Game%20Dev/C++/Projects/FRCBananaSim/FRCBananaSim/Resources/RobotIntegration/README.md) (document NT4 Limelight tables `/limelight*` / `/limelightsc0..3`, Client vs Standalone Server mode, browser Web UI `:5801`, MJPEG `:5800`, REST `:5807`).

---

## Verification Plan

### Automated Tests
1. **`Tests/Robot/CameraSchemaAndLinterTest.cpp` [NEW]** (via `ctest -C Release --output-on-failure`):
   - Verify `LoadSidecarFromJson`, `RobotSidecarSerializer::SerializeToJson`, and `Validate()` round-trip for `limelight_hw`, `systemcore_usb`, and `driver_usb` presets.
   - Verify fail-closed errors on duplicate `ntTableName`, duplicate `systemcoreUsbPort`, out-of-range USB ports, and missing `parentLink`.
   - Verify `ConfiguratorState::RunLinter()` emits SystemCore CPU warnings for `systemcore_usb` cameras and elevated warnings when `>= 2` CPU pipelines are active.
2. **`Tests/Renderer/Block10CameraOpticsTests.cpp` [NEW]** (via `ctest -C Release --output-on-failure`):
   - Headless OpenGL 3.3 verification of `CameraRenderTarget` FBO creation, `BuildIntrinsicsProjection()` pixel reprojection accuracy (`< 0.5 px` error vs pinhole math), Brown-Conrady radial distortion displacement, non-zero motion-blur spread under chassis `360 deg/s` rotation, rolling-shutter skew difference vs global shutter, and `CheckGlErrors() == true`.
3. **`Tests/Vision/LimelightBackendAndNT4Tests.cpp` [NEW]** (via `ctest -C Release --output-on-failure`):
   - Verify analytical frustum + Jolt occlusion against field/obstacle geometry (`tv`, `tx`, `ty`, `txnc`, `tync`, `ta`, `tid`, `t2d`, `rawfiducials`).
   - Verify MegaTag1 (`botpose_wpiblue`) and MegaTag2 (`robot_orientation_set` -> `botpose_orb_wpiblue`), `fiducial_id_filters_set`, `camerapose_robotspace_set`, and `json` output schema.
   - Verify SystemCore CPU throttling & `tl` latency scaling across 1 vs 4 simultaneous `limelightsc0..3` streams.
   - Verify live `LimelightNT4Bridge` Client <-> Server topic exchange over `ntcore` and `LimelightHttpServer` HTTP GET `:5801` / `:5807/results` / `:5800` MJPEG response.
4. **Full Build & Regression Suite:**
   - `cmake --build build --config Release`
   - `ctest --test-dir build -C Release --output-on-failure`

### Manual Verification
1. **Sidecar Configurator (`SidecarConfigurator.exe`):**
   - Load a robot, open **Cameras & Vision**, add a `limelight_3g` and two `systemcore_usb` (`limelightsc0`, `limelightsc1`) cameras, verify the 3D frustum gizmos track NWU offset/RPY on the selected link, verify the Linter shows the SystemCore CPU warning, and save a test copy (without altering repo-protected reference robot files unless explicitly desired by user).
2. **GPU Optics & Motion Blur (`FRCBananaSim.exe`):**
   - Open **Camera & Vision Preview**, switch between cameras, rotate chassis at `360 deg/s`, and verify exposure-proportional motion blur, Brown-Conrady barrel distortion, rolling-shutter skew (when using generic webcam preset), and sharp AprilTag visibility when stationary.
3. **Browser Web UI & Live WPILib Robot Code:**
   - Open `http://127.0.0.1:5801` in a browser, verify live MJPEG stream (`:5800`), switch pipelines (`0..9`), adjust exposure/pose, reload simulator to verify `limelight_profiles.json` persistence, and run a local WPILib `simulateNative` robot project reading `/limelight/botpose_wpiblue`, `/limelight/botpose_orb_wpiblue`, and `/limelightsc0/*` over NT4 (`127.0.0.1:5810`).
