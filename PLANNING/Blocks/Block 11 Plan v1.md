# Block 11 Implementation Plan: Pixel-Only Limelight Vision, Async PBO Readback, Mipmap-Safe AprilTags & Validation Studio

> [!IMPORTANT]
> **Block 11 Core Mandate (Zero Analytical Vision in GUI/GPU Mode):**
> In Block 10, camera FBOs rendered real distorted/blurred frames for preview and `:5800` MJPEG, while `VisionSystem::EvaluateCamera` computed `apriltag`, `detector`, and `color` results analytically from scene ground truth.
> In **Block 11**, **nothing in live vision is analytical**:
> - **AprilTag (`apriltag`):** Real `AprilRobotics/apriltag` C detector on async-readback rendered pixels + self-contained C++ `solvePnP` (`IPPE-Square` single-tag planar ambiguity, multi-tag iterative Levenberg-Marquardt PnP, gyro-assisted MegaTag2, dynamic `stddevs`). Zero ground-truth peeking, zero synthetic noise.
> - **Color (`color`):** Real pixel-space RGB → HSV thresholding → Erosion/Dilation morphology → connected-component contour extraction → Area/Aspect/Fullness filtering & sorting.
> - **Neural Detector (`detector` / `classifier`):** Real **ONNX Runtime C++** inference for user-supplied `.onnx` + `labels.txt` (mirroring Limelight's uploadable neural model workflow), with a built-in **pure-pixel HSV + circularity/contour** detector when no `.onnx` file is attached.
> - **Headless (No-GL) Fail-Closed Policy:** `FRCBananaSimHeadless` has no OpenGL context; vision fails closed (disabled) by default unless `--allow-analytical-vision-headless` is explicitly passed for non-GL Fleet tests.

---

## Goal Description

Complete the Block 11 milestone (`Rendering 3: AprilTag validation & Live NT4 Feed`) while preserving full deterministic single-thread compatibility with future Block 8C Fleet lockstep:

1. **Mipmap-Safe PBR AprilTag Textures (`Renderer` + `Main.cpp`):** Replace Block 10's hardcoded `0..32` unlit triangle batches (`Main.cpp:1720-1776`) with generated `GL_RGBA8` textures for all `tag36h11` IDs (`0..586`, plus other `apriltag` families) featuring exact `320×320` integer-aligned `10×10` cell + quiet-zone mipmaps (`320 → 160 → 80 → 40 → 20 → 10` with zero inter-cell bleed) rendered through the full PBR shader (realistic matte/semi-gloss laminated roughness, shadows, arena glare, and exposure blowout).
2. **Async Double-Buffered `GL_PIXEL_PACK_BUFFER` Readback (`Renderer`):** Remove synchronous `glReadPixels` pipeline stalls (`Renderer::ReadCameraImageRgba8`) and remove the preview/MJPEG render gate (`Main.cpp:1795, 1899`) so active vision cameras render and transfer asynchronously via 2-slot DMA PBOs even when the preview window and browser stream are closed. Keep execution **single-threaded** on the main loop (no separate vision worker threads yet, preserving deterministic lockstep for future Block 8C Fleet mode).
3. **100% Pixel-Based Vision Solvers (`Vision` + `External/apriltag` + `External/onnxruntime`):** Vendor `AprilRobotics/apriltag` (pure C99) and ONNX Runtime C++ CPU, and build `AprilTagPnPSolver` (IPPE-Square + multi-tag LM PnP + MegaTag2 + `stddevs`), `ColorContourSolver`, and `OnnxObjectDetector`.
4. **Timestamped Latency Ring Buffer & Frame-Drop Jitter (`VisionSystem`):** Stamp every camera capture at exact physics shutter time, queue frames through a per-camera ring buffer modeling measured PBO/detect latency + configurable pipeline delay + jitter + optional frame-drop %, and publish accurate `cl` / `tl` / `t2d[2]` / `botpose[6]` to NT4 so WPILib `PoseEstimator` compensates cleanly. Each camera's publish rate is additionally capped at what its hardware can actually output for the active pipeline (see Pipeline FPS Cap below) — never at the raw sensor rate.
5. **Sidecar Configurator, Web UI & Tabbed Vision Studio UX (`CameraPanel`, `LimelightStudioPanel`, `LimelightHttpServer`):** Match Block 9's tabbed `VisualStudioPanel` progressive-disclosure UX—adding live Ground-Truth vs. MT1/MT2 error (`cm` / `deg`), MegaTag2 IMU heartbeat status, 3D ghost pose overlay, live binary HSV threshold mask preview, ONNX model/labels picker, latency/jitter presets, and an interactive **Validation & Stress Suite** tab (`ImPlot` error curves across distance, grazing angle, spin blur, and arena glare + CSV/JSON export).

---

## User Review Required

> [!IMPORTANT]
> **Key Design Decisions Locked In (from `/grill-me`):**
> 1. **Zero Analytical Solving in GPU Mode:** Every active pipeline (`apriltag`, `color`, `detector`) solves strictly from rendered camera pixels.
> 2. **Single-Threaded Determinism First (No Separate Vision Thread Yet):** Double-buffered async `GL_PIXEL_PACK_BUFFER` readback avoids GPU stall on `glReadPixels`, while `apriltag` / `color` / `detector` / `solvePnP` run inline on the main loop thread (accepting lower rendered FPS when heavy cameras run) so Block 8C Fleet lockstep remains straightforward.
> 3. **Headless Fail-Closed:** Non-GL `FRCBananaSimHeadless` disables vision by default and only runs Block 10's analytical solver when `--allow-analytical-vision-headless` is passed explicitly.
> 4. **Accuracy Targets (aims, NOT hard limits):** The numbers below are goals to aim for, not pass/fail gates. We do not yet have real Limelight data to compare against, so we cannot honestly say the sim "must" be accurate to X cm / Y degrees — a real camera's error under the same distance/angle/blur/glare is the only meaningful reference, and until we measure one (same tag layout, same pipeline settings, recorded botpose vs. known pose), these targets are provisional. What actually matters is that sim error behaves like real hardware error: right magnitude, growing with distance/grazing angle/blur, with genuine ambiguity flips and dropouts — being *more* accurate than the real camera is just as wrong as being less. Once real Limelight measurements exist, replace these aims with bands derived from that data.
>    - **MegaTag1 (`< 3 m`, well-lit, low blur):** `< 3–5 cm` translation error and `< 2°` yaw error, growing naturally with distance and grazing angle, including genuine single-tag `IPPE-Square` flip ambiguity.
>    - **MegaTag2 (with `robot_orientation_set`):** `< 3 cm` translation error with ambiguity eliminated.
>    - **Realistic Failure Modes:** Natural dropout under high angular motion blur (`> 20–30 px`), blown-out specular arena glare / over-exposure, under-exposure, or extreme oblique angles.
> 5. **Protected File Rules (`GEMINI.md`):** `FRCBananaSim` and the `:5801` Web UI never modify `sidecar.json`, `manifest.json`, or `calibrated.json`; live overrides save strictly to `FRCBananaSim/Resources/Config/limelight_profiles.json`. Only `SidecarConfigurator` writes `sidecar.json` on explicit user save.

---

## System Architecture Overview

```mermaid
flowchart TD
    subgraph Scene ["3D Arena & PBR Scene (Main.cpp + Renderer)"]
        TAGS["AprilTagTextureAtlas\n(All tag36h11 0..586\n320x320 Zero-Bleed Mipmaps)"]
        PBR["OpenGL 3.3 PBR + Shadows\n(Glare, Specular, Occlusion)"]
        CAMFBO["CameraGpuTarget HDR FBO\n+ cameraOptics Shader\n(Distortion, Blur, Rolling Shutter, Noise)"]
    end

    subgraph AsyncPBO ["Async Double-Buffered PBO (Single Thread, No Stall)"]
        PBO_W["Frame N: glReadPixels -> PBO[writeIdx]\n(Non-blocking GPU DMA)"]
        PBO_R["Frame N+1: glMapBufferRange PBO[readIdx]\n(Timestamped at Shutter Capture SimTime)"]
    end

    subgraph PixelSolvers ["100% Pixel-Only Vision Solvers (FRCBananaVision / VisionSystem)"]
        AT["AprilRobotics/apriltag C Detector\n(decimate, quad thresh, decode)"]
        PNP["AprilTagPnPSolver\n(IPPE-Square, Multi-Tag LM, MegaTag2, stddevs)"]
        HSV["ColorContourSolver\n(RGB->HSV, Erode/Dilate, Contours, Sort)"]
        ONNX["OnnxObjectDetector\n(ONNX Runtime .onnx + labels.txt\nOR Pixel HSV+Circularity Fallback)"]
        MJPEG["MJPEG Stream :5800\n(stb_image_write when subscribers > 0)"]
    end

    subgraph Delivery ["Latency Ring Buffer & Live Outputs"]
        RING["LatencyRingBuffer\n(Measured PBO+CPU ms + Config Delay + Jitter + Drop%)"]
        NT4["LimelightNT4Bridge\n(botpose*, botpose_orb*, stddevs, rawfiducials, cl, tl)"]
        STUDIO["Tabbed LimelightStudioPanel\n(Preview+GT Error | Tuning+HSV Mask | Validation Sweeps)"]
        WEB["LimelightHttpServer (:5801 / :5807)"]
    end

    TAGS --> PBR --> CAMFBO --> PBO_W --> PBO_R
    PBO_R --> AT --> PNP --> RING
    PBO_R --> HSV --> RING
    PBO_R --> ONNX --> RING
    PBO_R --> MJPEG
    RING --> NT4
    RING --> STUDIO
    RING --> WEB
```

---

## Proposed Changes

### Component 1: Third-Party Dependencies (`External/apriltag` & `External/onnxruntime`)

#### [NEW] `External/apriltag/`
- Vendor the official `AprilRobotics/apriltag` C99 library (BSD-2-Clause, zero external dependencies):
  - Core files: `apriltag.c/.h`, `apriltag_quad_thresh.c`, `apriltag_pose.c/.h`, `common/*.c/.h`, and families (`tag36h11.c/.h`, `tag16h5.c/.h`, `tag25h9.c/.h`, `tagStandard41h12.c/.h`).
  - Compiled into a static CMake library `apriltag` with MSVC `/W0` warning suppression and Windows compatibility shims (`getopt` / `pthreads` stub since `nthreads = 1` runs single-threaded deterministically).

#### [NEW] `External/onnxruntime/` (or CMake `FetchContent` / Prebuilt Windows x64 SDK)
- Add Microsoft `onnxruntime` C++ CPU prebuilt SDK (`onnxruntime.lib` + `onnxruntime_cxx_api.h`) under `External/onnxruntime/` (with CMake `FRCBANANASIM_ENABLE_ONNX` option ON when SDK is present, cleanly copying `onnxruntime.dll` post-build next to `FRCBananaSim.exe`).

#### [MODIFY] `CMakeLists.txt`
- Add `apriltag` static library target and link it to `FRCBananaEngine` (keeping `FRCBananaPlant` strictly dependency-free).
- Link `onnxruntime` (when present) to `FRCBananaEngine` and add post-build DLL copy step for `FRCBananaSim` and `FRCBananaSim_Tests`.
- Register new `Vision/` and `Renderer/` source files and `Tests/Vision/Block11PixelVisionTests.cpp`.

---

### Component 2: Sharp, Mipmap-Safe PBR AprilTag Textures & Scene Integration

Replace Block 10's untextured hardcoded `0..32` triangle batches (`Main.cpp:1720-1776`) with real PBR-shaded, mipmap-safe AprilTag boards for all `tag36h11` IDs (`0..586`).

#### [NEW] `FRCBananaSim/Source/Renderer/AprilTagTextureAtlas.h`
#### [NEW] `FRCBananaSim/Source/Renderer/AprilTagTextureAtlas.cpp`
- Uses `apriltag`'s `tag36h11_create()` (and family lookup for `tag16h5`, `tag25h9`, `tagStandard41h12`) to generate exact tag bitmaps for **any valid ID** (no hardcoded `0..32` cap!).
- **Zero-Bleed Integer Mipmap Synthesis (`320×320` for `10×10` `tag36h11` + 1-cell white quiet zone):**
  - Base mip level `0` (`320×320`): exact `32×32` texels per cell (`white = 242,242,242` realistic printed matte white rather than pure HDR `255`, `black = 18,18,18` printed matte ink rather than impossible `0.0` reflectance).
  - Mip levels `1..5` (`160×160 → 80×80 → 40×40 → 20×20 → 10×10`): integer box average preserves **100% crisp module boundaries** with zero neighbor cell bleed down to `1 texel = 1 module`.
  - Mip levels `6..8` (`5×5 → 2×2 → 1×1`): standard energy-preserving box filter so distant sub-pixel tags attenuate naturally without aliasing shimmer.
  - Sampling parameters: `GL_TEXTURE_MAG_FILTER = GL_NEAREST`, `GL_TEXTURE_MIN_FILTER = GL_LINEAR_MIPMAP_LINEAR`, `GL_TEXTURE_WRAP_S/T = GL_CLAMP_TO_EDGE`, plus `GL_TEXTURE_MAX_ANISOTROPY_EXT` (when supported by driver) for sharp oblique viewing.
- Caches one `GLuint` texture per `(family, id)` lazily on demand.

#### [MODIFY] `FRCBananaSim/Source/Renderer/Renderer.h` & `FRCBananaSim/Source/Renderer/Renderer.cpp`
#### [MODIFY] `FRCBananaSim/Source/Main.cpp`
- Remove the untextured `kTag36h11Codes[33]` quad builder (`Main.cpp:1720-1776`).
- Submit `RenderAprilTagQuad` instances (world pose, `tagSizeM`, `family`, `tagId`, `roughness = 0.42f`, `metallic = 0.0f` for semi-matte laminated FRC tag boards—or configurable via `RenderSettings`) rendered through the **main PBR shader** (`pbr_main` / `DrawWorldPass`) so tags receive real arena shadows, overhead light specular glare, and IBL reflections in both the main viewport and all camera FBOs.

---

### Component 3: Async Double-Buffered `GL_PIXEL_PACK_BUFFER` Readback & Always-On Vision Loop

#### [MODIFY] `FRCBananaSim/Source/Renderer/Renderer.h` & `FRCBananaSim/Source/Renderer/Renderer.cpp`
- Extend `Renderer::Impl::CameraGpuTarget` (`Renderer.cpp:485`) with double-buffered PBO readback state:
  ```cpp
  struct AsyncPboSlot {
      GLuint pbo = 0;
      uint32_t width = 0;
      uint32_t height = 0;
      double captureSimTimeS = 0.0;
      bool pending = false;
  };
  AsyncPboSlot pboSlots[2];
  int pboWriteIdx = 0;
  std::vector<uint8_t> lastCompletedRgba;
  std::vector<uint8_t> lastCompletedGray; // Y-plane luminance ready for apriltag
  ```
- **Non-Stalling Two-Step PBO Flow (replacing `ReadCameraImageRgba8` at `Renderer.cpp:2298`):**
  1. `BeginAsyncCameraReadback(cameraName, captureSimTimeS)`: binds `t.outFbo` (`GL_READ_FRAMEBUFFER`) and `pboSlots[pboWriteIdx].pbo` (`GL_PIXEL_PACK_BUFFER`), calls `glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, nullptr)` (returns immediately as async DMA), marks slot `pending = true`, and swaps `pboWriteIdx ^= 1`.
  2. `ConsumeCompletedCameraReadback(cameraName, outFrame)`: checks `pboSlots[readIdx].pending` from the previous rendered frame; maps `GL_PIXEL_PACK_BUFFER` via `glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, byteCount, GL_MAP_READ_BIT)`, flips rows + computes BT.601 grayscale `uint8_t` buffer (`lastCompletedGray`) + optional RGBA buffer (`lastCompletedRgba` for MJPEG / HSV / ONNX), unmaps, and returns `captureSimTimeS` + measured readback duration (`cl` component).
  - Keep `ReadCameraImageRgba8(...)` only as an explicit synchronous helper for single-shot unit test / validation sweeps where an isolated frame must be read immediately.

#### [MODIFY] `FRCBananaSim/Source/Main.cpp`
- Remove the `if (limelightStudioPanel.IsOpen() || visionSystem.HasMjpegSubscribers(ci))` render gate (`Main.cpp:1795, 1899`) so **enabled vision cameras always render and enqueue async PBO readback** whenever NT4 or simulation is active (even with Preview and Web UI closed).
- Replace the synchronous `ReadCameraImageRgba8` + `visionSystem.EvaluateCamera` block (`Main.cpp:1904-1925`) with:
  1. Consume completed PBO frame `[readIdx]` from previous camera tick -> run `visionSystem.ProcessCameraPixels(ci, pboFrame)` -> push to `LatencyRingBuffer`.
  2. Flush `LatencyRingBuffer` up to current `simTimeS` -> `limelightNt4.Publish(...)`.
  3. If `cam.dueThisStep`: `renderer.RenderSimCamera(...)` + `renderer.BeginAsyncCameraReadback(...)`.
  4. Encode MJPEG from `pboFrame.rgba` **only** when `visionSystem.HasMjpegSubscribers(ci) > 0`.

---

### Component 4: 100% Pixel-Based Vision Solvers & Latency Ring Buffer

#### [NEW] `FRCBananaSim/Source/Vision/AprilTagPnPSolver.h` & `AprilTagPnPSolver.cpp`
- Wraps `apriltag_detector_t` (configured per camera `tagFamily`, `quad_decimate = pipe.decimate`, `quad_sigma = 0.0`, `refine_edges = 1`, `nthreads = 1`) and runs `apriltag_detector_detect` on the PBO grayscale buffer (respecting `pipe.cropRect` ROI and `fiducialIdFilters`).
- **Distortion-Aware `solvePnP` (Exact Real Limelight Math):**
  - Undistorts detected 2D tag corners using the camera's exact Brown-Conrady calibration (`fx, fy, cx, cy, k1, k2, k3, p1, p2`) via Newton-Raphson iterative inverse distortion.
  - **Single-Tag `IPPE-Square` (`SolvePnPIppeSquare`):** Analytically computes the two planar homography pose solutions for a `tagSizeM × tagSizeM` square tag, evaluates reprojection errors `e1 <= e2`, returns primary pose + exact `ambiguity = e1 / max(e2, 1e-9)` matching OpenCV `SOLVEPNP_IPPE_SQUARE` / Limelight `rawfiducials[6]`.
  - **Multi-Tag Iterative Levenberg-Marquardt PnP (`SolvePnPMultiTagLM`):** Jointly minimizes reprojection error across all visible tag 3D corners (`4 * N` correspondences in WPILib field frame) using `glm` Jacobian + damped Gauss-Newton (`botpose*` MegaTag1).
  - **MegaTag2 (`SolveMegaTag2YawConstrained`):** Locks camera yaw/pitch/roll from `robot_orientation_set` + camera mount extrinsics, and solves closed-form + LM-refined 3D camera translation across visible tag corners (`botpose_orb*`), eliminating single-tag planar flip ambiguity.
  - **Dynamic `stddevs[12]`:** Computed directly from detected tag count, mean pixel reprojection RMSE, tag pixel area, and `IPPE` ambiguity ratio (and sets high MT2 rotational stddev `9999999.0` per Limelight MegaTag2 spec).

#### [NEW] `FRCBananaSim/Source/Vision/ColorContourSolver.h` & `ColorContourSolver.cpp`
- Implements the real Limelight Color pipeline directly on RGBA8 PBO pixels (inside `cropRect`):
  1. Fast integer RGB → OpenCV-scale HSV (`H ∈ [0,180]`, `S ∈ [0,255]`, `V ∈ [0,255]`), supporting red Hue wrap-around (`hMin > hMax`).
  2. Binary thresholding + configurable `erosionSteps` / `dilationSteps` (`3×3` morphological pass).
  3. 8-connected component labeling → bounding box, pixel area `%`, aspect ratio `w/h`, fullness `pixelCount / boxArea`, and optional debug binary mask RGBA texture output for the Studio's **Threshold Mask Preview**!
  4. Filters by `minAreaPct`, `maxAreaPct`, `minAspectRatio`, `maxAspectRatio`, `minFullness`, sorts by `sortMode` (`largest`, `smallest`, `leftmost`, `rightmost`, `closest`), and emits `tv`, `tx`, `ty`, `txnc`, `tync`, `ta`, `tcornxy`.

#### [NEW] `FRCBananaSim/Source/Vision/OnnxObjectDetector.h` & `OnnxObjectDetector.cpp`
- **Primary Neural Mode (`.onnx` + `labels.txt`):** Loads user-configured `.onnx` detection model via `Ort::Session`, resizes/letterboxes PBO RGBA frame to model input tensor `(1, 3, H, W)`, executes inference, parses YOLO/SSD detections with `confidenceThreshold` and `nmsIouThreshold`, filters by `pipe.targetClasses`, and outputs `rawdetections`, `tv`, `tx`, `ty`, `ta`, `tclass`.
- **Built-in Pixel-Only Fallback (when `modelPath` is empty):** Uses `ColorContourSolver` + circularity/solidity contour scoring (`4π·Area / Perimeter²`) purely on the rendered PBO pixels so out-of-the-box game piece detection still works strictly from rendered pixels with zero analytical peeking.

#### [NEW] `FRCBananaSim/Source/Vision/LatencyRingBuffer.h` & `LatencyRingBuffer.cpp`
- Fixed-capacity ring buffer per camera holding timestamped `VisionFrameResult` packets (`captureSimTimeS`, `pboReadbackMs`, `pipelineComputeMs`, `targetPublishSimTimeS`).
- Delivery delay model:
  `targetPublishSimTimeS = captureSimTimeS + (pboReadbackMs + pipelineComputeMs + extraPipelineDelayMs + jitterSampleMs) * 0.001`
  with deterministic seeded PRNG (`latencyJitterMs`, `frameDropPct`).
- Sets `cl = pboReadbackMs + extraCaptureDelayMs`, `tl = pipelineComputeMs + cpuStats_.latencyPenaltyMs + jitterSampleMs`, `t2d[2] = cl + tl`, `botpose[6] = cl + tl`, and `botpose_orb[6] = cl + tl`.

#### Pipeline FPS Cap (Hardware Output Rate Limit)
- **Problem:** Block 10's `targetFps` preset values are sensor capture rates (LL2+/3/3A/3G = 90, LL4 = 120), not pipeline throughput. A real Limelight 3 running an AprilTag pipeline averages roughly 23 FPS, and a Limelight 4 roughly 30–60 FPS depending on pipeline/settings — the processor, not the sensor, is the bottleneck. Publishing simulated results at sensor rate would make vision measurements arrive far more often than real hardware, which silently corrupts pose-estimator tuning (measurement rate changes how much vision should be trusted vs. odometry).
- **Model:** `effectiveFps = min(sensorFps, pipelineFps)`, where `pipelineFps` is per hardware preset **and** per pipeline type/settings: `apriltag` scales with resolution and `decimate` (decimate 2 roughly doubles throughput vs. decimate 1 at full res), `color` is comparatively fast, `detector`/`classifier` depend on model size/input resolution, and SystemCore USB cameras share the existing CM5 CPU budget across cameras. `VisionSystem`'s existing `dueThisStep` throttling must use this `effectiveFps`, and the `LatencyRingBuffer` must not publish results faster than it — frames captured above the cap are dropped/coalesced exactly like real hardware, not queued.
- **Calibration-tuned value (required):** The pipeline FPS cap is a measured property of the team's actual camera, pipeline, and settings, so it **must be tunable in the calibration configuration** — exposed in the CalibrationConfigurator and stored in the `calibrated.json` overlay (never overwriting `sidecar.json`), alongside the other calibrated values. Hardware presets only seed a starting estimate; the team measures their real camera's average FPS for their pipeline (e.g. from the Limelight web UI / NT `fps` readout during a match-like run) and enters that measured value in the calibration configuration, and the sim then caps that camera's output at the calibrated rate. Changing pipeline type, resolution, or `decimate` re-derives the estimate from the preset model until re-measured/re-calibrated.
- **Consistency:** `tl` must stay consistent with the cap (a 23 FPS pipeline cannot claim single-digit-ms processing latency), the Studio telemetry shows sensor FPS vs. capped effective FPS vs. actual publish rate, and validation sweeps record the capped rate. Tests assert an LL3-preset AprilTag camera never publishes above its calibrated cap and that raising the calibrated value raises the publish rate.

#### [MODIFY] `FRCBananaSim/Source/Vision/VisionSystem.h` & `FRCBananaSim/Source/Vision/VisionSystem.cpp`
- Replace analytical `EvaluateCamera(...)` as the primary path with `ProcessCameraPixels(size_t camIndex, const CapturedCameraFrame& frame)` dispatching to `AprilTagPnPSolver`, `ColorContourSolver`, or `OnnxObjectDetector`, then pushing into `LatencyRingBuffer` and emitting `FlushReadyResults(double simTimeS)`.
- Gate the legacy Block 10 analytical `EvaluateCameraAnalytical(...)` strictly behind `allowAnalyticalHeadless_` (only enabled in non-GL `FRCBananaSimHeadless` when `--allow-analytical-vision-headless` is passed).
- Track live **Ground-Truth Comparison Telemetry** (`gtErrorPosM`, `gtErrorYawDeg`, `mt2ErrorPosM`) computed *post-solve* strictly for UI diagnostics & validation reporting (never read by any solver!).

---

### Component 5: Schema, Sidecar Configurator, Profile Store & Web UI Parity

#### [MODIFY] `FRCBananaSim/Source/Robot/Schema/RobotSidecar.h`, `RobotSchemaLoader.cpp`, `RobotSidecarSerializer.cpp`
- Add backwards-compatible optional fields (defaulted cleanly when omitted in existing `sidecar.json` files):
  - On `CameraOpticsConfig` (or `RobotCameraConfig`):
    - `std::string latencyPreset = "hardware_typical"` (`"ideal_zero"`, `"hardware_typical"`, `"systemcore_loaded"`, `"custom"`)
    - `double extraPipelineDelayMs = 14.0`, `double latencyJitterMs = 2.5`, `double frameDropPct = 0.0`
    - `ApplyCameraHardwarePreset(...)` populates realistic per-hardware baseline latency (e.g., LL4 `10 ms ± 1.5 ms`, LL3G `15 ms ± 2.5 ms`, SystemCore USB `22 ms ± 4.0 ms`).
  - On `VisionPipelineConfig`:
    - Detector: `std::string modelPath`, `std::string labelsPath`, `double confidenceThreshold = 0.5`, `double nmsIouThreshold = 0.45`
    - Color/Contour: `int erosionSteps = 1`, `int dilationSteps = 1`, `double minAspectRatio = 0.1`, `double maxAspectRatio = 10.0`, `double minFullness = 0.1`, `std::string sortMode = "largest"`

#### [MODIFY] `FRCBananaSim/Source/Tools/Configurator/Panels/CameraPanel.cpp` & `ConfiguratorState.cpp`
- Add **Latency & Jitter Profile** controls in `CameraPanel.cpp` (Preset dropdown + delay/jitter/frame-drop sliders).
- Add the **Pipeline FPS Cap** measured-value field to the CalibrationConfigurator / `calibrated.json` overlay (see Component 4): preset-seeded estimate, team-measured override, per camera + pipeline. The sidecar only carries the hardware preset; the tuned cap lives in calibration configuration.
- Add **Detector Model (`.onnx` / `labels.txt`) + Confidence/NMS** fields for `detector`/`classifier` slots, and **Morphology (`Erosion`/`Dilation`) + Contour Filters (`Aspect Ratio`, `Fullness`, `Sort Mode`)** for `color` slots.
- Extend `RunLinter()` to warn if a `detector` pipeline specifies a missing `.onnx` file path on disk (failing closed to pixel HSV+circularity fallback or flagging an error if broken).

#### [MODIFY] `FRCBananaSim/Source/Vision/LimelightProfileStore.cpp` & `LimelightHttpServer.cpp`
- Persist the new pipeline/latency fields in `limelight_profiles.json` and expose them in `:5801` Web UI (Erosion/Dilation, Contour Filters, Detector Model/Confidence, Latency/Jitter) and `:5807` `/config` & `/status` JSON.

---

### Component 6: Tabbed `LimelightStudioPanel` UX & Validation Stress Suite

Matching Block 9's `VisualStudioPanel` UX (tabs, 1-click presets, `(?)` plain-English tooltips, `ImPlot` diagnostics):

#### [NEW] `FRCBananaSim/Source/Vision/VisionValidationRunner.h` & `VisionValidationRunner.cpp`
- Automates deterministic in-sim or headless-GL camera sweeps without user hand-driving:
  1. **Distance Sweep (`0.5 m → 8.0 m`):** Moves test camera/robot across calibrated ranges facing field `tag36h11` boards; records detection rate, MT1 & MT2 `cm`/`deg` error, and `IPPE` ambiguity.
  2. **Grazing Angle Sweep (`0° → 75°`):** Rotates viewing incidence; records single-tag `IPPE` flip rate vs. MegaTag2 stability.
  3. **Spin Motion Blur Sweep (`0 → 540 deg/s`):** Applies angular velocity matching exposure time; verifies pixel blur degradation and realistic dropout curve.
  4. **Arena Glare & Exposure Sweep (`exposure 0.5–25 ms` + high-intensity specular light):** Verifies glare/blowout dropout and recovery.
- Exports sweep tables to CSV/JSON under `FRCBananaSim/Resources/Config/` or user-chosen path.

#### [MODIFY] `FRCBananaSim/Source/Renderer/UI/LimelightStudioPanel.h` & `LimelightStudioPanel.cpp`
- Upgrade into a clean 3-tab Studio window (`ImGui::BeginTabBar`):
  1. **Tab 1 — Live Preview & Telemetry:**
     - NT4 Client/Server transport + live **MegaTag2 IMU (`robot_orientation_set`) Heartbeat Badge** (alerts user clearly if robot code isn't pushing IMU orientation for MT2!).
     - SystemCore CM5 CPU bar + `Open Web UI :5801`.
     - Live camera preview + 2D overlay (detected tag quads, tag IDs, crosshair, corner residuals) + **Live MT1 & MT2 vs. Physics Ground-Truth Error (`ΔX, ΔY` in cm, `ΔYaw` in deg)** + **Latency Ring Buffer Readout (`cl`, `tl`, jitter, dropped frames)** + optional **3D Ghost Robot Pose** toggle rendered in the main arena viewport!
  2. **Tab 2 — Pipeline & Latency Tuning:**
     - **Latency & Jitter Preset Dropdown** (*Ideal 0 ms*, *LL3G/4 Typical*, *SystemCore Loaded*, *Custom*) + sliders with `(?)` tooltips.
     - **Color / Thresholding Controls** + **Live Binary HSV Mask Preview** toggle (displays thresholded white-on-black mask right in the preview window just like Limelight's Thresholding tab!).
     - **ONNX Neural Detector** `.onnx` / `labels.txt` path + confidence/NMS sliders.
     - **Optics & AprilTag** sliders (`decimate`, `exposure`, `gain`, `noise`, `bloom`, `shutter`) persisted to `limelight_profiles.json`.
  3. **Tab 3 — Validation & Stress Suite:**
     - 1-click **Run Distance / Angle / Blur / Glare Sweep** buttons + **Run All Validation Sweeps**.
     - Real-time `ImPlot` charts plotting **Pose Error (cm)** and **Detection Rate (%)** vs. Distance / Angle / Spin deg/s / Exposure, plus **Export CSV / JSON Report** button.

---

### Component 7: Mirrored Documentation Updates (`GEMINI.md`)

- Update all linked/mirrored documentation pairs together:
  - `Docs/LimelightGuide.md` (update from "analytical" to full pixel-only AprilTag/Color/ONNX pipeline, latency ring buffer, binary mask preview, and Validation Suite).
  - `Docs/SidecarConfiguratorGuide.md` ↔ `FRCBananaSim/Source/Tools/Configurator/README.md` (new latency/jitter, ONNX model, and color morphology fields in `CameraPanel`).
  - `Docs/RobotIntegration.md` ↔ `FRCBananaSim/Resources/RobotIntegration/README.md` (WPILib `SwerveDrivePoseEstimator::AddVisionMeasurement` timestamping with `cl + tl`, `robot_orientation_set` for MegaTag2, and `stddevs` consumption).

---

## Verification Plan

### Automated Tests
1. **Build Verification:**
   - `cmake -B build_rel -S .` (verify `apriltag` and `onnxruntime` targets configure cleanly).
   - `cmake --build build_rel --config Release --target FRCBananaSim SidecarConfigurator FRCBananaSim_Tests`
2. **New Pixel-Vision & PnP Test Suite (`Tests/Vision/Block11PixelVisionTests.cpp` [NEW]):**
   - **Mipmap-Safe Tag Texture Test:** Verify `AprilTagTextureAtlas` generates valid `320×320` textures for `tag36h11` IDs `0`, `16`, `256`, and `586`, with crisp integer-aligned mip levels `320..10` and `glGetError() == GL_NO_ERROR`.
   - **Real OpenGL Pixel AprilTag + `solvePnP` Validation Sweep:** Render real `tag36h11` boards via OpenGL 3.3 FBO + `cameraOptics` + async double-buffered PBO readback across:
     - **Distance (`1.0 m`, `2.5 m`, `5.0 m`):** Record MT1/MT2 error curves and report against the `< 3–5 cm` / `< 3 cm` aims — reported, not asserted as hard limits, until real Limelight data exists to set honest bands (see Accuracy Targets). Tests only assert loose sanity bounds (detection happens, error is finite and grows with distance, MT2 beats MT1 on ambiguity), so realistic glare/blur variance cannot make the suite flaky.
     - **Grazing Angle (`0°`, `35°`, `60°`):** Verify `IPPE-Square` ambiguity rises at oblique angles while MegaTag2 translation error stays near the `< 3 cm` aim (reported curve, not a hard assert).
     - **Spin Blur (`0 deg/s` vs `360+ deg/s` with `8 ms` exposure):** Verify high angular velocity triggers realistic blur dropout from rendered pixels (zero analytical shortcut).
     - **Glare / Overexposure (`exposure 25 ms` + intense arena spotlight):** Verify saturation blowout degrades/drops detection authentically.
   - **Pixel Color & Fallback Detector Test:** Render colored targets (e.g., yellow Fuel sphere) under PBR lighting, run `ColorContourSolver` and fallback `OnnxObjectDetector` on PBO pixels, and assert accurate `tx`/`ty`/`ta` and HSV mask output (plus optional `.onnx` unit test when a tiny test `.onnx` fixture is loaded).
   - **Latency Ring Buffer & `PoseEstimator` NT4 Fusion Test:** Feed timestamped `LatencyRingBuffer` frames over live `LimelightNT4Bridge` into a simulated WPILib-style `PoseEstimator` loop (drifting odometry + `robot_orientation_set` + `botpose_wpiblue` / `botpose_orb_wpiblue` + `stddevs` + `cl/tl` latency compensation) and check convergence toward the `< 4 cm` aim during motion (reported; loose sanity bound asserted, exact band set later from real Limelight data).
   - **Headless Fail-Closed Test:** Verify non-GL vision fails closed by default and only enables Block 10 analytical solver when `allowAnalyticalHeadless == true`.
3. **Full Regression Suite:**
   - `ctest --test-dir build_rel -C Release --output-on-failure`

### Manual Verification
1. Launch `SidecarConfigurator.exe`, verify `CameraPanel` configures Latency/Jitter presets, Color morphology/contour filters, and `.onnx` model paths cleanly (without touching protected repo files).
2. Launch `FRCBananaSim.exe` with `REBUILT_2026` field and a camera-equipped robot; **keep `LimelightStudioPanel` closed** and confirm NT4 `/limelight/*` still streams live pixel detections to connected C++ robot code (`./gradlew simulateNative`) while physics stays smooth.
3. Open **Camera & Vision Preview** (`LimelightStudioPanel`):
   - **Tab 1:** Inspect live MT1/MT2 vs. Ground-Truth cm/deg error, MegaTag2 IMU heartbeat badge, and toggle the **3D Ghost Robot Pose** in the arena.
   - **Tab 2:** Toggle **Binary HSV Mask Preview**, adjust HSV + erosion/dilation sliders live, switch latency presets, and confirm settings save to `limelight_profiles.json` (`sidecar.json` untouched).
   - **Tab 3:** Run **Validation & Stress Suite** sweeps and confirm `ImPlot` curves and CSV export match real optical behavior.
