# FRCBananaSim VR Implementation Plan (PCVR + Standalone Oculus / Meta Quest)

## Goal Description

Enable **FRCBananaSim** to run in 6-DOF stereoscopic VR on **Oculus / Meta Quest** headsets in two complementary form factors:

1. **PCVR (Windows OpenXR via Quest Link / Air Link / Virtual Desktop)**: Runs directly inside `FRCBananaSim.exe` on Windows alongside real WPILib robot code, `halsim_bananasim.dll`, and the real FRC Driver Station + USB controllers.
2. **Standalone Meta Quest (Android ARM64 APK via OpenXR + OpenGL ES 3.2)**: Runs natively on the Quest headset, backed by a lightweight **LAN State-Sync protocol** (`FRCBananaVrNet`) to the PC Host (so real FRC Driver Station, WPILib robot code, and 1 kHz Jolt physics run at full fidelity while the Quest renders natively at 90/120 Hz with zero video-streaming latency), with an optional phase for full on-device Jolt physics + wireless HALSim/DS bridge.

Both form factors deliver:
- **1:1 Human-Scale Alliance Driver Station Sightlines & Real-World Walking**: Anchored on the floor (`Y = 0`) behind the alliance station glass using the exact `FieldManifest::allianceStations` poses authored in `field.json` (e.g., `REBUILT Block_Field/field.json`). Using OpenXR `XR_REFERENCE_SPACE_TYPE_STAGE`, walking left/right, leaning around field structures, and crouching/standing move the VR camera 1:1 in real-world meters (`WorldEyePose = StageAnchorTransform * HeadsetPoseInRoom`), with an optional Seated Mode eye-height override (`camZM`) and one-button Recenter.
- **Two Live-Switchable VR Presentation Modes**:
  - **Mode 1 — Solo / Full-HUD VR Mode**: The Quest displays the full PC HUD (Driver Station status, Match timer/shifts, Score, Battery, Telemetry, Limelight preview, Match controls) on a razor-sharp compositor quad layer (`XrCompositionLayerQuad`) positioned like a real Driver Station laptop, while the PC monitor switches to an independent **Match / Broadcast Spectator View** so observers can watch the driver drive.
  - **Mode 2 — Competition Realism (Driver + Coach) Mode**: The Quest renders **zero HUD and zero floating overlays** — pure 1:1 sightlines behind the glass with only real physical field elements and indicator lights — while the PC monitor displays the **Coach Station** (full Driver Station telemetry, shift timers, score, Limelight feed, and tactical/broadcast 3D view) so a human coach can coach the driver in real time.

---

## Licensing & Open-Source Stack

- **Khronos OpenXR SDK & Loader**: Fully open source (**Apache 2.0**, MIT-compatible), used for both Windows PCVR and Android Quest (`org.khronos.openxr:openxr_loader_for_android`).
- **No proprietary Meta/Oculus SDK code** is compiled into the repository; the app talks to Meta Quest Link, Virtual Desktop, SteamVR, or Quest Horizon OS dynamically through the open OpenXR ABI.

---

## System Architecture

```mermaid
flowchart TB
    subgraph PC["Windows PC (Robot Code + Driver Station + Sim Host)"]
        DS["FRC Driver Station\n(USB Xbox / Joysticks)"] --> RC["WPILib Robot Code\n(C++ / Java)"]
        RC <-->|"Shared Memory v4 (1 kHz)\nhalsim_bananasim.dll"| WORLD["SimulationWorld\n(Jolt 1 kHz + 1..6 Robots +\nMatchController + Field)"]
        WORLD -->|"PCVR Path"| REND_PC["FRCBananaRender (GL 4.3 Core)\nStereo Eyes + PC Match/Coach View"]
        REND_PC -->|"OpenXR Win32\nXR_KHR_opengl_enable"| OXR_PC["Meta Quest Link /\nAir Link / Virtual Desktop"]
        WORLD -->|"Standalone Host Path\n90 Hz Binary Delta (UDP/TCP)"| NET_HOST["VrHostServer\n(:3320 UDP / :3321 TCP)"]
        WORLD -->|"Coach / Match View"| MONITOR["PC Monitor\n(Coach HUD or Match Spectator)"]
    end

    subgraph QUEST["Oculus / Meta Quest Headset"]
        OXR_PC -.->|"USB / Wi-Fi PCVR"| EYE_DISP["Quest Stereo Displays\n(72 / 90 / 120 Hz)"]
        NET_HOST <-->|"LAN Wi-Fi (~3-6 KB/frame)\nPoses + Lights + DS/Match State"| NET_CLI["VrClientSession\n(Standalone Quest APK)"]
        NET_CLI --> REND_Q["FRCBananaRender (GLES 3.2)\nNative Stereo + Optional HUD Quad"]
        REND_Q -->|"OpenXR Android\nXR_KHR_opengl_es_enable"| EYE_DISP
    end
```

---

## Phased Implementation Plan

### Phase 1: Renderer Stereo, Shared-Shadow & Engine Pacing Refactor (`FRCBananaRender`, `Engine`)
1. **OpenGL Context Upgrade**: Request OpenGL `4.5` Core → fallback `4.3` Core → fallback `3.3` Core in `Renderer::Renderer(...)` so Meta Quest Link's `XR_KHR_opengl_enable` minimum GL 4.3 requirement is satisfied while keeping `#version 330 core` shaders untouched.
2. **Split Shadow Generation vs. Sampling**: Decouple `shadowsEnabled` in `Renderer::RenderSceneInternal` into `updateShadows` and `sampleShadows`, adding `Renderer::PrepareSharedShadowPass(...)` so CSM/spot/point shadows render **once per frame** from the cyclopean head view and are sampled by both Left and Right eyes.
3. **External Stereo View API**: Add `Renderer::RenderExternalView(scratchId, ExternalViewRenderDesc, submission)` supporting external OpenXR swapchain FBOs, asymmetric off-axis `projMat`, `targetIsSrgb` (`GL_FRAMEBUFFER_SRGB` with linear post-composite to avoid double-gamma), and `renderDebugDraw` toggle (off in Competition Zero-HUD mode).
4. **Offscreen ImGui Quad Rendering**: Add `Renderer::RenderImGuiToFbo(fbo, w, h)` and desktop-pass control so Solo-HUD mode can render Dear ImGui cleanly into the OpenXR `XrCompositionLayerQuad` while the PC monitor renders a clean Match Spectator view.
5. **OpenXR Frame Pacing Hook**: Add `Engine::SetFramePacingCallback` so OpenXR `xrWaitFrame()` owns frame cadence in VR without disturbing the 200 Hz outer / 1 kHz plant deterministic physics accumulator.

### Phase 2: Cross-Platform OpenXR Backend (`FRCBananaVR`)
1. **Khronos OpenXR SDK Integration**: Vendor/Fetch Khronos OpenXR headers + loader (`FRCBANANASIM_ENABLE_VR`, default `ON` when SDK present, graceful fallback when no HMD runtime is installed).
2. **`VrTypes.h`**: Shared enums & structs (`VrPresentationMode::SoloFullHud` / `CompetitionCoach`, `PcMonitorViewMode`, `VrEyeView`, `VrStageAnchor`, `VrControllerState`, `VrHudQuadTransform`).
3. **`VrStationRig.h/.cpp`**:
   - Converts `FieldManifest::allianceStations[key]` (`camXM`, `camYM`, `camZM`, `camHeadingDeg`) from WPILib NWU to Engine coordinates via `FieldCoords::WpiNwuToEngine`.
   - Anchors the OpenXR `STAGE` floor at `(camXM, camYM, 0)` facing along `camHeadingDeg` so 6-DOF walking, leaning, and real height match 1:1 in meters.
   - Supports arbitrary world spawn anchors, Seated Mode eye-height override (`camZM`), and one-button Recenter (aligning current room XZ & yaw to station center).
   - Computes asymmetric OpenGL NDC `[-1, 1]` projection matrices from OpenXR `XrFovf` angles and cyclopean head view/FOV for shared shadows.
4. **`VrSession.h/.cpp`**:
   - OpenXR instance/system/session/swapchain lifecycle (`XR_KHR_opengl_enable` on Windows, `XR_KHR_opengl_es_enable` + `XR_KHR_android_create_instance` on Android).
   - Per-eye stereo swapchains (`GL_SRGB8_ALPHA8` / `GL_RGBA8`) + FBOs + depth renderbuffers.
   - Dedicated `1280x800` HUD quad swapchain submitted via `XrCompositionLayerQuad` **only** when `SoloFullHud` is active (omitted in `CompetitionCoach` mode).
   - Oculus Touch controller action set (aim pose, trigger click, thumbstick scroll, recenter, mode toggle).
5. **`VrHudSurface.h/.cpp`**:
   - Positions virtual DS laptop quad (`0.72 m × 0.45 m`, `0.85 m` forward, `1.15 m` high, `35°` tilt) relative to the Driver Station stage.
   - Ray-plane intersection from Touch controller aim pose → `(u, v)` ImGui pointer coordinates + click/scroll injection.

### Phase 3: Dual-Mode VR, PC Match Spectator & Coach Station (`Main.cpp`)
1. **CLI & Runtime Controls**: `--vr`, `--vr-mode=solo|coach`, `--vr-station=Blue1..Red3`, `--vr-seated`, `--vr-host`, plus live **VR & Coach** tab in Main to start/stop VR, toggle Solo ↔ Competition Coach live, recenter, switch stations, and configure PC Match camera.
2. **Solo / Full-HUD VR Mode**:
   - Headset renders stereo 3D scene + sharp `XrCompositionLayerQuad` carrying the full PC ImGui HUD.
   - PC monitor switches to clean **Match / Spectator View** (`Auto-Orbit Robot`, `Sideline Broadcast`, `Overhead Tactical`, `Free-Fly`, or `VR Eye Mirror`) with a compact broadcast bar.
3. **Competition Realism (Driver + Coach) Mode**:
   - Headset renders **zero HUD, zero overlays, zero debug lines** — pure 1:1 sightlines behind the alliance glass.
   - PC monitor runs **`CoachStationPanel`**: high-contrast Driver Station banner (`ENABLED AUTO/TELEOP/TEST`, `DISABLED`, `E-STOP`), giant Match Timer, Shift / Scoring Gate countdown & flash indicator, Blue vs. Red Score, Battery Voltage + brownout indicator, Match Start/Stop/Reset controls, Station/Recenter controls, and 3D Match/Tactical view.
4. **Automatic Driver Station Sync**: Automatically updates the active Driver Station anchor when `SimInputs::allianceStation` updates from the real FRC Driver Station (with manual lock option).

### Phase 4: GLES 3.2 Portability & Standalone Quest APK (`AndroidQuest/`, `FRCBananaVrNet`)
1. **GLES 3.2 Renderer Portability**:
   - Introduce `Renderer/GlApi.h` (`<GLES3/gl32.h>` on Android, `<glad/glad.h>` on Desktop).
   - Add GLSL 3.30 Core → GLES 3.20 (`#version 320 es` + precision qualifiers) auto-translation inside `ShaderLibrary::CompileProgram`.
   - Guard desktop-only calls (`glPolygonMode`, GLFW/WGL paths) with `#if !FRCBANANASIM_USE_GLES`.
2. **LAN State-Sync Protocol (`VrNetProtocol.h`, `VrHostServer.h/.cpp`, `VrClientSession.h/.cpp`)**:
   - UDP `:3320` for LAN discovery + 90 Hz binary world-delta snapshots (`~3–6 KB/frame`: DS flags, match timer/score, battery/bus current, dynamic robot link & game piece transforms, indicator light bitmask, presentation mode).
   - TCP `:3321` for reliable `VrSessionManifest` (field/robot asset hashes, `AllianceStationPose` map), one-time `.glb`/`field.json` asset sync cached by SHA-256 on Quest storage, and bidirectional control messages (recenter, mode toggle, Solo-HUD match commands).
3. **Standalone Quest Project (`AndroidQuest/`)**:
   - Gradle + Android NDK CMake project targeting `arm64-v8a` with `org.khronos.openxr:openxr_loader_for_android` (Apache 2.0), `QuestMain.cpp` (`android_main` + EGL 3.2 + `VrSession` + `VrClientSession` + `Renderer(ExternalContext)` + local ImGui HUD quad for Solo mode).

### Phase 5 (Optional Follow-Up): On-Quest Offline Physics + Wireless HALSim Bridge
- Link `FRCBananaRuntime` (Jolt ARM64 NEON) into the Quest APK.
- Support direct robot-code connection over Wi-Fi via `HALSimWebSocketServer` (`:3300/wpilibws`) or a LAN UDP/TCP mode (`BANANASIM_NET_HOST`) in `halsim_bananasim.dll`.
- Support Android Bluetooth Xbox controllers for PC-free Playground practice.

---

## Verification Plan

### Automated Tests (`FRCBananaSim_Tests --vr`)
- **Station Anchor & 6-DOF Walking Math**: Verify `ComputeStationStageAnchor` against `REBUILT Block_Field/field.json` for all 6 stations (`Blue1..3`, `Red1..3`) — floor origin, standing eye height, seated override, walking offset in meters, and recenter alignment.
- **Asymmetric OpenXR Projection**: Verify `CreateOpenXrProjection(XrFovf, near, far)` frustum corners in OpenGL NDC `[-1, 1]`.
- **Shared-Shadow Dual-Eye Render**: Offscreen GL test calling `PrepareSharedShadowPass` once + two `RenderExternalView` eye passes (asserting 0 GL errors, stereo parallax difference, `shadowPasses == 0` on eye passes, and sRGB mode cleanliness).
- **VR Net Protocol Round-Trip**: Binary encode/decode tests for `VrSessionManifest`, `VrWorldDeltaPacket` (6 robots + 100 balls + DS state + indicator lights), and `VrClientInputPacket`, plus loopback TCP/UDP `VrHostServer` ↔ `VrClientSession` test.
- **Full Regression Suite**: `ctest --test-dir build -C Release --output-on-failure`.

### Manual Verification (Oculus / Meta Quest)
1. PCVR Solo-HUD + PC Match View (`FRCBananaSim --vr --vr-mode=solo`) with real FRC Driver Station + robot code.
2. PCVR Competition Realism / Driver + Coach Mode (`FRCBananaSim --vr --vr-mode=coach`) verifying zero HUD in headset and full Coach Station on PC.
3. Physical 6-DOF walking/leaning behind alliance glass + Recenter button + live Solo ↔ Coach toggle.
4. Standalone Quest APK sideload (`adb install`) connecting to `FRCBananaSim --vr-host` over Wi-Fi.
