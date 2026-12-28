# FRCBananaSim VR Guide (Oculus / Meta Quest — PCVR & Standalone)

FRCBananaSim supports stereoscopic 6-DOF VR via the open-source **Khronos OpenXR SDK (Apache 2.0)** in two form factors:

1. **PCVR (Quest Link / Air Link / Virtual Desktop / SteamVR)** directly inside `FRCBananaSim.exe`.
2. **Standalone Meta Quest APK** (`AndroidQuest/`) connecting over LAN Wi-Fi to the PC Host (`FRCBananaSim --vr-host`) so your Windows PC runs 1 kHz Jolt physics, WPILib robot code (`halsim_bananasim.dll`), and the real FRC Driver Station while the Quest renders natively at 90/120 Hz.

---

## 1:1 Alliance Driver Station Sightlines & Real-World Walking

- Your VR stage floor is anchored at `(camXM, camYM, 0.0)` from the loaded field pack's `FieldManifest::allianceStations` (e.g., `Blue1`–`Blue3`, `Red1`–`Red3`), aligned to `camHeadingDeg` looking into the field.
- Using OpenXR `STAGE` reference space, **walking left/right, leaning around field structures, and crouching/standing move the VR camera 1:1 in real-world meters**.
- **Recenter**: Press **B** on the Right Touch controller (or click **Recenter Standing Pose** on the PC UI) to snap your current room position & facing direction to the exact center of the Driver Station.
- **Seated Mode**: Enable `--vr-seated` (or check *Seated Mode* in the `VR & Quest` tab) to lock eye height to the station's `camZM`.

---

## Two Live-Switchable VR Modes (Driver + Coach Workflow)

| Mode | In the Oculus / Quest Headset | On the PC Monitor |
| :--- | :--- | :--- |
| **Solo / Full-HUD Mode** (`--vr-mode=solo`) | Crisp hardware-composited virtual Driver Station laptop quad (`XrCompositionLayerQuad`) with DS state, match clock, score, battery, and Touch-controller laser clicking. | Clean **Match / Broadcast Spectator View** (`Auto-Orbit Robot`, `Sideline Broadcast`, `Overhead Tactical`, `Free-Fly`, or `VR Eye Mirror`) with a compact broadcast bar. |
| **Competition Realism / Coach Mode** (`--vr-mode=coach`) | **ZERO HUD, zero overlays, zero debug lines** — pure 1:1 realistic sightlines behind the alliance glass. | Full **Coach Station Console** (large DS status banner, giant match timer, Blue/Red score, battery & brownout alert, match controls, broadcast/tactical view, and full telemetry tabs). |

Press **Y** on the Left Touch controller or click the mode toggle button on the PC to switch live without restarting VR.

---

## Quick Start: PCVR (Quest Link / Air Link / Virtual Desktop)

1. Connect your Oculus / Meta Quest to your Windows PC via **Meta Quest Link** (USB or Air Link) or **Virtual Desktop** and ensure it is set as the active OpenXR runtime.
2. Start FRCBananaSim with VR enabled (or start normally and open the **VR & Quest** tab):
   ```powershell
   FRCBananaSim.exe --vr --vr-mode=coach --vr-station=Blue1
   ```
3. Start your WPILib Robot Code simulation + real **FRC Driver Station** with your physical Xbox/joystick controllers plugged into the PC (standard `halsim_bananasim.dll` shared-memory workflow).
4. Put on the Quest, stand in your room, press **B** to recenter at the alliance glass, and drive!

### CLI Options
- `--vr` — Start OpenXR PCVR session immediately at launch.
- `--vr-mode=solo|coach` — Choose `SoloFullHud` or `CompetitionCoach` (default: `coach`).
- `--vr-station=Blue1..Red3` — Pick initial Alliance Driver Station (otherwise follows DS `allianceStation` automatically).
- `--vr-seated` — Lock eye height to `AllianceStationPose::camZM`.
- `--vr-host` — Start the Standalone Quest LAN Host server (`UDP :3320` / `TCP :3321`, streaming full per-link `.glb` manifests, SHA-256 asset downloads, and 90 Hz transforms + DS/Match state).
- `--net-hal` — Enable the Phase 5 wireless LAN UDP binary HALSim receiver (`UDP :3310`) on slot 0 so a separate robot-code laptop can drive this sim over Wi-Fi via `BANANASIM_NET_HOST=<ip>:3310`.

---

## Quick Start: Standalone Meta Quest APK (`AndroidQuest/`)

1. Open `AndroidQuest/` in **Android Studio** (with Android NDK 27+ installed) and build `app-release.apk` (uses the official Apache-2.0 `org.khronos.openxr:openxr_loader_for_android` prefab and full `FRCBananaRender` GLES 3.2 PBR/GLB pipeline + optional Phase 5 ARM64 Jolt Physics).
2. Enable Developer Mode on your Quest and sideload via USB:
   ```powershell
   adb install -r AndroidQuest\app\build\outputs\apk\release\app-release.apk
   ```
3. **Mode A — PC Host Sync (Full 1 kHz PC Physics + Real FRC Driver Station + Coach Station)**:
   On your Windows PC (same Wi-Fi/LAN), run FRCBananaSim as the host alongside WPILib robot code and FRC Driver Station:
   ```powershell
   FRCBananaSim.exe --vr-host --vr-mode=coach
   ```
   Launch **FRCBananaSim VR** on the Quest — it auto-discovers your PC host over UDP `:3320`, caches your field & robot `.glb` meshes once by SHA-256, and renders native 90/120 Hz stereo PBR visuals while syncing DS/Match state and Coach/Solo mode live.
4. **Mode B — Phase 5 On-Quest Local Physics (Wireless Laptop Robot Code or PC-Free Bluetooth Xbox Controller)**:
   - Push a robot pack under `/sdcard/Android/data/com.frcbananasim.vr/files/Resources/Robots/<RobotName>/` (and `Config/materials.json`).
   - **Drive from real WPILib robot code over Wi-Fi**: Set `BANANASIM_NET_HOST=<quest-ip>:3310` in your robot project's sim environment (with `halsim_bananasim.dll` rebuilt via `build_dll.bat`), OR set `HALSIMWS_HOST=<quest-ip>` for WebSocket `:3300/wpilibws`.
   - **Drive completely offline (no PC)**: Pair any Bluetooth Xbox controller directly to the Meta Quest (Left Stick = translate, Right Stick X = rotate, LT = intake, RT = shooter, LB = slow mode, X = X-lock brake, Y = rezero field heading).
