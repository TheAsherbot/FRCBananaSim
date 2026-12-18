# BananaSimRecorder — Robot-Side Season-Code Integration (C++)

> **Other copy:** [FRCBananaSim/Resources/RobotIntegration/README.md](../FRCBananaSim/Resources/RobotIntegration/README.md) (keep both copies in sync).

Drop [`BananaSimRecorder.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorder.h) + [`BananaSimRecorderVersion.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderVersion.h) (and optionally [`BananaSimRecorderCTRE.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderCTRE.h) / [`BananaSimRecorderREV.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderREV.h)) into your WPILib **2026** C++ robot project. Register every mechanism **once**, call `recorder.Update()` in `RobotPeriodic()`, and write calibration tests as plain code in `TestPeriodic()`. Each Test-mode enable becomes one labeled recording that streams live over NT4 (`/BananaSim` v3) to CalibrationConfigurator; the configurator is a passive listener that labels and fits. The same stream feeds MatchRecorder for matches and drive practice.

This replaces the old desktop-driven calibration agent (`BananaCalibrationAgent` + copy-and-edit `RobotCalibration`, `/BananaCal` v2), which is deleted for C++. **Java:** `BananaCalibrationAgent.java` / `RobotCalibration.java` stay on v2 until Phase 4, so a Java robot cannot talk to the new configurator yet.

## Safety ownership — read this first

- **The recorder never commands motors.** It only samples the getters you register. It cannot stop anything.
- **All desktop-enforced safety from the old agent is gone:** no preflight, no heartbeat watchdog, no FMS lockout of your test code, no argument bounds, no position-limit auto-stop. Your `TestPeriodic()` code owns soft limits and stop conditions, exactly like teleop code does.
- `SetSoftLimits()` only **flags** breaches in the recording and UI. It never enforces them.
- Nothing in the `/BananaSim` protocol can command motors. The only desktop-to-robot topic is `Request` (back-fill / bundle download / ack), honored only for the most recent recording, rate-limited, and ignored while FMS-enabled. Worst case for a bogus request is bounded bandwidth.

## Example

```cpp
// Robot.h
#include "BananaSimRecorder.h"
#include "BananaSimRecorderCTRE.h"
bs::BananaSimRecorder m_recorder{"Banana2027"};

// Robot.cpp
Robot::Robot() {
  m_recorder.AddBattery();
  m_recorder.AddSwerve("Swerve", [this] { return m_drive.GetRecorderSample(); });
  bs::ctre::AddElevator(m_recorder, "Elevator", m_elevator.Lead(), {.gearing = 9.0, .drumRadiusM = 0.0254});
  m_recorder.AddArm("Wrist", [this] { return bs::MechSample{ .appliedVolts = m_wrist.Volts(),
      .position = m_wrist.AngleRad(), .velocity = m_wrist.VelRadps(), .statorCurrentA = m_wrist.Amps() }; });
  m_recorder.SetPoseSource([this] { return m_poseEstimator.GetEstimatedPosition(); });
  m_recorder.AddLimelight("limelight-front");
  m_recorder.Start();
}
void Robot::RobotPeriodic() { frc2::CommandScheduler::GetInstance().Run(); m_recorder.Update(); }

void Robot::TestInit() {
  m_recorder.SetTestLabel("elevator_quasistatic_up");
  m_recorder.SetActive({"Elevator"});
  m_t0 = frc::Timer::GetFPGATimestamp();
}
void Robot::TestPeriodic() {               // your test, your safety
  auto t = (frc::Timer::GetFPGATimestamp() - m_t0).value();
  auto v = units::volt_t{std::min(0.5 * t, 6.0)};
  m_elevator.SetVoltage(m_elevator.HeightM() < 1.2 ? v : 0_V);
}
```

Mechanism names must match your robot's sidecar mechanism names — the configurator checks them against the sidecar and flags mismatches (it never writes to the sidecar). Everything registered is always streamed; `SetActive({...})` (default: all) only marks what gets **fitted**, and the fitter is chosen from the mechanism's sidecar role.

## Registration API

Call all of these once, before `Start()`. Registering after `Start()` is rejected with a Driver Station warning, because the schema hash must stay stable.

| Call | Meaning |
| :--- | :--- |
| `AddBattery(totalCurrentA = nullptr)` | Battery voltage from `RobotController`, plus an optional total-current getter (A). Without it, `totalCurrent` streams NaN. |
| `AddSwerve(name, fn)` | `fn` returns `SwerveSample`: 4 modules (FL, FR, BL, BR) × steer/drive `MechSample` (steer rad, drive wheel rad), robot-relative measured `ChassisSpeeds`, gyro yaw rad. |
| `AddElevator(name, fn)` | `MechSample` in m, m/s. |
| `AddArm(name, fn)` | Rotary joint in rad, rad/s — arm/hood/wrist/turret/four-bar; sidecar role picks the fitter. |
| `AddFlywheel(name, fn)` / `AddRoller(name, fn)` | Rotary in rad, rad/s. |
| `AddDifferential(name, fn)` / `AddCoupling(name, fn)` | `fn` returns `std::array<MechSample, 2>` (axes A and B). |
| `AddLimelight(ntTableName)` | Subscribes to that Limelight NT table for botpose/report channels. The recorder never writes to the table. |
| `SetPoseSource(fn)` | `fn` returns `frc::Pose2d` or `frc::Pose3d` (two overloads). |
| `SetSoftLimits(name, minPos, maxPos)` | Flag-only position limits in mechanism SI. May be called before or after `Start()`. |
| `AddMainThreadUpdateHook(fn)` | Runs at the top of every `Update()` on the main thread. The vendor adapters register their cache refresh here. |

`MechSample` is all SI at the mechanism output. Leave anything unknown as NaN; it streams as "missing", never as a made-up zero. Record **both** `appliedVolts` (measured motor output voltage — the primary replay input; it already includes real battery sag, so replay drives it as-is without re-sagging) and `command` (mode + setpoint, for plots and command replay). `ControlMode` is `Disabled / DutyCycle / Voltage / TorqueCurrent / PositionVoltage / VelocityVoltage / MotionMagic / Other`.

### Vendor adapters (optional one-liners)

`bs::ctre::AddElevator/AddArm/AddFlywheel/AddRoller/AddDifferential/AddCoupling(rec, name, talon, options)` and the same set under `bs::rev::` for SparkMax/SparkFlex. Options: `gearing` (motor rotations per mechanism rotation), `drumRadiusM` (>0 for linear m, m/s output), `positionOffset`, `invertPosition`. If your Talon `SensorToMechanismRatio` or REV encoder conversion already reports mechanism units, leave `gearing` at 1.0.

- **CTRE** reads motor voltage, stator/supply current, position, velocity, and the applied control request mode + setpoint. Status signals are refreshed and snapshotted on the main thread in `Update()`; the sampled getter only copies the snapshot, so high-rate sampling never touches Phoenix off the main thread. At high rate CTRE channels therefore update at main-loop rate and repeat between refreshes.
- **REV** reads `GetAppliedOutput() * GetBusVoltage()`, output (stator) current, encoder position/velocity, and the closed-loop setpoint + control type, snapshotted the same way. REV controllers report no direct supply current, so `supplyA` streams NaN rather than an estimate.

## Lifecycle

| Call | Meaning |
| :--- | :--- |
| `Start(inst = GetDefault())` | Publishes the retained schema/state and starts streaming. Call once, after registration. |
| `Update()` | Call every `RobotPeriodic()`, in all modes. Samples (10 Hz while disabled, full rate while enabled), publishes frames, opens/finalizes recordings on Test-enable edges, services desktop requests, bumps the alive counter. |
| `EnableHighRate(period)` | Opt-in Notifier sampling, clamped to ≤200 Hz (period ≥5 ms); non-positive disables. See threading below. |
| `SetBufferSeconds(s)` | RAM ring buffer length (default 600 s; ~12 MB at 50 Hz for a typical robot, proportionally more at high rate). Resizing keeps the newest frames. |
| `SetStreamOnFms(on)` | Default `false`. See FMS below. |
| `SetTestLabel(label)` | Label for the next recording, or rename the running one. Default auto-names `test_001`, `test_002`, … per boot. Renameable again in the configurator. |
| `SetActive({names})` | Which mechanisms get fitted (default all). Unknown names are warned about and ignored. |
| `MarkEvent(text)` | Optional timeline marker on the running (or next) recording. |

One Test-mode enable = one recording: the rising edge opens it, disabling finalizes a SHA-256-verified bundle (schema + all frames) that the desktop downloads as a safety net after back-filling any live gaps. If a recording outlasts the ring buffer, the bundle is marked `truncated` with the seq range it actually contains.

### Threading

Default sampling runs your getters in `Update()` on the main thread at 50 Hz. `EnableHighRate()` runs them on a Notifier thread instead: **getters must then be thread-safe and non-blocking.** The CTRE/REV adapters satisfy this by main-thread caching; hand-written lambdas that touch robot state must be made thread-safe by you or stay at 50 Hz. Frames are still published in batches from `Update()`, and every frame timestamp is the FPGA **sample** time (when the getters ran), never publish/arrival time.

### FMS / event bandwidth

While FMS is connected the recorder publishes state only (schema + `State` at ~2 Hz, no frames) unless robot code explicitly calls `SetStreamOnFms(true)` — recording a match at an event requires that deliberate opt-in. Frames still enter the ring buffer either way. Backfill/bundle transfers never run while FMS-enabled, and all requests are ignored while FMS-enabled.

## Protocol `/BananaSim` v3

| Topic | Type | Dir | Content |
| :--- | :--- | :--- | :--- |
| `/BananaSim/ProtocolVersion` | string, retained | R→D | `"3.0.0"` |
| `/BananaSim/Schema` | string JSON, retained | R→D | `{robotName, bootId, schemaHash, frameLayoutVersion, channelCount, mechanisms:[{name, kind, channels:[{key, unit, index}]}], poseSource:{type, channels}, limelights:[{name, table, channels}], channels:[flat index/key/unit/mechanism]}` |
| `/BananaSim/Frames` | raw, `sendAll`, pollStorage 1024 | R→D | 1..N frames per message (N > 1 in high-rate mode) |
| `/BananaSim/State` | string JSON, retained, on change + ~2 Hz | R→D | `{aliveCounter, mode, enabled, fms:{connected,event,matchType,matchNum,alliance}, streamOnFms, highRate, recording:{state: IDLE/RECORDING/READY, id, label, active[], firstSeq, lastSeq, bundleAvailable, bundleAcked, events[]}, bufferFirstSeq, nextSeq, softLimitFlags[], softLimitLatched[]}` |
| `/BananaSim/Request` | string JSON, `sendAll` | D→R | `{reqId, type: "BACKFILL" with ranges:[{fromSeq,toSeq}] (or single fromSeq/toSeq) / "REQUEST_BUNDLE" / "BUNDLE_ACK" with optional sha256, recordingId}` |
| `/BananaSim/Backfill` | raw, `sendAll` | R→D | Frames, same encoding as `Frames` |
| `/BananaSim/Transfer/Meta`, `/Transfer/Chunk` | string retained / raw `sendAll` | R→D | Final bundle metadata (incl. SHA-256, frame counts, `truncated`) + 16 KiB chunks |

Frame encoding (little-endian, 28-byte header + f32 values): `u16 magic 0xBA5E | u8 layoutVer (=1) | u8 flags (enabled, test, auto, teleop, fms, highRate) | u32 schemaHash | u32 seq (wraps; compare within a recording) | u32 recordingId (0 = not in a Test recording; high 16 bits from the random per-`Start()` boot id, low 16 a per-boot counter) | f64 fpgaTimeS (sample time) | f32 matchTimeS (NaN when no match) | f32 values[channelCount] (NaN = missing; order defined by Schema)`. Every `MechSample` expands to 7 channels: `appliedV, cmdMode, cmdDemand, pos, vel, statorA, supplyA`. Channel order is mechanisms in registration order, then pose, then Limelights; the schema's per-channel `index` is authoritative.

Bundle payload: `"BSB1" | u32 schemaJsonLen | schema JSON | u32 metaJsonLen | meta JSON | concatenated encoded frames`. Each chunk message is the established 16-byte chunk frame `u32 bundleSeq (= recordingId) | u32 chunkIndex | u32 numChunks | u32 payloadBytes | payload (≤16384 B)`, and `Transfer/Meta` carries the SHA-256 of the whole payload.

Request rules: only the most recent recording is honored (a live `RECORDING` or the finalized `READY` one); backfill is capped at 2000 frames per request and one honored backfill per 100 ms, bundle resends one per second; requests are ignored while FMS-enabled. A `BUNDLE_ACK` whose `sha256` does not match the sent bundle does not ack it.

Limelight channels per registered table: `tv, tx, ty, ta, tid, cl, tl`, `botpose.x/y/z/roll/pitch/yaw/latencyMs/tagCount/tagSpan/avgTagDist/avgTagArea` (from `botpose_wpiblue`, falling back to `botpose`; rotation in degrees as Limelight reports it), and MT1 `stddev.x/y/z/roll/pitch/yaw`. With no target (`tv < 0.5`) everything except `tv/cl/tl` streams NaN, never stale zeros. Botpose capture time is frame sample time minus `botpose.latencyMs`.

## Versions

WPILib / Phoenix 6 / REVLib **2026 only** in Phase 1; anything older is a compile error from `BananaSimRecorderVersion.h`. The 2027 alphas are Phase 1.5: the version switches, source markers, and tracker ([2027AlphaCompatibility.md](2027AlphaCompatibility.md)) land now so the seams exist, but no alpha API is chased until P1 works on a real robot.

## Pose reset (Block 8A)
Practice/Match teleport publishes `/BananaSim/PoseReset/{seq,x_m,y_m,heading_deg,timestamp_s}`
over NT4 when the NT4 bridge is connected; robot code may subscribe
to reset odometry. No helper file required.

## Limelight Vision NT4 & Web UI (Block 11)
`FRCBananaSim` connects as an **NT4 Client by default** (`127.0.0.1:5810` to WPILib robot code's NT4 server, overrideable via `--nt4-host`, `--nt4-port`, or `--nt4-server`) and exposes every configured non-driver camera in `sidecar.cameras[]` under `/<ntTableName>/*` (such as `/limelight/*` and SystemCore USB streams `/limelightsc0/*`..`/limelightsc3/*`):

- **100% Pixel-Based Vision Pipeline:** GPU simulation renders each camera via OpenGL 3.3 PBR (with distortion, exposure, motion blur, sensor noise, bloom, and rolling shutter) and transfers frames through non-stalling async double-buffered `GL_PIXEL_PACK_BUFFER` (PBO) readback **even when the preview window is closed**. Results are solved strictly from rendered pixels:
  - **`apriltag`**: `AprilRobotics/apriltag` C detector + distortion-aware C++ `solvePnP` (`IPPE-Square` single-tag ambiguity, multi-tag Levenberg-Marquardt PnP, gyro-assisted MegaTag2).
  - **`color`**: Pixel-space HSV thresholding + 3x3 erosion/dilation morphology + 8-connected contour extraction + aspect/fullness filtering.
  - **`detector` / `classifier`**: ONNX Runtime C++ CPU inference (`.onnx` + `labels.txt`), with pure-pixel HSV + circularity fallback when no `.onnx` is attached.
  - *(Headless no-GL note: `FRCBananaSimHeadless` has no OpenGL context; vision is disabled by default unless `--allow-analytical-vision-headless` is passed.)*
- **Latency Ring Buffer & Pipeline FPS Caps:** Each frame is stamped at physics shutter capture time and queued through a timestamped `LatencyRingBuffer` modeling `cl` (PBO readback + capture delay), `tl` (pipeline compute + `extraPipelineDelayMs` + SystemCore load penalty + deterministic jitter), `frameDropPct`, and hardware pipeline FPS caps (`effectiveFps = min(sensorFps, pipelineFps)`). Both `cl`/`tl` and `botpose[6]` (`t2d[2]`) reflect the actual simulated shutter-to-publish delay.
- **Published topics:** `tv`, `tx`, `ty`, `txnc`, `tync`, `ta`, `tid`, `t2d`, `tcornxy`, `rawfiducials`, `rawdetections`, `stddevs`, `botpose`, `botpose_wpiblue`, `botpose_wpired`, `botpose_orb`, `botpose_orb_wpiblue`, `botpose_orb_wpired`, `camerapose_robotspace`, `camerapose_targetspace`, `targetpose_cameraspace`, `targetpose_robotspace`, `botpose_targetspace`, `getpipe`, `getpipetype`, `tclass`, `hb`, `cl`, `tl`, `json`.
- **Subscribed robot controls:** `pipeline`, `ledMode`, `camMode`, `stream`, `snapshot`, `crop`, `camerapose_robotspace_set`, `robot_orientation_set`, `fiducial_id_filters_set`, `fiducial_downscale_set`, `imu_mode_set`.
- **Consuming MegaTag1 / MegaTag2 in Robot Code (Java example):**

  ```java
  // 1. Publish gyro heading each loop so MegaTag2 (botpose_orb_wpiblue) stays locked
  var llTable = NetworkTableInstance.getDefault().getTable("limelight");
  llTable.getEntry("robot_orientation_set").setDoubleArray(new double[] {
      gyroYawDeg, gyroYawRateDegPerSec, 0.0, 0.0, 0.0, 0.0
  });

  // 2. Consume botpose_orb_wpiblue (MT2) or botpose_wpiblue (MT1) with latency compensation & stddevs
  double[] pose = llTable.getEntry("botpose_orb_wpiblue").getDoubleArray(new double[0]);
  double[] stddevs = llTable.getEntry("stddevs").getDoubleArray(new double[12]);
  if (pose.length >= 11 && pose[7] >= 1.0) { // pose[7] == tagCount
      double cl = llTable.getEntry("cl").getDouble(0.0);
      double tl = llTable.getEntry("tl").getDouble(0.0);
      double captureTimestampS = Timer.getFPGATimestamp() - (cl + tl) / 1000.0;
      // Equivalent: Timer.getFPGATimestamp() - pose[6] / 1000.0 (pose[6] == total latency ms)

      Pose2d visionPose = new Pose2d(pose[0], pose[1], Rotation2d.fromDegrees(pose[5]));
      // stddevs layout: [0..5] = MT1 (x,y,z,r,p,yaw), [6..11] = MT2 (x,y,z,r,p,yaw)
      poseEstimator.addVisionMeasurement(
          visionPose,
          captureTimestampS,
          VecBuilder.fill(stddevs[6], stddevs[7], Units.degreesToRadians(stddevs[11])));
  }
  ```

  *(For MegaTag1 `botpose_wpiblue`, use `stddevs[0]`, `stddevs[1]`, and `Units.degreesToRadians(stddevs[5])`.)*
- **Embedded Web UI, MJPEG & REST (`+10*i` per camera):** Camera `i` serves the Limelight Web Dashboard at `http://127.0.0.1:<5801+10*i>`, MJPEG stream at `http://127.0.0.1:<5800+10*i>/stream.mjpg`, and REST JSON (`/results`, `/status`, `/config`, `/reset`) at `http://127.0.0.1:<5807+10*i>` (disable with `--no-vision-web`). Live Web UI or simulator tuning saves to `FRCBananaSim/Resources/Config/limelight_profiles.json` without ever modifying `sidecar.json`, `manifest.json`, or `calibrated.json`.
- Full setup (sidecar `cameras[]` fields, pipelines, ports, tuning): [LimelightGuide.md](LimelightGuide.md).

## Limelight calibration data

Register each camera with `AddLimelight("limelight-front")`: its presence in the schema is what enables the configurator's Vision pages, and its botpose/report channels stream with every frame for camera calibration. (The old C++ `limelight_report` test went away with `RobotCalibration`; the Java template still registers it until Phase 4.)
