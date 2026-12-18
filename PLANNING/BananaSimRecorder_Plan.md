# BananaSimRecorder: Robot-Driven Calibration, Live Dual-View, Field Rendering & MatchRecorder

## Goal

Replace today's desktop-driven calibration flow (`BananaCalibrationAgent` + copy-and-edit `RobotCalibration`, about 25-field `CalibrationActionSpec` per test, 4 lambdas, remote Arm/Run/heartbeat over `/BananaCal` v2) with a **robot-driven recorder**:

- You register every mechanism **once** in a `BananaSimRecorder`, call `recorder.Update()` in `RobotPeriodic()`, and write tests as plain code in `TestPeriodic()`. Each Test-mode enable becomes one labeled recording that streams live to the **CalibrationConfigurator**.
- The configurator becomes a **passive listener**. It shows the real robot moving live, runs the same data through the sim live on the right side (plant model **or** full Jolt physics, switchable), and renders the **field**.
- A new **MatchRecorder** desktop app uses the same recorder stream to record matches and drive practice (not calibration), with a live 3D field view, plots, and playback.

### Decisions locked in during the interview

| # | Topic | Decision |
|---|---|---|
| Q1 | Control | Fully robot-driven. The configurator only listens, labels and fits. No Arm/Run/Preflight/heartbeat. Safety is the robot code's job. |
| Q2 | Test boundaries | 1 Test-mode enable = 1 recording. Optional `SetTestLabel()` in `TestInit`, else auto-named `test_NNN`. Renameable in the configurator. |
| Q3 | Mechanism data | Typed `Add<Kind>(sidecarName, lambda)` registration in a vendor-agnostic core, plus optional `BananaSimRecorderCTRE.h` / `BananaSimRecorderREV.h` one-liner adapters. |
| Q4 | Enable some/all | Everything registered is always streamed. `SetActive({...})` (default all) marks what gets **fitted**. The fitter is chosen from the mechanism's **sidecar role**, not a test-type enum. |
| Q5 | Transport | Binary frames with sequence numbers (`sendAll`), a schema published once, a robot RAM ring buffer, and desktop back-fill of gaps. **Plus** a SHA-verified final bundle at the end of every Test recording as a safety net. |
| Q6 | Rate | 50 Hz in `Update()` by default. Opt-in `EnableHighRate(5_ms)` Notifier up to 200 Hz. |
| Q7 | Legacy | Clean break: `/BananaCal` v2 and the old agent are removed, and the new protocol is `/BananaSim` v3. Old `calibration_runs/` are converted on load. C++ first, Java later. |
| Q8 | Live sim | **Both** a streaming plant-model replay (same model as the fitter) and a live Jolt `SimulatedRobotSession`, switchable with a toggle. |
| Q9 | Rendering | Extract the main sim's PBR `Renderer` into a shared static lib `FRCBananaRender` with an offscreen viewport mode. `DualViewport3D` is retired. |
| Q10 | Pose | Priority: `SetPoseSource()` → Limelight botpose (if a Limelight is registered) → swerve odometry → configurable spawn pose. Field pack dropdown, remembered per robot folder. |
| Q11 | MatchRecorder format | Our own JSON + CSV recording format, the **same** one used for calibration recordings, so a match can later be fed to the calibrator. |
| Q12 | MatchRecorder gating | Records **only** while the desktop Record button is on **and** the robot's `recorder.Update()` is actively running. If either is false, nothing is recorded. |
| Q13 | Phasing | P1 recorder + protocol + configurator ingestion (2026 APIs only). P1.5 2027 alpha support. P2 render lib + field + live dual view. P3 MatchRecorder. P4 Java + legacy polish. |
| Q14 | App name | `MatchRecorder` |
| Q15 | Replay input | Record **both** measured applied voltage and command (mode + setpoint). The configurator picks per fit. |

---

## User Review Required

> [!WARNING]
> **Breaking change for robot code (Phase 1).** `BananaCalibrationAgent.h`, `RobotCalibration.h/.cpp` and the `/BananaCal` v2 protocol are deleted. Robot projects must switch to `BananaSimRecorder`. The **Java** agent stays on v2 until Phase 4, so between Phase 1 and Phase 4 a Java robot **cannot** talk to the new configurator.

> [!CAUTION]
> **All desktop-enforced safety goes away**: preflight checks, heartbeat watchdog, FMS lockout, arg bounds and position-limit auto-stop. The recorder never commands motors, so it cannot stop them. Your `TestPeriodic()` code owns soft limits and stop conditions. The recorder will still *flag* limit breaches you declare (`SetSoftLimits`) in the recording and UI, but it will not act on them.

> [!IMPORTANT]
> **Build-system refactor in Phase 2.** Producing `FRCBananaRender` means first turning `SIM_RUNTIME_SOURCES` (ECS/physics/systems) into a static lib `FRCBananaRuntime`. Today those sources are compiled directly into several exes. `FRCBananaSim`, `Playground`, `FRCBananaSimHeadless`, `CalibrationConfigurator` and the `FRCBananaEngine` DLL all change how they link. The `FRCBananaEngine` DLL uses `WINDOWS_EXPORT_ALL_SYMBOLS`, which only exports symbols from object files actually pulled in, so it may need `/WHOLEARCHIVE` on the new libs.

> [!NOTE]
> Per project rules, I will **not** create or edit any `sidecar.json`, `manifest.json` or `calibrated.json`. Tests build `RobotSidecar`/`RobotManifest` structs in memory or read existing fixtures read-only. At runtime, only *your* explicit "Accept & Save" click in the configurator writes `calibrated.json`, which is unchanged from today.

## Resolved Follow-ups

| Topic | Decision |
|---|---|
| WPILib / vendor support | **2026 and 2027 seasons only.** WPILib 2026 + Phoenix 6 2026 + REVLib 2026, **plus the 2027 alpha** (WPILib 2027 alpha, matching vendor alphas). Nothing older. |
| MatchRecorder gaps | Any gap **> 1.0 s** (Record off, `Update()` not running, or the robot unreachable) **ends the current recording**; the next live frame starts a **new** recording. Gaps ≤ 1 s stay in the same file as a back-filled or `dropped` span. |
| Disabled streaming | 10 Hz while disabled, full rate while enabled. |
| Ring buffer | 10 min at 50 Hz (about 12 MB), configurable via `SetBufferSeconds()`. |
| Clock discipline | Every frame timestamp is the **sample** time (FPGA clock at the moment the getters ran), never publish/arrival time. The desktop estimates robot↔desktop clock offset from `State` round-trips and stores it in the recording; all alignment (pose, botpose, mechanism frames) is done in robot FPGA time. Botpose/pose samples carry their own capture timestamps and are interpolated to frame time, never snapped to arrival time. |
| High-rate threading | `EnableHighRate` runs getters on the Notifier thread. Contract: getters must be thread-safe and non-blocking. CTRE/REV adapters satisfy this by caching status signals refreshed on the main thread; hand-written lambdas that touch robot state must either be made thread-safe by the user or stay at 50 Hz. The recorder documents this at `EnableHighRate` and in the README example. |
| Applied-voltage replay vs battery model | Recorded applied voltage already includes real battery sag from every mechanism that was running. Replaying it through the fitter's battery model would sag it twice. Rule: `AppliedVoltage` replay drives the mechanism with the recorded voltage **as-is** and the battery model does not re-sag that mechanism; the battery model still applies to `Command` replay and to mechanisms without a recorded voltage channel. The fit report states which rule was used. |
| FMS / event bandwidth | Streaming is not unconditional at an event. When FMS is connected, the recorder drops to state-only (schema + `State` at 2 Hz, no frames) unless the robot code explicitly calls `SetStreamOnFms(true)`. MatchRecorder recording at an event therefore requires that opt-in, made deliberately in robot code. Backfill/bundle transfers never run while FMS-enabled. |
| Request topic trust | `/BananaSim/Request` is unauthenticated, like all of NT. The robot only honors BACKFILL/BUNDLE requests for the most recent recording, rate-limits them, and ignores all requests while FMS-enabled. Nothing in the protocol can command motors, so worst case is bandwidth, which the FMS rule above bounds. |
| Fit data-quality gates | Auto-fit never fits garbage silently. Per mechanism, before fitting: excitation check (position/velocity/command actually spanned a usable range), saturation check (fraction of samples at current/voltage limits), and gap check (dropped spans inside the active window). Failing a gate flags the recording in the UI with the reason and excludes it from auto-fit; the user can override per recording. `SetActive` default-all is for streaming/fit candidacy, not a promise everything gets fitted. |
| Crash / stale-state edges | If robot code dies mid-test (aliveCounter stalls > 2 s during RECORDING), the desktop finalizes the recording from live frames, marks it `bundleVerified = false` and `finalizedBy = "desktop-timeout"`, and still offers fit. Schema is keyed by `schemaHash` + robot boot id (random per `Start()`); a retained schema from a previous boot/code version never matches new frames. `recordingId` includes the boot id so ids cannot collide across reboots; `seq` is u32 and wraps are handled by comparing within a recording, never across. |
| 2027 alpha scope | Alpha support is its own phase (P1.5), not part of P1. P1 ships WPILib/Phoenix/REVLib **2026 only**; the version header, markers, and tracker land in P1 so the seams exist, but no alpha API is chased until P1 works on a real robot. |

> [!IMPORTANT]
> **2027 alpha tracking.** Every place that depends on an API that differs between 2026 and the 2027 alpha (or might still change before the 2027 release) gets:
> 1. A compile-time switch in one place: `BananaSimRecorderVersion.h` detects the season (WPILib version macros / `__has_include` probes) and defines `BANANASIM_WPILIB_2027_ALPHA`, plus vendor equivalents (`BANANASIM_PHOENIX_2027_ALPHA`, `BANANASIM_REVLIB_2027_ALPHA`).
> 2. A searchable marker comment on every alpha-dependent line or block: `// BANANASIM-2027-ALPHA: <what to recheck on the official release>`.
> 3. An entry in a central tracker, [NEW] `Docs/2027AlphaCompatibility.md`, mirrored in `FRCBananaSim/Resources/RobotIntegration/2027_ALPHA_NOTES.md`. It lists every marker (file, symbol, alpha version tested, what to verify), the exact alpha versions tested, and an "official release update checklist".
>
> When 2027 ships: grep `BANANASIM-2027-ALPHA`, fix each spot, then update the tracker.
>
> Expected touch points: the robot-loop/mode API (`frc::DriverStation`, `RobotBase` mode checks), units/geometry headers (`frc::Pose2d/3d`, `ChassisSpeeds`), `frc::Notifier`, `frc::RobotController` battery APIs, ntcore `RawPublisher`/`PubSubOptions` signatures, Phoenix 6 status-signal and control-request accessors, REVLib `SparkBase` getters, plus the desktop-side vendored `External/ntcore` NT4 wire compatibility with 2027 robots.

---

## Architecture

```mermaid
flowchart LR
  subgraph Robot["Robot code (roboRIO or desktop sim)"]
    RC["Robot.cpp: TestPeriodic test code"]
    REC["BananaSimRecorder: Update() in RobotPeriodic"]
    RING["RAM ring buffer (seq-indexed frames)"]
    RC -. "SetTestLabel / SetActive" .-> REC
    REC --> RING
  end
  subgraph NT["NT4 /BananaSim v3"]
    SCH["Schema (retained JSON)"]
    FR["Frames (raw, sendAll)"]
    ST["State (retained JSON)"]
    REQ["Request (desktop to robot)"]
    BF["Backfill / Transfer chunks"]
  end
  REC --> SCH & FR & ST
  RING --> BF
  subgraph Shared["Shared desktop libs"]
    SC["BananaSimStreamClient (FRCBananaNT4)"]
    RS["RecordingStore v3 JSON+CSV (FRCBananaPlant)"]
    RENDER["FRCBananaRender: offscreen PBR viewports, field, robot puppet"]
    STREAM["Streaming replay (plant model)"]
  end
  SCH & FR & ST & BF --> SC
  SC --> REQ
  subgraph CC["CalibrationConfigurator"]
    LIVE["Live real view (left)"]
    SIMV["Live sim view (right): Model or Jolt toggle"]
    FIT["Per-mechanism auto-fit by sidecar role"]
  end
  subgraph MR["MatchRecorder"]
    MLIVE["Live field view + plots"]
    MREC["Record (button AND Update alive)"]
    PLAY["Playback scrubber"]
  end
  SC --> CC & MR
  RS --> CC & MR
  RENDER --> CC & MR
  STREAM --> SIMV
```

### Lifecycle of one calibration test

```mermaid
sequenceDiagram
  participant DS as Driver Station
  participant R as Robot (BananaSimRecorder)
  participant C as CalibrationConfigurator
  DS->>R: Enable in Test mode
  R->>R: TestInit: SetTestLabel("elevator_up_sweep"), SetActive({"Elevator"})
  R-->>C: State: RECORDING id=0x5A31 label active=[Elevator]
  loop every Update() (50 Hz, or batched 200 Hz)
    R-->>C: Frames (seq n..n+k)
    C->>C: decode, live real view, streaming sim step, live plots
  end
  DS->>R: Disable
  R->>R: finalize bundle (schema + all frames, SHA-256)
  R-->>C: State: READY firstSeq/lastSeq, bundleAvailable
  C->>R: Request BACKFILL [gaps]
  R-->>C: Backfill frames
  C->>R: Request BUNDLE
  R-->>C: Transfer Meta + Chunks
  C->>C: verify SHA and compare to live copy (bundle wins on mismatch)
  C->>R: BUNDLE_ACK
  C->>C: save recording v3, auto-fit active mechanisms
```

---

## Proposed Changes

# Phase 1: Recorder, protocol v3, configurator ingestion

### Robot integration (drop-in source, `FRCBananaSim/Resources/RobotIntegration/`)

#### [NEW] BananaSimRecorder.h
Header-only, namespace `FRCBananaSim::RobotIntegration` (alias `bs`). Depends only on WPILib (`ntcore`, `frc/Timer`, `frc/DriverStation`, `frc/RobotController`, `frc/Notifier`, `frc/geometry`). It carries over the zero-dependency JSON writer and SHA-256 already in `BananaCalibrationAgent.h`.

```cpp
namespace FRCBananaSim::RobotIntegration {

enum class ControlMode : uint8_t { Disabled, DutyCycle, Voltage, TorqueCurrent,
                                   PositionVoltage, VelocityVoltage, MotionMagic, Other };

struct MotorCommand { ControlMode mode = ControlMode::Disabled; double demand = 0.0; };

// All values SI at the mechanism output: m, m/s (linear) or rad, rad/s (rotary).
// Leave anything unknown as NaN; it's streamed as "missing".
struct MechSample {
    double appliedVolts   = NAN;  // measured motor output voltage (primary replay input)
    MotorCommand command{};       // what you asked for (setpoint/mode), for plots and open-loop replay
    double position       = NAN;
    double velocity       = NAN;
    double statorCurrentA = NAN;
    double supplyCurrentA = NAN;
};

struct SwerveModuleSample { MechSample steer; MechSample drive; };   // steer rad, drive wheel rad
struct SwerveSample {
    std::array<SwerveModuleSample, 4> modules;   // FL, FR, BL, BR
    frc::ChassisSpeeds measuredSpeeds{};          // robot-relative
    double gyroYawRad = NAN;
};

class BananaSimRecorder {
public:
    explicit BananaSimRecorder(std::string robotName = "FRCRobot");

    // ---- registration (call once, e.g. in Robot()) ----
    void AddBattery(std::function<double()> totalCurrentA = nullptr); // vbat from RobotController
    void AddSwerve  (std::string name, std::function<SwerveSample()> fn);
    void AddElevator(std::string name, std::function<MechSample()> fn);
    void AddArm     (std::string name, std::function<MechSample()> fn); // arm/hood/wrist/turret/four_bar
    void AddFlywheel(std::string name, std::function<MechSample()> fn);
    void AddRoller  (std::string name, std::function<MechSample()> fn); // intake/roller
    void AddDifferential(std::string name, std::function<std::array<MechSample,2>()> fn);
    void AddCoupling    (std::string name, std::function<std::array<MechSample,2>()> fn);
    void AddLimelight   (std::string ntTableName);   // botpose + report for camera calibration
    void SetPoseSource(std::function<frc::Pose2d()> fn);
    void SetPoseSource(std::function<frc::Pose3d()> fn);
    void SetSoftLimits(std::string name, double minPos, double maxPos); // flagged, never enforced

    // ---- lifecycle ----
    void Start(nt::NetworkTableInstance inst = nt::NetworkTableInstance::GetDefault());
    void Update();                          // call every RobotPeriodic()
    void EnableHighRate(units::second_t period); // optional Notifier sampling (<= 200 Hz); getters run on the Notifier thread and must be thread-safe
    void SetBufferSeconds(double s);        // ring buffer length (default 600)
    void SetStreamOnFms(bool on);           // default false: state-only while FMS connected

    // ---- per-test metadata (call in TestInit) ----
    void SetTestLabel(std::string label);
    void SetActive(std::initializer_list<std::string> names); // default = all registered
    void MarkEvent(std::string text);       // optional timeline marker ("hit top")
};
} // namespace
```

What `Update()` does:
1. Samples every registered getter (or drains samples from the high-rate Notifier), stamping each frame with the FPGA **sample** time. While FMS is connected and `SetStreamOnFms` was not enabled, it publishes state only and skips frame streaming (frames still enter the ring buffer).
2. Builds a frame and pushes it into the ring buffer.
3. Publishes batched frames.
4. Handles Test-enable edges: rising edge opens recording `id`, falling edge finalizes the bundle.
5. Services desktop `Request`s.
6. Bumps the `aliveCounter`.

Registering after `Start()` is rejected with a DS warning, because the schema hash must stay stable.

#### [NEW] BananaSimRecorderVersion.h
The season detection described in Resolved Follow-ups. It `#error`s on WPILib older than 2026 and holds all of the 2026 vs 2027-alpha switches in one place.

#### [NEW] BananaSimRecorderCTRE.h / BananaSimRecorderREV.h
These target Phoenix 6 2026 and REVLib 2026 plus the 2027 alphas. Every alpha-sensitive accessor is marked `// BANANASIM-2027-ALPHA:`.
Optional one-liners, e.g. `bs::ctre::AddElevator(rec, "Elevator", talon, {.gearing = 9.0, .drumRadiusM = 0.0254})`. These read `GetMotorVoltage`, `GetStatorCurrent`, `GetSupplyCurrent`, position and velocity, plus the applied control request mode and setpoint. CTRE status signals are cached and refreshed thread-safely for high-rate mode. The REV adapter uses `GetAppliedOutput() * GetBusVoltage()`.

#### [NEW] Example usage (lives in the README, shown here)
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

#### [DELETE] BananaCalibrationAgent.h, RobotCalibration.h, RobotCalibration.cpp
The Java files `BananaCalibrationAgent.java` and `RobotCalibration.java` stay until Phase 4.

---

### Protocol `/BananaSim` v3

| Topic | Type | Dir | Content |
|---|---|---|---|
| `/BananaSim/ProtocolVersion` | string, retained | R→D | `"3.0.0"` |
| `/BananaSim/Schema` | string JSON, retained | R→D | `{robotName, schemaHash, mechanisms:[{name, kind, channels:[{key, unit}]}], poseSource, limelights[], frameLayoutVersion}` |
| `/BananaSim/Frames` | raw, `sendAll`, pollStorage 1024 | R→D | 1..N frames per message (N > 1 in high-rate mode) |
| `/BananaSim/State` | string JSON, retained, on change + 2 Hz | R→D | `{aliveCounter, mode, enabled, fms{event,matchType,matchNum,alliance}, recording{state: IDLE/RECORDING/READY, id, label, active[], firstSeq, lastSeq, bundleAvailable, bundleAcked}, bufferFirstSeq, softLimitFlags[]}` |
| `/BananaSim/Request` | string JSON, `sendAll` | D→R | `{reqId, type: BACKFILL{fromSeq,toSeq}[] / REQUEST_BUNDLE / BUNDLE_ACK, recordingId}` |
| `/BananaSim/Backfill` | raw, `sendAll` | R→D | frames, same encoding as `Frames` |
| `/BananaSim/Transfer/Meta`, `/Transfer/Chunk` | string / raw | R→D | Final bundle. Reuses the existing 16 KiB `ChunkFrame` + `ChunkReassembler` + SHA-256 logic. |

**Frame encoding (little-endian):**
```
u16 magic 0xBA5E | u8 layoutVer | u8 flags(enabled,test,auto,teleop,fms,highRate)
u32 schemaHash   | u32 seq      | u32 recordingId (0 = not in a Test recording)
f64 fpgaTimeS    | f32 matchTimeS
f32 values[schema.channelCount]   // NaN = missing; order defined by Schema
```
Typical frame: 4 swerve modules × 2 motors × 7 channels + pose + battery + 4 mechanisms ≈ 110 floats ≈ 470 B. That's about 23 KB/s at 50 Hz, well under FRC bandwidth limits.

Every `MechSample` expands to 7 channels: `appliedV, cmdMode, cmdDemand, pos, vel, statorA, supplyA`.

---

### Desktop shared libraries

#### [NEW] `FRCBananaSim/Source/Recording/RecordingTypes.h`, `RecordingStore.{h,cpp}` (in FRCBananaPlant)
The v3 recording model shared by the configurator and MatchRecorder:
```cpp
struct RecordingSchema { std::string robotName; uint32_t hash; std::vector<MechanismChannels> mechanisms; ... };
struct Recording {
    RecordingSchema schema;
    std::string label, source /*"calibration"|"match"*/, robotDir, fieldPack, recordedAtUtc;
    std::vector<std::string> active;
    std::vector<Frame> frames;                 // decoded, seq-ordered
    std::vector<GapSpan> gaps;                 // unrecoverable or "paused"
    std::vector<EventMarker> events;
    bool bundleVerified = false;
};
```
On disk: `<dir>/recording.json` (meta, schema, gaps, events) plus `frames.csv` (wide table: `t, seq, mode, <channel keys…>`). Writes are atomic (write temp, then rename).

#### [NEW] `FRCBananaSim/Source/Recording/RecordingAdapters.{h,cpp}`
Projects a v3 `Recording` onto the **existing** `CalibrationLogBundle`, so `StagedCalibrator` and `ReplayRunner` need no changes in Phase 1:
```cpp
enum class ReplayInputPolicy { Auto, AppliedVoltage, Command };
CalibrationLogBundle ToLegacyBundle(const Recording&, const std::string& mechanismName,
                                    const RobotSidecar&, ReplayInputPolicy policy,
                                    std::string* outWarning);
```
- `AppliedVoltage` → `mechCmd = {MotorControlMode::Voltage, appliedV}`, driven as-is: the recorded voltage already contains real battery sag, so the fitter's battery model must not sag it a second time. (Clamping to bus voltage still applies as a sanity bound.) `Command` replay keeps the battery model, since a setpoint has no sag baked in.
- `Command` → passes mode + demand through. If the mode is closed-loop (`Position/VelocityVoltage`, `MotionMagic`), the replay would produce 0 V, so this returns a warning.
- `Auto` (default per fit) → `AppliedVoltage` when that channel exists and isn't all NaN, or when the command mode is closed-loop. Otherwise `Command`.
- `testType` is derived from the sidecar `role`: elevator → `Elevator`, arm/hood/wrist/turret/four_bar → `Arm`, flywheel/shooter → `Flywheel`, intake/roller → `Intake`, differential, coupling, swerve. For swerve, the sub-type (`SteerScrub` / `DriveCoast` / `FullSwerve`) is inferred from which channels carry commands and can be overridden in the UI.

#### [NEW] `FRCBananaSim/Source/Recording/LegacyRunConverter.{h,cpp}`
Loads v2 `calibration_runs/**/*.json` bundles and converts them to v3 `Recording`s in memory. Originals stay untouched, and the user can opt into saving the converted copy.

#### [NEW] `FRCBananaSim/Source/Calibration/BananaSimStreamClient.{h,cpp}` (in FRCBananaNT4)
Replaces `CalibrationNT4Client`. It handles connect by team/host, schema and state subscription, frame decoding (rejecting frames whose `schemaHash` doesn't match), seq gap tracking, `RequestBackfill`, `DownloadBundle` (reusing `ChunkReassembler` and the SHA verification), and an `IsRobotAlive()` check (`aliveCounter` advanced within 0.5 s). It exposes a thread-safe `DrainFrames()`, plus callbacks for `OnRecordingStarted/Finished`.

#### [DELETE] `NT4CalibrationBridge.{h,cpp}`, `RobotCalibrationSupervisor.*`, `CalibrationProtocol.h`
Delete only after their tests are ported. The `ChunkReassembler` and SHA helpers move to `Calibration/ChunkTransfer.{h,cpp}`.

---

### CalibrationConfigurator (Phase 1 UI keeps the existing `DualViewport3D`)

#### [MODIFY] CalibrationConfiguratorApp.{h,cpp}
- **Remove:** the Registered Tests dropdown, arg sliders, Preflight, Arm & Run, ABORT, the Download & Verify button, `SyncActionsFromRobot`, and the heartbeat.
- **Add, left panel:**
  - Connection card: team # or host, robot alive indicator, schema hash, mode/FMS.
  - **Mechanism check** list: each registered mechanism shows ✓ when it matches a sidecar mechanism with a compatible role, ⚠ when the name isn't in `sidecar.json`, and ⚠ on a role mismatch. These are reported only; nothing is written to the sidecar.
  - **Recordings** list: auto-created per Test enable. Each shows a live badge while running, label (editable), active set, frames, gaps, and verified ✓. Rename, delete-to-backup, and a multi-select "include in fit" checkbox.
- **Fitting:** "Run Joint Multi-Run Auto-Fit" now groups the selected recordings **by active mechanism name**. It dispatches by sidecar role to the existing `FitElevator / FitArm / FitFlywheel / FitDifferential / FitCoupled / FitSwerve* / FitBattery`, and shows a per-fit "Replay input: Auto / Applied V / Command" selector (Q15).
- **Auto-pipeline on test end:** back-fill, then bundle verify, then save to `<robotDir>/calibration_runs/<label>_<utc>/`, then optional auto-fit. If the robot dies mid-test, the desktop finalizes from live frames on alive-timeout instead (marked unverified, still fittable). Auto-fit applies the data-quality gates (excitation / saturation / gaps) per mechanism and flags exclusions with reasons instead of fitting everything in the active set.
- **Live plots:** per active mechanism (applied V vs command, position, velocity, current), fed from `DrainFrames()`.
- `--fit-headless` CLI accepts v3 recording folders as well as legacy bundles.

#### [MODIFY] CalibrationPlotPanels.{h,cpp}
Generalized from fixed swerve/mech traces to channel-keyed series, so any mechanism can be plotted.

#### [MODIFY] SimulatedRobotSession.{h,cpp}
No behavior change in P1. Embedded sim robot code that uses `BananaSimRecorder` streams over localhost NT exactly like a real robot.

#### [MODIFY] CalibrationMenuBuilder.cpp
Vision pages are enabled when the schema lists a Limelight, instead of the `limelight_report` action check.

---

# Phase 2: `FRCBananaRender`, field rendering, live dual view

### Build system

#### [MODIFY] CMakeLists.txt
1. `FRCBananaRuntime` (STATIC) built from `SIM_RUNTIME_SOURCES` (L425-457): ECS, physics, systems, bridges, `SimulationWorld`. `FRCBananaSimHeadless` and `CalibrationConfigurator` link it instead of compiling the sources.
2. `FRCBananaRender` (STATIC) built from the renderer entries of `ENGINE_SOURCES` (L248-260): `Camera`, `Input`, `AprilTagTextureAtlas`, `Renderer`, `ShaderLibrary`, `ShadowSystem`, `IblEnvironment`, `RenderSystem`, `DebugDraw`, plus the new `Renderer/Scene/*` below. Links `FRCBananaRuntime`, `FRCBananaPlant`, glad.
3. `ENGINE_SOURCES` shrinks to the app-level pieces. `FRCBananaSim`, `Playground` and the `FRCBananaEngine` DLL link both libs (with `/WHOLEARCHIVE` for the DLL if exports go missing).

### Renderer

#### [MODIFY] Renderer.{h,cpp}
- Split construction:
  - `Renderer(int w, int h, const char* title, bool hidden)` keeps today's behavior and owns the window and ImGui.
  - New `Renderer(ExternalContext)` assumes a current GL 3.3 context plus an existing ImGui/ImPlot context (today's creation happens at L1626-1742), so it skips `glfwCreateWindow` and context creation.
- Refactor `RenderSceneFrame` internals into `RenderSceneInternal(GLuint targetFbo, int w, int h, const Camera&)`. Today's backbuffer path calls it with FBO 0.
- New viewport API, following the existing `RenderSimCamera` / `GetCameraOutputTexture` pattern:
```cpp
uint32_t RenderViewport(const std::string& viewportId, const Camera& cam,
                        const RenderFrameSubmission& sub, int width, int height,
                        const ViewportOptions& opt = {}); // returns color texture for ImGui::Image
```
`ViewportOptions` covers the ghost tint/alpha for translucent overlay robots, grid on/off, and shadows on/off.

#### [NEW] Renderer/Scene/FieldVisualBuilder.{h,cpp}, RobotVisualBuilder.{h,cpp}
These move `BuildFieldVisuals` (`Main.cpp:594`) and `BuildAutoVisualsForRobot` (`Main.cpp:248`) into the library unchanged. `Main.cpp` and `PlaygroundScene::BuildAutoVisualsForRobot` (`PlaygroundScene.cpp:3649`) call the shared versions.

#### [NEW] Renderer/Scene/KinematicRobotPuppet.{h,cpp}
Builds the robot through `RobotAssembler::Assemble(..., jolt = nullptr)` plus `RobotVisualBuilder`. `Apply(const Frame&, const RecordingSchema&, const RobotSidecar&)` sets the chassis transform from the pose, sets each mechanism joint through `JointComponent::SetState`, sets swerve steer/wheel angles, then runs `JointKinematicsSystem::FixedUpdate(0)`, `RobotAssembler::UpdateNetTransforms` and `TransformPropagationSystem::RenderUpdate()`. It replaces `CalibrationPoseReconstructor` for display; the reconstructor stays for tests and headless use.

#### [NEW] Renderer/Scene/ViewportCameraController.{h,cpp}
An orbit/pan/zoom controller driven by ImGui input when the viewport is hovered. Presets: Follow Robot, Field Overview, Driver Station (blue/red).

### Streaming replay (sim side, "Model" mode)

#### [MODIFY] ReplayRunner.{h,cpp} → [NEW] ReplayStreams.{h,cpp}
Each `Replay*` loop (`ReplayRunner.cpp:275-292, 384-413, 541-557`) becomes a stateful stream:
```cpp
class MechanismReplayStream {   // Arm/Elevator/Flywheel/Differential/Coupled variants
public:
    void Reset(const PlantParams&, const Actuation::BatteryModel&, const CalibrationLogSample& seed);
    ReplayPredictedPoint Advance(const CalibrationLogSample& k, double dtToNextS); // 1 kHz ZOH substeps
    const PlantState& State() const;
};
class SwerveReplayStream { /* wraps SwerveDrivetrainModel + BatteryBus */ };
```
The batch `Replay*` functions are reimplemented as loops over the streams, so fitting and live view share one code path. A test checks the batch outputs are **bit-identical** before and after.

### Sim side, "Physics" mode (Jolt)

#### [MODIFY] SimulatedRobotSession.{h,cpp}
- Add `SetInputSource(InputSource::HalTransport | InputSource::ExternalFrames)` and `InjectFrame(const Frame&, const RecordingSchema&)`.
- In `ExternalFrames` mode, `PollTransports` is skipped. Per-controller voltages are mapped from mechanism channels through sidecar `controllers[]` (applied V, or command per the Q15 policy) and held ZOH across the 1 kHz substeps.
- Sim time is paced by frame timestamps. `ResetToPose(Pose2d)` runs at test start.
- `GetScene()` is exposed so `FRCBananaRender` can render the session's ECS scene directly.

### Configurator live dual view + field

#### [MODIFY] CalibrationConfiguratorApp.{h,cpp}
- The center area renders two `RenderViewport`s:
  - **Left (Real):** `KinematicRobotPuppet` driven by live (or scrubbed) frames.
  - **Right (Sim):** a toolbar toggle chooses **Model** (stream replay predicted states → second puppet) or **Physics** (Jolt session scene). There's an optional translucent ghost of the real robot.
- Both scenes share field visuals; GLBs are cached once in `glbCache`.
- Live during the test, then the same views become the scrubbable comparison after the test.
- A **field pack dropdown** (from `FieldLoader::DiscoverFieldPack`) is remembered per robot folder in `configurator_settings.json` (never in the sidecar).
- Pose resolution (Q10): `poseSource` channel, then Limelight botpose, then integrated swerve odometry, then spawn pose (set in the UI). Each available source can be drawn as a faint overlay to compare them.
- Draft parameter edits immediately re-seed the Model stream, so you can watch the sim change live.

#### [DELETE] DualViewport3D.{h,cpp}

---

# Phase 3: MatchRecorder

#### [NEW] FRCBananaSim/Source/Tools/MatchRecorder/
`MatchRecorderMain.cpp`, `MatchRecorderApp.{h,cpp}`, `MatchPlotPanel.{h,cpp}`, `README.md`

- Owns its GLFW window + ImGui. Uses `Renderer(ExternalContext)`, `KinematicRobotPuppet` and `FieldVisualBuilder`.
- **Connect:** team # or host, then `BananaSimStreamClient`. The robot folder (manifest/sidecar for visuals) and field pack are chosen in the UI and remembered.
- **Live view:** 3D field + robot puppet, pose trail, camera presets. Status bar shows DS mode, enabled, FMS match info, match time and battery. Channel-picker plots (ImPlot, rolling window). Mechanism readout table.
- **Record gating (Q12):** `isRecording = recordButtonOn && client.IsRobotAlive()`. Frames are appended only while both are true.
- **Segmentation:** if no recordable frame arrives for **> 1.0 s** (button off, `Update()` stopped, or link lost), the current recording is finalized. The next recordable frame opens a new recording, with the same name and a `_partN` suffix. Shorter gaps are back-filled from the robot's rolling buffer, and anything unrecoverable is marked `dropped`.
- **Storage:** `<robotDir>/match_recordings/<event>_<match>_<utc>/` (or `practice_<utc>`), v3 JSON + CSV with `source = "match"`.
- **Playback:** open a recording to get a timeline scrubber, play/pause, speed, event markers, and the same 3D + plots.

#### [MODIFY] CMakeLists.txt
New `MatchRecorder` exe linking `FRCBananaRender`, `FRCBananaRuntime`, `FRCBananaNT4`, `FRCBananaPlant`, glfw, ImGui/ImPlot. Added to `package_release.py`.

---

# Phase 4: Java mirror and legacy cleanup

- **[NEW]** `BananaSimRecorder.java` (+ optional `BananaSimRecorderCTRE.java` / `REV.java`), with API parity and a shared golden-frame test vector.
- **[DELETE]** `BananaCalibrationAgent.java`, `RobotCalibration.java`.
- `LegacyRunConverter` polish: batch "convert all runs" with a report.

---

### Documentation (mirrored pairs updated together, per project rules)

| Primary | Mirror | Change |
|---|---|---|
| `Docs/RobotIntegration.md` | `FRCBananaSim/Resources/RobotIntegration/README.md` | Rewritten for `BananaSimRecorder` (P1), adapters, Java (P4) |
| `Docs/CalibrationConfiguratorGuide.md` | `FRCBananaSim/Source/Tools/CalibrationConfigurator/README.md` | New passive workflow (P1), dual view + field (P2) |
| `Docs/Configuration & Calibration Guide.md` §9 | — | `/BananaSim` v3 protocol reference |
| **[NEW]** `Docs/MatchRecorderGuide.md` | **[NEW]** `Source/Tools/MatchRecorder/README.md` | P3 |
| **[NEW]** `Docs/2027AlphaCompatibility.md` | **[NEW]** `Resources/RobotIntegration/2027_ALPHA_NOTES.md` | All phases: alpha marker tracker + release checklist |

---

## Verification Plan

### Automated tests (custom `Tests/Support/TestFramework.h`, registered in `Tests/MainTests.cpp` + CTest)

| Phase | New test (flag) | What it checks |
|---|---|---|
| P1 | `Tests/Recording/FrameCodecTest` (`--recording-frame-codec`) | Encode/decode round-trip, NaN handling, schema-hash rejection, batched high-rate messages |
| P1 | `Tests/Recording/RecorderLoopbackTest` (`--recorder-loopback`) | Header-only `BananaSimRecorder` + `BananaSimStreamClient` on an in-process NT4 server/client pair: Test-enable edge opens/closes a recording, label/active propagate, forced frame drops are back-filled, final bundle SHA matches the live copy |
| P1 | `Tests/Recording/RecordingStoreTest` (`--recording-store`) | JSON + CSV write/read round-trip, atomic write, gaps/events persisted |
| P1 | `Tests/Recording/RecordingAdaptersTest` (`--recording-adapters`) | Role → `LogTestType` mapping, Auto/AppliedV/Command policy, closed-loop warning, swerve sub-type inference (in-memory sidecar structs) |
| P1 | `Tests/Recording/LegacyRunConverterTest` (`--legacy-run-converter`) | v2 bundle → v3 → legacy projection gives identical fit inputs |
| P1 | Port `CalibrationMechanismTest` / `CalibrationSwerveTest` | Fits run from v3 recordings and match the previous results within tolerance |
| P2 | `Tests/Calibration/ReplayStreamEquivalenceTest` (`--replay-stream-equivalence`) | Batch `Replay*` output **bit-identical** before/after the stream refactor |
| P2 | `Tests/Renderer/OffscreenViewportTest` (`--offscreen-viewport`) | Hidden-window GL context: `RenderViewport` returns a non-empty texture; main-sim backbuffer path still renders |
| P2 | `Tests/Robot/KinematicPuppetTest` (`--kinematic-puppet`) | Joint states and pose from a frame produce the expected link world transforms (vs `CalibrationPoseReconstructor`) |
| P2 | `Tests/Robot/SimSessionExternalFramesTest` (`--sim-external-frames`) | Injected applied voltages move the Jolt mechanism in the expected direction and magnitude |
| P3 | `Tests/Recording/MatchRecordGatingTest` (`--match-record-gating`) | Records only when button ∧ alive; a gap > 1.0 s splits into a new recording; ≤ 1 s stays in the same file |
| P1 | `Tests/Recording/FitGateTest` (`--recording-fit-gates`) | Unexcited, saturated, and gapped recordings are flagged and excluded from auto-fit; a clean recording passes |
| P1 | `Tests/Recording/FmsGatingTest` (`--recording-fms-gating`) | FMS-connected state drops to state-only streaming, requests are ignored while FMS-enabled, and `SetStreamOnFms(true)` re-enables frames |
| P1 | `Tests/Recording/ClockAlignmentTest` (`--recording-clock`) | Pose/botpose samples interpolate to frame sample-time; arrival-time jitter does not move the aligned pose |
| All | `Tools/check_alpha_markers.py` (CTest) | Every `BANANASIM-2027-ALPHA` marker in the source is listed in `Docs/2027AlphaCompatibility.md`, and the tracker has no stale entries |

Commands:
```powershell
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```
(Equivalent to `run_tests.bat`.) Every phase must build **all** targets cleanly, including `FRCBananaSim`, `Playground`, the `FRCBananaEngine` DLL and `FRCBananaSimHeadless`, before it counts as done.

### Manual verification
1. **P1:** Desktop-sim robot project (HALSim + `halsim_bananasim`) with `BananaSimRecorder`. Enable Test with a ramp test on one mechanism and confirm:
   - live plots
   - auto-created labeled recording
   - verified ✓
   - auto-fit runs the right fitter
   - the mechanism check flags a deliberately misnamed mechanism

   Then repeat on the real robot over Wi-Fi.
2. **P2:** During a test, check:
   - the real robot moves live on the field (left)
   - Model ↔ Physics toggle on the right
   - the ghost overlay
   - draft parameter tweaks changing the sim live
   - field dropdown persistence
   - the main sim and Playground looking unchanged
3. **P3:** Drive practice with MatchRecorder:
   - nothing is recorded until Record is pressed
   - stopping robot code for more than 1 s (or toggling Record) starts a new `_partN` recording
   - a brief Wi-Fi blip under 1 s stays in one file
   - build the robot project against both WPILib 2026 and the 2027 alpha
   - playback scrubs correctly
   - the file loads in the configurator's recordings list
