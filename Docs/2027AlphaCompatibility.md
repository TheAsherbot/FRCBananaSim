# 2027 Alpha Compatibility Tracker

> **Other copy:** [FRCBananaSim/Resources/RobotIntegration/2027_ALPHA_NOTES.md](../FRCBananaSim/Resources/RobotIntegration/2027_ALPHA_NOTES.md) (keep both copies in sync; the marker table below must list every alpha marker in the recorder headers, exactly as written in the source).

BananaSimRecorder Phase 1 targets the **2026 season only**: WPILib 2026, Phoenix 6 2026, and REVLib 2026. Support for the 2027 alphas is Phase 1.5, after P1 works on a real robot. This tracker is the seam that makes that phase mechanical instead of archaeological:

1. `BananaSimRecorderVersion.h` is the one place season detection lives. It defines `BANANASIM_WPILIB_2027_ALPHA`, `BANANASIM_PHOENIX_2027_ALPHA`, and `BANANASIM_REVLIB_2027_ALPHA` (plus `BANANASIM_*_SEASON`), hard-errors on anything older than 2026, and honors project overrides (e.g. `-DBANANASIM_WPILIB_SEASON=2027`) until the real alpha version macros are wired in during P1.5.
2. Every line or block that depends on an API that differs between 2026 and the 2027 alpha (or might still change before the 2027 release) carries a searchable alpha marker comment in the source.
3. Every such marker is listed in the table below, verbatim. A checker script (planned with the rest of Phase 1) verifies the table and the source agree exactly: no unlisted markers, no stale rows.

## Alpha versions tested

| Component | 2026 baseline (P1) | 2027 alpha tested |
| :--- | :--- | :--- |
| WPILib (wpilibc / ntcore) | 2026 | none yet — P1.5 |
| CTRE Phoenix 6 | 2026 | none yet — P1.5 |
| REVLib | 2026 | none yet — P1.5 |
| Desktop vendored NT4 (`External/ntcore`) wire compatibility with 2027 robots | 2026 robots | none yet — check in P1.5; no marker exists on the desktop side yet |

No alpha API is chased in P1. When an alpha is first built against, record its exact version here and flip the matching switch in `BananaSimRecorderVersion.h` through real detection, not a project override.

## Marker index (37 markers)

| File | Marker (exact source text) |
| :--- | :--- |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-headers — recheck ntcore topic/publisher/subscriber header paths on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-instance-and-publishers — recheck nt::NetworkTableInstance/StringPublisher/RawPublisher/StringSubscriber member types on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-limelight-subscribe — recheck DoubleTopic/DoubleArrayTopic Subscribe defaults on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-publisher-set — recheck StringPublisher/RawPublisher Set() overloads on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-pubsub-options — recheck nt::PubSubOptions fields (sendAll/pollStorage/periodic/keepDuplicates) on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-subscriber-get — recheck DoubleSubscriber/DoubleArraySubscriber Get() on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-subscriber-readqueue — recheck StringSubscriber::ReadQueue() sample shape on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-subscriber-types — recheck nt::DoubleSubscriber/DoubleArraySubscriber types on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-topic-publish — recheck GetStringTopic/GetRawTopic, Publish(), SetRetained(true) on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: ntcore-topic-subscribe — recheck StringTopic::Subscribe(default, options) on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-battery-voltage — recheck frc::RobotController::GetBatteryVoltage() return type/units on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-chassis-speeds — recheck frc::ChassisSpeeds vx/vy/omega units access on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-driverstation-match — recheck GetMatchTime/GetEventName/GetMatchType/GetMatchNumber/GetAlliance signatures and enums on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-driverstation-mode — recheck frc::DriverStation IsEnabled/IsTest/IsAutonomous/IsTeleop/IsFMSAttached on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-fpga-timer — recheck frc::Timer::GetFPGATimestamp() return type/units on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-headers — recheck DriverStation/Notifier/RobotController/Timer/geometry/kinematics header paths and units types on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-notifier-construct — recheck frc::Notifier callback constructor on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-notifier-member — recheck frc::Notifier member lifetime/destructor behavior on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-notifier-start — recheck frc::Notifier::StartPeriodic(units::second_t) on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-notifier-stop — recheck frc::Notifier::Stop() on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-pose2d — recheck frc::Pose2d X/Y/Rotation units access on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-pose3d — recheck frc::Pose3d/Rotation3d X/Y/Z units access on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-report-warning — recheck FRC_ReportWarning macro in frc/Errors.h on the WPILib 2027 alpha/release.` |
| `BananaSimRecorder.h` | `BANANASIM-2027-ALPHA: wpilib-units-second — recheck units::second_t value access on the WPILib 2027 alpha/release.` |
| `BananaSimRecorderCTRE.h` | `BANANASIM-2027-ALPHA: phoenix-applied-control — recheck GetAppliedControl() and control-request types/fields (Output/Position/Velocity) on the Phoenix 2027 alpha/release.` |
| `BananaSimRecorderCTRE.h` | `BANANASIM-2027-ALPHA: phoenix-headers — recheck Phoenix 6 TalonFX/control-request/status-signal header paths on the Phoenix 2027 alpha/release.` |
| `BananaSimRecorderCTRE.h` | `BANANASIM-2027-ALPHA: phoenix-status-signals — recheck GetMotorVoltage/GetStatorCurrent/GetSupplyCurrent/GetPosition/GetVelocity signal accessors, Refresh(), and GetValueAsDouble() on the Phoenix 2027 alpha/release.` |
| `BananaSimRecorderCTRE.h` | `BANANASIM-2027-ALPHA: phoenix-pigeon2-yaw — recheck CorePigeon2 GetYaw() degree signal, Refresh(), and GetValueAsDouble() on the Phoenix 2027 alpha/release.` |
| `BananaSimRecorderCTRE.h` | `BANANASIM-2027-ALPHA: phoenix-rotor-signals — recheck GetRotorPosition/GetRotorVelocity signal accessors on the Phoenix 2027 alpha/release.` |
| `BananaSimRecorderCTRE.h` | `BANANASIM-2027-ALPHA: phoenix-swerve-drivetrain — recheck SwerveDrivetrain GetModule/GetModules/GetState().Speeds/GetPigeon2 and SwerveModule GetDriveMotor/GetSteerMotor on the Phoenix 2027 alpha/release.` |
| `BananaSimRecorderREV.h` | `BANANASIM-2027-ALPHA: revlib-closed-loop — recheck GetClosedLoopController().GetSetpoint()/GetControlType() and ControlType enumerators on the REVLib 2027 alpha/release.` |
| `BananaSimRecorderREV.h` | `BANANASIM-2027-ALPHA: revlib-encoder-getters — recheck GetEncoder().GetPosition() rotations / GetVelocity() RPM on the REVLib 2027 alpha/release.` |
| `BananaSimRecorderREV.h` | `BANANASIM-2027-ALPHA: revlib-headers — recheck REVLib SparkMax/SparkFlex header paths and rev::spark namespace on the REVLib 2027 alpha/release.` |
| `BananaSimRecorderREV.h` | `BANANASIM-2027-ALPHA: revlib-motor-getters — recheck GetAppliedOutput/GetBusVoltage/GetOutputCurrent on the REVLib 2027 alpha/release.` |
| `BananaSimRecorderVersion.h` | `BANANASIM-2027-ALPHA: phoenix-version-detection — wire season detection to the real Phoenix 6 2027 alpha version macros when they exist; P1 honors project overrides, else assumes 2026.` |
| `BananaSimRecorderVersion.h` | `BANANASIM-2027-ALPHA: revlib-version-detection — wire season detection to the real REVLib 2027 alpha version macros when they exist; P1 honors project overrides, else assumes 2026.` |
| `BananaSimRecorderVersion.h` | `BANANASIM-2027-ALPHA: wpilib-version-detection — wire season detection to the real WPILib 2027 alpha version macros when they exist; P1 honors project overrides and known macros, else assumes 2026.` |

## Official 2027 release update checklist

1. Grep the robot-integration headers for the alpha marker prefix and work the table above top to bottom; each row says what to recheck.
2. Wire `BananaSimRecorderVersion.h` detection to the real 2027 version macros for WPILib, Phoenix 6, and REVLib; keep the older-than-2026 hard error and the project-override escape hatch.
3. Build a robot project against WPILib 2027 + matching vendor libraries and fix each marked touch point: DriverStation mode/match APIs, `Notifier`, `RobotController` battery, FPGA timer, geometry/kinematics units access, ntcore topic/publisher/subscriber signatures, Phoenix 6 status signals and applied-control accessors, REVLib motor/encoder/closed-loop getters.
4. Verify the desktop NT4 client still talks to a 2027 robot (wire compatibility of the vendored ntcore), and add markers on the desktop side if any spot turns out to be version-sensitive.
5. Run the recorder loopback/golden-frame tests against the 2027 build; the `/BananaSim` v3 wire format itself must not change for a season bump.
6. Update the "Alpha versions tested" table with the exact versions verified, remove markers that are no longer alpha-sensitive (from source and this table together), and keep both copies of this tracker in sync.
