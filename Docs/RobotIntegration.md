# BananaCalibrationAgent — Robot-Side Season-Code Integration (C++ & Java)

> **Other copy:** [FRCBananaSim/Resources/RobotIntegration/README.md](../FRCBananaSim/Resources/RobotIntegration/README.md) (keep both copies in sync).

Drop [BananaCalibrationAgent.h](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.h) (WPILib C++) or [BananaCalibrationAgent.java](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.java) (WPILib Java) into your robot project to expose your team's registered calibration tests over NT4 (`/BananaCal` v2.0.0) to `CalibrationConfigurator`.

**Important:** Neither agent contains hardcoded tests. You register tests that call your own subsystem/module methods, so your robot's existing clamps, interlocks, sequencing, and coordination are always preserved on both the **real RoboRIO** and **desktop WPILib simulation**.

## Safety Guarantees
- **FMS / Mode Interlock**: Refuses preflight and forces immediate `SafeStop` if `fmsAttached == true` or Driver Station leaves Enabled Test mode.
- **Heartbeat Watchdog**: If `CalibrationConfigurator` misses heartbeats (`heartbeatTimeoutS`, default 0.5 s) or disconnects, `SafeStop()` and your test's `onStop()` engage immediately.
- **Module-Code Native Execution**: BananaSim never commands raw motors directly; your registered test callbacks drive your subsystem APIs.
- **Rich Test Metadata**: Every registered test reports `description`, `purpose`, `requiredSetup`, `hazards`, `expectedMotionSummary`, `measuredData`, `targetCategory`, and `targetMechanism` to the Configurator UI.
- **Reliable Chunked Download + `BUNDLE_ACK`**: Recorded telemetry bundles are serialized deterministically, split into indexed NT4 raw chunk frames, verified by full SHA-256 + sample count in `CalibrationConfigurator`, and only marked complete on `BUNDLE_ACK`.

## Quick Usage in C++ (`Robot.cpp`)
```cpp
#include "BananaCalibrationAgent.h"

FRCBananaSim::RobotIntegration::BananaCalibrationAgent m_calAgent{"My2026Robot", frc::RobotBase::IsSimulation()};

void Robot::RobotInit() {
    m_calAgent.StartWithDefaultNT4Server(nt::NetworkTableInstance::GetDefault());
    m_calAgent.SetSafeStopCallback([this]() { m_intake.Stop(); m_shooter.Stop(); });

    CalibrationActionSpec intakeSpec;
    intakeSpec.actionId = "front_intake_step";
    intakeSpec.displayName = "Front Intake Roller Step";
    intakeSpec.subsystem = "mechanisms.FrontIntake";
    intakeSpec.targetCategory = "intake";
    intakeSpec.targetMechanism = "FrontIntake";
    intakeSpec.testType = Calibration::LogTestType::Intake;
    intakeSpec.description = "Runs FrontIntake through IntakeSubsystem::SetRollerPercent() then coasts.";
    intakeSpec.purpose = "Isolate roller inertia, friction, and viscous damping.";
    intakeSpec.requiredSetup = "Intake deployed; no game piece in path.";
    intakeSpec.hazards = "Spinning silicone rollers; keep hands clear.";
    intakeSpec.expectedMotionSummary = "Front rollers spin up for 1.5s then coast down.";
    intakeSpec.measuredData = {"commanded_duty", "motor_voltage_v", "stator_current_a", "roller_vel_rad_s"};

    m_calAgent.RegisterTest(
        intakeSpec,
        [this](const auto&, const auto&) { m_intake.Deploy(); },
        [this](double t, const auto&, const auto&) { m_intake.SetRollerPercent(t < 1.5 ? 0.65 : 0.0); },
        [this]() { m_intake.Stop(); });
}

void Robot::RobotPeriodic() {
    const double nowS = frc::Timer::GetFPGATimestamp().value();
    m_calAgent.Periodic(
        nowS,
        IsEnabled() && IsTest(),
        frc::DriverStation::IsFMSAttached(),
        [this](auto& s) { m_intake.PopulateCalibrationSample(s); });
}

void Robot::DisabledInit() { m_calAgent.ForceDisarm("Robot disabled"); }
```

## Quick Usage in Java (`Robot.java`)
Copy `BananaCalibrationAgent.java` into `src/main/java/frc/robot/calibration/BananaCalibrationAgent.java` and register your subsystem tests in `robotInit()`:
```java
private final BananaCalibrationAgent calAgent =
    new BananaCalibrationAgent("My2026Robot", RobotBase.isSimulation());
```
Call `calAgent.startWithDefaultNT4Server(NetworkTableInstance.getDefault())`, register tests via `calAgent.registerTest(descriptor, lifecycle)`, call `calAgent.periodic(Timer.getFPGATimestamp(), isEnabled() && isTest(), DriverStation.isFMSAttached(), this::readSensors)` in `robotPeriodic()`, and `calAgent.forceDisarm("Robot disabled")` in `disabledInit()`.
