# BananaCalibrationAgent — Robot-Side Integration

Drop [BananaCalibrationAgent.h](BananaCalibrationAgent.h) into your WPILib C++ robot project (or link `FRCBananaPlant` + `FRCBananaNT4`) to enable live, supervised calibration from `CalibrationConfigurator`.

## Safety Guarantees
- **FMS / Mode Interlock**: Refuses preflight and forces immediate `SafeStop` if `fmsAttached == true` or Driver Station leaves Enabled Test mode.
- **Heartbeat Watchdog**: If `CalibrationConfigurator` misses heartbeats (`heartbeatTimeoutS`, default 0.5 s) or disconnects, `SafeStop()` engages immediately and motor outputs zero on the same cycle.
- **Typed Bounds & Soft Limits**: Action arguments are strictly bounded per action (`voltageV`, `durationS`, `minHeightM`, `maxHeightM`, `minAngleRad`, `maxAngleRad`), and runtime telemetry enforces battery brownout, current, position, and speed limits.
- **Reliable Chunked Download + `BUNDLE_ACK`**: Recorded telemetry bundles are serialized deterministically, split into indexed NT4 raw chunk frames, verified by full SHA-256 + sample count in `CalibrationConfigurator`, and only marked complete on `BUNDLE_ACK`.

## Quick Usage in `Robot.cpp`
```cpp
#include "BananaCalibrationAgent.h"

FRCBananaSim::RobotIntegration::BananaCalibrationAgent m_calAgent{"My2026Robot"};

void Robot::RobotInit() {
    m_calAgent.StartWithDefaultNT4Server(nt::NetworkTableInstance::GetDefault());
    m_calAgent.SetSafeStopCallback([this]() { m_drive.StopAll(); m_arm.Stop(); });
}

void Robot::RobotPeriodic() {
    const double nowS = frc::Timer::GetFPGATimestamp().value();
    m_calAgent.Periodic(
        nowS,
        IsEnabled() && IsTest(),
        frc::DriverStation::IsFMSAttached(),
        [this](auto& s) { /* fill batteryVoltageV, steerPosRad, driveVelRadps, chassisX/Y/Yaw, mechPosSI */ },
        [this](const auto& cmd) { /* apply cmd.steerCmds, cmd.driveCmds, cmd.mechCmd */ });
}

void Robot::DisabledInit() { m_calAgent.ForceDisarm("Robot disabled"); }
```
