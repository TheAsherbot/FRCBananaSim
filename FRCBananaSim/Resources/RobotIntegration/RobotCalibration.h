/**
 * @file RobotCalibration.h
 * @brief Dedicated calibration setup wrapper that keeps Robot.h / Robot.cpp clean.
 *
 * Drop this file alongside RobotCalibration.cpp and BananaCalibrationAgent.h into your
 * WPILib C++ robot project. Replace the example subsystem references (IntakeSubsystem,
 * ShooterSubsystem) with your team's real subsystems, then call Init(), Periodic(), and
 * DisabledInit() from Robot.cpp.
 */

#pragma once

#include "BananaCalibrationAgent.h"

#include <networktables/NetworkTableInstance.h>

// Replace with your team's real subsystem headers:
class IntakeSubsystem;
class ShooterSubsystem;

class RobotCalibration
{
public:
    RobotCalibration(IntakeSubsystem& intake, ShooterSubsystem& shooter);

    /**
     * @brief Starts the NT4 /BananaCal v2 server, binds SafeStop, and registers all tests.
     * Call once in Robot::Robot() (or Robot::RobotInit() on older WPILib).
     */
    void Init(nt::NetworkTableInstance ntInst = nt::NetworkTableInstance::GetDefault());

    /**
     * @brief Polls NT4 calibration commands, updates telemetry, and enforces mode/heartbeat interlocks.
     * Call every cycle in Robot::RobotPeriodic().
     */
    void Periodic();

    /**
     * @brief Disarms any active calibration run when leaving Test mode or disabling.
     * Call in Robot::DisabledInit() (and optionally AutonomousInit() / TeleopInit()).
     */
    void DisabledInit();

    FRCBananaSim::RobotIntegration::BananaCalibrationAgent& Agent() { return m_calAgent; }

private:
    enum class ActiveTarget { None, Intake, Shooter, Swerve };

    void RegisterTests();
    void SafeStopAll();
    void PopulateSample(FRCBananaSim::RobotIntegration::CalibrationLogSample& outSample);

    IntakeSubsystem& m_intake;
    ShooterSubsystem& m_shooter;
    ActiveTarget m_activeTarget = ActiveTarget::None;
    FRCBananaSim::RobotIntegration::BananaCalibrationAgent m_calAgent;
};
