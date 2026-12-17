/**
 * @file RobotCalibration.h
 * @brief Dedicated calibration setup wrapper that keeps Robot.h / Robot.cpp clean.
 *
 * Drop this file alongside RobotCalibration.cpp and BananaCalibrationAgent.h into your
 * WPILib C++ robot project, pass SwerveHooks that call your drivetrain module, then call
 * Init(), Periodic(), and DisabledInit() from Robot.cpp. The default swerve calibration
 * test (sequence, args, safety limits, sample logging) is already implemented; the hooks
 * are the only team-specific part. See Docs/RobotIntegration.md for a CTRE example.
 */

#pragma once

#include "BananaCalibrationAgent.h"

#include <networktables/NetworkTableInstance.h>
#include <networktables/StringTopic.h>

#include <array>
#include <functional>

// Replace with your team's real subsystem headers:
class IntakeSubsystem;
class ShooterSubsystem;

class RobotCalibration
{
public:
    /** Snapshot your drivetrain fills in for the swerve test. Module order: FL, FR, BL, BR. */
    struct SwerveState
    {
        std::array<double, 4> steerVolts{};
        std::array<double, 4> driveVolts{};
        std::array<double, 4> steerPosRad{};
        std::array<double, 4> steerVelRadps{};
        std::array<double, 4> steerCurrentA{};
        std::array<double, 4> drivePosRad{};
        std::array<double, 4> driveVelRadps{};
        std::array<double, 4> driveCurrentA{};
        double chassisX_m = 0.0;
        double chassisY_m = 0.0;
        double chassisYawRad = 0.0;
        double chassisVxMps = 0.0;
        double chassisVyMps = 0.0;
        double chassisOmegaRadps = 0.0;
    };

    /**
     * The only team-specific wiring for the default swerve test. drive() must call your
     * drivetrain module's normal robot-relative drive function (clamps/interlocks intact),
     * never raw motors. stop() is optional; without it, drive(0, 0, 0) is used.
     */
    struct SwerveHooks
    {
        std::function<void(double vxMps, double vyMps, double omegaRadps)> drive;
        std::function<void()> stop;
        std::function<void(SwerveState&)> readState;
    };

    explicit RobotCalibration(SwerveHooks swerveHooks);
    RobotCalibration(IntakeSubsystem& intake, ShooterSubsystem& shooter, SwerveHooks swerveHooks = {});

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
    void RegisterSwerveTest();
    void RegisterSteerStepTest();
    void RegisterLimelightReportTest();
    void SafeStopAll();
    void PopulateSample(FRCBananaSim::RobotIntegration::CalibrationLogSample& outSample);

    IntakeSubsystem* m_intake = nullptr;
    ShooterSubsystem* m_shooter = nullptr;
    SwerveHooks m_swerveHooks;
    ActiveTarget m_activeTarget = ActiveTarget::None;
    nt::NetworkTableInstance m_ntInst;
    nt::StringPublisher m_limelightReportPub;
    // Limelight report accumulators (reset per run)
    double m_llSumCl = 0.0, m_llSumTl = 0.0, m_llLastTl = -1.0;
    int m_llSamples = 0, m_llFrames = 0;
    FRCBananaSim::RobotIntegration::BananaCalibrationAgent m_calAgent;
};
