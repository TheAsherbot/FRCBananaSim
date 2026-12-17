/**
 * @file RobotCalibration.cpp
 * @brief Registers all team calibration tests and sensor/safe-stop callbacks outside Robot.cpp.
 */

#include "RobotCalibration.h"

#include <frc/DriverStation.h>
#include <frc/RobotBase.h>
#include <frc/RobotController.h>
#include <frc/Timer.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

// Replace with your team's real subsystem headers:
// #include "subsystems/IntakeSubsystem.h"
// #include "subsystems/ShooterSubsystem.h"

using namespace FRCBananaSim::RobotIntegration;

RobotCalibration::RobotCalibration(SwerveHooks swerveHooks)
    : m_swerveHooks(std::move(swerveHooks)),
      m_calAgent("My2026Robot", frc::RobotBase::IsSimulation())
{
}

RobotCalibration::RobotCalibration(IntakeSubsystem& intake, ShooterSubsystem& shooter, SwerveHooks swerveHooks)
    : m_intake(&intake),
      m_shooter(&shooter),
      m_swerveHooks(std::move(swerveHooks)),
      m_calAgent("My2026Robot", frc::RobotBase::IsSimulation())
{
}

namespace
{
    struct SwervePhase
    {
        double durationS;
        double vxScale;
        double vyScale;
        double omegaScale;
    };

    // Fixed excitation sequence: settle, drive fwd/back, strafe, rotate both
    // ways, with stop/coast gaps so steer scrub and coast-down are observable.
    constexpr SwervePhase kSwervePhases[] = {
        {0.5, 0.0, 0.0, 0.0},   // settle
        {2.0, 1.0, 0.0, 0.0},   // forward
        {0.5, 0.0, 0.0, 0.0},   // coast
        {2.0, -1.0, 0.0, 0.0},  // backward
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.7, 0.0},   // strafe left
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.0, 1.0},   // rotate CCW
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.0, -1.0},  // rotate CW
        {1.0, 0.0, 0.0, 0.0},   // final coast
    };
    constexpr double kSwerveSequenceS = 13.5;

    // Steer-step sequence: sharp 90-degree module target steps (forward ->
    // strafe -> back -> strafe, twice) at low speed, no ramping, so steer
    // inertia/scrub are excited the way a teleop direction snap excites them.
    // Each row: {durationS, vxScale, vyScale}
    constexpr double kSteerStepPhases[][3] = {
        {0.5, 0.0, 0.0},   // settle
        {1.25, 1.0, 0.0},  // forward
        {1.25, 0.0, 1.0},  // strafe left (90 deg step)
        {1.25, -1.0, 0.0}, // backward
        {1.25, 0.0, -1.0}, // strafe right
        {1.25, 1.0, 0.0},
        {1.25, 0.0, 1.0},
        {1.25, -1.0, 0.0},
        {1.25, 0.0, -1.0},
        {1.0, 0.0, 0.0},   // coast
    };
    constexpr double kSteerStepSequenceS = 11.5;

    void SteerStepCommandForTime(
        double t, double driveSpeedMps, double& vxMps, double& vyMps)
    {
        vxMps = vyMps = 0.0;
        double phaseStart = 0.0;
        for (const auto& phase : kSteerStepPhases)
        {
            if (t < phaseStart + phase[0])
            {
                vxMps = phase[1] * driveSpeedMps;
                vyMps = phase[2] * driveSpeedMps;
                return;
            }
            phaseStart += phase[0];
        }
    }

    void SwerveCommandForTime(
        double t, double driveSpeedMps, double rotationRadps,
        double& vxMps, double& vyMps, double& omegaRadps)
    {
        vxMps = vyMps = omegaRadps = 0.0;
        double phaseStart = 0.0;
        for (const SwervePhase& phase : kSwervePhases)
        {
            if (t < phaseStart + phase.durationS)
            {
                const double phaseT = t - phaseStart;
                // Smoothstep ramp at both edges of each motion phase.
                const double edge = std::min({1.0, phaseT / 0.3, (phase.durationS - phaseT) / 0.3});
                const double ramp = edge <= 0.0 ? 0.0 : edge * edge * (3.0 - 2.0 * edge);
                vxMps = phase.vxScale * driveSpeedMps * ramp;
                vyMps = phase.vyScale * driveSpeedMps * ramp;
                omegaRadps = phase.omegaScale * rotationRadps * ramp;
                return;
            }
            phaseStart += phase.durationS;
        }
    }
} // namespace

void RobotCalibration::Init(nt::NetworkTableInstance ntInst)
{
    m_ntInst = ntInst;
    auto reportTopic = m_ntInst.GetStringTopic("/BananaCal/LimelightReport");
    m_limelightReportPub = reportTopic.Publish();
    reportTopic.SetRetained(true);
    m_calAgent.StartWithDefaultNT4Server(ntInst);
    m_calAgent.SetSafeStopCallback([this]() { SafeStopAll(); });
    RegisterTests();
}

void RobotCalibration::Periodic()
{
    const double nowS = frc::Timer::GetFPGATimestamp().value();
    const bool isCalibrationModeActive =
        frc::DriverStation::IsEnabled() && frc::DriverStation::IsTest();
    const bool fmsAttached = frc::DriverStation::IsFMSAttached();

    m_calAgent.Periodic(
        nowS,
        isCalibrationModeActive,
        fmsAttached,
        [this](CalibrationLogSample& sample) { PopulateSample(sample); });
}

void RobotCalibration::DisabledInit()
{
    m_calAgent.ForceDisarm("Robot disabled");
}

void RobotCalibration::SafeStopAll()
{
    // Stop all calibrated subsystems immediately on abort, disable, or watchdog timeout.
    if (m_swerveHooks.stop)
    {
        m_swerveHooks.stop();
    }
    else if (m_swerveHooks.drive)
    {
        m_swerveHooks.drive(0.0, 0.0, 0.0);
    }
    // if (m_intake) m_intake->Stop();
    // if (m_shooter) m_shooter->Stop();
}

void RobotCalibration::PopulateSample(CalibrationLogSample& outSample)
{
    outSample.batteryVoltageV = frc::RobotController::GetBatteryVoltage().value();

    switch (m_activeTarget)
    {
    case ActiveTarget::Intake:
        // Populate primary mechanism channels for the active Intake test:
        // outSample.mechCmd.SetVoltage(m_intake->GetAppliedVolts());
        // outSample.mechPosSI = m_intake->GetPositionRad();
        // outSample.mechVelSI = m_intake->GetVelocityRadPerSec();
        // outSample.mechCurrentA = m_intake->GetStatorCurrentAmps();
        break;

    case ActiveTarget::Shooter:
        // Populate primary mechanism channels for the active Shooter test:
        // outSample.mechCmd.SetVoltage(m_shooter->GetAppliedVolts());
        // outSample.mechPosSI = m_shooter->GetPositionRad();
        // outSample.mechVelSI = m_shooter->GetVelocityRadPerSec();
        // outSample.mechCurrentA = m_shooter->GetStatorCurrentAmps();
        break;

    case ActiveTarget::Swerve:
    {
        SwerveState swerve;
        if (m_swerveHooks.readState)
        {
            m_swerveHooks.readState(swerve);
        }
        for (int i = 0; i < 4; ++i)
        {
            outSample.steerCmds[i].SetVoltage(swerve.steerVolts[i]);
            outSample.driveCmds[i].SetVoltage(swerve.driveVolts[i]);
            outSample.steerPosRad[i] = swerve.steerPosRad[i];
            outSample.steerVelRadps[i] = swerve.steerVelRadps[i];
            outSample.steerCurrentA[i] = swerve.steerCurrentA[i];
            outSample.drivePosRad[i] = swerve.drivePosRad[i];
            outSample.driveVelRadps[i] = swerve.driveVelRadps[i];
            outSample.driveCurrentA[i] = swerve.driveCurrentA[i];
        }
        outSample.chassisX_m = swerve.chassisX_m;
        outSample.chassisY_m = swerve.chassisY_m;
        outSample.chassisYawRad = swerve.chassisYawRad;
        outSample.chassisVxMps = swerve.chassisVxMps;
        outSample.chassisVyMps = swerve.chassisVyMps;
        outSample.chassisOmegaRadps = swerve.chassisOmegaRadps;
        outSample.totalCurrentA = 0.0;
        for (int i = 0; i < 4; ++i)
        {
            outSample.totalCurrentA += std::abs(swerve.steerCurrentA[i]) + std::abs(swerve.driveCurrentA[i]);
        }
        break;
    }

    case ActiveTarget::None:
    default:
        break;
    }
}

void RobotCalibration::RegisterSwerveTest()
{
    if (!m_swerveHooks.drive || !m_swerveHooks.readState)
    {
        return; // No drivetrain wired: do not offer a test that cannot move or log.
    }

    CalibrationActionSpec spec;
    spec.actionId = "swerve_calibration";
    spec.displayName = "Swerve Calibration";
    spec.subsystem = "swerve";
    spec.targetCategory = "swerve";
    spec.targetMechanism = "SwerveDrive";
    spec.stageLabel = "Swerve";
    spec.testType = LogTestType::FullSwerve;
    spec.description =
        "Default swerve excitation: drive forward/back, strafe, and rotate both ways "
        "through your drivetrain module, with coast gaps between phases.";
    spec.purpose =
        "Fit steer inertia/scrub, drive friction, tire grip, and rolling resistance.";
    spec.requiredSetup =
        "Robot on carpet with about 3 m x 3 m clear. Wheels on the ground.";
    spec.hazards = "Robot drives and rotates on its own; keep the area clear.";
    spec.expectedMotionSummary =
        "13.5 s: settle, forward, coast, backward, coast, strafe, coast, "
        "rotate CCW, coast, rotate CW, coast.";
    spec.measuredData = {
        "steer_cmd_volts", "drive_cmd_volts", "steer_pos_rad", "steer_vel_rad_s",
        "drive_pos_rad", "drive_vel_rad_s", "steer_current_a", "drive_current_a",
        "chassis_pose", "chassis_velocity", "battery_voltage_v"};
    spec.minDurationS = kSwerveSequenceS;
    spec.maxDurationS = 20.0;
    spec.defaultLimits.maxAbsCurrentA = 600.0; // sum of abs stator currents (not battery draw), 8 motors
        spec.defaultLimits.maxAbsSteerVoltageV = 16.0;
        spec.defaultLimits.maxAbsDriveVoltageV = 16.0;
    spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
        "driveSpeedMps", 1.0, 0.2, 2.5, "m/s", "Translation speed for drive/strafe phases"));
    spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
        "rotationRadps", 1.0, 0.2, 3.0, "rad/s", "Rotation speed for rotate phases"));
    spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
        "heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout"));

    m_calAgent.RegisterTest(
        spec,
        [this](const ParsedActionArgs& /*args*/, const CalibrationHardwareState& /*hw*/) {
            m_activeTarget = ActiveTarget::Swerve;
            m_swerveHooks.drive(0.0, 0.0, 0.0);
        },
        [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState& /*hw*/) {
            double vx = 0.0, vy = 0.0, omega = 0.0;
            SwerveCommandForTime(
                t, args.GetDouble("driveSpeedMps", 1.0), args.GetDouble("rotationRadps", 1.0),
                vx, vy, omega);
            m_swerveHooks.drive(vx, vy, omega);
        },
        [this]() {
            m_activeTarget = ActiveTarget::None;
            SafeStopAll();
        },
        [](double t, const ParsedActionArgs& /*args*/, const CalibrationHardwareState& /*hw*/) {
            return t >= kSwerveSequenceS;
        });
}

void RobotCalibration::RegisterSteerStepTest()
{
    if (!m_swerveHooks.drive || !m_swerveHooks.readState)
    {
        return;
    }

    CalibrationActionSpec spec;
    spec.actionId = "swerve_steer_step";
    spec.displayName = "Swerve Steer Step (Overshoot)";
    spec.subsystem = "swerve";
    spec.targetCategory = "swerve";
    spec.targetMechanism = "SwerveDrive";
    spec.stageLabel = "Swerve";
    spec.testType = LogTestType::SteerScrub;
    spec.description =
        "If your sim modules overshoot or steer much faster than the real robot, run this prebuilt test on the real robot and fit it in CalibrationConfigurator: the fitted steer inertia, scrub, and friction values let you fix BananaSim's steer values to match your modules. It does not tune your robot PID, and it cannot remove overshoot caused by Phoenix sim's 20 ms voltage hold.";
    spec.purpose =
        "Isolate steer azimuth inertia, carpet scrub, and bearing friction from "
        "sharp 90-degree module target steps under load.";
    spec.requiredSetup =
        "Robot on carpet with about 2 m x 2 m clear. Wheels on the ground.";
    spec.hazards = "Robot steps between drive directions on its own; keep the area clear.";
    spec.expectedMotionSummary =
        "11.5 s: settle, then forward/strafe/back/strafe direction steps twice "
        "at low speed with no ramping, then coast.";
    spec.measuredData = {
        "steer_cmd_volts", "drive_cmd_volts", "steer_pos_rad", "steer_vel_rad_s",
        "drive_pos_rad", "drive_vel_rad_s", "steer_current_a", "drive_current_a",
        "chassis_pose", "chassis_velocity", "battery_voltage_v"};
    spec.minDurationS = kSteerStepSequenceS;
    spec.maxDurationS = 20.0;
    spec.defaultLimits.maxAbsCurrentA = 600.0; // sum of abs stator currents (not battery draw), 8 motors
        spec.defaultLimits.maxAbsSteerVoltageV = 16.0;
        spec.defaultLimits.maxAbsDriveVoltageV = 16.0;
    spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
        "driveSpeedMps", 0.6, 0.2, 1.5, "m/s", "Translation speed during direction steps"));
    spec.args.push_back(CalibrationActionArgSpec::DoubleArg(
        "heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout"));

    m_calAgent.RegisterTest(
        spec,
        [this](const ParsedActionArgs& /*args*/, const CalibrationHardwareState& /*hw*/) {
            m_activeTarget = ActiveTarget::Swerve;
            m_swerveHooks.drive(0.0, 0.0, 0.0);
        },
        [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState& /*hw*/) {
            double vx = 0.0, vy = 0.0;
            SteerStepCommandForTime(t, args.GetDouble("driveSpeedMps", 0.6), vx, vy);
            m_swerveHooks.drive(vx, vy, 0.0);
        },
        [this]() {
            m_activeTarget = ActiveTarget::None;
            SafeStopAll();
        },
        [](double t, const ParsedActionArgs& /*args*/, const CalibrationHardwareState& /*hw*/) {
            return t >= kSteerStepSequenceS;
        });
}

void RobotCalibration::RegisterLimelightReportTest()
{
    // Default Limelight calibration report: no motion, no raw motors. Samples the
    // camera's NT table (cl/tl/tv) for the run, estimates pipeline FPS from tl
    // updates, and publishes JSON to /BananaCal/LimelightReport for the calibrator.
    // Lens calibration itself is fetched by the calibrator from the camera REST
    // API (calFetchUrl below); NT does not carry intrinsics.
    CalibrationActionSpec spec;
    spec.actionId = "limelight_report";
    spec.displayName = "Limelight Calibration Report";
    spec.subsystem = "cameras";
    spec.targetCategory = "vision";
    spec.targetMechanism = "Limelight";
    spec.stageLabel = "Vision";
    spec.description = "Samples Limelight cl/tl over NT, estimates pipeline FPS, publishes report for CalibrationConfigurator.";
    spec.purpose = "Seed calibrated pipeline FPS cap + capture/pipeline latency from the real camera.";
    spec.requiredSetup = "Limelight powered, on the robot network, running the target pipeline.";
    spec.hazards = "None. Robot does not move.";
    spec.expectedMotionSummary = "Stationary sampling for the chosen duration.";
    spec.measuredData = {"limelight_fps", "limelight_cl_ms", "limelight_tl_ms", "limelight_tv"};
    spec.minDurationS = 2.0;
    spec.maxDurationS = 30.0;
    spec.args.push_back(CalibrationActionArgSpec::StringArg("tableName", "limelight", "NT table of the camera"));
    spec.args.push_back(CalibrationActionArgSpec::StringArg("host", "limelight.local", "Camera host/IP for REST cal fetch"));
    spec.args.push_back(CalibrationActionArgSpec::DoubleArg("durationS", 10.0, 2.0, 30.0, "s", "Sampling duration"));
    spec.args.push_back(CalibrationActionArgSpec::DoubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout"));

    m_calAgent.RegisterTest(
        spec,
        [this](const ParsedActionArgs&, const CalibrationHardwareState&) {
            m_llSumCl = m_llSumTl = 0.0; m_llLastTl = -1.0; m_llSamples = m_llFrames = 0;
        },
        [this](double, const ParsedActionArgs& args, const CalibrationHardwareState&) {
            auto table = m_ntInst.GetTable(args.GetString("tableName", "limelight"));
            const double cl = table->GetEntry("cl").GetDouble(0.0);
            const double tl = table->GetEntry("tl").GetDouble(0.0);
            if (cl > 0.0 || tl > 0.0)
            {
                m_llSumCl += cl; m_llSumTl += tl; ++m_llSamples;
                if (tl != m_llLastTl) { ++m_llFrames; m_llLastTl = tl; }
            }
        },
        [this]() { SafeStopAll(); },
        [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState&) {
            const double dur = args.GetDouble("durationS", 10.0);
            if (t < dur) return false;
            const double n = std::max(1, m_llSamples);
            char buf[512];
            std::snprintf(buf, sizeof(buf),
                "{\"table\":\"%s\",\"host\":\"%s\",\"fps\":%.3f,\"cl\":%.3f,\"tl\":%.3f,"
                "\"samples\":%d,\"calFetchUrl\":\"http://%s:5807/cal-file\"}",
                args.GetString("tableName", "limelight").c_str(),
                args.GetString("host", "limelight.local").c_str(),
                dur > 0.0 ? m_llFrames / dur : 0.0,
                m_llSumCl / n, m_llSumTl / n, m_llSamples,
                args.GetString("host", "limelight.local").c_str());
            if (m_limelightReportPub) m_limelightReportPub.Set(buf);
            return true;
        });
}

void RobotCalibration::RegisterTests()
{
    RegisterSwerveTest();
    RegisterSteerStepTest();
    RegisterLimelightReportTest();
    // Example 1: Front Intake Roller Step
    {
        CalibrationActionSpec intakeSpec;
        intakeSpec.actionId = "front_intake_step";
        intakeSpec.displayName = "Front Intake Roller Step";
        intakeSpec.subsystem = "mechanisms.FrontIntake";
        intakeSpec.targetCategory = "intake";
        intakeSpec.targetMechanism = "FrontIntake";
        intakeSpec.testType = LogTestType::Intake;
        intakeSpec.description =
            "Runs FrontIntake through IntakeSubsystem::SetRollerVoltage() then coasts.";
        intakeSpec.purpose = "Isolate roller inertia, friction, and viscous damping.";
        intakeSpec.requiredSetup = "Intake deployed; no game piece in path.";
        intakeSpec.hazards = "Spinning silicone rollers; keep hands clear.";
        intakeSpec.expectedMotionSummary = "Front rollers spin up for 1.5 s then coast down.";
        intakeSpec.measuredData = {
            "battery_voltage_v",
            "motor_voltage_v",
            "stator_current_a",
            "roller_vel_rad_s"
        };
        // Hard fault cap, not the planned length (see durationS arg below).
        intakeSpec.maxDurationS = 6.0;

        CalibrationActionArgSpec voltageArg;
        voltageArg.name = "voltage";
        voltageArg.type = CalibrationArgType::Double;
        voltageArg.defaultDouble = 6.0;
        voltageArg.minValue = 1.0;
        voltageArg.maxValue = 12.0;
        voltageArg.unit = "V";
        voltageArg.description = "Applied step voltage";
        intakeSpec.args.push_back(voltageArg);
        // Planned run length: 1.5 s spin-up, then coast for the rest.
        intakeSpec.args.push_back(CalibrationActionArgSpec::DoubleArg(
            "durationS", 3.0, 0.5, 5.0, "s", "Planned test duration"));

        m_calAgent.RegisterTest(
            intakeSpec,
            [this](const ParsedActionArgs& /*args*/, const CalibrationHardwareState& /*hw*/) {
                m_activeTarget = ActiveTarget::Intake;
                // m_intake->Deploy();
            },
            [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState& /*hw*/) {
                const double voltage = args.GetDouble("voltage", 6.0);
                // Keep your season soft limits & interlocks active:
                // m_intake->SetRollerVoltage(t < 1.5 ? voltage : 0.0);
                (void)t;
                (void)voltage;
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                // m_intake->Stop();
            });
    }

    // Add additional subsystem tests below (swerve, shooter, arm, elevator, turret, etc.)
}
