/**
 * @file RobotCalibration.cpp
 * @brief Registers all team calibration tests and sensor/safe-stop callbacks outside Robot.cpp.
 */

#include "RobotCalibration.h"

#include <frc/DriverStation.h>
#include <frc/RobotBase.h>
#include <frc/RobotController.h>
#include <frc/Timer.h>

// Replace with your team's real subsystem headers:
// #include "subsystems/IntakeSubsystem.h"
// #include "subsystems/ShooterSubsystem.h"

using namespace FRCBananaSim::RobotIntegration;

RobotCalibration::RobotCalibration(IntakeSubsystem& intake, ShooterSubsystem& shooter)
    : m_intake(intake),
      m_shooter(shooter),
      m_calAgent("My2026Robot", frc::RobotBase::IsSimulation())
{
}

void RobotCalibration::Init(nt::NetworkTableInstance ntInst)
{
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
    // m_intake.Stop();
    // m_shooter.Stop();
}

void RobotCalibration::PopulateSample(CalibrationLogSample& outSample)
{
    outSample.batteryVoltageV = frc::RobotController::GetBatteryVoltage().value();

    switch (m_activeTarget)
    {
    case ActiveTarget::Intake:
        // Populate primary mechanism channels for the active Intake test:
        // outSample.mechCmd.SetVoltage(m_intake.GetAppliedVolts());
        // outSample.mechPosSI = m_intake.GetPositionRad();
        // outSample.mechVelSI = m_intake.GetVelocityRadPerSec();
        // outSample.mechCurrentA = m_intake.GetStatorCurrentAmps();
        break;

    case ActiveTarget::Shooter:
        // Populate primary mechanism channels for the active Shooter test:
        // outSample.mechCmd.SetVoltage(m_shooter.GetAppliedVolts());
        // outSample.mechPosSI = m_shooter.GetPositionRad();
        // outSample.mechVelSI = m_shooter.GetVelocityRadPerSec();
        // outSample.mechCurrentA = m_shooter.GetStatorCurrentAmps();
        break;

    case ActiveTarget::Swerve:
        // Populate steerCmds[0..3], driveCmds[0..3], steerPosRad[0..3], drivePosRad[0..3], etc.
        break;

    case ActiveTarget::None:
    default:
        break;
    }
}

void RobotCalibration::RegisterTests()
{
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
                // m_intake.Deploy();
            },
            [this](double t, const ParsedActionArgs& args, const CalibrationHardwareState& /*hw*/) {
                const double voltage = args.GetDouble("voltage", 6.0);
                // Keep your season soft limits & interlocks active:
                // m_intake.SetRollerVoltage(t < 1.5 ? voltage : 0.0);
                (void)t;
                (void)voltage;
            },
            [this]() {
                m_activeTarget = ActiveTarget::None;
                // m_intake.Stop();
            });
    }

    // Add additional subsystem tests below (swerve, shooter, arm, elevator, turret, etc.)
}
