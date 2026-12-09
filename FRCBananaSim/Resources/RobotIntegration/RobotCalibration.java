package frc.robot.calibration;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;

import java.util.Collections;
import java.util.Map;

// Replace with your team's real subsystem imports:
// import frc.robot.subsystems.IntakeSubsystem;
// import frc.robot.subsystems.ShooterSubsystem;

/**
 * Dedicated calibration setup wrapper that keeps Robot.java clean.
 *
 * <p>Drop this file alongside BananaCalibrationAgent.java in {@code src/main/java/frc/robot/calibration/},
 * wire your subsystems in the constructor, and call {@link #init()}, {@link #periodic()}, and
 * {@link #disabledInit()} from Robot.java.
 */
public class RobotCalibration {
    private enum ActiveTarget { NONE, INTAKE, SHOOTER, SWERVE }

    private final BananaCalibrationAgent calAgent =
        new BananaCalibrationAgent("My2026Robot", RobotBase.isSimulation());
    private ActiveTarget activeTarget = ActiveTarget.NONE;

    // Store references to your robot's real subsystems here:
    // private final IntakeSubsystem intake;
    // private final ShooterSubsystem shooter;

    public RobotCalibration(/* IntakeSubsystem intake, ShooterSubsystem shooter */) {
        // this.intake = intake;
        // this.shooter = shooter;
    }

    /** Starts the NT4 /BananaCal v2 server with the default NetworkTables instance and registers tests. */
    public void init() {
        init(NetworkTableInstance.getDefault());
    }

    /** Starts the NT4 /BananaCal v2 server, binds SafeStop, and registers all team tests. */
    public void init(NetworkTableInstance ntInst) {
        calAgent.startWithDefaultNT4Server(ntInst);
        calAgent.setSafeStopCallback(this::safeStopAll);
        registerTests();
    }

    /** Call every control loop from Robot.robotPeriodic(). */
    public void periodic() {
        calAgent.periodic(
            Timer.getFPGATimestamp(),
            DriverStation.isEnabled() && DriverStation.isTest(),
            DriverStation.isFMSAttached(),
            this::populateSample);
    }

    /** Call from Robot.disabledInit() (and optionally autonomousInit() / teleopInit()). */
    public void disabledInit() {
        calAgent.forceDisarm("Robot disabled");
    }

    public BananaCalibrationAgent getAgent() {
        return calAgent;
    }

    private void safeStopAll() {
        // Stop all calibrated mechanisms immediately on abort, disable, or watchdog timeout.
        // intake.stop();
        // shooter.stop();
    }

    private void populateSample(BananaCalibrationAgent.CalibrationSample outSample) {
        outSample.batteryVoltageV = RobotController.getBatteryVoltage();

        switch (activeTarget) {
            case INTAKE:
                // Populate primary mechanism channels for the active Intake test:
                // outSample.mechCmd.setVoltage(intake.getAppliedVolts());
                // outSample.mechPosSI = intake.getPositionRad();
                // outSample.mechVelSI = intake.getVelocityRadPerSec();
                // outSample.mechCurrentA = intake.getStatorCurrentAmps();
                break;
            case SHOOTER:
                // Populate primary mechanism channels for the active Shooter test:
                break;
            case SWERVE:
                // Populate steerCmds[0..3], driveCmds[0..3], steerPosRad[0..3], drivePosRad[0..3], etc.
                break;
            case NONE:
            default:
                break;
        }
    }

    private void registerTests() {
        // Example 1: Front Intake Roller Step
        BananaCalibrationAgent.TestDescriptor intakeSpec = new BananaCalibrationAgent.TestDescriptor();
        intakeSpec.actionId = "intake_roller_step";
        intakeSpec.displayName = "Intake Roller Step";
        intakeSpec.subsystem = "mechanisms.FrontIntake";
        intakeSpec.targetCategory = "intake";
        intakeSpec.targetMechanism = "FrontIntake";
        intakeSpec.setTestType(BananaCalibrationAgent.LogTestType.INTAKE);
        intakeSpec.description = "Spins intake rollers forward while preserving season soft limits.";
        intakeSpec.purpose = "Fit intake inertia, friction, and damping.";
        intakeSpec.requiredSetup = "Clear intake mouth; robot disabled -> Arm & Run in Test mode.";
        intakeSpec.hazards = "Pinch hazard near intake rollers.";
        intakeSpec.expectedMotionSummary = "Spins FrontIntake rollers forward at commanded voltage.";
        intakeSpec.requiresWheelsOffGround = false;
        Collections.addAll(
            intakeSpec.measuredData,
            "battery_voltage_v",
            "motor_voltage_v",
            "stator_current_a",
            "roller_vel_rad_s");
        intakeSpec.maxDurationS = 4.0;
        intakeSpec.defaultLimits.maxAbsCurrentA = 45.0;
        intakeSpec.args.add(
            BananaCalibrationAgent.ArgSpec.doubleArg(
                "voltage", 6.0, 1.0, 12.0, "V", "Applied step voltage"));
        // Planned run length: 2 s spin-up, then coast for the rest.
        // maxDurationS above is only the hard fault cap.
        intakeSpec.args.add(
            BananaCalibrationAgent.ArgSpec.doubleArg(
                "durationS", 3.0, 0.5, 3.5, "s", "Planned test duration"));

        calAgent.registerTest(intakeSpec, new BananaCalibrationAgent.TestLifecycle() {
            @Override
            public void onStart(Map<String, Object> args, BananaCalibrationAgent.CalibrationSample currentSensors) {
                activeTarget = ActiveTarget.INTAKE;
                // intake.deploy();
            }

            @Override
            public void onPeriodic(
                    double elapsedS,
                    Map<String, Object> args,
                    BananaCalibrationAgent.CalibrationSample currentSensors) {
                double v = ((Number) args.getOrDefault("voltage", 6.0)).doubleValue();
                // Keep your season soft limits & interlocks active:
                // intake.enforceInterlocks();
                // intake.setOpenLoopVoltage(elapsedS < 2.0 ? v : 0.0);
            }

            @Override
            public void onStop() {
                activeTarget = ActiveTarget.NONE;
                // intake.stop();
            }
        });

        // Add additional subsystem tests below (swerve, shooter, arm, elevator, turret, etc.)
    }
}
