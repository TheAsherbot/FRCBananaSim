package frc.robot.calibration;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringTopic;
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
 * pass {@link SwerveHooks} that call your drivetrain module, and call {@link #init()},
 * {@link #periodic()}, and {@link #disabledInit()} from Robot.java. The default swerve
 * calibration test (sequence, args, safety limits, sample logging) is already implemented;
 * the hooks are the only team-specific part. See Docs/RobotIntegration.md for a CTRE example.
 */
public class RobotCalibration {
    /** Snapshot your drivetrain fills in for the swerve test. Module order: FL, FR, BL, BR. */
    public static final class SwerveState {
        public final double[] steerVolts = new double[4];
        public final double[] driveVolts = new double[4];
        public final double[] steerPosRad = new double[4];
        public final double[] steerVelRadps = new double[4];
        public final double[] steerCurrentA = new double[4];
        public final double[] drivePosRad = new double[4];
        public final double[] driveVelRadps = new double[4];
        public final double[] driveCurrentA = new double[4];
        public double chassisX_m;
        public double chassisY_m;
        public double chassisYawRad;
        public double chassisVxMps;
        public double chassisVyMps;
        public double chassisOmegaRadps;
    }

    /**
     * The only team-specific wiring for the default swerve test. drive() must call your
     * drivetrain module's normal robot-relative drive function (clamps/interlocks intact),
     * never raw motors. stop() is optional; without it, drive(0, 0, 0) is used.
     */
    public interface SwerveHooks {
        void drive(double vxMps, double vyMps, double omegaRadps);

        default void stop() {
            drive(0.0, 0.0, 0.0);
        }

        void readState(SwerveState outState);
    }

    private enum ActiveTarget { NONE, INTAKE, SHOOTER, SWERVE }

    // Fixed excitation sequence: settle, drive fwd/back, strafe, rotate both
    // ways, with stop/coast gaps so steer scrub and coast-down are observable.
    // Each row: {durationS, vxScale, vyScale, omegaScale}
    private static final double[][] SWERVE_PHASES = {
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 1.0, 0.0, 0.0},
        {0.5, 0.0, 0.0, 0.0},
        {2.0, -1.0, 0.0, 0.0},
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.7, 0.0},
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.0, 1.0},
        {0.5, 0.0, 0.0, 0.0},
        {2.0, 0.0, 0.0, -1.0},
        {1.0, 0.0, 0.0, 0.0},
    };
    private static final double SWERVE_SEQUENCE_S = 13.5;

    // Steer-step sequence: sharp 90-degree module target steps (forward ->
    // strafe -> back -> strafe, twice) at low speed, no ramping, so steer
    // inertia/scrub are excited the way a teleop direction snap excites them.
    // Each row: {durationS, vxScale, vyScale}
    private static final double[][] STEER_STEP_PHASES = {
        {0.5, 0.0, 0.0},
        {1.25, 1.0, 0.0},
        {1.25, 0.0, 1.0},
        {1.25, -1.0, 0.0},
        {1.25, 0.0, -1.0},
        {1.25, 1.0, 0.0},
        {1.25, 0.0, 1.0},
        {1.25, -1.0, 0.0},
        {1.25, 0.0, -1.0},
        {1.0, 0.0, 0.0},
    };
    private static final double STEER_STEP_SEQUENCE_S = 11.5;

    private final BananaCalibrationAgent calAgent =
        new BananaCalibrationAgent("My2026Robot", RobotBase.isSimulation());
    private ActiveTarget activeTarget = ActiveTarget.NONE;
    private NetworkTableInstance ntInst;
    private StringPublisher limelightReportPub;
    private double llSumCl, llSumTl, llLastTl = -1.0;
    private int llSamples, llFrames;

    // Store references to your robot's real subsystems here:
    // private final IntakeSubsystem intake;
    // private final ShooterSubsystem shooter;

    private final SwerveHooks swerveHooks;

    public RobotCalibration() {
        this(null);
    }

    public RobotCalibration(SwerveHooks swerveHooks /* , IntakeSubsystem intake, ShooterSubsystem shooter */) {
        this.swerveHooks = swerveHooks;
        // this.intake = intake;
        // this.shooter = shooter;
    }

    /** Starts the NT4 /BananaCal v2 server with the default NetworkTables instance and registers tests. */
    public void init() {
        init(NetworkTableInstance.getDefault());
    }

    /** Starts the NT4 /BananaCal v2 server, binds SafeStop, and registers all team tests. */
    public void init(NetworkTableInstance ntInst) {
        this.ntInst = ntInst;
        StringTopic reportTopic = ntInst.getStringTopic("/BananaCal/LimelightReport");
        limelightReportPub = reportTopic.publish();
        reportTopic.setRetained(true);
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
        if (swerveHooks != null) {
            swerveHooks.stop();
        }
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
            case SWERVE: {
                SwerveState swerve = new SwerveState();
                if (swerveHooks != null) {
                    swerveHooks.readState(swerve);
                }
                outSample.totalCurrentA = 0.0;
                for (int i = 0; i < 4; i++) {
                    outSample.steerCmds[i].setVoltage(swerve.steerVolts[i]);
                    outSample.driveCmds[i].setVoltage(swerve.driveVolts[i]);
                    outSample.steerPosRad[i] = swerve.steerPosRad[i];
                    outSample.steerVelRadps[i] = swerve.steerVelRadps[i];
                    outSample.steerCurrentA[i] = swerve.steerCurrentA[i];
                    outSample.drivePosRad[i] = swerve.drivePosRad[i];
                    outSample.driveVelRadps[i] = swerve.driveVelRadps[i];
                    outSample.driveCurrentA[i] = swerve.driveCurrentA[i];
                    outSample.totalCurrentA +=
                        Math.abs(swerve.steerCurrentA[i]) + Math.abs(swerve.driveCurrentA[i]);
                }
                outSample.chassisX_m = swerve.chassisX_m;
                outSample.chassisY_m = swerve.chassisY_m;
                outSample.chassisYawRad = swerve.chassisYawRad;
                outSample.chassisVxMps = swerve.chassisVxMps;
                outSample.chassisVyMps = swerve.chassisVyMps;
                outSample.chassisOmegaRadps = swerve.chassisOmegaRadps;
                break;
            }
            case NONE:
            default:
                break;
        }
    }

    private void registerSwerveTest() {
        if (swerveHooks == null) {
            return; // No drivetrain wired: do not offer a test that cannot move or log.
        }

        BananaCalibrationAgent.TestDescriptor spec = new BananaCalibrationAgent.TestDescriptor();
        spec.actionId = "swerve_calibration";
        spec.displayName = "Swerve Calibration";
        spec.subsystem = "swerve";
        spec.targetCategory = "swerve";
        spec.targetMechanism = "SwerveDrive";
        spec.stageLabel = "Swerve";
        spec.setTestType(BananaCalibrationAgent.LogTestType.FULL_SWERVE);
        spec.description =
            "Default swerve excitation: drive forward/back, strafe, and rotate both ways "
                + "through your drivetrain module, with coast gaps between phases.";
        spec.purpose =
            "Fit steer inertia/scrub, drive friction, tire grip, and rolling resistance.";
        spec.requiredSetup = "Robot on carpet with about 3 m x 3 m clear. Wheels on the ground.";
        spec.hazards = "Robot drives and rotates on its own; keep the area clear.";
        spec.expectedMotionSummary =
            "13.5 s: settle, forward, coast, backward, coast, strafe, coast, "
                + "rotate CCW, coast, rotate CW, coast.";
        Collections.addAll(
            spec.measuredData,
            "steer_cmd_volts", "drive_cmd_volts", "steer_pos_rad", "steer_vel_rad_s",
            "drive_pos_rad", "drive_vel_rad_s", "steer_current_a", "drive_current_a",
            "chassis_pose", "chassis_velocity", "battery_voltage_v");
        spec.minDurationS = SWERVE_SEQUENCE_S;
        spec.maxDurationS = 20.0;
        spec.defaultLimits.maxAbsCurrentA = 180.0;
        spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg(
            "driveSpeedMps", 1.0, 0.2, 2.5, "m/s", "Translation speed for drive/strafe phases"));
        spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg(
            "rotationRadps", 1.0, 0.2, 3.0, "rad/s", "Rotation speed for rotate phases"));
        spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg(
            "heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout"));

        calAgent.registerTest(spec, new BananaCalibrationAgent.TestLifecycle() {
            @Override
            public void onStart(Map<String, Object> args, BananaCalibrationAgent.CalibrationSample currentSensors) {
                activeTarget = ActiveTarget.SWERVE;
                swerveHooks.drive(0.0, 0.0, 0.0);
            }

            @Override
            public void onPeriodic(
                    double elapsedS,
                    Map<String, Object> args,
                    BananaCalibrationAgent.CalibrationSample currentSensors) {
                double driveSpeed = BananaCalibrationAgent.getDouble(args, "driveSpeedMps", 1.0);
                double rotation = BananaCalibrationAgent.getDouble(args, "rotationRadps", 1.0);
                double[] cmd = swerveCommandForTime(elapsedS, driveSpeed, rotation);
                swerveHooks.drive(cmd[0], cmd[1], cmd[2]);
            }

            @Override
            public boolean isDone(
                    double elapsedS,
                    Map<String, Object> args,
                    BananaCalibrationAgent.CalibrationSample currentSensors) {
                return elapsedS >= SWERVE_SEQUENCE_S;
            }

            @Override
            public void onStop() {
                activeTarget = ActiveTarget.NONE;
                safeStopAll();
            }
        });
    }

    private static double[] swerveCommandForTime(double t, double driveSpeedMps, double rotationRadps) {
        double phaseStart = 0.0;
        for (double[] phase : SWERVE_PHASES) {
            if (t < phaseStart + phase[0]) {
                double phaseT = t - phaseStart;
                // Smoothstep ramp at both edges of each motion phase.
                double edge = Math.min(1.0, Math.min(phaseT / 0.3, (phase[0] - phaseT) / 0.3));
                double ramp = edge <= 0.0 ? 0.0 : edge * edge * (3.0 - 2.0 * edge);
                return new double[] {
                    phase[1] * driveSpeedMps * ramp,
                    phase[2] * driveSpeedMps * ramp,
                    phase[3] * rotationRadps * ramp
                };
            }
            phaseStart += phase[0];
        }
        return new double[] {0.0, 0.0, 0.0};
    }

    private void registerSteerStepTest() {
        if (swerveHooks == null) {
            return;
        }

        BananaCalibrationAgent.TestDescriptor spec = new BananaCalibrationAgent.TestDescriptor();
        spec.actionId = "swerve_steer_step";
        spec.displayName = "Swerve Steer Step (Overshoot)";
        spec.subsystem = "swerve";
        spec.targetCategory = "swerve";
        spec.targetMechanism = "SwerveDrive";
        spec.stageLabel = "Swerve";
        spec.setTestType(BananaCalibrationAgent.LogTestType.STEER_SCRUB);
        spec.description =
            "If your sim modules overshoot or steer much faster than the real robot, run this prebuilt test on the real robot and fit it in CalibrationConfigurator: the fitted steer inertia, scrub, and friction values let you fix BananaSim's steer values to match your modules. It does not tune your robot PID, and it cannot remove overshoot caused by Phoenix sim's 20 ms voltage hold.";
        spec.purpose =
            "Isolate steer azimuth inertia, carpet scrub, and bearing friction from "
                + "sharp 90-degree module target steps under load.";
        spec.requiredSetup = "Robot on carpet with about 2 m x 2 m clear. Wheels on the ground.";
        spec.hazards = "Robot steps between drive directions on its own; keep the area clear.";
        spec.expectedMotionSummary =
            "11.5 s: settle, then forward/strafe/back/strafe direction steps twice "
                + "at low speed with no ramping, then coast.";
        Collections.addAll(
            spec.measuredData,
            "steer_cmd_volts", "drive_cmd_volts", "steer_pos_rad", "steer_vel_rad_s",
            "drive_pos_rad", "drive_vel_rad_s", "steer_current_a", "drive_current_a",
            "chassis_pose", "chassis_velocity", "battery_voltage_v");
        spec.minDurationS = STEER_STEP_SEQUENCE_S;
        spec.maxDurationS = 20.0;
        spec.defaultLimits.maxAbsCurrentA = 180.0;
        spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg(
            "driveSpeedMps", 0.6, 0.2, 1.5, "m/s", "Translation speed during direction steps"));
        spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg(
            "heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout"));

        calAgent.registerTest(spec, new BananaCalibrationAgent.TestLifecycle() {
            @Override
            public void onStart(Map<String, Object> args, BananaCalibrationAgent.CalibrationSample currentSensors) {
                activeTarget = ActiveTarget.SWERVE;
                swerveHooks.drive(0.0, 0.0, 0.0);
            }

            @Override
            public void onPeriodic(
                    double elapsedS,
                    Map<String, Object> args,
                    BananaCalibrationAgent.CalibrationSample currentSensors) {
                double driveSpeed = BananaCalibrationAgent.getDouble(args, "driveSpeedMps", 0.6);
                double[] cmd = steerStepCommandForTime(elapsedS, driveSpeed);
                swerveHooks.drive(cmd[0], cmd[1], 0.0);
            }

            @Override
            public boolean isDone(
                    double elapsedS,
                    Map<String, Object> args,
                    BananaCalibrationAgent.CalibrationSample currentSensors) {
                return elapsedS >= STEER_STEP_SEQUENCE_S;
            }

            @Override
            public void onStop() {
                activeTarget = ActiveTarget.NONE;
                safeStopAll();
            }
        });
    }

    private static double[] steerStepCommandForTime(double t, double driveSpeedMps) {
        double phaseStart = 0.0;
        for (double[] phase : STEER_STEP_PHASES) {
            if (t < phaseStart + phase[0]) {
                return new double[] {phase[1] * driveSpeedMps, phase[2] * driveSpeedMps};
            }
            phaseStart += phase[0];
        }
        return new double[] {0.0, 0.0};
    }

    private void registerLimelightReportTest() {
        // Default Limelight calibration report: no motion, no raw motors. Samples
        // cl/tl from the camera NT table, estimates FPS from tl updates, publishes
        // JSON to /BananaCal/LimelightReport. Lens cal is REST-fetched by calibrator.
        BananaCalibrationAgent.TestDescriptor spec = new BananaCalibrationAgent.TestDescriptor();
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
        Collections.addAll(spec.measuredData, "limelight_fps", "limelight_cl_ms", "limelight_tl_ms", "limelight_tv");
        spec.minDurationS = 2.0;
        spec.maxDurationS = 30.0;
        spec.args.add(BananaCalibrationAgent.ArgSpec.stringArg("tableName", "limelight", "NT table of the camera"));
        spec.args.add(BananaCalibrationAgent.ArgSpec.stringArg("host", "limelight.local", "Camera host/IP for REST cal fetch"));
        spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg("durationS", 10.0, 2.0, 30.0, "s", "Sampling duration"));
        spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg("heartbeatTimeoutS", 0.5, 0.1, 2.0, "s", "Watchdog timeout"));
        calAgent.registerTest(spec, new BananaCalibrationAgent.TestLifecycle() {
            @Override public void onStart(Map<String, Object> args, BananaCalibrationAgent.CalibrationSample s) {
                llSumCl = llSumTl = 0.0; llLastTl = -1.0; llSamples = llFrames = 0;
            }
            @Override public void onPeriodic(double elapsedS, Map<String, Object> args, BananaCalibrationAgent.CalibrationSample s) {
                var table = ntInst.getTable(BananaCalibrationAgent.getString(args, "tableName", "limelight"));
                double cl = table.getEntry("cl").getDouble(0.0);
                double tl = table.getEntry("tl").getDouble(0.0);
                if (cl > 0.0 || tl > 0.0) {
                    llSumCl += cl; llSumTl += tl; llSamples++;
                    if (tl != llLastTl) { llFrames++; llLastTl = tl; }
                }
            }
            @Override public boolean isDone(double elapsedS, Map<String, Object> args, BananaCalibrationAgent.CalibrationSample s) {
                double dur = BananaCalibrationAgent.getDouble(args, "durationS", 10.0);
                if (elapsedS < dur) return false;
                String table = BananaCalibrationAgent.getString(args, "tableName", "limelight");
                String host = BananaCalibrationAgent.getString(args, "host", "limelight.local");
                double n = Math.max(1, llSamples);
                String json = String.format(java.util.Locale.US,
                    "{\"table\":\"%s\",\"host\":\"%s\",\"fps\":%.3f,\"cl\":%.3f,\"tl\":%.3f,\"samples\":%d,\"calFetchUrl\":\"http://%s:5807/cal-file\"}",
                    table, host, dur > 0 ? llFrames / dur : 0.0, llSumCl / n, llSumTl / n, llSamples, host);
                if (limelightReportPub != null) limelightReportPub.set(json);
                return true;
            }
            @Override public void onStop() { safeStopAll(); }
        });
    }

    private void registerTests() {
        registerSwerveTest();
        registerSteerStepTest();
        registerLimelightReportTest();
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
