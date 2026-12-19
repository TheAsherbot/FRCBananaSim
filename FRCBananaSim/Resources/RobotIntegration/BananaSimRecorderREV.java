package frc.robot.calibration;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;

import java.util.ArrayList;
import java.util.List;

/**
 * Optional REVLib one-liner adapters for BananaSimRecorder. Java mirror of
 * BananaSimRecorderREV.h.
 *
 * <pre>
 * BananaSimRecorderREV.addRoller(rec, "Intake", spark);
 * // Two motors on one mechanism: leader + follower(s), registered once.
 * BananaSimRecorderREV.addElevator(rec, "Elevator", leadSpark, new FollowerMotor(followSpark));
 * // Follower mounted opposed (inverted vs leader): mark it opposed so its
 * // signed stator current adds instead of cancelling the leader's.
 * BananaSimRecorderREV.addElevator(rec, "Elevator", leadSpark, new FollowerMotor(followSpark, true));
 * </pre>
 *
 * <p>Each adapter registers the mechanism with the recorder plus a
 * main-thread refresh hook: motor/encoder/closed-loop values are
 * snapshotted in update() (main thread), and the sampled getter only copies
 * that snapshot, so enableHighRate() getters never touch REVLib APIs off
 * the main thread.
 *
 * <p>Applied volts are getAppliedOutput() * getBusVoltage(). Stator current
 * is getOutputCurrent(). REV controllers do not report a direct
 * supply-current measurement, so supplyA streams NaN rather than an
 * estimate dressed up as a measurement. Units: encoder position streams as
 * raw MOTOR rotations and velocity as motor rotations/s (RPM / 60), tagged
 * unitKind="motorRotations"; position setpoints stream in motor rotations
 * and velocity setpoints in motor rotations/s. There are no gearing/drum
 * numbers to type here: CalibrationConfigurator converts to mechanism SI
 * using the sidecar gearRatio (and drumRadius_m for elevators). That means
 * the encoder must report motor rotations: leave position/velocity
 * conversion factors at 1, or the desktop would divide by the gear ratio a
 * second time.
 *
 * <p>Requires REVLib 2026. Register before start(), like the core calls.
 * SparkMax and SparkFlex both work (both are SparkBase).
 */
public final class BananaSimRecorderREV {
  private BananaSimRecorderREV() {}

  /**
   * No gearing/drum options on purpose: the adapter streams raw motor
   * rotations and the desktop converts to mechanism SI from the sidecar.
   * The two options left are robot-side wiring/zero knowledge: where the
   * encoder zero sits, and its sign.
   */
  public static final class MotorOptions {
    /** Added to streamed position, motor rotations. */
    public double positionOffsetRot = 0.0;
    /** Flip position/velocity/setpoint sign. */
    public boolean invertPosition = false;

    public MotorOptions() {}

    public MotorOptions withPositionOffsetRot(double offsetRot) {
      this.positionOffsetRot = offsetRot;
      return this;
    }

    public MotorOptions withInvertPosition(boolean invert) {
      this.invertPosition = invert;
      return this;
    }
  }

  /**
   * One follower motor on the same mechanism as the leader passed to add*.
   * Register the mechanism ONCE under its sidecar name with the leader plus
   * every follower. Position/velocity/appliedVolts/command come from the
   * leader only. Stator and supply current are SUMMED over leader +
   * followers (NaN samples skipped, all-NaN stays NaN; REV supply is NaN
   * per motor, so the summed supply stays NaN). Set opposed when the
   * follower is mounted/inverted opposite the leader so its signed stator
   * current is flipped before summing; supply current is never flipped.
   * The sidecar mechanism should list every controller.
   */
  public static final class FollowerMotor {
    public final SparkBase motor;
    public final boolean opposed;

    public FollowerMotor(SparkBase motor) {
      this(motor, false);
    }

    public FollowerMotor(SparkBase motor, boolean opposed) {
      this.motor = motor;
      this.opposed = opposed;
    }
  }

  private static double motorPosition(double rotations, MotorOptions opt) {
    return (opt.invertPosition ? -rotations : rotations) + opt.positionOffsetRot;
  }

  private static double motorVelocityFromRpm(double rpm, MotorOptions opt) {
    double rps = rpm / 60.0;
    return opt.invertPosition ? -rps : rps;
  }

  /** Main-thread-refreshed snapshot of one REV motor. */
  private static final class CachedMotor {
    private final SparkBase motor;
    private final MotorOptions options;
    private final List<CachedMotor> followers = new ArrayList<>();
    private final List<Boolean> followerOpposed = new ArrayList<>();
    private BananaSimRecorder.MechSample snapshot = new BananaSimRecorder.MechSample();

    CachedMotor(SparkBase motor, MotorOptions options) {
      this.motor = motor;
      this.options = options;
    }

    void addFollower(CachedMotor follower, boolean opposed) {
      followers.add(follower);
      followerOpposed.add(opposed);
    }

    synchronized void refresh() {
      BananaSimRecorder.MechSample sample = new BananaSimRecorder.MechSample();
      sample.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
      sample.statorCurrentA = motor.getOutputCurrent();
      sample.supplyCurrentA = Double.NaN;
      RelativeEncoder encoder = motor.getEncoder();
      sample.position = motorPosition(encoder.getPosition(), options);
      sample.velocity = motorVelocityFromRpm(encoder.getVelocity(), options);
      sample.command = readAppliedCommand();
      for (int i = 0; i < followers.size(); i++) {
        followers.get(i).refresh();
        BananaSimRecorder.MechSample f = followers.get(i).snapshot();
        sample.statorCurrentA = addFinite(
            sample.statorCurrentA, followerOpposed.get(i) ? -f.statorCurrentA : f.statorCurrentA);
        sample.supplyCurrentA = addFinite(sample.supplyCurrentA, f.supplyCurrentA);
      }
      snapshot = sample;
    }

    synchronized BananaSimRecorder.MechSample snapshot() {
      return snapshot.copy();
    }

    private static double addFinite(double total, double value) {
      if (!Double.isFinite(value)) {
        return total;
      }
      return Double.isFinite(total) ? total + value : value;
    }

    private BananaSimRecorder.MotorCommand readAppliedCommand() {
      SparkClosedLoopController controller = motor.getClosedLoopController();
      double setpoint = controller.getSetpoint();
      SparkBase.ControlType controlType = controller.getControlType();
      switch (controlType) {
        case kDutyCycle:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.DUTY_CYCLE, setpoint);
        case kVoltage:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.VOLTAGE, setpoint);
        case kCurrent:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.TORQUE_CURRENT, setpoint);
        case kPosition:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.POSITION_VOLTAGE, motorPosition(setpoint, options));
        case kVelocity:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.VELOCITY_VOLTAGE,
              motorVelocityFromRpm(setpoint, options));
        case kMAXMotionPositionControl:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.MOTION_MAGIC, motorPosition(setpoint, options));
        case kMAXMotionVelocityControl:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.VELOCITY_VOLTAGE,
              motorVelocityFromRpm(setpoint, options));
        default:
          return new BananaSimRecorder.MotorCommand(
              BananaSimRecorder.ControlMode.OTHER, setpoint);
      }
    }
  }

  private static CachedMotor makeCached(
      SparkBase motor, MotorOptions options, FollowerMotor[] followers) {
    CachedMotor cached = new CachedMotor(motor, options);
    if (followers != null) {
      for (FollowerMotor follower : followers) {
        if (follower != null && follower.motor != null && follower.motor != motor) {
          cached.addFollower(
              new CachedMotor(follower.motor, new MotorOptions()), follower.opposed);
        }
      }
    }
    return cached;
  }

  private interface SingleAdder {
    void add(BananaSimRecorder rec, String name, java.util.function.Supplier<BananaSimRecorder.MechSample> fn);
  }

  private static void addSingle(
      BananaSimRecorder rec, String name, SparkBase motor, MotorOptions options,
      FollowerMotor[] followers, SingleAdder adder) {
    CachedMotor cached = makeCached(motor, options, followers);
    adder.add(rec, name, cached::snapshot);
    if (!rec.isStarted()) {
      rec.addMainThreadUpdateHook(cached::refresh);
    }
  }

  private interface PairAdder {
    void add(BananaSimRecorder rec, String name, java.util.function.Supplier<BananaSimRecorder.MechSample[]> fn);
  }

  private static void addPair(
      BananaSimRecorder rec, String name, SparkBase motorA, SparkBase motorB,
      MotorOptions optionsA, MotorOptions optionsB,
      FollowerMotor[] followersA, FollowerMotor[] followersB, PairAdder adder) {
    CachedMotor cachedA = makeCached(motorA, optionsA, followersA);
    CachedMotor cachedB = makeCached(motorB, optionsB, followersB);
    adder.add(rec, name,
        () -> new BananaSimRecorder.MechSample[] {cachedA.snapshot(), cachedB.snapshot()});
    if (!rec.isStarted()) {
      rec.addMainThreadUpdateHook(() -> {
        cachedA.refresh();
        cachedB.refresh();
      });
    }
  }

  public static void addElevator(BananaSimRecorder rec, String name, SparkBase motor) {
    addElevator(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addElevator(
      BananaSimRecorder rec, String name, SparkBase motor, FollowerMotor... followers) {
    addElevator(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addElevator(
      BananaSimRecorder rec, String name, SparkBase motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addElevator(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addArm(BananaSimRecorder rec, String name, SparkBase motor) {
    addArm(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addArm(
      BananaSimRecorder rec, String name, SparkBase motor, FollowerMotor... followers) {
    addArm(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addArm(
      BananaSimRecorder rec, String name, SparkBase motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addArm(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addFlywheel(BananaSimRecorder rec, String name, SparkBase motor) {
    addFlywheel(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addFlywheel(
      BananaSimRecorder rec, String name, SparkBase motor, FollowerMotor... followers) {
    addFlywheel(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addFlywheel(
      BananaSimRecorder rec, String name, SparkBase motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addFlywheel(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addRoller(BananaSimRecorder rec, String name, SparkBase motor) {
    addRoller(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addRoller(
      BananaSimRecorder rec, String name, SparkBase motor, FollowerMotor... followers) {
    addRoller(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addRoller(
      BananaSimRecorder rec, String name, SparkBase motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addRoller(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addDifferential(
      BananaSimRecorder rec, String name, SparkBase motorA, SparkBase motorB) {
    addDifferential(rec, name, motorA, motorB,
        new MotorOptions(), new MotorOptions(), new FollowerMotor[0], new FollowerMotor[0]);
  }

  public static void addDifferential(
      BananaSimRecorder rec, String name, SparkBase motorA, SparkBase motorB,
      MotorOptions optionsA, MotorOptions optionsB,
      FollowerMotor[] followersA, FollowerMotor[] followersB) {
    addPair(rec, name, motorA, motorB, optionsA, optionsB, followersA, followersB,
        (r, n, fn) -> r.addDifferential(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addCoupling(
      BananaSimRecorder rec, String name, SparkBase motorA, SparkBase motorB) {
    addCoupling(rec, name, motorA, motorB,
        new MotorOptions(), new MotorOptions(), new FollowerMotor[0], new FollowerMotor[0]);
  }

  public static void addCoupling(
      BananaSimRecorder rec, String name, SparkBase motorA, SparkBase motorB,
      MotorOptions optionsA, MotorOptions optionsB,
      FollowerMotor[] followersA, FollowerMotor[] followersB) {
    addPair(rec, name, motorA, motorB, optionsA, optionsB, followersA, followersB,
        (r, n, fn) -> r.addCoupling(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }
}
