package frc.robot.calibration;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;

import edu.wpi.first.units.Units;

import java.util.ArrayList;
import java.util.List;

/**
 * Optional Phoenix 6 one-liner adapters for BananaSimRecorder. Java mirror
 * of BananaSimRecorderCTRE.h.
 *
 * <pre>
 * BananaSimRecorderCTRE.addSwerve(rec, "Swerve", drivetrain);
 * BananaSimRecorderCTRE.addElevator(rec, "Elevator", talon);
 * // Two motors on one mechanism: leader + follower(s), registered once.
 * BananaSimRecorderCTRE.addArm(rec, "IntakePivot", leftPivot, new FollowerMotor(rightPivot));
 * // Follower mounted opposed (inverted vs leader): mark it opposed so its
 * // signed stator current adds instead of cancelling the leader's.
 * BananaSimRecorderCTRE.addArm(rec, "IntakePivot", leftPivot, new FollowerMotor(rightPivot, true));
 * </pre>
 *
 * <p>Each adapter registers the mechanism with the recorder plus a
 * main-thread refresh hook: status signals are refreshed and the applied
 * control request is snapshotted in update() (main thread), and the sampled
 * getter only copies that snapshot, so enableHighRate() getters never touch
 * Phoenix APIs off the main thread. Consequence: at high rate, CTRE channels
 * update at the main-loop rate and repeat between refreshes.
 *
 * <p>Units: position/velocity and position/velocity setpoint demands stream
 * as raw MOTOR rotations (rotations/s for velocity), tagged
 * unitKind="motorRotations". There are no gearing/drum numbers to type here:
 * CalibrationConfigurator converts to mechanism SI using the sidecar
 * gearRatio (and drumRadius_m for elevators). That means the Talon must
 * report motor rotations: do NOT set SensorToMechanismRatio (or set it to
 * 1), or the desktop would divide by the gear ratio a second time.
 * addSwerve is the exception: the CTRE swerve API configures
 * SensorToMechanismRatio itself, so it reads the rotor signals
 * (getRotorPosition/getRotorVelocity) instead -- see its comment for the
 * setpoint-demand consequence.
 *
 * <p>Requires Phoenix 6 2026. Register before start(), like the core calls.
 */
public final class BananaSimRecorderCTRE {
  private BananaSimRecorderCTRE() {}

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
   * every follower -- never register a follower as its own mechanism.
   * Position/velocity/appliedVolts/command come from the leader only.
   * Stator and supply current are SUMMED over leader + followers (NaN
   * samples skipped, all-NaN stays NaN). Set opposed when the follower is
   * mounted/inverted opposite the leader so its signed stator current is
   * flipped before summing; supply current is never flipped. The sidecar
   * mechanism should list every controller.
   */
  public static final class FollowerMotor {
    public final CoreTalonFX motor;
    public final boolean opposed;

    public FollowerMotor(CoreTalonFX motor) {
      this(motor, false);
    }

    public FollowerMotor(CoreTalonFX motor, boolean opposed) {
      this.motor = motor;
      this.opposed = opposed;
    }
  }

  private static double motorPosition(double rotations, MotorOptions opt) {
    return (opt.invertPosition ? -rotations : rotations) + opt.positionOffsetRot;
  }

  private static double motorVelocity(double rps, MotorOptions opt) {
    return opt.invertPosition ? -rps : rps;
  }

  /** Main-thread-refreshed snapshot of one Phoenix motor. */
  private static final class CachedMotor {
    private final CoreTalonFX motor;
    private final MotorOptions options;
    private final boolean rotorUnits;
    private final List<CachedMotor> followers = new ArrayList<>();
    private final List<Boolean> followerOpposed = new ArrayList<>();
    private BananaSimRecorder.MechSample snapshot = new BananaSimRecorder.MechSample();

    CachedMotor(CoreTalonFX motor, MotorOptions options, boolean rotorUnits) {
      this.motor = motor;
      this.options = options;
      this.rotorUnits = rotorUnits;
    }

    void addFollower(CachedMotor follower, boolean opposed) {
      followers.add(follower);
      followerOpposed.add(opposed);
    }

    synchronized void refresh() {
      BananaSimRecorder.MechSample sample = new BananaSimRecorder.MechSample();
      StatusSignal<?> voltage = motor.getMotorVoltage();
      StatusSignal<?> stator = motor.getStatorCurrent();
      StatusSignal<?> supply = motor.getSupplyCurrent();
      StatusSignal<?> position = rotorUnits ? motor.getRotorPosition() : motor.getPosition();
      StatusSignal<?> velocity = rotorUnits ? motor.getRotorVelocity() : motor.getVelocity();
      voltage.refresh();
      stator.refresh();
      supply.refresh();
      position.refresh();
      velocity.refresh();
      sample.appliedVolts = voltage.getValueAsDouble();
      sample.statorCurrentA = stator.getValueAsDouble();
      sample.supplyCurrentA = supply.getValueAsDouble();
      sample.position = motorPosition(position.getValueAsDouble(), options);
      sample.velocity = motorVelocity(velocity.getValueAsDouble(), options);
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
      ControlRequest request = motor.getAppliedControl();
      if (request instanceof VoltageOut) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.VOLTAGE,
            ((VoltageOut) request).Output.in(Units.Volts));
      }
      if (request instanceof DutyCycleOut) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.DUTY_CYCLE, ((DutyCycleOut) request).Output);
      }
      if (request instanceof TorqueCurrentFOC) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.TORQUE_CURRENT,
            ((TorqueCurrentFOC) request).Output.in(Units.Amps));
      }
      double nan = Double.NaN;
      if (request instanceof PositionVoltage) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.POSITION_VOLTAGE,
            rotorUnits ? nan
                : motorPosition(((PositionVoltage) request).Position.in(Units.Rotations), options));
      }
      if (request instanceof PositionDutyCycle) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.POSITION_VOLTAGE,
            rotorUnits ? nan
                : motorPosition(
                    ((PositionDutyCycle) request).Position.in(Units.Rotations), options));
      }
      if (request instanceof VelocityVoltage) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.VELOCITY_VOLTAGE,
            rotorUnits ? nan
                : motorVelocity(
                    ((VelocityVoltage) request).Velocity.in(Units.RotationsPerSecond), options));
      }
      if (request instanceof VelocityDutyCycle) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.VELOCITY_VOLTAGE,
            rotorUnits ? nan
                : motorVelocity(
                    ((VelocityDutyCycle) request).Velocity.in(Units.RotationsPerSecond), options));
      }
      if (request instanceof MotionMagicVoltage) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.MOTION_MAGIC,
            rotorUnits ? nan
                : motorPosition(
                    ((MotionMagicVoltage) request).Position.in(Units.Rotations), options));
      }
      if (request instanceof MotionMagicDutyCycle) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.MOTION_MAGIC,
            rotorUnits ? nan
                : motorPosition(
                    ((MotionMagicDutyCycle) request).Position.in(Units.Rotations), options));
      }
      if (request instanceof MotionMagicExpoVoltage) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.MOTION_MAGIC,
            rotorUnits ? nan
                : motorPosition(
                    ((MotionMagicExpoVoltage) request).Position.in(Units.Rotations), options));
      }
      if (request instanceof MotionMagicExpoDutyCycle) {
        return new BananaSimRecorder.MotorCommand(
            BananaSimRecorder.ControlMode.MOTION_MAGIC,
            rotorUnits ? nan
                : motorPosition(
                    ((MotionMagicExpoDutyCycle) request).Position.in(Units.Rotations), options));
      }
      return new BananaSimRecorder.MotorCommand(BananaSimRecorder.ControlMode.OTHER, 0.0);
    }
  }

  private static CachedMotor makeCached(
      CoreTalonFX motor, MotorOptions options, FollowerMotor[] followers) {
    CachedMotor cached = new CachedMotor(motor, options, false);
    if (followers != null) {
      for (FollowerMotor follower : followers) {
        if (follower != null && follower.motor != null && follower.motor != motor) {
          cached.addFollower(
              new CachedMotor(follower.motor, new MotorOptions(), false), follower.opposed);
        }
      }
    }
    return cached;
  }

  private interface SingleAdder {
    void add(BananaSimRecorder rec, String name, java.util.function.Supplier<BananaSimRecorder.MechSample> fn);
  }

  private static void addSingle(
      BananaSimRecorder rec, String name, CoreTalonFX motor, MotorOptions options,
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
      BananaSimRecorder rec, String name, CoreTalonFX motorA, CoreTalonFX motorB,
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

  public static void addElevator(BananaSimRecorder rec, String name, CoreTalonFX motor) {
    addElevator(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addElevator(
      BananaSimRecorder rec, String name, CoreTalonFX motor, FollowerMotor... followers) {
    addElevator(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addElevator(
      BananaSimRecorder rec, String name, CoreTalonFX motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addElevator(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addArm(BananaSimRecorder rec, String name, CoreTalonFX motor) {
    addArm(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addArm(
      BananaSimRecorder rec, String name, CoreTalonFX motor, FollowerMotor... followers) {
    addArm(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addArm(
      BananaSimRecorder rec, String name, CoreTalonFX motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addArm(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addFlywheel(BananaSimRecorder rec, String name, CoreTalonFX motor) {
    addFlywheel(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addFlywheel(
      BananaSimRecorder rec, String name, CoreTalonFX motor, FollowerMotor... followers) {
    addFlywheel(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addFlywheel(
      BananaSimRecorder rec, String name, CoreTalonFX motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addFlywheel(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addRoller(BananaSimRecorder rec, String name, CoreTalonFX motor) {
    addRoller(rec, name, motor, new MotorOptions(), new FollowerMotor[0]);
  }

  public static void addRoller(
      BananaSimRecorder rec, String name, CoreTalonFX motor, FollowerMotor... followers) {
    addRoller(rec, name, motor, new MotorOptions(), followers);
  }

  public static void addRoller(
      BananaSimRecorder rec, String name, CoreTalonFX motor,
      MotorOptions options, FollowerMotor... followers) {
    addSingle(rec, name, motor, options, followers,
        (r, n, fn) -> r.addRoller(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addDifferential(
      BananaSimRecorder rec, String name, CoreTalonFX motorA, CoreTalonFX motorB) {
    addDifferential(rec, name, motorA, motorB,
        new MotorOptions(), new MotorOptions(), new FollowerMotor[0], new FollowerMotor[0]);
  }

  public static void addDifferential(
      BananaSimRecorder rec, String name, CoreTalonFX motorA, CoreTalonFX motorB,
      MotorOptions optionsA, MotorOptions optionsB,
      FollowerMotor[] followersA, FollowerMotor[] followersB) {
    addPair(rec, name, motorA, motorB, optionsA, optionsB, followersA, followersB,
        (r, n, fn) -> r.addDifferential(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  public static void addCoupling(
      BananaSimRecorder rec, String name, CoreTalonFX motorA, CoreTalonFX motorB) {
    addCoupling(rec, name, motorA, motorB,
        new MotorOptions(), new MotorOptions(), new FollowerMotor[0], new FollowerMotor[0]);
  }

  public static void addCoupling(
      BananaSimRecorder rec, String name, CoreTalonFX motorA, CoreTalonFX motorB,
      MotorOptions optionsA, MotorOptions optionsB,
      FollowerMotor[] followersA, FollowerMotor[] followersB) {
    addPair(rec, name, motorA, motorB, optionsA, optionsB, followersA, followersB,
        (r, n, fn) -> r.addCoupling(n, fn, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS));
  }

  /** Main-thread-refreshed snapshot of a CTRE SwerveDrivetrain. */
  private static final class CachedSwerve {
    private final SwerveDrivetrain<TalonFX, TalonFX, ?> drivetrain;
    private final CachedMotor[] drive = new CachedMotor[4];
    private final CachedMotor[] steer = new CachedMotor[4];
    private BananaSimRecorder.SwerveSample snapshot = new BananaSimRecorder.SwerveSample();

    CachedSwerve(SwerveDrivetrain<TalonFX, TalonFX, ?> drivetrain) {
      this.drivetrain = drivetrain;
      for (int i = 0; i < 4; i++) {
        SwerveModule<TalonFX, TalonFX, ?> module = drivetrain.getModule(i);
        drive[i] = new CachedMotor(module.getDriveMotor(), new MotorOptions(), true);
        steer[i] = new CachedMotor(module.getSteerMotor(), new MotorOptions(), true);
      }
    }

    synchronized void refresh() {
      BananaSimRecorder.SwerveSample sample = new BananaSimRecorder.SwerveSample();
      for (int i = 0; i < 4; i++) {
        steer[i].refresh();
        drive[i].refresh();
        sample.modules[i].steer = steer[i].snapshot();
        sample.modules[i].drive = drive[i].snapshot();
      }
      sample.measuredSpeeds = drivetrain.getState().Speeds;
      StatusSignal<?> yaw = drivetrain.getPigeon2().getYaw();
      yaw.refresh();
      sample.gyroYawRad = yaw.getValueAsDouble() * Math.PI / 180.0;
      snapshot = sample;
    }

    synchronized BananaSimRecorder.SwerveSample snapshot() {
      return snapshot.copy();
    }
  }

  /**
   * Register a CTRE Phoenix 6 SwerveDrivetrain (including the generated
   * TunerSwerveDrivetrain subclass) in one line. There is no getter to
   * write -- this reads the four modules' drive/steer TalonFXs, chassis
   * speeds from getState().Speeds, and gyro yaw from the Pigeon 2,
   * snapshotted on the main thread in update() like the other adapters.
   *
   * <p>Module order is the order modules were passed to the drivetrain
   * constructor, streamed as FL, FR, BL, BR -- it MUST match the sidecar
   * module order. Units: drive/steer position/velocity stream as raw MOTOR
   * (rotor) rotations; the desktop converts from the sidecar gear ratios.
   * Closed-loop position/velocity/MotionMagic cmdDemand streams NaN (the
   * setpoints are mechanism rotations on a swerve Talon); cmdMode still
   * streams and appliedVolts is unaffected.
   */
  public static void addSwerve(
      BananaSimRecorder rec, String name, SwerveDrivetrain<TalonFX, TalonFX, ?> drivetrain) {
    if (drivetrain.getModules().length != 4) {
      return; // recorder schema is fixed at 4 modules (FL/FR/BL/BR)
    }
    CachedSwerve cached = new CachedSwerve(drivetrain);
    rec.addSwerve(name, cached::snapshot, BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS);
    if (!rec.isStarted()) {
      rec.addMainThreadUpdateHook(cached::refresh);
    }
  }
}
