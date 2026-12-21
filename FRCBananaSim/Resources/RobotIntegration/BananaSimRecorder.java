package frc.robot.calibration;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawPublisher;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Deque;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Robot-driven recorder implementing the /BananaSim v3 protocol for
 * FRCBananaSim calibration and match recording. Java mirror of
 * BananaSimRecorder.h with API parity (camelCase method names).
 *
 * <p>Drop this file (and optionally BananaSimRecorderCTRE.java /
 * BananaSimRecorderREV.java) into a WPILib 2026 Java robot project.
 * Register every mechanism once, call {@link #start()}, then call
 * {@link #update()} from robotPeriodic(). Write calibration tests as plain
 * code in testPeriodic(): each Test-mode enable becomes one labeled
 * recording that streams live to CalibrationConfigurator (or MatchRecorder).
 *
 * <p>The recorder NEVER commands motors. It only samples the getters you
 * register, streams binary frames, keeps a RAM ring buffer for back-fill,
 * and finalizes a SHA-256-verified bundle at the end of each Test recording.
 * Safety (soft limits, stop conditions, interlocks) is entirely your robot
 * code's job; declared soft limits are flagged in the stream, never enforced.
 *
 * <p>Protocol /BananaSim v3 (all topics under /BananaSim):
 * ProtocolVersion/Schema/State/Transfer/Meta are retained strings,
 * Frames/Backfill/Transfer/Chunk are raw sendAll, Request is a sendAll
 * string from the desktop (BACKFILL / REQUEST_BUNDLE / BUNDLE_ACK /
 * BACKFILL_ROLLING).
 *
 * <p>Frame encoding (little-endian, 28-byte header + f32 values):
 * u16 magic 0xBA5E | u8 layoutVer (=1) | u8 flags | u32 schemaHash |
 * u32 seq (wraps) | u32 recordingId (0 = not in a Test recording) |
 * f64 fpgaTimeS (sample time) | f32 matchTimeS (NaN when no match) |
 * f32 values[channelCount] (NaN = missing; order defined by Schema).
 * Flags: bit0 enabled, bit1 test, bit2 auto, bit3 teleop, bit4 fms,
 * bit5 highRate. Every MechSample expands to 7 channels:
 * appliedV, cmdMode, cmdDemand, pos, vel, statorA, supplyA. The Schema
 * JSON tags pos/vel/cmdDemand with a per-channel "unitKind":
 * "mechanismSI" (hand-written getters) or "motorRotations" (the CTRE/REV
 * adapters; raw motor rotations, converted to mechanism SI on the desktop
 * from the sidecar gearRatio/drumRadius_m before fitting/plotting).
 *
 * <p>Threading: update() runs on the robot main thread. enableHighRate()
 * samples getters on a Notifier thread instead; those getters MUST be
 * thread-safe and non-blocking (the CTRE/REV adapters are, via main-thread
 * refresh hooks; hand-written lambdas that touch robot state must be made
 * thread-safe by you or stay at the default 50 Hz).
 *
 * <p>FMS: while FMS is connected the recorder publishes state only (schema +
 * State, no frames) unless setStreamOnFms(true) was called in robot code.
 * Frames still enter the ring buffer. Backfill/bundle requests are never
 * honored while FMS-enabled, and requests are only ever honored for the
 * most recent recording, rate-limited. The one exception is
 * BACKFILL_ROLLING (MatchRecorder short-gap recovery), which serves only the
 * newest 1000 seqs of the ring, at most 400 frames per request, also
 * rate-limited and also ignored while FMS-enabled. Nothing in the protocol
 * can command motors; worst case for a bogus Request is bounded bandwidth.
 */
public class BananaSimRecorder {
  public static final String PROTOCOL_VERSION = "3.0.0";
  public static final String TOPIC_PROTOCOL_VERSION = "/BananaSim/ProtocolVersion";
  public static final String TOPIC_SCHEMA = "/BananaSim/Schema";
  public static final String TOPIC_FRAMES = "/BananaSim/Frames";
  public static final String TOPIC_STATE = "/BananaSim/State";
  public static final String TOPIC_REQUEST = "/BananaSim/Request";
  public static final String TOPIC_BACKFILL = "/BananaSim/Backfill";
  public static final String TOPIC_TRANSFER_META = "/BananaSim/Transfer/Meta";
  public static final String TOPIC_TRANSFER_CHUNK = "/BananaSim/Transfer/Chunk";

  public static final int FRAME_MAGIC = 0xBA5E;
  public static final int FRAME_LAYOUT_VERSION = 1;
  public static final int FRAME_HEADER_BYTES = 28;
  public static final int BUNDLE_CHUNK_BYTES = 16384;

  /** Frame flag bits, identical to the C++ FrameFlags namespace. */
  public static final class FrameFlags {
    public static final int ENABLED = 1 << 0;
    public static final int TEST = 1 << 1;
    public static final int AUTO = 1 << 2;
    public static final int TELEOP = 1 << 3;
    public static final int FMS = 1 << 4;
    public static final int HIGH_RATE = 1 << 5;

    private FrameFlags() {}
  }

  /** Control mode ids match the C++ ControlMode enum exactly. */
  public enum ControlMode {
    DISABLED(0),
    DUTY_CYCLE(1),
    VOLTAGE(2),
    TORQUE_CURRENT(3),
    POSITION_VOLTAGE(4),
    VELOCITY_VOLTAGE(5),
    MOTION_MAGIC(6),
    OTHER(7);

    public final int id;

    ControlMode(int id) {
      this.id = id;
    }
  }

  /**
   * Units a registered getter reports position/velocity in. MECHANISM_SI:
   * m, m/s (linear) or rad, rad/s (rotary) at the mechanism output -- the
   * hand-written getter default. MOTOR_ROTATIONS: raw motor rotations and
   * rotations/s; the desktop converts via the sidecar gearRatio
   * (+ drumRadius_m when linear), so robot code carries no gearing/drum
   * numbers. The CTRE/REV adapters register as MOTOR_ROTATIONS.
   */
  public enum SampleUnits {
    MECHANISM_SI,
    MOTOR_ROTATIONS
  }

  public static final class MotorCommand {
    public ControlMode mode = ControlMode.DISABLED;
    /** V, duty, A, or position/velocity setpoint in the sample's units, per mode. */
    public double demand = 0.0;

    public MotorCommand() {}

    public MotorCommand(ControlMode mode, double demand) {
      this.mode = mode;
      this.demand = demand;
    }
  }

  /**
   * Position/velocity in the units declared at registration (see
   * SampleUnits). Leave anything unknown as NaN; it streams as "missing".
   * appliedVolts is the measured motor output voltage (primary replay
   * input: it already includes real battery sag). command is what you asked
   * for (mode + setpoint), for plots and command replay.
   */
  public static final class MechSample {
    public double appliedVolts = Double.NaN;
    public MotorCommand command = new MotorCommand();
    public double position = Double.NaN;
    public double velocity = Double.NaN;
    public double statorCurrentA = Double.NaN;
    public double supplyCurrentA = Double.NaN;

    public MechSample() {}

    MechSample copy() {
      MechSample c = new MechSample();
      c.appliedVolts = appliedVolts;
      c.command = new MotorCommand(command.mode, command.demand);
      c.position = position;
      c.velocity = velocity;
      c.statorCurrentA = statorCurrentA;
      c.supplyCurrentA = supplyCurrentA;
      return c;
    }
  }

  public static final class SwerveModuleSample {
    public MechSample steer = new MechSample();
    public MechSample drive = new MechSample();

    SwerveModuleSample copy() {
      SwerveModuleSample c = new SwerveModuleSample();
      c.steer = steer.copy();
      c.drive = drive.copy();
      return c;
    }
  }

  public static final class SwerveSample {
    /** FL, FR, BL, BR. */
    public final SwerveModuleSample[] modules = {
      new SwerveModuleSample(), new SwerveModuleSample(),
      new SwerveModuleSample(), new SwerveModuleSample()
    };
    /** Robot-relative measured chassis speeds. */
    public ChassisSpeeds measuredSpeeds = new ChassisSpeeds();
    public double gyroYawRad = Double.NaN;

    SwerveSample copy() {
      SwerveSample c = new SwerveSample();
      for (int i = 0; i < 4; i++) {
        c.modules[i] = modules[i].copy();
      }
      c.measuredSpeeds = new ChassisSpeeds(
          measuredSpeeds.vxMetersPerSecond,
          measuredSpeeds.vyMetersPerSecond,
          measuredSpeeds.omegaRadiansPerSecond);
      c.gyroYawRad = gyroYawRad;
      return c;
    }
  }

  /**
   * IMU sample for sensor-noise calibration (stationary Allan fit). Leave
   * anything unknown as NaN; it streams as "missing".
   */
  public static final class ImuSample {
    public double gyroRateXRadS = Double.NaN;
    public double gyroRateYRadS = Double.NaN;
    public double gyroRateZRadS = Double.NaN;
    public double accelXMps2 = Double.NaN;
    public double accelYMps2 = Double.NaN;
    public double accelZMps2 = Double.NaN;
    public double yawRad = Double.NaN;

    public ImuSample() {}

    ImuSample copy() {
      ImuSample c = new ImuSample();
      c.gyroRateXRadS = gyroRateXRadS;
      c.gyroRateYRadS = gyroRateYRadS;
      c.gyroRateZRadS = gyroRateZRadS;
      c.accelXMps2 = accelXMps2;
      c.accelYMps2 = accelYMps2;
      c.accelZMps2 = accelZMps2;
      c.yawRad = yawRad;
      return c;
    }
  }

  // ------------------------------------------------------------------
  // Registration (call once, before start(); rejected after start())
  // ------------------------------------------------------------------

  private final String robotName;
  private boolean started = false;
  private int bootId = 0;
  private int schemaHash = 0;
  private String schemaJson = "";

  public BananaSimRecorder() {
    this("FRCRobot");
  }

  public BananaSimRecorder(String robotName) {
    this.robotName = (robotName == null || robotName.isEmpty()) ? "FRCRobot" : robotName;
    notifier = new Notifier(this::highRateTick);
  }

  public boolean isStarted() {
    return started;
  }

  /** Unsigned 32-bit schema hash, as a Java int bit pattern. */
  public int schemaHash() {
    return schemaHash;
  }

  /** Unsigned 32-bit boot id, as a Java int bit pattern. */
  public int bootId() {
    return bootId;
  }

  public int currentRecordingId() {
    return currentRecordingId.get();
  }

  /** Battery voltage from RobotController; totalCurrent streams NaN. */
  public void addBattery() {
    addBattery(null);
  }

  /**
   * Battery voltage from RobotController, plus an optional total current
   * getter (A). Without the getter, totalCurrent streams NaN.
   */
  public void addBattery(DoubleSupplier totalCurrentA) {
    Mechanism mech = new Mechanism();
    mech.name = "Battery";
    mech.kind = "battery";
    mech.batteryCurrentFn = totalCurrentA;
    addMechanism(mech, new String[][] {{"vbat", "V"}, {"totalCurrent", "A"}});
  }

  /** IMU channels for sensor-noise calibration (stationary Allan fit). */
  public void addImu(String name, Supplier<ImuSample> fn) {
    Mechanism mech = new Mechanism();
    mech.name = name;
    mech.kind = "imu";
    mech.imuFn = fn;
    addMechanism(mech, new String[][] {
      {"gyroRateX", "rad/s"}, {"gyroRateY", "rad/s"}, {"gyroRateZ", "rad/s"},
      {"accelX", "m/s^2"}, {"accelY", "m/s^2"}, {"accelZ", "m/s^2"}, {"yaw", "rad"}
    });
  }

  public void addSwerve(String name, Supplier<SwerveSample> fn) {
    addSwerve(name, fn, SampleUnits.MECHANISM_SI);
  }

  public void addSwerve(String name, Supplier<SwerveSample> fn, SampleUnits units) {
    Mechanism mech = new Mechanism();
    mech.name = name;
    mech.kind = "swerve";
    mech.swerveFn = fn;
    mech.units = units;
    List<String[]> channels = new ArrayList<>();
    for (String module : new String[] {"FL", "FR", "BL", "BR"}) {
      appendMechChannels(channels, module + ".steer", "rad", "rad/s", units);
      appendMechChannels(channels, module + ".drive", "rad", "rad/s", units);
    }
    channels.add(new String[] {"chassis.vx", "m/s"});
    channels.add(new String[] {"chassis.vy", "m/s"});
    channels.add(new String[] {"chassis.omega", "rad/s"});
    channels.add(new String[] {"gyroYaw", "rad"});
    addMechanism(mech, channels.toArray(new String[0][]));
  }

  public void addElevator(String name, Supplier<MechSample> fn) {
    addElevator(name, fn, SampleUnits.MECHANISM_SI);
  }

  public void addElevator(String name, Supplier<MechSample> fn, SampleUnits units) {
    addSingle(name, "elevator", fn, "m", "m/s", units);
  }

  /** Arm covers arm/hood/wrist/turret/four-bar rotary joints; sidecar role picks the fitter. */
  public void addArm(String name, Supplier<MechSample> fn) {
    addArm(name, fn, SampleUnits.MECHANISM_SI);
  }

  public void addArm(String name, Supplier<MechSample> fn, SampleUnits units) {
    addSingle(name, "arm", fn, "rad", "rad/s", units);
  }

  public void addFlywheel(String name, Supplier<MechSample> fn) {
    addFlywheel(name, fn, SampleUnits.MECHANISM_SI);
  }

  public void addFlywheel(String name, Supplier<MechSample> fn, SampleUnits units) {
    addSingle(name, "flywheel", fn, "rad", "rad/s", units);
  }

  public void addRoller(String name, Supplier<MechSample> fn) {
    addRoller(name, fn, SampleUnits.MECHANISM_SI);
  }

  public void addRoller(String name, Supplier<MechSample> fn, SampleUnits units) {
    addSingle(name, "roller", fn, "rad", "rad/s", units);
  }

  /** Getter returns a 2-element array (axes A and B). */
  public void addDifferential(String name, Supplier<MechSample[]> fn) {
    addDifferential(name, fn, SampleUnits.MECHANISM_SI);
  }

  public void addDifferential(String name, Supplier<MechSample[]> fn, SampleUnits units) {
    addPair(name, "differential", fn, units);
  }

  /** Getter returns a 2-element array (axes A and B). */
  public void addCoupling(String name, Supplier<MechSample[]> fn) {
    addCoupling(name, fn, SampleUnits.MECHANISM_SI);
  }

  public void addCoupling(String name, Supplier<MechSample[]> fn, SampleUnits units) {
    addPair(name, "coupling", fn, units);
  }

  /**
   * Registers a Limelight NT table (e.g. "limelight-front") for botpose +
   * report channels. The recorder only subscribes; it never writes to the
   * Limelight table.
   */
  public void addLimelight(String ntTableName) {
    if (!checkRegistrationOpen()) {
      return;
    }
    String name = ntTableName == null ? "" : ntTableName;
    while (name.startsWith("/")) {
      name = name.substring(1);
    }
    if (name.isEmpty() || limelightNames.contains(name)) {
      reportWarning("BananaSimRecorder: addLimelight ignored (empty or duplicate table name).");
      return;
    }
    limelightNames.add(name);
  }

  public void setPoseSource(Supplier<Pose2d> fn) {
    if (!checkRegistrationOpen()) {
      return;
    }
    poseKind = PoseKind.POSE2D;
    pose2dFn = fn;
    pose3dFn = null;
  }

  public void setPoseSource3d(Supplier<Pose3d> fn) {
    if (!checkRegistrationOpen()) {
      return;
    }
    poseKind = PoseKind.POSE3D;
    pose3dFn = fn;
    pose2dFn = null;
  }

  /**
   * Declares position soft limits (mechanism SI) for a registered mechanism.
   * Ignored with a warning for MOTOR_ROTATIONS mechanisms. Breaches are
   * flagged in State (softLimitFlags) and latched into the recording, but
   * NEVER enforced: stopping is your code's job. May be called before or
   * after start().
   */
  public void setSoftLimits(String name, double minPos, double maxPos) {
    if (minPos > maxPos) {
      double t = minPos;
      minPos = maxPos;
      maxPos = t;
    }
    softLimitSpecs.put(name, new double[] {minPos, maxPos});
    if (started) {
      rebuildSoftLimits();
    }
  }

  /**
   * Main-thread hook run at the top of every update(), before sampling. The
   * CTRE/REV adapters register their cache refresh here so high-rate getters
   * never touch vendor APIs off the main thread. Register before start().
   */
  public void addMainThreadUpdateHook(Runnable fn) {
    if (!checkRegistrationOpen() || fn == null) {
      return;
    }
    updateHooks.add(fn);
  }

  // ------------------------------------------------------------------
  // Lifecycle
  // ------------------------------------------------------------------

  /** Publishes Schema/State and starts streaming on the default NT instance. */
  public void start() {
    start(NetworkTableInstance.getDefault());
  }

  /**
   * Publishes Schema/State and starts streaming. Call once after all
   * registration. A second start() is rejected so the schema hash and boot
   * id stay stable.
   */
  public void start(NetworkTableInstance inst) {
    if (started) {
      reportWarning("BananaSimRecorder: start() called twice; second call ignored.");
      return;
    }
    this.inst = inst;
    bootId = generateBootId();
    buildChannelLayout();
    schemaJson = buildSchemaJson();
    initPubSub();
    allocateRing();
    started = true;
    protoVerPub.set(PROTOCOL_VERSION);
    schemaPub.set(schemaJson);
    stateDirty = true;
    publishState(nowS(), readDsCached());
    if (highRatePeriodS > 0.0) {
      startNotifier();
    }
  }

  /**
   * Call every robotPeriodic(), in all modes. Samples (or drains high-rate
   * samples), publishes frames, handles Test-enable edges, services desktop
   * Requests, and bumps the alive counter.
   */
  public void update() {
    if (!started) {
      return;
    }
    double nowS = nowS();
    aliveCounter++;

    for (Runnable hook : updateHooks) {
      try {
        hook.run();
      } catch (Throwable t) {
        warnOnceGetterThrew();
      }
    }

    DsSnapshot ds = readDriverStation();
    cacheDsForNotifier(ds);

    // Edges before sampling: the first enabled Test frame belongs to the
    // recording, the first disabled frame does not.
    boolean testEnabled = ds.enabled && ds.test;
    if (testEnabled && !prevTestEnabled) {
      openRecording();
    } else if (!testEnabled && prevTestEnabled) {
      finalizeRecording();
    }
    prevTestEnabled = testEnabled;

    if (!highRateActive.get()) {
      boolean due = ds.enabled || lastSampleS < 0.0
          || (nowS - lastSampleS) >= DISABLED_PERIOD_S - 1e-9;
      if (due) {
        sampleFrame(nowS, ds, false);
        lastSampleS = nowS;
      }
    }

    boolean streamFrames = !(ds.fmsAttached && !streamOnFms);
    publishPendingFrames(streamFrames);
    serviceRequests(nowS, ds);
    maybePublishState(nowS, ds);
  }

  /**
   * Opt-in Notifier sampling at up to 200 Hz (period clamped to >= 5 ms; a
   * non-positive period disables high-rate). Getters then run on the
   * Notifier thread and MUST be thread-safe and non-blocking. The CTRE/REV
   * adapters satisfy this by caching values refreshed on the main thread in
   * update(); hand-written lambdas that touch robot state must be made
   * thread-safe by you or stay at the default 50 Hz. While disabled,
   * sampling still decimates to 10 Hz. Frames are published in batches from
   * update().
   */
  public void enableHighRate(double periodSeconds) {
    if (periodSeconds <= 0.0) {
      highRatePeriodS = 0.0;
      if (started) {
        notifier.stop();
        highRateActive.set(false);
        resizeRingPreserving();
      }
      return;
    }
    if (periodSeconds < MIN_HIGH_RATE_PERIOD_S) {
      reportWarning("BananaSimRecorder: enableHighRate period clamped to 5 ms (200 Hz max).");
    }
    highRatePeriodS = Math.max(periodSeconds, MIN_HIGH_RATE_PERIOD_S);
    if (started) {
      notifier.stop();
      resizeRingPreserving();
      startNotifier();
    }
  }

  /**
   * Ring buffer length in seconds of samples at the current rate (default
   * 600 = 10 min; about 12 MB at 50 Hz for a typical robot, proportionally
   * more at high rate). Resizing keeps the newest frames.
   */
  public void setBufferSeconds(double seconds) {
    bufferSeconds = Math.max(1.0, Math.min(3600.0, seconds));
    if (started) {
      resizeRingPreserving();
    }
  }

  /**
   * Default false: while FMS is connected, publish state only (no frames).
   * Set true in robot code to deliberately stream at an event (e.g. for
   * MatchRecorder). Backfill/bundle transfers still never run while
   * FMS-enabled.
   */
  public void setStreamOnFms(boolean on) {
    streamOnFms = on;
    stateDirty = true;
  }

  // ------------------------------------------------------------------
  // Per-test metadata (call in testInit; also honored mid-recording)
  // ------------------------------------------------------------------

  /**
   * Label for the next recording (or rename the running one). Without it,
   * recordings auto-name test_001, test_002, ... per boot.
   */
  public void setTestLabel(String label) {
    if (recordingState == RecordingState.RECORDING) {
      if (label != null && !label.isEmpty()) {
        recording.label = label;
        stateDirty = true;
      }
      return;
    }
    pendingLabel = label == null ? "" : label;
  }

  /**
   * Marks which registered mechanisms get fitted (everything registered is
   * always streamed). Default: all registered.
   */
  public void setActive(String... names) {
    setActive(Arrays.asList(names));
  }

  public void setActive(List<String> names) {
    List<String> valid = new ArrayList<>();
    for (String name : names) {
      boolean known = false;
      for (Mechanism m : mechanisms) {
        if (m.name.equals(name)) {
          known = true;
          break;
        }
      }
      if (!known) {
        reportWarning(
            "BananaSimRecorder: setActive name is not a registered mechanism; ignored.");
        continue;
      }
      if (!valid.contains(name)) {
        valid.add(name);
      }
    }
    if (recordingState == RecordingState.RECORDING) {
      recording.active = valid;
      stateDirty = true;
    } else {
      pendingActive = valid;
      pendingActiveSet = true;
    }
  }

  /** Optional timeline marker attached to the running recording, or queued for the next. */
  public void markEvent(String text) {
    String trimmed = text == null ? "" : text;
    if (trimmed.length() > 256) {
      trimmed = trimmed.substring(0, 256);
    }
    EventMarker event = new EventMarker();
    event.fpgaTimeS = nowS();
    event.text = trimmed;
    synchronized (mutex) {
      if (recordingState == RecordingState.RECORDING) {
        event.seq = nextSeq;
        if (recording.events.size() < MAX_EVENTS_PER_RECORDING) {
          recording.events.add(event);
        }
        stateDirty = true;
      } else if (pendingEvents.size() < MAX_EVENTS_PER_RECORDING) {
        pendingEvents.add(event);
      }
    }
  }

  // ==================================================================
  // Internals (mirror BananaSimRecorder.h; wire format must not drift)
  // ==================================================================

  private static final double DISABLED_PERIOD_S = 0.1;
  private static final double MIN_HIGH_RATE_PERIOD_S = 0.005;
  private static final double STATE_PERIOD_S = 0.5;
  private static final int MAX_EVENTS_PER_RECORDING = 512;
  private static final int PUBLISH_BATCH_FRAMES = 64;
  private static final int PUBLISH_MAX_FRAMES_PER_UPDATE = 512;
  private static final int BACKFILL_MAX_FRAMES_PER_REQUEST = 2000;
  private static final double BACKFILL_MIN_INTERVAL_S = 0.1;
  private static final int ROLLING_BACKFILL_WINDOW_FRAMES = 1000;
  private static final int ROLLING_BACKFILL_MAX_FRAMES_PER_REQUEST = 400;
  private static final double BUNDLE_MIN_INTERVAL_S = 1.0;

  private enum PoseKind { NONE, POSE2D, POSE3D }
  private enum RecordingState { IDLE, RECORDING, READY }

  private static final class ChannelDesc {
    String key;
    String unit;
    String unitKind = "mechanismSI";
    int index = 0;
  }

  private static final class Mechanism {
    String name;
    String kind;
    SampleUnits units = SampleUnits.MECHANISM_SI;
    List<ChannelDesc> channels = new ArrayList<>();
    List<Integer> posChannelIndices = new ArrayList<>();
    DoubleSupplier batteryCurrentFn;
    Supplier<MechSample> singleFn;
    Supplier<MechSample[]> pairFn;
    Supplier<SwerveSample> swerveFn;
    Supplier<ImuSample> imuFn;
  }

  private static final class LimelightChannels {
    String table;
    List<ChannelDesc> channels = new ArrayList<>();
    DoubleSubscriber tvSub;
    DoubleSubscriber txSub;
    DoubleSubscriber tySub;
    DoubleSubscriber taSub;
    DoubleSubscriber tidSub;
    DoubleSubscriber clSub;
    DoubleSubscriber tlSub;
    DoubleArraySubscriber botposeSub;
    DoubleArraySubscriber botposeBlueSub;
    DoubleArraySubscriber stddevsSub;
  }

  private static final class EventMarker {
    int seq = 0;
    double fpgaTimeS = 0.0;
    String text = "";
  }

  private static final class RecordingMeta {
    int id = 0;
    String label = "";
    List<String> active = new ArrayList<>();
    int firstSeq = 0;
    int lastSeq = 0;
    boolean hasFrames = false;
    List<EventMarker> events = new ArrayList<>();
  }

  private static final class SoftLimit {
    String name;
    double minPos;
    double maxPos;
    List<Integer> posChannelIndices;
  }

  private static final class DsSnapshot {
    boolean enabled = false;
    boolean test = false;
    boolean autonomous = false;
    boolean teleop = false;
    boolean fmsAttached = false;
    double matchTimeS = Double.NaN;
    String eventName = "";
    String matchType = "none";
    int matchNumber = 0;
    String alliance = "unknown";
  }

  private final List<Mechanism> mechanisms = new ArrayList<>();
  private int nextMechanismChannel = 0;
  private final List<String> limelightNames = new ArrayList<>();
  private final List<LimelightChannels> limelights = new ArrayList<>();
  private PoseKind poseKind = PoseKind.NONE;
  private Supplier<Pose2d> pose2dFn;
  private Supplier<Pose3d> pose3dFn;
  private final List<ChannelDesc> poseChannels = new ArrayList<>();
  private int channelCount = 0;
  private int frameBytes = FRAME_HEADER_BYTES;
  private final Map<String, double[]> softLimitSpecs = new LinkedHashMap<>();
  private final List<SoftLimit> softLimits = new ArrayList<>();
  private final List<Runnable> updateHooks = new ArrayList<>();

  private NetworkTableInstance inst;
  private StringPublisher protoVerPub;
  private StringPublisher schemaPub;
  private StringPublisher statePub;
  private StringPublisher transferMetaPub;
  private RawPublisher framesPub;
  private RawPublisher backfillPub;
  private RawPublisher transferChunkPub;
  private StringSubscriber requestSub;

  private final Notifier notifier;
  private double highRatePeriodS = 0.0;
  private final AtomicBoolean highRateActive = new AtomicBoolean(false);
  private volatile double lastHighRateSampleS = -1.0;
  private double lastSampleS = -1.0;

  private double bufferSeconds = 600.0;
  private boolean streamOnFms = false;
  private long aliveCounter = 0;
  private boolean prevTestEnabled = false;
  private final AtomicBoolean getterThrewWarned = new AtomicBoolean(false);

  private final AtomicBoolean dsEnabled = new AtomicBoolean(false);
  private final AtomicBoolean dsTest = new AtomicBoolean(false);
  private final AtomicBoolean dsAuto = new AtomicBoolean(false);
  private final AtomicBoolean dsTeleop = new AtomicBoolean(false);
  private final AtomicBoolean dsFms = new AtomicBoolean(false);
  private volatile float dsMatchTimeS = Float.NaN;

  private final Object mutex = new Object();
  private int nextSeq = 0;
  private int ringCapacity = 0;
  private int ringCount = 0;
  private byte[] ring = new byte[0];
  private int[] ringSeq = new int[0];
  private boolean[] ringValid = new boolean[0];
  private final Deque<byte[]> pendingPublish = new ArrayDeque<>();
  private List<String> softLimitFlags = new ArrayList<>();
  private final List<String> softLimitLatched = new ArrayList<>();
  private final List<EventMarker> pendingEvents = new ArrayList<>();

  private RecordingState recordingState = RecordingState.IDLE;
  private RecordingMeta recording = new RecordingMeta();
  private final AtomicInteger currentRecordingId = new AtomicInteger(0);
  private final AtomicBoolean recordingHasFrames = new AtomicBoolean(false);
  private final AtomicInteger recordingLastSeq = new AtomicInteger(0);
  private int recordingCounter = 0;
  private String pendingLabel = "";
  private List<String> pendingActive = new ArrayList<>();
  private boolean pendingActiveSet = false;

  private boolean bundleAvailable = false;
  private boolean bundleAcked = false;
  private String bundleMetaJson = "";
  private String bundleSha256 = "";
  private final List<byte[]> bundleChunks = new ArrayList<>();

  private double lastBackfillS = -1e9;
  private double lastRollingBackfillS = -1e9;
  private double lastBundleS = -1e9;
  private double lastStatePublishS = -1e9;
  private String lastStateSignature = "";
  private boolean stateDirty = true;

  // ---------------- registration helpers ----------------

  private boolean checkRegistrationOpen() {
    if (started) {
      reportWarning(
          "BananaSimRecorder: registration after start() rejected (schema hash must stay stable).");
      return false;
    }
    return true;
  }

  private static void appendMechChannels(
      List<String[]> channels, String prefix, String posUnit, String velUnit, SampleUnits units) {
    boolean motor = units == SampleUnits.MOTOR_ROTATIONS;
    String kind = motor ? "motorRotations" : "mechanismSI";
    String p = prefix.isEmpty() ? "" : prefix + ".";
    channels.add(new String[] {p + "appliedV", "V", "mechanismSI"});
    channels.add(new String[] {p + "cmdMode", "mode", "mechanismSI"});
    channels.add(new String[] {p + "cmdDemand", "demand", kind});
    channels.add(new String[] {p + "pos", motor ? "motorRot" : posUnit, kind});
    channels.add(new String[] {p + "vel", motor ? "motorRot/s" : velUnit, kind});
    channels.add(new String[] {p + "statorA", "A", "mechanismSI"});
    channels.add(new String[] {p + "supplyA", "A", "mechanismSI"});
  }

  private void addSingle(
      String name, String kind, Supplier<MechSample> fn,
      String posUnit, String velUnit, SampleUnits units) {
    Mechanism mech = new Mechanism();
    mech.name = name;
    mech.kind = kind;
    mech.units = units;
    mech.singleFn = fn;
    List<String[]> channels = new ArrayList<>();
    appendMechChannels(channels, "", posUnit, velUnit, units);
    addMechanism(mech, channels.toArray(new String[0][]));
  }

  private void addPair(String name, String kind, Supplier<MechSample[]> fn, SampleUnits units) {
    Mechanism mech = new Mechanism();
    mech.name = name;
    mech.kind = kind;
    mech.units = units;
    mech.pairFn = fn;
    List<String[]> channels = new ArrayList<>();
    appendMechChannels(channels, "A", "rad", "rad/s", units);
    appendMechChannels(channels, "B", "rad", "rad/s", units);
    addMechanism(mech, channels.toArray(new String[0][]));
  }

  private void addMechanism(Mechanism mech, String[][] channelSpecs) {
    if (!checkRegistrationOpen()) {
      return;
    }
    boolean hasGetter = "battery".equals(mech.kind)
        || mech.singleFn != null || mech.pairFn != null || mech.swerveFn != null
        || mech.imuFn != null;
    boolean duplicate = false;
    for (Mechanism m : mechanisms) {
      if (m.name != null && m.name.equals(mech.name)) {
        duplicate = true;
        break;
      }
    }
    if (mech.name == null || mech.name.isEmpty() || duplicate || !hasGetter) {
      reportWarning(
          "BananaSimRecorder: mechanism registration ignored (empty/duplicate name or null getter).");
      return;
    }
    for (String[] spec : channelSpecs) {
      ChannelDesc desc = new ChannelDesc();
      desc.key = spec[0];
      desc.unit = spec[1];
      desc.unitKind = spec.length > 2 ? spec[2] : "mechanismSI";
      desc.index = nextMechanismChannel++;
      if (desc.key.equals("pos") || desc.key.equals("A.pos") || desc.key.equals("B.pos")) {
        mech.posChannelIndices.add(desc.index);
      }
      mech.channels.add(desc);
    }
    mechanisms.add(mech);
  }

  // ---------------- layout / schema ----------------

  private void buildChannelLayout() {
    int next = nextMechanismChannel;
    poseChannels.clear();
    String[][] poseSpecs;
    if (poseKind == PoseKind.POSE2D) {
      poseSpecs = new String[][] {{"x", "m"}, {"y", "m"}, {"yaw", "rad"}};
    } else if (poseKind == PoseKind.POSE3D) {
      poseSpecs = new String[][] {
        {"x", "m"}, {"y", "m"}, {"z", "m"},
        {"roll", "rad"}, {"pitch", "rad"}, {"yaw", "rad"}
      };
    } else {
      poseSpecs = new String[0][];
    }
    for (String[] spec : poseSpecs) {
      ChannelDesc desc = new ChannelDesc();
      desc.key = spec[0];
      desc.unit = spec[1];
      desc.index = next++;
      poseChannels.add(desc);
    }
    limelights.clear();
    String[][] llSpecs = {
      {"tv", "bool"}, {"tx", "deg"}, {"ty", "deg"}, {"ta", "%"},
      {"tid", "id"}, {"cl", "ms"}, {"tl", "ms"},
      {"botpose.x", "m"}, {"botpose.y", "m"}, {"botpose.z", "m"},
      {"botpose.roll", "deg"}, {"botpose.pitch", "deg"}, {"botpose.yaw", "deg"},
      {"botpose.latencyMs", "ms"}, {"botpose.tagCount", "count"},
      {"botpose.tagSpan", "m"}, {"botpose.avgTagDist", "m"}, {"botpose.avgTagArea", "%"},
      {"stddev.x", "m"}, {"stddev.y", "m"}, {"stddev.z", "m"},
      {"stddev.roll", "deg"}, {"stddev.pitch", "deg"}, {"stddev.yaw", "deg"}
    };
    for (String table : limelightNames) {
      LimelightChannels ll = new LimelightChannels();
      ll.table = table;
      for (String[] spec : llSpecs) {
        ChannelDesc desc = new ChannelDesc();
        desc.key = spec[0];
        desc.unit = spec[1];
        desc.index = next++;
        ll.channels.add(desc);
      }
      limelights.add(ll);
    }
    channelCount = next;
    frameBytes = FRAME_HEADER_BYTES + channelCount * 4;
    rebuildSoftLimits();
  }

  private void rebuildSoftLimits() {
    synchronized (mutex) {
      softLimits.clear();
      for (Map.Entry<String, double[]> entry : softLimitSpecs.entrySet()) {
        Mechanism found = null;
        for (Mechanism m : mechanisms) {
          if (m.name.equals(entry.getKey())) {
            found = m;
            break;
          }
        }
        if (found == null || found.posChannelIndices.isEmpty()) {
          reportWarning(
              "BananaSimRecorder: setSoftLimits name is not a registered single/pair mechanism; ignored.");
          continue;
        }
        if (found.units == SampleUnits.MOTOR_ROTATIONS) {
          reportWarning(
              "BananaSimRecorder: setSoftLimits is mechanism SI but the mechanism streams motor"
                  + " rotations; ignored (desktop converts via sidecar).");
          continue;
        }
        SoftLimit limit = new SoftLimit();
        limit.name = entry.getKey();
        limit.minPos = entry.getValue()[0];
        limit.maxPos = entry.getValue()[1];
        limit.posChannelIndices = found.posChannelIndices;
        softLimits.add(limit);
      }
    }
  }

  private static String channelsJson(List<ChannelDesc> channels) {
    StringBuilder out = new StringBuilder("[");
    for (int i = 0; i < channels.size(); i++) {
      if (i > 0) {
        out.append(',');
      }
      ChannelDesc ch = channels.get(i);
      out.append("{\"key\":").append(quoteJson(ch.key))
          .append(",\"unit\":").append(quoteJson(ch.unit))
          .append(",\"unitKind\":").append(quoteJson(ch.unitKind))
          .append(",\"index\":").append(ch.index).append('}');
    }
    return out.append(']').toString();
  }

  private String poseKindString() {
    switch (poseKind) {
      case POSE2D:
        return "pose2d";
      case POSE3D:
        return "pose3d";
      default:
        return "none";
    }
  }

  private String buildSchemaJson() {
    // Hash covers the layout identity only (not bootId), identical
    // canonical string to the C++ header.
    StringBuilder canonical = new StringBuilder();
    canonical.append(robotName).append("|layout=").append(FRAME_LAYOUT_VERSION);
    for (Mechanism mech : mechanisms) {
      canonical.append("|mech:").append(mech.name).append(':').append(mech.kind);
      for (ChannelDesc ch : mech.channels) {
        canonical.append(',').append(ch.key).append('(')
            .append(ch.unit).append(':').append(ch.unitKind).append(')');
      }
    }
    canonical.append("|pose:").append(poseKindString());
    for (ChannelDesc ch : poseChannels) {
      canonical.append(',').append(ch.key).append('(')
          .append(ch.unit).append(':').append(ch.unitKind).append(')');
    }
    for (LimelightChannels ll : limelights) {
      canonical.append("|limelight:").append(ll.table);
      for (ChannelDesc ch : ll.channels) {
        canonical.append(',').append(ch.key).append('(')
            .append(ch.unit).append(':').append(ch.unitKind).append(')');
      }
    }
    schemaHash = fnv1a32(canonical.toString());

    StringBuilder out = new StringBuilder("{");
    out.append("\"protocolVersion\":").append(quoteJson(PROTOCOL_VERSION));
    out.append(",\"robotName\":").append(quoteJson(robotName));
    out.append(",\"bootId\":").append(Integer.toUnsignedLong(bootId));
    out.append(",\"schemaHash\":").append(Integer.toUnsignedLong(schemaHash));
    out.append(",\"frameLayoutVersion\":").append(FRAME_LAYOUT_VERSION);
    out.append(",\"channelCount\":").append(channelCount);
    out.append(",\"mechanisms\":[");
    for (int i = 0; i < mechanisms.size(); i++) {
      if (i > 0) {
        out.append(',');
      }
      Mechanism mech = mechanisms.get(i);
      out.append("{\"name\":").append(quoteJson(mech.name))
          .append(",\"kind\":").append(quoteJson(mech.kind))
          .append(",\"channels\":").append(channelsJson(mech.channels)).append('}');
    }
    out.append("],\"poseSource\":{\"type\":").append(quoteJson(poseKindString()))
        .append(",\"channels\":").append(channelsJson(poseChannels)).append('}');
    out.append(",\"limelights\":[");
    for (int i = 0; i < limelights.size(); i++) {
      if (i > 0) {
        out.append(',');
      }
      LimelightChannels ll = limelights.get(i);
      out.append("{\"name\":").append(quoteJson(ll.table))
          .append(",\"table\":").append(quoteJson(ll.table))
          .append(",\"channels\":").append(channelsJson(ll.channels)).append('}');
    }
    out.append("],\"channels\":[");
    boolean first = true;
    List<Object[]> owners = new ArrayList<>();
    for (Mechanism mech : mechanisms) {
      owners.add(new Object[] {mech.name, mech.channels});
    }
    if (poseKind != PoseKind.NONE) {
      owners.add(new Object[] {"pose", poseChannels});
    }
    for (LimelightChannels ll : limelights) {
      owners.add(new Object[] {ll.table, ll.channels});
    }
    for (Object[] owner : owners) {
      String ownerName = (String) owner[0];
      @SuppressWarnings("unchecked")
      List<ChannelDesc> channels = (List<ChannelDesc>) owner[1];
      for (ChannelDesc ch : channels) {
        if (!first) {
          out.append(',');
        }
        first = false;
        out.append("{\"index\":").append(ch.index)
            .append(",\"key\":").append(quoteJson(ownerName + "." + ch.key))
            .append(",\"unit\":").append(quoteJson(ch.unit))
            .append(",\"unitKind\":").append(quoteJson(ch.unitKind))
            .append(",\"mechanism\":").append(quoteJson(ownerName)).append('}');
      }
    }
    out.append("]}");
    return out.toString();
  }

  private static int generateBootId() {
    Random random = new Random();
    int id = (random.nextInt() << 1) ^ random.nextInt();
    long nowTicks = System.nanoTime();
    id ^= (int) nowTicks ^ (int) (nowTicks >> 32);
    if ((id & 0xFFFF) == 0) {
      id |= 0x5A31; // recordingId high half must be nonzero
    }
    return id == 0 ? 0x5A310001 : id;
  }

  // ---------------- NT plumbing ----------------

  private void initPubSub() {
    PubSubOption[] streamOpts = {
      PubSubOption.pollStorage(1024),
      PubSubOption.periodic(0.005),
      PubSubOption.sendAll(true),
      PubSubOption.keepDuplicates(true)
    };
    PubSubOption[] stateOpts = {
      PubSubOption.pollStorage(32),
      PubSubOption.periodic(0.005),
      PubSubOption.sendAll(true),
      PubSubOption.keepDuplicates(true)
    };
    PubSubOption[] requestOpts = {
      PubSubOption.pollStorage(64),
      PubSubOption.periodic(0.005),
      PubSubOption.sendAll(true),
      PubSubOption.keepDuplicates(true)
    };

    protoVerPub = inst.getStringTopic(TOPIC_PROTOCOL_VERSION).publish();
    inst.getStringTopic(TOPIC_PROTOCOL_VERSION).setRetained(true);
    schemaPub = inst.getStringTopic(TOPIC_SCHEMA).publish(stateOpts);
    inst.getStringTopic(TOPIC_SCHEMA).setRetained(true);
    statePub = inst.getStringTopic(TOPIC_STATE).publish(stateOpts);
    inst.getStringTopic(TOPIC_STATE).setRetained(true);
    transferMetaPub = inst.getStringTopic(TOPIC_TRANSFER_META).publish(stateOpts);
    inst.getStringTopic(TOPIC_TRANSFER_META).setRetained(true);

    framesPub = inst.getRawTopic(TOPIC_FRAMES).publish("raw", streamOpts);
    backfillPub = inst.getRawTopic(TOPIC_BACKFILL).publish("raw", streamOpts);
    transferChunkPub = inst.getRawTopic(TOPIC_TRANSFER_CHUNK).publish("raw", streamOpts);

    requestSub = inst.getStringTopic(TOPIC_REQUEST).subscribe("", requestOpts);

    for (LimelightChannels ll : limelights) {
      String base = "/" + ll.table + "/";
      ll.tvSub = inst.getDoubleTopic(base + "tv").subscribe(0.0);
      ll.txSub = inst.getDoubleTopic(base + "tx").subscribe(Double.NaN);
      ll.tySub = inst.getDoubleTopic(base + "ty").subscribe(Double.NaN);
      ll.taSub = inst.getDoubleTopic(base + "ta").subscribe(Double.NaN);
      ll.tidSub = inst.getDoubleTopic(base + "tid").subscribe(Double.NaN);
      ll.clSub = inst.getDoubleTopic(base + "cl").subscribe(Double.NaN);
      ll.tlSub = inst.getDoubleTopic(base + "tl").subscribe(Double.NaN);
      ll.botposeSub = inst.getDoubleArrayTopic(base + "botpose").subscribe(new double[0]);
      ll.botposeBlueSub =
          inst.getDoubleArrayTopic(base + "botpose_wpiblue").subscribe(new double[0]);
      ll.stddevsSub = inst.getDoubleArrayTopic(base + "stddevs").subscribe(new double[0]);
    }
  }

  // ---------------- ring buffer (seq-indexed) ----------------

  private int ringCapacityFrames() {
    double periodS = highRatePeriodS > 0.0 ? highRatePeriodS : 0.02;
    double frames = Math.ceil(bufferSeconds / periodS);
    return (int) Math.max(10.0, Math.min(2000000.0, frames));
  }

  private void allocateRing() {
    synchronized (mutex) {
      ringCapacity = ringCapacityFrames();
      ring = new byte[ringCapacity * frameBytes];
      ringSeq = new int[ringCapacity];
      ringValid = new boolean[ringCapacity];
      ringCount = 0;
    }
  }

  private void resizeRingPreserving() {
    synchronized (mutex) {
      int newCapacity = ringCapacityFrames();
      if (newCapacity == ringCapacity) {
        return;
      }
      int keep = Math.min(ringCount, newCapacity);
      List<byte[]> kept = new ArrayList<>();
      List<Integer> keptSeqs = new ArrayList<>();
      for (int i = 0; i < keep; i++) {
        int seq = nextSeq - (keep - i);
        byte[] bytes = getFrameLocked(seq);
        if (bytes != null) {
          keptSeqs.add(seq);
          kept.add(bytes);
        }
      }
      ringCapacity = newCapacity;
      ring = new byte[ringCapacity * frameBytes];
      ringSeq = new int[ringCapacity];
      ringValid = new boolean[ringCapacity];
      ringCount = 0;
      for (int i = 0; i < kept.size(); i++) {
        insertRingLocked(keptSeqs.get(i), kept.get(i));
      }
      while (pendingPublish.size() > ringCapacity) {
        pendingPublish.pollFirst();
      }
    }
  }

  private void insertRingLocked(int seq, byte[] bytes) {
    if (ringCapacity == 0 || bytes.length != frameBytes) {
      return;
    }
    int slot = (int) (Integer.toUnsignedLong(seq) % ringCapacity);
    if (!ringValid[slot]) {
      ringCount++;
    }
    System.arraycopy(bytes, 0, ring, slot * frameBytes, frameBytes);
    ringSeq[slot] = seq;
    ringValid[slot] = true;
  }

  private byte[] getFrameLocked(int seq) {
    if (ringCapacity == 0) {
      return null;
    }
    int slot = (int) (Integer.toUnsignedLong(seq) % ringCapacity);
    if (!ringValid[slot] || ringSeq[slot] != seq) {
      return null;
    }
    return Arrays.copyOfRange(ring, slot * frameBytes, (slot + 1) * frameBytes);
  }

  private byte[] getFrame(int seq) {
    synchronized (mutex) {
      return getFrameLocked(seq);
    }
  }

  private int bufferFirstSeqLocked() {
    return ringCount == 0 ? nextSeq : nextSeq - ringCount;
  }

  // ---------------- sampling ----------------

  private void warnOnceGetterThrew() {
    if (!getterThrewWarned.getAndSet(true)) {
      reportWarning("BananaSimRecorder: a registered getter/hook threw; that sample streams as NaN.");
    }
  }

  private void cacheDsForNotifier(DsSnapshot ds) {
    dsEnabled.set(ds.enabled);
    dsTest.set(ds.test);
    dsAuto.set(ds.autonomous);
    dsTeleop.set(ds.teleop);
    dsFms.set(ds.fmsAttached);
    dsMatchTimeS = (float) ds.matchTimeS;
  }

  private DsSnapshot readDsCached() {
    DsSnapshot ds = new DsSnapshot();
    ds.enabled = dsEnabled.get();
    ds.test = dsTest.get();
    ds.autonomous = dsAuto.get();
    ds.teleop = dsTeleop.get();
    ds.fmsAttached = dsFms.get();
    ds.matchTimeS = dsMatchTimeS;
    return ds;
  }

  private void startNotifier() {
    highRateActive.set(true);
    lastHighRateSampleS = -1.0;
    notifier.startPeriodic(highRatePeriodS);
  }

  private void highRateTick() {
    if (!started || !highRateActive.get()) {
      return;
    }
    double nowS = nowS();
    if (!dsEnabled.get() && lastHighRateSampleS >= 0.0
        && (nowS - lastHighRateSampleS) < DISABLED_PERIOD_S - 1e-9) {
      return;
    }
    lastHighRateSampleS = nowS;
    sampleFrame(nowS, readDsCached(), true);
  }

  private static void writeMechSample(float[] values, int base, MechSample sample) {
    values[base] = (float) sample.appliedVolts;
    values[base + 1] = sample.command.mode.id;
    values[base + 2] = (float) sample.command.demand;
    values[base + 3] = (float) sample.position;
    values[base + 4] = (float) sample.velocity;
    values[base + 5] = (float) sample.statorCurrentA;
    values[base + 6] = (float) sample.supplyCurrentA;
  }

  private void sampleFrame(double sampleTimeS, DsSnapshot ds, boolean highRate) {
    float[] values = new float[channelCount];
    Arrays.fill(values, Float.NaN);

    for (Mechanism mech : mechanisms) {
      if (mech.channels.isEmpty()) {
        continue;
      }
      int base = mech.channels.get(0).index;
      try {
        if (mech.kind.equals("battery")) {
          values[base] = (float) RobotController.getBatteryVoltage();
          if (mech.batteryCurrentFn != null) {
            values[base + 1] = (float) mech.batteryCurrentFn.getAsDouble();
          }
        } else if (mech.imuFn != null) {
          ImuSample imu = mech.imuFn.get();
          values[base] = (float) imu.gyroRateXRadS;
          values[base + 1] = (float) imu.gyroRateYRadS;
          values[base + 2] = (float) imu.gyroRateZRadS;
          values[base + 3] = (float) imu.accelXMps2;
          values[base + 4] = (float) imu.accelYMps2;
          values[base + 5] = (float) imu.accelZMps2;
          values[base + 6] = (float) imu.yawRad;
        } else if (mech.singleFn != null) {
          writeMechSample(values, base, mech.singleFn.get());
        } else if (mech.pairFn != null) {
          MechSample[] pair = mech.pairFn.get();
          writeMechSample(values, base, pair[0]);
          writeMechSample(values, base + 7, pair[1]);
        } else if (mech.swerveFn != null) {
          SwerveSample swerve = mech.swerveFn.get();
          int offset = base;
          for (SwerveModuleSample module : swerve.modules) {
            writeMechSample(values, offset, module.steer);
            writeMechSample(values, offset + 7, module.drive);
            offset += 14;
          }
          values[offset] = (float) swerve.measuredSpeeds.vxMetersPerSecond;
          values[offset + 1] = (float) swerve.measuredSpeeds.vyMetersPerSecond;
          values[offset + 2] = (float) swerve.measuredSpeeds.omegaRadiansPerSecond;
          values[offset + 3] = (float) swerve.gyroYawRad;
        }
      } catch (Throwable t) {
        warnOnceGetterThrew();
      }
    }

    try {
      if (poseKind == PoseKind.POSE2D && pose2dFn != null) {
        Pose2d pose = pose2dFn.get();
        values[poseChannels.get(0).index] = (float) pose.getX();
        values[poseChannels.get(1).index] = (float) pose.getY();
        values[poseChannels.get(2).index] = (float) pose.getRotation().getRadians();
      } else if (poseKind == PoseKind.POSE3D && pose3dFn != null) {
        Pose3d pose = pose3dFn.get();
        values[poseChannels.get(0).index] = (float) pose.getX();
        values[poseChannels.get(1).index] = (float) pose.getY();
        values[poseChannels.get(2).index] = (float) pose.getZ();
        values[poseChannels.get(3).index] = (float) pose.getRotation().getX();
        values[poseChannels.get(4).index] = (float) pose.getRotation().getY();
        values[poseChannels.get(5).index] = (float) pose.getRotation().getZ();
      }
    } catch (Throwable t) {
      warnOnceGetterThrew();
    }

    for (LimelightChannels ll : limelights) {
      sampleLimelight(ll, values);
    }

    int flags = 0;
    if (ds.enabled) {
      flags |= FrameFlags.ENABLED;
    }
    if (ds.test) {
      flags |= FrameFlags.TEST;
    }
    if (ds.autonomous) {
      flags |= FrameFlags.AUTO;
    }
    if (ds.teleop) {
      flags |= FrameFlags.TELEOP;
    }
    if (ds.fmsAttached) {
      flags |= FrameFlags.FMS;
    }
    if (highRate) {
      flags |= FrameFlags.HIGH_RATE;
    }

    int recordingId = currentRecordingId.get();

    List<SoftLimit> limits;
    synchronized (mutex) {
      limits = new ArrayList<>(softLimits);
    }
    List<String> breached = new ArrayList<>();
    for (SoftLimit limit : limits) {
      for (int index : limit.posChannelIndices) {
        float pos = values[index];
        if (Float.isFinite(pos) && (pos < limit.minPos || pos > limit.maxPos)) {
          breached.add(limit.name);
          break;
        }
      }
    }

    synchronized (mutex) {
      int seq = nextSeq++;
      byte[] bytes = encodeFrame(
          flags, schemaHash, seq, recordingId, sampleTimeS, (float) ds.matchTimeS, values);
      insertRingLocked(seq, bytes);
      if (recordingId != 0 && recordingId == currentRecordingId.get()) {
        recordingHasFrames.set(true);
        recordingLastSeq.set(seq);
      }
      softLimitFlags = breached;
      if (recordingId != 0) {
        for (String name : breached) {
          if (!softLimitLatched.contains(name)) {
            softLimitLatched.add(name);
          }
        }
      }
      pendingPublish.addLast(bytes);
      while (pendingPublish.size() > ringCapacity) {
        pendingPublish.pollFirst();
      }
    }
  }

  private void sampleLimelight(LimelightChannels ll, float[] values) {
    if (ll.channels.isEmpty()) {
      return;
    }
    int base = ll.channels.get(0).index;
    try {
      double tv = ll.tvSub.get();
      values[base] = (float) tv;
      values[base + 5] = (float) ll.clSub.get();
      values[base + 6] = (float) ll.tlSub.get();
      if (tv < 0.5) {
        return; // no target: tx/ty/ta/tid/botpose/stddev stay NaN, never stale zeros
      }
      values[base + 1] = (float) ll.txSub.get();
      values[base + 2] = (float) ll.tySub.get();
      values[base + 3] = (float) ll.taSub.get();
      values[base + 4] = (float) ll.tidSub.get();

      double[] botpose = ll.botposeBlueSub.get();
      if (botpose.length < 11) {
        botpose = ll.botposeSub.get();
      }
      if (botpose.length >= 11) {
        for (int i = 0; i < 11; i++) {
          values[base + 7 + i] = (float) botpose[i];
        }
      }
      double[] stddevs = ll.stddevsSub.get();
      for (int i = 0; i < Math.min(stddevs.length, 6); i++) {
        values[base + 18 + i] = (float) stddevs[i];
      }
    } catch (Throwable t) {
      // NT reads are not user getters; leave NaNs rather than warn-spam.
    }
  }

  private void publishPendingFrames(boolean streamFrames) {
    List<byte[]> drained = new ArrayList<>();
    synchronized (mutex) {
      if (!streamFrames) {
        pendingPublish.clear(); // ring still records; state-only on FMS
        return;
      }
      int take = Math.min(pendingPublish.size(), PUBLISH_MAX_FRAMES_PER_UPDATE);
      for (int i = 0; i < take; i++) {
        drained.add(pendingPublish.pollFirst());
      }
    }
    List<byte[]> message = new ArrayList<>();
    for (byte[] bytes : drained) {
      message.add(bytes);
      if (message.size() >= PUBLISH_BATCH_FRAMES) {
        framesPub.set(concat(message));
        message.clear();
      }
    }
    if (!message.isEmpty()) {
      framesPub.set(concat(message));
    }
  }

  private static byte[] concat(List<byte[]> parts) {
    int total = 0;
    for (byte[] part : parts) {
      total += part.length;
    }
    byte[] out = new byte[total];
    int offset = 0;
    for (byte[] part : parts) {
      System.arraycopy(part, 0, out, offset, part.length);
      offset += part.length;
    }
    return out;
  }

  // ---------------- recording lifecycle ----------------

  private List<String> defaultActive() {
    List<String> names = new ArrayList<>();
    for (Mechanism mech : mechanisms) {
      names.add(mech.name);
    }
    return names;
  }

  private void openRecording() {
    int counter = ++recordingCounter;
    while ((counter & 0xFFFF) == 0) {
      counter = ++recordingCounter;
    }
    RecordingMeta meta = new RecordingMeta();
    meta.id = ((bootId & 0xFFFF) << 16) | (counter & 0xFFFF);
    if (!pendingLabel.isEmpty()) {
      meta.label = pendingLabel;
    } else {
      meta.label = String.format(Locale.ROOT, "test_%03d", counter);
    }
    meta.active = pendingActiveSet ? pendingActive : defaultActive();
    synchronized (mutex) {
      meta.firstSeq = nextSeq;
      meta.lastSeq = nextSeq - 1;
      meta.events = new ArrayList<>(pendingEvents);
      for (EventMarker event : meta.events) {
        event.seq = meta.firstSeq;
      }
      pendingEvents.clear();
      softLimitLatched.clear();
    }
    recording = meta;
    recordingState = RecordingState.RECORDING;
    bundleAvailable = false;
    bundleAcked = false;
    bundleChunks.clear();
    bundleMetaJson = "";
    pendingLabel = "";
    pendingActive = new ArrayList<>();
    pendingActiveSet = false;
    recordingHasFrames.set(false);
    recordingLastSeq.set(recording.lastSeq);
    currentRecordingId.set(recording.id);
    stateDirty = true;
  }

  private static String eventsJson(List<EventMarker> events) {
    StringBuilder out = new StringBuilder("[");
    for (int i = 0; i < events.size(); i++) {
      if (i > 0) {
        out.append(',');
      }
      EventMarker event = events.get(i);
      out.append("{\"seq\":").append(Integer.toUnsignedLong(event.seq))
          .append(",\"fpgaTimeS\":").append(formatDouble(event.fpgaTimeS))
          .append(",\"text\":").append(quoteJson(event.text)).append('}');
    }
    return out.append(']').toString();
  }

  private void finalizeRecording() {
    currentRecordingId.set(0);
    if (recordingState != RecordingState.RECORDING) {
      return;
    }
    recordingState = RecordingState.READY;
    recording.hasFrames = recordingHasFrames.get();
    if (recording.hasFrames) {
      recording.lastSeq = recordingLastSeq.get();
    }

    List<byte[]> framesPayloadParts = new ArrayList<>();
    int present = 0;
    int actualFirst = recording.firstSeq;
    int actualLast = recording.lastSeq;
    boolean haveActual = false;
    if (recording.hasFrames) {
      long span = seqDistance(recording.firstSeq, recording.lastSeq);
      for (long i = 0; i <= span; i++) {
        int seq = recording.firstSeq + (int) i;
        byte[] bytes = getFrame(seq);
        if (bytes == null) {
          continue;
        }
        int[] header = decodeFrameHeader(bytes);
        if (header == null || header[2] != recording.id || header[0] != schemaHash) {
          continue;
        }
        if (!haveActual) {
          actualFirst = seq;
          haveActual = true;
        }
        actualLast = seq;
        present++;
        framesPayloadParts.add(bytes);
      }
    }
    long expected = recording.hasFrames
        ? seqDistance(recording.firstSeq, recording.lastSeq) + 1
        : 0;
    boolean truncated = present < expected;

    List<String> latched;
    synchronized (mutex) {
      latched = new ArrayList<>(softLimitLatched);
    }

    String metaJson = "{\"recordingId\":" + Integer.toUnsignedLong(recording.id)
        + ",\"bootId\":" + Integer.toUnsignedLong(bootId)
        + ",\"schemaHash\":" + Integer.toUnsignedLong(schemaHash)
        + ",\"label\":" + quoteJson(recording.label)
        + ",\"active\":" + stringArrayJson(recording.active)
        + ",\"firstSeq\":" + Integer.toUnsignedLong(recording.firstSeq)
        + ",\"lastSeq\":" + Integer.toUnsignedLong(recording.lastSeq)
        + ",\"bundleFirstSeq\":"
        + Integer.toUnsignedLong(haveActual ? actualFirst : recording.firstSeq)
        + ",\"bundleLastSeq\":"
        + Integer.toUnsignedLong(haveActual ? actualLast : recording.lastSeq)
        + ",\"frameCount\":" + present
        + ",\"expectedFrameCount\":" + expected
        + ",\"truncated\":" + truncated
        + ",\"channelCount\":" + channelCount
        + ",\"frameBytes\":" + frameBytes
        + ",\"events\":" + eventsJson(recording.events)
        + ",\"softLimitLatched\":" + stringArrayJson(latched) + "}";

    byte[] schemaBytes = schemaJson.getBytes(StandardCharsets.UTF_8);
    byte[] metaBytes = metaJson.getBytes(StandardCharsets.UTF_8);
    byte[] framesPayload = concat(framesPayloadParts);
    ByteBuffer payloadBuffer = ByteBuffer.allocate(
        4 + 4 + schemaBytes.length + 4 + metaBytes.length + framesPayload.length)
        .order(ByteOrder.LITTLE_ENDIAN);
    payloadBuffer.put(new byte[] {'B', 'S', 'B', '1'});
    payloadBuffer.putInt(schemaBytes.length);
    payloadBuffer.put(schemaBytes);
    payloadBuffer.putInt(metaBytes.length);
    payloadBuffer.put(metaBytes);
    payloadBuffer.put(framesPayload);
    byte[] payload = payloadBuffer.array();

    String sha = sha256Hex(payload);
    int numChunks = (payload.length + BUNDLE_CHUNK_BYTES - 1) / BUNDLE_CHUNK_BYTES;
    bundleChunks.clear();
    for (int i = 0; i < numChunks; i++) {
      int offset = i * BUNDLE_CHUNK_BYTES;
      int len = Math.min(BUNDLE_CHUNK_BYTES, payload.length - offset);
      bundleChunks.add(encodeChunkFrame(recording.id, i, numChunks, payload, offset, len));
    }

    bundleSha256 = sha;
    bundleMetaJson = "{\"bundleId\":" + quoteJson("rec_" + Integer.toUnsignedLong(recording.id))
        + ",\"bundleSeq\":" + Integer.toUnsignedLong(recording.id)
        + ",\"recordingId\":" + Integer.toUnsignedLong(recording.id)
        + ",\"bootId\":" + Integer.toUnsignedLong(bootId)
        + ",\"robotName\":" + quoteJson(robotName)
        + ",\"schemaHash\":" + Integer.toUnsignedLong(schemaHash)
        + ",\"label\":" + quoteJson(recording.label)
        + ",\"active\":" + stringArrayJson(recording.active)
        + ",\"firstSeq\":" + Integer.toUnsignedLong(recording.firstSeq)
        + ",\"lastSeq\":" + Integer.toUnsignedLong(recording.lastSeq)
        + ",\"bundleFirstSeq\":"
        + Integer.toUnsignedLong(haveActual ? actualFirst : recording.firstSeq)
        + ",\"bundleLastSeq\":"
        + Integer.toUnsignedLong(haveActual ? actualLast : recording.lastSeq)
        + ",\"totalBytes\":" + payload.length
        + ",\"chunkSize\":" + BUNDLE_CHUNK_BYTES
        + ",\"numChunks\":" + numChunks
        + ",\"sha256\":" + quoteJson(sha)
        + ",\"sampleCount\":" + present
        + ",\"frameCount\":" + present
        + ",\"expectedFrameCount\":" + expected
        + ",\"truncated\":" + truncated + "}";
    bundleAvailable = true;
    bundleAcked = false;
    transferMetaPub.set(bundleMetaJson);
    stateDirty = true;
  }

  // ---------------- desktop requests ----------------

  private void serviceRequests(double nowS, DsSnapshot ds) {
    TimestampedString[] queue = requestSub.readQueue();
    boolean fmsEnabled = ds.fmsAttached && ds.enabled;
    for (TimestampedString sample : queue) {
      if (fmsEnabled) {
        continue; // requests are ignored while FMS-enabled, no exceptions
      }
      Map<String, Object> request = JsonMini.parseObject(sample.value);
      if (request == null) {
        continue;
      }
      if ("BACKFILL_ROLLING".equals(getString(request, "type"))) {
        handleRollingBackfill(nowS, request);
        continue;
      }
      Integer recordingId = getU32(request, "recordingId");
      if (recordingId == null || recordingId == 0 || recordingId != recording.id
          || recordingState == RecordingState.IDLE) {
        continue; // only the most recent recording is ever honored
      }
      String type = getString(request, "type");
      if ("BACKFILL".equals(type)) {
        handleBackfill(nowS, request);
      } else if ("REQUEST_BUNDLE".equals(type)) {
        handleBundleRequest(nowS);
      } else if ("BUNDLE_ACK".equals(type)) {
        handleBundleAck(request);
      }
    }
  }

  private static List<int[]> parseRanges(Map<String, Object> request) {
    List<int[]> ranges = new ArrayList<>();
    Object rangesObj = request.get("ranges");
    if (rangesObj instanceof List) {
      for (Object item : (List<?>) rangesObj) {
        if (item instanceof Map) {
          @SuppressWarnings("unchecked")
          Map<String, Object> rangeMap = (Map<String, Object>) item;
          Integer from = getU32(rangeMap, "fromSeq");
          Integer to = getU32(rangeMap, "toSeq");
          if (from != null && to != null) {
            ranges.add(new int[] {from, to});
          }
        }
      }
    }
    return ranges;
  }

  private void handleBackfill(double nowS, Map<String, Object> request) {
    if (nowS - lastBackfillS < BACKFILL_MIN_INTERVAL_S) {
      return; // rate-limited; desktop retries
    }
    List<int[]> ranges = parseRanges(request);
    if (ranges.isEmpty()) {
      Integer from = getU32(request, "fromSeq");
      Integer to = getU32(request, "toSeq");
      if (from != null && to != null) {
        ranges.add(new int[] {from, to});
      }
    }
    if (ranges.isEmpty() || !recording.hasFrames) {
      return;
    }
    lastBackfillS = nowS;

    long lastRel = seqDistance(recording.firstSeq, recording.lastSeq);
    int sent = 0;
    List<byte[]> message = new ArrayList<>();
    for (int[] range : ranges) {
      long fromRel = Math.max(seqDistance(recording.firstSeq, range[0]), 0);
      long toRel = Math.min(seqDistance(recording.firstSeq, range[1]), lastRel);
      for (long rel = fromRel; rel <= toRel && sent < BACKFILL_MAX_FRAMES_PER_REQUEST; rel++) {
        int seq = recording.firstSeq + (int) rel;
        byte[] bytes = getFrame(seq);
        if (bytes == null) {
          continue;
        }
        int[] header = decodeFrameHeader(bytes);
        if (header == null || header[2] != recording.id) {
          continue;
        }
        message.add(bytes);
        sent++;
        if (message.size() >= PUBLISH_BATCH_FRAMES) {
          backfillPub.set(concat(message));
          message.clear();
        }
      }
      if (sent >= BACKFILL_MAX_FRAMES_PER_REQUEST) {
        break;
      }
    }
    if (!message.isEmpty()) {
      backfillPub.set(concat(message));
    }
  }

  private void handleRollingBackfill(double nowS, Map<String, Object> request) {
    if (nowS - lastRollingBackfillS < BACKFILL_MIN_INTERVAL_S) {
      return; // rate-limited; desktop retries
    }
    List<int[]> ranges = parseRanges(request);
    if (ranges.isEmpty()) {
      return;
    }
    lastRollingBackfillS = nowS;

    int next;
    synchronized (mutex) {
      next = nextSeq;
    }
    if (next == 0) {
      return;
    }
    int newest = next - 1;
    int oldestAllowed = newest - (ROLLING_BACKFILL_WINDOW_FRAMES - 1);

    int sent = 0;
    List<byte[]> message = new ArrayList<>();
    for (int[] range : ranges) {
      long fromRel = Math.max(seqDistance(oldestAllowed, range[0]), 0);
      long toRel = Math.min(
          seqDistance(oldestAllowed, range[1]), (long) ROLLING_BACKFILL_WINDOW_FRAMES - 1);
      for (long rel = fromRel;
          rel <= toRel && sent < ROLLING_BACKFILL_MAX_FRAMES_PER_REQUEST;
          rel++) {
        int seq = oldestAllowed + (int) rel;
        byte[] bytes = getFrame(seq);
        if (bytes == null) {
          continue;
        }
        message.add(bytes);
        sent++;
        if (message.size() >= PUBLISH_BATCH_FRAMES) {
          backfillPub.set(concat(message));
          message.clear();
        }
      }
      if (sent >= ROLLING_BACKFILL_MAX_FRAMES_PER_REQUEST) {
        break;
      }
    }
    if (!message.isEmpty()) {
      backfillPub.set(concat(message));
    }
  }

  private void handleBundleRequest(double nowS) {
    if (recordingState != RecordingState.READY || !bundleAvailable) {
      return;
    }
    if (nowS - lastBundleS < BUNDLE_MIN_INTERVAL_S) {
      return; // rate-limited; desktop retries
    }
    lastBundleS = nowS;
    transferMetaPub.set(bundleMetaJson);
    for (byte[] chunk : bundleChunks) {
      transferChunkPub.set(chunk);
    }
  }

  private void handleBundleAck(Map<String, Object> request) {
    if (recordingState != RecordingState.READY || !bundleAvailable) {
      return;
    }
    String sha = getString(request, "sha256");
    if (sha != null && !sha.isEmpty() && !sha.equals(bundleSha256)) {
      return; // ack for different bytes than we sent; keep bundle unacked
    }
    if (!bundleAcked) {
      bundleAcked = true;
      stateDirty = true;
    }
  }

  // ---------------- state ----------------

  private String recordingStateString() {
    switch (recordingState) {
      case RECORDING:
        return "RECORDING";
      case READY:
        return "READY";
      default:
        return "IDLE";
    }
  }

  private static String modeString(DsSnapshot ds) {
    if (ds.test) {
      return "test";
    }
    if (ds.autonomous) {
      return "auto";
    }
    if (ds.teleop) {
      return "teleop";
    }
    return "disabled";
  }

  private String buildStateJson(DsSnapshot ds, String[] outSignature) {
    int bufferFirstSeq;
    int next;
    List<String> softFlags;
    List<String> softLatched;
    synchronized (mutex) {
      bufferFirstSeq = bufferFirstSeqLocked();
      next = nextSeq;
      softFlags = new ArrayList<>(softLimitFlags);
      softLatched = new ArrayList<>(softLimitLatched);
    }
    boolean hasRecording = recordingState != RecordingState.IDLE;
    long stateLastSeq = recordingState == RecordingState.RECORDING && recordingHasFrames.get()
        ? Integer.toUnsignedLong(recordingLastSeq.get())
        : Integer.toUnsignedLong(recording.lastSeq);
    String recordingJson = "{\"state\":" + quoteJson(recordingStateString())
        + ",\"id\":" + Integer.toUnsignedLong(hasRecording ? recording.id : 0)
        + ",\"label\":" + quoteJson(hasRecording ? recording.label : "")
        + ",\"active\":" + stringArrayJson(hasRecording ? recording.active : defaultActive())
        + ",\"firstSeq\":"
        + (hasRecording ? Long.toString(Integer.toUnsignedLong(recording.firstSeq)) : "null")
        + ",\"lastSeq\":" + (hasRecording ? Long.toString(stateLastSeq) : "null")
        + ",\"bundleAvailable\":" + bundleAvailable
        + ",\"bundleAcked\":" + bundleAcked
        + ",\"events\":" + eventsJson(hasRecording ? recording.events : new ArrayList<>())
        + "}";
    String fms = "{\"connected\":" + ds.fmsAttached
        + ",\"event\":" + quoteJson(ds.eventName)
        + ",\"matchType\":" + quoteJson(ds.matchType)
        + ",\"matchNum\":" + ds.matchNumber
        + ",\"alliance\":" + quoteJson(ds.alliance) + "}";
    if (outSignature != null) {
      outSignature[0] = modeString(ds) + "|" + ds.enabled + "|" + fms
          + "|" + recordingJson + "|" + stringArrayJson(softFlags)
          + "|" + streamOnFms + "|" + highRateActive.get();
    }
    return "{\"protocolVersion\":" + quoteJson(PROTOCOL_VERSION)
        + ",\"robotName\":" + quoteJson(robotName)
        + ",\"bootId\":" + Integer.toUnsignedLong(bootId)
        + ",\"schemaHash\":" + Integer.toUnsignedLong(schemaHash)
        + ",\"aliveCounter\":" + aliveCounter
        + ",\"mode\":" + quoteJson(modeString(ds))
        + ",\"enabled\":" + ds.enabled
        + ",\"fms\":" + fms
        + ",\"streamOnFms\":" + streamOnFms
        + ",\"highRate\":" + highRateActive.get()
        + ",\"recording\":" + recordingJson
        + ",\"bufferFirstSeq\":" + Integer.toUnsignedLong(bufferFirstSeq)
        + ",\"nextSeq\":" + Integer.toUnsignedLong(next)
        + ",\"softLimitFlags\":" + stringArrayJson(softFlags)
        + ",\"softLimitLatched\":" + stringArrayJson(softLatched) + "}";
  }

  private void publishState(double nowS, DsSnapshot ds) {
    String[] signature = new String[1];
    statePub.set(buildStateJson(ds, signature));
    lastStateSignature = signature[0];
    lastStatePublishS = nowS;
    stateDirty = false;
  }

  private void maybePublishState(double nowS, DsSnapshot ds) {
    String[] signature = new String[1];
    String json = buildStateJson(ds, signature);
    if (stateDirty || !signature[0].equals(lastStateSignature)
        || (nowS - lastStatePublishS) >= STATE_PERIOD_S) {
      statePub.set(json);
      lastStateSignature = signature[0];
      lastStatePublishS = nowS;
      stateDirty = false;
    }
  }

  // ---------------- WPILib touch points ----------------

  private static double nowS() {
    return Timer.getFPGATimestamp();
  }

  private static DsSnapshot readDriverStation() {
    DsSnapshot ds = new DsSnapshot();
    ds.enabled = DriverStation.isEnabled();
    ds.test = DriverStation.isTest();
    ds.autonomous = DriverStation.isAutonomous();
    ds.teleop = DriverStation.isTeleop();
    ds.fmsAttached = DriverStation.isFMSAttached();
    double matchTime = DriverStation.getMatchTime();
    ds.matchTimeS = matchTime >= 0.0 ? matchTime : Double.NaN;
    ds.eventName = DriverStation.getEventName();
    switch (DriverStation.getMatchType()) {
      case Practice:
        ds.matchType = "practice";
        break;
      case Qualification:
        ds.matchType = "qualification";
        break;
      case Elimination:
        ds.matchType = "elimination";
        break;
      default:
        ds.matchType = "none";
        break;
    }
    ds.matchNumber = DriverStation.getMatchNumber();
    DriverStation.getAlliance().ifPresent(
        alliance -> ds.alliance = alliance == DriverStation.Alliance.Red ? "red" : "blue");
    return ds;
  }

  private static void reportWarning(String message) {
    DriverStation.reportWarning(message, false);
  }

  // ---------------- encoding / JSON helpers (pure) ----------------

  /**
   * Encodes one frame exactly as the C++ detail::EncodeFrame and the desktop
   * FrameCodec do. Package-private for the golden-frame test vector; the
   * byte layout is the /BananaSim v3 wire format and must not drift.
   * Golden vector (asserted byte-exact in Tests/Recording/FrameCodecTest.cpp):
   * encodeFrame(0x23, 0xDEADBEEF, 0x01020304, 0x5A310001, 1234.5, 135.25f,
   *   {4.5f, -0.25f, NaN, 0f, 0.001f, -12f, 60f}) ==
   * 5eba0123efbeadde040302010100315a00000000004a9340004007430000904000
   * 0080be0000c07f000000006f12833a000040c100007042
   */
  static byte[] encodeFrame(
      int flags, int schemaHash, int seq, int recordingId,
      double fpgaTimeS, float matchTimeS, float[] values) {
    ByteBuffer buffer = ByteBuffer.allocate(FRAME_HEADER_BYTES + values.length * 4)
        .order(ByteOrder.LITTLE_ENDIAN);
    buffer.putShort((short) FRAME_MAGIC);
    buffer.put((byte) FRAME_LAYOUT_VERSION);
    buffer.put((byte) flags);
    buffer.putInt(schemaHash);
    buffer.putInt(seq);
    buffer.putInt(recordingId);
    buffer.putDouble(fpgaTimeS);
    buffer.putFloat(matchTimeS);
    for (float value : values) {
      buffer.putFloat(value);
    }
    return buffer.array();
  }

  /** Returns {schemaHash, seq, recordingId} or null on a short buffer/bad magic. */
  private static int[] decodeFrameHeader(byte[] data) {
    if (data == null || data.length < FRAME_HEADER_BYTES) {
      return null;
    }
    ByteBuffer buffer = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
    if ((buffer.getShort(0) & 0xFFFF) != FRAME_MAGIC) {
      return null;
    }
    return new int[] {buffer.getInt(4), buffer.getInt(8), buffer.getInt(12)};
  }

  private static byte[] encodeChunkFrame(
      int bundleSeq, int chunkIndex, int numChunks, byte[] payload, int offset, int length) {
    ByteBuffer buffer = ByteBuffer.allocate(16 + length).order(ByteOrder.LITTLE_ENDIAN);
    buffer.putInt(bundleSeq);
    buffer.putInt(chunkIndex);
    buffer.putInt(numChunks);
    buffer.putInt(length);
    buffer.put(payload, offset, length);
    return buffer.array();
  }

  /** FNV-1a 32 over UTF-8 bytes, identical to the C++ detail::Fnv1a32. */
  static int fnv1a32(String text) {
    int hash = 0x811C9DC5;
    for (byte b : text.getBytes(StandardCharsets.UTF_8)) {
      hash ^= b & 0xFF;
      hash *= 16777619;
    }
    return hash == 0 ? 1 : hash;
  }

  /** Signed distance from {@code from} to {@code to} in wrapping u32 seq space. */
  private static long seqDistance(int from, int to) {
    return to - from;
  }

  private static String sha256Hex(byte[] data) {
    try {
      byte[] digest = MessageDigest.getInstance("SHA-256").digest(data);
      StringBuilder out = new StringBuilder(digest.length * 2);
      for (byte b : digest) {
        out.append(String.format(Locale.ROOT, "%02x", b & 0xFF));
      }
      return out.toString();
    } catch (NoSuchAlgorithmException e) {
      return "";
    }
  }

  private static String quoteJson(String s) {
    StringBuilder out = new StringBuilder(s.length() + 2);
    out.append('"');
    for (int i = 0; i < s.length(); i++) {
      char c = s.charAt(i);
      switch (c) {
        case '"':
          out.append("\\\"");
          break;
        case '\\':
          out.append("\\\\");
          break;
        case '\b':
          out.append("\\b");
          break;
        case '\f':
          out.append("\\f");
          break;
        case '\n':
          out.append("\\n");
          break;
        case '\r':
          out.append("\\r");
          break;
        case '\t':
          out.append("\\t");
          break;
        default:
          if (c < 0x20) {
            out.append(String.format(Locale.ROOT, "\\u%04x", (int) c));
          } else {
            out.append(c);
          }
          break;
      }
    }
    return out.append('"').toString();
  }

  private static String formatDouble(double v) {
    if (!Double.isFinite(v)) {
      return "0";
    }
    return String.format(Locale.ROOT, "%.15g", v);
  }

  private static String stringArrayJson(List<String> items) {
    StringBuilder out = new StringBuilder("[");
    for (int i = 0; i < items.size(); i++) {
      if (i > 0) {
        out.append(',');
      }
      out.append(quoteJson(items.get(i)));
    }
    return out.append(']').toString();
  }

  private static String getString(Map<String, Object> map, String key) {
    Object value = map.get(key);
    return value instanceof String ? (String) value : null;
  }

  private static Integer getU32(Map<String, Object> map, String key) {
    Object value = map.get(key);
    if (value instanceof Number) {
      return (int) ((Number) value).longValue();
    }
    return null;
  }

  /** Minimal JSON parser for desktop Request objects (no external deps). */
  private static final class JsonMini {
    private final String src;
    private int pos = 0;

    private JsonMini(String src) {
      this.src = src;
    }

    static Map<String, Object> parseObject(String text) {
      if (text == null) {
        return null;
      }
      try {
        JsonMini parser = new JsonMini(text);
        Object value = parser.parseValue();
        parser.skipWhitespace();
        if (parser.pos != parser.src.length() || !(value instanceof Map)) {
          return null;
        }
        @SuppressWarnings("unchecked")
        Map<String, Object> map = (Map<String, Object>) value;
        return map;
      } catch (RuntimeException e) {
        return null;
      }
    }

    private void skipWhitespace() {
      while (pos < src.length() && Character.isWhitespace(src.charAt(pos))) {
        pos++;
      }
    }

    private char peek() {
      skipWhitespace();
      if (pos >= src.length()) {
        throw new IllegalArgumentException("unexpected end");
      }
      return src.charAt(pos);
    }

    private Object parseValue() {
      char c = peek();
      switch (c) {
        case '{':
          return parseMap();
        case '[':
          return parseList();
        case '"':
          return parseString();
        case 't':
          expect("true");
          return Boolean.TRUE;
        case 'f':
          expect("false");
          return Boolean.FALSE;
        case 'n':
          expect("null");
          return null;
        default:
          return parseNumber();
      }
    }

    private void expect(String literal) {
      if (!src.startsWith(literal, pos)) {
        throw new IllegalArgumentException("bad literal");
      }
      pos += literal.length();
    }

    private Map<String, Object> parseMap() {
      Map<String, Object> map = new LinkedHashMap<>();
      pos++; // {
      if (peek() == '}') {
        pos++;
        return map;
      }
      while (true) {
        String key = parseString();
        if (peek() != ':') {
          throw new IllegalArgumentException("expected :");
        }
        pos++;
        map.put(key, parseValue());
        char next = peek();
        if (next == '}') {
          pos++;
          return map;
        }
        if (next != ',') {
          throw new IllegalArgumentException("expected ,");
        }
        pos++;
      }
    }

    private List<Object> parseList() {
      List<Object> list = new ArrayList<>();
      pos++; // [
      if (peek() == ']') {
        pos++;
        return list;
      }
      while (true) {
        list.add(parseValue());
        char next = peek();
        if (next == ']') {
          pos++;
          return list;
        }
        if (next != ',') {
          throw new IllegalArgumentException("expected ,");
        }
        pos++;
      }
    }

    private String parseString() {
      if (peek() != '"') {
        throw new IllegalArgumentException("expected string");
      }
      pos++;
      StringBuilder out = new StringBuilder();
      while (pos < src.length()) {
        char c = src.charAt(pos++);
        if (c == '"') {
          return out.toString();
        }
        if (c == '\\' && pos < src.length()) {
          char esc = src.charAt(pos++);
          switch (esc) {
            case 'n':
              out.append('\n');
              break;
            case 't':
              out.append('\t');
              break;
            case 'r':
              out.append('\r');
              break;
            case 'b':
              out.append('\b');
              break;
            case 'f':
              out.append('\f');
              break;
            case 'u':
              if (pos + 4 > src.length()) {
                throw new IllegalArgumentException("bad unicode escape");
              }
              out.append((char) Integer.parseInt(src.substring(pos, pos + 4), 16));
              pos += 4;
              break;
            default:
              out.append(esc);
              break;
          }
        } else {
          out.append(c);
        }
      }
      throw new IllegalArgumentException("unterminated string");
    }

    private Double parseNumber() {
      int start = pos;
      while (pos < src.length() && "-+0123456789.eE".indexOf(src.charAt(pos)) >= 0) {
        pos++;
      }
      if (start == pos) {
        throw new IllegalArgumentException("bad value");
      }
      return Double.parseDouble(src.substring(start, pos));
    }
  }
}
