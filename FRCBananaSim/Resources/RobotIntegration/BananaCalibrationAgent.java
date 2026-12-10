package frc.robot.calibration;

import edu.wpi.first.networktables.ConnectionInfo;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawPublisher;
import edu.wpi.first.networktables.RawTopic;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.StringTopic;
import edu.wpi.first.networktables.TimestampedString;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.time.Instant;
import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;

/**
 * Drop-in WPILib Java integration helper for FRCBananaSim's /BananaCal v2.0.0 protocol.
 *
 * <p>Zero external dependencies beyond WPILib NetworkTables and the standard JDK.
 * Works identically on a real RoboRIO and in desktop simulation ({@code simulateJava}).
 *
 * <p>Teams register tests that invoke their own subsystem/module methods so clamps,
 * interlocks, sequencing, and coordination are never bypassed.
 */
public class BananaCalibrationAgent {
    public static final String PROTOCOL_VERSION = "2.0.0";
    public static final String TOPIC_PROTOCOL_VERSION = "/BananaCal/ProtocolVersion";
    public static final String TOPIC_COMMAND = "/BananaCal/Command";
    public static final String TOPIC_RESPONSE = "/BananaCal/Response";
    public static final String TOPIC_STATUS = "/BananaCal/Status";
    public static final String TOPIC_HEARTBEAT = "/BananaCal/Heartbeat";
    public static final String TOPIC_TELEMETRY_SAMPLE = "/BananaCal/Telemetry/Sample";
    public static final String TOPIC_TRANSFER_META = "/BananaCal/Transfer/Meta";
    public static final String TOPIC_TRANSFER_CHUNK = "/BananaCal/Transfer/Chunk";

    public enum SupervisorState {
        IDLE,
        PREFLIGHT_OK,
        RUNNING,
        COMPLETE,
        ABORTED,
        FAULT
    }

    /** Mode ids match the C++ agent / /BananaCal live-telemetry protocol exactly. */
    public enum MotorControlMode {
        VOLTAGE(0, "Voltage"),
        DUTY_CYCLE(1, "DutyCycle"),
        TORQUE_CURRENT(2, "TorqueCurrent"),
        POSITION_VOLTAGE(3, "PositionVoltage"),
        VELOCITY_VOLTAGE(4, "VelocityVoltage"),
        DISABLED(5, "Disabled");

        public final int id;
        public final String label;

        MotorControlMode(int id, String label) {
            this.id = id;
            this.label = label;
        }
    }

    public enum NeutralMode {
        BRAKE,
        COAST
    }

    public static final class MotorCommand {
        public MotorControlMode mode = MotorControlMode.DISABLED;
        public double demand = 0.0;
        public NeutralMode neutralMode = NeutralMode.BRAKE;
        public double statorCurrentLimit = 60.0;
        public double supplyCurrentLimit = 40.0;

        public void setVoltage(double volts) {
            mode = MotorControlMode.VOLTAGE;
            demand = volts;
        }

        public void setDutyCycle(double duty) {
            mode = MotorControlMode.DUTY_CYCLE;
            demand = duty;
        }

        public void setDisabled() {
            mode = MotorControlMode.DISABLED;
            demand = 0.0;
        }

        public static MotorCommand voltage(double volts) {
            MotorCommand c = new MotorCommand();
            c.setVoltage(volts);
            return c;
        }

        public static MotorCommand dutyCycle(double duty) {
            MotorCommand c = new MotorCommand();
            c.setDutyCycle(duty);
            return c;
        }

        public static MotorCommand disabled() {
            return new MotorCommand();
        }
    }

    public static final class CalibrationSample {
        public double timestampS = 0.0;
        public double batteryVoltageV = 12.6;
        public double totalCurrentA = 0.0;

        public final MotorCommand[] steerCmds = new MotorCommand[4];
        public final MotorCommand[] driveCmds = new MotorCommand[4];
        public final double[] steerPosRad = new double[4];
        public final double[] steerVelRadps = new double[4];
        public final double[] steerCurrentA = new double[4];
        public final double[] drivePosRad = new double[4];
        public final double[] driveVelRadps = new double[4];
        public final double[] driveCurrentA = new double[4];

        public double chassisX_m = 0.0;
        public double chassisY_m = 0.0;
        public double chassisYawRad = 0.0;
        public double chassisVxMps = 0.0;
        public double chassisVyMps = 0.0;
        public double chassisOmegaRadps = 0.0;

        public final MotorCommand mechCmd = new MotorCommand();
        public double mechPosSI = 0.0;
        public double mechVelSI = 0.0;
        public double mechCurrentA = 0.0;

        public final MotorCommand mechCmdB = new MotorCommand();
        public double mechPosBSI = 0.0;
        public double mechVelBSI = 0.0;
        public double mechCurrentBA = 0.0;

        public CalibrationSample() {
            for (int i = 0; i < 4; i++) {
                steerCmds[i] = new MotorCommand();
                driveCmds[i] = new MotorCommand();
            }
        }
    }

    public static final class ArgSpec {
        public String name = "";
        public String type = "double"; // double | int | bool | enum | string
        public boolean required = false;
        public double minValue = -1e9;
        public double maxValue = 1e9;
        public double defaultDouble = 0.0;
        public long defaultInt = 0;
        public boolean defaultBool = false;
        public String defaultString = "";
        public List<String> allowedEnums = new ArrayList<>();
        public String unit = "";
        public String description = "";

        public static ArgSpec doubleArg(String name, double def, double min, double max, String unit, String desc) {
            ArgSpec a = new ArgSpec();
            a.name = name;
            a.type = "double";
            a.defaultDouble = def;
            a.minValue = min;
            a.maxValue = max;
            a.unit = unit;
            a.description = desc;
            return a;
        }

        public static ArgSpec boolArg(String name, boolean def, String desc) {
            ArgSpec a = new ArgSpec();
            a.name = name;
            a.type = "bool";
            a.defaultBool = def;
            a.description = desc;
            return a;
        }

        public static ArgSpec intArg(String name, long def, long min, long max, String unit, String desc) {
            ArgSpec a = new ArgSpec();
            a.name = name;
            a.type = "int";
            a.defaultInt = def;
            a.minValue = min;
            a.maxValue = max;
            a.unit = unit;
            a.description = desc;
            return a;
        }

        public static ArgSpec enumArg(String name, String def, List<String> allowed, String desc) {
            ArgSpec a = new ArgSpec();
            a.name = name;
            a.type = "enum";
            a.defaultString = def;
            a.allowedEnums = new ArrayList<>(allowed);
            a.description = desc;
            return a;
        }

        public static ArgSpec stringArg(String name, String def, String desc) {
            ArgSpec a = new ArgSpec();
            a.name = name;
            a.type = "string";
            a.defaultString = def;
            a.description = desc;
            return a;
        }
    }

    /** Test types matching the C++ LogTestType names published in testType. */
    public enum LogTestType {
        UNKNOWN("unknown"),
        BATTERY_LOAD("battery_load"),
        STEER_SCRUB("steer_scrub"),
        DRIVE_COAST("drive_coast"),
        DRIVE_TRACTION("drive_traction"),
        FULL_SWERVE("full_swerve"),
        FLYWHEEL("flywheel"),
        INTAKE("intake"),
        ARM("arm"),
        ELEVATOR("elevator"),
        DIFFERENTIAL("differential"),
        COUPLED("coupled");

        public final String label;

        LogTestType(String label) {
            this.label = label;
        }
    }

    public static final class SafetyLimits {
        public double minPositionSI = Double.NEGATIVE_INFINITY;
        public double maxPositionSI = Double.POSITIVE_INFINITY;
        public double maxAbsVelocitySI = Double.POSITIVE_INFINITY;
        public double maxAbsCurrentA = 120.0;
        public double minBatteryVoltageV = 6.5;
        public double maxAbsSteerVoltageV = 12.0;
        public double maxAbsDriveVoltageV = 12.0;
    }

    public static final class TestDescriptor {
        public String actionId = "";
        public String displayName = "";
        public String subsystem = "";
        public String targetCategory = "";
        public String targetMechanism = "";
        public String stageLabel = "";
        public String testType = "unknown";
        public double minDurationS = 0.5;
        public double maxDurationS = 20.0;
        public double defaultHeartbeatTimeoutS = 0.5;
        public boolean requiresWheelsOffGround = false;
        public String description = "";
        public String purpose = "";
        public String requiredSetup = "";
        public String hazards = "";
        public String expectedMotionSummary = "";
        public final List<String> measuredData = new ArrayList<>();
        public final SafetyLimits defaultLimits = new SafetyLimits();
        public final List<ArgSpec> args = new ArrayList<>();

        public void setTestType(LogTestType type) {
            this.testType = (type != null) ? type.label : LogTestType.UNKNOWN.label;
        }
    }

    public interface TestLifecycle {
        default void onStart(Map<String, Object> args, CalibrationSample currentSensors) {}
        void onPeriodic(double elapsedS, Map<String, Object> args, CalibrationSample currentSensors);
        default boolean isDone(double elapsedS, Map<String, Object> args, CalibrationSample currentSensors) {
            return false;
        }
        default void onStop() {}
    }

    /** Typed argument readers matching the C++ ParsedActionArgs getters. */
    public static double getDouble(Map<String, Object> args, String key, double fallback) {
        Object v = (args != null) ? args.get(key) : null;
        return (v instanceof Number n) ? n.doubleValue() : fallback;
    }

    public static long getInt(Map<String, Object> args, String key, long fallback) {
        Object v = (args != null) ? args.get(key) : null;
        return (v instanceof Number n) ? n.longValue() : fallback;
    }

    public static boolean getBool(Map<String, Object> args, String key, boolean fallback) {
        Object v = (args != null) ? args.get(key) : null;
        return (v instanceof Boolean b) ? b : fallback;
    }

    public static String getString(Map<String, Object> args, String key, String fallback) {
        Object v = (args != null) ? args.get(key) : null;
        return (v instanceof String s) ? s : fallback;
    }

    private static final class RegisteredTest {
        final TestDescriptor desc;
        final TestLifecycle lifecycle;
        final boolean hasIsDone;

        RegisteredTest(TestDescriptor desc, TestLifecycle lifecycle) {
            this.desc = desc;
            this.lifecycle = lifecycle;
            this.hasIsDone = overridesIsDone(lifecycle);
        }

        // Matches the C++ agent, where providing isDone replaces the
        // planned-duration finish. Java lifecycles always have an isDone
        // method (default false), so detect an actual override once here.
        private static boolean overridesIsDone(TestLifecycle lifecycle) {
            try {
                return lifecycle.getClass()
                        .getMethod("isDone", double.class, Map.class, CalibrationSample.class)
                        .getDeclaringClass() != TestLifecycle.class;
            } catch (NoSuchMethodException e) {
                return false;
            }
        }
    }

    private final String robotName;
    private boolean isSimulated;
    private boolean ownsInstance = false;
    private final List<RegisteredTest> tests = new ArrayList<>();
    private Runnable safeStopCallback = () -> {};

    private NetworkTableInstance ntInst;
    private boolean running = false;
    private StringPublisher protoVerPub;
    private StringPublisher statusPub;
    private StringPublisher responsePub;
    private StringPublisher telemetryPub;
    private StringPublisher transferMetaPub;
    private RawPublisher transferChunkPub;
    private StringSubscriber commandSub;
    private StringSubscriber heartbeatSub;
    private int connListenerHandle = 0;

    private SupervisorState state = SupervisorState.IDLE;
    private String ownerClientId = "";
    private String activeSessionId = "";
    private String activeActionId = "";
    private String activeStage = "";
    private Map<String, Object> activeArgs = Collections.emptyMap();
    private double actionStartS = 0.0;
    private double lastHeartbeatS = 0.0;
    private double heartbeatTimeoutS = 0.5;
    private double lastLiveTelemetryS = -1e9;
    private double liveTelemetryPeriodS = 0.02;
    private double lastStatusPubS = -1e9;
    private SupervisorState lastPubState = SupervisorState.IDLE;
    private int chunkSize = 16384;
    private String lastError = "";
    private boolean safetyLimitsOk = true;

    private final List<CalibrationSample> recordedSamples = new ArrayList<>();
    private boolean hasBundle = false;
    private boolean bundleAcked = false;
    private int nextBundleSeq = 1;
    private String lastBundleId = "";
    private int lastBundleSeq = 0;
    private String lastBundleSubsystem = "";
    private String lastBundleTestType = "unknown";
    private long lastBundleTotalBytes = 0;
    private int lastBundleNumChunks = 0;
    private String lastBundleSha256 = "";
    private long lastBundleSampleCount = 0;
    private final List<byte[]> serializedChunks = new ArrayList<>();

    public BananaCalibrationAgent(String robotName, boolean isSimulated) {
        this.robotName = (robotName != null && !robotName.isEmpty()) ? robotName : "FRCRobot";
        this.isSimulated = isSimulated;
    }

    public void setSimulatedHost(boolean isSimulated) {
        this.isSimulated = isSimulated;
    }

    public boolean isSimulatedHost() {
        return isSimulated;
    }

    public SupervisorState getState() {
        return state;
    }

    public boolean hasBundle() {
        return hasBundle;
    }

    public boolean isBundleAcked() {
        return bundleAcked;
    }

    public BananaCalibrationAgent(String robotName) {
        this(robotName, false);
    }

    public void registerTest(TestDescriptor descriptor, TestLifecycle lifecycle) {
        if (descriptor == null || lifecycle == null || descriptor.actionId.isEmpty()) {
            throw new IllegalArgumentException("TestDescriptor.actionId and TestLifecycle are required.");
        }
        for (int i = 0; i < tests.size(); i++) {
            if (tests.get(i).desc.actionId.equals(descriptor.actionId)) {
                tests.set(i, new RegisteredTest(descriptor, lifecycle));
                return;
            }
        }
        tests.add(new RegisteredTest(descriptor, lifecycle));
    }

    public void clearTests() {
        tests.clear();
    }

    public void setSafeStopCallback(Runnable cb) {
        this.safeStopCallback = cb != null ? cb : () -> {};
    }

    public void startWithDefaultNT4Server() {
        startWithDefaultNT4Server(NetworkTableInstance.getDefault());
    }

    public void startWithDefaultNT4Server(NetworkTableInstance inst) {
        stop();
        this.ntInst = inst;
        this.ownsInstance = false;
        initPubSub();
        this.running = true;
        publishStatusNow(0.0);
    }

    /** Starts a standalone NT4 server (mainly for headless tests outside TimedRobot). */
    public boolean startStandaloneServer() {
        return startStandaloneServer("", NetworkTableInstance.kDefaultPort4);
    }

    public boolean startStandaloneServer(String listenAddress, int port4) {
        stop();
        this.ntInst = NetworkTableInstance.create();
        this.ownsInstance = true;
        this.ntInst.startServer("", listenAddress != null ? listenAddress : "", 0, port4);
        initPubSub();
        this.running = true;
        publishStatusNow(0.0);
        return true;
    }

    public void stop() {
        if (state == SupervisorState.RUNNING) {
            engageSafeStop(SupervisorState.ABORTED, "Calibration agent stopped.");
        }
        if (!running) return;
        running = false;
        if (connListenerHandle != 0 && ntInst != null) {
            ntInst.removeListener(connListenerHandle);
            connListenerHandle = 0;
        }
        if (protoVerPub != null) protoVerPub.close();
        if (statusPub != null) statusPub.close();
        if (responsePub != null) responsePub.close();
        if (telemetryPub != null) telemetryPub.close();
        if (transferMetaPub != null) transferMetaPub.close();
        if (transferChunkPub != null) transferChunkPub.close();
        if (commandSub != null) commandSub.close();
        if (heartbeatSub != null) heartbeatSub.close();
        if (ownsInstance && ntInst != null) {
            ntInst.stopServer();
            ntInst.close();
            ntInst = null;
        }
        ownsInstance = false;
    }

    public void forceDisarm() {
        forceDisarm("Exited Test/Calibration mode");
    }

    public void forceDisarm(String reason) {
        engageSafeStop(SupervisorState.FAULT, reason != null && !reason.isEmpty() ? reason : "Exited Test/Calibration mode");
    }

    public void periodic(
            double nowS,
            boolean isCalibrationModeActive,
            boolean fmsAttached,
            Consumer<CalibrationSample> readSensors) {
        if (!running) return;

        CalibrationSample sensors = new CalibrationSample();
        if (readSensors != null) {
            readSensors.accept(sensors);
        }

        // 1. Drain heartbeats
        for (TimestampedString hbMsg : heartbeatSub.readQueue()) {
            Map<String, Object> hb = JsonMini.parseObject(hbMsg.value);
            if (hb != null) {
                handleHeartbeat(JsonMini.str(hb, "clientId", ""), JsonMini.str(hb, "sessionId", ""), nowS);
            }
        }

        // 2. Drain commands
        boolean justStarted = false;
        for (TimestampedString cmdMsg : commandSub.readQueue()) {
            Map<String, Object> cmd = JsonMini.parseObject(cmdMsg.value);
            if (cmd == null) continue;
            SupervisorState prevState = state;
            List<byte[]> chunksToSend = new ArrayList<>();
            String respJson = handleCommand(cmd, nowS, isCalibrationModeActive, fmsAttached, sensors, chunksToSend);
            if (prevState != SupervisorState.RUNNING && state == SupervisorState.RUNNING) {
                justStarted = true;
            }

            String type = JsonMini.str(cmd, "type", "");
            if ("REQUEST_BUNDLE_INFO".equals(type) && hasBundle) {
                transferMetaPub.set(buildBundleMetaJson());
            }
            if (!chunksToSend.isEmpty()) {
                if (hasBundle) transferMetaPub.set(buildBundleMetaJson());
                for (byte[] frame : chunksToSend) {
                    transferChunkPub.set(frame);
                }
            }
            responsePub.set(respJson);
            publishStatusNow(nowS);
            ntInst.flush();
        }

        // Re-read sensors after START_ACTION onStart() activates the target so sample 0 is populated
        if (justStarted && readSensors != null) {
            sensors = new CalibrationSample();
            readSensors.accept(sensors);
        }

        // 3. Step active test
        stepActiveTest(nowS, isCalibrationModeActive, fmsAttached, sensors);

        if (state != lastPubState || (nowS - lastStatusPubS) >= 0.05) {
            publishStatusNow(nowS);
            ntInst.flush();
        }
    }

    private void initPubSub() {
        PubSubOption[] opts = new PubSubOption[] {
            PubSubOption.pollStorage(256),
            PubSubOption.periodic(0.005),
            PubSubOption.sendAll(true),
            PubSubOption.keepDuplicates(true)
        };

        StringTopic protoTopic = ntInst.getStringTopic(TOPIC_PROTOCOL_VERSION);
        protoVerPub = protoTopic.publish();
        protoTopic.setRetained(true);
        protoVerPub.set(PROTOCOL_VERSION);

        StringTopic statusTopic = ntInst.getStringTopic(TOPIC_STATUS);
        statusPub = statusTopic.publish(PubSubOption.pollStorage(32), PubSubOption.sendAll(true));
        statusTopic.setRetained(true);

        responsePub = ntInst.getStringTopic(TOPIC_RESPONSE).publish(PubSubOption.pollStorage(128), PubSubOption.sendAll(true));
        telemetryPub = ntInst.getStringTopic(TOPIC_TELEMETRY_SAMPLE).publish(PubSubOption.pollStorage(256), PubSubOption.sendAll(true));

        StringTopic metaTopic = ntInst.getStringTopic(TOPIC_TRANSFER_META);
        transferMetaPub = metaTopic.publish(PubSubOption.pollStorage(32), PubSubOption.sendAll(true));
        metaTopic.setRetained(true);

        RawTopic chunkTopic = ntInst.getRawTopic(TOPIC_TRANSFER_CHUNK);
        transferChunkPub = chunkTopic.publish("raw", PubSubOption.pollStorage(512), PubSubOption.sendAll(true));

        commandSub = ntInst.getStringTopic(TOPIC_COMMAND).subscribe("", opts);
        heartbeatSub = ntInst.getStringTopic(TOPIC_HEARTBEAT).subscribe("", opts);

        connListenerHandle = ntInst.addConnectionListener(false, (NetworkTableEvent ev) -> {
            if (ev.is(NetworkTableEvent.Kind.kDisconnected)) {
                ConnectionInfo ci = ev.connInfo;
                if (ci != null && state == SupervisorState.RUNNING && ci.remote_id != null && ci.remote_id.equals(ownerClientId)) {
                    engageSafeStop(SupervisorState.ABORTED, "Owning calibration client disconnected.");
                }
            }
        });
    }

    private void handleHeartbeat(String clientId, String sessionId, double nowS) {
        if (state == SupervisorState.RUNNING && clientId.equals(ownerClientId) && sessionId.equals(activeSessionId)) {
            lastHeartbeatS = nowS;
        }
    }

    private RegisteredTest findTest(String actionId) {
        for (RegisteredTest t : tests) {
            if (t.desc.actionId.equals(actionId)) return t;
        }
        return null;
    }

    @SuppressWarnings("unchecked")
    private String handleCommand(
            Map<String, Object> cmd,
            double nowS,
            boolean enabled,
            boolean fmsAttached,
            CalibrationSample sensors,
            List<byte[]> outChunks) {
        long cmdId = JsonMini.lng(cmd, "cmdId", 0L);
        String type = JsonMini.str(cmd, "type", "");
        String clientId = JsonMini.str(cmd, "clientId", "");
        String sessionId = JsonMini.str(cmd, "sessionId", "");
        String actionId = JsonMini.str(cmd, "actionId", "");
        Map<String, Object> rawArgs = (cmd.get("args") instanceof Map)
                ? (Map<String, Object>) cmd.get("args")
                : Collections.emptyMap();

        if ("LIST_ACTIONS".equals(type)) {
            return buildResponse(cmdId, true, "", type, sessionId, buildActionsJson());
        }
        if ("PREFLIGHT_CHECK".equals(type)) {
            PreflightResult pf = runPreflight(actionId, rawArgs, enabled, fmsAttached, sensors, clientId, sessionId);
            if (pf.passed && state != SupervisorState.RUNNING) {
                state = SupervisorState.PREFLIGHT_OK;
            }
            return buildResponse(cmdId, pf.passed, pf.passed ? "" : "Preflight check failed.", type, sessionId, pf.toJson());
        }
        if ("START_ACTION".equals(type)) {
            if (clientId.isEmpty() || sessionId.isEmpty()) {
                return buildResponse(cmdId, false, "START_ACTION requires non-empty clientId and sessionId.", type, sessionId, "{}");
            }
            if (state == SupervisorState.RUNNING) {
                return buildResponse(cmdId, false, "Another calibration action is already running.", type, sessionId, "{}");
            }
            PreflightResult pf = runPreflight(actionId, rawArgs, enabled, fmsAttached, sensors, clientId, sessionId);
            if (!pf.passed) {
                return buildResponse(cmdId, false, "Preflight failed; refusing to start calibration action.", type, sessionId, pf.toJson());
            }
            RegisteredTest rt = findTest(actionId);
            Map<String, Object> parsedArgs = new LinkedHashMap<>();
            String argErr = validateAndParseArgs(rt.desc, rawArgs, parsedArgs);
            if (argErr != null) {
                return buildResponse(cmdId, false, argErr, type, sessionId, "{}");
            }
            ownerClientId = clientId;
            activeSessionId = sessionId;
            activeActionId = actionId;
            activeStage = rt.desc.stageLabel;
            activeArgs = parsedArgs;
            actionStartS = nowS;
            lastHeartbeatS = nowS;
            lastLiveTelemetryS = -1e9;
            heartbeatTimeoutS = numArg(parsedArgs, "heartbeatTimeoutS", rt.desc.defaultHeartbeatTimeoutS);
            lastError = "";
            safetyLimitsOk = true;
            recordedSamples.clear();
            hasBundle = false;
            bundleAcked = false;
            state = SupervisorState.RUNNING;
            rt.lifecycle.onStart(activeArgs, sensors);
            return buildResponse(cmdId, true, "", type, sessionId, buildStatusJson(nowS));
        }
        if ("HEARTBEAT".equals(type)) {
            boolean ok = state == SupervisorState.RUNNING && clientId.equals(ownerClientId) && sessionId.equals(activeSessionId);
            if (ok) lastHeartbeatS = nowS;
            return buildResponse(cmdId, ok, ok ? "" : "Heartbeat rejected.", type, sessionId, "{}");
        }
        if ("ABORT".equals(type)) {
            if (state == SupervisorState.RUNNING) {
                if (!ownerClientId.isEmpty() && (!clientId.equals(ownerClientId) || !sessionId.equals(activeSessionId))) {
                    return buildResponse(cmdId, false, "Ownership lock mismatch.", type, sessionId, "{}");
                }
                engageSafeStop(SupervisorState.ABORTED, "Aborted by operator command.");
            }
            return buildResponse(cmdId, true, "", type, sessionId, buildStatusJson(nowS));
        }
        if ("REQUEST_BUNDLE_INFO".equals(type)) {
            if (!hasBundle) {
                return buildResponse(cmdId, false, "No recorded calibration bundle is available yet.", type, sessionId, "{}");
            }
            return buildResponse(cmdId, true, "", type, sessionId, buildBundleMetaJson());
        }
        if ("REQUEST_CHUNKS".equals(type)) {
            if (!hasBundle) {
                return buildResponse(cmdId, false, "No recorded calibration bundle available.", type, sessionId, "{}");
            }
            String reqBundleId = JsonMini.str(cmd, "bundleId", "");
            if (!reqBundleId.isEmpty() && !reqBundleId.equals(lastBundleId)) {
                return buildResponse(cmdId, false, "Requested bundleId mismatch.", type, sessionId, "{}");
            }
            Object ciObj = cmd.get("chunkIndices");
            if (ciObj instanceof List<?> list && !list.isEmpty()) {
                for (Object item : list) {
                    int idx = ((Number) item).intValue();
                    if (idx < 0 || idx >= serializedChunks.size()) {
                        outChunks.clear();
                        return buildResponse(cmdId, false, "Chunk index out of bounds: " + idx, type, sessionId, "{}");
                    }
                    outChunks.add(serializedChunks.get(idx));
                }
            } else {
                outChunks.addAll(serializedChunks);
            }
            String payload = "{\"bundleId\":" + JsonMini.quote(lastBundleId)
                    + ",\"sentCount\":" + outChunks.size()
                    + ",\"totalChunks\":" + serializedChunks.size() + "}";
            return buildResponse(cmdId, true, "", type, sessionId, payload);
        }
        if ("BUNDLE_ACK".equals(type)) {
            if (!hasBundle) {
                return buildResponse(cmdId, false, "No bundle waiting for acknowledgment.", type, sessionId, "{}");
            }
            String bId = JsonMini.str(cmd, "bundleId", "");
            String sha = JsonMini.str(cmd, "sha256", "");
            long sc = JsonMini.lng(cmd, "sampleCount", 0L);
            if (!bId.equals(lastBundleId) || !sha.equals(lastBundleSha256) || sc != lastBundleSampleCount) {
                return buildResponse(cmdId, false, "BUNDLE_ACK checksum, bundleId, or sampleCount mismatch.", type, sessionId, "{}");
            }
            bundleAcked = true;
            return buildResponse(cmdId, true, "", type, sessionId, buildStatusJson(nowS));
        }
        return buildResponse(cmdId, false, "Unknown calibration command type: " + type, type, sessionId, "{}");
    }

    private void stepActiveTest(double nowS, boolean enabled, boolean fmsAttached, CalibrationSample sensors) {
        if (state != SupervisorState.RUNNING) return;
        if ((nowS - lastHeartbeatS) > heartbeatTimeoutS) {
            engageSafeStop(SupervisorState.ABORTED, "Heartbeat watchdog timeout exceeded.");
            return;
        }
        RegisteredTest rt = findTest(activeActionId);
        if (rt == null) {
            engageSafeStop(SupervisorState.FAULT, "Active action missing from registry.");
            return;
        }
        String violation = checkSafetyLimits(rt.desc, enabled, fmsAttached, sensors);
        if (violation != null) {
            safetyLimitsOk = false;
            engageSafeStop(SupervisorState.FAULT, violation);
            return;
        }
        double elapsedS = Math.max(0.0, nowS - actionStartS);
        double targetDurationS = numArg(activeArgs, "durationS", rt.desc.minDurationS);
        // Same order as the C++ agent: without an isDone override the planned
        // duration completes the test; with one, only isDone ends it normally.
        // maxDurationS is always a hard fault cap.
        if (!rt.hasIsDone && elapsedS >= targetDurationS) {
            engageSafeStop(SupervisorState.COMPLETE, "");
            return;
        }
        if (elapsedS >= rt.desc.maxDurationS) {
            engageSafeStop(SupervisorState.FAULT, "Calibration action exceeded maxDurationS.");
            return;
        }
        rt.lifecycle.onPeriodic(elapsedS, activeArgs, sensors);
        sensors.timestampS = elapsedS;
        if (!recordedSamples.isEmpty() && sensors.timestampS <= recordedSamples.get(recordedSamples.size() - 1).timestampS) {
            sensors.timestampS = recordedSamples.get(recordedSamples.size() - 1).timestampS + 1e-4;
        }
        recordedSamples.add(copySample(sensors));
        if (rt.hasIsDone && rt.lifecycle.isDone(elapsedS, activeArgs, sensors)) {
            engageSafeStop(SupervisorState.COMPLETE, "");
            return;
        }
        if ((nowS - lastLiveTelemetryS) >= liveTelemetryPeriodS) {
            lastLiveTelemetryS = nowS;
            telemetryPub.set(buildProtocolSampleJson(sensors));
        }
    }

    private void engageSafeStop(SupervisorState newState, String reason) {
        if (state != SupervisorState.RUNNING) return;
        RegisteredTest rt = findTest(activeActionId);
        if (rt != null) {
            rt.lifecycle.onStop();
        }
        state = newState;
        if (reason != null && !reason.isEmpty()) {
            lastError = reason;
        }
        safeStopCallback.run();
        if (recordedSamples.size() >= 2) {
            finalizeRecordedBundle();
        }
        ownerClientId = "";
        activeSessionId = "";
        activeActionId = "";
        activeStage = "";
    }

    private void finalizeRecordedBundle() {
        RegisteredTest rt = findTest(activeActionId);
        lastBundleSubsystem = (rt != null && !rt.desc.subsystem.isEmpty()) ? rt.desc.subsystem : "unknown";
        lastBundleTestType = (rt != null && !rt.desc.testType.isEmpty()) ? rt.desc.testType : "unknown";
        String jsonText = buildFullBundleJson(lastBundleSubsystem, lastBundleTestType);
        byte[] bytes = jsonText.getBytes(StandardCharsets.UTF_8);
        String sha = sha256Hex(bytes);

        int seq = nextBundleSeq++;
        int numChunks = (bytes.length + chunkSize - 1) / chunkSize;
        serializedChunks.clear();
        for (int i = 0; i < numChunks; i++) {
            int off = i * chunkSize;
            int len = Math.min(chunkSize, bytes.length - off);
            ByteBuffer bb = ByteBuffer.allocate(16 + len).order(ByteOrder.LITTLE_ENDIAN);
            bb.putInt(seq);
            bb.putInt(i);
            bb.putInt(numChunks);
            bb.putInt(len);
            bb.put(bytes, off, len);
            serializedChunks.add(bb.array());
        }

        lastBundleId = activeActionId + "_" + seq;
        lastBundleSeq = seq;
        lastBundleTotalBytes = bytes.length;
        lastBundleNumChunks = numChunks;
        lastBundleSha256 = sha;
        lastBundleSampleCount = recordedSamples.size();
        hasBundle = true;
        bundleAcked = false;
    }

    private static final class PreflightResult {
        String actionId;
        boolean passed = true;
        final List<String[]> checks = new ArrayList<>();

        void add(String name, boolean ok, String detail) {
            checks.add(new String[] { name, ok ? "true" : "false", detail });
            if (!ok) passed = false;
        }

        String toJson() {
            StringBuilder sb = new StringBuilder();
            sb.append("{\"passed\":").append(passed).append(",\"actionId\":").append(JsonMini.quote(actionId)).append(",\"checks\":[");
            for (int i = 0; i < checks.size(); i++) {
                if (i > 0) sb.append(',');
                String[] c = checks.get(i);
                sb.append("{\"name\":").append(JsonMini.quote(c[0]))
                  .append(",\"passed\":").append(c[1])
                  .append(",\"detail\":").append(JsonMini.quote(c[2])).append('}');
            }
            sb.append("]}");
            return sb.toString();
        }
    }

    private PreflightResult runPreflight(
            String actionId,
            Map<String, Object> rawArgs,
            boolean enabled,
            boolean fmsAttached,
            CalibrationSample sensors,
            String clientId,
            String sessionId) {
        PreflightResult pf = new PreflightResult();
        pf.actionId = actionId;
        pf.add("robot_enabled", enabled, enabled ? "Enabled" : "Robot disabled or not in Test mode");
        pf.add("no_fms_conflict", !fmsAttached, fmsAttached ? "Cannot run calibration while attached to FMS" : "Local/test mode OK");
        boolean ownerOk = state != SupervisorState.RUNNING || (clientId.equals(ownerClientId) && sessionId.equals(activeSessionId));
        pf.add("ownership_available", ownerOk, ownerOk ? "Session available" : "Ownership lock held");
        RegisteredTest rt = findTest(actionId);
        if (rt == null) {
            pf.add("action_and_args", false, "Unknown calibration actionId: " + actionId);
            return pf;
        }
        Map<String, Object> parsed = new LinkedHashMap<>();
        String err = validateAndParseArgs(rt.desc, rawArgs, parsed);
        pf.add("action_and_args", err == null, err == null ? "Action & bounds validated" : err);

        boolean vbatOk = sensors.batteryVoltageV >= rt.desc.defaultLimits.minBatteryVoltageV;
        pf.add("battery_voltage", vbatOk, "Vbat=" + sensors.batteryVoltageV + "V");
        boolean posOk = sensors.mechPosSI >= rt.desc.defaultLimits.minPositionSI && sensors.mechPosSI <= rt.desc.defaultLimits.maxPositionSI;
        pf.add("initial_position_limits", posOk, posOk ? "Within safe mechanism limits" : "Mechanism outside initial safe bounds");
        if (rt.desc.requiresWheelsOffGround && parsed.get("wheelsOffGround") instanceof Boolean b) {
            pf.add("wheels_off_ground_confirmed", b, b ? "Operator confirmed chassis supported on blocks" : "Requires wheelsOffGround=true");
        }
        return pf;
    }

    private String validateAndParseArgs(TestDescriptor spec, Map<String, Object> raw, Map<String, Object> out) {
        for (String key : raw.keySet()) {
            boolean found = false;
            for (ArgSpec a : spec.args) {
                if (a.name.equals(key)) { found = true; break; }
            }
            if (!found) return "Unsupported argument '" + key + "' for action '" + spec.actionId + "'.";
        }
        for (ArgSpec a : spec.args) {
            boolean present = raw.containsKey(a.name);
            if (!present && a.required) return "Missing required argument '" + a.name + "'.";
            switch (a.type) {
                case "double" -> {
                    double v = a.defaultDouble;
                    if (present) {
                        if (!(raw.get(a.name) instanceof Number n)) return "Argument '" + a.name + "' must be numeric.";
                        v = n.doubleValue();
                    }
                    if (!Double.isFinite(v) || v < a.minValue || v > a.maxValue) return "Argument '" + a.name + "' out of bounds.";
                    out.put(a.name, v);
                }
                case "int" -> {
                    long v = a.defaultInt;
                    if (present) {
                        if (!(raw.get(a.name) instanceof Number n)) return "Argument '" + a.name + "' must be integer.";
                        if ((n instanceof Double || n instanceof Float) && n.doubleValue() != Math.floor(n.doubleValue())) {
                            return "Argument '" + a.name + "' must be integer.";
                        }
                        v = n.longValue();
                    }
                    if (v < a.minValue || v > a.maxValue) return "Argument '" + a.name + "' out of bounds.";
                    out.put(a.name, v);
                }
                case "bool" -> {
                    boolean v = a.defaultBool;
                    if (present) {
                        if (!(raw.get(a.name) instanceof Boolean b)) return "Argument '" + a.name + "' must be boolean.";
                        v = b;
                    }
                    out.put(a.name, v);
                }
                case "enum", "string" -> {
                    String v = a.defaultString;
                    if (present) {
                        if (!(raw.get(a.name) instanceof String s)) return "Argument '" + a.name + "' must be string.";
                        v = s;
                    }
                    if ("enum".equals(a.type) && !a.allowedEnums.isEmpty() && !a.allowedEnums.contains(v)) {
                        return "Argument '" + a.name + "' value '" + v + "' not allowed.";
                    }
                    out.put(a.name, v);
                }
                default -> {
                    return "Argument '" + a.name + "' has unknown type '" + a.type + "'.";
                }
            }
        }
        return null;
    }

    private String checkSafetyLimits(TestDescriptor spec, boolean enabled, boolean fmsAttached, CalibrationSample s) {
        if (!enabled) return "Robot disabled mid-test";
        if (fmsAttached) return "FMS attached mid-test";
        if (s.batteryVoltageV < spec.defaultLimits.minBatteryVoltageV) return "Battery brownout limit breached";
        double peakI = Math.max(Math.abs(s.totalCurrentA), Math.max(Math.abs(s.mechCurrentA), Math.abs(s.mechCurrentBA)));
        for (int i = 0; i < 4; i++) {
            peakI = Math.max(peakI, Math.max(Math.abs(s.steerCurrentA[i]), Math.abs(s.driveCurrentA[i])));
        }
        if (peakI > spec.defaultLimits.maxAbsCurrentA) return "Over-current limit breached (" + peakI + " A)";
        for (int i = 0; i < 4; i++) {
            if (commandedVolts(s.steerCmds[i], s.batteryVoltageV) > spec.defaultLimits.maxAbsSteerVoltageV) {
                return "Steer voltage limit breached";
            }
            if (commandedVolts(s.driveCmds[i], s.batteryVoltageV) > spec.defaultLimits.maxAbsDriveVoltageV) {
                return "Drive voltage limit breached";
            }
        }
        if (s.mechPosSI < spec.defaultLimits.minPositionSI || s.mechPosSI > spec.defaultLimits.maxPositionSI) return "Mechanism position soft-limit breached";
        if (Math.abs(s.mechVelSI) > spec.defaultLimits.maxAbsVelocitySI) return "Mechanism over-speed limit breached";
        return null;
    }

    private static double commandedVolts(MotorCommand cmd, double batteryVoltageV) {
        if (cmd == null) return 0.0;
        return switch (cmd.mode) {
            case VOLTAGE -> Math.abs(cmd.demand);
            case DUTY_CYCLE -> Math.abs(cmd.demand) * Math.abs(batteryVoltageV);
            default -> 0.0;
        };
    }

    private void publishStatusNow(double nowS) {
        if (!running) return;
        statusPub.set(buildStatusJson(nowS));
        lastStatusPubS = nowS;
        lastPubState = state;
        if (hasBundle) {
            transferMetaPub.set(buildBundleMetaJson());
        }
    }

    private String buildStatusJson(double nowS) {
        double elapsed = (state == SupervisorState.RUNNING) ? Math.max(0.0, nowS - actionStartS) : 0.0;
        double wdRem = (state == SupervisorState.RUNNING) ? Math.max(0.0, heartbeatTimeoutS - (nowS - lastHeartbeatS)) : 0.0;
        return "{"
                + "\"protocolVersion\":" + JsonMini.quote(PROTOCOL_VERSION) + ","
                + "\"robotName\":" + JsonMini.quote(robotName) + ","
                + "\"state\":" + JsonMini.quote(state.name()) + ","
                + "\"activeActionId\":" + JsonMini.quote(activeActionId) + ","
                + "\"activeStage\":" + JsonMini.quote(activeStage) + ","
                + "\"ownerClientId\":" + JsonMini.quote(ownerClientId) + ","
                + "\"activeSessionId\":" + JsonMini.quote(activeSessionId) + ","
                + "\"elapsedS\":" + elapsed + ","
                + "\"sampleCount\":" + recordedSamples.size() + ","
                + "\"watchdogRemainingS\":" + wdRem + ","
                + "\"safetyLimitsOk\":" + safetyLimitsOk + ","
                + "\"lastError\":" + JsonMini.quote(lastError) + ","
                + "\"lastBundleId\":" + JsonMini.quote(lastBundleId) + ","
                + "\"lastBundleSeq\":" + lastBundleSeq + ","
                + "\"bundleAvailable\":" + hasBundle + ","
                + "\"bundleAcked\":" + bundleAcked
                + "}";
    }

    private String buildBundleMetaJson() {
        return "{"
                + "\"bundleId\":" + JsonMini.quote(lastBundleId) + ","
                + "\"bundleSeq\":" + lastBundleSeq + ","
                + "\"robotName\":" + JsonMini.quote(robotName) + ","
                + "\"subsystem\":" + JsonMini.quote(lastBundleSubsystem) + ","
                + "\"testId\":" + JsonMini.quote(activeActionId) + ","
                + "\"isSimulated\":" + isSimulated + ","
                + "\"testType\":" + JsonMini.quote(lastBundleTestType) + ","
                + "\"totalBytes\":" + lastBundleTotalBytes + ","
                + "\"chunkSize\":" + chunkSize + ","
                + "\"numChunks\":" + lastBundleNumChunks + ","
                + "\"sha256\":" + JsonMini.quote(lastBundleSha256) + ","
                + "\"sampleCount\":" + lastBundleSampleCount
                + "}";
    }

    private String buildActionsJson() {
        StringBuilder sb = new StringBuilder("{\"actions\":[");
        for (int i = 0; i < tests.size(); i++) {
            if (i > 0) sb.append(',');
            TestDescriptor d = tests.get(i).desc;
            sb.append("{")
              .append("\"actionId\":").append(JsonMini.quote(d.actionId)).append(',')
              .append("\"displayName\":").append(JsonMini.quote(d.displayName.isEmpty() ? d.actionId : d.displayName)).append(',')
              .append("\"subsystem\":").append(JsonMini.quote(d.subsystem)).append(',')
              .append("\"targetCategory\":").append(JsonMini.quote(d.targetCategory)).append(',')
              .append("\"targetMechanism\":").append(JsonMini.quote(d.targetMechanism)).append(',')
              .append("\"stageLabel\":").append(JsonMini.quote(d.stageLabel)).append(',')
              .append("\"testType\":").append(JsonMini.quote(d.testType)).append(',')
              .append("\"minDurationS\":").append(d.minDurationS).append(',')
              .append("\"maxDurationS\":").append(d.maxDurationS).append(',')
              .append("\"defaultHeartbeatTimeoutS\":").append(d.defaultHeartbeatTimeoutS).append(',')
              .append("\"requiresWheelsOffGround\":").append(d.requiresWheelsOffGround).append(',')
              .append("\"description\":").append(JsonMini.quote(d.description)).append(',')
              .append("\"purpose\":").append(JsonMini.quote(d.purpose)).append(',')
              .append("\"requiredSetup\":").append(JsonMini.quote(d.requiredSetup)).append(',')
              .append("\"hazards\":").append(JsonMini.quote(d.hazards)).append(',')
              .append("\"expectedMotionSummary\":").append(JsonMini.quote(d.expectedMotionSummary)).append(',')
              .append("\"measuredData\":[");
            for (int m = 0; m < d.measuredData.size(); m++) {
                if (m > 0) sb.append(',');
                sb.append(JsonMini.quote(d.measuredData.get(m)));
            }
            sb.append("],\"defaultLimits\":{")
              .append("\"minPositionSI\":").append(JsonMini.finiteOrNull(d.defaultLimits.minPositionSI)).append(',')
              .append("\"maxPositionSI\":").append(JsonMini.finiteOrNull(d.defaultLimits.maxPositionSI)).append(',')
              .append("\"maxAbsVelocitySI\":").append(JsonMini.finiteOrNull(d.defaultLimits.maxAbsVelocitySI)).append(',')
              .append("\"maxAbsCurrentA\":").append(d.defaultLimits.maxAbsCurrentA).append(',')
              .append("\"minBatteryVoltageV\":").append(d.defaultLimits.minBatteryVoltageV).append(',')
              .append("\"maxAbsSteerVoltageV\":").append(d.defaultLimits.maxAbsSteerVoltageV).append(',')
              .append("\"maxAbsDriveVoltageV\":").append(d.defaultLimits.maxAbsDriveVoltageV)
              .append("},\"args\":[");
            for (int a = 0; a < d.args.size(); a++) {
                if (a > 0) sb.append(',');
                ArgSpec arg = d.args.get(a);
                sb.append("{\"name\":").append(JsonMini.quote(arg.name))
                  .append(",\"type\":").append(JsonMini.quote(arg.type))
                  .append(",\"required\":").append(arg.required)
                  .append(",\"minValue\":").append(arg.minValue)
                  .append(",\"maxValue\":").append(arg.maxValue)
                  .append(",\"defaultDouble\":").append(arg.defaultDouble)
                  .append(",\"defaultInt\":").append(arg.defaultInt)
                  .append(",\"defaultBool\":").append(arg.defaultBool)
                  .append(",\"defaultString\":").append(JsonMini.quote(arg.defaultString))
                  .append(",\"allowedEnums\":[");
                for (int e = 0; e < arg.allowedEnums.size(); e++) {
                    if (e > 0) sb.append(',');
                    sb.append(JsonMini.quote(arg.allowedEnums.get(e)));
                }
                sb.append("],\"unit\":").append(JsonMini.quote(arg.unit))
                  .append(",\"description\":").append(JsonMini.quote(arg.description)).append('}');
            }
            sb.append("]}");
        }
        sb.append("]}");
        return sb.toString();
    }

    private static String buildResponse(long cmdId, boolean ok, String err, String type, String sessionId, String payloadJson) {
        return "{\"cmdId\":" + cmdId
                + ",\"ok\":" + ok
                + ",\"error\":" + JsonMini.quote(err)
                + ",\"type\":" + JsonMini.quote(type)
                + ",\"sessionId\":" + JsonMini.quote(sessionId)
                + ",\"payload\":" + (payloadJson == null || payloadJson.isEmpty() ? "{}" : payloadJson) + "}";
    }

    private static String buildProtocolSampleJson(CalibrationSample s) {
        StringBuilder sb = new StringBuilder();
        sb.append("{\"t\":").append(s.timestampS)
          .append(",\"vbat\":").append(s.batteryVoltageV)
          .append(",\"ibat\":").append(s.totalCurrentA)
          .append(",\"steerCmds\":[");
        for (int i = 0; i < 4; i++) {
            if (i > 0) sb.append(',');
            sb.append("{\"mode\":").append(s.steerCmds[i].mode.id).append(",\"demand\":").append(s.steerCmds[i].demand).append('}');
        }
        sb.append("],\"driveCmds\":[");
        for (int i = 0; i < 4; i++) {
            if (i > 0) sb.append(',');
            sb.append("{\"mode\":").append(s.driveCmds[i].mode.id).append(",\"demand\":").append(s.driveCmds[i].demand).append('}');
        }
        sb.append("],\"steerPos\":").append(arr4(s.steerPosRad))
          .append(",\"steerVel\":").append(arr4(s.steerVelRadps))
          .append(",\"steerCur\":").append(arr4(s.steerCurrentA))
          .append(",\"drivePos\":").append(arr4(s.drivePosRad))
          .append(",\"driveVel\":").append(arr4(s.driveVelRadps))
          .append(",\"driveCur\":").append(arr4(s.driveCurrentA))
          .append(",\"x\":").append(s.chassisX_m)
          .append(",\"y\":").append(s.chassisY_m)
          .append(",\"yaw\":").append(s.chassisYawRad)
          .append(",\"vx\":").append(s.chassisVxMps)
          .append(",\"vy\":").append(s.chassisVyMps)
          .append(",\"omega\":").append(s.chassisOmegaRadps)
          .append(",\"mechCmd\":{\"mode\":").append(s.mechCmd.mode.id).append(",\"demand\":").append(s.mechCmd.demand).append('}')
          .append(",\"mechPos\":").append(s.mechPosSI)
          .append(",\"mechVel\":").append(s.mechVelSI)
          .append(",\"mechCur\":").append(s.mechCurrentA)
          .append(",\"mechCmdB\":{\"mode\":").append(s.mechCmdB.mode.id).append(",\"demand\":").append(s.mechCmdB.demand).append('}')
          .append(",\"mechPosB\":").append(s.mechPosBSI)
          .append(",\"mechVelB\":").append(s.mechVelBSI)
          .append(",\"mechCurB\":").append(s.mechCurrentBA)
          .append('}');
        return sb.toString();
    }

    private String buildFullBundleJson(String subsystem, String testType) {
        StringBuilder sb = new StringBuilder();
        sb.append("{\n  \"schemaVersion\": \"2.0.0\",\n")
          .append("  \"robotName\": ").append(JsonMini.quote(robotName)).append(",\n")
          .append("  \"subsystem\": ").append(JsonMini.quote(subsystem)).append(",\n")
          .append("  \"testId\": ").append(JsonMini.quote(activeActionId)).append(",\n")
          .append("  \"recordedAtUtc\": ").append(JsonMini.quote(Instant.now().toString())).append(",\n")
          .append("  \"isSimulated\": ").append(isSimulated).append(",\n")
          .append("  \"testType\": ").append(JsonMini.quote(testType)).append(",\n")
          .append("  \"holdoutFraction\": 0.25,\n")
          .append("  \"activeModuleMask\": 15,\n")
          .append("  \"samples\": [\n");
        for (int idx = 0; idx < recordedSamples.size(); idx++) {
            if (idx > 0) sb.append(",\n");
            CalibrationSample s = recordedSamples.get(idx);
            sb.append("    {\"t\":").append(s.timestampS)
              .append(",\"batteryVoltageV\":").append(s.batteryVoltageV)
              .append(",\"totalCurrentA\":").append(s.totalCurrentA)
              .append(",\"chassisX_m\":").append(s.chassisX_m)
              .append(",\"chassisY_m\":").append(s.chassisY_m)
              .append(",\"chassisYawRad\":").append(s.chassisYawRad)
              .append(",\"chassisVxMps\":").append(s.chassisVxMps)
              .append(",\"chassisVyMps\":").append(s.chassisVyMps)
              .append(",\"chassisOmegaRadps\":").append(s.chassisOmegaRadps)
              .append(",\"modules\":[");
            for (int m = 0; m < 4; m++) {
                if (m > 0) sb.append(',');
                sb.append("{\"steerCmdMode\":").append(JsonMini.quote(s.steerCmds[m].mode.label))
                  .append(",\"steerCmdVal\":").append(s.steerCmds[m].demand)
                  .append(",\"steerBrake\":").append((s.steerCmds[m].neutralMode == NeutralMode.BRAKE))
                  .append(",\"steerStatorLimitA\":").append(s.steerCmds[m].statorCurrentLimit)
                  .append(",\"steerSupplyLimitA\":").append(s.steerCmds[m].supplyCurrentLimit)
                  .append(",\"driveCmdMode\":").append(JsonMini.quote(s.driveCmds[m].mode.label))
                  .append(",\"driveCmdVal\":").append(s.driveCmds[m].demand)
                  .append(",\"driveBrake\":").append((s.driveCmds[m].neutralMode == NeutralMode.BRAKE))
                  .append(",\"driveStatorLimitA\":").append(s.driveCmds[m].statorCurrentLimit)
                  .append(",\"driveSupplyLimitA\":").append(s.driveCmds[m].supplyCurrentLimit)
                  .append(",\"steerPosRad\":").append(s.steerPosRad[m])
                  .append(",\"steerVelRadps\":").append(s.steerVelRadps[m])
                  .append(",\"steerCurrentA\":").append(s.steerCurrentA[m])
                  .append(",\"drivePosRad\":").append(s.drivePosRad[m])
                  .append(",\"driveVelRadps\":").append(s.driveVelRadps[m])
                  .append(",\"driveCurrentA\":").append(s.driveCurrentA[m]).append('}');
            }
            sb.append("],\"mech\":{\"cmdMode\":").append(JsonMini.quote(s.mechCmd.mode.label))
              .append(",\"cmdVal\":").append(s.mechCmd.demand)
              .append(",\"brake\":").append((s.mechCmd.neutralMode == NeutralMode.BRAKE))
              .append(",\"statorLimitA\":").append(s.mechCmd.statorCurrentLimit)
              .append(",\"supplyLimitA\":").append(s.mechCmd.supplyCurrentLimit)
              .append(",\"posSI\":").append(s.mechPosSI)
              .append(",\"velSI\":").append(s.mechVelSI)
              .append(",\"currentA\":").append(s.mechCurrentA)
              .append("},\"mechB\":{\"cmdMode\":").append(JsonMini.quote(s.mechCmdB.mode.label))
              .append(",\"cmdVal\":").append(s.mechCmdB.demand)
              .append(",\"brake\":").append((s.mechCmdB.neutralMode == NeutralMode.BRAKE))
              .append(",\"statorLimitA\":").append(s.mechCmdB.statorCurrentLimit)
              .append(",\"supplyLimitA\":").append(s.mechCmdB.supplyCurrentLimit)
              .append(",\"posSI\":").append(s.mechPosBSI)
              .append(",\"velSI\":").append(s.mechVelBSI)
              .append(",\"currentA\":").append(s.mechCurrentBA).append("}}");
        }
        sb.append("\n  ]\n}");
        return sb.toString();
    }

    private static CalibrationSample copySample(CalibrationSample src) {
        CalibrationSample c = new CalibrationSample();
        c.timestampS = src.timestampS;
        c.batteryVoltageV = src.batteryVoltageV;
        c.totalCurrentA = src.totalCurrentA;
        for (int i = 0; i < 4; i++) {
            c.steerCmds[i].mode = src.steerCmds[i].mode;
            c.steerCmds[i].demand = src.steerCmds[i].demand;
            c.steerCmds[i].neutralMode = src.steerCmds[i].neutralMode;
            c.steerCmds[i].statorCurrentLimit = src.steerCmds[i].statorCurrentLimit;
            c.steerCmds[i].supplyCurrentLimit = src.steerCmds[i].supplyCurrentLimit;
            c.driveCmds[i].mode = src.driveCmds[i].mode;
            c.driveCmds[i].demand = src.driveCmds[i].demand;
            c.driveCmds[i].neutralMode = src.driveCmds[i].neutralMode;
            c.driveCmds[i].statorCurrentLimit = src.driveCmds[i].statorCurrentLimit;
            c.driveCmds[i].supplyCurrentLimit = src.driveCmds[i].supplyCurrentLimit;
            c.steerPosRad[i] = src.steerPosRad[i];
            c.steerVelRadps[i] = src.steerVelRadps[i];
            c.steerCurrentA[i] = src.steerCurrentA[i];
            c.drivePosRad[i] = src.drivePosRad[i];
            c.driveVelRadps[i] = src.driveVelRadps[i];
            c.driveCurrentA[i] = src.driveCurrentA[i];
        }
        c.chassisX_m = src.chassisX_m;
        c.chassisY_m = src.chassisY_m;
        c.chassisYawRad = src.chassisYawRad;
        c.chassisVxMps = src.chassisVxMps;
        c.chassisVyMps = src.chassisVyMps;
        c.chassisOmegaRadps = src.chassisOmegaRadps;
        c.mechCmd.mode = src.mechCmd.mode;
        c.mechCmd.demand = src.mechCmd.demand;
        c.mechCmd.neutralMode = src.mechCmd.neutralMode;
        c.mechCmd.statorCurrentLimit = src.mechCmd.statorCurrentLimit;
        c.mechCmd.supplyCurrentLimit = src.mechCmd.supplyCurrentLimit;
        c.mechPosSI = src.mechPosSI;
        c.mechVelSI = src.mechVelSI;
        c.mechCurrentA = src.mechCurrentA;
        c.mechCmdB.mode = src.mechCmdB.mode;
        c.mechCmdB.demand = src.mechCmdB.demand;
        c.mechCmdB.neutralMode = src.mechCmdB.neutralMode;
        c.mechCmdB.statorCurrentLimit = src.mechCmdB.statorCurrentLimit;
        c.mechCmdB.supplyCurrentLimit = src.mechCmdB.supplyCurrentLimit;
        c.mechPosBSI = src.mechPosBSI;
        c.mechVelBSI = src.mechVelBSI;
        c.mechCurrentBA = src.mechCurrentBA;
        return c;
    }

    private static double numArg(Map<String, Object> args, String key, double fallback) {
        Object v = args.get(key);
        return (v instanceof Number n) ? n.doubleValue() : fallback;
    }

    private static String arr4(double[] v) {
        return "[" + v[0] + "," + v[1] + "," + v[2] + "," + v[3] + "]";
    }

    private static String sha256Hex(byte[] data) {
        try {
            MessageDigest md = MessageDigest.getInstance("SHA-256");
            byte[] digest = md.digest(data);
            StringBuilder hex = new StringBuilder(digest.length * 2);
            for (byte b : digest) {
                hex.append(String.format("%02x", b & 0xff));
            }
            return hex.toString();
        } catch (NoSuchAlgorithmException e) {
            throw new IllegalStateException("SHA-256 unavailable", e);
        }
    }

    /** Minimal dependency-free JSON reader/writer for /BananaCal v2 messages. */
    private static final class JsonMini {
        private final String src;
        private int pos = 0;

        private JsonMini(String src) { this.src = src; }

        @SuppressWarnings("unchecked")
        static Map<String, Object> parseObject(String json) {
            if (json == null || json.isBlank()) return null;
            try {
                Object val = new JsonMini(json).readValue();
                return (val instanceof Map) ? (Map<String, Object>) val : null;
            } catch (RuntimeException ex) {
                return null;
            }
        }

        static String str(Map<String, Object> m, String key, String def) {
            Object v = m.get(key);
            return (v instanceof String s) ? s : def;
        }

        static long lng(Map<String, Object> m, String key, long def) {
            Object v = m.get(key);
            return (v instanceof Number n) ? n.longValue() : def;
        }

        static String finiteOrNull(double v) {
            return Double.isFinite(v) ? Double.toString(v) : "null";
        }

        static String quote(String s) {
            if (s == null) return "\"\"";
            StringBuilder sb = new StringBuilder(s.length() + 2);
            sb.append('"');
            for (int i = 0; i < s.length(); i++) {
                char c = s.charAt(i);
                switch (c) {
                    case '"' -> sb.append("\\\"");
                    case '\\' -> sb.append("\\\\");
                    case '\b' -> sb.append("\\b");
                    case '\f' -> sb.append("\\f");
                    case '\n' -> sb.append("\\n");
                    case '\r' -> sb.append("\\r");
                    case '\t' -> sb.append("\\t");
                    default -> {
                        if (c < 0x20) sb.append(String.format("\\u%04x", (int) c));
                        else sb.append(c);
                    }
                }
            }
            sb.append('"');
            return sb.toString();
        }

        private void skipWs() {
            while (pos < src.length() && Character.isWhitespace(src.charAt(pos))) pos++;
        }

        private Object readValue() {
            skipWs();
            if (pos >= src.length()) throw new IllegalStateException("Unexpected EOF");
            char c = src.charAt(pos);
            if (c == '{') return readObject();
            if (c == '[') return readArray();
            if (c == '"') return readString();
            if (c == 't') { pos += 4; return Boolean.TRUE; }
            if (c == 'f') { pos += 5; return Boolean.FALSE; }
            if (c == 'n') { pos += 4; return null; }
            return readNumber();
        }

        private Map<String, Object> readObject() {
            Map<String, Object> map = new LinkedHashMap<>();
            pos++; // {
            skipWs();
            if (pos < src.length() && src.charAt(pos) == '}') { pos++; return map; }
            while (pos < src.length()) {
                skipWs();
                String key = readString();
                skipWs();
                if (src.charAt(pos++) != ':') throw new IllegalStateException("Expected ':'");
                map.put(key, readValue());
                skipWs();
                char next = src.charAt(pos++);
                if (next == '}') break;
                if (next != ',') throw new IllegalStateException("Expected ',' or '}'");
            }
            return map;
        }

        private List<Object> readArray() {
            List<Object> list = new ArrayList<>();
            pos++; // [
            skipWs();
            if (pos < src.length() && src.charAt(pos) == ']') { pos++; return list; }
            while (pos < src.length()) {
                list.add(readValue());
                skipWs();
                char next = src.charAt(pos++);
                if (next == ']') break;
                if (next != ',') throw new IllegalStateException("Expected ',' or ']'");
            }
            return list;
        }

        private String readString() {
            pos++; // "
            StringBuilder sb = new StringBuilder();
            while (pos < src.length()) {
                char c = src.charAt(pos++);
                if (c == '"') return sb.toString();
                if (c == '\\') {
                    char esc = src.charAt(pos++);
                    switch (esc) {
                        case '"', '\\', '/' -> sb.append(esc);
                        case 'b' -> sb.append('\b');
                        case 'f' -> sb.append('\f');
                        case 'n' -> sb.append('\n');
                        case 'r' -> sb.append('\r');
                        case 't' -> sb.append('\t');
                        case 'u' -> {
                            sb.append((char) Integer.parseInt(src.substring(pos, pos + 4), 16));
                            pos += 4;
                        }
                        default -> sb.append(esc);
                    }
                } else {
                    sb.append(c);
                }
            }
            throw new IllegalStateException("Unterminated string");
        }

        private Number readNumber() {
            int start = pos;
            while (pos < src.length()) {
                char c = src.charAt(pos);
                if ("0123456789+-.eE".indexOf(c) >= 0) pos++;
                else break;
            }
            String num = src.substring(start, pos);
            if (num.indexOf('.') >= 0 || num.indexOf('e') >= 0 || num.indexOf('E') >= 0) {
                return Double.parseDouble(num);
            }
            return Long.parseLong(num);
        }
    }
}
