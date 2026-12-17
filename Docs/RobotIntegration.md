# BananaCalibrationAgent — Robot-Side Season-Code Integration (C++ & Java)

> **Other copy:** [FRCBananaSim/Resources/RobotIntegration/README.md](../FRCBananaSim/Resources/RobotIntegration/README.md) (keep both copies in sync).

Drop [BananaCalibrationAgent.h](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.h) + [RobotCalibration.h](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.h) / [RobotCalibration.cpp](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.cpp) (WPILib C++) or [BananaCalibrationAgent.java](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.java) + [RobotCalibration.java](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.java) (WPILib Java) into your robot project to expose your team's registered calibration tests over NT4 (`/BananaCal` v2.0.0) to `CalibrationConfigurator`. Both agents are **100% self-contained single files** with zero FRCBananaSim or third-party dependencies (only standard WPILib NetworkTables).

**Keep `Robot.cpp` / `Robot.java` clean:** All NT4 setup, `SafeStop` wiring, test registration (`RegisterTest` / `registerTest`), and `CalibrationSample` population live inside `RobotCalibration`, so `Robot` only needs 3 one-line lifecycle calls (`Init` / `init`, `Periodic` / `periodic`, `DisabledInit` / `disabledInit`).

**Default swerve test included:** `RobotCalibration` already contains a complete swerve calibration test (sequence, arguments, safety limits, and sample logging). You only pass it `SwerveHooks` that call your drivetrain module's normal drive function and report module/chassis state, so your robot's existing clamps, interlocks, sequencing, and coordination are always preserved on both the **real RoboRIO** and **desktop WPILib simulation**. BananaSim never commands raw motors directly. Add your own mechanism tests the same way inside `RobotCalibration`.

This page is intentionally short up top: setup order first, then one **Complete Key** at the end that lists everything you can set or call. If you are looking up a field, callback, argument, limit, or sample channel, go straight to the key instead of hunting through the setup text.

## Safety Guarantees
- **FMS / Mode Interlock**: Refuses preflight and forces immediate `SafeStop` if `fmsAttached == true` or Driver Station leaves Enabled Test mode.
- **Heartbeat Watchdog**: If `CalibrationConfigurator` misses heartbeats (`heartbeatTimeoutS`, default 0.5 s) or disconnects, `SafeStop()` and your test's `onStop()` engage immediately.
- **Module-Code Native Execution**: BananaSim never commands raw motors directly; your registered test callbacks drive your subsystem APIs.
- **Rich Test Metadata**: Every registered test reports `description`, `purpose`, `requiredSetup`, `hazards`, `expectedMotionSummary`, `measuredData`, `targetCategory`, and `targetMechanism` to the Configurator UI.
- **Reliable Chunked Download + `BUNDLE_ACK`**: Recorded telemetry bundles are serialized deterministically, split into indexed NT4 raw chunk frames, verified by full SHA-256 + sample count in `CalibrationConfigurator`, and only marked complete on `BUNDLE_ACK`.

## Quick Usage in C++ (`Robot.h` / `Robot.cpp` + `RobotCalibration`)

Copy [BananaCalibrationAgent.h](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.h), [RobotCalibration.h](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.h), and [RobotCalibration.cpp](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.cpp) into your robot project, wire your subsystems inside `RobotCalibration`, and keep `Robot` down to 3 calls:

```cpp
// Robot.h
#include "RobotCalibration.h"

// SwerveHooks wiring is shown in "Default Swerve Calibration Test" below.
RobotCalibration m_calibration{swerveHooks};
```

```cpp
// Robot.cpp
Robot::Robot() {
    m_calibration.Init();
}

void Robot::RobotPeriodic() {
    m_calibration.Periodic();
}

void Robot::DisabledInit() {
    m_calibration.DisabledInit();
}
```

## Quick Usage in Java (`Robot.java` + `RobotCalibration.java`)

Copy [BananaCalibrationAgent.java](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.java) and [RobotCalibration.java](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.java) into `src/main/java/frc/robot/calibration/`, wire your subsystems inside `RobotCalibration.java`, and keep `Robot.java` minimal:

```java
import edu.wpi.first.wpilibj.TimedRobot;
import frc.robot.calibration.RobotCalibration;

public class Robot extends TimedRobot {
    // SwerveHooks wiring is shown in "Default Swerve Calibration Test" below.
    private final RobotCalibration calibration = new RobotCalibration(swerveHooks);

    @Override
    public void robotInit() {
        calibration.init();
    }

    @Override
    public void robotPeriodic() {
        calibration.periodic();
    }

    @Override
    public void disabledInit() {
        calibration.disabledInit();
    }
}
```

---

## Robot Lifecycle & Test Mode Setup

- **`RobotInit()` / `robotInit()`:** Runs once at boot. It publishes the `/BananaCal` NT4 topics and registers your tests so `CalibrationConfigurator` can discover your robot and list its tests immediately—even while the robot is still **Disabled**.
- **`RobotPeriodic()` / `robotPeriodic()`:** Runs every control loop in **all** modes (Disabled, Test, Teleop, Auto). `CalibrationConfigurator` needs to communicate with your robot while **Disabled** (to run preflight checks and download recorded data bundles after a test finishes) as well as while **Enabled + Test** (to run the test and stream live telemetry).
- **`DisabledInit()` / `disabledInit()`:** Runs the instant the robot disables. Calling `DisabledInit()` / `disabledInit()` immediately disarms any active calibration run and triggers `SafeStopAll()` so no mechanism can stay armed or keep moving.
- **`TestInit()` / `TestPeriodic()` (`testInit()` / `testPeriodic()`):** Keep these **empty** (or ensure they do not command the mechanisms being calibrated). Because `RobotPeriodic()` already runs during Test mode, any motor commands in `TestPeriodic()` would fight `RobotCalibration`. Also note that calibration never enables the robot automatically—you must manually select **Test** and click **Enable** on the Driver Station.

---

## Setup Order

Edit `RobotCalibration.h`/`.cpp` (C++) or `RobotCalibration.java` (Java) in this order. Each step points at the matching part of the Complete Key below, which is where every field and callback is actually explained.

1. **Wire your drivetrain** by passing `SwerveHooks` to the `RobotCalibration` constructor (see Default Swerve Calibration Test below), and set your robot name. → Key §1
2. **`Init()` / `init()`** — start NT4, bind `SafeStopAll()` / `safeStopAll()`, register tests. Already written for you in the template. → Key §1–§2
3. **`SafeStopAll()` / `safeStopAll()`** — put a real stop call for every calibrated subsystem here. → Key §1
4. **`PopulateSample(...)` / `populateSample(...)`** — fill in the sensor/command channels for whichever mechanism is being tested. → Key §7
5. **`RegisterTests()` / `registerTests()`** — describe each test, declare its arguments and limits, and bind its lifecycle callbacks. → Key §3–§6
6. **`Periodic()` / `periodic()` and `DisabledInit()` / `disabledInit()`** — already written for you in the template; just make sure `Robot` calls them. → Key §1–§2

---

## Default Swerve Calibration Test

Pass `SwerveHooks` to `RobotCalibration` and the **Swerve Calibration** test appears in `CalibrationConfigurator` ready to run. No test registration, sequencing, or sample logging to write. The hooks are the only team-specific part:

- `drive(vxMps, vyMps, omegaRadps)` — call your drivetrain module's normal **robot-relative** drive function.
- `stop()` — optional; defaults to `drive(0, 0, 0)`.
- `readState(out)` — fill module volts/positions/velocities/currents (order FL, FR, BL, BR) and chassis pose/velocity.

The 13.5 s sequence runs on carpet with wheels on the ground (keep about 3 m x 3 m clear): settle, forward, coast, backward, coast, strafe, coast, rotate CCW, coast, rotate CW, coast. Speeds are Configurator arguments: `driveSpeedMps` (default 1.0) and `rotationRadps` (default 1.0). Commands ramp smoothly at phase edges, and abort/disable/heartbeat loss safe-stops through your hooks.

> **Sim modules overshoot or steer much faster than the real robot?** Run the prebuilt **Swerve Steer Step (Overshoot)** test on the real robot and fit it in `CalibrationConfigurator` — the fitted steer inertia, scrub, and friction values let you fix BananaSim's steer values to match your modules. It does not tune your robot PID, and it cannot remove overshoot caused by Phoenix sim's 20 ms voltage hold. The 11.5 s test steps drive direction forward → strafe → back → strafe twice at low speed with no ramping, so modules make sharp 90° target steps under carpet load.

CTRE Phoenix 6 wiring example (adapt names/constants to your generated drivetrain):

```java
RobotCalibration.SwerveHooks swerveHooks = new RobotCalibration.SwerveHooks() {
    @Override public void drive(double vx, double vy, double omega) {
        drivetrain.setControl(new SwerveRequest.RobotCentric()
            .withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega));
    }
    @Override public void readState(RobotCalibration.SwerveState out) {
        var state = drivetrain.getState();
        for (int i = 0; i < 4; i++) {
            var module = drivetrain.getModule(i);
            out.steerVolts[i] = module.getSteerMotor().getMotorVoltage().getValueAsDouble();
            out.driveVolts[i] = module.getDriveMotor().getMotorVoltage().getValueAsDouble();
            out.steerPosRad[i] = state.ModuleStates[i].angle.getRadians();
            // CTRE Tuner X swerve uses FusedCANcoder (SensorToMechanismRatio = 1.0,
            // RotorToSensorRatio = STEER_GEAR_RATIO), so steerMotor.getVelocity() is
            // ALREADY in azimuth rotations/s — do NOT divide by STEER_GEAR_RATIO!
            // (Only divide by STEER_GEAR_RATIO if your TalonFX feedback is raw rotor.)
            out.steerVelRadps[i] =
                module.getSteerMotor().getVelocity().getValueAsDouble() * 2 * Math.PI;
            // For driveMotor, divide by DRIVE_GEAR_RATIO only if SensorToMechanismRatio == 1.0
            // (check that d(drivePosRad)/dt matches driveVelRadps).
            out.drivePosRad[i] =
                module.getDriveMotor().getPosition().getValueAsDouble() * 2 * Math.PI / DRIVE_GEAR_RATIO;
            out.driveVelRadps[i] = state.ModuleStates[i].speedMetersPerSecond / WHEEL_RADIUS_M;
            out.steerCurrentA[i] = module.getSteerMotor().getStatorCurrent().getValueAsDouble();
            out.driveCurrentA[i] = module.getDriveMotor().getStatorCurrent().getValueAsDouble();
        }
        out.chassisX_m = state.Pose.getX();
        out.chassisY_m = state.Pose.getY();
        out.chassisYawRad = state.Pose.getRotation().getRadians();
        out.chassisVxMps = state.Speeds.vxMetersPerSecond;
        out.chassisVyMps = state.Speeds.vyMetersPerSecond;
        out.chassisOmegaRadps = state.Speeds.omegaRadiansPerSecond;
    }
};
```

C++ is the same shape: `RobotCalibration::SwerveHooks{driveLambda, stopLambda, readStateLambda}`, using `drivetrain.SetControl(...)` with a robot-centric request and `GetState()` / `GetModule(i)` for readback.

---

## Complete Key: Everything You Can Set or Call

This is the reference dictionary for the robot-side integration, grouped the same way the code is grouped. C++ names are shown first, Java names second (`RegisterTest` / `registerTest`). The two agents support the same features; remaining differences are only naming/idiom and are noted where they matter.

### 1. `RobotCalibration` Wrapper (the file you edit)

| Thing | Meaning | Default / notes |
| :--- | :--- | :--- |
| `RobotCalibration(swerveHooks)` constructor | Enables the default swerve calibration test through your drivetrain module (see Default Swerve Calibration Test above). | Without hooks, no swerve test is registered. C++ also accepts `(intake, shooter, swerveHooks)` for the example mechanism test. |
| `"My2026Robot"` robot name | Label shown in `/BananaCal/Status` and saved into recorded log bundles. Change it to your robot's name. | Passed to `BananaCalibrationAgent(name, isSimulated)` inside the wrapper. |
| `frc::RobotBase::IsSimulation()` / `RobotBase.isSimulation()` | Tells the agent (and the Configurator) whether this run is desktop simulation or the real RoboRIO. | Already wired in the template; do not hardcode it. |
| `Init(ntInst)` / `init(ntInst)` | Starts NT4 publishing, binds `SafeStopAll()`, and calls `RegisterTests()`. Call once from `Robot` construction / `robotInit()`. | `ntInst` defaults to the default NetworkTables instance; only pass one if your robot code uses a non-default instance. |
| `Periodic()` / `periodic()` | Polls NT4 commands/heartbeats, populates the sample, steps any active test, records telemetry. Call every loop from `RobotPeriodic()` / `robotPeriodic()`, in **all** modes. | Already written in the template. |
| `DisabledInit()` / `disabledInit()` | Immediately disarms an active run (`ForceDisarm("Robot disabled")`). Call from `DisabledInit()` / `disabledInit()`; calling it from `AutonomousInit()` / `TeleopInit()` too is also fine. | Does nothing if no test is running. |
| `Agent()` / `getAgent()` | Escape hatch returning the underlying `BananaCalibrationAgent` if you need anything in Key §2 directly. | Normal teams never need this. |
| `SafeStopAll()` / `safeStopAll()` | Your fail-closed stop: command zero output / stop on **every** calibrated subsystem. The agent calls it automatically when a running test completes, is aborted, faults, leaves Enabled Test, sees FMS, or loses heartbeat. | It only runs on the transition out of a running test, not every loop while idle. |
| `PopulateSample(sample)` / `populateSample(sample)` | Fills the sample channels (Key §7) from your sensors each loop. Because `mech*` channels are shared across single-mechanism tests, use the template's `ActiveTarget` (set in `onStart`, cleared in `onStop`) to populate only the active mechanism. | Called every loop, even while Disabled, so preflight sees live values. |
| `RegisterTests()` / `registerTests()` | Where all your tests are defined and registered (Key §3–§6). Called once by `Init()` / `init()`. | Add one block per test. |

### 2. `BananaCalibrationAgent` (the drop-in agent)

You normally only touch these through the wrapper, but this is everything public on the agent itself.

| Call | Meaning | Default / notes |
| :--- | :--- | :--- |
| `BananaCalibrationAgent(robotName, isSimulated)` | Creates the agent. Empty/null name falls back to `"FRCRobot"`. | Java also has a one-argument `BananaCalibrationAgent(robotName)` with `isSimulated = false`. |
| `StartWithDefaultNT4Server(ntInst)` / `startWithDefaultNT4Server(ntInst)` | Publishes the `/BananaCal` v2.0.0 topics on that NetworkTables instance. Stops any previous run of the agent first. | `ntInst` defaults to the default instance in both languages. |
| `StartStandaloneServer(listenAddress, port4)` / `startStandaloneServer(listenAddress, port4)` | Starts its own NT4 server instead of using WPILib's, mainly for headless tests outside `TimedRobot`. `Stop()` / `stop()` shuts that owned server down. | Defaults: listen on all addresses, default NT4 port. Not for normal robot code. |
| `Stop()` / `stop()` | Safe-stops a running test (state `Aborted`), then closes all NT4 publishers/subscribers. Also runs from the C++ destructor. | A standalone server instance is stopped and destroyed; the default WPILib instance is left alone. |
| `SetSafeStopCallback(cb)` / `setSafeStopCallback(cb)` | Registers your `SafeStopAll()` as the emergency-stop handler. | Java: passing `null` resets it to a no-op. |
| `Periodic(nowS, isCalibrationModeActive, fmsAttached, readSensors)` / `periodic(...)` | One agent loop: drain heartbeats/commands, populate sensors via `readSensors`, step the active test, publish status/telemetry. | `nowS` is a monotonic timer in seconds; `isCalibrationModeActive` must be true **only** when Enabled + Test; `fmsAttached` blocks everything when true. |
| `ForceDisarm(reason)` / `forceDisarm(reason)` | Immediately ends a running test as `Fault` with your reason string, calling `onStop()` + SafeStop. | No-op if nothing is running. Reason defaults to `"Exited Test/Calibration mode"` in both languages. |
| `RegisterTest(...)` / `registerTest(...)` | Registers one test. See Key §3. Registering the same `actionId` again **replaces** the old registration. | C++ silently ignores an empty `actionId`; Java throws `IllegalArgumentException`. |
| `ClearTests()` / `clearTests()` | Removes every registered test. | Do not call while a test is running; the active test will fault as missing from the registry. |
| `SetSimulatedHost(bool)` / `setSimulatedHost(bool)`, `IsSimulatedHost()` / `isSimulatedHost()` | Change/read the simulated-host flag after construction. | Also settable in the constructor. |
| `GetState()` / `getState()` | Current supervisor state: `Idle`, `PreflightReady`, `Running`, `Completed`, `Aborted`, or `Fault` (Java: `IDLE`, `PREFLIGHT_OK`, `RUNNING`, `COMPLETE`, `ABORTED`, `FAULT`). | |
| `HasBundle()` / `hasBundle()`, `IsBundleAcked()` / `isBundleAcked()` | Whether a recorded bundle is waiting, and whether the Configurator has acknowledged downloading it. | |

### 3. Registering a Test: Lifecycle Callbacks

C++ registration takes the spec plus callbacks positionally:

```cpp
m_calAgent.RegisterTest(spec, onStart, onPeriodic, onStop);                 // basic
m_calAgent.RegisterTest(spec, onStart, onPeriodic, onStop, isDone); // with isDone (see below)
```

Java registration takes the spec plus one `TestLifecycle` object whose methods you override:

```java
calAgent.registerTest(spec, new BananaCalibrationAgent.TestLifecycle() {
    @Override public void onStart(Map<String, Object> args, BananaCalibrationAgent.CalibrationSample s) { }
    @Override public void onPeriodic(double elapsedS, Map<String, Object> args, BananaCalibrationAgent.CalibrationSample s) { }
    @Override public boolean isDone(double elapsedS, Map<String, Object> args, BananaCalibrationAgent.CalibrationSample s) { return false; }
    @Override public void onStop() { }
});
```

| Callback | When it runs | What to put in it |
| :--- | :--- | :--- |
| `onStart(args, hw)` / `onStart(args, currentSensors)` | Once, when the test starts. C++ `hw` is the hardware/sensor snapshot; Java gets the current sample. | Set `ActiveTarget`, deploy/zero/home the mechanism, capture starting state. Optional in Java (default does nothing); in C++ pass a lambda even if it only sets `ActiveTarget`. |
| `onPeriodic(elapsedS, args, hw)` / `onPeriodic(elapsedS, args, currentSensors)` | Every robot loop while the test is active (Enabled + Test, no FMS, heartbeat valid). `elapsedS` is seconds since test start. | Command your subsystem/module methods here, with your normal soft limits and interlocks active. This is the only callback Java requires you to implement. |
| `onStop()` | Once, when a running test ends for **any** reason: completed, aborted, faulted, disabled, heartbeat lost. Runs before `SafeStopAll()`. | Clear `ActiveTarget`, stop the subsystem. Keep it safe to run even if the test barely started. |
| `isDone(elapsedS, args, hw)` / `isDone(elapsedS, args, currentSensors)` | Checked once per loop, after `onPeriodic` and after that loop's sample is recorded. Return `true` to finish the test normally (`Completed`). | A pure check only: "has the arm reached the target?", "has the flywheel settled?", "has current dropped?" Do not command motors here; `onStop()` + `SafeStopAll()` handle stopping. Full timing rules below. |

#### How a test ends: `durationS`, `isDone`, and `maxDurationS`

These three are easy to mix up, so here is exactly what each one does:

- **`durationS`** is not a spec field. It is a reserved **argument name** (Key §5). If you declare a `durationS` argument on the test, its value is the planned run length in seconds, adjustable in the Configurator before the run. If you do not declare it, the planned length falls back to `minDurationS` (Key §4).
- **`isDone`** is your early/normal finish condition. Use it when the test should end because the mechanism *did the thing*, not because a clock ran out: reached a position, settled at speed, finished a coast-down. It is optional; without it the test simply runs for its planned duration.
- **`maxDurationS`** (Key §4) is the hard safety cap in seconds, default `20.0`. It is **not** the planned length. If elapsed time reaches it, the agent faults the test (`"Calibration action exceeded maxDurationS."`), calls `onStop()` + `SafeStopAll()`, and still finalizes the recorded bundle if at least 2 samples were captured. Set it comfortably above the longest legitimate run so a healthy test never touches it.

Exact order each loop while running:

1. Heartbeat watchdog and safety limits (Key §6) are checked first; either one ends the test immediately.
2. If you did **not** provide `isDone` (C++: no 5th argument; Java: no `isDone` override) and elapsed time has reached the planned duration, the test completes before `onPeriodic` runs that loop. If you **did** provide `isDone`, the planned duration is ignored and only `isDone` (or the cap) ends the test normally.
3. If elapsed time has reached `maxDurationS`, the test faults before `onPeriodic` runs that loop. This check beats everything else that loop, in both languages.
4. `onPeriodic` runs and the loop's sample is recorded.
5. `isDone` is checked; returning `true` completes the test.

Practical setup: a test that should spin for 2 s then coast until slow might provide `isDone` returning true once velocity drops near zero, and set `maxDurationS = 8.0` as the fault cap if the mechanism never slows down. Never set `maxDurationS` equal to the planned duration; a healthy test should finish well before the cap.

```cpp
// C++: finish when the arm reaches the target angle, fault if it takes over 6 s.
spec.maxDurationS = 6.0;
m_calAgent.RegisterTest(
    spec,
    onStart, onPeriodic, onStop,
    [this](double elapsedS, const ParsedActionArgs& args, const CalibrationHardwareState& hw) {
        return std::abs(hw.sensors.mechPosSI - args.GetDouble("targetAngleRad", 0.0)) < 0.02;
    });
```

```java
// Java: same idea, overriding isDone inside the lifecycle.
spec.maxDurationS = 6.0;
calAgent.registerTest(spec, new BananaCalibrationAgent.TestLifecycle() {
    @Override public void onPeriodic(double elapsedS, Map<String, Object> args,
                                     BananaCalibrationAgent.CalibrationSample s) {
        // command the arm toward the target, interlocks active
    }
    @Override public boolean isDone(double elapsedS, Map<String, Object> args,
                                    BananaCalibrationAgent.CalibrationSample s) {
        double target = ((Number) args.getOrDefault("targetAngleRad", 0.0)).doubleValue();
        return Math.abs(s.mechPosSI - target) < 0.02;
    }
    @Override public void onStop() { /* stop the arm */ }
});
```

### 4. Test Spec Fields (`CalibrationActionSpec` / `TestDescriptor`)

Every field you can set on `spec`. Anything you leave alone keeps the default shown.

| Field | Meaning | Default |
| :--- | :--- | :--- |
| `actionId` | Unique ID for the test, e.g. `"front_intake_step"`. Required; re-registering the same ID replaces the old test. | `""` (invalid) |
| `displayName` | Human-readable name shown in the Configurator. | `""` |
| `subsystem` | Overlay subsystem key this test calibrates, e.g. `"electrical"`, `"swerve"`, `"mechanisms.FrontIntake"`. Also recorded as the bundle's subsystem. | `""` (bundle records `"unknown"`) |
| `targetCategory` | Mechanism/system type, e.g. `"electrical"`, `"swerve_steer"`, `"swerve_drive"`, `"intake"`, `"flywheel"`, `"arm"`, `"hood"`, `"wrist"`, `"turret"`, `"four_bar"`, `"elevator"`, `"differential"`, `"coupling"`. | `""` |
| `targetMechanism` | Exact mechanism or coupling name from your robot's `sidecar.json`, e.g. `"FrontIntake"`, `"Turret"`, `"Hood"`. | `""` |
| `stageLabel` | Free-form label for multi-stage tests; reported as the active stage while running. | `""` |
| `testType` | Which log/fit type this is. C++: `LogTestType::Unknown`, `BatteryLoad`, `SteerScrub`, `DriveCoast`, `DriveTraction`, `FullSwerve`, `Flywheel`, `Intake`, `Arm`, `Elevator`, `Differential`, `Coupled`. Java: `spec.setTestType(LogTestType.INTAKE)` etc., or the matching string `"unknown"`, `"battery_load"`, `"steer_scrub"`, `"drive_coast"`, `"drive_traction"`, `"full_swerve"`, `"flywheel"`, `"intake"`, `"arm"`, `"elevator"`, `"differential"`, `"coupled"`. | `Unknown` / `"unknown"` |
| `minDurationS` | Planned run length in seconds **when no `durationS` argument is declared** (see "How a test ends" in Key §3). Despite the name it is a fallback duration, not an enforced minimum. | `0.5` |
| `maxDurationS` | Hard safety cap in seconds. Reaching it faults the test; it is not the planned length. Set it well above the longest legitimate run. See Key §3. | `20.0` |
| `defaultHeartbeatTimeoutS` | Seconds without a Configurator heartbeat before the watchdog safe-stops the test. A declared `heartbeatTimeoutS` argument overrides it per run (Key §5). | `0.5` |
| `requiresWheelsOffGround` | Marks tests that need the chassis on blocks. Shown as a warning in the Configurator, and if you also declare a `wheelsOffGround` bool argument, preflight requires the operator to confirm it `true` (Key §5). | `false` |
| `description` | Plain-language explanation of what the test does, shown before arming. | `""` |
| `purpose` | What parameters or physical behavior this test isolates. | `""` |
| `requiredSetup` | Physical setup prerequisites: blocks vs carpet, clearance, game piece in/out. | `""` |
| `hazards` | Safety hazards to watch during motion. | `""` |
| `expectedMotionSummary` | What the robot will visibly do, so the operator can sanity-check before running. | `""` |
| `measuredData` | List of sensor/command channel names this test records, shown in the Configurator. C++: `spec.measuredData = {"battery_voltage_v", ...};` Java: `Collections.addAll(spec.measuredData, "battery_voltage_v", ...);` | empty |
| `defaultLimits` | Safety limits checked every loop while running. See Key §6. | See Key §6 |
| `args` | Tunable arguments the operator can adjust in the Configurator before running. See Key §5. | empty |

### 5. Test Arguments (`CalibrationActionArgSpec` / `ArgSpec`)

Declare arguments on `spec.args`; the Configurator builds bounded controls for them, the agent validates every value before the test starts, and your callbacks read the validated values. Undeclared arguments sent by the Configurator are rejected, and missing required arguments fail preflight.

| Field | Meaning | Default |
| :--- | :--- | :--- |
| `name` | Argument name, e.g. `"voltage"`. Also the key you read in callbacks. | `""` |
| `type` | C++: `CalibrationArgType::Double`, `Int`, `Bool`, `Enum`, `String`. Java: `"double"`, `"int"`, `"bool"`, `"enum"`, `"string"`. | `Double` / `"double"` |
| `required` | If true, preflight fails when the Configurator does not send a value. | `false` |
| `minValue` / `maxValue` | Allowed range for `double`/`int` arguments; out-of-range values are rejected before the test starts. | `-1e9` / `1e9` (effectively unbounded — set real bounds) |
| `defaultDouble` / `defaultInt` / `defaultBool` / `defaultString` | Value used when the operator does not change it. The matching default is always present in the callback args, even if nothing was sent. | `0.0` / `0` / `false` / `""` |
| `allowedEnums` | Allowed values for `enum` arguments. Values outside the list are rejected before the test starts. | empty (any value) |
| `unit` | Unit label shown next to the control, e.g. `"V"`, `"rad"`, `"s"`. | `""` |
| `description` | Explanation shown in the Configurator. | `""` |

Helpers for every type:

```cpp
spec.args.push_back(CalibrationActionArgSpec::DoubleArg("voltage", 6.0, 1.0, 12.0, "V", "Applied step voltage"));
spec.args.push_back(CalibrationActionArgSpec::BoolArg("wheelsOffGround", false, "Chassis is on blocks"));
// Also: IntArg(name, def, min, max, unit, desc), EnumArg(name, def, allowed, desc), StringArg(name, def, desc)
```

```java
spec.args.add(BananaCalibrationAgent.ArgSpec.doubleArg("voltage", 6.0, 1.0, 12.0, "V", "Applied step voltage"));
spec.args.add(BananaCalibrationAgent.ArgSpec.boolArg("wheelsOffGround", false, "Chassis is on blocks"));
// Also: intArg(name, def, min, max, unit, desc), enumArg(name, def, allowed, desc), stringArg(name, def, desc)
```

Reading values in callbacks:

```cpp
double voltage = args.GetDouble("voltage", 6.0);   // also GetInt / GetBool / GetString
```

```java
double voltage = BananaCalibrationAgent.getDouble(args, "voltage", 6.0);
// Also: getInt / getBool / getString with the same (args, key, fallback) shape
```

**Reserved argument names** — declare these like normal arguments to opt into the built-in behavior; if you do not declare them, the defaults apply and the Configurator cannot send them:

| Name | Type | Effect |
| :--- | :--- | :--- |
| `durationS` | double, seconds | Planned run length for this run, overriding the `minDurationS` fallback. See "How a test ends" in Key §3 for how it interacts with `isDone` and `maxDurationS`. Give it sane bounds, e.g. default `4.0`, min `0.5`, max below `maxDurationS`. |
| `heartbeatTimeoutS` | double, seconds | Per-run heartbeat watchdog timeout, overriding `defaultHeartbeatTimeoutS`. |
| `wheelsOffGround` | bool | Operator confirmation for `requiresWheelsOffGround` tests. Preflight only checks it if the argument is declared; declaring it is how you make the confirmation mandatory. |

### 6. Safety Limits (`spec.defaultLimits`)

Checked every loop while a test runs, against the sample you populated. Any breach faults the test and calls `onStop()` + `SafeStopAll()`. Position/velocity limits only look at the primary mechanism channels (`mechPosSI` / `mechVelSI`), so set them in that mechanism's SI units (rad or m, rad/s or m/s).

| Field | Trips when | Default |
| :--- | :--- | :--- |
| `minPositionSI` / `maxPositionSI` | `mechPosSI` goes outside `[min, max]`. Also checked at preflight against the starting position. | `-inf` / `+inf` (off) |
| `maxAbsVelocitySI` | `abs(mechVelSI)` exceeds it. | `+inf` (off) |
| `maxAbsCurrentA` | The largest of `totalCurrentA`, `mechCurrentA`, `mechCurrentBA`, and every steer/drive current exceeds it. | `120.0` A |
| `minBatteryVoltageV` | `batteryVoltageV` drops below it. Also checked at preflight. | `6.5` V |
| `maxAbsSteerVoltageV` / `maxAbsDriveVoltageV` | Any steer/drive command whose voltage exceeds the limit trips. `Voltage` commands use `abs(demand)`; `DutyCycle` commands use `abs(demand) * batteryVoltageV`; other modes are not voltage-checked. | `12.0` V each |

On top of these, the agent always faults a running test if the robot leaves Enabled Test, FMS attaches, or the heartbeat watchdog times out, regardless of limit settings.

### 7. Sample Channels (`CalibrationLogSample` / `CalibrationSample`)

Fill these in `PopulateSample` / `populateSample` from your real sensors, in canonical SI units. The agent overwrites `timestampS` with elapsed test time when recording, so you do not set it. Channels you leave at their defaults are recorded as those defaults, so populate everything your test type needs:

- **All tests:** `batteryVoltageV` (V). Add `totalCurrentA` (A) for battery-load tests.
- **Single-axis mechanism** (intake, flywheel/shooter, arm, elevator, hood, wrist, turret, four-bar): `mechCmd`, `mechPosSI` (rad, or m for elevator), `mechVelSI` (rad/s, or m/s), `mechCurrentA` (stator A).
- **Dual-axis / differential / coupled:** the primary four above, plus `mechCmdB`, `mechPosBSI`, `mechVelBSI`, `mechCurrentBA` for axis B.
- **Swerve / drivetrain:** per-module arrays `[0..3]` — `steerCmds`, `driveCmds`, `steerPosRad`, `steerVelRadps`, `steerCurrentA`, `drivePosRad`, `driveVelRadps`, `driveCurrentA`. Add chassis pose/twist (`chassisX_m`, `chassisY_m`, `chassisYawRad`, `chassisVxMps`, `chassisVyMps`, `chassisOmegaRadps`) for traction / full-swerve tests.

`mechCmd`, `mechCmdB`, `steerCmds[i]`, and `driveCmds[i]` are `MotorCommand` values describing what you commanded, so the fit knows the input that produced the measured motion:

| `MotorCommand` part | C++ | Java |
| :--- | :--- | :--- |
| Set voltage | `cmd.SetVoltage(volts)` | `cmd.setVoltage(volts)` |
| Set duty cycle | `cmd.SetDutyCycle(duty)` | `cmd.setDutyCycle(duty)` |
| Set disabled | `cmd.SetDisabled()` | `cmd.setDisabled()` |
| Other modes | `cmd.mode` can also be `TorqueCurrent`, `PositionVoltage`, `VelocityVoltage` with `cmd.demand` set manually. | `cmd.mode` can also be `MotorControlMode.TORQUE_CURRENT`, `POSITION_VOLTAGE`, `VELOCITY_VOLTAGE` with `cmd.demand` set manually. Array entries like `steerCmds[i]` can also be assigned from the `MotorCommand.voltage(v)` / `dutyCycle(d)` / `disabled()` factories; `mechCmd`/`mechCmdB` are `final`, so mutate them with the setters. |
| Neutral mode | `cmd.neutralMode` = `NeutralMode::Brake` (default) or `NeutralMode::Coast`. | `cmd.neutralMode` = `NeutralMode.BRAKE` (default) or `NeutralMode.COAST`. |
| Current limits | `cmd.statorCurrentLimit` (default `60.0` A), `cmd.supplyCurrentLimit` (default `40.0` A). | Same field names and defaults. |

## Pose reset (Block 8A)
Practice/Match teleport publishes `/BananaSim/PoseReset/{seq,x_m,y_m,heading_deg,timestamp_s}`
over NT4 when the NT4 bridge is connected; robot code may subscribe
to reset odometry. No helper file required.

## Limelight Vision NT4 & Web UI (Block 11)
`FRCBananaSim` connects as an **NT4 Client by default** (`127.0.0.1:5810` to WPILib robot code's NT4 server, overrideable via `--nt4-host`, `--nt4-port`, or `--nt4-server`) and exposes every configured non-driver camera in `sidecar.cameras[]` under `/<ntTableName>/*` (such as `/limelight/*` and SystemCore USB streams `/limelightsc0/*`..`/limelightsc3/*`):

- **100% Pixel-Based Vision Pipeline:** GPU simulation renders each camera via OpenGL 3.3 PBR (with distortion, exposure, motion blur, sensor noise, bloom, and rolling shutter) and transfers frames through non-stalling async double-buffered `GL_PIXEL_PACK_BUFFER` (PBO) readback **even when the preview window is closed**. Results are solved strictly from rendered pixels:
  - **`apriltag`**: `AprilRobotics/apriltag` C detector + distortion-aware C++ `solvePnP` (`IPPE-Square` single-tag ambiguity, multi-tag Levenberg-Marquardt PnP, gyro-assisted MegaTag2).
  - **`color`**: Pixel-space HSV thresholding + 3x3 erosion/dilation morphology + 8-connected contour extraction + aspect/fullness filtering.
  - **`detector` / `classifier`**: ONNX Runtime C++ CPU inference (`.onnx` + `labels.txt`), with pure-pixel HSV + circularity fallback when no `.onnx` is attached.
  - *(Headless no-GL note: `FRCBananaSimHeadless` has no OpenGL context; vision is disabled by default unless `--allow-analytical-vision-headless` is passed, and headless vision is slot-0 only.)*
- **Start inactive:** every Limelight starts OFF each sim launch (runtime-only, sidecar `enabled` just defines existence); turn each on in the Camera & Vision Studio or its web UI. Inactive = no render/detect/stream, one cleared `tv=0` NT state.
- **MegaTag2 needs orientation:** publish fresh `robot_orientation_set` every loop; without it (or after it goes stale) `botpose_orb*` is zeroed with huge stddevs — it does not fall back to MT1 yaw.
- **Latency Ring Buffer & Pipeline FPS Caps:** Each frame is stamped at physics shutter capture time and queued through a timestamped `LatencyRingBuffer` modeling `cl` (PBO readback + capture delay), `tl` (pipeline compute + `extraPipelineDelayMs` + SystemCore load penalty + deterministic jitter), `frameDropPct`, and hardware pipeline FPS caps (`effectiveFps = min(sensorFps, pipelineFps)`; preset estimates LL3 ~23 / LL3G ~34 / LL4 ~45 FPS, measured value tuned in `calibrated.json` via CalibrationConfigurator fetch/manual entry). Both `cl`/`tl` and `botpose[6]` (`t2d[2]`) reflect the actual simulated shutter-to-publish delay.
- **Published topics:** `tv`, `tx`, `ty`, `txnc`, `tync`, `ta`, `tid`, `t2d`, `tcornxy`, `rawfiducials`, `rawdetections`, `stddevs`, `botpose`, `botpose_wpiblue`, `botpose_wpired`, `botpose_orb`, `botpose_orb_wpiblue`, `botpose_orb_wpired`, `camerapose_robotspace`, `camerapose_targetspace`, `targetpose_cameraspace`, `targetpose_robotspace`, `botpose_targetspace`, `getpipe`, `getpipetype`, `tclass`, `hb`, `cl`, `tl`, `json`.
- **Subscribed robot controls:** `pipeline`, `ledMode`, `camMode`, `stream`, `snapshot`, `crop`, `camerapose_robotspace_set`, `robot_orientation_set`, `fiducial_id_filters_set`, `fiducial_downscale_set`, `imu_mode_set`.
- **Consuming MegaTag1 / MegaTag2 in Robot Code (Java example):**

  ```java
  // 1. Publish gyro heading each loop so MegaTag2 (botpose_orb_wpiblue) stays locked
  var llTable = NetworkTableInstance.getDefault().getTable("limelight");
  llTable.getEntry("robot_orientation_set").setDoubleArray(new double[] {
      gyroYawDeg, gyroYawRateDegPerSec, 0.0, 0.0, 0.0, 0.0
  });

  // 2. Consume botpose_orb_wpiblue (MT2) or botpose_wpiblue (MT1) with latency compensation & stddevs
  double[] pose = llTable.getEntry("botpose_orb_wpiblue").getDoubleArray(new double[0]);
  double[] stddevs = llTable.getEntry("stddevs").getDoubleArray(new double[12]);
  if (pose.length >= 11 && pose[7] >= 1.0) { // pose[7] == tagCount
      double cl = llTable.getEntry("cl").getDouble(0.0);
      double tl = llTable.getEntry("tl").getDouble(0.0);
      double captureTimestampS = Timer.getFPGATimestamp() - (cl + tl) / 1000.0;
      // Equivalent: Timer.getFPGATimestamp() - pose[6] / 1000.0 (pose[6] == total latency ms)

      Pose2d visionPose = new Pose2d(pose[0], pose[1], Rotation2d.fromDegrees(pose[5]));
      // stddevs layout: [0..5] = MT1 (x,y,z,r,p,yaw), [6..11] = MT2 (x,y,z,r,p,yaw)
      poseEstimator.addVisionMeasurement(
          visionPose,
          captureTimestampS,
          VecBuilder.fill(stddevs[6], stddevs[7], Units.degreesToRadians(stddevs[11])));
  }
  ```

  *(For MegaTag1 `botpose_wpiblue`, use `stddevs[0]`, `stddevs[1]`, and `Units.degreesToRadians(stddevs[5])`.)*
- **Embedded Web UI, MJPEG & REST (`+10*i` per camera):** Camera `i` serves the Limelight Web Dashboard at `http://127.0.0.1:<5801+10*i>`, MJPEG stream at `http://127.0.0.1:<5800+10*i>/stream.mjpg`, and REST JSON (`/results`, `/status`, `/config`, `/reset`) at `http://127.0.0.1:<5807+10*i>` (disable with `--no-vision-web`). Live Web UI or simulator tuning saves to `FRCBananaSim/Resources/Config/limelight_profiles.json` without ever modifying `sidecar.json`, `manifest.json`, or `calibrated.json`.
- Full setup (sidecar `cameras[]` fields, pipelines, ports, tuning): [LimelightGuide.md](LimelightGuide.md).


## Default Limelight calibration report

The copied `RobotCalibration` (C++ and Java) registers a default `limelight_report`
test: no motion, samples the camera NT table (`tableName` arg, default `limelight`)
cl/tl for `durationS`, estimates pipeline FPS from tl updates, and publishes JSON to
`/BananaCal/LimelightReport` (fps/cl/tl/host/table/calFetchUrl). CalibrationConfigurator
shows it on the Vision page and can apply FPS/latency to the draft overlay; lens
calibration is fetched by the calibrator from `http://<host>:5807/cal-file`.
