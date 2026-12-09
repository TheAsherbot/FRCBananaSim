# BananaCalibrationAgent — Robot-Side Season-Code Integration (C++ & Java)

> **Other copy:** [FRCBananaSim/Resources/RobotIntegration/README.md](../FRCBananaSim/Resources/RobotIntegration/README.md) (keep both copies in sync).

Drop [BananaCalibrationAgent.h](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.h) + [RobotCalibration.h](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.h) / [RobotCalibration.cpp](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.cpp) (WPILib C++) or [BananaCalibrationAgent.java](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.java) + [RobotCalibration.java](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.java) (WPILib Java) into your robot project to expose your team's registered calibration tests over NT4 (`/BananaCal` v2.0.0) to `CalibrationConfigurator`. Both agents are **100% self-contained single files** with zero FRCBananaSim or third-party dependencies (only standard WPILib NetworkTables).

**Keep `Robot.cpp` / `Robot.java` clean:** All NT4 setup, `SafeStop` wiring, test registration (`RegisterTest` / `registerTest`), and `CalibrationSample` population live inside `RobotCalibration`, so `Robot` only needs 3 one-line lifecycle calls (`Init` / `init`, `Periodic` / `periodic`, `DisabledInit` / `disabledInit`).

**Important:** Neither agent contains hardcoded tests. You register tests inside `RobotCalibration` that call your own subsystem/module methods, so your robot's existing clamps, interlocks, sequencing, and coordination are always preserved on both the **real RoboRIO** and **desktop WPILib simulation**.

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

RobotCalibration m_calibration{m_intake, m_shooter};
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

Inside [`RobotCalibration.cpp`](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.cpp), `Init()` starts NT4, binds `SafeStopAll()`, and calls `RegisterTests()` using `m_calAgent.RegisterTest(spec, onStart, onPeriodic, onStop)`:
- **`onStart(const ParsedActionArgs& args, const CalibrationHardwareState& hw)`**: Runs once when the test starts. `args` holds the run arguments sent from the Calibration Configurator; `hw` holds the current hardware/sensor snapshot.
- **`onPeriodic(double elapsedS, const ParsedActionArgs& args, const CalibrationHardwareState& hw)`**: Runs every robot loop while the test is active (`Enabled + Test`, `!FMS`, valid heartbeat). `elapsedS` (`t`) is seconds since test start.
- **`onStop()`**: Runs once when the test finishes, is aborted, or the robot disables. Safely stop all mechanisms here.

## Quick Usage in Java (`Robot.java` + `RobotCalibration.java`)

Copy [BananaCalibrationAgent.java](../FRCBananaSim/Resources/RobotIntegration/BananaCalibrationAgent.java) and [RobotCalibration.java](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.java) into `src/main/java/frc/robot/calibration/`, wire your subsystems inside `RobotCalibration.java`, and keep `Robot.java` minimal:

```java
import edu.wpi.first.wpilibj.TimedRobot;
import frc.robot.calibration.RobotCalibration;

public class Robot extends TimedRobot {
    private final RobotCalibration calibration = new RobotCalibration(/* intake, shooter */);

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

Inside [`RobotCalibration.java`](../FRCBananaSim/Resources/RobotIntegration/RobotCalibration.java), `init()` starts NT4, binds `safeStopAll()`, and calls `registerTests()` using `calAgent.registerTest(spec, new BananaCalibrationAgent.TestLifecycle() { ... })`:
- **`onStart(Map<String, Object> args, CalibrationSample currentSensors)`**: Optional hook run once when the test starts.
- **`onPeriodic(double elapsedS, Map<String, Object> args, CalibrationSample currentSensors)`**: Runs every robot loop while `Enabled + Test`, `!FMS`, and heartbeat are valid.
- **`onStop()`**: Runs once when the test finishes, is aborted, or the robot disables.

---

## Robot Lifecycle & Test Mode Setup

- **`RobotInit()` / `robotInit()`:** Runs once at boot. It publishes the `/BananaCal` NT4 topics and registers your tests so `CalibrationConfigurator` can discover your robot and list its tests immediately—even while the robot is still **Disabled**.
- **`RobotPeriodic()` / `robotPeriodic()`:** Runs every control loop in **all** modes (Disabled, Test, Teleop, Auto). `CalibrationConfigurator` needs to communicate with your robot while **Disabled** (to run preflight checks and download recorded data bundles after a test finishes) as well as while **Enabled + Test** (to run the test and stream live telemetry).
- **`DisabledInit()` / `disabledInit()`:** Runs the instant the robot disables. Calling `DisabledInit()` / `disabledInit()` immediately disarms any active calibration run and triggers `SafeStopAll()` so no mechanism can stay armed or keep moving.
- **`TestInit()` / `TestPeriodic()` (`testInit()` / `testPeriodic()`):** Keep these **empty** (or ensure they do not command the mechanisms being calibrated). Because `RobotPeriodic()` already runs during Test mode, any motor commands in `TestPeriodic()` would fight `RobotCalibration`. Also note that calibration never enables the robot automatically—you must manually select **Test** and click **Enable** on the Driver Station.

---

## Step-by-Step: What Each Part of `RobotCalibration` Does

If you are not sure where to start, edit `RobotCalibration.h`/`.cpp` (C++) or `RobotCalibration.java` (Java) in this order:

### 1. Wire Your Subsystems (Constructor & Members)
- **Where:** `RobotCalibration(...)` constructor and private member fields.
- **What it does:** Gives `RobotCalibration` access to the real subsystems you want to calibrate (e.g., `IntakeSubsystem`, `ShooterSubsystem`, `SwerveSubsystem`) without putting calibration code inside `Robot.cpp` / `Robot.java`.
- **What to edit:** Replace the commented `IntakeSubsystem` / `ShooterSubsystem` placeholders with your team's real subsystem types and pass them in from `Robot` (you can change the constructor to use pointers, references, or whatever fits your project). You can also change `"My2026Robot"` in `m_calAgent("My2026Robot", ...)` / `new BananaCalibrationAgent("My2026Robot", ...)` to your team's robot name—it is just the label shown in `/BananaCal/Status` and saved into recorded log bundles.

### 2. `Init()` / `init()` — Start NT4 & Register Everything
- **Where:** Called once from `Robot::RobotInit()` / `Robot.robotInit()`.
- **What it does:**
  1. `StartWithDefaultNT4Server(ntInst)` / `startWithDefaultNT4Server(ntInst)`: Publishes the `/BananaCal` v2.0.0 NT4 topics on your robot's default NetworkTables server so `CalibrationConfigurator` can discover your robot.
  2. `SetSafeStopCallback(...)` / `setSafeStopCallback(...)`: Registers `SafeStopAll()` / `safeStopAll()` as the emergency-stop handler.
  3. `RegisterTests()` / `registerTests()`: Registers all of your team's calibration tests.

### 3. `SafeStopAll()` / `safeStopAll()` — Fail-Closed Motor Stop
- **Where:** Private helper in `RobotCalibration`.
- **What it does:** Immediately commands **zero output / stop** on every calibrated mechanism. `BananaCalibrationAgent` calls this automatically whenever:
  - A test finishes normally
  - You click **ABORT** in `CalibrationConfigurator`
  - The robot leaves `Enabled + Test` mode or `FMS` attaches
  - The heartbeat watchdog times out or the Configurator disconnects
- **What to edit:** Call `.Stop()` / `.stop()` on every subsystem you calibrate.

### 4. `PopulateSample(...)` / `populateSample(...)` — Feed Live Sensors & Commands
- **Where:** Private helper called every loop by `Periodic()` / `periodic()`.
- **What it does:** Fills a `CalibrationLogSample` (C++) or `CalibrationSample` (Java) with your robot's current state in canonical SI units (radians, rad/s, meters, m/s, volts, amps). Because `mech*` channels are shared across single-mechanism tests, use `ActiveTarget` (set in `onStart`, cleared in `onStop`) to populate only the active mechanism.
- **Minimum channels required per mechanism type:**
  - **All tests:** `batteryVoltageV` (V)
  - **Single-axis mechanism** (*Intake, Flywheel/Shooter, Arm, Elevator, Hood, Wrist, Turret, Four-Bar*):
    - `mechCmd` (`SetVoltage(...)` / `setVoltage(...)`), `mechPosSI` (rad, or m for Elevator), `mechVelSI` (rad/s, or m/s for Elevator), `mechCurrentA` (stator A)
  - **Dual-axis / Differential / Coupled mechanism:**
    - Primary `mechCmd`, `mechPosSI`, `mechVelSI`, `mechCurrentA` **+** secondary `mechCmdB`, `mechPosBSI`, `mechVelBSI`, `mechCurrentBA`
  - **Swerve / Drivetrain** (*Steer Scrub, Drive Coast, Drive Traction, Full Swerve*):
    - `steerCmds[0..3]`, `driveCmds[0..3]`, `steerPosRad[0..3]`, `steerVelRadps[0..3]`, `steerCurrentA[0..3]`, `drivePosRad[0..3]`, `driveVelRadps[0..3]`, `driveCurrentA[0..3]`
    - Plus `chassisX_m`, `chassisY_m`, `chassisYawRad`, `chassisVxMps`, `chassisVyMps`, `chassisOmegaRadps` for traction / full-swerve tests
  - **Battery Load:** `batteryVoltageV`, `totalCurrentA`

### 5. `RegisterTests()` / `registerTests()` — Define Each Calibration Test
- **Where:** Private helper called by `Init()` / `init()`.
- **What it does:** Describes each test for `CalibrationConfigurator` and binds the 3 lifecycle callbacks (`onStart`, `onPeriodic`, `onStop`) that drive your real subsystem methods:
  - **Metadata (`CalibrationActionSpec` / `TestDescriptor`):**
    - `actionId`: Unique ID for the test (e.g. `"front_intake_step"`).
    - `displayName`, `description`, `purpose`, `requiredSetup`, `hazards`, `expectedMotionSummary`: Shown in the Configurator UI before you arm/run.
    - `subsystem`, `targetCategory`, `targetMechanism`, `testType`: Tells `CalibrationConfigurator` which mechanism in your robot's `sidecar.json` this test calibrates.
    - `defaultLimits`: Safety bounds (`maxAbsCurrentA`, `minBatteryVoltageV`, `minPositionSI`, `maxPositionSI`, `maxAbsVelocitySI`). If any limit is breached mid-test, `BananaCalibrationAgent` aborts and calls `SafeStopAll()`.
    - `args`: Optional tunable parameters (like `voltage` or `durationS`) that you can adjust in the Configurator UI before running.
  - **Lifecycle callbacks:**
    - `onStart`: Runs once when the test begins (e.g., deploy intake, zero state).
    - `onPeriodic`: Runs every loop while `Enabled + Test`, `!FMS`, and heartbeat are valid (command your subsystem here, keeping your normal soft limits and interlocks active).
    - `onStop`: Runs once when the test ends or aborts (stop the subsystem).

### 6. `Periodic()` / `periodic()` & `DisabledInit()` / `disabledInit()` — Runtime Loop & Disarm
- **Where:** Called from `Robot::RobotPeriodic()` / `Robot.robotPeriodic()` and `Robot::DisabledInit()` / `Robot.disabledInit()`.
- **What it does:**
  - `Periodic()` / `periodic()` reads `Timer::GetFPGATimestamp()`, checks `DriverStation::IsEnabled() && DriverStation::IsTest()` and `!DriverStation::IsFMSAttached()`, polls NT4 commands/heartbeats, records samples, and streams live telemetry back to `CalibrationConfigurator`.
  - `DisabledInit()` / `disabledInit()` calls `ForceDisarm("Robot disabled")` / `forceDisarm("Robot disabled")` so any active test is immediately disarmed the moment the robot disables.
