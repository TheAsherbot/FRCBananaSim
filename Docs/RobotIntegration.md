# BananaSimRecorder — Robot-Side Season-Code Integration (C++ and Java)

> **Other copy:** [FRCBananaSim/Resources/RobotIntegration/README.md](../FRCBananaSim/Resources/RobotIntegration/README.md) (keep both copies in sync).

Drop [`BananaSimRecorder.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorder.h) + [`BananaSimRecorderVersion.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderVersion.h) (and optionally [`BananaSimRecorderCTRE.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderCTRE.h) / [`BananaSimRecorderREV.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderREV.h)) into your WPILib **2026** C++ robot project. Register every mechanism **once**, call `recorder.Update()` in `RobotPeriodic()`, and write calibration tests as plain code in `TestPeriodic()`. Each Test-mode enable becomes one labeled recording that streams live over NT4 (`/BananaSim` v3) to CalibrationConfigurator; the configurator is a passive listener that labels and fits. The same stream feeds MatchRecorder for matches and drive practice.

**Header-only — no DLL to copy anywhere.** The recorder compiles into your robot program and only uses WPILib/ntcore (plus Phoenix 6 / REVLib if you use a vendor adapter), which your season project already links. The only BananaSim DLL is the existing `halsim_bananasim.dll` for running robot code against the sim; the recorder does not change it.

Java teams use the Java mirror below — same protocol, same desktop apps.

## Java

Drop [`BananaSimRecorder.java`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorder.java) into your WPILib **2026** Java robot project (package `frc.robot.calibration` — change the package line if your project layout differs), plus optionally [`BananaSimRecorderCTRE.java`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderCTRE.java) (Phoenix 6 TalonFX + CTRE swerve) and/or [`BananaSimRecorderREV.java`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderREV.java) (REV SparkMax/SparkFlex). No extra dependency or binary to copy: the recorder compiles into your robot program and only uses WPILib/ntcore (plus Phoenix 6 / REVLib if you use a vendor adapter), which your season project already has. It speaks the identical `/BananaSim` v3 protocol as the C++ header — same topics, frame encoding (shared golden-frame test vector), schema hash, bundle, FMS state-only default, and `BACKFILL_ROLLING` — so CalibrationConfigurator and MatchRecorder cannot tell a Java robot from a C++ one.

**Call styles, same rule as C++:** `BananaSimRecorderCTRE.add...()` / `BananaSimRecorderREV.add...()` are static adapter methods — hand them the motor controller and they register the mechanism for you (recorder is the first argument). `m_recorder.add...()` / `m_recorder.set...()` are methods on the recorder itself: battery, Limelight, pose source, test label/active set, plus the manual-getter fallback. If it's driven by a TalonFX or Spark, use the adapter; everything else is a recorder method. Adapters stream **raw motor rotations** (`unitKind: "motorRotations"`); the desktop converts from the sidecar, so there are no gearing/drum numbers in robot code — and the same encoder caveats apply: do not set Phoenix `SensorToMechanismRatio` (or set it to 1), leave REV conversion factors at 1, and CTRE swerve reads rotor signals with closed-loop `cmdDemand` streaming NaN.

```java
// Robot.java
import frc.robot.calibration.BananaSimRecorder;
import frc.robot.calibration.BananaSimRecorderCTRE;
import frc.robot.calibration.BananaSimRecorderREV;

private final BananaSimRecorder m_recorder = new BananaSimRecorder("Banana2027");

public Robot() {
  m_recorder.addBattery();
  // CTRE SwerveDrivetrain (incl. generated TunerSwerveDrivetrain): one line.
  // Module order = constructor order, streamed FL/FR/BL/BR — must match sidecar.
  BananaSimRecorderCTRE.addSwerve(m_recorder, "Swerve", m_drivetrain);
  BananaSimRecorderCTRE.addElevator(m_recorder, "Elevator", m_elevatorLead,
      new BananaSimRecorderCTRE.FollowerMotor(m_elevatorFollow));
  // true = right motor is mirrored/inverted vs left (opposed follower)
  BananaSimRecorderCTRE.addArm(m_recorder, "IntakePivot", m_leftPivot,
      new BananaSimRecorderCTRE.FollowerMotor(m_rightPivot, true));
  BananaSimRecorderREV.addRoller(m_recorder, "Intake", m_intakeSpark);
  m_recorder.setPoseSource(() -> m_drivetrain.getState().Pose);
  m_recorder.addLimelight("limelight-front");
  m_recorder.start();
}

@Override public void robotPeriodic() {
  CommandScheduler.getInstance().run();
  m_recorder.update();
}

@Override public void testInit() {
  m_recorder.setTestLabel("elevator_quasistatic_up");
  m_recorder.setActive("Elevator");
  m_t0 = Timer.getFPGATimestamp();
}

@Override public void testPeriodic() {  // your test, your safety/soft limits
  double t = Timer.getFPGATimestamp() - m_t0;
  m_elevatorLead.setVoltage(Math.min(0.5 * t, 6.0));
}
```

Motors private inside subsystems work the same way as C++: each subsystem registers its own mechanisms where it can see its private motors, and `Robot` calls one registration method per subsystem before `start()`:

```java
// IntakeSubsystem.java
public void registerRecorder(BananaSimRecorder recorder) {
  BananaSimRecorderCTRE.addArm(recorder, "IntakePivot", m_leftPivot,
      new BananaSimRecorderCTRE.FollowerMotor(m_rightPivot, true)); // right mirrored
  BananaSimRecorderCTRE.addRoller(recorder, "FrontIntake", m_frontIntakeMotor);
}
```

Java API parity notes (everything else mirrors the C++ tables above, camelCase):

| C++ | Java |
| :--- | :--- |
| `bs::ctre::AddElevator/AddArm/AddFlywheel/AddRoller(rec, name, talon[, followers][, options])` | `BananaSimRecorderCTRE.addElevator/addArm/addFlywheel/addRoller(rec, name, talon[, followers...])`, options via `new BananaSimRecorderCTRE.MotorOptions().withInvertPosition(true)` as the argument before followers |
| `bs::ctre::AddDifferential/AddCoupling(rec, name, a, b, ...)` | `BananaSimRecorderCTRE.addDifferential/addCoupling(rec, name, a, b)` or with `(optionsA, optionsB, followersA, followersB)` arrays |
| Same set under `bs::rev::` (except swerve) | Same set under `BananaSimRecorderREV.`; SparkMax and SparkFlex both work |
| `AddSwerve/AddElevator/...(name, fn[, units])` manual getters | `addSwerve/addElevator/...(name, () -> sample)` returning `BananaSimRecorder.SwerveSample` / `MechSample` / `MechSample[]` (differential/coupling); pass `BananaSimRecorder.SampleUnits.MOTOR_ROTATIONS` as the last argument if your getter returns raw motor rotations instead of mechanism SI |
| `AddIMU(name, fn)` | `addImu(name, () -> sample)` returning `BananaSimRecorder.ImuSample` (gyro rates rad/s, accel m/s^2, yaw rad) |
| `SetPoseSource(fn)` Pose2d/Pose3d overloads | `setPoseSource(() -> pose2d)` / `setPoseSource3d(() -> pose3d)` |
| `EnableHighRate(period)` | `enableHighRate(periodSeconds)` (double seconds, same 200 Hz clamp and getter thread-safety contract) |
| `Start()` / `Update()` / `SetTestLabel` / `SetActive({...})` / `MarkEvent` / `SetBufferSeconds` / `SetStreamOnFms` / `SetSoftLimits` / `AddBattery` / `AddLimelight` | `start()` / `update()` / `setTestLabel` / `setActive("A", "B")` / `markEvent` / `setBufferSeconds` / `setStreamOnFms` / `setSoftLimits` / `addBattery` / `addLimelight` |

Manual-getter servo example (no adapter, no feedback — commanded angle only, volts/current stay NaN, cannot be fitted):

```java
public void registerRecorder(BananaSimRecorder recorder) {
  recorder.addArm("Hood", () -> {
    double angleRad = Math.toRadians(m_hoodServo.getAngle());
    BananaSimRecorder.MechSample sample = new BananaSimRecorder.MechSample();
    sample.command = new BananaSimRecorder.MotorCommand(
        BananaSimRecorder.ControlMode.POSITION_VOLTAGE, angleRad);
    sample.position = angleRad; // commanded angle; volts/current stay NaN
    return sample;
  });
}
```

Two motors on one mechanism follow the identical leader+follower rules as C++: register once under the sidecar name, position/velocity/volts/command from the leader, stator+supply currents summed (opposed follower's signed stator flipped first), never average opposed encoders, and list both controllers in the sidecar mechanism.

## Safety ownership — read this first

- **The recorder never commands motors.** It only samples the getters you register. It cannot stop anything.
- **All desktop-enforced safety from the old agent is gone:** no preflight, no heartbeat watchdog, no FMS lockout of your test code, no argument bounds, no position-limit auto-stop. Your `TestPeriodic()` code owns soft limits and stop conditions, exactly like teleop code does.
- `SetSoftLimits()` only **flags** breaches in the recording and UI. It never enforces them.
- Nothing in the `/BananaSim` protocol can command motors. The only desktop-to-robot topic is `Request` (back-fill / bundle download / ack), honored only for the most recent recording, rate-limited, and ignored while FMS-enabled. Worst case for a bogus request is bounded bandwidth.

## Example — adapters first (the normal way)

Register each mechanism with the vendor adapter for its controllers. Adapters stream **raw motor rotations**; CalibrationConfigurator converts to mechanism units on the desktop from the sidecar, so there are no gearing/drum numbers anywhere in robot code.

**Why two call styles?** `bs::ctre::Add...()` / `bs::rev::Add...()` are free functions in the optional vendor adapter headers — they know how to read a TalonFX or SparkMax/Flex, so you hand them the motor controller and they register the mechanism for you (that's why the recorder is their first argument). `m_recorder.Add...()` / `m_recorder.Set...()` are methods on the recorder itself, from the core header: things that aren't a vendor motor — battery, Limelight, pose source, test label/active set — plus the manual-getter fallback for mechanisms no adapter covers. Rule of thumb: if it's driven by a TalonFX or Spark, use the adapter; everything else is a recorder method.

```cpp
// Robot.h
#include "BananaSimRecorder.h"
#include "BananaSimRecorderCTRE.h"   // TalonFX mechanisms + CTRE swerve
#include "BananaSimRecorderREV.h"    // only if you have SparkMax/SparkFlex mechanisms
bs::BananaSimRecorder m_recorder{"Banana2027"};

// Robot.cpp — register every mechanism once, under its sidecar name, before Start()
Robot::Robot() {
  m_recorder.AddBattery();
  // CTRE SwerveDrivetrain (incl. generated TunerSwerveDrivetrain): one line,
  // no getter to write. Module order = order passed to the drivetrain
  // constructor, streamed FL/FR/BL/BR — must match the sidecar order.
  bs::ctre::AddSwerve(m_recorder, "Swerve", m_drivetrain);
  bs::ctre::AddElevator(m_recorder, "Elevator", m_elevatorLead, {&m_elevatorFollow});
  bs::ctre::AddArm(m_recorder, "IntakePivot", m_leftPivot, {{&m_rightPivot, true}});  // true = right motor is mirrored/inverted vs left (see "Two motors" below)
  bs::rev::AddRoller(m_recorder, "Intake", m_intakeSpark);
  m_recorder.SetPoseSource([this] { return m_drivetrain.GetState().Pose; });
  m_recorder.AddLimelight("limelight-front");
  m_recorder.Start();
}
void Robot::RobotPeriodic() { frc2::CommandScheduler::GetInstance().Run(); m_recorder.Update(); }

void Robot::TestInit() {
  m_recorder.SetTestLabel("elevator_quasistatic_up");
  m_recorder.SetActive({"Elevator"});
  m_t0 = frc::Timer::GetFPGATimestamp();
}
void Robot::TestPeriodic() {               // your test, your safety/soft limits
  auto t = (frc::Timer::GetFPGATimestamp() - m_t0).value();
  m_elevatorLead.SetVoltage(units::volt_t{std::min(0.5 * t, 6.0)});
}
```

## Motors private inside modules (the usual layout)

Most teams keep motor controllers as private members of a module/subsystem class, so `Robot` cannot pass them to the adapters directly — and it should not have to. Each module registers its own mechanisms, where it can see its private motors; `Robot` only calls one registration method per module before `Start()`. Nothing becomes public and no motor accessors are needed:

```cpp
// IntakeModule.h
#include "BananaSimRecorder.h"
#include "BananaSimRecorderCTRE.h"
class IntakeModule {
 public:
  void RegisterRecorder(bs::BananaSimRecorder& recorder) {
    // Leader is a reference, followers are pointers — dereference a
    // pointer-held leader, pass pointer-held followers as-is.
    bs::ctre::AddArm(recorder, "IntakePivot", *leftPivotMotor,
                     {{rightPivotMotor, true}});  // right mirrored vs left
    bs::ctre::AddRoller(recorder, "FrontIntake", *frontIntakeMotor);
    bs::ctre::AddRoller(recorder, "BackIntake", *backIntakeMotor);
  }
 private:
  ctre::phoenix6::hardware::TalonFX* leftPivotMotor;
  ctre::phoenix6::hardware::TalonFX* rightPivotMotor;
  // ...
};

// Robot.cpp
Robot::Robot() {
  m_recorder.AddBattery();
  bs::ctre::AddSwerve(m_recorder, "Swerve", m_drivetrain);
  intakeModule->RegisterRecorder(m_recorder);
  shooterModule->RegisterRecorder(m_recorder);
  m_recorder.Start();
}
```

Register each mechanism exactly once, under its sidecar name, from whichever class owns the motors. The recorder only keeps references/pointers to the controllers, so they must outlive it — module members do. (The simulator itself never sees your class layout; it identifies motors by CAN ID through HALSim. This is purely about who can name the motor object at registration time.)

Mechanism names must match your robot's sidecar mechanism names — the configurator checks them against the sidecar and flags mismatches (it never writes to the sidecar). Everything registered is always streamed; `SetActive({...})` (default: all) only marks what gets **fitted**, and the fitter is chosen from the mechanism's sidecar role. Call all registration once, before `Start()`; registering after `Start()` is rejected with a Driver Station warning, because the schema hash must stay stable.

## Registering mechanisms — vendor adapters

**What they are:** one-line registration helpers in [`BananaSimRecorderCTRE.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderCTRE.h) (CTRE TalonFX / Phoenix 6) and [`BananaSimRecorderREV.h`](../FRCBananaSim/Resources/RobotIntegration/BananaSimRecorderREV.h) (REV SparkMax/SparkFlex). Instead of you writing a getter lambda that reads the controller every loop, the adapter does it: applied volts, stator/supply current, encoder position/velocity, and the control mode + setpoint the controller is actually running. Values are snapshotted on the main thread in `Update()`; the sampled getter only copies that snapshot, so `EnableHighRate()` sampling never touches Phoenix/REVLib off the main thread (at high rate adapter channels update at main-loop rate and repeat between refreshes).

| Adapter call | Registers |
| :--- | :--- |
| `bs::ctre::AddSwerve(rec, name, drivetrain)` | A whole CTRE `SwerveDrivetrain` (incl. generated `TunerSwerveDrivetrain`): 4 modules' drive/steer TalonFXs, chassis speeds from `GetState().Speeds`, gyro yaw from the Pigeon 2. Module order = constructor order, streamed FL/FR/BL/BR — **must match the sidecar module order**. |
| `bs::ctre::AddElevator/AddArm/AddFlywheel/AddRoller(rec, name, talon[, followers][, options])` | One TalonFX mechanism (arm covers arm/hood/wrist/turret/four-bar; roller covers intake/roller; sidecar role picks the fitter). |
| `bs::ctre::AddDifferential(rec, name, talonA, talonB, ...)` | Differential (two motors, two axes). |
| `bs::ctre::AddCoupling(rec, name, talonA, talonB, ...)` | Coupled/coaxial mechanism — two shafts on one axis; register under the sidecar `couplings[]` name with both motors. |
| Same set under `bs::rev::` (except swerve) | SparkMax/SparkFlex mechanisms. REV reports no direct supply current, so `supplyA` streams NaN rather than an estimate; encoder RPM is converted to rotations/s. |

**Units — no gearing or drum numbers in robot code.** Adapters stream **raw motor rotations** (position in rotations, velocity in rotations/s, position/velocity setpoints likewise), tagged `unitKind: "motorRotations"` in the schema so every recording self-describes. CalibrationConfigurator converts to mechanism SI on the desktop using the sidecar — `gearRatio` for rotary mechanisms (differential/coupling axes use `gearRatios[0]/[1]` when set; swerve uses `steerGearRatio`/`driveGearRatio`), plus `drumRadius_m` (Sidecar Configurator → mechanism → Spool Radius) for elevators. Conversion is applied in the fit path and live plots and labeled with the factors used; if the sidecar mechanism is missing, `gearRatio` is not positive, or an elevator has no `drumRadius_m`, you get a clear error naming the field to set — never a silent assumption. The recording itself always stores what was streamed.

Two encoder caveats, both about not dividing by the gear ratio twice:

- **Mechanisms:** the Talon must report motor rotations, so do not set Phoenix `SensorToMechanismRatio` (or set it to 1) and leave REV encoder conversion factors at 1.
- **Swerve:** the CTRE swerve API sets `SensorToMechanismRatio` itself, so `AddSwerve` reads the rotor signals (`GetRotorPosition`/`GetRotorVelocity`, true motor rotations) instead of `GetPosition`/`GetVelocity`. The one casualty is `cmdDemand`: closed-loop position/velocity/MotionMagic setpoints on a swerve Talon are mechanism rotations and cannot be re-tagged as motor rotations without the ratio, so they stream NaN (`cmdMode` still streams; voltage/duty/current demands stream normally). `appliedVolts` — the primary replay input — is unaffected.

The only adapter options are robot-side wiring/zero knowledge the sidecar does not carry: `positionOffsetRot` (added to streamed position, in motor rotations) and `invertPosition` (flip position/velocity/setpoint sign), e.g. `bs::ctre::AddArm(m_recorder, "Wrist", m_wristTalon, {.invertPosition = true})`.

### Two motors on one mechanism (leader + follower)

Register the mechanism **once**, under its sidecar name, with the leader motor plus every follower — never register a follower as its own mechanism, and make sure the sidecar mechanism lists **both** controllers (that is how the desktop plant knows the motor count behind the summed current). What gets streamed:

- **Position, velocity, appliedVolts, command mode/setpoint: leader only.** Followers receive the same command, so the leader's applied volts are the mechanism's. Do **not** average the two encoders — on opposed motors (left/right pivot style) the signs cancel and you record ~0.
- **Stator and supply current: summed over leader + followers** — total mechanism draw. NaN samples are skipped; if every motor reports NaN the channel stays NaN, never a made-up zero.
- **Opposed follower** (mounted/inverted opposite the leader, the usual left/right pivot): mark it `opposed` so its signed stator current is flipped before summing instead of cancelling the leader's. Supply current is battery draw and is never flipped.

CTRE, intake-pivot style (left leader, right follower opposed):

```cpp
bs::ctre::AddArm(m_recorder, "IntakePivot", m_leftPivot, {{&m_rightPivot, true}});
// Same-direction follower: no opposed flag needed.
bs::ctre::AddElevator(m_recorder, "Elevator", m_elevatorLead, {&m_elevatorFollow});
// Three or more motors: list every follower.
bs::ctre::AddFlywheel(m_recorder, "Shooter", m_shooterLead, {&m_shooterFollow1, &m_shooterFollow2});
```

REV is identical under `bs::rev::` (`bs::rev::AddElevator(m_recorder, "Elevator", m_leadSpark, {&m_followSpark});` — note REV supply current is NaN per motor, so the summed supply stays NaN; stator sums normally). Differential/coupling axes take follower lists per axis as the last two arguments: `AddDifferential(rec, name, motorA, motorB, optionsA, optionsB, followersA, followersB)`.

On the desktop nothing extra is needed: the fit plant scales by the sidecar controller count, replay current limits scale to mechanism totals, and the fit warnings label the currents as summed leader+follower totals. If the sidecar lists only one controller for a two-motor mechanism, the plant will model one motor against two motors' summed current — fix the sidecar, not the registration.

## Manual getters — fallback for custom sensors, servos, other vendors

Skip the adapters when position comes from a custom/external sensor, the actuator is a servo or another vendor's controller, or you want to report a fused/estimated state the adapter cannot see. Then you write the getter yourself on the core recorder — it works completely without either adapter header. This is the fallback, not the main path: if a TalonFX or Spark drives it, use the adapter above and let the desktop convert.

| Call | Getter returns |
| :--- | :--- |
| `AddIMU(name, fn)` | `ImuSample`: gyro rates X/Y/Z (rad/s), accel X/Y/Z (m/s^2), yaw (rad) — IMU channels for sensor-noise calibration (stationary Allan fit). Leave unknown fields NaN. |
| `AddSwerve(name, fn[, units])` | `SwerveSample`: 4 modules (FL, FR, BL, BR) × steer/drive `MechSample`, robot-relative measured `ChassisSpeeds`, gyro yaw rad. |
| `AddElevator(name, fn[, units])` | `MechSample` for a linear mechanism. |
| `AddArm(name, fn[, units])` | `MechSample` for a rotary joint — arm/hood/wrist/turret/four-bar; sidecar role picks the fitter. |
| `AddFlywheel(name, fn[, units])` | `MechSample`, rotary (shooter wheel). |
| `AddRoller(name, fn[, units])` | `MechSample`, rotary — intake/roller mechanisms (sidecar role `intake` or `roller`). |
| `AddDifferential(name, fn[, units])` | `std::array<MechSample, 2>` (axes A and B) for a differential wrist/arm. |
| `AddCoupling(name, fn[, units])` | `std::array<MechSample, 2>` (axes A and B) for coupled/coaxial mechanisms — two shafts on one axis (sidecar `couplings[]` entry, roles `coupling`/`coaxial`). Register under the coupling's sidecar name with both motors. |

**Units for manual getters:** by default your getter reports mechanism SI (`SampleUnits::MechanismSI` — m/m/s linear, rad/rad/s rotary), because a hand-written getter may read an absolute encoder or fused pose that is not motor rotations at all. If your getter *does* return raw motor rotations, pass `SampleUnits::MotorRotations` as the last argument and the desktop converts from the sidecar exactly like an adapter — do not hand-convert with your own gearing numbers, that is the error-prone duplication the adapters exist to remove.

Leave anything unknown as NaN; it streams as "missing", never as a made-up zero. Record **both** `appliedVolts` (measured motor output voltage — the primary replay input; it already includes real battery sag, so replay drives it as-is without re-sagging) and `command` (mode + setpoint, for plots and command replay). `ControlMode` is `Disabled / DutyCycle / Voltage / TorqueCurrent / PositionVoltage / VelocityVoltage / MotionMagic / Other`. Two motors follow the same leader/follower rules as above: volts/position/velocity from the leader, currents summed (flip an opposed follower's signed stator current first), never average opposed encoders.

Servo example — a PWM servo (`frc::Servo`) has no adapter and no feedback: it cannot report applied volts, current, or measured position, only the angle you commanded. Register it with a manual getter reporting that commanded angle as position (mechanism radians, the manual-getter default) and leave the rest NaN — never invent volts/current for it. In the module that owns the servo:

```cpp
void RegisterRecorder(bs::BananaSimRecorder& recorder) {
  recorder.AddArm("Hood", [this] {
    const double angleRad = hoodServo.GetAngle() * std::numbers::pi / 180.0;
    return bs::MechSample{
        .command = {bs::ControlMode::PositionVoltage, angleRad},
        .position = angleRad};  // commanded angle; volts/current stay NaN
  });
}
```

Use the mechanism name/role from the sidecar (`Hood`, role `arm`); the desktop knows from the sidecar that it is a servo. Because there is no measured feedback, a servo recording shows commanded motion only — it cannot be fitted like a motor mechanism, and the fit gates will say so rather than fit invented data.

Manual swerve example — filling a `SwerveSample` from your own module motor arrays (only needed if you are *not* on the CTRE swerve API; CTRE teams use `bs::ctre::AddSwerve` above). Here `m_steerMotors`/`m_driveMotors` are your `std::array<ctre::phoenix6::hardware::TalonFX, 4>` in FL/FR/BL/BR order, `m_measuredSpeeds` your robot-relative `frc::ChassisSpeeds`, and `m_gyroYawRad` your gyro yaw; motor rotations are streamed and converted on the desktop:

```cpp
m_recorder.AddSwerve("Swerve", [this] {
  bs::SwerveSample sample;
  for (int i = 0; i < 4; ++i) {
    auto& steer = m_steerMotors[i];
    auto& drive = m_driveMotors[i];
    sample.modules[i].steer = {
        .appliedVolts = steer.GetMotorVoltage().GetValueAsDouble(),
        .position = steer.GetRotorPosition().GetValueAsDouble(),   // motor rotations
        .velocity = steer.GetRotorVelocity().GetValueAsDouble(),
        .statorCurrentA = steer.GetStatorCurrent().GetValueAsDouble(),
        .supplyCurrentA = steer.GetSupplyCurrent().GetValueAsDouble()};
    sample.modules[i].drive = {
        .appliedVolts = drive.GetMotorVoltage().GetValueAsDouble(),
        .position = drive.GetRotorPosition().GetValueAsDouble(),
        .velocity = drive.GetRotorVelocity().GetValueAsDouble(),
        .statorCurrentA = drive.GetStatorCurrent().GetValueAsDouble(),
        .supplyCurrentA = drive.GetSupplyCurrent().GetValueAsDouble()};
  }
  sample.measuredSpeeds = m_measuredSpeeds;
  sample.gyroYawRad = m_gyroYawRad;
  return sample;
}, bs::SampleUnits::MotorRotations);
```

Note the getters above call Phoenix APIs directly, so this lambda must stay on the main thread (default 50 Hz sampling) — do not combine it with `EnableHighRate()` unless you cache the values yourself, which is what the adapters do for you.

## Other registration calls

| Call | Meaning |
| :--- | :--- |
| `AddBattery(totalCurrentA = nullptr)` | Battery voltage from `RobotController`, plus an optional total-current getter (A). Without it, `totalCurrent` streams NaN. |
| `AddLimelight(ntTableName)` | Subscribes to that Limelight NT table for botpose/report channels. The recorder never writes to the table. |
| `SetPoseSource(fn)` | `fn` returns `frc::Pose2d` or `frc::Pose3d` (two overloads), e.g. `[this] { return m_drivetrain.GetState().Pose; }`. |
| `SetSoftLimits(name, minPos, maxPos)` | Flag-only position limits in mechanism SI. May be called before or after `Start()`. Ignored (with a warning) for motor-rotation mechanisms — the recorder does not know the gearing, so it cannot compare rotations against SI limits. |
| `AddMainThreadUpdateHook(fn)` | Runs at the top of every `Update()` on the main thread. The vendor adapters register their cache refresh here. |

## Lifecycle

| Call | Meaning |
| :--- | :--- |
| `Start(inst = GetDefault())` | Publishes the retained schema/state and starts streaming. Call once, after registration. |
| `Update()` | Call every `RobotPeriodic()`, in all modes. Samples (10 Hz while disabled, full rate while enabled), publishes frames, opens/finalizes recordings on Test-enable edges, services desktop requests, bumps the alive counter. |
| `EnableHighRate(period)` | Opt-in Notifier sampling, clamped to ≤200 Hz (period ≥5 ms); non-positive disables. See threading below. |
| `SetBufferSeconds(s)` | RAM ring buffer length (default 600 s; ~12 MB at 50 Hz for a typical robot, proportionally more at high rate). Resizing keeps the newest frames. |
| `SetStreamOnFms(on)` | Default `false`. See FMS below. |
| `SetTestLabel(label)` | Label for the next recording, or rename the running one. Default auto-names `test_001`, `test_002`, … per boot. Renameable again in the configurator. |
| `SetActive({names})` | Which mechanisms get fitted (default all). Unknown names are warned about and ignored. |
| `MarkEvent(text)` | Optional timeline marker on the running (or next) recording. |

One Test-mode enable = one recording: the rising edge opens it, disabling finalizes a SHA-256-verified bundle (schema + all frames) that the desktop downloads as a safety net after back-filling any live gaps. If a recording outlasts the ring buffer, the bundle is marked `truncated` with the seq range it actually contains.

### Threading

Default sampling runs your getters in `Update()` on the main thread at 50 Hz. `EnableHighRate()` runs them on a Notifier thread instead: **getters must then be thread-safe and non-blocking.** The CTRE/REV adapters satisfy this by main-thread caching; hand-written lambdas that touch robot state must be made thread-safe by you or stay at 50 Hz. Frames are still published in batches from `Update()`, and every frame timestamp is the FPGA **sample** time (when the getters ran), never publish/arrival time.

### FMS / event bandwidth

While FMS is connected the recorder publishes state only (schema + `State` at ~2 Hz, no frames) unless robot code explicitly calls `SetStreamOnFms(true)` — recording a match at an event requires that deliberate opt-in. Frames still enter the ring buffer either way. Backfill/bundle transfers never run while FMS-enabled, and all requests are ignored while FMS-enabled.

## Protocol `/BananaSim` v3

| Topic | Type | Dir | Content |
| :--- | :--- | :--- | :--- |
| `/BananaSim/ProtocolVersion` | string, retained | R→D | `"3.0.0"` |
| `/BananaSim/Schema` | string JSON, retained | R→D | `{robotName, bootId, schemaHash, frameLayoutVersion, channelCount, mechanisms:[{name, kind, channels:[{key, unit, unitKind, index}]}], poseSource:{type, channels}, limelights:[{name, table, channels}], channels:[flat index/key/unit/unitKind/mechanism]}` |
| `/BananaSim/Frames` | raw, `sendAll`, pollStorage 1024 | R→D | 1..N frames per message (N > 1 in high-rate mode) |
| `/BananaSim/State` | string JSON, retained, on change + ~2 Hz | R→D | `{aliveCounter, mode, enabled, fms:{connected,event,matchType,matchNum,alliance}, streamOnFms, highRate, recording:{state: IDLE/RECORDING/READY, id, label, active[], firstSeq, lastSeq, bundleAvailable, bundleAcked, events[]}, bufferFirstSeq, nextSeq, softLimitFlags[], softLimitLatched[]}` |
| `/BananaSim/Request` | string JSON, `sendAll` | D→R | `{reqId, type: "BACKFILL" with ranges:[{fromSeq,toSeq}] (or single fromSeq/toSeq) / "BACKFILL_ROLLING" with ranges (MatchRecorder short-gap recovery, newest 1000 seqs, max 400 frames/request, no recordingId) / "REQUEST_BUNDLE" / "BUNDLE_ACK" with optional sha256, recordingId}` |
| `/BananaSim/Backfill` | raw, `sendAll` | R→D | Frames, same encoding as `Frames` |
| `/BananaSim/Transfer/Meta`, `/Transfer/Chunk` | string retained / raw `sendAll` | R→D | Final bundle metadata (incl. SHA-256, frame counts, `truncated`) + 16 KiB chunks |

Frame encoding (little-endian, 28-byte header + f32 values): `u16 magic 0xBA5E | u8 layoutVer (=1) | u8 flags (enabled, test, auto, teleop, fms, highRate) | u32 schemaHash | u32 seq (wraps; compare within a recording) | u32 recordingId (0 = not in a Test recording; high 16 bits from the random per-`Start()` boot id, low 16 a per-boot counter) | f64 fpgaTimeS (sample time) | f32 matchTimeS (NaN when no match) | f32 values[channelCount] (NaN = missing; order defined by Schema)`. Every `MechSample` expands to 7 channels: `appliedV, cmdMode, cmdDemand, pos, vel, statorA, supplyA`. `pos`/`vel`/`cmdDemand` carry a per-channel `unitKind`: `"mechanismSI"` (hand-written getters; m or rad at the mechanism output) or `"motorRotations"` (vendor adapters; raw motor rotations and rotations/s, converted to SI on the desktop from the sidecar before fitting/plotting). Channel order is mechanisms in registration order, then pose, then Limelights; the schema's per-channel `index` is authoritative.

Bundle payload: `"BSB1" | u32 schemaJsonLen | schema JSON | u32 metaJsonLen | meta JSON | concatenated encoded frames`. Each chunk message is the established 16-byte chunk frame `u32 bundleSeq (= recordingId) | u32 chunkIndex | u32 numChunks | u32 payloadBytes | payload (≤16384 B)`, and `Transfer/Meta` carries the SHA-256 of the whole payload.

Request rules: only the most recent recording is honored (a live `RECORDING` or the finalized `READY` one); backfill is capped at 2000 frames per request and one honored backfill per 100 ms, bundle resends one per second; requests are ignored while FMS-enabled. `BACKFILL_ROLLING` is the one exception to the recording rule: it serves only the newest 1000 seqs of the ring, at most 400 frames per request, rate-limited the same way, and is still ignored while FMS-enabled. A `BUNDLE_ACK` whose `sha256` does not match the sent bundle does not ack it.

Limelight channels per registered table: `tv, tx, ty, ta, tid, cl, tl`, `botpose.x/y/z/roll/pitch/yaw/latencyMs/tagCount/tagSpan/avgTagDist/avgTagArea` (from `botpose_wpiblue`, falling back to `botpose`; rotation in degrees as Limelight reports it), and MT1 `stddev.x/y/z/roll/pitch/yaw`. With no target (`tv < 0.5`) everything except `tv/cl/tl` streams NaN, never stale zeros. Botpose capture time is frame sample time minus `botpose.latencyMs`.

## Versions

WPILib / Phoenix 6 / REVLib **2026 only**; for C++ anything older is a compile error from `BananaSimRecorderVersion.h`. The 2027 alphas are Phase 1.5: the version switches, source markers, and tracker ([2027AlphaCompatibility.md](2027AlphaCompatibility.md)) land now so the seams exist, but no alpha API is chased until P1 works on a real robot.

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
  - *(Headless no-GL note: `FRCBananaSimHeadless` has no OpenGL context; vision is disabled by default unless `--allow-analytical-vision-headless` is passed.)*
- **Latency Ring Buffer & Pipeline FPS Caps:** Each frame is stamped at physics shutter capture time and queued through a timestamped `LatencyRingBuffer` modeling `cl` (PBO readback + capture delay), `tl` (pipeline compute + `extraPipelineDelayMs` + SystemCore load penalty + deterministic jitter), `frameDropPct`, and hardware pipeline FPS caps (`effectiveFps = min(sensorFps, pipelineFps)`). Both `cl`/`tl` and `botpose[6]` (`t2d[2]`) reflect the actual simulated shutter-to-publish delay.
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

## Limelight calibration data

Register each camera with `AddLimelight("limelight-front")` (Java: `addLimelight("limelight-front")`): its presence in the schema is what enables the configurator's Vision pages, and its botpose/report channels stream with every frame for camera calibration. (The old `limelight_report` test went away with `RobotCalibration` in both languages.)
