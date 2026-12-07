# FRC Simulation — Block 7 Implementation Plan (Revision 1: Guided Characterization & Calibrator)
**Make “run a few guided tests on the real robot → replay the logs → fit the physics” actually true: scrub moment, parameter registry, log bundles, headless replay, staged fitting, and validation**  
**Dates:** December 8 – December 14, 2026 (7 Days)  
**Target Engine:** `FRCBananaSim` (C++20 / Jolt Physics / 1 kHz plant / `ParameterStore` layered overlay / Phoenix 6 C++ module-action registry)  
**Status:** DRAFT FOR REVIEW (written 2026-12-07). Nothing in this plan is implemented yet unless explicitly marked as existing. Current architecture is in `../Architecture Baseline 2026-12-06.md`.

---

## 1. Executive Summary & Design Philosophy

Block 7 turns BananaSim from “physics with plausible constants” into “physics fitted to a specific robot.”

The user experience should feel like Pedro Pathing’s tuners: BananaSim walks the user through a short procedure, tells them what the robot is about to do, runs or requests each motion, checks that the data is usable, and generates a configuration at the end. The difference is that BananaSim is not fitting odometry constants. It is fitting dynamics: inertia, friction, scrub, motor/electrical behavior, chassis response, mechanism loads, and eventually game-piece/contact parameters.

The motivating example is swerve-pod overshoot. In the 2026-12-07 log, a module reached about **1,213°/s** during an abrupt translation-plus-rotation command reversal. Analysis attributed most of that to Phoenix steering control amplified by Phoenix simulation’s 20 ms voltage-output hold, but it also exposed a plant-model gap: the steer plant has no tire-scrub / contact-patch yaw-moment torque from normal load.

Simply increasing inertia or viscous damping until that log looks better would be duct tape. The correct Block 7 sequence is:

1. Add the missing scrub-moment physics to the plant.
2. Run designed real-robot tests that isolate inertia, bearing friction, and scrub.
3. Fit those parameters by replaying the real log through BananaSim.
4. Validate on a separate motion that was not used for fitting.
5. Report confidence and residual error instead of pretending every fitted number is exact.

### The Core Philosophy:
> **"Calibration measures missing physics. It must not hide missing physics."**

1. **Physics structure first, parameters second.** If a torque, force, or energy path does not exist in the model, Block 7 adds the model before fitting its coefficients.
2. **Designed excitation beats ordinary driving logs.** A match or teleop log is useful validation data, but closed-loop driving usually cannot uniquely separate inertia, friction, efficiency, current limiting, battery sag, and PID behavior.
3. **Fit in stages.** Isolate one subsystem at a time before fitting coupled chassis/mechanism behavior. Do not throw every parameter into one giant optimizer and accept whatever it finds.
4. **Priors and bounds are mandatory.** CAD, manufacturer data, gear ratios, measured mass, and known geometry constrain the fit. The optimizer may refine plausible values; it may not invent impossible ones.
5. **Confidence is part of the output.** Every fitted parameter carries provenance, uncertainty, data source, and validation error. Weakly identifiable parameters stay at their prior and are labeled as such.
6. **Never silently overwrite the sidecar.** Calibration writes a separate overlay that the user can inspect, accept, reject, version, and roll back.
7. **Do not calibrate around simulator artifacts.** In particular, do not fit plant parameters to compensate for Phoenix simulation’s 20 ms output hold or any other known robot-code/simulator limitation.
8. **Safety is a state machine, not a warning label.** Characterization commands have explicit preconditions, limits, timeouts, deadman/abort behavior, and fail-closed data checks.

---

## 2. Root-Cause Findings (Evidence from the Repo)

| # | Finding | Evidence | Effect |
|---|---|---|---|
| **F1** | Steer housing inertia is tiny compared with reflected rotor inertia. | `SwerveParams.cpp:81`: `steerHousingInertia = 0.00036`. Reflected Kraken X44 rotor inertia brings total effective azimuth inertia to about **0.01466 kg·m²**. | Housing inertia is only about 2.5% of total. It would need to be wildly wrong to explain pod overshoot by itself. |
| **F2** | Steer friction is only generic Coulomb + viscous terms. | `SwerveParams.cpp:82-83`: Coulomb **0.08 N·m**, viscous **0.002 N·m·s/rad**. | There is no load-dependent tire scrub resistance in the azimuth equation. |
| **F3** | `StepSteer` receives no normal-force/contact-patch scrub torque. | `SwerveModuleModel.h:67`, `SwerveModuleModel.cpp:53`: steer step takes motor command, bus voltage, and timestep; scrub moment is not an input. | Calibration would otherwise inflate inertia/damping to imitate a missing torque. |
| **F4** | Layered parameter merging exists, but calibration does not. | `Core/Parameters/ParameterStore.h:48-51`: overlay order is defaults → measured → calibrated. No calibrated overlay schema/loader path is wired into robot assembly. | Fitted values would have nowhere auditable to live. |
| **F5** | Drivetrain CSV logging exists, but a log bundle does not. | `Telemetry/DrivetrainLogger.h:64-133`: ring buffer + CSV export. No procedure metadata, config hashes, surface/tire/battery identity, or data-quality gate. | A bare CSV cannot prove which robot/config/surface produced it or detect dropped samples. |
| **F6** | Materials are loaded, but material/contact calibration is not connected to characterization. | `Playground/RobotSession.h:71,176-185`: `materialsPath` resolution exists. No procedure/fitter updates material pairs with provenance/confidence. | Ball/roller/tire contact constants remain hand-authored. |
| **F7** | BananaSim must not bypass robot-code safety logic. | Robot code is module-based: each mechanism module owns its motors and coordinated logic, e.g. shooter distance → hood angle + flywheel speed. Generic raw-motor runner would skip interlocks, clamps, sequencing, and coupled-mechanism coordination. | Block 7 calls registered module actions/functions; BananaSim never owns real motors directly. |
| **F8** | Ordinary closed-loop logs are not identifiable enough. | 2026-12-07 overshoot log mixes Phoenix PID, 20 ms Phoenix sim output hold, current limiting, battery sag, chassis motion, and plant response. | Fitting that log directly would bake controller/simulator artifacts into plant parameters. |

---

## 3. Architecture of the Fix

```mermaid
flowchart TD
    subgraph Config["Robot Configuration (load time)"]
        Man["manifest.json<br/>CAD links, mass, geometry"]
        Side["sidecar.json<br/>devices, gearing, mechanisms, priors"]
        Mat["materials.json<br/>material pairs"]
        Cal["calibrated.json<br/>fitted overlay + provenance + confidence"]
    end

    subgraph Wizard["Characterization Wizard (desktop)"]
        Pre["Preflight<br/>identity, manual measurements, safety envelope"]
        Proc["Procedure runner UI<br/>stage instructions, arm/abort, data quality"]
        Review["Fit review<br/>traces, parameter diffs, validation"]
    end

    subgraph Robot["Real Robot"]
        Runner["Module action supervisor<br/>ownership, watchdog, telemetry"]
        HW["Motors / encoders / gyro<br/>Phoenix 6 first"]
        Runner --> HW
    end

    Bundle["Log bundle<br/>telemetry + metadata + config hashes"]
    Import["Importer / validator<br/>units, timestamps, dropouts, identity"]
    Replay["Headless replay<br/>same plant, no renderer/transport"]
    Fit["Staged fitter<br/>priors, bounds, robust loss, identifiability"]

    Man --> Pre
    Side --> Pre
    Pre --> Proc
    Proc --> Runner
    HW --> Bundle
    Bundle --> Import
    Import --> Replay
    Replay --> Fit
    Fit --> Replay
    Fit --> Review
    Review --> Cal
    Man --> Sim["BananaSim runtime"]
    Side --> Sim
    Mat --> Sim
    Cal --> Sim
```

### 3.1 Parameter registry: one authority for calibratable values
Create one registry for every calibratable parameter. Each entry declares stable key, SI unit, valid range, prior value/uncertainty, prior source, scope, fit eligibility, identifying procedures, confounded parameters, and required model version.

Example keys:

```text
swerve.steer.effectiveInertia_kgm2
swerve.steer.bearingCoulomb_Nm
swerve.steer.bearingViscous_NmsPerRad
swerve.steer.scrubEffectiveRadius_m
swerve.drive.rollingResistance
electrical.batteryInternalResistance_ohm
chassis.yawInertiaCorrection
mechanism.<name>.inertia_kgm2
material.<pair>.muKinetic
```

No subsystem invents its own calibration keys. The registry is the contract between wizard, fitter, configurator, and runtime.

### 3.2 Calibrated overlay: separate, versioned, reversible
Calibration writes `calibrated.json`, never `sidecar.json`.

Runtime loading order:

```text
built-in defaults → materials/CAD/sidecar measured values → calibrated.json overlay
```

The overlay stores schema/model versions, robot identity, manifest/sidecar/material hashes, procedure/log IDs, surface/tire/battery metadata, parameter prior/fitted value/uncertainty/status, fit metrics, validation metrics, and warnings.

If relevant identity changes — sidecar/manifest hash, tire type, gearing, module geometry, mechanism configuration — affected parameters are marked stale instead of silently applying to a different robot.

### 3.3 Robot-side module actions: call safe robot code, never raw motors
Block 7 procedures **do actually power motors**, but BananaSim does not command motors directly and does not bypass module safety logic.

Best structure: **registered module characterization actions**.

Robot code registers named, typed actions owned by each module. GUI discovers action descriptors, previews expected motion, sends only action ID + bounded arguments + arm/abort intent. Robot-side supervisor validates request, then module executes its own function/state machine and remains sole owner of its motors.

Examples:

```text
drivetrain.move(x, z, rotation, duration)
drivetrain.characterize_steer(module, voltage, duration)   // inside drivetrain module
shooter.prepare_at_distance(distance_m)                    // reuses ShootAtDistance math/clamps, feeder inhibited
shooter.move_hood(angle_deg)
intake.set_state(state)
wrist_claw.move_to(pose)                                   // coupled mechanisms stay one module action
```

Registration is compile-time in robot code, not reflection or desktop code injection:

```cpp
registry.AddAction({
    .id = "shooter.prepare_at_distance",
    .owner = "shooter",
    .args = {{"distance_m", "m", 0.5, 8.0}},
    .canRun = [this](Args a) { return CanPrepareAtDistance(a); },
    .start = [this](Args a) { PrepareAtDistance(a); },
    .update = [this] { Update(); },
    .isDone = [this] { return IsReady() || TimedOut(); },
    .stop = [this] { Stop(); },
    .telemetry = [this] { return GetCharacterizationTelemetry(); }
});
```

Action descriptor published to GUI includes owner module, typed arguments with units/ranges, required setup, hazards, expected motion envelope, preconditions, timeout, completion criteria, telemetry channels, and safe-stop behavior. GUI cannot invent an action or argument outside descriptor.

Discovery and signatures work by explicit registration, not magic scanning:

1. **Sidecar tells BananaSim physical structure:** modules/mechanisms, devices, gearing, geometry, and stable module IDs such as `drivetrain`, `shooter`, `intake`, `wrist_claw`.
2. **Robot code tells BananaSim callable actions:** each module registers only functions it is willing to expose for characterization, with action ID, owner module ID, argument schema, lifecycle callbacks, preconditions, limits, telemetry, and stop behavior.
3. **Robot publishes registry at startup:** characterization mode publishes action descriptors as versioned JSON over NetworkTables, plus registry hash. GUI reads descriptors and builds procedure forms from them.
4. **Signature is schema data, not a C++ string:** each argument declares name, type, unit, min/max, default, step, and enum values where applicable. Example: `distance_m: double, unit=m, range=[0.5, 8.0]`.
5. **GUI sends intent only:** request contains action ID, argument values, request ID, and descriptor/registry hash. Robot supervisor rejects unknown action, stale hash, missing/extra argument, wrong type, out-of-range value, failed precondition, or ownership conflict.
6. **Robot lambda makes real C++ call:** registered callback converts validated schema arguments into actual module function call, preserving compile-time type safety inside robot code.

Offline preview may import exported registry snapshot from robot build, but live run requires robot-published registry hash to match. A header scanner/code generator may suggest registration stubs for review, but it must never auto-expose every public function: units, state requirements, side effects, and safety intent are not reliably inferable from a C++ signature alone.

Safety layers, in order:

1. **Module logic:** existing clamps, interlocks, sequencing, coupled-mechanism coordination, soft limits, and state checks run exactly as in normal robot code.
2. **Action envelope:** registered argument ranges, duration, velocity/current/travel limits, required starting state, and completion/timeout criteria.
3. **Characterization supervisor:** ownership lease per module, no conflicting module commands, DS/deadman state, heartbeat watchdog, sensor-health checks, abort → module `Stop()`/safe state.
4. **Hardware protection:** motor-controller current limits, soft/hard limits, limit switches, thermal/fault handling.
5. **Human controls:** preview, explicit arm per stage, clear-area/setup confirmation, immediate abort, physical e-stop/DS disable.

Characterization-specific excitation still lives **inside owning module**. Example: steer inertia test is `drivetrain.characterize_steer(...)`, implemented by drivetrain module with one module at a time, drive neutral/brake state declared, bounded voltage/angle/time, and module stop behavior. It is not a generic BananaSim raw-motor mode. If module has not registered a safe action for a test, GUI refuses that test instead of falling back to raw motor control.

High-level actions are preferred for validation and coupled mechanisms. Where high-level function would hide needed excitation — e.g. `ShootAtDistance(distance)` calculates hood/flywheel internally — module registers characterization variant that reuses same calculation/clamps/interlocks but exposes internal targets in telemetry and inhibits hazardous side effects such as feeding a game piece unless explicitly armed.

First target remains **Phoenix 6 C++** because Comp 2 robot code is C++/Phoenix 6 and module-based. Java/REV support later uses same action-descriptor protocol. No robot-specific CAN IDs, names, or safety logic are hard-coded in BananaSim.

### 3.4 Log bundle: telemetry plus identity
A log bundle contains procedure/version, stage/trial IDs, monotonic timestamps, sample rates, commands, controller target/error where available, position/velocity, motor voltage, stator/supply current, temperature, fault/limit flags, battery voltage, gyro state, DS state, abort reason, config hashes, tire/surface/battery metadata, manual measurements, and data-quality summary.

Importer fails closed on unknown units, non-monotonic time, missing required signals, identity mismatch, or excessive dropouts. Imperfect logs may be validation-only, clearly labeled.

### 3.5 Headless replay and staged fitter
The calibrator replays recorded commands through the same plant code used by BananaSim, without renderer, HALSim transport, or wall-clock dependence.

Requirements:

- Deterministic fixed-step replay at plant rate.
- Subsystem-isolated replay and full-robot replay.
- Parameter vector supplied through registry/overlay, not ad-hoc globals.
- Robust residuals on position, velocity, current, chassis motion, and mechanism state.
- Priors and bounds in the objective.
- Staged fitting: subsystem first, coupled parameters later, joint refinement only for identifiable groups.
- Sensitivity/identifiability analysis before accepting a parameter.
- Holdout validation on trials not used for fitting.

Levenberg-Marquardt is appropriate for smooth staged fits. A derivative-free fallback may be needed for contact-heavy/discontinuous residuals. Optimizer choice is secondary; identifiability, priors, and validation are the product.

### 3.6 Calibration Configurator GUI: see motions, edit values, run preview
Block 7 includes a **Calibration Configurator** GUI in the same spirit as the Sidecar Configurator: visual robot view, structured parameter panels, live validation, and save/export without hand-editing JSON.

Required views:

- **Robot/motion viewport:** 3D robot or top-down module/mechanism view showing expected procedure motion before arming, live telemetry during a real run, and replay after import.
- **Real-versus-sim playback:** timeline scrub/play/pause with real robot state, simulated ghost state, module angles, chassis pose, mechanism positions, and residual highlighting.
- **Trace plots:** command, target/error, position, velocity, motor voltage, stator/supply current, battery voltage, yaw, and residuals, synchronized to viewport timeline.
- **Parameter editor:** grouped table/panels for steer, drive, electrical, chassis, mechanisms, and materials. Each row shows prior, fitted, manual-edit, unit, bounds, confidence/status, source procedure, and stale warning.
- **Live preview:** editing a value immediately reruns headless replay/preview motion with draft overlay so user can see effect before accepting. Preview can run fit trials, holdout validation, or a selected sim motion.
- **Compare modes:** prior vs fitted vs manual draft, with per-parameter accept/reject/reset and whole-overlay rollback.
- **Procedure panel:** stage checklist, setup instructions, expected motion envelope, arm/abort controls, live limits, data-quality result, and retry reason.

Editing values in GUI edits only draft `calibrated.json` overlay. It does not edit `sidecar.json`. Out-of-bounds, wrong-unit, stale-identity, or unidentifiable manual edits are flagged before save.

---

## 4. Design Decisions

### 4.1 Steer scrub moment comes before steer calibration
Add contact-patch scrub/aligning moment to the swerve plant before fitting steer parameters.

The model accounts for normal force, tire/carpet friction, effective contact-patch radius or torsional friction coefficient, static versus kinetic behavior, steer angular velocity relative to ground, wheel rolling velocity, chassis motion at the patch, drive-wheel held/free state, and reaction/energy consistency.

First model may be simple but structurally correct:

```text
tau_scrub = -sign(omega_steer_relative) *
            min(mu_scrub * normalForce * effectivePatchRadius,
                available static scrub torque)
```

with smooth transition near zero velocity and rolling-state modification only if data supports it. The fitted parameter must represent scrub, not generic damping.

### 4.2 Designed excitation, not match-log mining
Procedures isolate one question at a time:

| Stage | Setup | Motion | Fits |
|---|---|---|---|
| **0. Preflight** | Robot identified, area clear | No motion | Identity, manual measurements, safety envelope |
| **1. Steer off ground** | Wheels off ground | Voltage steps, coast-down, optional chirp/PRBS | Azimuth inertia, bearing Coulomb/viscous friction |
| **2. Steer on carpet** | Robot stationary on carpet | Reduced steps/coast-downs, breakaway ramps, multiple headings | Scrub radius/coefficient, static/kinetic ratio |
| **3. Drive/electrical** | Off ground, then measured straight run | Registered drivetrain drive/coast actions, acceleration/coast, sag trials | Drive inertia/friction, rolling resistance, battery resistance, wheel-radius correction |
| **4. Chassis** | Clear carpet area | Straight, pure rotation, arcs, moderate combined motion | Yaw inertia correction, CG correction, tire friction corrections |
| **5. Mechanisms** | Isolated, travel-limited | Registered module actions for joint/flywheel/roller excitation and coast-downs | Mechanism inertia, friction, gravity/spring terms |
| **6. Materials/game piece** | Controlled trials | Drops/rolls/slides, ingestion/ejection repeats | Material friction, restitution, compliance |
| **7. Validation** | Holdout motions | Closed-loop steps, combined translation/rotation, reversal, mechanism load | Prediction error only; no fitting |

Stage 1 parameters are held fixed or tightly prior-constrained during Stage 2. Otherwise inertia, friction, and scrub trade against each other and the result is meaningless.

### 4.3 Current logging is mandatory for dynamics fits
Voltage-only data confounds motor torque, battery sag, efficiency, current limiting, and friction. Dynamics procedures log motor voltage, stator current, supply current, battery voltage, position, velocity, command, and timestamps. Closed-loop validation also logs target/error where available.

### 4.4 Unidentifiable parameters stay at prior
Examples that must be named in the report:

- Friction versus gearbox efficiency.
- Tire friction coefficient versus normal load.
- CG height versus load-transfer/tire parameters.
- Motor torque-constant correction versus current-sensor scale.
- Scrub coefficient versus effective patch radius, unless only their product is modeled.

Where only a combined effect is identifiable, calibrate the combined parameter and label it honestly.

### 4.5 Wizard + Calibration Configurator UX: Pedro-style, but dynamics-aware
Flow: select robot → choose goal → preflight → preview expected motion → stage instructions → arm/run real motors → data-quality pass/retry → fit → review real-versus-sim playback/traces/diffs/confidence → edit draft values with live preview → accept/export/rollback.

The GUI explains what each test measures and why. It does not present one “accuracy score” that hides weak parameters or failed validation. Manual value editing is allowed, but manual values are labeled manual, checked against bounds, and must pass the same preview/validation display before acceptance.

### 4.6 Safety is enforced on the robot
Mandatory controls: explicit arming per stage, deadman/DS-enable as appropriate, immediate abort, per-procedure voltage/current/velocity/travel/rotation/duration/temperature limits, supervisor watchdog, fail-closed disconnect/malformed-config/wrong-direction behavior, low-energy trials first, clear-area and wheels-off-ground confirmations, mechanism travel limits, battery/thermal abort thresholds, and logged abort reasons.

Desktop wizard is supervisory. Module logic plus robot-side supervisor enforce limits locally even if desktop/network/dashboard fails. No raw-motor fallback exists in v1.

---

## 5. Schema: `calibrated.json` Overlay

Existing `manifest.json`, `sidecar.json`, and `materials.json` remain inputs. Block 7 adds one output overlay.

```json
{
  "schemaVersion": 1,
  "plantModelVersion": "banana-plant-2026-12-07",
  "robot": {
    "name": "Robot Comp 2",
    "manifestHash": "...",
    "sidecarHash": "...",
    "materialsHash": "..."
  },
  "createdUtc": "2026-12-14T00:00:00Z",
  "surface": "carpet",
  "tire": "example-tire",
  "procedures": [
    { "id": "steer-off-ground", "version": 1, "logBundle": "..." },
    { "id": "steer-on-carpet", "version": 1, "logBundle": "..." }
  ],
  "parameters": [
    {
      "key": "swerve.steer.scrubEffectiveRadius_m",
      "unit": "m",
      "prior": 0.012,
      "value": 0.017,
      "uncertainty": 0.003,
      "status": "fitted",
      "sourceProcedure": "steer-on-carpet"
    }
  ],
  "validation": {
    "holdoutSteerPositionRms_deg": 0.8,
    "holdoutSteerVelocityRms_degPerSec": 35.0,
    "accepted": true
  },
  "warnings": []
}
```

Parameter status is one of `fitted`, `prior_retained`, `manual`, `rejected`, or `stale`. Unknown keys, wrong units, out-of-bounds values, and model-version mismatch fail closed.

---

## 6. Phases & Deliverables

| Phase | Days | Focus | Deliverables |
|---|---|---|---|
| **P0** | 1.0 | Scrub physics + registry foundation | Contact-patch scrub moment in steer plant; parameter registry; `calibrated.json` schema; overlay loading through `ParameterStore`; stale detection; synthetic recovery tests. |
| **P1** | 1.5 | Offline replay/fitter | Log-bundle schema/importer; headless steer replay; staged fitter with priors/bounds/robust loss; identifiability report; holdout validation; text/JSON report. |
| **P2** | 1.5 | Robot-side module actions | Action registry/descriptors; Phoenix 6 C++ module registration examples; supervisor ownership/watchdog/abort; telemetry bundle logging; drivetrain steer action end-to-end. |
| **P3** | 1.0 | Wizard + Calibration Configurator quick path | Robot selection, preflight, motion preview, stage instructions, arm/abort, live telemetry, data-quality retry, real-versus-sim playback, parameter editor with live preview, fit review, accept/rollback; quick steer calibration. |
| **P4** | 1.0 | Drivetrain/chassis completion | Carpet scrub, drive/electrical, translation/rotation procedures; coupled chassis fit; combined-motion validation. |
| **P5** | 0.5 | Mechanism proof | One generic mechanism path end-to-end; mechanism registry entries; travel-limited procedure; validation under load. |
| **P6** | 0.5 | Hardening/docs | Example bundles, safety guide, troubleshooting, configuration-guide section, regression tests, Gate 7 sign-off. |

Materials/game-piece calibration is included only if P0–P5 validate early. Otherwise it moves to a follow-up block rather than weakening drivetrain/mechanism calibration.

---

## 7. Day-by-Day Roadmap

| Day | Date | Work |
|---|---|---|
| 1 | Dec 8 | P0: scrub-moment model + tests; parameter registry; overlay schema/loader; stale detection. |
| 2 | Dec 9 | P1: log-bundle importer/validator; headless steer replay; synthetic ground-truth recovery. |
| 3 | Dec 10 | P1/P2: staged fitter/report; module action registry/descriptors; Phoenix 6 registration examples + supervisor safety state machine. |
| 4 | Dec 11 | P2/P3: off-ground steer procedure end-to-end; wizard preflight/arm/data-quality flow. |
| 5 | Dec 12 | P3/P4: carpet scrub + drive/electrical procedures; quick steer calibration review/accept/rollback. |
| 6 | Dec 13 | P4/P5: chassis translation/rotation fit; one mechanism proof; holdout validation routine. |
| 7 | Dec 14 | P6: hardening, docs, regression suite, Gate 7 sign-off. Materials/game-piece only if earlier gates are already green. |

---

## 8. Verification & Acceptance Criteria (Gate 7)

1. **Scrub physics exists.** Steer plant includes normal-load-dependent scrub moment with energy-consistent tests; zero load gives zero scrub; increasing load increases breakaway/kinetic scrub torque; rolling and stationary cases are distinguishable.
2. **Synthetic recovery works.** Generated logs with known steer inertia/friction/scrub, realistic noise, quantization, and dropouts recover parameters within stated uncertainty, or fitter correctly reports non-identifiability.
3. **No silent sidecar edits.** Calibration writes only `calibrated.json` overlay/report/log artifacts. Sidecar hash is unchanged.
4. **Overlay is auditable.** Every applied parameter shows prior, fitted value, unit, source procedure, confidence/status, model version, and input hashes.
5. **Stale detection works.** Changing relevant sidecar/manifest/tire/gearing identity marks affected calibration stale.
6. **Real steer calibration works end to end.** Off-ground and on-carpet procedures run safely, import cleanly, fit steer inertia/friction/scrub, and improve holdout steer prediction versus prior parameters.
7. **Validation is separate.** Accepted calibration improves or does not worsen holdout validation; fit-only improvement is insufficient.
8. **Safety state machine is tested.** Disconnect, stale heartbeat, limit violation, wrong direction, sensor fault, ownership conflict, out-of-range action argument, failed module precondition, and abort all stop output through module safe-stop and record reason. GUI has no raw-motor fallback.
9. **Data quality fails closed.** Unknown units, identity mismatch, non-monotonic timestamps, missing required signals, or excessive dropouts prevent fitting.
10. **Deterministic replay.** Same log bundle, parameters, and model version produce same residuals/report.
11. **No simulator-artifact fitting.** Report separates plant parameters from Phoenix sim/controller limitations; no parameter is fitted solely to cancel Phoenix sim’s 20 ms output hold.
12. **Regression suite passes.** Existing relevant CTest targets pass, plus new registry/overlay/replay/fitter/safety tests.
13. **Setup is minimal.** Phoenix 6 C++ team can register module actions with small documented integration, without hard-coded robot names or CAN IDs in BananaSim.
14. **Calibration Configurator is visual and editable.** User can preview expected motion, watch live/replayed real-versus-sim motion, scrub timeline, edit draft parameter values, rerun preview immediately, compare prior/fitted/manual, and accept/reject/rollback without editing JSON or sidecar.

---

## 9. Schedule Impact (Honest Accounting)

Original v5 Block 7 was 5 days for parameter store + offline calibrator. This plan adds guided real-robot characterization, robot-side module actions, wizard UX, safety state machine, and scrub physics. That is not free.

| Item | Days |
|---|---|
| Original Block 7 sketch | 5.0 |
| Scrub-moment physics + tests | +0.5 |
| Robot-side module actions + safety supervisor | +1.5 |
| Wizard quick path | +1.0 |
| Confidence/validation/reporting | +0.5 |
| **Gross Block 7** | **8.5** |

Proposed trades:

| Trade | Days recovered | Cost |
|---|---|---|
| Materials/game-piece calibration deferred unless early gates pass | 0.5 | Contact constants stay priors longer. |
| Java/REV action-registry adapters deferred | 0.5 | First release is Phoenix 6 C++ only. |
| Mechanism scope capped at one proof path | 0.5 | Full mechanism library calibration follows later. |
| **Total recovered** | **1.5** |  |

Net result: **7 days**, with steer/drivetrain calibration proven before expanding to “figure everything out.”

> [!WARNING]
> Cutting safety, identifiability, or holdout validation to save time would produce a tuner that generates confident-looking numbers without proving they predict the robot. That is exactly the duct-tape failure Block 7 exists to prevent.

---

## 10. Explicitly Out of Scope (Already Planned Elsewhere)

| Topic | Where it lives |
|---|---|
| Robot PID tuning | Team robot code / separate tuning tool |
| Phoenix steer loop relocation | Explicitly rejected; steer loop stays in robot code |
| Vision/AprilTag latency calibration | Later vision/localization block |
| Field-element and match-environment calibration | Field/match blocks |
| Fleet/match runner | Later runner blocks |
| Automatic CAD correction | Exporter/configurator work |
| Replacing sidecar configuration | Configurator; calibration is overlay only |
| Java/REV characterization action registry | Follow-up adapter work after Phoenix 6 C++ proof |

---

## 11. User Actions Required on the Real Robot (Cannot Be Fixed in the Engine)

1. **Provide a safe test area** with clear space for translation/rotation stages and a way to lift wheels off ground for steer/drive isolation stages.
2. **Measure robot mass** on a scale and confirm tire type, surface, wheel diameter, gearing, and module locations.
3. **Add characterization registry/supervisor library** to season code and construct it after robot modules exist.
4. **Register characterization actions** in each robot-code module, reusing existing safe functions/clamps/interlocks; define stable module IDs matching sidecar, argument units/ranges, preconditions, lifecycle callbacks, stop behavior, and telemetry channels.
5. **Call supervisor only in characterization/Test mode:** publish descriptors/status, update active action each loop, stop on disable/abort/timeout, and ensure normal teleop/auto code cannot fight active action for module ownership.
6. **Expose telemetry getters** for module internal targets plus motor position/velocity/voltage/current/temperature/faults, gyro, and battery state.
7. **Use a known battery state** and record battery/surface/tire metadata for each bundle.
8. **Run validation motions** after fitting; do not accept calibration based only on fit-trial residuals.
9. **Recalibrate or mark stale** after tire, gearing, mass, module, mechanism, or relevant configuration changes.

---

## 12. Risks

| Risk | Likelihood | Mitigation |
|---|---|---|
| Optimizer finds plausible-looking but wrong parameters | High | Staged tests, priors/bounds, identifiability analysis, holdout validation, confidence reporting. |
| Real-robot test moves unexpectedly | Medium | Robot-side limits/watchdog, low-energy first trials, explicit arming, deadman/abort, clear-area checks. |
| Teams cannot integrate module actions easily | Medium | Small registration API, generated descriptor scaffolding for review, Phoenix 6 C++ first, examples, minimal setup as Gate 7 criterion. |
| Log data is noisy, dropped, or misaligned | High | Bundle metadata, timestamp checks, data-quality gates, robust loss, retry guidance. |
| Calibration absorbs missing physics | Medium | Scrub-physics prerequisite, residual diagnostics, parameter bounds, reject implausible fits. |
| Surface/tire/battery changes invalidate results | High | Metadata in bundle/overlay, stale detection, quick recalibration path. |
| Scope expands to every subsystem at once | High | Steer first, then drivetrain/chassis, then mechanisms/materials. Each stage validates before next depends on it. |
| Fitter is too slow for interactive use | Medium | Headless subsystem replay, staged parameter groups, parallel trial evaluation, progress/cancel in wizard. |
| Vendor differences multiply adapters | Medium | One procedure/log protocol; vendor code isolated behind adapters. |
