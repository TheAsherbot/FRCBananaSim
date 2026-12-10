# FRC Simulation — Block 7 Implementation Plan (Revision 1: Guided Characterization & Calibrator)
**Make "run a few guided tests on the real robot → replay the logs → fit the physics" actually true: scrub moment, parameter registry, log bundles, headless replay, staged fitting, and validation**  
**Dates:** December 8 – December 14, 2026 (7 Days)  
**Target Engine:** `FRCBananaSim` (C++20 / Jolt Physics / 1 kHz plant / `ParameterStore` layered overlay / module-action registry)  
**Status:** DRAFT FOR REVIEW (written 2026-12-07). Nothing in this plan is implemented yet unless explicitly marked as existing. Current architecture is in `../Architecture Baseline 2026-12-06.md`.

---

## 1. Executive Summary & Design Philosophy

Block 7 turns **FRCBananaSim** from "physics with plausible constants" into "physics fitted to a specific robot."

In the 2026-12-07 log, a swerve module reached about **1,213°/s** during an abrupt translation-plus-rotation command reversal. Analysis attributed most of that to Phoenix steering control amplified by Phoenix simulation's 20 ms voltage-output hold, but it also exposed a plant-model gap: the steer plant has no tire-scrub / contact-patch yaw-moment torque from normal load. Increasing inertia or viscous damping until that log looks better would be duct tape. Instead, Block 7 adds the missing scrub-moment physics, runs isolated real-robot tests, fits parameters via headless replay, and validates on holdout motions.

### The Core Philosophy:
> **"Calibration measures missing physics. It must not hide missing physics."**

1. **Physics structure first, parameters second.** If a torque or force path does not exist in the model, add it before fitting coefficients.
2. **Designed excitation beats ordinary driving logs.** Closed-loop driving mixes inertia, friction, efficiency, current limiting, battery sag, and PID behavior.
3. **Fit in stages.** Isolate one subsystem at a time before fitting coupled chassis or mechanism behavior.
4. **Priors and bounds are mandatory.** CAD, manufacturer data, gear ratios, and measured mass constrain the fit; weakly identifiable parameters stay at their prior.
5. **Never silently overwrite the sidecar.** Calibration writes a separate `calibrated.json` overlay that the user can inspect, accept, reject, and roll back.
6. **Do not calibrate around simulator artifacts.** Never fit plant parameters to compensate for Phoenix simulation's 20 ms output hold.
7. **Safety is a state machine, not a warning label.** Characterization commands have explicit preconditions, limits, timeouts, deadman/abort behavior, and fail-closed data checks.

---

## 2. Root-Cause Findings (Evidence from the Repo)

| # | Finding | Evidence | Effect |
|---|---|---|---|
| **F1** | Steer housing inertia is tiny compared with reflected rotor inertia. | `SwerveParams.cpp:81`: `steerHousingInertia = 0.00036`. Reflected Kraken X44 rotor inertia brings total effective azimuth inertia to about **0.01466 kg·m²**. | Housing inertia is only ~2.5% of total; it cannot explain pod overshoot by itself. |
| **F2** | Steer friction is only generic Coulomb + viscous terms. | `SwerveParams.cpp:82-83`: Coulomb **0.08 N·m**, viscous **0.002 N·m·s/rad**. | No load-dependent tire scrub resistance in the azimuth equation. |
| **F3** | `StepSteer` receives no normal-force/contact-patch scrub torque. | `SwerveModuleModel.h:67`, `SwerveModuleModel.cpp:53`: steer step takes motor command, bus voltage, and timestep; scrub moment is not an input. | Calibration would otherwise inflate inertia/damping to imitate a missing torque. |
| **F4** | Layered parameter merging exists, but calibration does not. | `Core/Parameters/ParameterStore.h:48-51`: overlay order is defaults → measured → calibrated. No calibrated overlay schema/loader path is wired into robot assembly. | Fitted values have nowhere auditable to live. |
| **F5** | Drivetrain CSV logging exists, but a log bundle does not. | `Telemetry/DrivetrainLogger.h:64-133`: ring buffer + CSV export. No procedure metadata, config hashes, surface/tire/battery identity, or data-quality gate. | A bare CSV cannot prove which robot/config/surface produced it or detect dropped samples. |
| **F6** | Materials are loaded, but material/contact calibration is not connected. | `Playground/RobotSession.h:71,176-185`: `materialsPath` resolution exists. No procedure/fitter updates material pairs with provenance/confidence. | Ball/roller/tire contact constants remain hand-authored. |
| **F7** | BananaSim must not bypass robot-code safety logic. | Robot code is module-based: each mechanism module owns its motors and coordinated logic. | Block 7 calls registered module actions; BananaSim never owns real motors directly. |
| **F8** | Ordinary closed-loop logs are not identifiable enough. | 2026-12-07 overshoot log mixes Phoenix PID, 20 ms sim output hold, current limiting, battery sag, chassis motion, and plant response. | Fitting that log directly would bake controller/simulator artifacts into plant parameters. |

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
        HW["Motors / encoders / gyro"]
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
One registry declares every calibratable parameter with stable key, SI unit, valid range, prior value/uncertainty, prior source, scope, fit eligibility, identifying procedures, confounded parameters, and required model version. Examples: `swerve.steer.effectiveInertia_kgm2`, `swerve.steer.bearingCoulomb_Nm`, `swerve.steer.bearingViscous_NmsPerRad`, `swerve.steer.scrubEffectiveRadius_m`, `swerve.drive.rollingResistance`, `electrical.batteryInternalResistance_ohm`, `chassis.yawInertiaCorrection`, `mechanism.<name>.inertia_kgm2`, `material.<pair>.muKinetic`.

### 3.2 Calibrated overlay: separate, versioned, reversible
Calibration writes `calibrated.json`, never `sidecar.json`. Runtime loading order:
`built-in defaults → materials/CAD/sidecar measured values → calibrated.json overlay`
If relevant identity changes (manifest/sidecar hash, tire, gearing, geometry, mechanism config), affected parameters are marked `stale` instead of silently applying to a different robot.

### 3.3 Robot-side module actions: call safe robot code, never raw motors
Robot code registers named, typed actions owned by each module (e.g. `drivetrain.characterize_steer`, `shooter.prepare_at_distance`, `intake.set_state`). Sidecar defines physical module IDs; robot registry defines callable actions for those IDs. Each descriptor declares argument schema (name/type/unit/range/default), setup/hazards, `canRun` preconditions, lifecycle callbacks (`start`/`update`/`isDone`/`stop`), timeout, telemetry, and registry hash. GUI discovers descriptors over NetworkTables, previews expected motion, and sends only action ID, bounded arguments, registry hash, and arm/abort intent. Supervisor rejects unknown/stale/malformed requests, enforces ownership/watchdog/limits, and delegates to module state machine and `Stop()` behavior. Public functions are never auto-exposed; characterization excitation lives inside owning module, with prepare-only variants where normal function has hazardous side effects (e.g. shooter prepares hood/flywheel without feeding). No raw-motor fallback exists in v1.

### 3.4 Log bundle & headless replay
A log bundle packages telemetry (monotonic timestamps, commands, targets/errors, position, velocity, motor voltage, stator/supply current, temperature, faults, battery voltage, gyro, DS state, abort reason) with procedure metadata, config hashes, and surface/tire/battery identity. The importer fails closed on unknown units, non-monotonic time, missing signals, identity mismatch, or excessive dropouts.

Headless replay runs recorded commands through the exact BananaSim plant at fixed rate without renderer or HALSim transport. The staged fitter optimizes subsystem-first with priors, bounds, robust residuals, identifiability checks, and holdout validation.

### 3.5 Calibration Configurator GUI
In the same spirit as the Sidecar Configurator:
- **Robot/motion viewport:** preview expected motion before arming, live telemetry during runs, and real-versus-sim ghost playback.
- **Trace plots:** synchronized command, position, velocity, voltage, current, battery, yaw, and residuals.
- **Parameter editor & live preview:** grouped panels showing prior, fitted, manual draft, unit, bounds, confidence/status, and stale warnings; editing a draft value reruns headless preview immediately.
- **Compare & rollback:** prior vs fitted vs manual draft with per-parameter accept/reject/reset and whole-overlay rollback.

---

## 4. Design Decisions

### 4.1 Steer scrub moment comes before steer calibration
Add contact-patch scrub/aligning moment to `SwerveModuleModel::StepSteer` before fitting steer parameters. The model accounts for normal force, tire/carpet friction, effective contact-patch radius, static vs kinetic behavior, relative steer velocity, rolling-vs-stationary state, chassis motion at patch, drive held/free state, and reaction/energy consistency, with smooth transition near zero velocity.

### 4.2 Designed excitation, not match-log mining
| Stage | Setup | Motion | Fits |
|---|---|---|---|
| **0. Preflight** | Robot identified, area clear | No motion | Identity, manual measurements, safety envelope |
| **1. Steer off ground** | Wheels off ground | Voltage steps, coast-down | Azimuth inertia, bearing Coulomb/viscous friction |
| **2. Steer on carpet** | Robot stationary on carpet | Reduced steps/coast-downs, breakaway ramps | Scrub radius/coefficient, static/kinetic ratio |
| **3. Drive/electrical** | Off ground, then straight run | Drive/coast actions, acceleration/sag trials | Drive inertia/friction, rolling resistance, battery resistance |
| **4. Chassis** | Clear carpet area | Straight, pure rotation, arcs, combined motion | Yaw inertia correction, CG correction, tire friction |
| **5. Mechanisms** | Isolated, travel-limited | Registered module actions and coast-downs | Mechanism inertia, friction, gravity/spring terms |
| **6. Materials/game piece** | Controlled trials | Drops/rolls/slides, ingestion/ejection repeats | Material friction, restitution, compliance |
| **7. Validation** | Holdout motions | Closed-loop steps, combined translation/rotation, reversal | Prediction error only; no fitting |

Stage 1 parameters are held fixed or tightly prior-constrained during Stage 2 so inertia, friction, and scrub do not trade against each other.

### 4.3 Current logging & identifiability
Dynamics procedures require motor voltage, stator/supply current, battery voltage, position, velocity, command, and timestamps. Unidentifiable pairs (e.g., friction vs gearbox efficiency, tire friction vs normal load, CG height vs load transfer) stay at their prior or are calibrated as a single combined parameter and labeled honestly.

### 4.4 Safety is enforced on the robot
Safety layers: module clamps/interlocks/sequencing and coupled-mechanism coordination; action envelope/preconditions; supervisor ownership/watchdog; motor-controller current/soft/hard limits; human preview, explicit arming per stage, DS/deadman enable, and immediate abort. Mandatory controls include per-procedure voltage/current/velocity/travel/duration/temperature limits and fail-closed disconnect/fault behavior.

---

## 5. Schema: `calibrated.json` Overlay

Existing `manifest.json`, `sidecar.json`, and `materials.json` remain inputs. Block 7 adds one output overlay:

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

Parameter status is `fitted`, `prior_retained`, `manual`, `rejected`, or `stale`. Unknown keys, wrong units, out-of-bounds values, and model-version mismatch fail closed.

---

## 6. Phases & Deliverables

| Phase | Days | Focus | Deliverables |
|---|---|---|---|
| **P0** | 1.0 | Scrub physics + registry foundation | Contact-patch scrub moment in steer plant; parameter registry; `calibrated.json` schema; `ParameterStore` overlay loading; stale detection; synthetic recovery tests. |
| **P1** | 1.5 | Offline replay/fitter | Log-bundle schema/importer; headless steer replay; staged fitter with priors/bounds/robust loss; identifiability report; holdout validation. |
| **P2** | 1.5 | Robot-side module actions | Action registry/descriptors; C++ module registration examples; supervisor ownership/watchdog/abort; telemetry bundle logging; drivetrain steer action end-to-end. |
| **P3** | 1.0 | Wizard + Calibration Configurator | Preflight, motion preview, stage instructions, arm/abort, live telemetry, data-quality retry, real-vs-sim playback, parameter editor with live preview, accept/rollback. |
| **P4** | 1.0 | Drivetrain/chassis completion | Carpet scrub, drive/electrical, translation/rotation procedures; coupled chassis fit; combined-motion validation. |
| **P5** | 0.5 | Mechanism proof | One generic mechanism path end-to-end; mechanism registry entries; travel-limited procedure; validation under load. |
| **P6** | 0.5 | Hardening/docs | Example bundles, safety/troubleshooting docs, regression tests, Gate 7 sign-off. |

Materials/game-piece calibration is included only if P0–P5 validate early.

---

## 7. Day-by-Day Roadmap

| Day | Date | Work |
|---|---|---|
| 1 | Dec 8 | P0: scrub-moment model + tests; parameter registry; overlay schema/loader; stale detection. |
| 2 | Dec 9 | P1: log-bundle importer/validator; headless steer replay; synthetic ground-truth recovery. |
| 3 | Dec 10 | P1/P2: staged fitter/report; module action registry/descriptors; C++ registration examples + supervisor safety state machine. |
| 4 | Dec 11 | P2/P3: off-ground steer procedure end-to-end; wizard preflight/arm/data-quality flow. |
| 5 | Dec 12 | P3/P4: carpet scrub + drive/electrical procedures; quick steer calibration review/accept/rollback. |
| 6 | Dec 13 | P4/P5: chassis translation/rotation fit; one mechanism proof; holdout validation routine. |
| 7 | Dec 14 | P6: hardening, docs, regression suite, Gate 7 sign-off. Materials/game-piece only if earlier gates are green. |

---

## 8. Verification & Acceptance Criteria (Gate 7)

1. **Scrub physics exists.** Steer plant includes normal-load-dependent scrub moment; zero load gives zero scrub; increasing load increases breakaway/kinetic scrub torque.
2. **Synthetic recovery works.** Generated logs with known steer inertia/friction/scrub recover parameters within stated uncertainty, or fitter reports non-identifiability.
3. **No silent sidecar edits.** Calibration writes only `calibrated.json` overlay/report/log artifacts; sidecar hash is unchanged.
4. **Overlay is auditable & stale-aware.** Every applied parameter shows prior, fitted value, unit, source procedure, confidence/status, model version, and input hashes; changing relevant identity marks calibration stale.
5. **Real steer calibration works end to end.** Off-ground and on-carpet procedures run safely, import cleanly, fit steer inertia/friction/scrub, and improve holdout steer prediction versus prior parameters.
6. **Safety & data quality fail closed.** Disconnect, stale heartbeat, limit violation, ownership conflict, out-of-range arguments, and abort all stop output through module safe-stop; unknown units, identity mismatch, non-monotonic timestamps, or excessive dropouts block fitting.
7. **Deterministic replay & no artifact fitting.** Same log bundle, parameters, and model version produce identical residuals/report; no parameter is fitted solely to cancel Phoenix sim's 20 ms output hold.
8. **Calibration Configurator is visual and editable.** User can preview expected motion, watch real-vs-sim playback, edit draft values with live preview, compare prior/fitted/manual, and accept/reject/rollback without editing JSON.
9. **Regression suite passes.** Existing relevant CTest targets pass, plus new registry/overlay/replay/fitter/safety tests.

---

## 9. Schedule Impact (Honest Accounting)

Original v5 Block 7 was 5 days for parameter store + offline calibrator. Adding guided real-robot characterization, robot-side module actions, wizard UX, safety state machine, and scrub physics brings gross scope to **8.5 days**, reduced to **7 days** by deferring materials/game-piece calibration (unless early gates pass), deferring non-C++ adapters, and capping mechanism scope to one proof path.

> [!WARNING]
> Cutting safety, identifiability, or holdout validation to save time would produce a tuner that generates confident-looking numbers without proving they predict the robot.

---

## 10. Explicitly Out of Scope (Already Planned Elsewhere)

| Topic | Where it lives |
|---|---|
| Robot PID tuning | Team robot code / separate tuning tool |
| Phoenix steer loop relocation | Explicitly rejected; steer loop stays in robot code |
| Vision/AprilTag latency calibration | Later vision/localization block |
| Field-element and match-environment calibration | Field/match blocks |
| Automatic CAD correction | Exporter/configurator work |
| Replacing sidecar configuration | Configurator; calibration is overlay only |

---

## 11. User Actions Required on the Real Robot (Cannot Be Fixed in the Engine)

1. **Provide a safe test area** with clear space for translation/rotation stages and a way to lift wheels off ground.
2. **Measure robot mass** on a scale and confirm tire type, surface, wheel diameter, gearing, and module locations.
3. **Integrate characterization registry/supervisor** in robot code and register module actions reusing existing safe functions/clamps/interlocks.
4. **Call supervisor only in characterization/Test mode** and ensure normal teleop/auto code cannot fight active actions for module ownership.
5. **Expose telemetry getters** for module internal targets, motor position/velocity/voltage/current/temperature/faults, gyro, and battery state.
6. **Run validation motions** after fitting and recalibrate/mark stale after tire, gearing, mass, module, or mechanism changes.

---

## 12. Risks

| Risk | Likelihood | Mitigation |
|---|---|---|
| Optimizer finds plausible-looking but wrong parameters | High | Staged tests, priors/bounds, identifiability analysis, holdout validation, confidence reporting. |
| Real-robot test moves unexpectedly | Medium | Robot-side limits/watchdog, low-energy first trials, explicit arming, deadman/abort, clear-area checks. |
| Log data is noisy, dropped, or misaligned | High | Bundle metadata, timestamp checks, data-quality gates, robust loss, retry guidance. |
| Calibration absorbs missing physics | Medium | Scrub-physics prerequisite, residual diagnostics, parameter bounds, reject implausible fits. |
| Surface/tire/battery changes invalidate results | High | Metadata in bundle/overlay, stale detection, quick recalibration path. |
| Scope expands to every subsystem at once | High | Steer first, then drivetrain/chassis, then one mechanism proof. |
