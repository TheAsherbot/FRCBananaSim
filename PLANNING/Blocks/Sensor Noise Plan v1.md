# FRC Simulation — Sensor Noise Implementation Plan v1 (Engine-Wide Noise Model & Recorder Calibration)

> **Scope & Engineering Standard:** Full-fidelity implementation with zero shortcuts or duct-tape workarounds. Sensor noise is an **engine-wide feature, not Fleet-only [Locked, 2026-12-20]**: the same model, parameters, and seed semantics apply in Main, headless, Playground, roster matches, and every Fleet worker, and the calibration configurator fits the parameters from BananaSimRecorder recordings so sim noise matches the real robot instead of being guessed. This plan covers (a) how noise is added to each sensor class, (b) where parameters live, (c) seeded determinism, (d) GUI controls, (e) Fleet integration, and (f) calibration from recorder data — stationary segments, Allan variance, and dynamic residuals — with fit gates and provenance honesty throughout. Generic across every game/season/robot: nothing below hardcodes a 2026 field, mechanism, CAN ID, or device. Decisions locked by Asher on 2026-12-20 are marked inline as **[Locked]**.

---

## Goal Description

Deliver a complete, season-reusable sensor-noise system for **FRCBananaSim** across five tightly integrated pillars:

1. **One Noise Model for Every Sensor Class** — A single stochastic model applied at the transducer layer (where a physical sensor turns ground truth into a reported value), covering: **IMU gyro** (white noise, bias instability / Gauss–Markov drift, initial bias per power cycle, scale-factor error), **IMU accelerometer** (white noise, bias, scale factor), **encoders** (motor integrated, CANcoder, REV Through Bore, quadrature — quantization plus position/velocity noise), and **Limelight** (pixel noise already in Block 11; analytical-mode pose noise). Noise is added to the *reported* value only; physics ground truth never sees it, so a noisy gyro can mislead robot code exactly like the real one without destabilizing the plant.
2. **Parameters in Sidecar + Calibrated Overlay, Provenance Labeled** — Hardware facts and preset priors live in the sidecar (edited only through the configurator GUI); fitted values live in the `calibrated.json` overlay under `sensors.<name>.*`, applied with the existing precedence (defaults → sidecar → calibrated) and staleness hashing. Every displayed value is labeled **preset prior / hand-set / measured fit** — a prior is never presented as measured **[Locked: provenance honesty]**.
3. **Seeded Determinism** — Noise is reproducible: same seed + same inputs = identical reported values at 1×/10×/20×, in Main and in Fleet, regardless of thread scheduling or step-rate changes. Each sensor/channel draws from an independent counter-based random stream keyed by seed, robot slot, stable sensor identity, and sample index.
4. **GUI Controls Everywhere Noise Matters** — Main (toggle + scale, live readout), Sidecar Configurator (per-sensor parameter fields with provenance), Calibration Configurator (Sensor Noise page generated from recorder registration, fit + accept flow), and Fleet (Off/On + seed, already present — extended, not duplicated).
5. **Calibration From Recorder Data** — The calibrator fits noise parameters from BananaSimRecorder recordings: **stationary segments** (gyro drift slope, Allan variance, encoder/accel variance), **Allan deviation analysis** (white-noise density vs bias instability separation), and **dynamic residuals** (odometry vs Limelight botpose, mechanism model vs measured) — each behind fit gates that refuse garbage instead of fitting it, with holdout validation before Accept & Save.

---

## User Review Required

> [!IMPORTANT]
> **Current State (audited on Dev, 2026-12-20) — Partial Model, One Real Gap:**
> What exists today: `IMUSensorModel` has gyro white noise + Gauss–Markov bias random walk + accel white noise, with sidecar fields (`gyroNoiseStdDev_rad_s`, `gyroBiasRandomWalkRadS2`, `accelNoiseStdDevMS2`) and configurator sliders; Block 8C wired `--sensor-noise off|on` (headless/Fleet) with a seed and labeled preset defaults when sidecar values are zero. `EncoderSensorModel` models CPR quantization + velocity windowing only — **no stochastic encoder noise**. Limelight pixel noise (`sensorNoiseStdDev` in camera optics) and analytical stddevs exist from Blocks 10/11. **The real gap:** IMU yaw readout is anchored to true chassis orientation (deliberately, to stop field-centric control chasing plant/kinematic disagreement), so gyro bias/noise currently perturbs the *rate* readout but **does not drift the heading robot code sees**. A noise plan that doesn't fix that is decoration. Phase SN-1 below makes reported heading integrate the noisy rate with a bounded, documented anchoring policy — this is the riskiest change in the plan and gets its own gate.

> [!NOTE]
> **Project Rule Compliance:**
> Per repository rules, automated code and tests will **never** edit any existing robot `sidecar.json`, `manifest.json`, `calibrated.json`, or `field.json` (read-only; Asher alone touches those, through the configurator/FieldBuilder GUIs). Fitted values are written only by the calibrator's Accept & Save flow into the `calibrated.json` overlay, only for values actually fitted or explicitly set — never displayed priors. One fix = one batched GitHub push. Documentation (new Sensor Noise guide + README section, FleetGuide/HeadlessLockstepGuide cross-links) lands before any Dev→main merge, with jargon (Allan variance, noise density, bias instability) explained at first use. No manual JSON editing anywhere in the user flow: every parameter is a GUI field with unit-expression entry and preset dropdowns where a preset exists.

> [!WARNING]
> **Noise Must Never Be a Silent No-Op, and Never Double-Counted:**
> Enabling noise with all-zero parameters must either apply labeled preset priors (current 8C behavior, kept) or warn visibly — never silently do nothing. Conversely, the same physical effect must be modeled once: Limelight Full (pixel) mode already produces pose error through the real detector, so analytical pose-noise stddevs apply **only** in Analytical mode; encoder quantization is a hardware fact (CPR), so fitted encoder noise is the *excess* above quantization, not a replacement for it; gyro bias fitted from recordings already includes whatever the real device's internal filtering did, so sim must not stack a second filter on top.

> [!NOTE]
> **Recorder Is the Calibration Source; Teleop/Match Data Is Not:**
> Consistent with the recorder rewrite: noise calibration uses labeled BananaSimRecorder test recordings (stationary and scripted-motion tests), never teleop driving or MatchRecorder match data. Match recordings may be *inspected* against fitted parameters (does sim noise look like match noise?) but never fit from. Pages and fit actions are generated from what season code **registered** with the recorder, not from sidecar presence alone; a sensor in the sidecar with no registration shows a hint naming what to add and where.

---

## System Architecture Overview

```mermaid
flowchart TB
    subgraph Truth["1. Ground Truth (Never Noised)"]
        PLANT["Plant / Jolt / Mechanisms (1 kHz substeps, 200 Hz Jolt)"]
        PLANT --> STATE["True Pose, Rates, Joint Positions"]
    end

    subgraph Transducers["2. Transducer Layer (Noise Added Here, Reported Values Only)"]
        STATE --> IMU["IMUSensorModel (Gyro + Accel)"]
        STATE --> ENC["EncoderSensorModel (Motor / CANcoder / Through Bore)"]
        STATE --> CAM["VisionSystem (Limelight Pixel / Analytical)"]
        RNG["Seeded Noise Streams (Counter-Based, Per Sensor/Channel)"] --> IMU
        RNG --> ENC
        RNG --> CAM
    end

    subgraph Params["3. Parameters (Defaults -> Sidecar Priors -> Calibrated Overlay)"]
        SIDE["sidecar.json sensors[] (Hardware Facts + Preset Priors, GUI-Edited)"]
        CAL["calibrated.json sensors.<name>.* (Fitted Values + Provenance + Hash)"]
        SIDE --> IMU
        SIDE --> ENC
        SIDE --> CAM
        CAL --> IMU
        CAL --> ENC
        CAL --> CAM
    end

    subgraph Consumers["4. Consumers (Identical Model Everywhere)"]
        IMU --> ROBOT["Robot Code via SHM / HALSim WS (Main, Roster, Headless, Fleet)"]
        ENC --> ROBOT
        CAM --> ROBOT
        GUI["Main Toggle+Scale / Configurator Fields / Fleet Off-On+Seed"] --> RNG
    end

    subgraph Calib["5. Calibration (Recorder -> Fit -> Overlay)"]
        REC["BananaSimRecorder (Stationary + Scripted Tests, Real Robot)"]
        REC --> FIT["Calibrator Sensor Noise Page (Allan / Drift / Residual Fits + Gates)"]
        FIT --> CAL
    end
```

**Noise contract:** ground truth flows one way into transducers; transducers report `truth + bias + noise` (plus quantization/scale error where the hardware has them) to robot code. Nothing downstream — plant, scoring, field, other robots — ever consumes a noised value. Turning noise off restores bit-identical deterministic behavior; turning it on with a seed reproduces the exact same reported stream at any sim speed.

**Canonical parameter set** (SI units, one definition used by sidecar, overlay, GUI, and fits — no per-tool redefinition):

| Sensor | Parameter | Unit | Meaning |
|---|---|---|---|
| Gyro | `gyroWhiteNoiseDensity` | rad/s/√Hz | White rate noise; sample stddev = density × √sampleRate |
| Gyro | `gyroBiasInstability` | rad/s | Gauss–Markov bias magnitude (Allan floor) |
| Gyro | `gyroBiasCorrelationTimeS` | s | Bias drift correlation time |
| Gyro | `gyroInitialBiasStdDev` | rad/s | Per-power-cycle turn-on bias spread |
| Gyro | `gyroScaleFactorErrorPpm` | ppm | Rate scale error (reported = true × (1 + ppm·1e-6)) |
| Accel | `accelWhiteNoiseDensity` | m/s²/√Hz | White specific-force noise |
| Accel | `accelBiasStdDev` | m/s² | Per-axis bias magnitude |
| Accel | `accelScaleFactorErrorPpm` | ppm | Scale error |
| Encoder | `encoderPositionNoiseStdDevRot` | rot | Excess position noise above CPR quantization |
| Encoder | `encoderVelocityNoiseStdDevRps` | rot/s | Excess velocity noise above windowing/quantization |
| Encoder | `cpr` (existing) | counts/rev | Quantization hardware fact — sidecar only, never fitted |
| Limelight (Analytical) | `botposeStdDevM` / `botposeStdDevDeg` (existing stddev path) | m / deg | Analytical pose noise; Full/pixel mode uses optics `sensorNoiseStdDev` instead |

Existing sidecar fields (`gyroNoiseStdDev_rad_s` etc.) migrate to the canonical density form with a documented conversion at the sample rate they were tuned at; the old names are read once for migration and never written again (no legacy baggage).

---

## Proposed Changes

Components are ordered bottom-up by dependency layer.

### Component 1: Seeded Noise Streams (Determinism Foundation)

#### [NEW] `NoiseStream.h` & `NoiseStream.cpp` *(under `FRCBananaSim/Source/Robot/Sensors/`)*
- **Counter-based RNG:** each draw is a pure function of `(seed, robotSlot, sensorStableId, channel, sampleIndex)` (splitmix64/Philox-style hashing + Box–Muller), so streams are independent per sensor, immune to thread scheduling, call order, and other sensors being added/removed.
- **Sample-indexed, not step-indexed:** noise is generated at each sensor's modeled update rate (e.g. IMU rate, encoder window rate), and the sample index derives from sim time — so 1×/10×/20× and lockstep vs free-running produce identical reported values for identical inputs. Changing plant substep rate must not change the noise stream.
- **Reset semantics:** robot reset / match restart / fleet worker start re-seeds from `(seed, workerIndex)` exactly as pose jitter does today; the seed is printed in `[HeadlessEnv]`/results so a failing run reproduces exactly.
- Replaces ad-hoc `std::mt19937` members in sensor models (current `IMUSensorModel::rng`) — one mechanism, no per-model RNG forks.

### Component 2: IMU Noise (Gyro Drift That Actually Drifts)

#### [MODIFY] `IMUSensorModel.h` & `IMUSensorModel.cpp` *(under `FRCBananaSim/Source/Robot/Sensors/Models/`)*
- **Reported heading integrates noisy rate:** yaw/pitch/roll readout integrates `(trueRate + bias + whiteNoise) × (1 + scaleError)` instead of anchoring to true orientation. The plant/kinematic disagreement that motivated anchoring is fixed at its source (single orientation source fed to the model), not by pinning the readout — no duct tape. A documented re-zero path (`Reset`/gyro zero from robot code) zeroes reported heading and re-draws initial bias only on power cycle, matching real device behavior.
- **Bias model:** initial bias drawn once per power cycle from `gyroInitialBiasStdDev`; Gauss–Markov drift with `gyroBiasInstability` + `gyroBiasCorrelationTimeS` (existing random-walk term reparameterized to these canonical units).
- **Accel:** white noise from density + per-axis bias + scale error on specific force (lever-arm terms unchanged).
- **Rate honesty:** white-noise sample stddev scales as `density × √rate`; the modeled device update rate is a sidecar fact per preset (Pigeon2/NavX/…), so changing sim step rate does not change noise magnitude.

### Component 3: Encoder Noise (Above Quantization)

#### [MODIFY] `EncoderSensorModel.h` & `EncoderSensorModel.cpp` *(under `FRCBananaSim/Source/Robot/Sensors/Models/`)*
- Reported position = quantized(true position) + Gaussian(`encoderPositionNoiseStdDevRot`); reported velocity = windowed finite difference (existing) + Gaussian(`encoderVelocityNoiseStdDevRps`). Applies uniformly to motor integrated encoders, CANcoders, REV Through Bore, and quadrature — the model is shared, parameters are per-sensor.
- Optional periodic error term (magnet eccentricity, once-per-rev sinusoid amplitude/phase) behind a parameter that defaults to 0 — included only if calibration residuals show it; not fitted speculatively.
- Noise draws from Component 1 streams keyed by encoder identity, so steer CANcoders and drive encoders decorrelate correctly.

### Component 4: Limelight Noise (No Double-Counting)

#### [MODIFY] `VisionSystem` analytical path & camera optics *(under `FRCBananaSim/Source/Vision/`, `FRCBananaSim/Source/Renderer/CameraOptics.*`)*
- **Full (pixel):** existing optics `sensorNoiseStdDev` is the noise model; pose error emerges from the real detector. No additional pose noise is added.
- **Analytical:** botpose/tx/ty noise drawn from calibrated stddevs (existing stddev publish path), seeded from Component 1 so fleet analytical workers are reproducible per seed. Fail-closed/opt-in status unchanged **[Locked]**.
- Calibrator can fit analytical stddevs from recorder Limelight residuals (Component 7); pixel-mode noise stays a visual-tuning parameter, labeled as such.

### Component 5: Parameters — Sidecar Priors, Calibrated Overlay, Provenance

#### [MODIFY] `RobotSidecar.h` / loader / serializer, `CalibrationOverlay.*`, `CalibrationParameterRegistry.cpp`
- Sidecar `sensors[]` gains canonical noise fields (table above) with preset dropdowns per device type (Pigeon2, NavX, CANcoder, Through Bore, generic) seeding **labeled priors**; zero means "no noise modeled for this term," never silently substituted at runtime except through the existing labeled preset-default path when the engine toggle is on.
- `calibrated.json` overlay gains `sensors.<name>.*` keys registered in `CalibrationParameterRegistry` with units, bounds, and subsystem hashing (stale-fit invalidation when the sidecar sensor definition changes, same as mechanisms/cameras today).
- Precedence defaults → sidecar → calibrated, per parameter; every GUI surface shows provenance (**prior / hand-set / measured fit + date + recording count**) next to the value. Saving writes only fitted or explicitly set values.
- Migration: existing `gyroNoiseStdDev_rad_s` / `gyroBiasRandomWalkRadS2` / `accelNoiseStdDevMS2` sidecar values convert to canonical form on load with the conversion shown in the configurator; old keys are not written back.

### Component 6: GUI Controls (Main, Configurator, Fleet)

#### [MODIFY] `Main.cpp`, `SensorPanel.cpp` (Sidecar Configurator), Fleet GUI *(CMake-only, never VS Main)*
- **Main:** Sensor Noise toggle + scale slider (0–2× multiplier on all noise terms, for robustness testing) in the existing sensor/diagnostics area, visible in the default layout; live readout of current gyro bias and reported-vs-true heading error so the effect is observable, minimal text.
- **Sidecar Configurator:** per-sensor noise fields with unit-expression entry, preset dropdown, provenance badge; warnings summarized, mismatch checks both directions (registered in recorder but no sidecar sensor, and vice versa).
- **Fleet:** existing Sensor Noise Off/On + seed kept; scale multiplier added to the environment picker and benchmark label (recommendation labeled with noise selection, like every other environment choice). Per-worker seed = base + worker index, recorded in results.
- **Headless:** `--sensor-noise off|on` kept; `--sensor-noise-scale <0..2>` and existing `--seed` documented; `[HeadlessEnv]` prints noise on/off, scale, seed, and parameter provenance summary (fitted vs prior counts).

### Component 7: Calibration — Fitting Noise From Recorder Data

#### [NEW] `SensorNoiseFit.h` & `SensorNoiseFit.cpp` *(under `FRCBananaSim/Source/Calibration/`)* + Calibration Configurator Sensor Noise page
- **Recorder additions first (protocol-compatible):** schema gains optional channels via existing registration — `AddIMU(name, …)` (gyro rate xyz, accel xyz, yaw) and encoder raw position/velocity channels on mechanism/swerve registration — so stationary data actually contains what the fits need. Today's recorder streams `gyroYaw` and mechanism position/velocity and Limelight botpose/tv/tx/ty/stddev; rate/accel channels are the missing piece. Java recorder mirrors the additions (API parity, golden-frame test updated). Docs lead with adapters, manual getters labeled fallback, no invented calls.
- **Test procedures (documented, GUI-guided):** the Sensor Noise page walks the user through labeled tests, one at a time, like existing calibration tests:
  1. **Stationary IMU test:** robot still, disabled, 60–120 s. Fits gyro drift slope (deg/min), Allan deviation → white-noise density + bias instability, accel bias (gravity reference) + accel noise density.
  2. **Stationary encoder test:** mechanisms still, 30–60 s. Fits position/velocity noise stddev above quantization (quantization step subtracted in quadrature, labeled).
  3. **Rotation test:** slow full rotations (scripted or hand-turned against a known angle). Fits gyro scale-factor error.
  4. **Dynamic residual check (validation, not primary fit):** odometry pose vs Limelight botpose residuals and mechanism model-vs-measured residuals during scripted motion; used to validate fitted parameters and fit analytical Limelight stddevs. Residuals confound plant/model error with sensor noise, so they never override stationary fits — the page says so plainly.
- **Allan variance implementation:** overlapping Allan deviation over the stationary rate series; white-noise density from the −½ slope region, bias instability from the Allan floor, correlation time from the floor location — with the plot shown in the calibrator (log–log, fitted regions marked) so the user sees what was measured, not just a number.
- **Fit gates (refuse garbage):** minimum duration/sample count, stationarity check (rate/accel variance and yaw excursion bounds — a bumped robot fails the gate with the reason named), gap/clock checks from the existing recording verification, saturation/clipping rejection, and holdout validation (fit on first portion, predict Allan/drift on the remainder; error reported before Accept). Multiple recordings fit jointly; per-recording results shown so one bad run is visible, not averaged away.
- **Accept flow:** fitted values + provenance (recording IDs, date, gate results, holdout error) written to `calibrated.json` `sensors.<name>.*` only on Accept & Save, with backup/confirmation like every other calibrated write. Draft/result columns stay empty until a fit actually runs.
- **Honesty labels:** stationary-fit values are **measured**; dynamic-residual-derived values are labeled **estimated from residuals**; preset defaults remain **prior**. The three are never blended into one unlabeled number.

### Component 8: Tests & Docs

#### [NEW] `Tests/Sensors/SensorNoiseTest.cpp`, `Tests/Calibration/SensorNoiseFitTest.cpp` + `Docs/SensorNoiseGuide.md`
- Synthetic ground-truth fixtures: generate stationary series with known density/bias/drift through the real recording store, fit, assert recovered parameters within stated tolerance; gate tests (bumped robot, too short, gaps) assert refusal with named reasons.
- Determinism tests: identical reported streams across step rates and speeds for a fixed seed; decorrelation across sensors/workers; noise-off bit-identical to today.
- Heading-drift test: constant bias produces the analytically expected heading error growth; re-zero behaves as documented.
- Docs: `Docs/SensorNoiseGuide.md` (what noise is modeled per sensor, parameters and units, GUI controls, calibration test procedures step-by-step, provenance meanings), README link, FleetGuide/HeadlessLockstepGuide cross-links, recorder docs updated for `AddIMU`/encoder channels in both mirrored copies.

---

## Phased Execution Roadmap

| Phase | Focus | Gate / Deliverable |
|---|---|---|
| **SN-1** | **Seeded Streams + IMU Heading Drift** | `NoiseStream` counter-based RNG; IMU reported heading integrates noisy rate (anchoring removed at the source); canonical gyro/accel parameters + sidecar migration; determinism + drift tests green; Main toggle/scale + bias readout. Gate: field-centric driving in Main with noise on drifts like the real robot and re-zero works; noise off is bit-identical to before. |
| **SN-2** | **Encoder + Limelight Analytical Noise** | Encoder position/velocity noise above quantization for all encoder types; analytical botpose noise seeded; configurator per-sensor fields with provenance; headless `--sensor-noise-scale`. Gate: steer/drive encoder noise visible in robot-code telemetry, decorrelated per sensor, reproducible per seed in Fleet. |
| **SN-3** | **Recorder Channels + Stationary Fits** | `AddIMU`/encoder recorder channels (C++ + Java parity); calibrator Sensor Noise page from registration; stationary IMU/encoder tests with Allan fit, gates, holdout, Accept & Save to overlay. Gate: synthetic fixture recovers known parameters; real stationary recording from Asher's robot fits or fails gates with named reasons — never garbage. |
| **SN-4** | **Dynamic Validation + Docs + Merge Prep** | Rotation scale-factor fit; odometry-vs-botpose residual validation + analytical stddev fit; Fleet scale in environment/benchmark label; SensorNoiseGuide + README/guides synced. Gate: fitted parameters predict holdout stationary data and residual magnitudes on a scripted-motion recording; docs complete before any Dev→main merge. |

---

## Verification Plan

### Automated Tests (CTest)
All new C++ runtime tests live under `Tests/` and register in `CMakeLists.txt` (`FRCBananaSim_Tests`), built and run via:
```bat
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```
New test suites:
1. `SensorNoiseTest` (`--sensor-noise`): Seeded determinism across step rates/speeds, per-sensor decorrelation, noise-off identity, gyro bias heading-drift math vs analytic expectation, encoder noise variance vs parameter (chi-square bounds), white-noise density scaling with sample rate.
2. `SensorNoiseFitTest` (`--sensor-noise-fit`): Allan/drift/variance fits recover known parameters from synthetic stationary fixtures through the real recording store; gates refuse bumped/short/gapped recordings with named reasons; holdout error computed and bounded; overlay round-trip with provenance.
3. Existing suites stay green: `MultiRobotWorldTest`, `LockstepEndToEndTest`, `FleetCoordinatorTest`, `FleetBenchmarkTest`, recording/frame-codec tests (golden frame updated for new channels), `FieldTest`.

### Manual Verification (User Acceptance)
1. **Main Drift (SN-1):** Noise on, scale 1×: robot heading reported to code drifts over minutes at rest; field-centric drive slowly rotates; gyro re-zero fixes it; noise off returns to exact prior behavior.
2. **Encoder Noise (SN-2):** Steer angles jitter at rest in telemetry with noise on, still with noise off; Fleet run with fixed seed reproduces identical results twice.
3. **Stationary Calibration (SN-3):** Record 90 s stationary on the real robot, fit in the calibrator, see Allan plot + drift number + holdout error, Accept & Save, confirm sim drift now matches the recorded magnitude and provenance reads **measured**.
4. **Dynamic Validation (SN-4):** Scripted-motion recording residuals match fitted noise magnitude; analytical Limelight stddevs update from residuals labeled **estimated**, never overwriting stationary measured values.

### Risks / Open Questions
- **Heading anchoring removal (SN-1)** is the behavioral risk: if plant/kinematic orientation disagreement still exists anywhere, reported heading will chase it. Mitigation: single orientation source audit + drift test before the toggle defaults anywhere near on; noise remains off by default in Main until Asher's gate passes.
- **Recorder rate:** Allan analysis wants the highest honest sample rate; recorder high-rate mode (≤200 Hz) and frame size bound what's fittable. Fits must state the rate they were measured at and refuse density claims above Nyquist.
- **Real device internal filtering:** Pigeon2/NavX firmware filtering colors the noise spectrum; Allan fit captures the effective parameters robot code sees, which is the right target — but parameters are then device+firmware specific, labeled as such.
- **Temperature drift** is not modeled in v1 (no temperature channel in recorder); noted as future work if stationary fits across sessions disagree systematically.
- **2027 timing:** owned by recorder P1.5; noise sample indexing consumes its timing units and must not fork them.
