# Sensor Noise Guide

Engine-wide sensor noise (Main, headless, Fleet): reported values only,
physics ground truth is never noised. Off by default; enabling with
zero sidecar parameters uses labeled preset priors, never measured values.

## Model
- Gyro: Gaussian white noise (density rad/s/sqrt(Hz), sample std =
  density x sqrt(sample rate)) + Gauss-Markov bias drift (bias
  instability + correlation time) + initial bias per power cycle +
  scale-factor error (ppm). Reported heading integrates the noisy
  rate, so bias drifts heading like a real gyro. Re-zero clears
  heading error; bias persists until power cycle.
- Accel: white noise density + per-axis bias + scale error.
- Encoders: Gaussian position/velocity noise above CPR quantization.
- Limelight Full (pixel): optics noise only. Analytical: seeded
  NoiseStream stddev path (optics.sensorNoiseStdDev x scale), keyed by
  seed/slot/camera/channel/frame; exact clean pose when noise is off.
  Never both (no double-counting).
- Determinism: counter-based RNG keyed by seed, robot slot, sensor
  name, channel, sample index. Same seed = same stream at any speed.

## Controls
- Main: Sensors & Ballistics tab, Sensor Noise toggle + Noise Scale
  (0-2x), live gyro bias / heading error readout.
- Headless/Fleet: `--sensor-noise off|on --sensor-noise-scale 0..2
  --seed N`. Fleet GUI has the same toggle + scale; benchmark label
  includes noise selection.
- Sidecar canonical fields: gyroWhiteNoiseDensity,
  gyroBiasInstability, gyroBiasCorrelationTimeS,
  gyroInitialBiasStdDev, gyroScaleFactorErrorPpm,
  accelWhiteNoiseDensity, accelBiasStdDev, accelScaleFactorErrorPpm,
  encoderPositionNoiseStdDevRot, encoderVelocityNoiseStdDevRps.
  Legacy gyroNoiseStdDev_rad_s etc. migrate on load, never written back.

## Calibration
Register `AddIMU(name, fn)` in season code (Java: `addImu(name, fn)`;
gyro rates, accel, yaw), record a labeled stationary test (robot
still, disabled, 60-120 s), then open the Calibration Configurator:
a "Sensor Noise: <name>" page appears only from that registration
(connected schema or a loaded recording), never from sidecar sensors
alone. Pick the stationary recording + gyro axis, Fit stationary
Allan: white-noise density from the -1/2 slope region, bias
instability from the Allan floor, log-log Allan plot, drift in
deg/min, holdout error. Gates refuse short/bumped/gapped/NaN and
match/teleop recordings with named reasons. Apply fit to draft
(measured), review the parameter table, Accept & Save writes
calibrated.json `sensors.<name>.*`; preset defaults remain priors.
Rotation test fits gyro scale factor. Per-sensor priors are editable
in the Sidecar Configurator Sensors panel (Noise preset dropdown:
Off / Engine Prior (not measured) / Custom, plus every canonical
field for IMU and encoder sensor types).
