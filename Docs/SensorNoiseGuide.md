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
- Limelight Full (pixel): optics noise only. Analytical: stddev path.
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
Register `AddIMU(name, fn)` in season code (gyro rates, accel, yaw),
record a labeled stationary test (robot still, disabled, 60-120 s),
fit with the Allan-deviation fitter (`SensorNoiseFit`): white-noise
density from the -1/2 slope region, bias instability from the Allan
floor. Gates refuse short/bumped recordings with named reasons;
holdout error is reported. Fitted values go to calibrated.json
`sensors.<name>.*` only on Accept & Save, labeled measured; preset
defaults remain priors. Rotation test fits gyro scale factor.
Teleop/match recordings are never fit from.
