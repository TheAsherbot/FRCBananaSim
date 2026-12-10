# FRCBananaSim Architecture Baseline — 2026-12-06

**Baseline:** Dev `5721dd3`
**Status:** Current architecture reference. Historical block plans remain historical; where they conflict with this document, this document wins.

## Transport

- Primary transport is a native HALSim extension shim (`halsim_bananasim`) loaded into the robot-code process, exchanging command/feedback frames with the external BananaSim app through shared memory. Plant and renderer stay external; the Phoenix steer loop stays in robot code and is never moved into BananaSim.
- Shared-memory protocol v2 preserves bus identity, keeps SparkFlex distinct from SparkMax, and preserves navX ID. It carries PWM, brake mode, and limit-switch feedback. The extension DLL must be recopied when the protocol version changes.
- Single transport ownership: shared memory preempts WebSocket. While shared memory owns the dispatcher, WebSocket routing/publishing/session reset is gated, and dispatcher access is mutex-protected.
- WebSocket remains a compatibility fallback only, publishing at 50 Hz with deadline scheduling, coalesced sends, and bounded drain.

## Rates

- Plant runs at a constant 1 kHz regardless of transport.
- Outer engine/Jolt/render loop remains 200 Hz.
- WebSocket fallback publish remains 50 Hz. These three rates are distinct; do not conflate plant rate with transport publish rate.

## Device dispatch

- Canonical per-binding dispatcher frame structs feed both WebSocket JSON and shared-memory entries; no encode-to-string-then-reparse round trip.
- `DeviceSlotMap` is the slot-allocation authority; slot layout is not re-derived elsewhere.
- TalonFX plants are driven from Phoenix `motorVoltage` as the applied-voltage contract.
- CANcoder feedback is quantized to real 4096 ticks/turn, with an isolated, documented Phoenix-sim magnet-offset compensation model, normalized offsets, and boundary tests. Residual risk: the compensation threshold is modeled inside the verified interval; positive/inverted/unnormalized offset behavior is extrapolated by symmetry and a future Phoenix sim fix could require revisiting it.

## Sensors and mechanisms

- Single IMU gyro producer, fed plant orientation. No assembler overwrite of gyro fields; accel/quaternion/yaw come from one producer.
- Explicit rollers only. Implicit roller synthesis paths are removed.
- Current residual: Flywheel, Funnel, and BackIntake still lack explicit rollers in the sidecar and will warn/lose roller contact until explicit rollers are added by the sidecar owner.
- `RobotSpawner` legacy path and its fallbacks/hardcoded defaults are removed.

## Validation and robot selection

- Fail-closed validation: contradictory fields and unknown devices are rejected with diagnostics instead of silent fallbacks/inference or compatibility shims.
- Robot selection is via `--robot` / `--manifest` / `--sidecar`, environment, `banana_sim.cfg`, or discovery. No hardcoded Robot Comp 2 identity; with multiple complete robots, no-arg launch requires selection.

## Playground

- Playground uses shared `RobotSession` orchestration with shared-memory and e-stop parity, and parity ground/ball registration with Main.
- Residual: Playground visual duplication remains; do not treat visual/contact bypass items as proven complete from session parity alone.

## Verification state at baseline

- Windows Release exe and DLL builds succeeded at Dev `5721dd3`.
- Robot-code retest of this baseline, including teleop stick-release settling and Driver Station disable stopping steering/modules, was still pending when this baseline was written.
