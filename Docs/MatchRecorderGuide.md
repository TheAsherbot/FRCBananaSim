# MatchRecorder Guide

> Mirrored with `FRCBananaSim/Source/Tools/MatchRecorder/README.md`. Keep both copies in sync.

**MatchRecorder** is a standalone desktop application that records live matches and drive practice from any robot running `BananaSimRecorder` over `/BananaSim` v3 (NetworkTables 4), renders the robot moving on a 3D field, plots arbitrary channels live, and plays back saved recordings.

## Quick Start

1. **Robot code**: register your mechanisms and `AddBattery()` / `SetPoseSource()` in `BananaSimRecorder` and call `recorder.Update()` in `RobotPeriodic()`.
   - **At an FMS event**: by default `BananaSimRecorder` drops to state-only when FMS is connected. If you want MatchRecorder to record at an event, explicitly opt in inside robot code with `m_recorder.SetStreamOnFms(true)`.
2. **Launch `MatchRecorder.exe`**.
3. **Select Robot Folder & Field Pack**: pick your robot folder (containing `manifest.json` / `sidecar.json`) and a field pack. The field pack choice is remembered per robot folder in `FRCBananaSim/Resources/Config/match_recorder_settings.json` (never written to `sidecar.json`).
4. **Connect**: enter your team number or host (e.g. `127.0.0.1` for desktop sim) and click **Connect**.
5. **Record**: click **Record**.

## Record Gating & Segmentation

MatchRecorder only appends frames when **both** conditions are true:

- The desktop **Record** button is on, **and**
- The robot's `BananaSimRecorder::Update()` is actively running (`IsRobotAlive()`).

If either is false, nothing is recorded.

- **Gaps > 1.0 s** (Record toggled off, `Update()` stopped, or link lost for more than 1.0 s) finalize the current recording. When recordable frames resume, a new recording opens with the same base name and a `_partN` suffix (`_part2`, `_part3`, ...).
- **Gaps <= 1.0 s** stay in the same recording:
  - Brief Wi-Fi drops are automatically back-filled from the robot's rolling ring buffer (`BACKFILL_ROLLING`, newest 1000 frames, rate-limited, disabled when FMS is enabled). Anything evicted before recovery is marked `dropped`.
  - Brief Record-button pauses (< 1.0 s) are marked `paused`.
- Clicking **Save & Split Now** immediately finalizes the active recording and resets the `_partN` series counter.

## Storage Format

Recordings are saved atomically in v3 format (`recording.json` + `frames.csv`, with `"source": "match"`) under:

```text
<robotDir>/match_recordings/<event>_<matchType><matchNum>_<utc>[_partN]/
```

For practice (no FMS match info), the folder is named `practice_<utc>[_partN]`.

Because MatchRecorder uses the exact same v3 recording format as CalibrationConfigurator, any saved match recording folder can also be opened in CalibrationConfigurator for analysis or fitting.

## Live View & Playback

- **3D Field View**: displays the robot puppet using the `Pose` source priority (`SetPoseSource` -> Limelight `botpose` -> swerve odometry -> spawn pose), optional pose trail, grid, shadows, and camera presets (`Follow`, `Field`, `DS Blue`, `DS Red`).
- **Status Bar**: shows recording state (`REC` / `ARMED` / `IDLE`), robot link status, DS mode (`auto` / `teleop` / `test` / `disabled`), FMS match info, match time, and battery voltage.
- **Plots & Mechanism Readout**: channel-picker ImPlot with a configurable rolling window in live mode, plus a per-mechanism channel table.
- **Playback**: click any recording in the **Match Recordings** list (or click **Open Folder...**) to scrub the timeline, play/pause, adjust playback speed (`0.25x`–`4x`), jump to event markers, inspect gaps, and scrub directly by dragging the plot cursor.
