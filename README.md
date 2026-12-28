# BananaGame 🍌

A standalone 3D **FIRST Robotics Competition (FRC)** driver & shooter game powered by **Jolt Physics** and OpenGL — play solo matches on the Blue alliance against the match clock, practice driving and intaking, or step into the driver station in **Oculus / Meta Quest VR**.

---

## 🎮 How to Play

1. Download **`BananaGame.exe`** from the GitHub Release assets.
2. Double-click **`BananaGame.exe`** from any folder — all baked robot and field assets are embedded directly inside the standalone `.exe` (no extra folders or installs required).
3. Click **Play** to start a solo match (you can also customize **Controls**, pick graphics **Quality**, or click **Enter VR Headset** before playing).

> **Note**: Settings and custom keybinds are saved automatically to `banana_game_settings.txt` next to `BananaGame.exe`.

---

## 🕹️ Default Controls

All keyboard, gamepad, and Oculus Touch bindings can be rebound anytime from the **Controls** menu inside the game.

### Keyboard

| Action | Default Key | Notes |
| :--- | :--- | :--- |
| Drive Forward / Back | **`W`** / **`S`** | Field-centric by default |
| Strafe Left / Right | **`A`** / **`D`** | Field-centric by default |
| Rotate Left / Right | **`Left`** / **`Right Arrow`** | Turns chassis CCW / CW |
| Intake Balls | **`Left Shift`** | Deploys intake, spins rollers & hopper basket |
| Shoot | **`Space`** | Auto-aims turret & adjusts hood/flywheel speed by distance |
| Lift / Fold Intake | **`E`** | Raises intake pivot |
| Feed Spawner Ball | **`F`** | Releases a ball from the field spawner |
| Toggle Drive Frame | **`C`** | Switches between **Field-Centric** and **Robot-Centric** |
| Cycle Camera | **`V`** (or **`1`**–**`5`**) | Driver Station 1–3, Follow Red→Blue, Follow Blue→Red |
| Pause / Back | **`Esc`** | Opens Pause menu |
| Restart Match | **`R`** | Resets robot & field for a fresh countdown |
| Confirm | **`Enter`** | Menu confirm |
| Debug HUD | **`F3`** | Toggles telemetry/debug overlay |

### Gamepad & Oculus Touch (VR)

| Action | Default Binding | Notes |
| :--- | :--- | :--- |
| Drive / Strafe | **Left Stick** | Swerve translation |
| Rotate | **Right Stick** | Swerve yaw |
| Intake Balls | **`LT` / Left Trigger** | Deploys intake & runs rollers |
| Shoot | **`RT` / Right Trigger** (or **`A` / Oculus R-A**) | Shoots even while turret is tracking |
| Lift / Fold Intake | **`B` / Oculus R-B** | Raises intake pivot |
| Feed Spawner Ball | **`X` / Oculus L-X** | Releases a ball from the field spawner |
| Toggle Drive Frame | **`Y` / Oculus L-Y** | Field-Centric vs. Robot-Centric |
| Cycle Camera | **`RB` / `LB`** (**Right / Left Grip**) | Next / previous camera view |
| Recenter VR View | **`R3` / Right Stick Click** | Recenters OpenXR headset pose |
| Pause / Restart | **`Start` (`L-Menu`)** / **`Back` (`Select`)** | Pause menu / match restart |

---

## ⏱️ Match Flow

- **3-2-1 Countdown**: Pre-match countdown with the robot held at your Blue station start pose and 8 preloaded balls.
- **Autonomous**: Driver control is enabled so you can run your own opening cycles.
- **Auto Grace (5s)**: Controls lock out for 5 seconds while in-flight balls settle and score (hubs do not flash after Auto or AutoGrace).
- **Teleop Shifts**: Shift timer and active hub indicator lights track each scoring window and flash at the end of shifts.
- **Post-Match Settlement (3s)**: Controls lock at `0:00` while balls are counted for 3 final seconds before showing your final score.

---

## 🥽 VR Mode (Oculus / Meta Quest PCVR)

- Connect via **Quest Link**, **Air Link**, or **Virtual Desktop** (ensure your OpenXR runtime is active and your GPU is set to High Performance on dual-GPU laptops).
- Launch **`BananaGame.exe`** and click **Enter VR Headset** (or launch with `--vr`, optionally `--vr-seated`).
- Use **`R3` (Right Stick Click)** to recenter your view at any time.

---

## ⚙️ Graphics Quality & Optional Launch Flags

Pick **Low**, **Medium**, **High**, or **Ultra** in the **Quality** menu, or pass optional flags when launching from a terminal:

- `--vr` / `--vr-seated` — Launch directly into OpenXR VR (standing or seated)
- `--quality <0..3>` — Override starting quality tier (`0` Low .. `3` Ultra)
- `--robot <name|dir>` — Load a custom robot pack next to the executable instead of the embedded robot
