#pragma once
#include <algorithm>
#include <cctype>
#include <string>

namespace FRCBananaSim::Game
{
    enum class ControllerControl : int
    {
        None = 0,
        LeftTrigger,
        RightTrigger,
        LeftBumperOrGrip,
        RightBumperOrGrip,
        ButtonA,         // Gamepad A / Oculus Right A
        ButtonB,         // Gamepad B / Oculus Right B
        ButtonX,         // Gamepad X / Oculus Left X
        ButtonY,         // Gamepad Y / Oculus Left Y
        LeftStickClick,  // Gamepad L3 / Oculus Left Thumbstick Click
        RightStickClick, // Gamepad R3 / Oculus Right Thumbstick Click
        MenuOrStart,     // Gamepad Start / Oculus Left Menu
        Back,            // Gamepad Back
        DpadUp,
        DpadDown,
        DpadLeft,
        DpadRight,
        Count
    };

    inline const char* ControllerControlId(ControllerControl c)
    {
        switch (c)
        {
        case ControllerControl::LeftTrigger: return "lt";
        case ControllerControl::RightTrigger: return "rt";
        case ControllerControl::LeftBumperOrGrip: return "lb_lgrip";
        case ControllerControl::RightBumperOrGrip: return "rb_rgrip";
        case ControllerControl::ButtonA: return "a";
        case ControllerControl::ButtonB: return "b";
        case ControllerControl::ButtonX: return "x";
        case ControllerControl::ButtonY: return "y";
        case ControllerControl::LeftStickClick: return "l3";
        case ControllerControl::RightStickClick: return "r3";
        case ControllerControl::MenuOrStart: return "start";
        case ControllerControl::Back: return "back";
        case ControllerControl::DpadUp: return "dpad_up";
        case ControllerControl::DpadDown: return "dpad_down";
        case ControllerControl::DpadLeft: return "dpad_left";
        case ControllerControl::DpadRight: return "dpad_right";
        default: return "none";
        }
    }

    inline ControllerControl ParseControllerControl(const std::string& raw,
                                                    ControllerControl fallback)
    {
        std::string v = raw;
        std::transform(v.begin(), v.end(), v.begin(),
            [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        for (int i = 0; i < static_cast<int>(ControllerControl::Count); ++i)
        {
            const auto cc = static_cast<ControllerControl>(i);
            if (v == ControllerControlId(cc)) return cc;
        }
        return fallback;
    }

    inline const char* ControllerControlDisplayName(ControllerControl c)
    {
        switch (c)
        {
        case ControllerControl::LeftTrigger: return "LT / L-Trigger";
        case ControllerControl::RightTrigger: return "RT / R-Trigger";
        case ControllerControl::LeftBumperOrGrip: return "LB / L-Grip";
        case ControllerControl::RightBumperOrGrip: return "RB / R-Grip";
        case ControllerControl::ButtonA: return "A (Oculus R-A)";
        case ControllerControl::ButtonB: return "B (Oculus R-B)";
        case ControllerControl::ButtonX: return "X (Oculus L-X)";
        case ControllerControl::ButtonY: return "Y (Oculus L-Y)";
        case ControllerControl::LeftStickClick: return "L3 / L-Stick Click";
        case ControllerControl::RightStickClick: return "R3 / R-Stick Click";
        case ControllerControl::MenuOrStart: return "Start / L-Menu";
        case ControllerControl::Back: return "Back / Select";
        case ControllerControl::DpadUp: return "D-Pad Up";
        case ControllerControl::DpadDown: return "D-Pad Down";
        case ControllerControl::DpadLeft: return "D-Pad Left";
        case ControllerControl::DpadRight: return "D-Pad Right";
        default: return "Unbound";
        }
    }

    // Player settings persisted next to BananaGame.exe
    // (banana_game_settings.txt in the bundle folder; GameApp owns
    // the file IO, this header owns the format so it can be tested
    // without a window). Plain key=value lines: hand-editable, and a
    // corrupt or partial file falls back per-key to the defaults
    // instead of failing the launch.
    struct GameSettings
    {
        // Quality menu index: 0 Low, 1 Medium, 2 High, 3 Ultra.
        int qualityIndex = 1;
        bool fieldCentric = true; // plan Q5: field-centric default
        int cameraIndex = 4;      // follow blue-to-red (GameCameras)
        bool vrEnabled = false;
        bool vrSeated = false;

        // Configurable keyboard bindings (GLFW key codes, -1 = unbound)
        int keyForward = 87;          // W
        int keyBackward = 83;         // S
        int keyStrafeLeft = 65;       // A
        int keyStrafeRight = 68;      // D
        int keyRotateLeft = 263;      // Left Arrow
        int keyRotateRight = 262;     // Right Arrow
        int keyIntake = 340;          // Left Shift
        int keyShoot = 32;            // Space
        int keyLiftIntake = 69;       // E
        int keyFeedBall = 70;         // F
        int keyToggleDriveFrame = 67; // C
        int keyCycleCameraNext = 86;  // V
        int keyCycleCameraPrev = -1;  // Unbound
        int keyPause = 256;           // Escape
        int keyRestart = 82;          // R
        int keyToggleDebug = 292;     // F3
        int keyConfirm = 257;         // Enter

        // Configurable controller / Oculus Touch bindings
        ControllerControl ctrlIntake = ControllerControl::LeftTrigger;
        ControllerControl ctrlShoot = ControllerControl::RightTrigger;
        ControllerControl ctrlAltShoot = ControllerControl::ButtonA;
        ControllerControl ctrlLiftIntake = ControllerControl::ButtonB;
        ControllerControl ctrlFeedBall = ControllerControl::ButtonX;
        ControllerControl ctrlToggleDriveFrame = ControllerControl::ButtonY;
        ControllerControl ctrlCycleCameraNext = ControllerControl::RightBumperOrGrip;
        ControllerControl ctrlCycleCameraPrev = ControllerControl::LeftBumperOrGrip;
        ControllerControl ctrlPause = ControllerControl::MenuOrStart;
        ControllerControl ctrlRestart = ControllerControl::Back;
        ControllerControl ctrlRecenterVr = ControllerControl::RightStickClick;
        ControllerControl ctrlConfirm = ControllerControl::ButtonA;

        // Controller stick & sensitivity options
        bool ctrlSwapSticks = false;
        bool ctrlInvertForward = false;
        bool ctrlInvertStrafe = false;
        bool ctrlInvertRotate = false;
        double ctrlDeadband = 0.12;
        double ctrlTriggerThreshold = 0.30;

        void ResetKeyboardDefaults()
        {
            keyForward = 87;
            keyBackward = 83;
            keyStrafeLeft = 65;
            keyStrafeRight = 68;
            keyRotateLeft = 263;
            keyRotateRight = 262;
            keyIntake = 340;
            keyShoot = 32;
            keyLiftIntake = 69;
            keyFeedBall = 70;
            keyToggleDriveFrame = 67;
            keyCycleCameraNext = 86;
            keyCycleCameraPrev = -1;
            keyPause = 256;
            keyRestart = 82;
            keyToggleDebug = 292;
            keyConfirm = 257;
        }

        void ResetControllerDefaults()
        {
            ctrlIntake = ControllerControl::LeftTrigger;
            ctrlShoot = ControllerControl::RightTrigger;
            ctrlAltShoot = ControllerControl::ButtonA;
            ctrlLiftIntake = ControllerControl::ButtonB;
            ctrlFeedBall = ControllerControl::ButtonX;
            ctrlToggleDriveFrame = ControllerControl::ButtonY;
            ctrlCycleCameraNext = ControllerControl::RightBumperOrGrip;
            ctrlCycleCameraPrev = ControllerControl::LeftBumperOrGrip;
            ctrlPause = ControllerControl::MenuOrStart;
            ctrlRestart = ControllerControl::Back;
            ctrlRecenterVr = ControllerControl::RightStickClick;
            ctrlConfirm = ControllerControl::ButtonA;
            ctrlSwapSticks = false;
            ctrlInvertForward = false;
            ctrlInvertStrafe = false;
            ctrlInvertRotate = false;
            ctrlDeadband = 0.12;
            ctrlTriggerThreshold = 0.30;
        }

        void Clamp()
        {
            qualityIndex = std::clamp(qualityIndex, 0, 3);
            cameraIndex = std::clamp(cameraIndex, 0, 4);
            ctrlDeadband = std::clamp(ctrlDeadband, 0.02, 0.45);
            ctrlTriggerThreshold = std::clamp(ctrlTriggerThreshold, 0.10, 0.90);
        }
    };

    inline std::string SerializeGameSettings(const GameSettings& s)
    {
        GameSettings clamped = s;
        clamped.Clamp();
        std::string out =
            "# BananaGame settings (saved next to BananaGame.exe)\n"
            "# quality: 0=Low 1=Medium 2=High 3=Ultra\n";
        out += "quality=" + std::to_string(clamped.qualityIndex) + "\n";
        out += std::string("field_centric=") +
               (clamped.fieldCentric ? "1" : "0") + "\n";
        out += "camera=" + std::to_string(clamped.cameraIndex) + "\n";
        out += std::string("vr_enabled=") + (clamped.vrEnabled ? "1" : "0") + "\n";
        out += std::string("vr_seated=") + (clamped.vrSeated ? "1" : "0") + "\n";

        out += "key_forward=" + std::to_string(clamped.keyForward) + "\n";
        out += "key_backward=" + std::to_string(clamped.keyBackward) + "\n";
        out += "key_strafe_left=" + std::to_string(clamped.keyStrafeLeft) + "\n";
        out += "key_strafe_right=" + std::to_string(clamped.keyStrafeRight) + "\n";
        out += "key_rotate_left=" + std::to_string(clamped.keyRotateLeft) + "\n";
        out += "key_rotate_right=" + std::to_string(clamped.keyRotateRight) + "\n";
        out += "key_intake=" + std::to_string(clamped.keyIntake) + "\n";
        out += "key_shoot=" + std::to_string(clamped.keyShoot) + "\n";
        out += "key_lift_intake=" + std::to_string(clamped.keyLiftIntake) + "\n";
        out += "key_feed_ball=" + std::to_string(clamped.keyFeedBall) + "\n";
        out += "key_toggle_drive_frame=" + std::to_string(clamped.keyToggleDriveFrame) + "\n";
        out += "key_cycle_camera_next=" + std::to_string(clamped.keyCycleCameraNext) + "\n";
        out += "key_cycle_camera_prev=" + std::to_string(clamped.keyCycleCameraPrev) + "\n";
        out += "key_pause=" + std::to_string(clamped.keyPause) + "\n";
        out += "key_restart=" + std::to_string(clamped.keyRestart) + "\n";
        out += "key_toggle_debug=" + std::to_string(clamped.keyToggleDebug) + "\n";
        out += "key_confirm=" + std::to_string(clamped.keyConfirm) + "\n";

        out += std::string("ctrl_intake=") + ControllerControlId(clamped.ctrlIntake) + "\n";
        out += std::string("ctrl_shoot=") + ControllerControlId(clamped.ctrlShoot) + "\n";
        out += std::string("ctrl_alt_shoot=") + ControllerControlId(clamped.ctrlAltShoot) + "\n";
        out += std::string("ctrl_lift_intake=") + ControllerControlId(clamped.ctrlLiftIntake) + "\n";
        out += std::string("ctrl_feed_ball=") + ControllerControlId(clamped.ctrlFeedBall) + "\n";
        out += std::string("ctrl_toggle_drive_frame=") + ControllerControlId(clamped.ctrlToggleDriveFrame) + "\n";
        out += std::string("ctrl_cycle_camera_next=") + ControllerControlId(clamped.ctrlCycleCameraNext) + "\n";
        out += std::string("ctrl_cycle_camera_prev=") + ControllerControlId(clamped.ctrlCycleCameraPrev) + "\n";
        out += std::string("ctrl_pause=") + ControllerControlId(clamped.ctrlPause) + "\n";
        out += std::string("ctrl_restart=") + ControllerControlId(clamped.ctrlRestart) + "\n";
        out += std::string("ctrl_recenter_vr=") + ControllerControlId(clamped.ctrlRecenterVr) + "\n";
        out += std::string("ctrl_confirm=") + ControllerControlId(clamped.ctrlConfirm) + "\n";
        out += std::string("ctrl_swap_sticks=") + (clamped.ctrlSwapSticks ? "1" : "0") + "\n";
        out += std::string("ctrl_invert_forward=") + (clamped.ctrlInvertForward ? "1" : "0") + "\n";
        out += std::string("ctrl_invert_strafe=") + (clamped.ctrlInvertStrafe ? "1" : "0") + "\n";
        out += std::string("ctrl_invert_rotate=") + (clamped.ctrlInvertRotate ? "1" : "0") + "\n";
        out += "ctrl_deadband=" + std::to_string(clamped.ctrlDeadband) + "\n";
        out += "ctrl_trigger_threshold=" + std::to_string(clamped.ctrlTriggerThreshold) + "\n";
        return out;
    }

    // Parse key=value text over the defaults. Unknown keys and
    // malformed values are ignored (that key keeps its default);
    // out-of-range numbers clamp. Never fails.
    inline GameSettings ParseGameSettings(const std::string& text)
    {
        GameSettings s;
        auto trim = [](std::string v)
        {
            const auto first = v.find_first_not_of(" \t\r\n");
            if (first == std::string::npos) return std::string();
            const auto last = v.find_last_not_of(" \t\r\n");
            return v.substr(first, last - first + 1);
        };
        auto lower = [](std::string v)
        {
            std::transform(v.begin(), v.end(), v.begin(),
                [](unsigned char ch)
                { return static_cast<char>(std::tolower(ch)); });
            return v;
        };
        auto parseInt = [](const std::string& v, int& out)
        {
            try
            {
                size_t used = 0;
                const int value = std::stoi(v, &used);
                if (used != v.size()) return false;
                out = value;
                return true;
            }
            catch (...) { return false; }
        };
        auto parseDouble = [](const std::string& v, double& out)
        {
            try
            {
                size_t used = 0;
                const double value = std::stod(v, &used);
                if (used != v.size()) return false;
                out = value;
                return true;
            }
            catch (...) { return false; }
        };
        auto parseBool = [&](const std::string& raw, bool& out)
        {
            const std::string v = lower(raw);
            if (v == "1" || v == "true") { out = true; return true; }
            if (v == "0" || v == "false") { out = false; return true; }
            return false;
        };

        size_t pos = 0;
        while (pos <= text.size())
        {
            const size_t eol = text.find('\n', pos);
            const std::string line = trim(text.substr(
                pos, eol == std::string::npos ? std::string::npos
                                              : eol - pos));
            pos = eol == std::string::npos ? text.size() + 1 : eol + 1;
            if (line.empty() || line[0] == '#') continue;
            const size_t eq = line.find('=');
            if (eq == std::string::npos) continue;
            const std::string key = lower(trim(line.substr(0, eq)));
            const std::string value = trim(line.substr(eq + 1));
            int number = 0;
            double dval = 0.0;
            if (key == "quality" && parseInt(value, number)) s.qualityIndex = number;
            else if (key == "camera" && parseInt(value, number)) s.cameraIndex = number;
            else if (key == "field_centric") parseBool(value, s.fieldCentric);
            else if (key == "vr_enabled") parseBool(value, s.vrEnabled);
            else if (key == "vr_seated") parseBool(value, s.vrSeated);
            else if (key == "key_forward" && parseInt(value, number)) s.keyForward = number;
            else if (key == "key_backward" && parseInt(value, number)) s.keyBackward = number;
            else if (key == "key_strafe_left" && parseInt(value, number)) s.keyStrafeLeft = number;
            else if (key == "key_strafe_right" && parseInt(value, number)) s.keyStrafeRight = number;
            else if (key == "key_rotate_left" && parseInt(value, number)) s.keyRotateLeft = number;
            else if (key == "key_rotate_right" && parseInt(value, number)) s.keyRotateRight = number;
            else if (key == "key_intake" && parseInt(value, number)) s.keyIntake = number;
            else if (key == "key_shoot" && parseInt(value, number)) s.keyShoot = number;
            else if (key == "key_lift_intake" && parseInt(value, number)) s.keyLiftIntake = number;
            else if (key == "key_feed_ball" && parseInt(value, number)) s.keyFeedBall = number;
            else if (key == "key_toggle_drive_frame" && parseInt(value, number)) s.keyToggleDriveFrame = number;
            else if (key == "key_cycle_camera_next" && parseInt(value, number)) s.keyCycleCameraNext = number;
            else if (key == "key_cycle_camera_prev" && parseInt(value, number)) s.keyCycleCameraPrev = number;
            else if (key == "key_pause" && parseInt(value, number)) s.keyPause = number;
            else if (key == "key_restart" && parseInt(value, number)) s.keyRestart = number;
            else if (key == "key_toggle_debug" && parseInt(value, number)) s.keyToggleDebug = number;
            else if (key == "key_confirm" && parseInt(value, number)) s.keyConfirm = number;
            else if (key == "ctrl_intake") s.ctrlIntake = ParseControllerControl(value, s.ctrlIntake);
            else if (key == "ctrl_shoot") s.ctrlShoot = ParseControllerControl(value, s.ctrlShoot);
            else if (key == "ctrl_alt_shoot") s.ctrlAltShoot = ParseControllerControl(value, s.ctrlAltShoot);
            else if (key == "ctrl_lift_intake") s.ctrlLiftIntake = ParseControllerControl(value, s.ctrlLiftIntake);
            else if (key == "ctrl_feed_ball") s.ctrlFeedBall = ParseControllerControl(value, s.ctrlFeedBall);
            else if (key == "ctrl_toggle_drive_frame") s.ctrlToggleDriveFrame = ParseControllerControl(value, s.ctrlToggleDriveFrame);
            else if (key == "ctrl_cycle_camera_next") s.ctrlCycleCameraNext = ParseControllerControl(value, s.ctrlCycleCameraNext);
            else if (key == "ctrl_cycle_camera_prev") s.ctrlCycleCameraPrev = ParseControllerControl(value, s.ctrlCycleCameraPrev);
            else if (key == "ctrl_pause") s.ctrlPause = ParseControllerControl(value, s.ctrlPause);
            else if (key == "ctrl_restart") s.ctrlRestart = ParseControllerControl(value, s.ctrlRestart);
            else if (key == "ctrl_recenter_vr") s.ctrlRecenterVr = ParseControllerControl(value, s.ctrlRecenterVr);
            else if (key == "ctrl_confirm") s.ctrlConfirm = ParseControllerControl(value, s.ctrlConfirm);
            else if (key == "ctrl_swap_sticks") parseBool(value, s.ctrlSwapSticks);
            else if (key == "ctrl_invert_forward") parseBool(value, s.ctrlInvertForward);
            else if (key == "ctrl_invert_strafe") parseBool(value, s.ctrlInvertStrafe);
            else if (key == "ctrl_invert_rotate") parseBool(value, s.ctrlInvertRotate);
            else if (key == "ctrl_deadband" && parseDouble(value, dval)) s.ctrlDeadband = dval;
            else if (key == "ctrl_trigger_threshold" && parseDouble(value, dval)) s.ctrlTriggerThreshold = dval;
        }
        s.Clamp();
        return s;
    }
}
