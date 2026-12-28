#include "Game/GameInput.h"
#include "Renderer/Input.h"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace FRCBananaSim::Game
{
    namespace
    {
        // Guarantee GameSettings header-only defaults stay in lockstep with GLFW constants.
        static_assert(GameSettings{}.keyForward == GLFW_KEY_W);
        static_assert(GameSettings{}.keyBackward == GLFW_KEY_S);
        static_assert(GameSettings{}.keyStrafeLeft == GLFW_KEY_A);
        static_assert(GameSettings{}.keyStrafeRight == GLFW_KEY_D);
        static_assert(GameSettings{}.keyRotateLeft == GLFW_KEY_LEFT);
        static_assert(GameSettings{}.keyRotateRight == GLFW_KEY_RIGHT);
        static_assert(GameSettings{}.keyIntake == GLFW_KEY_LEFT_SHIFT);
        static_assert(GameSettings{}.keyShoot == GLFW_KEY_SPACE);
        static_assert(GameSettings{}.keyLiftIntake == GLFW_KEY_E);
        static_assert(GameSettings{}.keyFeedBall == GLFW_KEY_F);
        static_assert(GameSettings{}.keyToggleDriveFrame == GLFW_KEY_C);
        static_assert(GameSettings{}.keyCycleCameraNext == GLFW_KEY_V);
        static_assert(GameSettings{}.keyPause == GLFW_KEY_ESCAPE);
        static_assert(GameSettings{}.keyRestart == GLFW_KEY_R);
        static_assert(GameSettings{}.keyToggleDebug == GLFW_KEY_F3);
        static_assert(GameSettings{}.keyConfirm == GLFW_KEY_ENTER);

        double Deadband(double v, double d)
        {
            if (std::abs(v) < d) return 0.0;
            return (v - std::copysign(d, v)) / std::max(1e-4, 1.0 - d);
        }

        bool Edge(bool now, bool& prev)
        {
            const bool e = now && !prev;
            prev = now;
            return e;
        }

        bool IsKeyBoundDown(const Renderer::Input& input, int key)
        {
            if (key < 0) return false;
            if (input.IsKeyDown(key)) return true;
            if (key == GLFW_KEY_LEFT_SHIFT && input.IsKeyDown(GLFW_KEY_RIGHT_SHIFT)) return true;
            if (key == GLFW_KEY_ENTER && input.IsKeyDown(GLFW_KEY_KP_ENTER)) return true;
            return false;
        }

        bool IsControllerControlActive(
            ControllerControl ctrl,
            const GLFWgamepadstate* pad,
            bool hasPad,
            const VR::VrControllerState* vrLeft,
            const VR::VrControllerState* vrRight,
            float triggerThreshold,
            bool blockVrTriggers)
        {
            if (ctrl == ControllerControl::None) return false;

            const bool vrL = vrLeft && vrLeft->active;
            const bool vrR = vrRight && vrRight->active;

            switch (ctrl)
            {
            case ControllerControl::LeftTrigger:
                return (hasPad && pad->axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER] > triggerThreshold) ||
                       (!blockVrTriggers && vrL && vrLeft->triggerValue > triggerThreshold);
            case ControllerControl::RightTrigger:
                return (hasPad && pad->axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER] > triggerThreshold) ||
                       (!blockVrTriggers && vrR && vrRight->triggerValue > triggerThreshold);
            case ControllerControl::LeftBumperOrGrip:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_LEFT_BUMPER] == GLFW_PRESS) ||
                       (vrL && (vrLeft->gripValue > triggerThreshold || vrLeft->gripPressed));
            case ControllerControl::RightBumperOrGrip:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER] == GLFW_PRESS) ||
                       (vrR && (vrRight->gripValue > triggerThreshold || vrRight->gripPressed));
            case ControllerControl::ButtonA:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_A] == GLFW_PRESS) ||
                       (vrR && vrRight->primaryButton);
            case ControllerControl::ButtonB:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_B] == GLFW_PRESS) ||
                       (vrR && vrRight->secondaryButton);
            case ControllerControl::ButtonX:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_X] == GLFW_PRESS) ||
                       (vrL && vrLeft->primaryButton);
            case ControllerControl::ButtonY:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_Y] == GLFW_PRESS) ||
                       (vrL && vrLeft->secondaryButton);
            case ControllerControl::LeftStickClick:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_LEFT_THUMB] == GLFW_PRESS) ||
                       (vrL && vrLeft->thumbstickClick);
            case ControllerControl::RightStickClick:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_RIGHT_THUMB] == GLFW_PRESS) ||
                       (vrR && vrRight->thumbstickClick);
            case ControllerControl::MenuOrStart:
                return (hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_START] == GLFW_PRESS) ||
                       (vrL && vrLeft->menuButton);
            case ControllerControl::Back:
                return hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_BACK] == GLFW_PRESS;
            case ControllerControl::DpadUp:
                return hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_DPAD_UP] == GLFW_PRESS;
            case ControllerControl::DpadDown:
                return hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_DPAD_DOWN] == GLFW_PRESS;
            case ControllerControl::DpadLeft:
                return hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_DPAD_LEFT] == GLFW_PRESS;
            case ControllerControl::DpadRight:
                return hasPad && pad->buttons[GLFW_GAMEPAD_BUTTON_DPAD_RIGHT] == GLFW_PRESS;
            default:
                return false;
            }
        }
    } // namespace

    GameActions GameInput::Poll(
        const Renderer::Input& input,
        GLFWwindow* window,
        const GameSettings& settings,
        const VR::VrControllerState* vrLeft,
        const VR::VrControllerState* vrRight,
        bool blockVrTriggersForUi)
    {
        (void)window;
        GameActions a;
        const float trigThresh = static_cast<float>(std::clamp(settings.ctrlTriggerThreshold, 0.10, 0.90));
        const double db = std::clamp(settings.ctrlDeadband, 0.02, 0.45);

        a.driveForward = (IsKeyBoundDown(input, settings.keyForward) ? 1.0 : 0.0) -
                         (IsKeyBoundDown(input, settings.keyBackward) ? 1.0 : 0.0);
        a.driveLeft = (IsKeyBoundDown(input, settings.keyStrafeLeft) ? 1.0 : 0.0) -
                      (IsKeyBoundDown(input, settings.keyStrafeRight) ? 1.0 : 0.0);
        a.rotate = (IsKeyBoundDown(input, settings.keyRotateLeft) ? 1.0 : 0.0) -
                   (IsKeyBoundDown(input, settings.keyRotateRight) ? 1.0 : 0.0);
        a.intake = IsKeyBoundDown(input, settings.keyIntake);
        a.shoot = IsKeyBoundDown(input, settings.keyShoot);
        a.liftIntake = IsKeyBoundDown(input, settings.keyLiftIntake);

        bool toggle = IsKeyBoundDown(input, settings.keyToggleDriveFrame);
        bool pause = IsKeyBoundDown(input, settings.keyPause);
        bool restart = IsKeyBoundDown(input, settings.keyRestart);
        bool cycleNext = IsKeyBoundDown(input, settings.keyCycleCameraNext);
        bool cyclePrev = IsKeyBoundDown(input, settings.keyCycleCameraPrev);
        bool feed = IsKeyBoundDown(input, settings.keyFeedBall);
        bool debug = IsKeyBoundDown(input, settings.keyToggleDebug);
        bool confirm = IsKeyBoundDown(input, settings.keyConfirm);
        bool recenter = false;

        static constexpr int kCameraKeys[5] = {
            GLFW_KEY_1, GLFW_KEY_2, GLFW_KEY_3, GLFW_KEY_4, GLFW_KEY_5
        };
        for (int i = 0; i < 5; ++i)
        {
            if (Edge(input.IsKeyDown(kCameraKeys[i]), m_prevCameraKey[i]))
                a.cameraSelect = i;
        }

        GLFWgamepadstate pad{};
        bool hasPad = false;
        for (int jid = GLFW_JOYSTICK_1; jid <= GLFW_JOYSTICK_LAST; ++jid)
        {
            if (glfwJoystickIsGamepad(jid) && glfwGetGamepadState(jid, &pad))
            {
                hasPad = true;
                a.controllerConnected = true;
                break;
            }
        }

        const bool hasVrCtrl = (vrLeft && vrLeft->active) || (vrRight && vrRight->active);
        if (hasVrCtrl) a.vrControllerConnected = true;

        if (hasPad || hasVrCtrl)
        {
            double lx = 0.0, ly = 0.0, rx = 0.0, ry = 0.0;
            if (hasPad)
            {
                lx += pad.axes[GLFW_GAMEPAD_AXIS_LEFT_X];
                ly += -pad.axes[GLFW_GAMEPAD_AXIS_LEFT_Y];  // GLFW up is -1 -> +1 forward
                rx += pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_X];
                ry += -pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_Y];
            }
            if (vrLeft && vrLeft->active)
            {
                lx += vrLeft->thumbstick.x;
                ly += vrLeft->thumbstick.y; // OpenXR up is +1
            }
            if (vrRight && vrRight->active)
            {
                rx += vrRight->thumbstick.x;
                ry += vrRight->thumbstick.y;
            }
            lx = std::clamp(lx, -1.0, 1.0);
            ly = std::clamp(ly, -1.0, 1.0);
            rx = std::clamp(rx, -1.0, 1.0);
            ry = std::clamp(ry, -1.0, 1.0);

            const double moveX = settings.ctrlSwapSticks ? rx : lx;
            const double moveY = settings.ctrlSwapSticks ? ry : ly;
            const double rotX = settings.ctrlSwapSticks ? lx : rx;

            double fwd = Deadband(moveY, db);
            double left = Deadband(-moveX, db); // right=+X -> left=-moveX
            double rot = Deadband(-rotX, db);   // right=+X -> CCW=-rotX
            if (settings.ctrlInvertForward) fwd = -fwd;
            if (settings.ctrlInvertStrafe) left = -left;
            if (settings.ctrlInvertRotate) rot = -rot;

            a.driveForward += fwd;
            a.driveLeft += left;
            a.rotate += rot;

            auto checkBtn = [&](ControllerControl cc) -> bool {
                return IsControllerControlActive(cc, &pad, hasPad, vrLeft, vrRight, trigThresh, blockVrTriggersForUi);
            };
            a.intake = a.intake || checkBtn(settings.ctrlIntake);
            a.shoot = a.shoot || checkBtn(settings.ctrlShoot) || checkBtn(settings.ctrlAltShoot);
            a.liftIntake = a.liftIntake || checkBtn(settings.ctrlLiftIntake);
            feed = feed || checkBtn(settings.ctrlFeedBall);
            toggle = toggle || checkBtn(settings.ctrlToggleDriveFrame);
            pause = pause || checkBtn(settings.ctrlPause);
            restart = restart || checkBtn(settings.ctrlRestart);
            cycleNext = cycleNext || checkBtn(settings.ctrlCycleCameraNext);
            cyclePrev = cyclePrev || checkBtn(settings.ctrlCycleCameraPrev);
            confirm = confirm || (!blockVrTriggersForUi && checkBtn(settings.ctrlConfirm));
            recenter = recenter || checkBtn(settings.ctrlRecenterVr);
        }

        a.driveForward = std::clamp(a.driveForward, -1.0, 1.0);
        a.driveLeft = std::clamp(a.driveLeft, -1.0, 1.0);
        a.rotate = std::clamp(a.rotate, -1.0, 1.0);
        a.toggleDriveFrame = Edge(toggle, m_prevToggle);
        a.pause = Edge(pause, m_prevPause);
        a.restart = Edge(restart, m_prevRestart);
        if (Edge(cycleNext, m_prevCycleNext)) a.cycleCamera = 1;
        if (Edge(cyclePrev, m_prevCyclePrev)) a.cycleCamera = -1;
        a.feedBall = Edge(feed, m_prevFeed);
        a.toggleDebug = Edge(debug, m_prevDebug);
        a.confirm = Edge(confirm, m_prevConfirm);
        a.recenterVr = Edge(recenter, m_prevRecenterVr);
        return a;
    }

    bool GameInput::CaptureNextKey(const Renderer::Input& input, int& outKey, bool& outCanceled)
    {
        outCanceled = false;
        if (input.WasKeyPressed(GLFW_KEY_ESCAPE))
        {
            outCanceled = true;
            return true;
        }
        if (input.WasKeyPressed(GLFW_KEY_DELETE) || input.WasKeyPressed(GLFW_KEY_BACKSPACE))
        {
            outKey = -1;
            return true;
        }
        static constexpr int kCandidateKeys[] = {
            GLFW_KEY_SPACE, GLFW_KEY_APOSTROPHE, GLFW_KEY_COMMA, GLFW_KEY_MINUS, GLFW_KEY_PERIOD, GLFW_KEY_SLASH,
            GLFW_KEY_0, GLFW_KEY_1, GLFW_KEY_2, GLFW_KEY_3, GLFW_KEY_4, GLFW_KEY_5, GLFW_KEY_6, GLFW_KEY_7, GLFW_KEY_8, GLFW_KEY_9,
            GLFW_KEY_SEMICOLON, GLFW_KEY_EQUAL,
            GLFW_KEY_A, GLFW_KEY_B, GLFW_KEY_C, GLFW_KEY_D, GLFW_KEY_E, GLFW_KEY_F, GLFW_KEY_G, GLFW_KEY_H,
            GLFW_KEY_I, GLFW_KEY_J, GLFW_KEY_K, GLFW_KEY_L, GLFW_KEY_M, GLFW_KEY_N, GLFW_KEY_O, GLFW_KEY_P,
            GLFW_KEY_Q, GLFW_KEY_R, GLFW_KEY_S, GLFW_KEY_T, GLFW_KEY_U, GLFW_KEY_V, GLFW_KEY_W, GLFW_KEY_X,
            GLFW_KEY_Y, GLFW_KEY_Z,
            GLFW_KEY_LEFT_BRACKET, GLFW_KEY_BACKSLASH, GLFW_KEY_RIGHT_BRACKET, GLFW_KEY_GRAVE_ACCENT,
            GLFW_KEY_ENTER, GLFW_KEY_TAB,
            GLFW_KEY_RIGHT, GLFW_KEY_LEFT, GLFW_KEY_DOWN, GLFW_KEY_UP,
            GLFW_KEY_PAGE_UP, GLFW_KEY_PAGE_DOWN, GLFW_KEY_HOME, GLFW_KEY_END, GLFW_KEY_INSERT,
            GLFW_KEY_F1, GLFW_KEY_F2, GLFW_KEY_F3, GLFW_KEY_F4, GLFW_KEY_F5, GLFW_KEY_F6,
            GLFW_KEY_F7, GLFW_KEY_F8, GLFW_KEY_F9, GLFW_KEY_F10, GLFW_KEY_F11, GLFW_KEY_F12,
            GLFW_KEY_LEFT_SHIFT, GLFW_KEY_LEFT_CONTROL, GLFW_KEY_LEFT_ALT,
            GLFW_KEY_RIGHT_SHIFT, GLFW_KEY_RIGHT_CONTROL, GLFW_KEY_RIGHT_ALT
        };
        for (int key : kCandidateKeys)
        {
            if (input.WasKeyPressed(key))
            {
                outKey = key;
                return true;
            }
        }
        return false;
    }

    bool GameInput::CaptureNextControllerControl(
        const VR::VrControllerState* vrLeft,
        const VR::VrControllerState* vrRight,
        double triggerThreshold,
        ControllerControl& outCtrl,
        bool& outClear,
        const Renderer::Input& input)
    {
        outClear = false;
        if (input.WasKeyPressed(GLFW_KEY_DELETE) || input.WasKeyPressed(GLFW_KEY_BACKSPACE))
        {
            outCtrl = ControllerControl::None;
            outClear = true;
            return true;
        }

        GLFWgamepadstate pad{};
        bool hasPad = false;
        for (int jid = GLFW_JOYSTICK_1; jid <= GLFW_JOYSTICK_LAST; ++jid)
        {
            if (glfwJoystickIsGamepad(jid) && glfwGetGamepadState(jid, &pad))
            {
                hasPad = true;
                break;
            }
        }
        const float trigThresh = static_cast<float>(std::clamp(triggerThreshold, 0.10, 0.90));
        for (int i = 1; i < static_cast<int>(ControllerControl::Count); ++i)
        {
            const auto cc = static_cast<ControllerControl>(i);
            const bool now = IsControllerControlActive(cc, &pad, hasPad, vrLeft, vrRight, trigThresh, false);
            const bool rising = now && !m_prevCaptureCtrl[i];
            m_prevCaptureCtrl[i] = now;
            if (rising)
            {
                outCtrl = cc;
                return true;
            }
        }
        return false;
    }

    const char* GameInput::KeyDisplayName(int glfwKey)
    {
        if (glfwKey < 0) return "Unbound";
        switch (glfwKey)
        {
        case GLFW_KEY_SPACE: return "Space";
        case GLFW_KEY_LEFT_SHIFT: return "Left Shift";
        case GLFW_KEY_RIGHT_SHIFT: return "Right Shift";
        case GLFW_KEY_LEFT_CONTROL: return "Left Ctrl";
        case GLFW_KEY_RIGHT_CONTROL: return "Right Ctrl";
        case GLFW_KEY_LEFT_ALT: return "Left Alt";
        case GLFW_KEY_RIGHT_ALT: return "Right Alt";
        case GLFW_KEY_TAB: return "Tab";
        case GLFW_KEY_ENTER: return "Enter";
        case GLFW_KEY_KP_ENTER: return "Numpad Enter";
        case GLFW_KEY_ESCAPE: return "Esc";
        case GLFW_KEY_LEFT: return "Left Arrow";
        case GLFW_KEY_RIGHT: return "Right Arrow";
        case GLFW_KEY_UP: return "Up Arrow";
        case GLFW_KEY_DOWN: return "Down Arrow";
        case GLFW_KEY_PAGE_UP: return "Page Up";
        case GLFW_KEY_PAGE_DOWN: return "Page Down";
        case GLFW_KEY_HOME: return "Home";
        case GLFW_KEY_END: return "End";
        case GLFW_KEY_INSERT: return "Insert";
        case GLFW_KEY_F1: return "F1";
        case GLFW_KEY_F2: return "F2";
        case GLFW_KEY_F3: return "F3";
        case GLFW_KEY_F4: return "F4";
        case GLFW_KEY_F5: return "F5";
        case GLFW_KEY_F6: return "F6";
        case GLFW_KEY_F7: return "F7";
        case GLFW_KEY_F8: return "F8";
        case GLFW_KEY_F9: return "F9";
        case GLFW_KEY_F10: return "F10";
        case GLFW_KEY_F11: return "F11";
        case GLFW_KEY_F12: return "F12";
        default: break;
        }
        static thread_local char buf[8];
        if (glfwKey >= GLFW_KEY_A && glfwKey <= GLFW_KEY_Z)
        {
            std::snprintf(buf, sizeof(buf), "%c", static_cast<char>(glfwKey));
            return buf;
        }
        if (glfwKey >= GLFW_KEY_0 && glfwKey <= GLFW_KEY_9)
        {
            std::snprintf(buf, sizeof(buf), "%c", static_cast<char>(glfwKey));
            return buf;
        }
        if (const char* name = glfwGetKeyName(glfwKey, 0))
        {
            return name;
        }
        std::snprintf(buf, sizeof(buf), "#%d", glfwKey);
        return buf;
    }
}
