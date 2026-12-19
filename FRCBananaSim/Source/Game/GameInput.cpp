#include "Game/GameInput.h"
#include "Renderer/Input.h"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
namespace FRCBananaSim::Game
{
    namespace
    {
        double Deadband(double v, double d = 0.12)
        {
            if (std::abs(v) < d) return 0.0;
            return (v - std::copysign(d, v)) / (1.0 - d);
        }
        bool Edge(bool now, bool& prev) { bool e = now && !prev; prev = now; return e; }
    }
    GameActions GameInput::Poll(const Renderer::Input& input, GLFWwindow* window)
    {
        GameActions a;
        // Poll GLFW directly: Renderer::Input is refreshed inside
        // BeginFrame (render), after the update callback that polls
        // us, so its snapshot is a frame stale -- and if a menu
        // button kept ImGui focus, Space/Enter went to the button.
        // Direct glfwGetKey is the live keyboard state.
        auto keyDown = [&](int key)
        {
            return window ? glfwGetKey(window, key) == GLFW_PRESS
                          : input.IsKeyDown(key);
        };
        a.driveForward = (keyDown(GLFW_KEY_W) ? 1.0 : 0.0) - (keyDown(GLFW_KEY_S) ? 1.0 : 0.0);
        a.driveLeft = (keyDown(GLFW_KEY_A) ? 1.0 : 0.0) - (keyDown(GLFW_KEY_D) ? 1.0 : 0.0);
        a.rotate = (keyDown(GLFW_KEY_LEFT) ? 1.0 : 0.0) - (keyDown(GLFW_KEY_RIGHT) ? 1.0 : 0.0);
        a.intake = keyDown(GLFW_KEY_LEFT_SHIFT) || keyDown(GLFW_KEY_RIGHT_SHIFT);
        a.shoot = keyDown(GLFW_KEY_SPACE);
        bool lift = keyDown(GLFW_KEY_E);
        bool toggle = keyDown(GLFW_KEY_C);
        bool pause = keyDown(GLFW_KEY_ESCAPE);
        bool restart = keyDown(GLFW_KEY_R);
        bool cycleNext = keyDown(GLFW_KEY_V);
        bool cyclePrev = false;
        bool feed = keyDown(GLFW_KEY_F);
        bool debug = keyDown(GLFW_KEY_F3);
        bool confirm = keyDown(GLFW_KEY_ENTER) ||
                       keyDown(GLFW_KEY_KP_ENTER);
        static constexpr int kCameraKeys[5] = {
            GLFW_KEY_1, GLFW_KEY_2, GLFW_KEY_3, GLFW_KEY_4, GLFW_KEY_5 };
        for (int i = 0; i < 5; ++i)
            if (Edge(keyDown(kCameraKeys[i]), m_prevCameraKey[i]))
                a.cameraSelect = i;
        for (int jid = GLFW_JOYSTICK_1; jid <= GLFW_JOYSTICK_LAST; ++jid)
        {
            GLFWgamepadstate pad{};
            if (!glfwJoystickIsGamepad(jid) || !glfwGetGamepadState(jid, &pad)) continue;
            a.controllerConnected = true;
            a.driveForward += Deadband(-pad.axes[GLFW_GAMEPAD_AXIS_LEFT_Y]);
            a.driveLeft += Deadband(-pad.axes[GLFW_GAMEPAD_AXIS_LEFT_X]);
            a.rotate += Deadband(-pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_X]);
            a.intake = a.intake || pad.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER] > 0.3f;
            a.shoot = a.shoot || pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER] > 0.3f
                || pad.buttons[GLFW_GAMEPAD_BUTTON_A] == GLFW_PRESS;
            lift = lift || pad.buttons[GLFW_GAMEPAD_BUTTON_B] == GLFW_PRESS;
            feed = feed || pad.buttons[GLFW_GAMEPAD_BUTTON_X] == GLFW_PRESS;
            toggle = toggle || pad.buttons[GLFW_GAMEPAD_BUTTON_Y] == GLFW_PRESS;
            pause = pause || pad.buttons[GLFW_GAMEPAD_BUTTON_START] == GLFW_PRESS;
            restart = restart || pad.buttons[GLFW_GAMEPAD_BUTTON_BACK] == GLFW_PRESS;
            cycleNext = cycleNext ||
                pad.buttons[GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER] == GLFW_PRESS;
            cyclePrev = cyclePrev ||
                pad.buttons[GLFW_GAMEPAD_BUTTON_LEFT_BUMPER] == GLFW_PRESS;
            confirm = confirm ||
                pad.buttons[GLFW_GAMEPAD_BUTTON_A] == GLFW_PRESS;
            break;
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
        a.liftIntake = Edge(lift, m_prevLift);
        a.toggleDebug = Edge(debug, m_prevDebug);
        a.confirm = Edge(confirm, m_prevConfirm);
        return a;
    }
}
