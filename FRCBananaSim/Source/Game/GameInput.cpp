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
        a.driveForward = (input.IsKeyDown(GLFW_KEY_W) ? 1.0 : 0.0) - (input.IsKeyDown(GLFW_KEY_S) ? 1.0 : 0.0);
        a.driveLeft = (input.IsKeyDown(GLFW_KEY_A) ? 1.0 : 0.0) - (input.IsKeyDown(GLFW_KEY_D) ? 1.0 : 0.0);
        a.rotate = (input.IsKeyDown(GLFW_KEY_LEFT) ? 1.0 : 0.0) - (input.IsKeyDown(GLFW_KEY_RIGHT) ? 1.0 : 0.0);
        a.intake = input.IsKeyDown(GLFW_KEY_LEFT_SHIFT) || input.IsKeyDown(GLFW_KEY_RIGHT_SHIFT);
        a.shoot = input.IsKeyDown(GLFW_KEY_SPACE);
        a.liftIntake = input.IsKeyDown(GLFW_KEY_E);
        bool toggle = input.IsKeyDown(GLFW_KEY_C);
        bool pause = input.IsKeyDown(GLFW_KEY_ESCAPE);
        bool restart = input.IsKeyDown(GLFW_KEY_R);
        (void)window;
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
            a.liftIntake = a.liftIntake || pad.buttons[GLFW_GAMEPAD_BUTTON_B] == GLFW_PRESS;
            toggle = toggle || pad.buttons[GLFW_GAMEPAD_BUTTON_Y] == GLFW_PRESS;
            pause = pause || pad.buttons[GLFW_GAMEPAD_BUTTON_START] == GLFW_PRESS;
            restart = restart || pad.buttons[GLFW_GAMEPAD_BUTTON_BACK] == GLFW_PRESS;
            break;
        }
        a.driveForward = std::clamp(a.driveForward, -1.0, 1.0);
        a.driveLeft = std::clamp(a.driveLeft, -1.0, 1.0);
        a.rotate = std::clamp(a.rotate, -1.0, 1.0);
        a.toggleDriveFrame = Edge(toggle, m_prevToggle);
        a.pause = Edge(pause, m_prevPause);
        a.restart = Edge(restart, m_prevRestart);
        return a;
    }
}
