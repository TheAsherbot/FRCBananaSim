#pragma once
namespace FRCBananaSim::Renderer { class Input; struct GLFWwindow_fwd; }
struct GLFWwindow;
namespace FRCBananaSim::Game
{
    struct GameActions
    {
        double driveForward = 0.0;  // -1..1 (field/robot frame per DriveModule)
        double driveLeft = 0.0;     // -1..1
        double rotate = 0.0;        // -1..1, CCW positive
        bool intake = false;        // Shift / controller trigger
        bool shoot = false;         // Space / controller button
        bool liftIntake = false;    // E / controller button
        bool toggleDriveFrame = false; // edge
        bool pause = false;         // edge (Esc / Start)
        bool restart = false;       // edge (R / Back)
        bool controllerConnected = false;
    };
    class GameInput
    {
    public:
        GameActions Poll(const Renderer::Input& input, GLFWwindow* window);
    private:
        bool m_prevToggle = false, m_prevPause = false, m_prevRestart = false;
    };
}
