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
        bool liftIntake = false;    // edge: E / controller B toggles intake up/down
        bool feedBall = false;      // edge: F / controller X (human player)
        bool toggleDriveFrame = false; // edge
        bool pause = false;         // edge (Esc / Start)
        bool restart = false;       // edge (R / Back)
        int cameraSelect = -1;      // edge: 0-4 for keys 1-5, else -1
        int cycleCamera = 0;        // edge: +1 (V / RB), -1 (LB)
        bool toggleDebug = false;   // edge (F3)
        bool confirm = false;       // edge (Enter / controller A in menus)
        bool controllerConnected = false;
    };
    class GameInput
    {
    public:
        GameActions Poll(const Renderer::Input& input, GLFWwindow* window);
    private:
        bool m_prevToggle = false, m_prevPause = false, m_prevRestart = false;
        bool m_prevCameraKey[5] = {};
        bool m_prevCycleNext = false, m_prevCyclePrev = false;
        bool m_prevDebug = false, m_prevConfirm = false, m_prevFeed = false;
        bool m_prevLift = false;
    };
}
