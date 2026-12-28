#pragma once
#include "Game/GameSettings.h"
#include "VR/VrTypes.h"

namespace FRCBananaSim::Renderer { class Input; }
struct GLFWwindow;

namespace FRCBananaSim::Game
{
    struct GameActions
    {
        double driveForward = 0.0;  // -1..1 (field/robot frame per DriveModule)
        double driveLeft = 0.0;     // -1..1
        double rotate = 0.0;        // -1..1, CCW positive
        bool intake = false;
        bool shoot = false;
        bool liftIntake = false;
        bool feedBall = false;         // edge
        bool toggleDriveFrame = false; // edge
        bool pause = false;            // edge
        bool restart = false;          // edge
        int cameraSelect = -1;         // edge: 0-4 for keys 1-5, else -1
        int cycleCamera = 0;           // edge: +1, -1
        bool toggleDebug = false;      // edge
        bool confirm = false;          // edge
        bool recenterVr = false;       // edge
        bool controllerConnected = false;
        bool vrControllerConnected = false;
    };

    class GameInput
    {
    public:
        GameActions Poll(
            const Renderer::Input& input,
            GLFWwindow* window,
            const GameSettings& settings = GameSettings{},
            const VR::VrControllerState* vrLeft = nullptr,
            const VR::VrControllerState* vrRight = nullptr,
            bool blockVrTriggersForUi = false);

        /// Captures the next newly pressed keyboard key for rebinding.
        /// Escape cancels (outCanceled=true); Delete/Backspace clears (outKey=-1).
        static bool CaptureNextKey(const Renderer::Input& input, int& outKey, bool& outCanceled);

        /// Captures the next newly pressed gamepad or Oculus Touch button/trigger/grip for rebinding.
        bool CaptureNextControllerControl(
            const VR::VrControllerState* vrLeft,
            const VR::VrControllerState* vrRight,
            double triggerThreshold,
            ControllerControl& outCtrl,
            bool& outClear,
            const Renderer::Input& input);

        static const char* KeyDisplayName(int glfwKey);

    private:
        bool m_prevToggle = false, m_prevPause = false, m_prevRestart = false;
        bool m_prevCameraKey[5] = {};
        bool m_prevCycleNext = false, m_prevCyclePrev = false;
        bool m_prevDebug = false, m_prevConfirm = false, m_prevFeed = false;
        bool m_prevRecenterVr = false;
        bool m_prevCaptureCtrl[static_cast<int>(ControllerControl::Count)] = {};
    };
}
