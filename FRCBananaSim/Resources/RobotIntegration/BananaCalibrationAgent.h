/**
 * @file BananaCalibrationAgent.h
 * @brief Lightweight WPILib C++ robot integration wrapper around FRCBananaSim's CalibrationProtocol v2 + NT4.
 *
 * Copy FRCBananaSim/Source/Calibration/{Sha256.*, LogBundleImporter.*, CalibrationProtocol.*,
 * RobotCalibrationSupervisor.*, NT4CalibrationBridge.*} and Control/SimControlBoundary.h (or build
 * FRCBananaPlant + FRCBananaNT4) into your robot project, then host BananaCalibrationAgent in Robot.h.
 *
 * Register tests that call your own subsystem/module functions so all clamps, interlocks,
 * sequencing, and coordination are preserved identically on both the real RoboRIO and in desktop sim.
 */

#pragma once

#include "Calibration/NT4CalibrationBridge.h"
#include "Calibration/RobotCalibrationSupervisor.h"

#include <functional>
#include <string>

namespace FRCBananaSim::RobotIntegration
{
    /**
     * @class BananaCalibrationAgent
     * @brief Drop-in helper coordinating season-code test registration, WPILib mode gating,
     *        sensor sampling, heartbeat watchdog safe-stop, and NT4 /BananaCal v2 hosting.
     */
    class BananaCalibrationAgent
    {
    public:
        using ReadSensorsFn = std::function<void(Calibration::CalibrationLogSample& outSensors)>;
        using SafeStopFn = std::function<void()>;

        explicit BananaCalibrationAgent(std::string robotName, bool isSimulated = false)
            : m_supervisor(std::move(robotName)),
              m_nt4Host(m_supervisor)
        {
            m_supervisor.SetSimulatedHost(isSimulated);
        }

        Calibration::RobotCalibrationSupervisor& Supervisor() { return m_supervisor; }
        Calibration::RobotNT4CalibrationHost& NT4Host() { return m_nt4Host; }

        void SetSimulatedHost(bool isSimulated)
        {
            m_supervisor.SetSimulatedHost(isSimulated);
        }

        /**
         * @brief Registers a season-code calibration test with full metadata and subsystem callbacks.
         *
         * Callbacks run inside Periodic() only while Enabled+Test, !FMS, and heartbeat are valid,
         * and should invoke your real subsystem methods (preserving clamps, interlocks, and sequencing).
         */
        void RegisterTest(
            Calibration::CalibrationActionSpec spec,
            Calibration::ActionStartCallback onStart,
            Calibration::ActionPeriodicCallback onPeriodic,
            Calibration::ActionStopCallback onStop,
            Calibration::ActionPreviewGenerator previewFn = nullptr)
        {
            Calibration::RegisteredCalibrationAction action;
            action.spec = std::move(spec);
            action.previewFn = std::move(previewFn);
            action.onStartFn = std::move(onStart);
            action.onPeriodicFn = std::move(onPeriodic);
            action.onStopFn = std::move(onStop);
            m_supervisor.RegisterAction(std::move(action));
        }

        /**
         * @brief Attaches to WPILib's default NT4 server instance (call once in RobotInit).
         */
        void StartWithDefaultNT4Server(nt::NetworkTableInstance ntInst)
        {
            m_nt4Host.AttachInstance(ntInst);
        }

        /**
         * @brief Starts a dedicated NT4 server (useful for standalone desktop / simulation harnesses).
         */
        bool StartStandaloneServer(const std::string& listenAddr = "", unsigned int port4 = nt::NetworkTableInstance::kDefaultPort4)
        {
            return m_nt4Host.StartServer(listenAddr, port4);
        }

        void SetSafeStopCallback(SafeStopFn cb)
        {
            m_safeStopFn = cb;
            m_supervisor.SetSafeStopCallback(std::move(cb));
        }

        /**
         * @brief Call every control cycle (e.g. RobotPeriodic).
         * @param nowS Monotonic robot timer seconds (e.g. frc::Timer::GetFPGATimestamp().value()).
         * @param isCalibrationModeActive True only when Driver Station is Enabled in Test mode (fail closed otherwise).
         * @param fmsAttached True if FMS is connected (always blocks calibration actions).
         * @param readSensors Must populate commanded + measured state from your subsystems/sensors.
         */
        void Periodic(
            double nowS,
            bool isCalibrationModeActive,
            bool fmsAttached,
            const ReadSensorsFn& readSensors)
        {
            Calibration::CalibrationHardwareState hw;
            hw.robotEnabled = isCalibrationModeActive;
            hw.fmsAttached = fmsAttached;
            hw.emergencyStopPressed = !isCalibrationModeActive;
            if (readSensors)
            {
                readSensors(hw.sensors);
            }

            m_nt4Host.PollAndStep(nowS, hw);
            if (!isCalibrationModeActive && m_safeStopFn)
            {
                m_safeStopFn();
            }
        }

        /**
         * @brief Call in DisabledInit(), AutonomousInit(), and TeleopInit() to immediately disarm calibration.
         */
        void ForceDisarm(const std::string& reason = "Exited Test/Calibration mode")
        {
            m_supervisor.TriggerEmergencyStop(reason);
        }

    private:
        Calibration::RobotCalibrationSupervisor m_supervisor;
        Calibration::RobotNT4CalibrationHost m_nt4Host;
        SafeStopFn m_safeStopFn;
    };
}
