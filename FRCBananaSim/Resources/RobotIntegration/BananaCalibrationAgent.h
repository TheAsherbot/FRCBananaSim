/**
 * @file BananaCalibrationAgent.h
 * @brief Lightweight WPILib C++ robot integration wrapper around FRCBananaSim's CalibrationProtocol + NT4.
 *
 * Copy FRCBananaSim/Source/Calibration/{Sha256.*, LogBundleImporter.*, CalibrationProtocol.*,
 * RobotCalibrationSupervisor.*, NT4CalibrationBridge.*} and Control/SimControlBoundary.h (or build
 * FRCBananaPlant + FRCBananaNT4) into your robot project, then host BananaCalibrationAgent in Robot.h.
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
     * @brief Drop-in helper coordinating safe WPILib mode gating, sensor sampling,
     *        heartbeat watchdog safe-stop, and NT4 /BananaCal hosting on a RoboRIO.
     */
    class BananaCalibrationAgent
    {
    public:
        using ReadSensorsFn = std::function<void(Calibration::CalibrationLogSample& outSensors)>;
        using ApplyOutputsFn = std::function<void(const Calibration::CalibrationCommandOutput& cmd)>;
        using SafeStopFn = std::function<void()>;

        explicit BananaCalibrationAgent(std::string robotName)
            : m_supervisor(std::move(robotName)),
              m_nt4Host(m_supervisor)
        {
            m_supervisor.RegisterStandardActions();
        }

        Calibration::RobotCalibrationSupervisor& Supervisor() { return m_supervisor; }
        Calibration::RobotNT4CalibrationHost& NT4Host() { return m_nt4Host; }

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
         * @brief Call every control cycle (e.g. RobotPeriodic or 1 kHz Notifier).
         * @param nowS Monotonic robot timer seconds (e.g. frc::Timer::GetFPGATimestamp().value()).
         * @param isCalibrationModeActive True only when Driver Station is Enabled in Test mode (fail closed otherwise).
         * @param fmsAttached True if FMS is connected (always blocks calibration actions).
         */
        void Periodic(
            double nowS,
            bool isCalibrationModeActive,
            bool fmsAttached,
            const ReadSensorsFn& readSensors,
            const ApplyOutputsFn& applyOutputs)
        {
            Calibration::CalibrationHardwareState hw;
            hw.robotEnabled = isCalibrationModeActive;
            hw.fmsAttached = fmsAttached;
            hw.emergencyStopPressed = !isCalibrationModeActive;
            if (readSensors)
            {
                readSensors(hw.sensors);
            }

            const auto cmd = m_nt4Host.PollAndStep(nowS, hw);
            if (!isCalibrationModeActive || !cmd.outputsActive)
            {
                if (m_safeStopFn)
                {
                    m_safeStopFn();
                }
                return;
            }
            if (applyOutputs)
            {
                applyOutputs(cmd);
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
