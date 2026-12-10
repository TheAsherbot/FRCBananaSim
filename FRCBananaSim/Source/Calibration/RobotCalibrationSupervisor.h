/**
 * @file RobotCalibrationSupervisor.h
 * @brief Fail-closed robot-side calibration action registry, ownership/watchdog supervisor,
 *        deterministic sample recorder, and SHA-256 ACK chunk server.
 */

#pragma once

#include "Calibration/CalibrationProtocol.h"

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace FRCBananaSim::Calibration
{
    struct CalibrationHardwareState
    {
        bool robotEnabled = true;
        bool fmsAttached = false;
        bool emergencyStopPressed = false;
        CalibrationLogSample sensors{};
    };

    struct CalibrationCommandOutput
    {
        bool outputsActive = false;
        std::array<Control::MotorCommand, Control::SWERVE_MODULE_COUNT> steerCmds{};
        std::array<Control::MotorCommand, Control::SWERVE_MODULE_COUNT> driveCmds{};
        Control::MotorCommand mechCmd{};
        Control::MotorCommand mechCmdB{};
    };

    struct ParsedActionArgs
    {
        std::map<std::string, double> doubles;
        std::map<std::string, int64_t> ints;
        std::map<std::string, bool> bools;
        std::map<std::string, std::string> strings;

        double GetDouble(const std::string& key, double fallback = 0.0) const;
        int64_t GetInt(const std::string& key, int64_t fallback = 0) const;
        bool GetBool(const std::string& key, bool fallback = false) const;
        std::string GetString(const std::string& key, const std::string& fallback = "") const;
    };

    using ActionCommandGenerator = std::function<CalibrationCommandOutput(
        double elapsedS,
        const ParsedActionArgs& args,
        const CalibrationHardwareState& hw)>;

    using ActionStartCallback = std::function<void(
        const ParsedActionArgs& args,
        const CalibrationHardwareState& hw)>;

    using ActionPeriodicCallback = std::function<void(
        double elapsedS,
        const ParsedActionArgs& args,
        const CalibrationHardwareState& hw)>;

    using ActionStopCallback = std::function<void()>;

    using ActionIsDoneCallback = std::function<bool(
        double elapsedS,
        const ParsedActionArgs& args,
        const CalibrationHardwareState& hw)>;

    using ActionPreviewGenerator = std::function<ExpectedMotionPreview(const ParsedActionArgs& args)>;

    struct RegisteredCalibrationAction
    {
        CalibrationActionSpec spec;
        ActionPreviewGenerator previewFn;
        ActionCommandGenerator commandFn;
        ActionStartCallback onStartFn;
        ActionPeriodicCallback onPeriodicFn;
        ActionStopCallback onStopFn;
        ActionIsDoneCallback isDoneFn;
    };

    class RobotCalibrationSupervisor
    {
    public:
        explicit RobotCalibrationSupervisor(std::string robotName = "FRCRobot");

        void RegisterAction(RegisteredCalibrationAction action);
        void ClearActions();
        void SetSimulatedHost(bool isSimulated) { m_isSimulatedHost = isSimulated; }
        bool IsSimulatedHost() const { return m_isSimulatedHost; }

        std::vector<CalibrationActionSpec> ListActions() const;
        const CalibrationActionSpec* FindActionSpec(const std::string& actionId) const;

        bool ValidateAndParseArgs(
            const std::string& actionId,
            std::string_view argsJson,
            ParsedActionArgs& outArgs,
            std::string* outError = nullptr) const;

        bool ComputeExpectedMotionPreview(
            const std::string& actionId,
            std::string_view argsJson,
            ExpectedMotionPreview& outPreview,
            std::string* outError = nullptr) const;

        PreflightReport RunPreflightCheck(
            const std::string& actionId,
            std::string_view argsJson,
            const CalibrationHardwareState& hw,
            const std::string& clientId,
            const std::string& sessionId) const;

        void SetSafeStopCallback(std::function<void()> cb) { m_safeStopCallback = std::move(cb); }
        void SetChunkSize(uint32_t bytes) { m_chunkSize = (bytes >= 512) ? bytes : 512; }
        void SetLiveTelemetryPeriodS(double periodS) { m_liveTelemetryPeriodS = (periodS >= 0.001) ? periodS : 0.02; }

        /**
         * @brief Handles one incoming CalibrationProtocol command deterministically.
         * @param outChunks Populated when cmd.type == "REQUEST_CHUNKS".
         */
        ProtocolResponse HandleCommand(
            const ProtocolCommand& cmd,
            double nowS,
            const CalibrationHardwareState& hw,
            std::vector<std::vector<uint8_t>>& outChunks);

        bool HandleHeartbeat(const HeartbeatMessage& hb, double nowS);
        void HandleClientDisconnect(const std::string& clientId);
        void TriggerEmergencyStop(const std::string& reason);
        void ClearFaults();

        /**
         * @brief Advances active test or safety monitor at deterministic control cadence (1 kHz or 50 Hz+).
         *        Always returns zeroed outputs immediately on watchdog timeout, safety limit breach, or abort.
         */
        CalibrationCommandOutput Step(
            double nowS,
            const CalibrationHardwareState& hw,
            bool* outEmitLiveTelemetry = nullptr,
            CalibrationLogSample* outLiveSample = nullptr);

        SupervisorStatus GetStatus(double nowS) const;
        bool HasBundle() const { return m_hasBundle; }
        bool IsBundleAcked() const { return m_bundleAcked; }
        const BundleTransferMeta& GetLastBundleMeta() const { return m_bundleMeta; }
        const CalibrationLogBundle& GetLastBundle() const { return m_lastBundle; }

    private:
        void EngageSafeStop(SupervisorState newState, const std::string& reason);
        void FinalizeRecordedBundle();
        bool CheckOwnershipForMutation(const std::string& clientId, const std::string& sessionId, std::string* outErr) const;
        bool CheckSafetyLimits(const CalibrationActionSpec& spec, const CalibrationHardwareState& hw, std::string& outViolation) const;

        std::string m_robotName;
        bool m_isSimulatedHost = false;
        std::vector<RegisteredCalibrationAction> m_actions;
        std::function<void()> m_safeStopCallback;

        SupervisorState m_state = SupervisorState::Idle;
        std::string m_ownerClientId;
        std::string m_activeSessionId;
        std::string m_activeActionId;
        std::string m_activeStage;
        ParsedActionArgs m_activeArgs;
        double m_actionStartS = 0.0;
        double m_lastStepS = 0.0;
        double m_lastHeartbeatS = 0.0;
        double m_heartbeatTimeoutS = 0.5;
        double m_lastLiveTelemetryS = -1e9;
        double m_liveTelemetryPeriodS = 0.02;
        uint32_t m_chunkSize = 16384;
        std::string m_lastError;
        bool m_safetyLimitsOk = true;

        std::vector<CalibrationLogSample> m_recordedSamples;
        CalibrationCommandOutput m_lastCmd{};

        bool m_hasBundle = false;
        bool m_bundleAcked = false;
        uint32_t m_nextBundleSeq = 1;
        BundleTransferMeta m_bundleMeta{};
        CalibrationLogBundle m_lastBundle{};
        std::vector<std::vector<uint8_t>> m_serializedChunks;
    };
}
