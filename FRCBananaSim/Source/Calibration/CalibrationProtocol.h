/**
 * @file CalibrationProtocol.h
 * @brief NT4 calibration command/status/telemetry protocol, chunk framing, and SHA-256 verified reassembly.
 */

#pragma once

#include "Calibration/LogBundleImporter.h"

#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace FRCBananaSim::Calibration
{
    inline constexpr const char* CAL_PROTOCOL_VERSION = "2.0.0";
    inline constexpr const char* TOPIC_CAL_PROTOCOL_VERSION = "/BananaCal/ProtocolVersion";
    inline constexpr const char* TOPIC_CAL_COMMAND = "/BananaCal/Command";
    inline constexpr const char* TOPIC_CAL_RESPONSE = "/BananaCal/Response";
    inline constexpr const char* TOPIC_CAL_STATUS = "/BananaCal/Status";
    inline constexpr const char* TOPIC_CAL_HEARTBEAT = "/BananaCal/Heartbeat";
    inline constexpr const char* TOPIC_CAL_TELEMETRY_SAMPLE = "/BananaCal/Telemetry/Sample";
    inline constexpr const char* TOPIC_CAL_TRANSFER_META = "/BananaCal/Transfer/Meta";
    inline constexpr const char* TOPIC_CAL_TRANSFER_CHUNK = "/BananaCal/Transfer/Chunk";
    inline constexpr const char* TOPIC_CAL_LIMELIGHT_REPORT = "/BananaCal/LimelightReport";

    enum class SupervisorState
    {
        Idle = 0,
        PreflightReady,
        Running,
        Completed,
        Aborted,
        Fault
    };

    enum class CalibrationArgType
    {
        Double = 0,
        Int,
        Bool,
        Enum,
        String
    };

    struct CalibrationActionArgSpec
    {
        std::string name;
        CalibrationArgType type = CalibrationArgType::Double;
        bool required = true;
        double minValue = -1e9;
        double maxValue = 1e9;
        double defaultDouble = 0.0;
        int64_t defaultInt = 0;
        bool defaultBool = false;
        std::string defaultString;
        std::vector<std::string> allowedEnums;
        std::string unit;
        std::string description;
    };

    struct CalibrationSafetyLimits
    {
        double minPositionSI = -std::numeric_limits<double>::infinity();
        double maxPositionSI = std::numeric_limits<double>::infinity();
        double maxAbsVelocitySI = std::numeric_limits<double>::infinity();
        double maxAbsCurrentA = 120.0;
        double minBatteryVoltageV = 6.5;
        double maxAbsSteerVoltageV = 16.0; // above max supply; Phoenix saturates at battery voltage
        double maxAbsDriveVoltageV = 16.0;
    };

    struct CalibrationActionSpec
    {
        std::string actionId;
        std::string displayName;
        std::string subsystem;          ///< Overlay subsystem key (e.g. "electrical", "swerve", "mechanisms.FrontIntake")
        std::string targetCategory;     ///< Mechanism/system type (e.g. "electrical", "swerve_steer", "swerve_drive", "intake", "flywheel", "arm", "hood", "wrist", "turret", "four_bar", "elevator", "differential", "coupling")
        std::string targetMechanism;    ///< Exact robot sidecar mechanism or coupling name (e.g. "FrontIntake", "Turret", "Hood")
        std::string stageLabel;
        LogTestType testType = LogTestType::Unknown;
        double minDurationS = 0.5;
        double maxDurationS = 20.0;
        double defaultHeartbeatTimeoutS = 0.5;
        bool requiresWheelsOffGround = false;
        std::string description;        ///< Plain-language explanation of what this registered test does
        std::string purpose;            ///< What parameters or physical behavior this test isolates
        std::string requiredSetup;      ///< Physical setup prerequisites (blocks vs carpet, clearance, game piece)
        std::string hazards;            ///< Safety hazards to watch out for during motion
        std::string expectedMotionSummary;
        std::vector<std::string> measuredData; ///< Sensor & command channels recorded by this test
        CalibrationSafetyLimits defaultLimits;
        std::vector<CalibrationActionArgSpec> args;
    };

    struct ExpectedMotionPreview
    {
        std::string summary;
        double estimatedDurationS = 0.0;
        double peakCommandV = 0.0;
        double maxExcursionSI = 0.0;
        bool wheelsOffGround = false;
    };

    struct PreflightCheckItem
    {
        std::string name;
        bool passed = false;
        std::string detail;
    };

    struct PreflightReport
    {
        bool passed = false;
        std::string actionId;
        std::vector<PreflightCheckItem> checks;
    };

    struct SupervisorStatus
    {
        std::string protocolVersion = CAL_PROTOCOL_VERSION;
        std::string robotName;
        SupervisorState state = SupervisorState::Idle;
        std::string activeActionId;
        std::string activeStage;
        std::string ownerClientId;
        std::string activeSessionId;
        double elapsedS = 0.0;
        uint64_t sampleCount = 0;
        double watchdogRemainingS = 0.0;
        bool safetyLimitsOk = true;
        std::string lastError;
        std::string lastBundleId;
        uint32_t lastBundleSeq = 0;
        bool bundleAvailable = false;
        bool bundleAcked = false;
    };

    struct ProtocolCommand
    {
        uint64_t cmdId = 0;
        std::string type;
        std::string clientId;
        std::string sessionId;
        std::string actionId;
        std::string argsJson = "{}";
        std::string bundleId;
        std::vector<uint32_t> chunkIndices;
        std::string sha256;
        uint64_t sampleCount = 0;
    };

    struct ProtocolResponse
    {
        uint64_t cmdId = 0;
        bool ok = false;
        std::string error;
        std::string type;
        std::string sessionId;
        std::string payloadJson = "{}";
    };

    struct HeartbeatMessage
    {
        std::string clientId;
        std::string sessionId;
        uint64_t seq = 0;
    };

    struct BundleTransferMeta
    {
        std::string bundleId;
        uint32_t bundleSeq = 0;
        std::string robotName;
        std::string subsystem;
        std::string testId;
        bool isSimulated = false;
        LogTestType testType = LogTestType::Unknown;
        uint64_t totalBytes = 0;
        uint32_t chunkSize = 16384;
        uint32_t numChunks = 0;
        std::string sha256;
        uint64_t sampleCount = 0;
    };

    struct ChunkFrame
    {
        uint32_t bundleSeq = 0;
        uint32_t chunkIndex = 0;
        uint32_t numChunks = 0;
        std::vector<uint8_t> payload;
    };

    class CalibrationProtocolCodec
    {
    public:
        static std::string SupervisorStateToString(SupervisorState state);
        static SupervisorState ParseSupervisorState(std::string_view text);

        static std::string ArgTypeToString(CalibrationArgType type);
        static CalibrationArgType ParseArgType(std::string_view text);

        static std::string CommandToJsonString(const ProtocolCommand& cmd);
        static bool CommandFromJsonString(std::string_view text, ProtocolCommand& outCmd, std::string* outError = nullptr);

        static std::string ResponseToJsonString(const ProtocolResponse& resp);
        static bool ResponseFromJsonString(std::string_view text, ProtocolResponse& outResp, std::string* outError = nullptr);

        static std::string HeartbeatToJsonString(const HeartbeatMessage& hb);
        static bool HeartbeatFromJsonString(std::string_view text, HeartbeatMessage& outHb, std::string* outError = nullptr);

        static std::string StatusToJsonString(const SupervisorStatus& status);
        static bool StatusFromJsonString(std::string_view text, SupervisorStatus& outStatus, std::string* outError = nullptr);

        static std::string ActionsToJsonString(const std::vector<CalibrationActionSpec>& specs);
        static bool ActionsFromJsonString(std::string_view text, std::vector<CalibrationActionSpec>& outSpecs, std::string* outError = nullptr);

        static std::string PreflightToJsonString(const PreflightReport& report);
        static bool PreflightFromJsonString(std::string_view text, PreflightReport& outReport, std::string* outError = nullptr);

        static std::string SampleToJsonString(const CalibrationLogSample& sample);
        static bool SampleFromJsonString(std::string_view text, CalibrationLogSample& outSample, std::string* outError = nullptr);

        static std::string BundleMetaToJsonString(const BundleTransferMeta& meta);
        static bool BundleMetaFromJsonString(std::string_view text, BundleTransferMeta& outMeta, std::string* outError = nullptr);

        static std::vector<uint8_t> EncodeChunkFrame(
            uint32_t bundleSeq,
            uint32_t chunkIndex,
            uint32_t numChunks,
            const uint8_t* data,
            size_t size);

        static bool DecodeChunkFrame(
            const uint8_t* raw,
            size_t rawSize,
            ChunkFrame& outFrame,
            std::string* outError = nullptr);
    };

    class ChunkReassembler
    {
    public:
        void Reset(const BundleTransferMeta& meta);

        bool AcceptChunk(const ChunkFrame& frame, std::string* outError = nullptr);

        bool IsComplete() const;
        uint32_t GetReceivedChunkCount() const { return m_receivedCount; }
        std::vector<uint32_t> GetMissingChunks() const;
        const BundleTransferMeta& GetMeta() const { return m_meta; }

        bool VerifyAndAssembleBundle(CalibrationLogBundle& outBundle, std::string* outError = nullptr) const;

    private:
        BundleTransferMeta m_meta;
        std::vector<std::vector<uint8_t>> m_chunks;
        std::vector<uint8_t> m_received;
        uint32_t m_receivedCount = 0;
    };
}
