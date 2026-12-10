/**
 * @file BananaCalibrationAgent.h
 * @brief Self-contained, zero-FRCBananaSim-dependency WPILib C++ agent implementing
 *        FRCBananaSim's /BananaCal v2.0.0 calibration protocol over NT4.
 *
 * Drop ONLY this header (alongside RobotCalibration.h / RobotCalibration.cpp) directly into
 * your WPILib C++ robot project. The only external dependency is WPILib NetworkTables
 * (ntcore, already included in every standard WPILib C++ project).
 *
 * Register tests that call your own subsystem/module functions so all clamps, interlocks,
 * sequencing, and coordination are preserved identically on both the real RoboRIO and in desktop sim.
 */

#pragma once

#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>
#include <networktables/StringTopic.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <functional>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace FRCBananaSim::RobotIntegration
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

    inline constexpr size_t SWERVE_MODULE_COUNT = 4;

    enum class MotorControlMode : uint8_t
    {
        Voltage = 0,
        DutyCycle = 1,
        TorqueCurrent = 2,
        PositionVoltage = 3,
        VelocityVoltage = 4,
        Disabled = 5
    };

    enum class NeutralMode : uint8_t
    {
        Brake = 0,
        Coast = 1
    };

    struct MotorCommand
    {
        MotorControlMode mode = MotorControlMode::Voltage;
        double demand = 0.0;
        double statorCurrentLimit = 60.0;
        double supplyCurrentLimit = 40.0;
        NeutralMode neutralMode = NeutralMode::Brake;

        void SetVoltage(double volts)
        {
            mode = MotorControlMode::Voltage;
            demand = volts;
        }

        void SetDutyCycle(double duty)
        {
            mode = MotorControlMode::DutyCycle;
            demand = duty;
        }

        void SetDisabled()
        {
            mode = MotorControlMode::Disabled;
            demand = 0.0;
        }
    };

    enum class LogTestType
    {
        Unknown = 0,
        BatteryLoad,
        SteerScrub,
        DriveCoast,
        DriveTraction,
        FullSwerve,
        Flywheel,
        Intake,
        Arm,
        Elevator,
        Differential,
        Coupled
    };

    struct CalibrationLogSample
    {
        double timestampS = 0.0;

        // Electrical channels
        double batteryVoltageV = 12.6;
        double totalCurrentA = 0.0;

        // Swerve per-module commands (up to 4 modules) and measurements
        std::array<MotorCommand, SWERVE_MODULE_COUNT> steerCmds{};
        std::array<MotorCommand, SWERVE_MODULE_COUNT> driveCmds{};
        std::array<double, SWERVE_MODULE_COUNT> steerPosRad{};
        std::array<double, SWERVE_MODULE_COUNT> steerVelRadps{};
        std::array<double, SWERVE_MODULE_COUNT> steerCurrentA{};
        std::array<double, SWERVE_MODULE_COUNT> drivePosRad{};
        std::array<double, SWERVE_MODULE_COUNT> driveVelRadps{};
        std::array<double, SWERVE_MODULE_COUNT> driveCurrentA{};

        // Chassis pose & twist in NWU world/body frame
        double chassisX_m = 0.0;
        double chassisY_m = 0.0;
        double chassisYawRad = 0.0;
        double chassisVxMps = 0.0;
        double chassisVyMps = 0.0;
        double chassisOmegaRadps = 0.0;

        // Mechanism command & sensor channels (Axis A / primary)
        MotorCommand mechCmd{};
        double mechPosSI = 0.0;     ///< rad (flywheel/arm/intake/turret/hood) or m (elevator)
        double mechVelSI = 0.0;     ///< rad/s or m/s
        double mechCurrentA = 0.0;

        // Secondary mechanism axis channels (Axis B for differential / coaxial / coupled mechanisms)
        MotorCommand mechCmdB{};
        double mechPosBSI = 0.0;
        double mechVelBSI = 0.0;
        double mechCurrentBA = 0.0;
    };

    struct CalibrationHardwareState
    {
        bool robotEnabled = true;
        bool fmsAttached = false;
        bool emergencyStopPressed = false;
        CalibrationLogSample sensors{};
    };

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
        bool required = false;
        double minValue = -1e9;
        double maxValue = 1e9;
        double defaultDouble = 0.0;
        int64_t defaultInt = 0;
        bool defaultBool = false;
        std::string defaultString;
        std::vector<std::string> allowedEnums;
        std::string unit;
        std::string description;

        static CalibrationActionArgSpec DoubleArg(
            std::string argName,
            double defVal,
            double minVal,
            double maxVal,
            std::string argUnit = "",
            std::string argDesc = "")
        {
            CalibrationActionArgSpec a;
            a.name = std::move(argName);
            a.type = CalibrationArgType::Double;
            a.required = false;
            a.defaultDouble = defVal;
            a.minValue = minVal;
            a.maxValue = maxVal;
            a.unit = std::move(argUnit);
            a.description = std::move(argDesc);
            return a;
        }

        static CalibrationActionArgSpec BoolArg(
            std::string argName,
            bool defVal,
            std::string argDesc = "")
        {
            CalibrationActionArgSpec a;
            a.name = std::move(argName);
            a.type = CalibrationArgType::Bool;
            a.required = false;
            a.defaultBool = defVal;
            a.description = std::move(argDesc);
            return a;
        }

        static CalibrationActionArgSpec IntArg(
            std::string argName,
            int64_t defVal,
            int64_t minVal,
            int64_t maxVal,
            std::string argUnit = "",
            std::string argDesc = "")
        {
            CalibrationActionArgSpec a;
            a.name = std::move(argName);
            a.type = CalibrationArgType::Int;
            a.required = false;
            a.defaultInt = defVal;
            a.minValue = static_cast<double>(minVal);
            a.maxValue = static_cast<double>(maxVal);
            a.unit = std::move(argUnit);
            a.description = std::move(argDesc);
            return a;
        }

        static CalibrationActionArgSpec EnumArg(
            std::string argName,
            std::string defVal,
            std::vector<std::string> allowed,
            std::string argDesc = "")
        {
            CalibrationActionArgSpec a;
            a.name = std::move(argName);
            a.type = CalibrationArgType::Enum;
            a.required = false;
            a.defaultString = std::move(defVal);
            a.allowedEnums = std::move(allowed);
            a.description = std::move(argDesc);
            return a;
        }

        static CalibrationActionArgSpec StringArg(
            std::string argName,
            std::string defVal,
            std::string argDesc = "")
        {
            CalibrationActionArgSpec a;
            a.name = std::move(argName);
            a.type = CalibrationArgType::String;
            a.required = false;
            a.defaultString = std::move(defVal);
            a.description = std::move(argDesc);
            return a;
        }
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

    struct ParsedActionArgs
    {
        std::map<std::string, double> doubles;
        std::map<std::string, int64_t> ints;
        std::map<std::string, bool> bools;
        std::map<std::string, std::string> strings;

        double GetDouble(const std::string& key, double fallback = 0.0) const
        {
            const auto it = doubles.find(key);
            return (it != doubles.end()) ? it->second : fallback;
        }

        int64_t GetInt(const std::string& key, int64_t fallback = 0) const
        {
            const auto it = ints.find(key);
            return (it != ints.end()) ? it->second : fallback;
        }

        bool GetBool(const std::string& key, bool fallback = false) const
        {
            const auto it = bools.find(key);
            return (it != bools.end()) ? it->second : fallback;
        }

        std::string GetString(const std::string& key, const std::string& fallback = "") const
        {
            const auto it = strings.find(key);
            return (it != strings.end()) ? it->second : fallback;
        }
    };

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

    namespace detail
    {
        inline std::string QuoteJson(std::string_view s)
        {
            std::string out;
            out.reserve(s.size() + 2);
            out.push_back('"');
            for (unsigned char c : s)
            {
                switch (c)
                {
                case '"': out += "\\\""; break;
                case '\\': out += "\\\\"; break;
                case '\b': out += "\\b"; break;
                case '\f': out += "\\f"; break;
                case '\n': out += "\\n"; break;
                case '\r': out += "\\r"; break;
                case '\t': out += "\\t"; break;
                default:
                    if (c < 0x20u)
                    {
                        char buf[8];
                        std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
                        out += buf;
                    }
                    else
                    {
                        out.push_back(static_cast<char>(c));
                    }
                    break;
                }
            }
            out.push_back('"');
            return out;
        }

        inline std::string FormatDouble(double v)
        {
            if (!std::isfinite(v))
            {
                return "0";
            }
            std::ostringstream oss;
            oss.imbue(std::locale::classic());
            oss << std::setprecision(15) << v;
            return oss.str();
        }

        inline std::string FiniteOrNullJson(double v)
        {
            return std::isfinite(v) ? FormatDouble(v) : "null";
        }

        inline std::string SupervisorStateToString(SupervisorState state)
        {
            switch (state)
            {
            case SupervisorState::Idle: return "IDLE";
            case SupervisorState::PreflightReady: return "PREFLIGHT_OK";
            case SupervisorState::Running: return "RUNNING";
            case SupervisorState::Completed: return "COMPLETE";
            case SupervisorState::Aborted: return "ABORTED";
            case SupervisorState::Fault: return "FAULT";
            }
            return "IDLE";
        }

        inline std::string ArgTypeToString(CalibrationArgType type)
        {
            switch (type)
            {
            case CalibrationArgType::Double: return "double";
            case CalibrationArgType::Int: return "int";
            case CalibrationArgType::Bool: return "bool";
            case CalibrationArgType::Enum: return "enum";
            case CalibrationArgType::String: return "string";
            }
            return "double";
        }

        inline std::string TestTypeToString(LogTestType t)
        {
            switch (t)
            {
            case LogTestType::BatteryLoad: return "battery_load";
            case LogTestType::SteerScrub: return "steer_scrub";
            case LogTestType::DriveCoast: return "drive_coast";
            case LogTestType::DriveTraction: return "drive_traction";
            case LogTestType::FullSwerve: return "full_swerve";
            case LogTestType::Flywheel: return "flywheel";
            case LogTestType::Intake: return "intake";
            case LogTestType::Arm: return "arm";
            case LogTestType::Elevator: return "elevator";
            case LogTestType::Differential: return "differential";
            case LogTestType::Coupled: return "coupled";
            case LogTestType::Unknown: return "unknown";
            }
            return "unknown";
        }

        inline std::string CmdModeToString(MotorControlMode m)
        {
            switch (m)
            {
            case MotorControlMode::Voltage: return "Voltage";
            case MotorControlMode::DutyCycle: return "DutyCycle";
            case MotorControlMode::TorqueCurrent: return "TorqueCurrent";
            case MotorControlMode::PositionVoltage: return "PositionVoltage";
            case MotorControlMode::VelocityVoltage: return "VelocityVoltage";
            default: return "Disabled";
            }
        }

        inline std::string CurrentUtcIso8601()
        {
            const std::time_t now = std::time(nullptr);
            std::tm utcTm{};
#ifdef _WIN32
            gmtime_s(&utcTm, &now);
#else
            gmtime_r(&now, &utcTm);
#endif
            char buf[32];
            if (std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &utcTm) == 0)
            {
                return "1970-01-01T00:00:00Z";
            }
            return std::string(buf);
        }

        inline std::string ComputeSha256Hex(const uint8_t* data, size_t len)
        {
            static constexpr std::array<uint32_t, 64> kRoundConstants = {
                0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
                0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
                0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
                0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
                0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
                0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
                0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
                0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
            };
            auto rotr = [](uint32_t v, uint32_t n) -> uint32_t { return (v >> n) | (v << (32u - n)); };

            std::array<uint32_t, 8> state = {
                0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
            };
            std::array<uint8_t, 64> block{};
            size_t blockLen = 0;
            uint64_t totalBits = 0;

            auto transform = [&]() {
                std::array<uint32_t, 64> w{};
                for (size_t i = 0; i < 16; ++i)
                {
                    w[i] = (static_cast<uint32_t>(block[i * 4 + 0]) << 24) |
                           (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
                           (static_cast<uint32_t>(block[i * 4 + 2]) << 8) |
                           (static_cast<uint32_t>(block[i * 4 + 3]));
                }
                for (size_t i = 16; i < 64; ++i)
                {
                    const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
                    const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
                    w[i] = w[i - 16] + s0 + w[i - 7] + s1;
                }

                uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
                uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
                for (size_t i = 0; i < 64; ++i)
                {
                    const uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
                    const uint32_t ch = (e & f) ^ ((~e) & g);
                    const uint32_t temp1 = h + S1 + ch + kRoundConstants[i] + w[i];
                    const uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
                    const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
                    const uint32_t temp2 = S0 + maj;
                    h = g; g = f; f = e; e = d + temp1;
                    d = c; c = b; b = a; a = temp1 + temp2;
                }
                state[0] += a; state[1] += b; state[2] += c; state[3] += d;
                state[4] += e; state[5] += f; state[6] += g; state[7] += h;
            };

            for (size_t i = 0; i < len; ++i)
            {
                block[blockLen++] = data[i];
                totalBits += 8u;
                if (blockLen == 64u)
                {
                    transform();
                    blockLen = 0u;
                }
            }
            block[blockLen++] = 0x80u;
            if (blockLen > 56u)
            {
                while (blockLen < 64u) block[blockLen++] = 0u;
                transform();
                blockLen = 0u;
            }
            while (blockLen < 56u) block[blockLen++] = 0u;
            for (int i = 7; i >= 0; --i)
            {
                block[blockLen++] = static_cast<uint8_t>((totalBits >> (i * 8)) & 0xffu);
            }
            transform();

            static constexpr char kHex[] = "0123456789abcdef";
            std::string hex;
            hex.reserve(64);
            for (uint32_t word : state)
            {
                for (int shift = 28; shift >= 0; shift -= 4)
                {
                    hex.push_back(kHex[(word >> shift) & 0xfu]);
                }
            }
            return hex;
        }

        // Minimal dependency-free JSON AST + recursive descent parser for /BananaCal messages
        struct JsonValue
        {
            enum class Kind { Null, Bool, Int, Double, String, Array, Object };

            Kind kind = Kind::Null;
            bool boolVal = false;
            int64_t intVal = 0;
            double doubleVal = 0.0;
            std::string strVal;
            std::vector<JsonValue> arrVal;
            std::map<std::string, JsonValue> objVal;

            bool IsObject() const { return kind == Kind::Object; }
            bool IsArray() const { return kind == Kind::Array; }
            bool IsString() const { return kind == Kind::String; }
            bool IsBool() const { return kind == Kind::Bool; }
            bool IsInt() const { return kind == Kind::Int; }
            bool IsNumber() const { return kind == Kind::Int || kind == Kind::Double; }

            double AsDouble(double fallback = 0.0) const
            {
                if (kind == Kind::Double) return doubleVal;
                if (kind == Kind::Int) return static_cast<double>(intVal);
                return fallback;
            }

            int64_t AsInt(int64_t fallback = 0) const
            {
                if (kind == Kind::Int) return intVal;
                if (kind == Kind::Double) return static_cast<int64_t>(doubleVal);
                return fallback;
            }

            const JsonValue* Find(std::string_view key) const
            {
                if (kind != Kind::Object) return nullptr;
                const auto it = objVal.find(std::string(key));
                return (it != objVal.end()) ? &it->second : nullptr;
            }

            std::string GetString(std::string_view key, std::string fallback = "") const
            {
                const JsonValue* v = Find(key);
                return (v && v->IsString()) ? v->strVal : std::move(fallback);
            }

            uint64_t GetU64(std::string_view key, uint64_t fallback = 0) const
            {
                const JsonValue* v = Find(key);
                if (!v || !v->IsNumber()) return fallback;
                const int64_t i = v->AsInt(0);
                return (i >= 0) ? static_cast<uint64_t>(i) : fallback;
            }
        };

        class JsonMiniParser
        {
        public:
            static bool ParseObject(std::string_view src, JsonValue& out)
            {
                JsonMiniParser p(src);
                p.SkipWs();
                if (!p.ParseValue(out) || !out.IsObject())
                {
                    return false;
                }
                return true;
            }

        private:
            explicit JsonMiniParser(std::string_view s) : m_src(s) {}

            void SkipWs()
            {
                while (m_pos < m_src.size() && std::isspace(static_cast<unsigned char>(m_src[m_pos])))
                {
                    ++m_pos;
                }
            }

            bool Consume(char expected)
            {
                SkipWs();
                if (m_pos < m_src.size() && m_src[m_pos] == expected)
                {
                    ++m_pos;
                    return true;
                }
                return false;
            }

            bool ParseValue(JsonValue& out)
            {
                SkipWs();
                if (m_pos >= m_src.size()) return false;
                const char c = m_src[m_pos];
                if (c == '{') return ParseObjectVal(out);
                if (c == '[') return ParseArrayVal(out);
                if (c == '"')
                {
                    out = JsonValue{};
                    out.kind = JsonValue::Kind::String;
                    return ParseStringLiteral(out.strVal);
                }
                if (m_src.substr(m_pos, 4) == "true")
                {
                    m_pos += 4;
                    out = JsonValue{};
                    out.kind = JsonValue::Kind::Bool;
                    out.boolVal = true;
                    return true;
                }
                if (m_src.substr(m_pos, 5) == "false")
                {
                    m_pos += 5;
                    out = JsonValue{};
                    out.kind = JsonValue::Kind::Bool;
                    out.boolVal = false;
                    return true;
                }
                if (m_src.substr(m_pos, 4) == "null")
                {
                    m_pos += 4;
                    out = JsonValue{};
                    out.kind = JsonValue::Kind::Null;
                    return true;
                }
                return ParseNumberVal(out);
            }

            bool ParseObjectVal(JsonValue& out)
            {
                out = JsonValue{};
                out.kind = JsonValue::Kind::Object;
                if (!Consume('{')) return false;
                SkipWs();
                if (m_pos < m_src.size() && m_src[m_pos] == '}')
                {
                    ++m_pos;
                    return true;
                }
                while (m_pos < m_src.size())
                {
                    SkipWs();
                    std::string key;
                    if (!ParseStringLiteral(key)) return false;
                    if (!Consume(':')) return false;
                    JsonValue val;
                    if (!ParseValue(val)) return false;
                    out.objVal.emplace(std::move(key), std::move(val));
                    SkipWs();
                    if (m_pos >= m_src.size()) return false;
                    const char sep = m_src[m_pos++];
                    if (sep == '}') return true;
                    if (sep != ',') return false;
                }
                return false;
            }

            bool ParseArrayVal(JsonValue& out)
            {
                out = JsonValue{};
                out.kind = JsonValue::Kind::Array;
                if (!Consume('[')) return false;
                SkipWs();
                if (m_pos < m_src.size() && m_src[m_pos] == ']')
                {
                    ++m_pos;
                    return true;
                }
                while (m_pos < m_src.size())
                {
                    JsonValue item;
                    if (!ParseValue(item)) return false;
                    out.arrVal.push_back(std::move(item));
                    SkipWs();
                    if (m_pos >= m_src.size()) return false;
                    const char sep = m_src[m_pos++];
                    if (sep == ']') return true;
                    if (sep != ',') return false;
                }
                return false;
            }

            bool ParseStringLiteral(std::string& out)
            {
                if (!Consume('"')) return false;
                out.clear();
                while (m_pos < m_src.size())
                {
                    const char c = m_src[m_pos++];
                    if (c == '"') return true;
                    if (c == '\\')
                    {
                        if (m_pos >= m_src.size()) return false;
                        const char esc = m_src[m_pos++];
                        switch (esc)
                        {
                        case '"':
                        case '\\':
                        case '/': out.push_back(esc); break;
                        case 'b': out.push_back('\b'); break;
                        case 'f': out.push_back('\f'); break;
                        case 'n': out.push_back('\n'); break;
                        case 'r': out.push_back('\r'); break;
                        case 't': out.push_back('\t'); break;
                        case 'u':
                            if (m_pos + 4 > m_src.size()) return false;
                            {
                                unsigned long cp = std::strtoul(std::string(m_src.substr(m_pos, 4)).c_str(), nullptr, 16);
                                m_pos += 4;
                                if (cp < 0x80u)
                                {
                                    out.push_back(static_cast<char>(cp));
                                }
                                else if (cp < 0x800u)
                                {
                                    out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
                                    out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
                                }
                                else
                                {
                                    out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
                                    out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
                                    out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
                                }
                            }
                            break;
                        default:
                            out.push_back(esc);
                            break;
                        }
                    }
                    else
                    {
                        out.push_back(c);
                    }
                }
                return false;
            }

            bool ParseNumberVal(JsonValue& out)
            {
                const size_t start = m_pos;
                bool isFloat = false;
                while (m_pos < m_src.size())
                {
                    const char c = m_src[m_pos];
                    if (c == '.' || c == 'e' || c == 'E') isFloat = true;
                    if (std::isdigit(static_cast<unsigned char>(c)) || c == '+' || c == '-' || c == '.' || c == 'e' || c == 'E')
                    {
                        ++m_pos;
                    }
                    else
                    {
                        break;
                    }
                }
                if (m_pos == start) return false;
                const std::string token(m_src.substr(start, m_pos - start));
                out = JsonValue{};
                if (isFloat)
                {
                    char* endPtr = nullptr;
                    const double d = std::strtod(token.c_str(), &endPtr);
                    if (endPtr == token.c_str() || !std::isfinite(d)) return false;
                    out.kind = JsonValue::Kind::Double;
                    out.doubleVal = d;
                    return true;
                }
                char* endPtr = nullptr;
                const long long ll = std::strtoll(token.c_str(), &endPtr, 10);
                if (endPtr == token.c_str()) return false;
                out.kind = JsonValue::Kind::Int;
                out.intVal = static_cast<int64_t>(ll);
                return true;
            }

            std::string_view m_src;
            size_t m_pos = 0;
        };

        struct PreflightCheckItem
        {
            std::string name;
            bool passed = false;
            std::string detail;
        };

        struct PreflightReport
        {
            bool passed = true;
            std::string actionId;
            std::vector<PreflightCheckItem> checks;

            void Add(std::string name, bool ok, std::string detail)
            {
                checks.push_back({std::move(name), ok, std::move(detail)});
                if (!ok) passed = false;
            }

            std::string ToJson() const
            {
                std::string sb = "{\"passed\":";
                sb += (passed ? "true" : "false");
                sb += ",\"actionId\":" + QuoteJson(actionId) + ",\"checks\":[";
                for (size_t i = 0; i < checks.size(); ++i)
                {
                    if (i > 0) sb.push_back(',');
                    sb += "{\"name\":" + QuoteJson(checks[i].name);
                    sb += ",\"passed\":";
                    sb += (checks[i].passed ? "true" : "false");
                    sb += ",\"detail\":" + QuoteJson(checks[i].detail) + "}";
                }
                sb += "]}";
                return sb;
            }
        };
    } // namespace detail

    /**
     * @class BananaCalibrationAgent
     * @brief Self-contained WPILib C++ agent coordinating season-code test registration,
     *        WPILib mode gating, sensor sampling, heartbeat watchdog safe-stop, chunked SHA-256
     *        telemetry transfer, and NT4 /BananaCal v2 hosting.
     */
    class BananaCalibrationAgent
    {
    public:
        using ReadSensorsFn = std::function<void(CalibrationLogSample& outSensors)>;
        using SafeStopFn = std::function<void()>;

        explicit BananaCalibrationAgent(std::string robotName = "FRCRobot", bool isSimulated = false)
            : m_robotName(robotName.empty() ? "FRCRobot" : std::move(robotName)),
              m_isSimulatedHost(isSimulated)
        {
        }

        ~BananaCalibrationAgent()
        {
            Stop();
        }

        BananaCalibrationAgent(const BananaCalibrationAgent&) = delete;
        BananaCalibrationAgent& operator=(const BananaCalibrationAgent&) = delete;

        void SetSimulatedHost(bool isSimulated) { m_isSimulatedHost = isSimulated; }
        bool IsSimulatedHost() const { return m_isSimulatedHost; }
        SupervisorState GetState() const { return m_state; }
        bool HasBundle() const { return m_hasBundle; }
        bool IsBundleAcked() const { return m_bundleAcked; }

        /**
         * @brief Registers a season-code calibration test with full metadata and subsystem callbacks.
         *
         * Callbacks run inside Periodic() only while Enabled+Test, !FMS, and heartbeat are valid,
         * and should invoke your real subsystem methods (preserving clamps, interlocks, and sequencing).
         */
        void RegisterTest(
            CalibrationActionSpec spec,
            ActionStartCallback onStart,
            ActionPeriodicCallback onPeriodic,
            ActionStopCallback onStop,
            ActionIsDoneCallback isDone = nullptr)
        {
            if (spec.actionId.empty())
            {
                return;
            }
            RegisteredAction entry;
            entry.spec = std::move(spec);
            entry.onStart = std::move(onStart);
            entry.onPeriodic = std::move(onPeriodic);
            entry.onStop = std::move(onStop);
            entry.isDone = std::move(isDone);

            for (auto& existing : m_actions)
            {
                if (existing.spec.actionId == entry.spec.actionId)
                {
                    existing = std::move(entry);
                    return;
                }
            }
            m_actions.push_back(std::move(entry));
        }

        void ClearTests()
        {
            m_actions.clear();
        }

        /**
         * @brief Starts /BananaCal v2.0.0 publishing on the standard WPILib NT4 server instance.
         * Call once in RobotInit().
         */
        void StartWithDefaultNT4Server(nt::NetworkTableInstance ntInst = nt::NetworkTableInstance::GetDefault())
        {
            Stop();
            m_inst = ntInst;
            m_ownsInstance = false;
            InitPubSub();
            m_running = true;
            PublishStatusNow(0.0);
        }

        /**
         * @brief Starts a standalone NT4 server (primarily useful for headless tests outside TimedRobot).
         */
        bool StartStandaloneServer(
            const std::string& listenAddress = "",
            unsigned int port4 = nt::NetworkTableInstance::kDefaultPort4)
        {
            Stop();
            m_inst = nt::NetworkTableInstance::Create();
            m_ownsInstance = true;
            m_inst.StartServer("", listenAddress.c_str(), 0, port4);
            InitPubSub();
            m_running = true;
            PublishStatusNow(0.0);
            return true;
        }

        void Stop()
        {
            if (m_state == SupervisorState::Running)
            {
                EngageSafeStop(SupervisorState::Aborted, "Calibration agent stopped.");
            }
            if (!m_running)
            {
                return;
            }
            m_running = false;
            if (m_connListener != 0 && m_inst)
            {
                nt::RemoveListener(m_connListener);
                m_connListener = 0;
            }
            m_protoVerPub = {};
            m_statusPub = {};
            m_responsePub = {};
            m_telemetryPub = {};
            m_transferMetaPub = {};
            m_transferChunkPub = {};
            m_commandSub = {};
            m_heartbeatSub = {};

            if (m_ownsInstance && m_inst)
            {
                m_inst.StopServer();
                nt::NetworkTableInstance::Destroy(m_inst);
                m_inst = {};
            }
            m_ownsInstance = false;
        }

        /**
         * @brief Registers the fail-closed SafeStop callback invoked whenever tests end, abort, fault, or disable.
         */
        void SetSafeStopCallback(SafeStopFn cb)
        {
            m_safeStopFn = std::move(cb);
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
            if (!m_running)
            {
                return;
            }

            CalibrationHardwareState hw;
            hw.robotEnabled = isCalibrationModeActive;
            hw.fmsAttached = fmsAttached;
            hw.emergencyStopPressed = !isCalibrationModeActive;
            if (readSensors)
            {
                readSensors(hw.sensors);
            }

            // 1. Drain heartbeats
            for (const auto& hbSample : m_heartbeatSub.ReadQueue())
            {
                detail::JsonValue hbObj;
                if (detail::JsonMiniParser::ParseObject(hbSample.value, hbObj))
                {
                    const std::string clientId = hbObj.GetString("clientId");
                    const std::string sessionId = hbObj.GetString("sessionId");
                    if (m_state == SupervisorState::Running && clientId == m_ownerClientId && sessionId == m_activeSessionId)
                    {
                        m_lastHeartbeatS = nowS;
                    }
                }
            }

            // 2. Drain commands
            for (const auto& cmdSample : m_commandSub.ReadQueue())
            {
                detail::JsonValue cmdObj;
                if (!detail::JsonMiniParser::ParseObject(cmdSample.value, cmdObj))
                {
                    continue;
                }
                std::vector<std::vector<uint8_t>> chunksToSend;
                const std::string respJson = HandleCommand(cmdObj, nowS, hw, chunksToSend);

                const std::string type = cmdObj.GetString("type");
                if (type == "START_ACTION" && m_state == SupervisorState::Running && readSensors)
                {
                    hw.sensors = CalibrationLogSample{};
                    readSensors(hw.sensors);
                }
                if (type == "REQUEST_BUNDLE_INFO" && m_hasBundle)
                {
                    m_transferMetaPub.Set(BuildBundleMetaJson());
                }
                if (!chunksToSend.empty())
                {
                    if (m_hasBundle)
                    {
                        m_transferMetaPub.Set(BuildBundleMetaJson());
                    }
                    for (const auto& frame : chunksToSend)
                    {
                        m_transferChunkPub.Set(frame);
                    }
                }
                m_responsePub.Set(respJson);
                PublishStatusNow(nowS);
                m_inst.Flush();
            }

            // 3. Step active test
            StepActiveTest(nowS, hw);

            if (m_state != m_lastPubState || (nowS - m_lastStatusPubS) >= 0.05)
            {
                PublishStatusNow(nowS);
                m_inst.Flush();
            }
        }

        /**
         * @brief Call in DisabledInit(), AutonomousInit(), and TeleopInit() to immediately disarm calibration.
         */
        void ForceDisarm(const std::string& reason = "Exited Test/Calibration mode")
        {
            EngageSafeStop(SupervisorState::Fault, reason.empty() ? "Exited Test/Calibration mode" : reason);
        }

    private:
        struct RegisteredAction
        {
            CalibrationActionSpec spec;
            ActionStartCallback onStart;
            ActionPeriodicCallback onPeriodic;
            ActionStopCallback onStop;
            ActionIsDoneCallback isDone;
        };

        void InitPubSub()
        {
            nt::PubSubOptions streamOpts;
            streamOpts.pollStorage = 256;
            streamOpts.periodic = 0.005;
            streamOpts.sendAll = true;
            streamOpts.keepDuplicates = true;

            nt::PubSubOptions statusOpts = streamOpts;
            statusOpts.pollStorage = 32;

            nt::PubSubOptions respOpts = streamOpts;
            respOpts.pollStorage = 128;

            nt::PubSubOptions chunkOpts = streamOpts;
            chunkOpts.pollStorage = 512;

            auto protoTopic = m_inst.GetStringTopic(TOPIC_CAL_PROTOCOL_VERSION);
            m_protoVerPub = protoTopic.Publish();
            protoTopic.SetRetained(true);
            m_protoVerPub.Set(CAL_PROTOCOL_VERSION);

            auto statusTopic = m_inst.GetStringTopic(TOPIC_CAL_STATUS);
            m_statusPub = statusTopic.Publish(statusOpts);
            statusTopic.SetRetained(true);

            m_responsePub = m_inst.GetStringTopic(TOPIC_CAL_RESPONSE).Publish(respOpts);
            m_telemetryPub = m_inst.GetStringTopic(TOPIC_CAL_TELEMETRY_SAMPLE).Publish(streamOpts);

            auto metaTopic = m_inst.GetStringTopic(TOPIC_CAL_TRANSFER_META);
            m_transferMetaPub = metaTopic.Publish(statusOpts);
            metaTopic.SetRetained(true);

            m_transferChunkPub = m_inst.GetRawTopic(TOPIC_CAL_TRANSFER_CHUNK).Publish("raw", chunkOpts);

            m_commandSub = m_inst.GetStringTopic(TOPIC_CAL_COMMAND).Subscribe("", streamOpts);
            m_heartbeatSub = m_inst.GetStringTopic(TOPIC_CAL_HEARTBEAT).Subscribe("", streamOpts);

            m_connListener = m_inst.AddConnectionListener(false, [this](const nt::Event& ev) {
                if (ev.Is(nt::EventFlags::kDisconnected))
                {
                    if (const auto* conn = ev.GetConnectionInfo())
                    {
                        if (m_state == SupervisorState::Running && !conn->remote_id.empty() && conn->remote_id == m_ownerClientId)
                        {
                            EngageSafeStop(SupervisorState::Aborted, "Owning calibration client disconnected.");
                        }
                    }
                }
            });
        }

        const RegisteredAction* FindAction(std::string_view actionId) const
        {
            for (const auto& a : m_actions)
            {
                if (a.spec.actionId == actionId)
                {
                    return &a;
                }
            }
            return nullptr;
        }

        bool ValidateAndParseArgs(
            const CalibrationActionSpec& spec,
            const detail::JsonValue* rawArgsObj,
            ParsedActionArgs& outArgs,
            std::string& outError) const
        {
            outArgs = ParsedActionArgs{};
            if (rawArgsObj && rawArgsObj->IsObject())
            {
                for (const auto& kv : rawArgsObj->objVal)
                {
                    bool found = false;
                    for (const auto& a : spec.args)
                    {
                        if (a.name == kv.first)
                        {
                            found = true;
                            break;
                        }
                    }
                    if (!found)
                    {
                        outError = "Unsupported argument '" + kv.first + "' for action '" + spec.actionId + "'.";
                        return false;
                    }
                }
            }

            for (const auto& argSpec : spec.args)
            {
                const detail::JsonValue* presentVal = rawArgsObj ? rawArgsObj->Find(argSpec.name) : nullptr;
                if (!presentVal && argSpec.required)
                {
                    outError = "Missing required argument '" + argSpec.name + "'.";
                    return false;
                }

                switch (argSpec.type)
                {
                case CalibrationArgType::Double:
                {
                    double val = argSpec.defaultDouble;
                    if (presentVal)
                    {
                        if (!presentVal->IsNumber())
                        {
                            outError = "Argument '" + argSpec.name + "' must be numeric.";
                            return false;
                        }
                        val = presentVal->AsDouble();
                    }
                    if (!std::isfinite(val) || val < argSpec.minValue || val > argSpec.maxValue)
                    {
                        outError = "Argument '" + argSpec.name + "' out of safe bounds.";
                        return false;
                    }
                    outArgs.doubles[argSpec.name] = val;
                    break;
                }
                case CalibrationArgType::Int:
                {
                    int64_t val = argSpec.defaultInt;
                    if (presentVal)
                    {
                        if (!presentVal->IsInt())
                        {
                            outError = "Argument '" + argSpec.name + "' must be an integer.";
                            return false;
                        }
                        val = presentVal->AsInt();
                    }
                    if (static_cast<double>(val) < argSpec.minValue || static_cast<double>(val) > argSpec.maxValue)
                    {
                        outError = "Argument '" + argSpec.name + "' out of integer bounds.";
                        return false;
                    }
                    outArgs.ints[argSpec.name] = val;
                    break;
                }
                case CalibrationArgType::Bool:
                {
                    bool val = argSpec.defaultBool;
                    if (presentVal)
                    {
                        if (!presentVal->IsBool())
                        {
                            outError = "Argument '" + argSpec.name + "' must be boolean.";
                            return false;
                        }
                        val = presentVal->boolVal;
                    }
                    outArgs.bools[argSpec.name] = val;
                    break;
                }
                case CalibrationArgType::Enum:
                {
                    std::string val = argSpec.defaultString;
                    if (presentVal)
                    {
                        if (!presentVal->IsString())
                        {
                            outError = "Argument '" + argSpec.name + "' must be an enum string.";
                            return false;
                        }
                        val = presentVal->strVal;
                    }
                    if (!argSpec.allowedEnums.empty() &&
                        std::find(argSpec.allowedEnums.begin(), argSpec.allowedEnums.end(), val) == argSpec.allowedEnums.end())
                    {
                        outError = "Argument '" + argSpec.name + "' value '" + val + "' not allowed.";
                        return false;
                    }
                    outArgs.strings[argSpec.name] = val;
                    break;
                }
                case CalibrationArgType::String:
                {
                    std::string val = argSpec.defaultString;
                    if (presentVal)
                    {
                        if (!presentVal->IsString())
                        {
                            outError = "Argument '" + argSpec.name + "' must be a string.";
                            return false;
                        }
                        val = presentVal->strVal;
                    }
                    outArgs.strings[argSpec.name] = val;
                    break;
                }
                }
            }
            return true;
        }

        detail::PreflightReport RunPreflight(
            const std::string& actionId,
            const detail::JsonValue* rawArgsObj,
            const CalibrationHardwareState& hw,
            const std::string& clientId,
            const std::string& sessionId) const
        {
            detail::PreflightReport pf;
            pf.actionId = actionId;
            pf.Add("robot_enabled", hw.robotEnabled && !hw.emergencyStopPressed,
                   hw.emergencyStopPressed ? "Emergency stop latched" : (hw.robotEnabled ? "Enabled" : "Robot disabled or not in Test mode"));
            pf.Add("no_fms_conflict", !hw.fmsAttached,
                   hw.fmsAttached ? "Cannot run calibration while attached to FMS" : "Local/test mode OK");
            const bool ownerOk = (m_state != SupervisorState::Running) || (clientId == m_ownerClientId && sessionId == m_activeSessionId);
            pf.Add("ownership_available", ownerOk, ownerOk ? "Session available" : "Ownership lock held");

            const RegisteredAction* act = FindAction(actionId);
            if (!act)
            {
                pf.Add("action_and_args", false, "Unknown calibration actionId: " + actionId);
                return pf;
            }

            ParsedActionArgs parsed;
            std::string argErr;
            const bool argsOk = ValidateAndParseArgs(act->spec, rawArgsObj, parsed, argErr);
            pf.Add("action_and_args", argsOk, argsOk ? "Action & bounds validated" : argErr);

            const bool vbatOk = hw.sensors.batteryVoltageV >= act->spec.defaultLimits.minBatteryVoltageV;
            pf.Add("battery_voltage", vbatOk, "Vbat=" + detail::FormatDouble(hw.sensors.batteryVoltageV) + "V");

            const bool posOk = hw.sensors.mechPosSI >= act->spec.defaultLimits.minPositionSI &&
                               hw.sensors.mechPosSI <= act->spec.defaultLimits.maxPositionSI;
            pf.Add("initial_position_limits", posOk, posOk ? "Within safe mechanism limits" : "Mechanism outside initial safe bounds");

            if (act->spec.requiresWheelsOffGround && parsed.bools.count("wheelsOffGround"))
            {
                const bool lifted = parsed.GetBool("wheelsOffGround", false);
                pf.Add("wheels_off_ground_confirmed", lifted,
                       lifted ? "Operator confirmed chassis supported on blocks" : "Requires wheelsOffGround=true confirmation");
            }
            return pf;
        }

        std::string HandleCommand(
            const detail::JsonValue& cmdObj,
            double nowS,
            const CalibrationHardwareState& hw,
            std::vector<std::vector<uint8_t>>& outChunks)
        {
            outChunks.clear();
            const uint64_t cmdId = cmdObj.GetU64("cmdId", 0);
            const std::string type = cmdObj.GetString("type");
            const std::string clientId = cmdObj.GetString("clientId");
            const std::string sessionId = cmdObj.GetString("sessionId");
            const std::string actionId = cmdObj.GetString("actionId");
            const detail::JsonValue* rawArgsObj = cmdObj.Find("args");

            if (type == "LIST_ACTIONS")
            {
                return BuildResponse(cmdId, true, "", type, sessionId, BuildActionsJson());
            }

            if (type == "PREFLIGHT_CHECK")
            {
                const detail::PreflightReport pf = RunPreflight(actionId, rawArgsObj, hw, clientId, sessionId);
                if (pf.passed && m_state != SupervisorState::Running)
                {
                    m_state = SupervisorState::PreflightReady;
                }
                return BuildResponse(cmdId, pf.passed, pf.passed ? "" : "Preflight check failed.", type, sessionId, pf.ToJson());
            }

            if (type == "START_ACTION")
            {
                if (clientId.empty() || sessionId.empty())
                {
                    return BuildResponse(cmdId, false, "START_ACTION requires non-empty clientId and sessionId.", type, sessionId, "{}");
                }
                if (m_state == SupervisorState::Running)
                {
                    return BuildResponse(cmdId, false, "Another calibration action is already running.", type, sessionId, "{}");
                }
                const detail::PreflightReport pf = RunPreflight(actionId, rawArgsObj, hw, clientId, sessionId);
                if (!pf.passed)
                {
                    return BuildResponse(cmdId, false, "Preflight failed; refusing to start calibration action.", type, sessionId, pf.ToJson());
                }

                const RegisteredAction* act = FindAction(actionId);
                ParsedActionArgs parsed;
                std::string argErr;
                if (!act || !ValidateAndParseArgs(act->spec, rawArgsObj, parsed, argErr))
                {
                    return BuildResponse(cmdId, false, argErr.empty() ? "Unknown action." : argErr, type, sessionId, "{}");
                }

                m_ownerClientId = clientId;
                m_activeSessionId = sessionId;
                m_activeActionId = actionId;
                m_activeStage = act->spec.stageLabel;
                m_activeArgs = std::move(parsed);
                m_actionStartS = nowS;
                m_lastHeartbeatS = nowS;
                m_lastLiveTelemetryS = -1e9;
                m_heartbeatTimeoutS = m_activeArgs.GetDouble("heartbeatTimeoutS", act->spec.defaultHeartbeatTimeoutS);
                m_lastError.clear();
                m_safetyLimitsOk = true;
                m_recordedSamples.clear();
                m_hasBundle = false;
                m_bundleAcked = false;
                m_state = SupervisorState::Running;
                if (act->onStart)
                {
                    act->onStart(m_activeArgs, hw);
                }
                return BuildResponse(cmdId, true, "", type, sessionId, BuildStatusJson(nowS));
            }

            if (type == "HEARTBEAT")
            {
                const bool ok = (m_state == SupervisorState::Running) &&
                                (clientId == m_ownerClientId) &&
                                (sessionId == m_activeSessionId);
                if (ok)
                {
                    m_lastHeartbeatS = nowS;
                }
                return BuildResponse(cmdId, ok, ok ? "" : "Heartbeat rejected.", type, sessionId, "{}");
            }

            if (type == "ABORT")
            {
                if (m_state == SupervisorState::Running)
                {
                    if (!m_ownerClientId.empty() && (clientId != m_ownerClientId || sessionId != m_activeSessionId))
                    {
                        return BuildResponse(cmdId, false, "Ownership lock mismatch.", type, sessionId, "{}");
                    }
                    EngageSafeStop(SupervisorState::Aborted, "Aborted by operator command.");
                }
                return BuildResponse(cmdId, true, "", type, sessionId, BuildStatusJson(nowS));
            }

            if (type == "REQUEST_BUNDLE_INFO")
            {
                if (!m_hasBundle)
                {
                    return BuildResponse(cmdId, false, "No recorded calibration bundle is available yet.", type, sessionId, "{}");
                }
                return BuildResponse(cmdId, true, "", type, sessionId, BuildBundleMetaJson());
            }

            if (type == "REQUEST_CHUNKS")
            {
                if (!m_hasBundle)
                {
                    return BuildResponse(cmdId, false, "No recorded calibration bundle available.", type, sessionId, "{}");
                }
                const std::string reqBundleId = cmdObj.GetString("bundleId");
                if (!reqBundleId.empty() && reqBundleId != m_lastBundleId)
                {
                    return BuildResponse(cmdId, false, "Requested bundleId mismatch.", type, sessionId, "{}");
                }
                const detail::JsonValue* ciArr = cmdObj.Find("chunkIndices");
                if (ciArr && ciArr->IsArray() && !ciArr->arrVal.empty())
                {
                    for (const auto& item : ciArr->arrVal)
                    {
                        const int64_t idx = item.AsInt(-1);
                        if (idx < 0 || static_cast<size_t>(idx) >= m_serializedChunks.size())
                        {
                            outChunks.clear();
                            return BuildResponse(cmdId, false, "Chunk index out of bounds.", type, sessionId, "{}");
                        }
                        outChunks.push_back(m_serializedChunks[static_cast<size_t>(idx)]);
                    }
                }
                else
                {
                    outChunks = m_serializedChunks;
                }
                const std::string payload =
                    "{\"bundleId\":" + detail::QuoteJson(m_lastBundleId) +
                    ",\"sentCount\":" + std::to_string(outChunks.size()) +
                    ",\"totalChunks\":" + std::to_string(m_serializedChunks.size()) + "}";
                return BuildResponse(cmdId, true, "", type, sessionId, payload);
            }

            if (type == "BUNDLE_ACK")
            {
                if (!m_hasBundle)
                {
                    return BuildResponse(cmdId, false, "No bundle waiting for acknowledgment.", type, sessionId, "{}");
                }
                const std::string bId = cmdObj.GetString("bundleId");
                const std::string sha = cmdObj.GetString("sha256");
                const uint64_t sc = cmdObj.GetU64("sampleCount", 0);
                if (bId != m_lastBundleId || sha != m_lastBundleSha256 || sc != m_lastBundleSampleCount)
                {
                    return BuildResponse(cmdId, false, "BUNDLE_ACK checksum, bundleId, or sampleCount mismatch.", type, sessionId, "{}");
                }
                m_bundleAcked = true;
                return BuildResponse(cmdId, true, "", type, sessionId, BuildStatusJson(nowS));
            }

            return BuildResponse(cmdId, false, "Unknown calibration command type: " + type, type, sessionId, "{}");
        }

        void StepActiveTest(double nowS, const CalibrationHardwareState& hw)
        {
            if (m_state != SupervisorState::Running)
            {
                return;
            }
            if ((nowS - m_lastHeartbeatS) > m_heartbeatTimeoutS)
            {
                EngageSafeStop(SupervisorState::Aborted, "Heartbeat watchdog timeout exceeded.");
                return;
            }

            const RegisteredAction* act = FindAction(m_activeActionId);
            if (!act)
            {
                EngageSafeStop(SupervisorState::Fault, "Active action missing from registry.");
                return;
            }

            std::string violation;
            if (!CheckSafetyLimits(act->spec, hw, violation))
            {
                m_safetyLimitsOk = false;
                EngageSafeStop(SupervisorState::Fault, violation);
                return;
            }

            const double elapsedS = std::max(0.0, nowS - m_actionStartS);
            const double targetDurationS = m_activeArgs.GetDouble("durationS", act->spec.minDurationS);
            if (!act->isDone && elapsedS >= targetDurationS)
            {
                EngageSafeStop(SupervisorState::Completed, "");
                return;
            }
            if (elapsedS >= act->spec.maxDurationS)
            {
                EngageSafeStop(SupervisorState::Fault, "Calibration action exceeded maxDurationS.");
                return;
            }

            if (act->onPeriodic)
            {
                act->onPeriodic(elapsedS, m_activeArgs, hw);
            }

            CalibrationLogSample sample = hw.sensors;
            sample.timestampS = elapsedS;
            if (!m_recordedSamples.empty() && sample.timestampS <= m_recordedSamples.back().timestampS)
            {
                sample.timestampS = m_recordedSamples.back().timestampS + 1e-4;
            }
            m_recordedSamples.push_back(sample);

            if (act->isDone && act->isDone(elapsedS, m_activeArgs, hw))
            {
                EngageSafeStop(SupervisorState::Completed, "");
                return;
            }

            if ((nowS - m_lastLiveTelemetryS) >= m_liveTelemetryPeriodS)
            {
                m_lastLiveTelemetryS = nowS;
                m_telemetryPub.Set(BuildSampleJson(sample));
            }
        }

        bool CheckSafetyLimits(
            const CalibrationActionSpec& spec,
            const CalibrationHardwareState& hw,
            std::string& outViolation) const
        {
            if (!hw.robotEnabled || hw.emergencyStopPressed)
            {
                outViolation = hw.emergencyStopPressed ? "Emergency stop asserted" : "Robot disabled mid-test";
                return false;
            }
            if (hw.fmsAttached)
            {
                outViolation = "FMS attached mid-test";
                return false;
            }
            if (hw.sensors.batteryVoltageV < spec.defaultLimits.minBatteryVoltageV)
            {
                outViolation = "Battery brownout limit breached (" + detail::FormatDouble(hw.sensors.batteryVoltageV) + " V)";
                return false;
            }
            double peakCurrent = std::max({
                std::abs(hw.sensors.totalCurrentA),
                std::abs(hw.sensors.mechCurrentA),
                std::abs(hw.sensors.mechCurrentBA)
            });
            for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
            {
                peakCurrent = std::max({
                    peakCurrent,
                    std::abs(hw.sensors.steerCurrentA[i]),
                    std::abs(hw.sensors.driveCurrentA[i])
                });
            }
            if (peakCurrent > spec.defaultLimits.maxAbsCurrentA)
            {
                outViolation = "Over-current limit breached (" + detail::FormatDouble(peakCurrent) + " A)";
                return false;
            }
            auto commandedVolts = [&hw](const MotorCommand& cmd) {
                if (cmd.mode == MotorControlMode::Voltage)
                {
                    return std::abs(cmd.demand);
                }
                if (cmd.mode == MotorControlMode::DutyCycle)
                {
                    return std::abs(cmd.demand) * std::abs(hw.sensors.batteryVoltageV);
                }
                return 0.0;
            };
            for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
            {
                if (commandedVolts(hw.sensors.steerCmds[i]) > spec.defaultLimits.maxAbsSteerVoltageV)
                {
                    outViolation = "Steer voltage limit breached";
                    return false;
                }
                if (commandedVolts(hw.sensors.driveCmds[i]) > spec.defaultLimits.maxAbsDriveVoltageV)
                {
                    outViolation = "Drive voltage limit breached";
                    return false;
                }
            }
            if (hw.sensors.mechPosSI < spec.defaultLimits.minPositionSI ||
                hw.sensors.mechPosSI > spec.defaultLimits.maxPositionSI)
            {
                outViolation = "Mechanism position soft-limit breached";
                return false;
            }
            if (std::abs(hw.sensors.mechVelSI) > spec.defaultLimits.maxAbsVelocitySI)
            {
                outViolation = "Mechanism over-speed limit breached";
                return false;
            }
            return true;
        }

        void EngageSafeStop(SupervisorState newState, const std::string& reason)
        {
            if (m_state != SupervisorState::Running)
            {
                return;
            }
            if (const RegisteredAction* act = FindAction(m_activeActionId))
            {
                if (act->onStop)
                {
                    act->onStop();
                }
            }
            m_state = newState;
            if (!reason.empty())
            {
                m_lastError = reason;
            }
            if (m_safeStopFn)
            {
                m_safeStopFn();
            }
            if (m_recordedSamples.size() >= 2)
            {
                FinalizeRecordedBundle();
            }
            m_ownerClientId.clear();
            m_activeSessionId.clear();
            m_activeActionId.clear();
            m_activeStage.clear();
        }

        void FinalizeRecordedBundle()
        {
            const RegisteredAction* act = FindAction(m_activeActionId);
            m_lastBundleSubsystem = (act && !act->spec.subsystem.empty()) ? act->spec.subsystem : "unknown";
            m_lastBundleTestType = act ? detail::TestTypeToString(act->spec.testType) : "unknown";
            const std::string jsonText = BuildFullBundleJson(m_lastBundleSubsystem, m_lastBundleTestType);
            const std::string sha = detail::ComputeSha256Hex(
                reinterpret_cast<const uint8_t*>(jsonText.data()), jsonText.size());

            const uint32_t seq = m_nextBundleSeq++;
            const uint32_t numChunks = static_cast<uint32_t>((jsonText.size() + m_chunkSize - 1) / m_chunkSize);
            m_serializedChunks.clear();
            m_serializedChunks.reserve(numChunks);

            auto writeU32LE = [](std::vector<uint8_t>& out, uint32_t v) {
                out.push_back(static_cast<uint8_t>(v & 0xFFu));
                out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
                out.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
                out.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
            };

            for (uint32_t i = 0; i < numChunks; ++i)
            {
                const size_t off = static_cast<size_t>(i) * m_chunkSize;
                const size_t len = std::min<size_t>(m_chunkSize, jsonText.size() - off);
                std::vector<uint8_t> frame;
                frame.reserve(16 + len);
                writeU32LE(frame, seq);
                writeU32LE(frame, i);
                writeU32LE(frame, numChunks);
                writeU32LE(frame, static_cast<uint32_t>(len));
                frame.insert(frame.end(),
                             reinterpret_cast<const uint8_t*>(jsonText.data() + off),
                             reinterpret_cast<const uint8_t*>(jsonText.data() + off + len));
                m_serializedChunks.push_back(std::move(frame));
            }

            m_lastBundleId = m_activeActionId + "_" + std::to_string(seq);
            m_lastBundleSeq = seq;
            m_lastBundleTotalBytes = static_cast<uint64_t>(jsonText.size());
            m_lastBundleNumChunks = numChunks;
            m_lastBundleSha256 = sha;
            m_lastBundleSampleCount = static_cast<uint64_t>(m_recordedSamples.size());
            m_hasBundle = true;
            m_bundleAcked = false;
        }

        void PublishStatusNow(double nowS)
        {
            if (!m_running)
            {
                return;
            }
            m_statusPub.Set(BuildStatusJson(nowS));
            m_lastStatusPubS = nowS;
            m_lastPubState = m_state;
            if (m_hasBundle)
            {
                m_transferMetaPub.Set(BuildBundleMetaJson());
            }
        }

        std::string BuildStatusJson(double nowS) const
        {
            const double elapsed = (m_state == SupervisorState::Running) ? std::max(0.0, nowS - m_actionStartS) : 0.0;
            const double wdRem = (m_state == SupervisorState::Running)
                ? std::max(0.0, m_heartbeatTimeoutS - (nowS - m_lastHeartbeatS))
                : 0.0;
            return "{"
                "\"protocolVersion\":" + detail::QuoteJson(CAL_PROTOCOL_VERSION) + ","
                "\"robotName\":" + detail::QuoteJson(m_robotName) + ","
                "\"state\":" + detail::QuoteJson(detail::SupervisorStateToString(m_state)) + ","
                "\"activeActionId\":" + detail::QuoteJson(m_activeActionId) + ","
                "\"activeStage\":" + detail::QuoteJson(m_activeStage) + ","
                "\"ownerClientId\":" + detail::QuoteJson(m_ownerClientId) + ","
                "\"activeSessionId\":" + detail::QuoteJson(m_activeSessionId) + ","
                "\"elapsedS\":" + detail::FormatDouble(elapsed) + ","
                "\"sampleCount\":" + std::to_string(m_recordedSamples.size()) + ","
                "\"watchdogRemainingS\":" + detail::FormatDouble(wdRem) + ","
                "\"safetyLimitsOk\":" + std::string(m_safetyLimitsOk ? "true" : "false") + ","
                "\"lastError\":" + detail::QuoteJson(m_lastError) + ","
                "\"lastBundleId\":" + detail::QuoteJson(m_lastBundleId) + ","
                "\"lastBundleSeq\":" + std::to_string(m_lastBundleSeq) + ","
                "\"bundleAvailable\":" + std::string(m_hasBundle ? "true" : "false") + ","
                "\"bundleAcked\":" + std::string(m_bundleAcked ? "true" : "false") +
                "}";
        }

        std::string BuildBundleMetaJson() const
        {
            return "{"
                "\"bundleId\":" + detail::QuoteJson(m_lastBundleId) + ","
                "\"bundleSeq\":" + std::to_string(m_lastBundleSeq) + ","
                "\"robotName\":" + detail::QuoteJson(m_robotName) + ","
                "\"subsystem\":" + detail::QuoteJson(m_lastBundleSubsystem) + ","
                "\"testId\":" + detail::QuoteJson(m_activeActionId) + ","
                "\"isSimulated\":" + std::string(m_isSimulatedHost ? "true" : "false") + ","
                "\"testType\":" + detail::QuoteJson(m_lastBundleTestType) + ","
                "\"totalBytes\":" + std::to_string(m_lastBundleTotalBytes) + ","
                "\"chunkSize\":" + std::to_string(m_chunkSize) + ","
                "\"numChunks\":" + std::to_string(m_lastBundleNumChunks) + ","
                "\"sha256\":" + detail::QuoteJson(m_lastBundleSha256) + ","
                "\"sampleCount\":" + std::to_string(m_lastBundleSampleCount) +
                "}";
        }

        std::string BuildActionsJson() const
        {
            std::string sb = "{\"actions\":[";
            for (size_t i = 0; i < m_actions.size(); ++i)
            {
                if (i > 0) sb.push_back(',');
                const auto& s = m_actions[i].spec;
                sb += "{";
                sb += "\"actionId\":" + detail::QuoteJson(s.actionId) + ",";
                sb += "\"displayName\":" + detail::QuoteJson(s.displayName.empty() ? s.actionId : s.displayName) + ",";
                sb += "\"subsystem\":" + detail::QuoteJson(s.subsystem) + ",";
                sb += "\"targetCategory\":" + detail::QuoteJson(s.targetCategory) + ",";
                sb += "\"targetMechanism\":" + detail::QuoteJson(s.targetMechanism) + ",";
                sb += "\"stageLabel\":" + detail::QuoteJson(s.stageLabel) + ",";
                sb += "\"testType\":" + detail::QuoteJson(detail::TestTypeToString(s.testType)) + ",";
                sb += "\"minDurationS\":" + detail::FormatDouble(s.minDurationS) + ",";
                sb += "\"maxDurationS\":" + detail::FormatDouble(s.maxDurationS) + ",";
                sb += "\"defaultHeartbeatTimeoutS\":" + detail::FormatDouble(s.defaultHeartbeatTimeoutS) + ",";
                sb += "\"requiresWheelsOffGround\":" + std::string(s.requiresWheelsOffGround ? "true" : "false") + ",";
                sb += "\"description\":" + detail::QuoteJson(s.description) + ",";
                sb += "\"purpose\":" + detail::QuoteJson(s.purpose) + ",";
                sb += "\"requiredSetup\":" + detail::QuoteJson(s.requiredSetup) + ",";
                sb += "\"hazards\":" + detail::QuoteJson(s.hazards) + ",";
                sb += "\"expectedMotionSummary\":" + detail::QuoteJson(s.expectedMotionSummary) + ",";
                sb += "\"measuredData\":[";
                for (size_t m = 0; m < s.measuredData.size(); ++m)
                {
                    if (m > 0) sb.push_back(',');
                    sb += detail::QuoteJson(s.measuredData[m]);
                }
                sb += "],\"defaultLimits\":{";
                sb += "\"minPositionSI\":" + detail::FiniteOrNullJson(s.defaultLimits.minPositionSI) + ",";
                sb += "\"maxPositionSI\":" + detail::FiniteOrNullJson(s.defaultLimits.maxPositionSI) + ",";
                sb += "\"maxAbsVelocitySI\":" + detail::FiniteOrNullJson(s.defaultLimits.maxAbsVelocitySI) + ",";
                sb += "\"maxAbsCurrentA\":" + detail::FormatDouble(s.defaultLimits.maxAbsCurrentA) + ",";
                sb += "\"minBatteryVoltageV\":" + detail::FormatDouble(s.defaultLimits.minBatteryVoltageV) + ",";
                sb += "\"maxAbsSteerVoltageV\":" + detail::FormatDouble(s.defaultLimits.maxAbsSteerVoltageV) + ",";
                sb += "\"maxAbsDriveVoltageV\":" + detail::FormatDouble(s.defaultLimits.maxAbsDriveVoltageV);
                sb += "},\"args\":[";
                for (size_t a = 0; a < s.args.size(); ++a)
                {
                    if (a > 0) sb.push_back(',');
                    const auto& arg = s.args[a];
                    sb += "{\"name\":" + detail::QuoteJson(arg.name);
                    sb += ",\"type\":" + detail::QuoteJson(detail::ArgTypeToString(arg.type));
                    sb += ",\"required\":" + std::string(arg.required ? "true" : "false");
                    sb += ",\"minValue\":" + detail::FormatDouble(arg.minValue);
                    sb += ",\"maxValue\":" + detail::FormatDouble(arg.maxValue);
                    sb += ",\"defaultDouble\":" + detail::FormatDouble(arg.defaultDouble);
                    sb += ",\"defaultInt\":" + std::to_string(arg.defaultInt);
                    sb += ",\"defaultBool\":" + std::string(arg.defaultBool ? "true" : "false");
                    sb += ",\"defaultString\":" + detail::QuoteJson(arg.defaultString);
                    sb += ",\"allowedEnums\":[";
                    for (size_t e = 0; e < arg.allowedEnums.size(); ++e)
                    {
                        if (e > 0) sb.push_back(',');
                        sb += detail::QuoteJson(arg.allowedEnums[e]);
                    }
                    sb += "],\"unit\":" + detail::QuoteJson(arg.unit);
                    sb += ",\"description\":" + detail::QuoteJson(arg.description) + "}";
                }
                sb += "]}";
            }
            sb += "]}";
            return sb;
        }

        static std::string BuildResponse(
            uint64_t cmdId,
            bool ok,
            const std::string& err,
            const std::string& type,
            const std::string& sessionId,
            const std::string& payloadJson)
        {
            return "{\"cmdId\":" + std::to_string(cmdId) +
                ",\"ok\":" + std::string(ok ? "true" : "false") +
                ",\"error\":" + detail::QuoteJson(err) +
                ",\"type\":" + detail::QuoteJson(type) +
                ",\"sessionId\":" + detail::QuoteJson(sessionId) +
                ",\"payload\":" + (payloadJson.empty() ? "{}" : payloadJson) + "}";
        }

        static std::string BuildSampleJson(const CalibrationLogSample& s)
        {
            auto arr4 = [](const std::array<double, SWERVE_MODULE_COUNT>& v) {
                return "[" + detail::FormatDouble(v[0]) + "," + detail::FormatDouble(v[1]) + "," +
                    detail::FormatDouble(v[2]) + "," + detail::FormatDouble(v[3]) + "]";
            };
            std::string sb = "{";
            sb += "\"t\":" + detail::FormatDouble(s.timestampS);
            sb += ",\"vbat\":" + detail::FormatDouble(s.batteryVoltageV);
            sb += ",\"ibat\":" + detail::FormatDouble(s.totalCurrentA);
            sb += ",\"steerCmds\":[";
            for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
            {
                if (i > 0) sb.push_back(',');
                sb += "{\"mode\":" + std::to_string(static_cast<int>(s.steerCmds[i].mode)) +
                    ",\"demand\":" + detail::FormatDouble(s.steerCmds[i].demand) + "}";
            }
            sb += "],\"driveCmds\":[";
            for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
            {
                if (i > 0) sb.push_back(',');
                sb += "{\"mode\":" + std::to_string(static_cast<int>(s.driveCmds[i].mode)) +
                    ",\"demand\":" + detail::FormatDouble(s.driveCmds[i].demand) + "}";
            }
            sb += "],\"steerPos\":" + arr4(s.steerPosRad);
            sb += ",\"steerVel\":" + arr4(s.steerVelRadps);
            sb += ",\"steerCur\":" + arr4(s.steerCurrentA);
            sb += ",\"drivePos\":" + arr4(s.drivePosRad);
            sb += ",\"driveVel\":" + arr4(s.driveVelRadps);
            sb += ",\"driveCur\":" + arr4(s.driveCurrentA);
            sb += ",\"x\":" + detail::FormatDouble(s.chassisX_m);
            sb += ",\"y\":" + detail::FormatDouble(s.chassisY_m);
            sb += ",\"yaw\":" + detail::FormatDouble(s.chassisYawRad);
            sb += ",\"vx\":" + detail::FormatDouble(s.chassisVxMps);
            sb += ",\"vy\":" + detail::FormatDouble(s.chassisVyMps);
            sb += ",\"omega\":" + detail::FormatDouble(s.chassisOmegaRadps);
            sb += ",\"mechCmd\":{\"mode\":" + std::to_string(static_cast<int>(s.mechCmd.mode)) +
                ",\"demand\":" + detail::FormatDouble(s.mechCmd.demand) + "}";
            sb += ",\"mechPos\":" + detail::FormatDouble(s.mechPosSI);
            sb += ",\"mechVel\":" + detail::FormatDouble(s.mechVelSI);
            sb += ",\"mechCur\":" + detail::FormatDouble(s.mechCurrentA);
            sb += ",\"mechCmdB\":{\"mode\":" + std::to_string(static_cast<int>(s.mechCmdB.mode)) +
                ",\"demand\":" + detail::FormatDouble(s.mechCmdB.demand) + "}";
            sb += ",\"mechPosB\":" + detail::FormatDouble(s.mechPosBSI);
            sb += ",\"mechVelB\":" + detail::FormatDouble(s.mechVelBSI);
            sb += ",\"mechCurB\":" + detail::FormatDouble(s.mechCurrentBA);
            sb += "}";
            return sb;
        }

        std::string BuildFullBundleJson(const std::string& subsystem, const std::string& testType) const
        {
            std::string sb;
            sb.reserve(m_recordedSamples.size() * 400 + 512);
            sb += "{\n  \"schemaVersion\": \"2.0.0\",\n";
            sb += "  \"robotName\": " + detail::QuoteJson(m_robotName) + ",\n";
            sb += "  \"subsystem\": " + detail::QuoteJson(subsystem) + ",\n";
            sb += "  \"testId\": " + detail::QuoteJson(m_activeActionId) + ",\n";
            sb += "  \"recordedAtUtc\": " + detail::QuoteJson(detail::CurrentUtcIso8601()) + ",\n";
            sb += "  \"isSimulated\": " + std::string(m_isSimulatedHost ? "true" : "false") + ",\n";
            sb += "  \"testType\": " + detail::QuoteJson(testType) + ",\n";
            sb += "  \"holdoutFraction\": 0.25,\n";
            sb += "  \"activeModuleMask\": 15,\n";
            sb += "  \"samples\": [\n";
            for (size_t idx = 0; idx < m_recordedSamples.size(); ++idx)
            {
                if (idx > 0) sb += ",\n";
                const auto& s = m_recordedSamples[idx];
                sb += "    {\"t\":" + detail::FormatDouble(s.timestampS);
                sb += ",\"batteryVoltageV\":" + detail::FormatDouble(s.batteryVoltageV);
                sb += ",\"totalCurrentA\":" + detail::FormatDouble(s.totalCurrentA);
                sb += ",\"chassisX_m\":" + detail::FormatDouble(s.chassisX_m);
                sb += ",\"chassisY_m\":" + detail::FormatDouble(s.chassisY_m);
                sb += ",\"chassisYawRad\":" + detail::FormatDouble(s.chassisYawRad);
                sb += ",\"chassisVxMps\":" + detail::FormatDouble(s.chassisVxMps);
                sb += ",\"chassisVyMps\":" + detail::FormatDouble(s.chassisVyMps);
                sb += ",\"chassisOmegaRadps\":" + detail::FormatDouble(s.chassisOmegaRadps);
                sb += ",\"modules\":[";
                for (size_t m = 0; m < SWERVE_MODULE_COUNT; ++m)
                {
                    if (m > 0) sb.push_back(',');
                    sb += "{\"steerCmdMode\":" + detail::QuoteJson(detail::CmdModeToString(s.steerCmds[m].mode));
                    sb += ",\"steerCmdVal\":" + detail::FormatDouble(s.steerCmds[m].demand);
                    sb += ",\"steerBrake\":" + std::string(s.steerCmds[m].neutralMode == NeutralMode::Brake ? "true" : "false");
                    sb += ",\"steerStatorLimitA\":" + detail::FormatDouble(s.steerCmds[m].statorCurrentLimit);
                    sb += ",\"steerSupplyLimitA\":" + detail::FormatDouble(s.steerCmds[m].supplyCurrentLimit);
                    sb += ",\"driveCmdMode\":" + detail::QuoteJson(detail::CmdModeToString(s.driveCmds[m].mode));
                    sb += ",\"driveCmdVal\":" + detail::FormatDouble(s.driveCmds[m].demand);
                    sb += ",\"driveBrake\":" + std::string(s.driveCmds[m].neutralMode == NeutralMode::Brake ? "true" : "false");
                    sb += ",\"driveStatorLimitA\":" + detail::FormatDouble(s.driveCmds[m].statorCurrentLimit);
                    sb += ",\"driveSupplyLimitA\":" + detail::FormatDouble(s.driveCmds[m].supplyCurrentLimit);
                    sb += ",\"steerPosRad\":" + detail::FormatDouble(s.steerPosRad[m]);
                    sb += ",\"steerVelRadps\":" + detail::FormatDouble(s.steerVelRadps[m]);
                    sb += ",\"steerCurrentA\":" + detail::FormatDouble(s.steerCurrentA[m]);
                    sb += ",\"drivePosRad\":" + detail::FormatDouble(s.drivePosRad[m]);
                    sb += ",\"driveVelRadps\":" + detail::FormatDouble(s.driveVelRadps[m]);
                    sb += ",\"driveCurrentA\":" + detail::FormatDouble(s.driveCurrentA[m]) + "}";
                }
                sb += "],\"mech\":{\"cmdMode\":" + detail::QuoteJson(detail::CmdModeToString(s.mechCmd.mode));
                sb += ",\"cmdVal\":" + detail::FormatDouble(s.mechCmd.demand);
                sb += ",\"brake\":" + std::string(s.mechCmd.neutralMode == NeutralMode::Brake ? "true" : "false");
                sb += ",\"statorLimitA\":" + detail::FormatDouble(s.mechCmd.statorCurrentLimit);
                sb += ",\"supplyLimitA\":" + detail::FormatDouble(s.mechCmd.supplyCurrentLimit);
                sb += ",\"posSI\":" + detail::FormatDouble(s.mechPosSI);
                sb += ",\"velSI\":" + detail::FormatDouble(s.mechVelSI);
                sb += ",\"currentA\":" + detail::FormatDouble(s.mechCurrentA);
                sb += "},\"mechB\":{\"cmdMode\":" + detail::QuoteJson(detail::CmdModeToString(s.mechCmdB.mode));
                sb += ",\"cmdVal\":" + detail::FormatDouble(s.mechCmdB.demand);
                sb += ",\"brake\":" + std::string(s.mechCmdB.neutralMode == NeutralMode::Brake ? "true" : "false");
                sb += ",\"statorLimitA\":" + detail::FormatDouble(s.mechCmdB.statorCurrentLimit);
                sb += ",\"supplyLimitA\":" + detail::FormatDouble(s.mechCmdB.supplyCurrentLimit);
                sb += ",\"posSI\":" + detail::FormatDouble(s.mechPosBSI);
                sb += ",\"velSI\":" + detail::FormatDouble(s.mechVelBSI);
                sb += ",\"currentA\":" + detail::FormatDouble(s.mechCurrentBA) + "}}";
            }
            sb += "\n  ]\n}";
            return sb;
        }

        std::string m_robotName;
        bool m_isSimulatedHost = false;
        std::vector<RegisteredAction> m_actions;
        SafeStopFn m_safeStopFn;

        nt::NetworkTableInstance m_inst;
        bool m_ownsInstance = false;
        bool m_running = false;
        nt::StringPublisher m_protoVerPub;
        nt::StringPublisher m_statusPub;
        nt::StringPublisher m_responsePub;
        nt::StringPublisher m_telemetryPub;
        nt::StringPublisher m_transferMetaPub;
        nt::RawPublisher m_transferChunkPub;
        nt::StringSubscriber m_commandSub;
        nt::StringSubscriber m_heartbeatSub;
        NT_Listener m_connListener = 0;

        SupervisorState m_state = SupervisorState::Idle;
        std::string m_ownerClientId;
        std::string m_activeSessionId;
        std::string m_activeActionId;
        std::string m_activeStage;
        ParsedActionArgs m_activeArgs;
        double m_actionStartS = 0.0;
        double m_lastHeartbeatS = 0.0;
        double m_heartbeatTimeoutS = 0.5;
        double m_lastLiveTelemetryS = -1e9;
        double m_liveTelemetryPeriodS = 0.02;
        double m_lastStatusPubS = -1e9;
        SupervisorState m_lastPubState = SupervisorState::Idle;
        uint32_t m_chunkSize = 16384;
        std::string m_lastError;
        bool m_safetyLimitsOk = true;

        std::vector<CalibrationLogSample> m_recordedSamples;
        bool m_hasBundle = false;
        bool m_bundleAcked = false;
        uint32_t m_nextBundleSeq = 1;
        std::string m_lastBundleId;
        uint32_t m_lastBundleSeq = 0;
        std::string m_lastBundleSubsystem;
        std::string m_lastBundleTestType = "unknown";
        uint64_t m_lastBundleTotalBytes = 0;
        uint32_t m_lastBundleNumChunks = 0;
        std::string m_lastBundleSha256;
        uint64_t m_lastBundleSampleCount = 0;
        std::vector<std::vector<uint8_t>> m_serializedChunks;
    };
} // namespace FRCBananaSim::RobotIntegration
