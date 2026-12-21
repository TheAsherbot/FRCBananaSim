/**
 * @file BananaSimRecorder.h
 * @brief Header-only, robot-driven recorder implementing the /BananaSim v3
 *        protocol for FRCBananaSim calibration and match recording.
 *
 * Drop this header (plus BananaSimRecorderVersion.h, and optionally
 * BananaSimRecorderCTRE.h / BananaSimRecorderREV.h) into a WPILib 2026 C++
 * robot project. Register every mechanism once, call Start(), then call
 * Update() from RobotPeriodic(). Write calibration tests as plain code in
 * TestPeriodic(): each Test-mode enable becomes one labeled recording that
 * streams live to CalibrationConfigurator (or MatchRecorder).
 *
 * The recorder NEVER commands motors. It only samples the getters you
 * register, streams binary frames, keeps a RAM ring buffer for back-fill,
 * and finalizes a SHA-256-verified bundle at the end of each Test recording.
 * Safety (soft limits, stop conditions, interlocks) is entirely your robot
 * code's job; declared soft limits are flagged in the stream, never enforced.
 *
 * Protocol /BananaSim v3 (all topics under /BananaSim):
 *   ProtocolVersion  string, retained          "3.0.0"
 *   Schema           string JSON, retained     robot/mechanisms/channels/pose/limelights
 *   Frames           raw, sendAll              1..N encoded frames per message
 *   State            string JSON, retained     on change + ~2 Hz
 *   Request          string JSON, sendAll      desktop -> robot (BACKFILL /
 *                                              REQUEST_BUNDLE / BUNDLE_ACK /
 *                                              BACKFILL_ROLLING)
 *   Backfill         raw, sendAll              encoded frames, same as Frames
 *   Transfer/Meta    string JSON, retained     final-bundle metadata + SHA-256
 *   Transfer/Chunk   raw, sendAll              16 KiB bundle chunks (see below)
 *
 * Frame encoding (little-endian, 28-byte header + f32 values):
 *   u16 magic 0xBA5E | u8 layoutVer (=1) | u8 flags | u32 schemaHash |
 *   u32 seq (wraps)  | u32 recordingId (0 = not in a Test recording) |
 *   f64 fpgaTimeS (sample time) | f32 matchTimeS (NaN when no match) |
 *   f32 values[channelCount] (NaN = missing; order defined by Schema)
 * Flags: bit0 enabled, bit1 test, bit2 auto, bit3 teleop, bit4 fms,
 * bit5 highRate. Every MechSample expands to 7 channels:
 * appliedV, cmdMode, cmdDemand, pos, vel, statorA, supplyA. The Schema
 * JSON tags pos/vel/cmdDemand with a per-channel "unitKind":
 * "mechanismSI" (hand-written getters; m or rad at the mechanism
 * output) or "motorRotations" (the CTRE/REV adapters; raw motor
 * rotations and rotations/s). Motor-unit channels carry NO gearing or
 * drum numbers in robot code: the desktop converts them to mechanism
 * SI from the sidecar (gearRatio, drumRadius_m for linear mechanisms)
 * before fitting/plotting.
 * recordingId packs the boot id: high 16 bits are the low 16 bits of the
 * random per-Start() bootId (full bootId is in Schema/State), low 16 bits
 * are a per-boot recording counter starting at 1, so ids do not collide
 * across reboots in practice and never repeat within a boot until 65535
 * recordings.
 *
 * Final bundle payload (chunked into Transfer/Chunk, SHA-256 in Meta):
 *   "BSB1" | u32 schemaJsonLen | schema JSON | u32 metaJsonLen | meta JSON |
 *   concatenated encoded frames (frame size = 28 + 4*channelCount).
 * Each chunk message is the established 16-byte chunk frame:
 *   u32 bundleSeq (= recordingId) | u32 chunkIndex | u32 numChunks |
 *   u32 payloadBytes | payload (<= 16384 bytes).
 * If a recording outlasts the ring buffer, the bundle contains the frames
 * still in the ring and Meta/payload meta say "truncated": true with the
 * actual first/last seq present; it must not silently replace a fuller
 * live copy on the desktop.
 *
 * Threading: Update() runs on the robot main thread. EnableHighRate()
 * samples getters on a Notifier thread instead; those getters MUST be
 * thread-safe and non-blocking (the CTRE/REV adapters are, via main-thread
 * refresh hooks; hand-written lambdas that touch robot state must be made
 * thread-safe by you or stay at the default 50 Hz).
 *
 * FMS: while FMS is connected the recorder publishes state only (schema +
 * State, no frames) unless SetStreamOnFms(true) was called in robot code.
 * Frames still enter the ring buffer. Backfill/bundle requests are never
 * honored while FMS-enabled, and requests are only ever honored for the
 * most recent recording, rate-limited. The one exception is
 * BACKFILL_ROLLING (MatchRecorder short-gap recovery), which serves only the
 * newest 1000 seqs of the ring, at most 400 frames per request, also
 * rate-limited and also ignored while FMS-enabled. Nothing in the protocol can command
 * motors; worst case for a bogus Request is bounded bandwidth.
 */

#pragma once

#include "BananaSimRecorderVersion.h"

// BANANASIM-2027-ALPHA: wpilib-headers — recheck DriverStation/Notifier/RobotController/Timer/geometry/kinematics header paths and units types on the WPILib 2027 alpha/release.
#include <frc/DriverStation.h>
#include <frc/Errors.h>
#include <frc/Notifier.h>
#include <frc/RobotController.h>
#include <frc/Timer.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Pose3d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <units/time.h>

// BANANASIM-2027-ALPHA: ntcore-headers — recheck ntcore topic/publisher/subscriber header paths on the WPILib 2027 alpha/release.
#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>
#include <networktables/StringTopic.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <initializer_list>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace FRCBananaSim::RobotIntegration
{
    inline constexpr const char* PROTOCOL_VERSION = "3.0.0";
    inline constexpr const char* TOPIC_PROTOCOL_VERSION = "/BananaSim/ProtocolVersion";
    inline constexpr const char* TOPIC_SCHEMA = "/BananaSim/Schema";
    inline constexpr const char* TOPIC_FRAMES = "/BananaSim/Frames";
    inline constexpr const char* TOPIC_STATE = "/BananaSim/State";
    inline constexpr const char* TOPIC_REQUEST = "/BananaSim/Request";
    inline constexpr const char* TOPIC_BACKFILL = "/BananaSim/Backfill";
    inline constexpr const char* TOPIC_TRANSFER_META = "/BananaSim/Transfer/Meta";
    inline constexpr const char* TOPIC_TRANSFER_CHUNK = "/BananaSim/Transfer/Chunk";

    inline constexpr uint16_t FRAME_MAGIC = 0xBA5Eu;
    inline constexpr uint8_t FRAME_LAYOUT_VERSION = 1u;
    inline constexpr size_t FRAME_HEADER_BYTES = 28u;
    inline constexpr uint32_t BUNDLE_CHUNK_BYTES = 16384u;

    namespace FrameFlags
    {
        inline constexpr uint8_t Enabled = 1u << 0;
        inline constexpr uint8_t Test = 1u << 1;
        inline constexpr uint8_t Auto = 1u << 2;
        inline constexpr uint8_t Teleop = 1u << 3;
        inline constexpr uint8_t Fms = 1u << 4;
        inline constexpr uint8_t HighRate = 1u << 5;
    } // namespace FrameFlags

    enum class ControlMode : uint8_t
    {
        Disabled = 0,
        DutyCycle = 1,
        Voltage = 2,
        TorqueCurrent = 3,
        PositionVoltage = 4,
        VelocityVoltage = 5,
        MotionMagic = 6,
        Other = 7
    };

    struct MotorCommand
    {
        ControlMode mode = ControlMode::Disabled;
        /// V, duty, A, or position/velocity setpoint in the sample's units
        /// (mechanism SI, or motor rotations for adapter samples), per mode.
        double demand = 0.0;
    };

    /// Units a registered getter reports position/velocity in.
    /// MechanismSI: m, m/s (linear) or rad, rad/s (rotary) at the
    /// mechanism output -- the hand-written getter default.
    /// MotorRotations: raw motor rotations and rotations/s; the desktop
    /// converts via the sidecar gearRatio (+ drumRadius_m when linear),
    /// so robot code carries no gearing/drum numbers. The CTRE/REV
    /// adapters register as MotorRotations.
    enum class SampleUnits
    {
        MechanismSI,
        MotorRotations
    };

    /// Position/velocity in the units declared at registration (see
    /// SampleUnits). Leave anything unknown as NaN; it streams as
    /// "missing". appliedVolts is the measured motor output voltage
    /// (primary replay input: it already includes real battery sag).
    /// command is what you asked for (mode + setpoint), for plots and
    /// command replay.
    struct MechSample
    {
        double appliedVolts = std::numeric_limits<double>::quiet_NaN();
        MotorCommand command{};
        double position = std::numeric_limits<double>::quiet_NaN();
        double velocity = std::numeric_limits<double>::quiet_NaN();
        double statorCurrentA = std::numeric_limits<double>::quiet_NaN();
        double supplyCurrentA = std::numeric_limits<double>::quiet_NaN();
    };

    struct SwerveModuleSample
    {
        MechSample steer; ///< azimuth rad, rad/s (or motor rotations if registered so)
        MechSample drive; ///< wheel rad, rad/s (or motor rotations if registered so)
    };

    struct SwerveSample
    {
        std::array<SwerveModuleSample, 4> modules{}; ///< FL, FR, BL, BR
        frc::ChassisSpeeds measuredSpeeds{};         ///< robot-relative
        double gyroYawRad = std::numeric_limits<double>::quiet_NaN();
    };

    struct ImuSample
    {
        double gyroRateXRadS = std::numeric_limits<double>::quiet_NaN();
        double gyroRateYRadS = std::numeric_limits<double>::quiet_NaN();
        double gyroRateZRadS = std::numeric_limits<double>::quiet_NaN();
        double accelXMps2 = std::numeric_limits<double>::quiet_NaN();
        double accelYMps2 = std::numeric_limits<double>::quiet_NaN();
        double accelZMps2 = std::numeric_limits<double>::quiet_NaN();
        double yawRad = std::numeric_limits<double>::quiet_NaN();
    };

    namespace detail
    {
        // ------------------------------------------------------------------
        // Zero-dependency JSON writer (carried over from BananaCalibrationAgent)
        // ------------------------------------------------------------------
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

        inline std::string BoolJson(bool v) { return v ? "true" : "false"; }

        inline std::string StringArrayJson(const std::vector<std::string>& items)
        {
            std::string out = "[";
            for (size_t i = 0; i < items.size(); ++i)
            {
                if (i > 0) out.push_back(',');
                out += QuoteJson(items[i]);
            }
            out.push_back(']');
            return out;
        }

        // ------------------------------------------------------------------
        // SHA-256 (carried over from BananaCalibrationAgent, unchanged)
        // ------------------------------------------------------------------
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

        inline std::string ComputeSha256Hex(const std::vector<uint8_t>& data)
        {
            return ComputeSha256Hex(data.data(), data.size());
        }

        // ------------------------------------------------------------------
        // Minimal JSON parser for /BananaSim/Request (carried over from
        // BananaCalibrationAgent, unchanged except GetU32 for ids/seqs).
        // ------------------------------------------------------------------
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

            bool GetU32(std::string_view key, uint32_t& out) const
            {
                const JsonValue* v = Find(key);
                if (!v || !v->IsNumber()) return false;
                const int64_t i = v->AsInt(-1);
                if (i < 0 || i > 0xFFFFFFFFll) return false;
                out = static_cast<uint32_t>(i);
                return true;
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

        // ------------------------------------------------------------------
        // Little-endian frame / chunk encoding (pure; unit-testable off-robot)
        // ------------------------------------------------------------------
        inline void WriteU16LE(std::vector<uint8_t>& out, uint16_t v)
        {
            out.push_back(static_cast<uint8_t>(v & 0xFFu));
            out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
        }

        inline void WriteU32LE(std::vector<uint8_t>& out, uint32_t v)
        {
            out.push_back(static_cast<uint8_t>(v & 0xFFu));
            out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
            out.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
            out.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
        }

        inline void WriteF32LE(std::vector<uint8_t>& out, float v)
        {
            uint32_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            WriteU32LE(out, bits);
        }

        inline void WriteF64LE(std::vector<uint8_t>& out, double v)
        {
            uint64_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            WriteU32LE(out, static_cast<uint32_t>(bits & 0xFFFFFFFFu));
            WriteU32LE(out, static_cast<uint32_t>((bits >> 32) & 0xFFFFFFFFu));
        }

        inline uint16_t ReadU16LE(const uint8_t* p)
        {
            return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
        }

        inline uint32_t ReadU32LE(const uint8_t* p)
        {
            return static_cast<uint32_t>(p[0]) |
                   (static_cast<uint32_t>(p[1]) << 8) |
                   (static_cast<uint32_t>(p[2]) << 16) |
                   (static_cast<uint32_t>(p[3]) << 24);
        }

        inline float ReadF32LE(const uint8_t* p)
        {
            const uint32_t bits = ReadU32LE(p);
            float v = 0.0f;
            std::memcpy(&v, &bits, sizeof(v));
            return v;
        }

        inline double ReadF64LE(const uint8_t* p)
        {
            const uint64_t bits = static_cast<uint64_t>(ReadU32LE(p)) |
                                  (static_cast<uint64_t>(ReadU32LE(p + 4)) << 32);
            double v = 0.0;
            std::memcpy(&v, &bits, sizeof(v));
            return v;
        }

        struct FrameHeader
        {
            uint16_t magic = 0;
            uint8_t layoutVer = 0;
            uint8_t flags = 0;
            uint32_t schemaHash = 0;
            uint32_t seq = 0;
            uint32_t recordingId = 0;
            double fpgaTimeS = 0.0;
            float matchTimeS = std::numeric_limits<float>::quiet_NaN();
        };

        inline std::vector<uint8_t> EncodeFrame(
            uint8_t flags,
            uint32_t schemaHash,
            uint32_t seq,
            uint32_t recordingId,
            double fpgaTimeS,
            float matchTimeS,
            const std::vector<float>& values)
        {
            std::vector<uint8_t> out;
            out.reserve(FRAME_HEADER_BYTES + values.size() * 4u);
            WriteU16LE(out, FRAME_MAGIC);
            out.push_back(FRAME_LAYOUT_VERSION);
            out.push_back(flags);
            WriteU32LE(out, schemaHash);
            WriteU32LE(out, seq);
            WriteU32LE(out, recordingId);
            WriteF64LE(out, fpgaTimeS);
            WriteF32LE(out, matchTimeS);
            for (float v : values)
            {
                WriteF32LE(out, v);
            }
            return out;
        }

        /// Parses a frame header. Returns false on a short buffer or bad magic.
        inline bool DecodeFrameHeader(const uint8_t* data, size_t len, FrameHeader& out)
        {
            if (data == nullptr || len < FRAME_HEADER_BYTES)
            {
                return false;
            }
            out.magic = ReadU16LE(data + 0);
            if (out.magic != FRAME_MAGIC)
            {
                return false;
            }
            out.layoutVer = data[2];
            out.flags = data[3];
            out.schemaHash = ReadU32LE(data + 4);
            out.seq = ReadU32LE(data + 8);
            out.recordingId = ReadU32LE(data + 12);
            out.fpgaTimeS = ReadF64LE(data + 16);
            out.matchTimeS = ReadF32LE(data + 24);
            return true;
        }

        /// Established 16-byte chunk frame: seq/index/numChunks/payloadBytes + payload.
        inline std::vector<uint8_t> EncodeChunkFrame(
            uint32_t bundleSeq,
            uint32_t chunkIndex,
            uint32_t numChunks,
            const uint8_t* payload,
            size_t payloadBytes)
        {
            std::vector<uint8_t> out;
            out.reserve(16u + payloadBytes);
            WriteU32LE(out, bundleSeq);
            WriteU32LE(out, chunkIndex);
            WriteU32LE(out, numChunks);
            WriteU32LE(out, static_cast<uint32_t>(payloadBytes));
            if (payloadBytes > 0 && payload != nullptr)
            {
                out.insert(out.end(), payload, payload + payloadBytes);
            }
            return out;
        }

        inline uint32_t Fnv1a32(std::string_view text)
        {
            uint32_t hash = 2166136261u;
            for (unsigned char c : text)
            {
                hash ^= c;
                hash *= 16777619u;
            }
            return hash == 0u ? 1u : hash;
        }

        /// Signed distance from `from` to `to` in wrapping u32 seq space.
        inline int64_t SeqDistance(uint32_t from, uint32_t to)
        {
            return static_cast<int64_t>(static_cast<int32_t>(to - from));
        }

        // ------------------------------------------------------------------
        // WPILib touch points, grouped so each alpha-sensitive API has exactly
        // one marked home. Everything else in this header is plain C++.
        // ------------------------------------------------------------------
        inline double NowS()
        {
            // BANANASIM-2027-ALPHA: wpilib-fpga-timer — recheck frc::Timer::GetFPGATimestamp() return type/units on the WPILib 2027 alpha/release.
            return frc::Timer::GetFPGATimestamp().value();
        }

        inline double BatteryVoltageV()
        {
            // BANANASIM-2027-ALPHA: wpilib-battery-voltage — recheck frc::RobotController::GetBatteryVoltage() return type/units on the WPILib 2027 alpha/release.
            return frc::RobotController::GetBatteryVoltage().value();
        }

        struct DsSnapshot
        {
            bool enabled = false;
            bool test = false;
            bool autonomous = false;
            bool teleop = false;
            bool fmsAttached = false;
            double matchTimeS = std::numeric_limits<double>::quiet_NaN();
            std::string eventName;
            std::string matchType = "none";
            int matchNumber = 0;
            std::string alliance = "unknown";
        };

        inline DsSnapshot ReadDriverStation()
        {
            DsSnapshot ds;
            // BANANASIM-2027-ALPHA: wpilib-driverstation-mode — recheck frc::DriverStation IsEnabled/IsTest/IsAutonomous/IsTeleop/IsFMSAttached on the WPILib 2027 alpha/release.
            ds.enabled = frc::DriverStation::IsEnabled();
            ds.test = frc::DriverStation::IsTest();
            ds.autonomous = frc::DriverStation::IsAutonomous();
            ds.teleop = frc::DriverStation::IsTeleop();
            ds.fmsAttached = frc::DriverStation::IsFMSAttached();
            // BANANASIM-2027-ALPHA: wpilib-driverstation-match — recheck GetMatchTime/GetEventName/GetMatchType/GetMatchNumber/GetAlliance signatures and enums on the WPILib 2027 alpha/release.
            const double matchTime = frc::DriverStation::GetMatchTime().value();
            ds.matchTimeS = matchTime >= 0.0 ? matchTime : std::numeric_limits<double>::quiet_NaN();
            ds.eventName = frc::DriverStation::GetEventName();
            switch (frc::DriverStation::GetMatchType())
            {
            case frc::DriverStation::MatchType::kPractice: ds.matchType = "practice"; break;
            case frc::DriverStation::MatchType::kQualification: ds.matchType = "qualification"; break;
            case frc::DriverStation::MatchType::kElimination: ds.matchType = "elimination"; break;
            case frc::DriverStation::MatchType::kNone: default: ds.matchType = "none"; break;
            }
            ds.matchNumber = frc::DriverStation::GetMatchNumber();
            if (const auto alliance = frc::DriverStation::GetAlliance())
            {
                ds.alliance = (*alliance == frc::DriverStation::Alliance::kRed) ? "red" : "blue";
            }
            return ds;
        }

        // C++ WPILib has no DriverStation::ReportWarning (that's Java);
        // warnings go through the FRC_ReportWarning macro in frc/Errors.h.
        // "{}" keeps braces in the message from being read as fmt fields.
        inline void ReportWarningLiteral(const char* message)
        {
            // BANANASIM-2027-ALPHA: wpilib-report-warning — recheck FRC_ReportWarning macro in frc/Errors.h on the WPILib 2027 alpha/release.
            FRC_ReportWarning("{}", message);
        }
    } // namespace detail

    /**
     * @class BananaSimRecorder
     * @brief Register mechanisms once, Start(), Update() every RobotPeriodic().
     *
     * Sampling: 50 Hz from Update() by default (10 Hz while disabled), or an
     * opt-in Notifier at up to 200 Hz via EnableHighRate(). Every frame is
     * stamped with the FPGA sample time (when the getters ran), never
     * publish/arrival time. One Test-mode enable = one recording; disabling
     * finalizes its SHA-verified bundle.
     */
    class BananaSimRecorder
    {
    public:
        explicit BananaSimRecorder(std::string robotName = "FRCRobot")
            : m_robotName(robotName.empty() ? "FRCRobot" : std::move(robotName)),
              // BANANASIM-2027-ALPHA: wpilib-notifier-construct — recheck frc::Notifier callback constructor on the WPILib 2027 alpha/release.
              m_notifier([this] { HighRateTick(); })
        {
        }

        ~BananaSimRecorder()
        {
            // BANANASIM-2027-ALPHA: wpilib-notifier-stop — recheck frc::Notifier::Stop() on the WPILib 2027 alpha/release.
            m_notifier.Stop();
        }

        BananaSimRecorder(const BananaSimRecorder&) = delete;
        BananaSimRecorder& operator=(const BananaSimRecorder&) = delete;
        BananaSimRecorder(BananaSimRecorder&&) = delete;
        BananaSimRecorder& operator=(BananaSimRecorder&&) = delete;

        bool IsStarted() const { return m_started; }
        uint32_t SchemaHash() const { return m_schemaHash; }
        uint32_t BootId() const { return m_bootId; }
        uint32_t CurrentRecordingId() const { return m_currentRecordingId.load(); }

        // ------------------------------------------------------------------
        // Registration (call once, before Start(); rejected after Start())
        // ------------------------------------------------------------------

        /// Battery voltage from RobotController, plus an optional total
        /// current getter (A). Without the getter, totalCurrent streams NaN.
        void AddBattery(std::function<double()> totalCurrentA = nullptr)
        {
            Mechanism mech;
            mech.name = "Battery";
            mech.kind = "battery";
            mech.batteryCurrentFn = std::move(totalCurrentA);
            AddMechanism(std::move(mech),
                         {{"vbat", "V"}, {"totalCurrent", "A"}});
        }

        /// IMU channels for sensor-noise calibration (stationary Allan fit).
        void AddIMU(std::string name, std::function<ImuSample()> fn)
        {
            Mechanism mech;
            mech.name = std::move(name);
            mech.kind = "imu";
            mech.imuFn = std::move(fn);
            AddMechanism(std::move(mech),
                {{"gyroRateX","rad/s"},{"gyroRateY","rad/s"},{"gyroRateZ","rad/s"},
                 {"accelX","m/s^2"},{"accelY","m/s^2"},{"accelZ","m/s^2"},{"yaw","rad"}});
        }

        void AddSwerve(std::string name, std::function<SwerveSample()> fn,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            Mechanism mech;
            mech.name = std::move(name);
            mech.kind = "swerve";
            mech.swerveFn = std::move(fn);
            mech.units = units;
            std::vector<ChannelSpec> channels;
            static constexpr const char* kModules[4] = {"FL", "FR", "BL", "BR"};
            for (const char* module : kModules)
            {
                AppendMechChannels(channels, std::string(module) + ".steer", "rad", "rad/s", units);
                AppendMechChannels(channels, std::string(module) + ".drive", "rad", "rad/s", units);
            }
            channels.push_back({"chassis.vx", "m/s"});
            channels.push_back({"chassis.vy", "m/s"});
            channels.push_back({"chassis.omega", "rad/s"});
            channels.push_back({"gyroYaw", "rad"});
            AddMechanism(std::move(mech), std::move(channels));
        }

        void AddElevator(std::string name, std::function<MechSample()> fn,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            AddSingle(std::move(name), "elevator", std::move(fn), "m", "m/s", units);
        }

        /// Arm covers arm/hood/wrist/turret/four-bar style rotary joints; the
        /// fitter is chosen from the mechanism's sidecar role on the desktop.
        void AddArm(std::string name, std::function<MechSample()> fn,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            AddSingle(std::move(name), "arm", std::move(fn), "rad", "rad/s", units);
        }

        void AddFlywheel(std::string name, std::function<MechSample()> fn,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            AddSingle(std::move(name), "flywheel", std::move(fn), "rad", "rad/s", units);
        }

        void AddRoller(std::string name, std::function<MechSample()> fn,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            AddSingle(std::move(name), "roller", std::move(fn), "rad", "rad/s", units);
        }

        void AddDifferential(std::string name, std::function<std::array<MechSample, 2>()> fn,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            AddPair(std::move(name), "differential", std::move(fn), units);
        }

        void AddCoupling(std::string name, std::function<std::array<MechSample, 2>()> fn,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            AddPair(std::move(name), "coupling", std::move(fn), units);
        }

        /// Registers a Limelight NT table (e.g. "limelight-front") for botpose
        /// + report channels. The recorder only subscribes; it never writes
        /// to the Limelight table.
        void AddLimelight(std::string ntTableName)
        {
            if (!CheckRegistrationOpen())
            {
                return;
            }
            while (!ntTableName.empty() && ntTableName.front() == '/')
            {
                ntTableName.erase(ntTableName.begin());
            }
            if (ntTableName.empty() ||
                std::find(m_limelightNames.begin(), m_limelightNames.end(), ntTableName) != m_limelightNames.end())
            {
                detail::ReportWarningLiteral("BananaSimRecorder: AddLimelight ignored (empty or duplicate table name).");
                return;
            }
            m_limelightNames.push_back(std::move(ntTableName));
        }

        void SetPoseSource(std::function<frc::Pose2d()> fn)
        {
            if (!CheckRegistrationOpen())
            {
                return;
            }
            m_poseKind = PoseKind::Pose2d;
            m_pose2dFn = std::move(fn);
            m_pose3dFn = nullptr;
        }

        void SetPoseSource(std::function<frc::Pose3d()> fn)
        {
            if (!CheckRegistrationOpen())
            {
                return;
            }
            m_poseKind = PoseKind::Pose3d;
            m_pose3dFn = std::move(fn);
            m_pose2dFn = nullptr;
        }

        /// Declares position soft limits (mechanism SI) for a registered
        /// mechanism. Ignored with a warning for MotorRotations
        /// mechanisms: the recorder does not know the gearing, so it
        /// cannot compare motor rotations against SI limits. Breaches
        /// are flagged in State (softLimitFlags) and latched into the
        /// recording, but NEVER enforced: stopping is your code's job.
        /// May be called before or after Start(); the name must match a
        /// registered single/pair mechanism.
        void SetSoftLimits(std::string name, double minPos, double maxPos)
        {
            if (minPos > maxPos)
            {
                std::swap(minPos, maxPos);
            }
            m_softLimitSpecs[name] = {minPos, maxPos};
            if (m_started)
            {
                RebuildSoftLimits();
            }
        }

        /// Main-thread hook run at the top of every Update(), before sampling.
        /// The CTRE/REV adapters register their cache refresh here so
        /// high-rate getters never touch vendor APIs off the main thread.
        /// Register before Start(), like mechanisms.
        void AddMainThreadUpdateHook(std::function<void()> fn)
        {
            if (!CheckRegistrationOpen() || !fn)
            {
                return;
            }
            m_updateHooks.push_back(std::move(fn));
        }

        // ------------------------------------------------------------------
        // Lifecycle
        // ------------------------------------------------------------------

        /// Publishes Schema/State and starts streaming. Call once after all
        /// registration. A second Start() is rejected so the schema hash and
        /// boot id stay stable.
        void Start(nt::NetworkTableInstance inst = nt::NetworkTableInstance::GetDefault())
        {
            if (m_started)
            {
                detail::ReportWarningLiteral("BananaSimRecorder: Start() called twice; second call ignored.");
                return;
            }
            m_inst = inst;
            m_bootId = GenerateBootId();
            BuildChannelLayout();
            m_schemaJson = BuildSchemaJson();
            InitPubSub();
            AllocateRing();
            m_started = true;
            PublishString(m_protoVerPub, PROTOCOL_VERSION);
            PublishString(m_schemaPub, m_schemaJson);
            m_stateDirty = true;
            PublishState(detail::NowS(), ReadDsCached());
            if (m_highRatePeriodS > 0.0)
            {
                StartNotifier();
            }
        }

        /// Call every RobotPeriodic(), in all modes. Samples (or drains
        /// high-rate samples), publishes frames, handles Test-enable edges,
        /// services desktop Requests, and bumps the alive counter.
        void Update()
        {
            if (!m_started)
            {
                return;
            }
            const double nowS = detail::NowS();
            ++m_aliveCounter;

            for (const auto& hook : m_updateHooks)
            {
                try
                {
                    hook();
                }
                catch (...)
                {
                    WarnOnceGetterThrew();
                }
            }

            const detail::DsSnapshot ds = detail::ReadDriverStation();
            CacheDsForNotifier(ds);

            // Edges before sampling: the first enabled Test frame belongs to
            // the recording, the first disabled frame does not.
            const bool testEnabled = ds.enabled && ds.test;
            if (testEnabled && !m_prevTestEnabled)
            {
                OpenRecording();
            }
            else if (!testEnabled && m_prevTestEnabled)
            {
                FinalizeRecording();
            }
            m_prevTestEnabled = testEnabled;

            if (!m_highRateActive.load())
            {
                const bool due = ds.enabled || m_lastSampleS < 0.0 ||
                                 (nowS - m_lastSampleS) >= kDisabledPeriodS - 1e-9;
                if (due)
                {
                    SampleFrame(nowS, ds, false);
                    m_lastSampleS = nowS;
                }
            }

            const bool streamFrames = !(ds.fmsAttached && !m_streamOnFms);
            PublishPendingFrames(streamFrames);
            ServiceRequests(nowS, ds);
            MaybePublishState(nowS, ds);
        }

        /// Opt-in Notifier sampling at up to 200 Hz (period is clamped to
        /// >= 5 ms; a non-positive period disables high-rate). Getters then
        /// run on the Notifier thread and MUST be thread-safe and
        /// non-blocking. The CTRE/REV adapters satisfy this by caching
        /// values refreshed on the main thread in Update(); hand-written
        /// lambdas that touch robot state must be made thread-safe by you
        /// or stay at the default 50 Hz. While disabled, sampling still
        /// decimates to 10 Hz. Frames are published in batches from Update().
        void EnableHighRate(units::second_t period)
        {
            // BANANASIM-2027-ALPHA: wpilib-units-second — recheck units::second_t value access on the WPILib 2027 alpha/release.
            const double periodS = period.value();
            if (periodS <= 0.0)
            {
                m_highRatePeriodS = 0.0;
                if (m_started)
                {
                    m_notifier.Stop();
                    m_highRateActive.store(false);
                    ResizeRingPreserving();
                }
                return;
            }
            if (periodS < kMinHighRatePeriodS)
            {
                detail::ReportWarningLiteral("BananaSimRecorder: EnableHighRate period clamped to 5 ms (200 Hz max).");
            }
            m_highRatePeriodS = std::max(periodS, kMinHighRatePeriodS);
            if (m_started)
            {
                m_notifier.Stop();
                ResizeRingPreserving();
                StartNotifier();
            }
        }

        /// Ring buffer length in seconds of samples at the current rate
        /// (default 600 = 10 min; about 12 MB at 50 Hz for a typical robot,
        /// proportionally more at high rate). Resizing keeps the newest frames.
        void SetBufferSeconds(double seconds)
        {
            m_bufferSeconds = std::clamp(seconds, 1.0, 3600.0);
            if (m_started)
            {
                ResizeRingPreserving();
            }
        }

        /// Default false: while FMS is connected, publish state only (no
        /// frames). Set true in robot code to deliberately stream at an
        /// event (e.g. for MatchRecorder). Backfill/bundle transfers still
        /// never run while FMS-enabled.
        void SetStreamOnFms(bool on)
        {
            m_streamOnFms = on;
            m_stateDirty = true;
        }

        // ------------------------------------------------------------------
        // Per-test metadata (call in TestInit; also honored mid-recording)
        // ------------------------------------------------------------------

        /// Label for the next recording (or rename the running one). Without
        /// it, recordings auto-name test_001, test_002, ... per boot.
        void SetTestLabel(std::string label)
        {
            if (m_recordingState == RecordingState::Recording)
            {
                if (!label.empty())
                {
                    m_recording.label = std::move(label);
                    m_stateDirty = true;
                }
                return;
            }
            m_pendingLabel = std::move(label);
        }

        /// Marks which registered mechanisms get fitted (everything
        /// registered is always streamed). Default: all registered.
        void SetActive(std::initializer_list<std::string> names)
        {
            SetActive(std::vector<std::string>(names.begin(), names.end()));
        }

        void SetActive(std::vector<std::string> names)
        {
            std::vector<std::string> valid;
            for (const std::string& name : names)
            {
                const bool known = std::any_of(m_mechanisms.begin(), m_mechanisms.end(),
                                               [&](const Mechanism& m) { return m.name == name; });
                if (!known)
                {
                    detail::ReportWarningLiteral("BananaSimRecorder: SetActive name is not a registered mechanism; ignored.");
                    continue;
                }
                if (std::find(valid.begin(), valid.end(), name) == valid.end())
                {
                    valid.push_back(name);
                }
            }
            if (m_recordingState == RecordingState::Recording)
            {
                m_recording.active = valid;
                m_stateDirty = true;
            }
            else
            {
                m_pendingActive = std::move(valid);
                m_pendingActiveSet = true;
            }
        }

        /// Optional timeline marker ("hit top") attached to the running
        /// recording, or queued for the next one.
        void MarkEvent(std::string text)
        {
            if (text.size() > 256u)
            {
                text.resize(256u);
            }
            EventMarker event;
            event.fpgaTimeS = detail::NowS();
            event.text = std::move(text);
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_recordingState == RecordingState::Recording)
            {
                event.seq = m_nextSeq;
                if (m_recording.events.size() < kMaxEventsPerRecording)
                {
                    m_recording.events.push_back(std::move(event));
                }
                m_stateDirty = true;
            }
            else if (m_pendingEvents.size() < kMaxEventsPerRecording)
            {
                m_pendingEvents.push_back(std::move(event));
            }
        }

    private:
        static constexpr double kDisabledPeriodS = 0.1;      ///< 10 Hz while disabled
        static constexpr double kMinHighRatePeriodS = 0.005; ///< 200 Hz cap
        static constexpr double kStatePeriodS = 0.5;         ///< State at 2 Hz + on change
        static constexpr size_t kMaxEventsPerRecording = 512;
        static constexpr size_t kPublishBatchFrames = 64;
        static constexpr size_t kPublishMaxFramesPerUpdate = 512;
        static constexpr size_t kBackfillMaxFramesPerRequest = 2000;
        static constexpr double kBackfillMinIntervalS = 0.1;
        static constexpr uint32_t kRollingBackfillWindowFrames = 1000;       ///< newest seqs servable by BACKFILL_ROLLING (5 s at 200 Hz)
        static constexpr size_t kRollingBackfillMaxFramesPerRequest = 400;
        static constexpr double kBundleMinIntervalS = 1.0;

        enum class PoseKind { None, Pose2d, Pose3d };
        enum class RecordingState { Idle, Recording, Ready };

        struct ChannelSpec
        {
            std::string key;
            std::string unit;
            std::string unitKind = "mechanismSI";
        };

        struct ChannelDesc
        {
            std::string key;
            std::string unit;
            std::string unitKind = "mechanismSI";
            size_t index = 0;
        };

        struct Mechanism
        {
            std::string name;
            std::string kind;
            SampleUnits units = SampleUnits::MechanismSI;
            std::vector<ChannelDesc> channels;
            std::vector<size_t> posChannelIndices; ///< for soft-limit flagging
            std::function<double()> batteryCurrentFn;
            std::function<MechSample()> singleFn;
            std::function<std::array<MechSample, 2>()> pairFn;
            std::function<SwerveSample()> swerveFn;
            std::function<ImuSample()> imuFn;
        };

        struct LimelightChannels
        {
            std::string table;
            std::vector<ChannelDesc> channels;
            // BANANASIM-2027-ALPHA: ntcore-subscriber-types — recheck nt::DoubleSubscriber/DoubleArraySubscriber types on the WPILib 2027 alpha/release.
            nt::DoubleSubscriber tvSub;
            nt::DoubleSubscriber txSub;
            nt::DoubleSubscriber tySub;
            nt::DoubleSubscriber taSub;
            nt::DoubleSubscriber tidSub;
            nt::DoubleSubscriber clSub;
            nt::DoubleSubscriber tlSub;
            nt::DoubleArraySubscriber botposeSub;
            nt::DoubleArraySubscriber botposeBlueSub;
            nt::DoubleArraySubscriber stddevsSub;
        };

        struct EventMarker
        {
            uint32_t seq = 0;
            double fpgaTimeS = 0.0;
            std::string text;
        };

        struct RecordingMeta
        {
            uint32_t id = 0;
            std::string label;
            std::vector<std::string> active;
            uint32_t firstSeq = 0;
            uint32_t lastSeq = 0;
            bool hasFrames = false;
            std::vector<EventMarker> events;
        };

        struct SoftLimit
        {
            std::string name;
            double minPos = 0.0;
            double maxPos = 0.0;
            std::vector<size_t> posChannelIndices;
        };

        // ---------------- registration helpers ----------------

        bool CheckRegistrationOpen()
        {
            if (m_started)
            {
                detail::ReportWarningLiteral("BananaSimRecorder: registration after Start() rejected (schema hash must stay stable).");
                return false;
            }
            return true;
        }

        static void AppendMechChannels(std::vector<ChannelSpec>& channels,
                                       const std::string& prefix,
                                       const char* posUnit,
                                       const char* velUnit,
                                       SampleUnits units = SampleUnits::MechanismSI)
        {
            const bool motor = units == SampleUnits::MotorRotations;
            const std::string kind = motor ? "motorRotations" : "mechanismSI";
            const std::string p = prefix.empty() ? "" : prefix + ".";
            channels.push_back({p + "appliedV", "V", "mechanismSI"});
            channels.push_back({p + "cmdMode", "mode", "mechanismSI"});
            channels.push_back({p + "cmdDemand", "demand", kind});
            channels.push_back({p + "pos", motor ? "motorRot" : posUnit, kind});
            channels.push_back({p + "vel", motor ? "motorRot/s" : velUnit, kind});
            channels.push_back({p + "statorA", "A", "mechanismSI"});
            channels.push_back({p + "supplyA", "A", "mechanismSI"});
        }

        void AddSingle(std::string name, const char* kind,
                       std::function<MechSample()> fn,
                       const char* posUnit, const char* velUnit,
                       SampleUnits units = SampleUnits::MechanismSI)
        {
            Mechanism mech;
            mech.name = std::move(name);
            mech.kind = kind;
            mech.units = units;
            mech.singleFn = std::move(fn);
            std::vector<ChannelSpec> channels;
            AppendMechChannels(channels, "", posUnit, velUnit, units);
            AddMechanism(std::move(mech), std::move(channels));
        }

        void AddPair(std::string name, const char* kind,
                     std::function<std::array<MechSample, 2>()> fn,
                     SampleUnits units = SampleUnits::MechanismSI)
        {
            Mechanism mech;
            mech.name = std::move(name);
            mech.kind = kind;
            mech.units = units;
            mech.pairFn = std::move(fn);
            std::vector<ChannelSpec> channels;
            AppendMechChannels(channels, "A", "rad", "rad/s", units);
            AppendMechChannels(channels, "B", "rad", "rad/s", units);
            AddMechanism(std::move(mech), std::move(channels));
        }

        void AddMechanism(Mechanism mech, std::vector<ChannelSpec> channelSpecs)
        {
            if (!CheckRegistrationOpen())
            {
                return;
            }
            const bool hasGetter = mech.kind == "battery" || mech.singleFn || mech.pairFn || mech.swerveFn || mech.imuFn;
            const bool duplicate = std::any_of(m_mechanisms.begin(), m_mechanisms.end(),
                                               [&](const Mechanism& m) { return m.name == mech.name; });
            if (mech.name.empty() || duplicate || !hasGetter)
            {
                detail::ReportWarningLiteral("BananaSimRecorder: mechanism registration ignored (empty/duplicate name or null getter).");
                return;
            }
            for (const ChannelSpec& spec : channelSpecs)
            {
                ChannelDesc desc;
                desc.key = spec.key;
                desc.unit = spec.unit;
                desc.unitKind = spec.unitKind;
                desc.index = m_nextMechanismChannel++;
                if (spec.key == "pos" || spec.key == "A.pos" || spec.key == "B.pos")
                {
                    mech.posChannelIndices.push_back(desc.index);
                }
                mech.channels.push_back(std::move(desc));
            }
            m_mechanisms.push_back(std::move(mech));
        }

        // ---------------- layout / schema ----------------

        void BuildChannelLayout()
        {
            size_t next = m_nextMechanismChannel;
            m_poseChannels.clear();
            if (m_poseKind == PoseKind::Pose2d)
            {
                for (const ChannelSpec& spec : {ChannelSpec{"x", "m"}, {"y", "m"}, {"yaw", "rad"}})
                {
                    m_poseChannels.push_back({spec.key, spec.unit, spec.unitKind, next++});
                }
            }
            else if (m_poseKind == PoseKind::Pose3d)
            {
                for (const ChannelSpec& spec : {ChannelSpec{"x", "m"}, {"y", "m"}, {"z", "m"},
                                                {"roll", "rad"}, {"pitch", "rad"}, {"yaw", "rad"}})
                {
                    m_poseChannels.push_back({spec.key, spec.unit, spec.unitKind, next++});
                }
            }
            m_limelights.clear();
            for (const std::string& table : m_limelightNames)
            {
                LimelightChannels ll;
                ll.table = table;
                static const ChannelSpec kSpecs[] = {
                    {"tv", "bool"}, {"tx", "deg"}, {"ty", "deg"}, {"ta", "%"},
                    {"tid", "id"}, {"cl", "ms"}, {"tl", "ms"},
                    {"botpose.x", "m"}, {"botpose.y", "m"}, {"botpose.z", "m"},
                    {"botpose.roll", "deg"}, {"botpose.pitch", "deg"}, {"botpose.yaw", "deg"},
                    {"botpose.latencyMs", "ms"}, {"botpose.tagCount", "count"},
                    {"botpose.tagSpan", "m"}, {"botpose.avgTagDist", "m"}, {"botpose.avgTagArea", "%"},
                    {"stddev.x", "m"}, {"stddev.y", "m"}, {"stddev.z", "m"},
                    {"stddev.roll", "deg"}, {"stddev.pitch", "deg"}, {"stddev.yaw", "deg"},
                };
                for (const ChannelSpec& spec : kSpecs)
                {
                    ll.channels.push_back({spec.key, spec.unit, spec.unitKind, next++});
                }
                m_limelights.push_back(std::move(ll));
            }
            m_channelCount = next;
            m_frameBytes = FRAME_HEADER_BYTES + m_channelCount * 4u;
            RebuildSoftLimits();
        }

        void RebuildSoftLimits()
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_softLimits.clear();
            for (const auto& [name, range] : m_softLimitSpecs)
            {
                const auto it = std::find_if(m_mechanisms.begin(), m_mechanisms.end(),
                                             [&](const Mechanism& m) { return m.name == name; });
                if (it == m_mechanisms.end() || it->posChannelIndices.empty())
                {
                    detail::ReportWarningLiteral("BananaSimRecorder: SetSoftLimits name is not a registered single/pair mechanism; ignored.");
                    continue;
                }
                if (it->units == SampleUnits::MotorRotations)
                {
                    detail::ReportWarningLiteral("BananaSimRecorder: SetSoftLimits is mechanism SI but the mechanism streams motor rotations; ignored (desktop converts via sidecar).");
                    continue;
                }
                m_softLimits.push_back({name, range.first, range.second, it->posChannelIndices});
            }
        }

        static std::string ChannelsJson(const std::vector<ChannelDesc>& channels)
        {
            std::string out = "[";
            for (size_t i = 0; i < channels.size(); ++i)
            {
                if (i > 0) out.push_back(',');
                out += "{\"key\":" + detail::QuoteJson(channels[i].key) +
                       ",\"unit\":" + detail::QuoteJson(channels[i].unit) +
                       ",\"unitKind\":" + detail::QuoteJson(channels[i].unitKind) +
                       ",\"index\":" + std::to_string(channels[i].index) + "}";
            }
            out.push_back(']');
            return out;
        }

        std::string PoseKindString() const
        {
            switch (m_poseKind)
            {
            case PoseKind::Pose2d: return "pose2d";
            case PoseKind::Pose3d: return "pose3d";
            case PoseKind::None: default: return "none";
            }
        }

        std::string BuildSchemaJson()
        {
            // Hash covers the layout identity only (not bootId), so a retained
            // schema from a previous boot is keyed by schemaHash + bootId.
            std::string canonical = m_robotName + "|layout=" + std::to_string(FRAME_LAYOUT_VERSION);
            for (const Mechanism& mech : m_mechanisms)
            {
                canonical += "|mech:" + mech.name + ":" + mech.kind;
                for (const ChannelDesc& ch : mech.channels)
                {
                    canonical += "," + ch.key + "(" + ch.unit + ":" + ch.unitKind + ")";
                }
            }
            canonical += "|pose:" + PoseKindString();
            for (const ChannelDesc& ch : m_poseChannels)
            {
                canonical += "," + ch.key + "(" + ch.unit + ":" + ch.unitKind + ")";
            }
            for (const LimelightChannels& ll : m_limelights)
            {
                canonical += "|limelight:" + ll.table;
                for (const ChannelDesc& ch : ll.channels)
                {
                    canonical += "," + ch.key + "(" + ch.unit + ":" + ch.unitKind + ")";
                }
            }
            m_schemaHash = detail::Fnv1a32(canonical);

            std::string out = "{";
            out += "\"protocolVersion\":" + detail::QuoteJson(PROTOCOL_VERSION);
            out += ",\"robotName\":" + detail::QuoteJson(m_robotName);
            out += ",\"bootId\":" + std::to_string(m_bootId);
            out += ",\"schemaHash\":" + std::to_string(m_schemaHash);
            out += ",\"frameLayoutVersion\":" + std::to_string(FRAME_LAYOUT_VERSION);
            out += ",\"channelCount\":" + std::to_string(m_channelCount);
            out += ",\"mechanisms\":[";
            for (size_t i = 0; i < m_mechanisms.size(); ++i)
            {
                if (i > 0) out.push_back(',');
                out += "{\"name\":" + detail::QuoteJson(m_mechanisms[i].name) +
                       ",\"kind\":" + detail::QuoteJson(m_mechanisms[i].kind) +
                       ",\"channels\":" + ChannelsJson(m_mechanisms[i].channels) + "}";
            }
            out += "],\"poseSource\":{\"type\":" + detail::QuoteJson(PoseKindString()) +
                   ",\"channels\":" + ChannelsJson(m_poseChannels) + "}";
            out += ",\"limelights\":[";
            for (size_t i = 0; i < m_limelights.size(); ++i)
            {
                if (i > 0) out.push_back(',');
                out += "{\"name\":" + detail::QuoteJson(m_limelights[i].table) +
                       ",\"table\":" + detail::QuoteJson(m_limelights[i].table) +
                       ",\"channels\":" + ChannelsJson(m_limelights[i].channels) + "}";
            }
            out += "],\"channels\":[";
            bool first = true;
            auto appendFlat = [&](const std::string& owner, const std::vector<ChannelDesc>& channels) {
                for (const ChannelDesc& ch : channels)
                {
                    if (!first) out.push_back(',');
                    first = false;
                    out += "{\"index\":" + std::to_string(ch.index) +
                           ",\"key\":" + detail::QuoteJson(owner + "." + ch.key) +
                           ",\"unit\":" + detail::QuoteJson(ch.unit) +
                           ",\"unitKind\":" + detail::QuoteJson(ch.unitKind) +
                           ",\"mechanism\":" + detail::QuoteJson(owner) + "}";
                }
            };
            for (const Mechanism& mech : m_mechanisms)
            {
                appendFlat(mech.name, mech.channels);
            }
            if (m_poseKind != PoseKind::None)
            {
                appendFlat("pose", m_poseChannels);
            }
            for (const LimelightChannels& ll : m_limelights)
            {
                appendFlat(ll.table, ll.channels);
            }
            out += "]}";
            return out;
        }

        static uint32_t GenerateBootId()
        {
            static std::atomic<uint32_t> counter{0};
            std::random_device rd;
            uint32_t id = (static_cast<uint32_t>(rd()) << 1) ^ static_cast<uint32_t>(rd());
            const auto nowTicks = std::chrono::steady_clock::now().time_since_epoch().count();
            id ^= static_cast<uint32_t>(nowTicks) ^ static_cast<uint32_t>(nowTicks >> 32);
            id ^= (++counter) * 2654435761u;
            if ((id & 0xFFFFu) == 0u)
            {
                id |= 0x5A31u; // recordingId high half must be nonzero
            }
            return id == 0u ? 0x5A310001u : id;
        }

        // ---------------- NT plumbing ----------------

        void InitPubSub()
        {
            // BANANASIM-2027-ALPHA: ntcore-pubsub-options — recheck nt::PubSubOptions fields (sendAll/pollStorage/periodic/keepDuplicates) on the WPILib 2027 alpha/release.
            nt::PubSubOptions streamOpts;
            streamOpts.pollStorage = 1024;
            streamOpts.periodic = 0.005;
            streamOpts.sendAll = true;
            streamOpts.keepDuplicates = true;

            nt::PubSubOptions stateOpts = streamOpts;
            stateOpts.pollStorage = 32;

            nt::PubSubOptions requestOpts = streamOpts;
            requestOpts.pollStorage = 64;

            // BANANASIM-2027-ALPHA: ntcore-topic-publish — recheck GetStringTopic/GetRawTopic, Publish(), SetRetained(true) on the WPILib 2027 alpha/release.
            auto protoTopic = m_inst.GetStringTopic(TOPIC_PROTOCOL_VERSION);
            m_protoVerPub = protoTopic.Publish();
            protoTopic.SetRetained(true);

            auto schemaTopic = m_inst.GetStringTopic(TOPIC_SCHEMA);
            m_schemaPub = schemaTopic.Publish(stateOpts);
            schemaTopic.SetRetained(true);

            auto stateTopic = m_inst.GetStringTopic(TOPIC_STATE);
            m_statePub = stateTopic.Publish(stateOpts);
            stateTopic.SetRetained(true);

            auto metaTopic = m_inst.GetStringTopic(TOPIC_TRANSFER_META);
            m_transferMetaPub = metaTopic.Publish(stateOpts);
            metaTopic.SetRetained(true);

            m_framesPub = m_inst.GetRawTopic(TOPIC_FRAMES).Publish("raw", streamOpts);
            m_backfillPub = m_inst.GetRawTopic(TOPIC_BACKFILL).Publish("raw", streamOpts);
            m_transferChunkPub = m_inst.GetRawTopic(TOPIC_TRANSFER_CHUNK).Publish("raw", streamOpts);

            // BANANASIM-2027-ALPHA: ntcore-topic-subscribe — recheck StringTopic::Subscribe(default, options) on the WPILib 2027 alpha/release.
            m_requestSub = m_inst.GetStringTopic(TOPIC_REQUEST).Subscribe("", requestOpts);

            const double nan = std::numeric_limits<double>::quiet_NaN();
            for (LimelightChannels& ll : m_limelights)
            {
                const std::string base = "/" + ll.table + "/";
                // BANANASIM-2027-ALPHA: ntcore-limelight-subscribe — recheck DoubleTopic/DoubleArrayTopic Subscribe defaults on the WPILib 2027 alpha/release.
                ll.tvSub = m_inst.GetDoubleTopic(base + "tv").Subscribe(0.0);
                ll.txSub = m_inst.GetDoubleTopic(base + "tx").Subscribe(nan);
                ll.tySub = m_inst.GetDoubleTopic(base + "ty").Subscribe(nan);
                ll.taSub = m_inst.GetDoubleTopic(base + "ta").Subscribe(nan);
                ll.tidSub = m_inst.GetDoubleTopic(base + "tid").Subscribe(nan);
                ll.clSub = m_inst.GetDoubleTopic(base + "cl").Subscribe(nan);
                ll.tlSub = m_inst.GetDoubleTopic(base + "tl").Subscribe(nan);
                ll.botposeSub = m_inst.GetDoubleArrayTopic(base + "botpose").Subscribe({});
                ll.botposeBlueSub = m_inst.GetDoubleArrayTopic(base + "botpose_wpiblue").Subscribe({});
                ll.stddevsSub = m_inst.GetDoubleArrayTopic(base + "stddevs").Subscribe({});
            }
        }

        // BANANASIM-2027-ALPHA: ntcore-publisher-set — recheck StringPublisher/RawPublisher Set() overloads on the WPILib 2027 alpha/release.
        static void PublishString(nt::StringPublisher& pub, const std::string& value)
        {
            pub.Set(value);
        }

        static void PublishRaw(nt::RawPublisher& pub, const std::vector<uint8_t>& value)
        {
            pub.Set(value);
        }

        // ---------------- ring buffer (seq-indexed) ----------------

        size_t RingCapacityFrames() const
        {
            const double periodS = m_highRatePeriodS > 0.0 ? m_highRatePeriodS : 0.02;
            const double frames = std::ceil(m_bufferSeconds / periodS);
            return static_cast<size_t>(std::clamp(frames, 10.0, 2000000.0));
        }

        void AllocateRing()
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_ringCapacity = RingCapacityFrames();
            m_ring.assign(m_ringCapacity * m_frameBytes, 0);
            m_ringSeq.assign(m_ringCapacity, 0);
            m_ringValid.assign(m_ringCapacity, 0);
            m_ringCount = 0;
        }

        void ResizeRingPreserving()
        {
            std::vector<std::pair<uint32_t, std::vector<uint8_t>>> kept;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                const size_t newCapacity = RingCapacityFrames();
                if (newCapacity == m_ringCapacity)
                {
                    return;
                }
                const size_t keep = std::min(m_ringCount, newCapacity);
                kept.reserve(keep);
                for (size_t i = 0; i < keep; ++i)
                {
                    const uint32_t seq = m_nextSeq - static_cast<uint32_t>(keep - i);
                    std::vector<uint8_t> bytes;
                    if (GetFrameLocked(seq, bytes))
                    {
                        kept.emplace_back(seq, std::move(bytes));
                    }
                }
                m_ringCapacity = newCapacity;
                m_ring.assign(m_ringCapacity * m_frameBytes, 0);
                m_ringSeq.assign(m_ringCapacity, 0);
                m_ringValid.assign(m_ringCapacity, 0);
                m_ringCount = 0;
                for (const auto& [seq, bytes] : kept)
                {
                    InsertRingLocked(seq, bytes);
                }
                while (m_pendingPublish.size() > m_ringCapacity)
                {
                    m_pendingPublish.pop_front();
                }
            }
        }

        void InsertRingLocked(uint32_t seq, const std::vector<uint8_t>& bytes)
        {
            if (m_ringCapacity == 0 || bytes.size() != m_frameBytes)
            {
                return;
            }
            const size_t slot = seq % m_ringCapacity;
            if (!m_ringValid[slot])
            {
                ++m_ringCount;
            }
            std::memcpy(m_ring.data() + slot * m_frameBytes, bytes.data(), m_frameBytes);
            m_ringSeq[slot] = seq;
            m_ringValid[slot] = 1;
        }

        bool GetFrameLocked(uint32_t seq, std::vector<uint8_t>& out) const
        {
            if (m_ringCapacity == 0)
            {
                return false;
            }
            const size_t slot = seq % m_ringCapacity;
            if (!m_ringValid[slot] || m_ringSeq[slot] != seq)
            {
                return false;
            }
            const uint8_t* begin = m_ring.data() + slot * m_frameBytes;
            out.assign(begin, begin + m_frameBytes);
            return true;
        }

        bool GetFrame(uint32_t seq, std::vector<uint8_t>& out)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return GetFrameLocked(seq, out);
        }

        uint32_t BufferFirstSeqLocked() const
        {
            return m_ringCount == 0 ? m_nextSeq
                                    : m_nextSeq - static_cast<uint32_t>(m_ringCount);
        }

        // ---------------- sampling ----------------

        void WarnOnceGetterThrew()
        {
            if (!m_getterThrewWarned.exchange(true))
            {
                detail::ReportWarningLiteral("BananaSimRecorder: a registered getter/hook threw; that sample streams as NaN.");
            }
        }

        void CacheDsForNotifier(const detail::DsSnapshot& ds)
        {
            m_dsEnabled.store(ds.enabled);
            m_dsTest.store(ds.test);
            m_dsAuto.store(ds.autonomous);
            m_dsTeleop.store(ds.teleop);
            m_dsFms.store(ds.fmsAttached);
            m_dsMatchTimeS.store(static_cast<float>(ds.matchTimeS));
        }

        detail::DsSnapshot ReadDsCached() const
        {
            detail::DsSnapshot ds;
            ds.enabled = m_dsEnabled.load();
            ds.test = m_dsTest.load();
            ds.autonomous = m_dsAuto.load();
            ds.teleop = m_dsTeleop.load();
            ds.fmsAttached = m_dsFms.load();
            ds.matchTimeS = m_dsMatchTimeS.load();
            return ds;
        }

        void StartNotifier()
        {
            m_highRateActive.store(true);
            m_lastHighRateSampleS.store(-1.0);
            // BANANASIM-2027-ALPHA: wpilib-notifier-start — recheck frc::Notifier::StartPeriodic(units::second_t) on the WPILib 2027 alpha/release.
            m_notifier.StartPeriodic(units::second_t{m_highRatePeriodS});
        }

        void HighRateTick()
        {
            if (!m_started || !m_highRateActive.load())
            {
                return;
            }
            const double nowS = detail::NowS();
            // Disabled decimation to 10 Hz also applies at high rate. The
            // enabled flag is cached by Update(), so it can lag one loop.
            if (!m_dsEnabled.load() && m_lastHighRateSampleS.load() >= 0.0 &&
                (nowS - m_lastHighRateSampleS.load()) < kDisabledPeriodS - 1e-9)
            {
                return;
            }
            m_lastHighRateSampleS.store(nowS);
            SampleFrame(nowS, ReadDsCached(), true);
        }

        static void WriteMechSample(std::vector<float>& values, size_t base, const MechSample& sample)
        {
            values[base + 0] = static_cast<float>(sample.appliedVolts);
            values[base + 1] = static_cast<float>(static_cast<uint8_t>(sample.command.mode));
            values[base + 2] = static_cast<float>(sample.command.demand);
            values[base + 3] = static_cast<float>(sample.position);
            values[base + 4] = static_cast<float>(sample.velocity);
            values[base + 5] = static_cast<float>(sample.statorCurrentA);
            values[base + 6] = static_cast<float>(sample.supplyCurrentA);
        }

        void SampleFrame(double sampleTimeS, const detail::DsSnapshot& ds, bool highRate)
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            std::vector<float> values(m_channelCount, nan);

            for (const Mechanism& mech : m_mechanisms)
            {
                if (mech.channels.empty())
                {
                    continue;
                }
                const size_t base = mech.channels.front().index;
                try
                {
                    if (mech.kind == "battery")
                    {
                        values[base + 0] = static_cast<float>(detail::BatteryVoltageV());
                        if (mech.batteryCurrentFn)
                        {
                            values[base + 1] = static_cast<float>(mech.batteryCurrentFn());
                        }
                    }
                    else if (mech.imuFn)
                    {
                        const ImuSample imu = mech.imuFn();
                        values[base+0]=float(imu.gyroRateXRadS); values[base+1]=float(imu.gyroRateYRadS);
                        values[base+2]=float(imu.gyroRateZRadS); values[base+3]=float(imu.accelXMps2);
                        values[base+4]=float(imu.accelYMps2); values[base+5]=float(imu.accelZMps2);
                        values[base+6]=float(imu.yawRad);
                    }
                    else if (mech.singleFn)
                    {
                        WriteMechSample(values, base, mech.singleFn());
                    }
                    else if (mech.pairFn)
                    {
                        const std::array<MechSample, 2> pair = mech.pairFn();
                        WriteMechSample(values, base, pair[0]);
                        WriteMechSample(values, base + 7, pair[1]);
                    }
                    else if (mech.swerveFn)
                    {
                        const SwerveSample swerve = mech.swerveFn();
                        size_t offset = base;
                        for (const SwerveModuleSample& module : swerve.modules)
                        {
                            WriteMechSample(values, offset, module.steer);
                            WriteMechSample(values, offset + 7, module.drive);
                            offset += 14;
                        }
                        // BANANASIM-2027-ALPHA: wpilib-chassis-speeds — recheck frc::ChassisSpeeds vx/vy/omega units access on the WPILib 2027 alpha/release.
                        values[offset + 0] = static_cast<float>(swerve.measuredSpeeds.vx.value());
                        values[offset + 1] = static_cast<float>(swerve.measuredSpeeds.vy.value());
                        values[offset + 2] = static_cast<float>(swerve.measuredSpeeds.omega.value());
                        values[offset + 3] = static_cast<float>(swerve.gyroYawRad);
                    }
                }
                catch (...)
                {
                    WarnOnceGetterThrew();
                }
            }

            try
            {
                if (m_poseKind == PoseKind::Pose2d && m_pose2dFn)
                {
                    const frc::Pose2d pose = m_pose2dFn();
                    // BANANASIM-2027-ALPHA: wpilib-pose2d — recheck frc::Pose2d X/Y/Rotation units access on the WPILib 2027 alpha/release.
                    values[m_poseChannels[0].index] = static_cast<float>(pose.X().value());
                    values[m_poseChannels[1].index] = static_cast<float>(pose.Y().value());
                    values[m_poseChannels[2].index] = static_cast<float>(pose.Rotation().Radians().value());
                }
                else if (m_poseKind == PoseKind::Pose3d && m_pose3dFn)
                {
                    const frc::Pose3d pose = m_pose3dFn();
                    // BANANASIM-2027-ALPHA: wpilib-pose3d — recheck frc::Pose3d/Rotation3d X/Y/Z units access on the WPILib 2027 alpha/release.
                    values[m_poseChannels[0].index] = static_cast<float>(pose.X().value());
                    values[m_poseChannels[1].index] = static_cast<float>(pose.Y().value());
                    values[m_poseChannels[2].index] = static_cast<float>(pose.Z().value());
                    values[m_poseChannels[3].index] = static_cast<float>(pose.Rotation().X().value());
                    values[m_poseChannels[4].index] = static_cast<float>(pose.Rotation().Y().value());
                    values[m_poseChannels[5].index] = static_cast<float>(pose.Rotation().Z().value());
                }
            }
            catch (...)
            {
                WarnOnceGetterThrew();
            }

            for (const LimelightChannels& ll : m_limelights)
            {
                SampleLimelight(ll, values);
            }

            uint8_t flags = 0;
            if (ds.enabled) flags |= FrameFlags::Enabled;
            if (ds.test) flags |= FrameFlags::Test;
            if (ds.autonomous) flags |= FrameFlags::Auto;
            if (ds.teleop) flags |= FrameFlags::Teleop;
            if (ds.fmsAttached) flags |= FrameFlags::Fms;
            if (highRate) flags |= FrameFlags::HighRate;

            const uint32_t recordingId = m_currentRecordingId.load();

            std::vector<SoftLimit> softLimits;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                softLimits = m_softLimits;
            }
            std::vector<std::string> breached;
            for (const SoftLimit& limit : softLimits)
            {
                for (const size_t index : limit.posChannelIndices)
                {
                    const float pos = values[index];
                    if (std::isfinite(pos) && (pos < limit.minPos || pos > limit.maxPos))
                    {
                        breached.push_back(limit.name);
                        break;
                    }
                }
            }

            std::lock_guard<std::mutex> lock(m_mutex);
            const uint32_t seq = m_nextSeq++;
            std::vector<uint8_t> bytes = detail::EncodeFrame(
                flags, m_schemaHash, seq, recordingId, sampleTimeS,
                static_cast<float>(ds.matchTimeS), values);
            InsertRingLocked(seq, bytes);
            if (recordingId != 0 && recordingId == m_currentRecordingId.load())
            {
                m_recordingHasFrames.store(true);
                m_recordingLastSeq.store(seq);
            }
            m_softLimitFlags = breached;
            if (recordingId != 0)
            {
                for (const std::string& name : breached)
                {
                    if (std::find(m_softLimitLatched.begin(), m_softLimitLatched.end(), name) ==
                        m_softLimitLatched.end())
                    {
                        m_softLimitLatched.push_back(name);
                    }
                }
            }
            m_pendingPublish.emplace_back(seq, std::move(bytes));
            while (m_pendingPublish.size() > m_ringCapacity)
            {
                m_pendingPublish.pop_front(); // back-fill can recover these
            }
        }

        void SampleLimelight(const LimelightChannels& ll, std::vector<float>& values) const
        {
            if (ll.channels.empty())
            {
                return;
            }
            const size_t base = ll.channels.front().index;
            try
            {
                // BANANASIM-2027-ALPHA: ntcore-subscriber-get — recheck DoubleSubscriber/DoubleArraySubscriber Get() on the WPILib 2027 alpha/release.
                const double tv = ll.tvSub.Get();
                values[base + 0] = static_cast<float>(tv);
                values[base + 5] = static_cast<float>(ll.clSub.Get());
                values[base + 6] = static_cast<float>(ll.tlSub.Get());
                if (tv < 0.5)
                {
                    return; // no target: tx/ty/ta/tid/botpose/stddev stay NaN, never stale zeros
                }
                values[base + 1] = static_cast<float>(ll.txSub.Get());
                values[base + 2] = static_cast<float>(ll.tySub.Get());
                values[base + 3] = static_cast<float>(ll.taSub.Get());
                values[base + 4] = static_cast<float>(ll.tidSub.Get());

                std::vector<double> botpose = ll.botposeBlueSub.Get();
                if (botpose.size() < 11u)
                {
                    botpose = ll.botposeSub.Get();
                }
                if (botpose.size() >= 11u)
                {
                    for (size_t i = 0; i < 11u; ++i)
                    {
                        values[base + 7 + i] = static_cast<float>(botpose[i]);
                    }
                }
                const std::vector<double> stddevs = ll.stddevsSub.Get();
                for (size_t i = 0; i < std::min<size_t>(stddevs.size(), 6u); ++i)
                {
                    values[base + 18 + i] = static_cast<float>(stddevs[i]);
                }
            }
            catch (...)
            {
                // NT reads are not user getters; leave NaNs rather than warn-spam.
            }
        }

        void PublishPendingFrames(bool streamFrames)
        {
            std::deque<std::pair<uint32_t, std::vector<uint8_t>>> drained;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (!streamFrames)
                {
                    m_pendingPublish.clear(); // ring still records; state-only on FMS
                    return;
                }
                const size_t take = std::min(m_pendingPublish.size(), kPublishMaxFramesPerUpdate);
                for (size_t i = 0; i < take; ++i)
                {
                    drained.push_back(std::move(m_pendingPublish.front()));
                    m_pendingPublish.pop_front();
                }
            }
            std::vector<uint8_t> message;
            size_t inMessage = 0;
            for (const auto& [seq, bytes] : drained)
            {
                (void)seq;
                message.insert(message.end(), bytes.begin(), bytes.end());
                if (++inMessage >= kPublishBatchFrames)
                {
                    PublishRaw(m_framesPub, message);
                    message.clear();
                    inMessage = 0;
                }
            }
            if (!message.empty())
            {
                PublishRaw(m_framesPub, message);
            }
        }

        // ---------------- recording lifecycle ----------------

        std::vector<std::string> DefaultActive() const
        {
            std::vector<std::string> names;
            for (const Mechanism& mech : m_mechanisms)
            {
                names.push_back(mech.name);
            }
            return names;
        }

        void OpenRecording()
        {
            uint32_t counter = ++m_recordingCounter;
            while ((counter & 0xFFFFu) == 0u)
            {
                counter = ++m_recordingCounter;
            }
            RecordingMeta meta;
            meta.id = ((m_bootId & 0xFFFFu) << 16) | (counter & 0xFFFFu);
            if (!m_pendingLabel.empty())
            {
                meta.label = m_pendingLabel;
            }
            else
            {
                char buf[32];
                std::snprintf(buf, sizeof(buf), "test_%03u", counter);
                meta.label = buf;
            }
            meta.active = m_pendingActiveSet ? m_pendingActive : DefaultActive();
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                meta.firstSeq = m_nextSeq;
                meta.lastSeq = m_nextSeq - 1u;
                meta.events = m_pendingEvents;
                for (EventMarker& event : meta.events)
                {
                    event.seq = meta.firstSeq;
                }
                m_pendingEvents.clear();
                m_softLimitLatched.clear();
            }
            m_recording = std::move(meta);
            m_recordingState = RecordingState::Recording;
            m_bundleAvailable = false;
            m_bundleAcked = false;
            m_bundleChunks.clear();
            m_bundleMetaJson.clear();
            m_pendingLabel.clear();
            m_pendingActive.clear();
            m_pendingActiveSet = false;
            m_recordingHasFrames.store(false);
            m_recordingLastSeq.store(m_recording.lastSeq);
            m_currentRecordingId.store(m_recording.id);
            m_stateDirty = true;
        }

        std::string EventsJson(const std::vector<EventMarker>& events) const
        {
            std::string out = "[";
            for (size_t i = 0; i < events.size(); ++i)
            {
                if (i > 0) out.push_back(',');
                out += "{\"seq\":" + std::to_string(events[i].seq) +
                       ",\"fpgaTimeS\":" + detail::FormatDouble(events[i].fpgaTimeS) +
                       ",\"text\":" + detail::QuoteJson(events[i].text) + "}";
            }
            out.push_back(']');
            return out;
        }

        void FinalizeRecording()
        {
            m_currentRecordingId.store(0);
            if (m_recordingState != RecordingState::Recording)
            {
                return;
            }
            m_recordingState = RecordingState::Ready;
            m_recording.hasFrames = m_recordingHasFrames.load();
            if (m_recording.hasFrames)
            {
                m_recording.lastSeq = m_recordingLastSeq.load();
            }

            // Collect the recording's frames from the ring, in seq order.
            std::vector<uint8_t> framesPayload;
            uint32_t present = 0;
            uint32_t actualFirst = m_recording.firstSeq;
            uint32_t actualLast = m_recording.lastSeq;
            bool haveActual = false;
            if (m_recording.hasFrames)
            {
                const int64_t span = detail::SeqDistance(m_recording.firstSeq, m_recording.lastSeq);
                for (int64_t i = 0; i <= span; ++i)
                {
                    const uint32_t seq = m_recording.firstSeq + static_cast<uint32_t>(i);
                    std::vector<uint8_t> bytes;
                    if (!GetFrame(seq, bytes))
                    {
                        continue;
                    }
                    detail::FrameHeader header;
                    if (!detail::DecodeFrameHeader(bytes.data(), bytes.size(), header) ||
                        header.recordingId != m_recording.id ||
                        header.schemaHash != m_schemaHash)
                    {
                        continue;
                    }
                    if (!haveActual)
                    {
                        actualFirst = seq;
                        haveActual = true;
                    }
                    actualLast = seq;
                    ++present;
                    framesPayload.insert(framesPayload.end(), bytes.begin(), bytes.end());
                }
            }
            const uint32_t expected = m_recording.hasFrames
                ? static_cast<uint32_t>(detail::SeqDistance(m_recording.firstSeq, m_recording.lastSeq) + 1)
                : 0u;
            const bool truncated = present < expected;

            std::vector<std::string> latched;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                latched = m_softLimitLatched;
            }

            const std::string metaJson =
                "{\"recordingId\":" + std::to_string(m_recording.id) +
                ",\"bootId\":" + std::to_string(m_bootId) +
                ",\"schemaHash\":" + std::to_string(m_schemaHash) +
                ",\"label\":" + detail::QuoteJson(m_recording.label) +
                ",\"active\":" + detail::StringArrayJson(m_recording.active) +
                ",\"firstSeq\":" + std::to_string(m_recording.firstSeq) +
                ",\"lastSeq\":" + std::to_string(m_recording.lastSeq) +
                ",\"bundleFirstSeq\":" + std::to_string(haveActual ? actualFirst : m_recording.firstSeq) +
                ",\"bundleLastSeq\":" + std::to_string(haveActual ? actualLast : m_recording.lastSeq) +
                ",\"frameCount\":" + std::to_string(present) +
                ",\"expectedFrameCount\":" + std::to_string(expected) +
                ",\"truncated\":" + detail::BoolJson(truncated) +
                ",\"channelCount\":" + std::to_string(m_channelCount) +
                ",\"frameBytes\":" + std::to_string(m_frameBytes) +
                ",\"events\":" + EventsJson(m_recording.events) +
                ",\"softLimitLatched\":" + detail::StringArrayJson(latched) + "}";

            std::vector<uint8_t> payload;
            payload.insert(payload.end(), {'B', 'S', 'B', '1'});
            detail::WriteU32LE(payload, static_cast<uint32_t>(m_schemaJson.size()));
            payload.insert(payload.end(), m_schemaJson.begin(), m_schemaJson.end());
            detail::WriteU32LE(payload, static_cast<uint32_t>(metaJson.size()));
            payload.insert(payload.end(), metaJson.begin(), metaJson.end());
            payload.insert(payload.end(), framesPayload.begin(), framesPayload.end());

            const std::string sha = detail::ComputeSha256Hex(payload);
            const uint32_t numChunks = static_cast<uint32_t>(
                (payload.size() + BUNDLE_CHUNK_BYTES - 1u) / BUNDLE_CHUNK_BYTES);
            m_bundleChunks.clear();
            m_bundleChunks.reserve(numChunks);
            for (uint32_t i = 0; i < numChunks; ++i)
            {
                const size_t offset = static_cast<size_t>(i) * BUNDLE_CHUNK_BYTES;
                const size_t len = std::min<size_t>(BUNDLE_CHUNK_BYTES, payload.size() - offset);
                m_bundleChunks.push_back(detail::EncodeChunkFrame(
                    m_recording.id, i, numChunks, payload.data() + offset, len));
            }

            m_bundleSha256 = sha;
            m_bundleMetaJson =
                "{\"bundleId\":" + detail::QuoteJson("rec_" + std::to_string(m_recording.id)) +
                ",\"bundleSeq\":" + std::to_string(m_recording.id) +
                ",\"recordingId\":" + std::to_string(m_recording.id) +
                ",\"bootId\":" + std::to_string(m_bootId) +
                ",\"robotName\":" + detail::QuoteJson(m_robotName) +
                ",\"schemaHash\":" + std::to_string(m_schemaHash) +
                ",\"label\":" + detail::QuoteJson(m_recording.label) +
                ",\"active\":" + detail::StringArrayJson(m_recording.active) +
                ",\"firstSeq\":" + std::to_string(m_recording.firstSeq) +
                ",\"lastSeq\":" + std::to_string(m_recording.lastSeq) +
                ",\"bundleFirstSeq\":" + std::to_string(haveActual ? actualFirst : m_recording.firstSeq) +
                ",\"bundleLastSeq\":" + std::to_string(haveActual ? actualLast : m_recording.lastSeq) +
                ",\"totalBytes\":" + std::to_string(payload.size()) +
                ",\"chunkSize\":" + std::to_string(BUNDLE_CHUNK_BYTES) +
                ",\"numChunks\":" + std::to_string(numChunks) +
                ",\"sha256\":" + detail::QuoteJson(sha) +
                ",\"sampleCount\":" + std::to_string(present) +
                ",\"frameCount\":" + std::to_string(present) +
                ",\"expectedFrameCount\":" + std::to_string(expected) +
                ",\"truncated\":" + detail::BoolJson(truncated) + "}";
            m_bundleAvailable = true;
            m_bundleAcked = false;
            PublishString(m_transferMetaPub, m_bundleMetaJson);
            m_stateDirty = true;
        }

        // ---------------- desktop requests ----------------

        void ServiceRequests(double nowS, const detail::DsSnapshot& ds)
        {
            // BANANASIM-2027-ALPHA: ntcore-subscriber-readqueue — recheck StringSubscriber::ReadQueue() sample shape on the WPILib 2027 alpha/release.
            const auto queue = m_requestSub.ReadQueue();
            const bool fmsEnabled = ds.fmsAttached && ds.enabled;
            for (const auto& sample : queue)
            {
                if (fmsEnabled)
                {
                    continue; // requests are ignored while FMS-enabled, no exceptions
                }
                detail::JsonValue request;
                if (!detail::JsonMiniParser::ParseObject(sample.value, request))
                {
                    continue;
                }
                if (request.GetString("type") == "BACKFILL_ROLLING")
                {
                    // MatchRecorder: short-gap recovery from the rolling ring,
                    // independent of Test recordings. Bounded to the newest
                    // kRollingBackfillWindowFrames seqs and rate-limited.
                    HandleRollingBackfill(nowS, request);
                    continue;
                }
                uint32_t recordingId = 0;
                if (!request.GetU32("recordingId", recordingId) ||
                    recordingId == 0u || recordingId != m_recording.id ||
                    m_recordingState == RecordingState::Idle)
                {
                    continue; // only the most recent recording is ever honored
                }
                const std::string type = request.GetString("type");
                if (type == "BACKFILL")
                {
                    HandleBackfill(nowS, request);
                }
                else if (type == "REQUEST_BUNDLE")
                {
                    HandleBundleRequest(nowS);
                }
                else if (type == "BUNDLE_ACK")
                {
                    HandleBundleAck(request);
                }
            }
        }

        void HandleBackfill(double nowS, const detail::JsonValue& request)
        {
            if (nowS - m_lastBackfillS < kBackfillMinIntervalS)
            {
                return; // rate-limited; desktop retries
            }
            struct Range { uint32_t fromSeq; uint32_t toSeq; };
            std::vector<Range> ranges;
            if (const detail::JsonValue* rangesJson = request.Find("ranges");
                rangesJson != nullptr && rangesJson->IsArray())
            {
                for (const detail::JsonValue& item : rangesJson->arrVal)
                {
                    Range range{};
                    if (item.IsObject() && item.GetU32("fromSeq", range.fromSeq) &&
                        item.GetU32("toSeq", range.toSeq))
                    {
                        ranges.push_back(range);
                    }
                }
            }
            Range single{};
            if (ranges.empty() && request.GetU32("fromSeq", single.fromSeq) &&
                request.GetU32("toSeq", single.toSeq))
            {
                ranges.push_back(single);
            }
            if (ranges.empty() || !m_recording.hasFrames)
            {
                return;
            }
            m_lastBackfillS = nowS;

            const int64_t lastRel = detail::SeqDistance(m_recording.firstSeq, m_recording.lastSeq);
            size_t sent = 0;
            std::vector<uint8_t> message;
            size_t inMessage = 0;
            for (const Range& range : ranges)
            {
                int64_t fromRel = detail::SeqDistance(m_recording.firstSeq, range.fromSeq);
                int64_t toRel = detail::SeqDistance(m_recording.firstSeq, range.toSeq);
                fromRel = std::max<int64_t>(fromRel, 0);
                toRel = std::min<int64_t>(toRel, lastRel);
                for (int64_t rel = fromRel; rel <= toRel && sent < kBackfillMaxFramesPerRequest; ++rel)
                {
                    const uint32_t seq = m_recording.firstSeq + static_cast<uint32_t>(rel);
                    std::vector<uint8_t> bytes;
                    if (!GetFrame(seq, bytes))
                    {
                        continue; // evicted from the ring; desktop marks it dropped
                    }
                    detail::FrameHeader header;
                    if (!detail::DecodeFrameHeader(bytes.data(), bytes.size(), header) ||
                        header.recordingId != m_recording.id)
                    {
                        continue;
                    }
                    message.insert(message.end(), bytes.begin(), bytes.end());
                    ++sent;
                    if (++inMessage >= kPublishBatchFrames)
                    {
                        PublishRaw(m_backfillPub, message);
                        message.clear();
                        inMessage = 0;
                    }
                }
                if (sent >= kBackfillMaxFramesPerRequest)
                {
                    break;
                }
            }
            if (!message.empty())
            {
                PublishRaw(m_backfillPub, message);
            }
        }

        void HandleRollingBackfill(double nowS, const detail::JsonValue& request)
        {
            if (nowS - m_lastRollingBackfillS < kBackfillMinIntervalS)
            {
                return; // rate-limited; desktop retries
            }
            struct Range { uint32_t fromSeq; uint32_t toSeq; };
            std::vector<Range> ranges;
            if (const detail::JsonValue* rangesJson = request.Find("ranges");
                rangesJson != nullptr && rangesJson->IsArray())
            {
                for (const detail::JsonValue& item : rangesJson->arrVal)
                {
                    Range range{};
                    if (item.IsObject() && item.GetU32("fromSeq", range.fromSeq) &&
                        item.GetU32("toSeq", range.toSeq))
                    {
                        ranges.push_back(range);
                    }
                }
            }
            if (ranges.empty())
            {
                return;
            }
            m_lastRollingBackfillS = nowS;

            uint32_t nextSeq = 0;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                nextSeq = m_nextSeq;
            }
            if (nextSeq == 0u)
            {
                return;
            }
            const uint32_t newest = nextSeq - 1u;
            const uint32_t oldestAllowed = newest - (kRollingBackfillWindowFrames - 1u);

            size_t sent = 0;
            std::vector<uint8_t> message;
            size_t inMessage = 0;
            for (const Range& range : ranges)
            {
                // Clamp to [oldestAllowed, newest] in wrap-safe seq space.
                int64_t fromRel = detail::SeqDistance(oldestAllowed, range.fromSeq);
                int64_t toRel = detail::SeqDistance(oldestAllowed, range.toSeq);
                fromRel = std::max<int64_t>(fromRel, 0);
                toRel = std::min<int64_t>(toRel, static_cast<int64_t>(kRollingBackfillWindowFrames) - 1);
                for (int64_t rel = fromRel; rel <= toRel && sent < kRollingBackfillMaxFramesPerRequest; ++rel)
                {
                    const uint32_t seq = oldestAllowed + static_cast<uint32_t>(rel);
                    std::vector<uint8_t> bytes;
                    if (!GetFrame(seq, bytes))
                    {
                        continue; // evicted; desktop marks it dropped
                    }
                    message.insert(message.end(), bytes.begin(), bytes.end());
                    ++sent;
                    if (++inMessage >= kPublishBatchFrames)
                    {
                        PublishRaw(m_backfillPub, message);
                        message.clear();
                        inMessage = 0;
                    }
                }
                if (sent >= kRollingBackfillMaxFramesPerRequest)
                {
                    break;
                }
            }
            if (!message.empty())
            {
                PublishRaw(m_backfillPub, message);
            }
        }

        void HandleBundleRequest(double nowS)
        {
            if (m_recordingState != RecordingState::Ready || !m_bundleAvailable)
            {
                return;
            }
            if (nowS - m_lastBundleS < kBundleMinIntervalS)
            {
                return; // rate-limited; desktop retries
            }
            m_lastBundleS = nowS;
            PublishString(m_transferMetaPub, m_bundleMetaJson);
            for (const std::vector<uint8_t>& chunk : m_bundleChunks)
            {
                PublishRaw(m_transferChunkPub, chunk);
            }
        }

        void HandleBundleAck(const detail::JsonValue& request)
        {
            if (m_recordingState != RecordingState::Ready || !m_bundleAvailable)
            {
                return;
            }
            const std::string sha = request.GetString("sha256");
            if (!sha.empty() && sha != m_bundleSha256)
            {
                return; // ack for different bytes than we sent; keep bundle unacked
            }
            if (!m_bundleAcked)
            {
                m_bundleAcked = true;
                m_stateDirty = true;
            }
        }

        // ---------------- state ----------------

        std::string RecordingStateString() const
        {
            switch (m_recordingState)
            {
            case RecordingState::Recording: return "RECORDING";
            case RecordingState::Ready: return "READY";
            case RecordingState::Idle: default: return "IDLE";
            }
        }

        std::string ModeString(const detail::DsSnapshot& ds) const
        {
            if (ds.test) return "test";
            if (ds.autonomous) return "auto";
            if (ds.teleop) return "teleop";
            return "disabled";
        }

        std::string BuildStateJson(const detail::DsSnapshot& ds, std::string* outSignature)
        {
            uint32_t bufferFirstSeq = 0;
            uint32_t nextSeq = 0;
            std::vector<std::string> softFlags;
            std::vector<std::string> softLatched;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                bufferFirstSeq = BufferFirstSeqLocked();
                nextSeq = m_nextSeq;
                softFlags = m_softLimitFlags;
                softLatched = m_softLimitLatched;
            }
            const bool hasRecording = m_recordingState != RecordingState::Idle;
            std::string recording =
                "{\"state\":" + detail::QuoteJson(RecordingStateString()) +
                ",\"id\":" + std::to_string(hasRecording ? m_recording.id : 0u) +
                ",\"label\":" + detail::QuoteJson(hasRecording ? m_recording.label : "") +
                ",\"active\":" + detail::StringArrayJson(hasRecording ? m_recording.active
                                                                      : DefaultActive()) +
                ",\"firstSeq\":" + (hasRecording ? std::to_string(m_recording.firstSeq) : std::string("null")) +
                ",\"lastSeq\":" + (hasRecording ? std::to_string(m_recordingState == RecordingState::Recording && m_recordingHasFrames.load() ? m_recordingLastSeq.load() : m_recording.lastSeq) : std::string("null")) +
                ",\"bundleAvailable\":" + detail::BoolJson(m_bundleAvailable) +
                ",\"bundleAcked\":" + detail::BoolJson(m_bundleAcked) +
                ",\"events\":" + EventsJson(hasRecording ? m_recording.events
                                                        : std::vector<EventMarker>{}) + "}";
            std::string fms =
                "{\"connected\":" + detail::BoolJson(ds.fmsAttached) +
                ",\"event\":" + detail::QuoteJson(ds.eventName) +
                ",\"matchType\":" + detail::QuoteJson(ds.matchType) +
                ",\"matchNum\":" + std::to_string(ds.matchNumber) +
                ",\"alliance\":" + detail::QuoteJson(ds.alliance) + "}";
            // Signature excludes aliveCounter/buffer seqs, which change every
            // loop; everything else publishes on change, the rest at 2 Hz.
            if (outSignature != nullptr)
            {
                *outSignature = ModeString(ds) + "|" + detail::BoolJson(ds.enabled) + "|" + fms +
                                "|" + recording + "|" + detail::StringArrayJson(softFlags) +
                                "|" + detail::BoolJson(m_streamOnFms) +
                                "|" + detail::BoolJson(m_highRateActive.load());
            }
            return "{\"protocolVersion\":" + detail::QuoteJson(PROTOCOL_VERSION) +
                   ",\"robotName\":" + detail::QuoteJson(m_robotName) +
                   ",\"bootId\":" + std::to_string(m_bootId) +
                   ",\"schemaHash\":" + std::to_string(m_schemaHash) +
                   ",\"aliveCounter\":" + std::to_string(m_aliveCounter) +
                   ",\"mode\":" + detail::QuoteJson(ModeString(ds)) +
                   ",\"enabled\":" + detail::BoolJson(ds.enabled) +
                   ",\"fms\":" + fms +
                   ",\"streamOnFms\":" + detail::BoolJson(m_streamOnFms) +
                   ",\"highRate\":" + detail::BoolJson(m_highRateActive.load()) +
                   ",\"recording\":" + recording +
                   ",\"bufferFirstSeq\":" + std::to_string(bufferFirstSeq) +
                   ",\"nextSeq\":" + std::to_string(nextSeq) +
                   ",\"softLimitFlags\":" + detail::StringArrayJson(softFlags) +
                   ",\"softLimitLatched\":" + detail::StringArrayJson(softLatched) + "}";
        }

        void PublishState(double nowS, const detail::DsSnapshot& ds)
        {
            std::string signature;
            PublishString(m_statePub, BuildStateJson(ds, &signature));
            m_lastStateSignature = std::move(signature);
            m_lastStatePublishS = nowS;
            m_stateDirty = false;
        }

        void MaybePublishState(double nowS, const detail::DsSnapshot& ds)
        {
            std::string signature;
            const std::string json = BuildStateJson(ds, &signature);
            if (m_stateDirty || signature != m_lastStateSignature ||
                (nowS - m_lastStatePublishS) >= kStatePeriodS)
            {
                PublishString(m_statePub, json);
                m_lastStateSignature = std::move(signature);
                m_lastStatePublishS = nowS;
                m_stateDirty = false;
            }
        }

        // ---------------- members ----------------

        std::string m_robotName;
        bool m_started = false;
        uint32_t m_bootId = 0;
        uint32_t m_schemaHash = 0;
        std::string m_schemaJson;

        std::vector<Mechanism> m_mechanisms;
        size_t m_nextMechanismChannel = 0;
        std::vector<std::string> m_limelightNames;
        std::vector<LimelightChannels> m_limelights;
        PoseKind m_poseKind = PoseKind::None;
        std::function<frc::Pose2d()> m_pose2dFn;
        std::function<frc::Pose3d()> m_pose3dFn;
        std::vector<ChannelDesc> m_poseChannels;
        size_t m_channelCount = 0;
        size_t m_frameBytes = FRAME_HEADER_BYTES;
        std::map<std::string, std::pair<double, double>> m_softLimitSpecs;
        std::vector<SoftLimit> m_softLimits;
        std::vector<std::function<void()>> m_updateHooks;

        // BANANASIM-2027-ALPHA: ntcore-instance-and-publishers — recheck nt::NetworkTableInstance/StringPublisher/RawPublisher/StringSubscriber member types on the WPILib 2027 alpha/release.
        nt::NetworkTableInstance m_inst;
        nt::StringPublisher m_protoVerPub;
        nt::StringPublisher m_schemaPub;
        nt::StringPublisher m_statePub;
        nt::StringPublisher m_transferMetaPub;
        nt::RawPublisher m_framesPub;
        nt::RawPublisher m_backfillPub;
        nt::RawPublisher m_transferChunkPub;
        nt::StringSubscriber m_requestSub;

        // BANANASIM-2027-ALPHA: wpilib-notifier-member — recheck frc::Notifier member lifetime/destructor behavior on the WPILib 2027 alpha/release.
        frc::Notifier m_notifier;
        double m_highRatePeriodS = 0.0;
        std::atomic<bool> m_highRateActive{false};
        std::atomic<double> m_lastHighRateSampleS{-1.0};
        double m_lastSampleS = -1.0;

        double m_bufferSeconds = 600.0;
        bool m_streamOnFms = false;
        uint64_t m_aliveCounter = 0;
        bool m_prevTestEnabled = false;
        std::atomic<bool> m_getterThrewWarned{false};

        std::atomic<bool> m_dsEnabled{false};
        std::atomic<bool> m_dsTest{false};
        std::atomic<bool> m_dsAuto{false};
        std::atomic<bool> m_dsTeleop{false};
        std::atomic<bool> m_dsFms{false};
        std::atomic<float> m_dsMatchTimeS{std::numeric_limits<float>::quiet_NaN()};

        mutable std::mutex m_mutex;
        uint32_t m_nextSeq = 0;
        size_t m_ringCapacity = 0;
        size_t m_ringCount = 0;
        std::vector<uint8_t> m_ring;
        std::vector<uint32_t> m_ringSeq;
        std::vector<char> m_ringValid;
        std::deque<std::pair<uint32_t, std::vector<uint8_t>>> m_pendingPublish;
        std::vector<std::string> m_softLimitFlags;
        std::vector<std::string> m_softLimitLatched;
        std::vector<EventMarker> m_pendingEvents;

        RecordingState m_recordingState = RecordingState::Idle;
        RecordingMeta m_recording;
        std::atomic<uint32_t> m_currentRecordingId{0};
        std::atomic<bool> m_recordingHasFrames{false};
        std::atomic<uint32_t> m_recordingLastSeq{0};
        uint32_t m_recordingCounter = 0;
        std::string m_pendingLabel;
        std::vector<std::string> m_pendingActive;
        bool m_pendingActiveSet = false;

        bool m_bundleAvailable = false;
        bool m_bundleAcked = false;
        std::string m_bundleMetaJson;
        std::string m_bundleSha256;
        std::vector<std::vector<uint8_t>> m_bundleChunks;

        double m_lastBackfillS = -1e9;
        double m_lastRollingBackfillS = -1e9;
        double m_lastBundleS = -1e9;
        double m_lastStatePublishS = -1e9;
        std::string m_lastStateSignature;
        bool m_stateDirty = true;
    };
} // namespace FRCBananaSim::RobotIntegration

/// Short alias used in the README example: bs::BananaSimRecorder, bs::MechSample.
namespace bs = FRCBananaSim::RobotIntegration;
