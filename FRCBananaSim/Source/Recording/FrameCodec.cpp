/**
 * @file FrameCodec.cpp
 * @brief Little-endian binary frame encode/decode and schema JSON (nlohmann).
 */

#include "Recording/FrameCodec.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <nlohmann/json.hpp>

namespace FRCBananaSim::Recording
{
    namespace
    {
        void AppendU16(std::vector<uint8_t>& buf, uint16_t v)
        {
            buf.push_back(static_cast<uint8_t>(v & 0xFF));
            buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
        }

        void AppendU32(std::vector<uint8_t>& buf, uint32_t v)
        {
            for (int i = 0; i < 4; ++i) buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));
        }

        void AppendF32(std::vector<uint8_t>& buf, float v)
        {
            uint32_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            AppendU32(buf, bits);
        }

        void AppendF64(std::vector<uint8_t>& buf, double v)
        {
            uint64_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            for (int i = 0; i < 8; ++i) buf.push_back(static_cast<uint8_t>((bits >> (8 * i)) & 0xFF));
        }

        uint16_t ReadU16(const uint8_t* p)
        {
            return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
        }

        uint32_t ReadU32(const uint8_t* p)
        {
            uint32_t v = 0;
            for (int i = 0; i < 4; ++i) v |= static_cast<uint32_t>(p[i]) << (8 * i);
            return v;
        }

        float ReadF32(const uint8_t* p)
        {
            const uint32_t bits = ReadU32(p);
            float v = 0.0f;
            std::memcpy(&v, &bits, sizeof(v));
            return v;
        }

        double ReadF64(const uint8_t* p)
        {
            uint64_t bits = 0;
            for (int i = 0; i < 8; ++i) bits |= static_cast<uint64_t>(p[i]) << (8 * i);
            double v = 0.0;
            std::memcpy(&v, &bits, sizeof(v));
            return v;
        }

        bool Fail(std::vector<Frame>& out, std::string* err, const std::string& message)
        {
            out.clear();
            if (err) *err = message;
            return false;
        }
    }

    std::vector<uint8_t> EncodeFrames(const RecordingSchema& schema, const std::vector<Frame>& frames)
    {
        const size_t channelCount = schema.ChannelCount();
        const size_t frameBytes = kFrameHeaderBytes + channelCount * sizeof(float);
        std::vector<uint8_t> buf;
        buf.reserve(frameBytes * frames.size());

        const uint8_t layoutVer = static_cast<uint8_t>(schema.frameLayoutVersion & 0xFF);
        const float nan = std::numeric_limits<float>::quiet_NaN();
        for (const Frame& f : frames)
        {
            AppendU16(buf, kFrameMagic);
            buf.push_back(layoutVer);
            buf.push_back(f.flags);
            AppendU32(buf, schema.hash);
            AppendU32(buf, f.seq);
            AppendU32(buf, f.recordingId);
            AppendF64(buf, f.fpgaTimeS);
            AppendF32(buf, f.matchTimeS);
            for (size_t i = 0; i < channelCount; ++i)
            {
                AppendF32(buf, i < f.values.size() ? f.values[i] : nan);
            }
        }
        return buf;
    }

    bool DecodeFrames(const uint8_t* data, size_t size, const RecordingSchema& schema,
                      std::vector<Frame>& out, std::string* err)
    {
        out.clear();
        if (size == 0) return true;
        if (data == nullptr) return Fail(out, err, "null frame buffer with non-zero size");

        const size_t channelCount = schema.ChannelCount();
        const size_t frameBytes = kFrameHeaderBytes + channelCount * sizeof(float);
        if (size % frameBytes != 0)
        {
            return Fail(out, err, "truncated frame message: " + std::to_string(size) +
                                      " bytes is not a multiple of frame size " +
                                      std::to_string(frameBytes));
        }

        const size_t count = size / frameBytes;
        out.reserve(count);
        for (size_t i = 0; i < count; ++i)
        {
            const uint8_t* p = data + i * frameBytes;
            if (ReadU16(p) != kFrameMagic)
            {
                return Fail(out, err, "bad frame magic at frame " + std::to_string(i));
            }
            if (p[2] != static_cast<uint8_t>(schema.frameLayoutVersion & 0xFF))
            {
                return Fail(out, err, "frame layout version " + std::to_string(p[2]) +
                                          " does not match schema layout version " +
                                          std::to_string(schema.frameLayoutVersion));
            }
            const uint32_t hash = ReadU32(p + 4);
            if (hash != schema.hash)
            {
                return Fail(out, err, "schema hash mismatch: frame hash " + std::to_string(hash) +
                                          " != schema hash " + std::to_string(schema.hash));
            }
            Frame f;
            f.flags = p[3];
            f.seq = ReadU32(p + 8);
            f.recordingId = ReadU32(p + 12);
            f.fpgaTimeS = ReadF64(p + 16);
            f.matchTimeS = ReadF32(p + 24);
            f.values.resize(channelCount);
            for (size_t c = 0; c < channelCount; ++c)
            {
                f.values[c] = ReadF32(p + kFrameHeaderBytes + c * sizeof(float));
            }
            out.push_back(std::move(f));
        }
        return true;
    }

    uint32_t ComputeSchemaHash(const RecordingSchema& schema)
    {
        // FNV-1a 32-bit over a canonical '\n'-joined description.
        uint32_t hash = 2166136261u;
        auto mix = [&hash](const std::string& s) {
            for (unsigned char c : s)
            {
                hash ^= c;
                hash *= 16777619u;
            }
            hash ^= static_cast<unsigned char>('\n');
            hash *= 16777619u;
        };
        mix(schema.robotName);
        mix(std::to_string(schema.frameLayoutVersion));
        mix(schema.hasPose ? "pose" : "nopose");
        for (const auto& ll : schema.limelights) mix("limelight:" + ll);
        for (const auto& m : schema.mechanisms)
        {
            mix("mech:" + m.name + ":" + m.kind);
            for (const auto& c : m.channels) mix("chan:" + c.key + ":" + c.unit + ":" + c.unitKind);
        }
        return hash;
    }

    bool ParseSchemaJson(const std::string& json, RecordingSchema& out, std::string* err)
    {
        try
        {
            const nlohmann::json root = nlohmann::json::parse(json);
            if (!root.is_object())
            {
                if (err) *err = "schema JSON root is not an object";
                return false;
            }
            RecordingSchema schema;
            schema.robotName = root.value("robotName", "");
            schema.hash = root.value("schemaHash", root.value("hash", 0u));
            schema.bootId = root.value("bootId", 0u);
            schema.frameLayoutVersion = root.value("frameLayoutVersion", 1);

            // Pose/limelight channel sets materialize as mechanism entries
            // appended after the user mechanisms, in wire order (pose, then
            // limelights). Parsed after `mechanisms` below.
            std::vector<MechanismChannels> trailingMechanisms;
            if (root.contains("hasPose") && root["hasPose"].is_boolean())
            {
                schema.hasPose = root["hasPose"].get<bool>();
            }
            else if (root.contains("poseSource"))
            {
                const auto& ps = root["poseSource"];
                if (ps.is_boolean())
                {
                    schema.hasPose = ps.get<bool>();
                }
                else if (ps.is_string())
                {
                    const std::string s = ps.get<std::string>();
                    schema.hasPose = !s.empty() && s != "none" && s != "None";
                }
                else if (ps.is_object())
                {
                    // Recorder form: {"type": "pose2d"|"pose3d"|"none",
                    // "channels": [{key, unit, index}]}. The actual channel
                    // set (Pose2d = x/y/yaw) rides as a "Pose" mechanism.
                    const std::string type = ps.value("type", "none");
                    if (type != "none" && ps.contains("channels") && ps["channels"].is_array() &&
                        !ps["channels"].empty())
                    {
                        MechanismChannels pose;
                        pose.name = "Pose";
                        pose.kind = "pose";
                        for (const auto& cj : ps["channels"])
                        {
                            if (cj.is_object() && cj.contains("key") && cj["key"].is_string())
                            {
                                pose.channels.push_back({ cj["key"].get<std::string>(),
                                                          cj.value("unit", ""),
                                                          cj.value("unitKind", kUnitKindMechanismSI) });
                            }
                        }
                        if (!pose.channels.empty()) trailingMechanisms.push_back(std::move(pose));
                    }
                    else if (type != "none")
                    {
                        schema.hasPose = true;
                    }
                }
            }

            if (root.contains("limelights"))
            {
                if (!root["limelights"].is_array())
                {
                    if (err) *err = "schema 'limelights' is not an array";
                    return false;
                }
                for (const auto& ll : root["limelights"])
                {
                    if (ll.is_string())
                    {
                        schema.limelights.push_back(ll.get<std::string>());
                    }
                    else if (ll.is_object() &&
                             ((ll.contains("name") && ll["name"].is_string()) ||
                              (ll.contains("table") && ll["table"].is_string())))
                    {
                        const std::string table = ll.contains("table") && ll["table"].is_string()
                                                      ? ll["table"].get<std::string>()
                                                      : ll["name"].get<std::string>();
                        schema.limelights.push_back(table);
                        // Recorder form carries the streamed channels; they
                        // occupy frame values after pose, so materialize
                        // them as a mechanism entry to keep sizes exact.
                        if (ll.contains("channels") && ll["channels"].is_array() &&
                            !ll["channels"].empty())
                        {
                            MechanismChannels mech;
                            mech.name = table;
                            mech.kind = "limelight";
                            for (const auto& cj : ll["channels"])
                            {
                                if (cj.is_object() && cj.contains("key") && cj["key"].is_string())
                                {
                                    mech.channels.push_back({ cj["key"].get<std::string>(),
                                                              cj.value("unit", ""),
                                                              cj.value("unitKind", kUnitKindMechanismSI) });
                                }
                            }
                            if (!mech.channels.empty())
                            {
                                trailingMechanisms.push_back(std::move(mech));
                            }
                        }
                    }
                    else
                    {
                        if (err) *err = "schema 'limelights' entry is not a string or {name} object";
                        return false;
                    }
                }
            }

            if (root.contains("mechanisms"))
            {
                if (!root["mechanisms"].is_array())
                {
                    if (err) *err = "schema 'mechanisms' is not an array";
                    return false;
                }
                for (const auto& mj : root["mechanisms"])
                {
                    if (!mj.is_object() || !mj.contains("name") || !mj["name"].is_string())
                    {
                        if (err) *err = "schema mechanism entry missing string 'name'";
                        return false;
                    }
                    MechanismChannels mech;
                    mech.name = mj["name"].get<std::string>();
                    mech.kind = mj.value("kind", "");
                    if (mj.contains("channels"))
                    {
                        if (!mj["channels"].is_array())
                        {
                            if (err) *err = "schema mechanism '" + mech.name + "' channels is not an array";
                            return false;
                        }
                        for (const auto& cj : mj["channels"])
                        {
                            if (cj.is_string())
                            {
                                mech.channels.push_back({ cj.get<std::string>(), "", kUnitKindMechanismSI });
                            }
                            else if (cj.is_object() && cj.contains("key") && cj["key"].is_string())
                            {
                                mech.channels.push_back({ cj["key"].get<std::string>(), cj.value("unit", ""), cj.value("unitKind", kUnitKindMechanismSI) });
                            }
                            else
                            {
                                if (err) *err = "schema mechanism '" + mech.name + "' has a malformed channel entry";
                                return false;
                            }
                        }
                    }
                    schema.mechanisms.push_back(std::move(mech));
                }
            }

            for (auto& trailing : trailingMechanisms)
            {
                bool exists = false;
                for (const auto& m : schema.mechanisms)
                {
                    if (m.name == trailing.name) { exists = true; break; }
                }
                if (!exists) schema.mechanisms.push_back(std::move(trailing));
            }

            if (schema.hash == 0) schema.hash = ComputeSchemaHash(schema);
            out = std::move(schema);
            return true;
        }
        catch (const std::exception& e)
        {
            if (err) *err = std::string("failed parsing schema JSON: ") + e.what();
            return false;
        }
    }

    std::string SchemaToJson(const RecordingSchema& schema)
    {
        nlohmann::json root;
        root["robotName"] = schema.robotName;
        root["schemaHash"] = schema.hash;
        root["bootId"] = schema.bootId;
        root["frameLayoutVersion"] = schema.frameLayoutVersion;
        root["hasPose"] = schema.hasPose;
        root["poseSource"] = schema.hasPose;
        root["limelights"] = schema.limelights;
        nlohmann::json mechs = nlohmann::json::array();
        for (const auto& m : schema.mechanisms)
        {
            nlohmann::json channels = nlohmann::json::array();
            for (const auto& c : m.channels)
            {
                channels.push_back({ { "key", c.key }, { "unit", c.unit }, { "unitKind", c.unitKind } });
            }
            mechs.push_back({ { "name", m.name }, { "kind", m.kind }, { "channels", std::move(channels) } });
        }
        root["mechanisms"] = std::move(mechs);
        return root.dump(2);
    }
}
