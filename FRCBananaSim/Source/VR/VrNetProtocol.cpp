/**
 * @file VrNetProtocol.cpp
 * @brief Bounds-checked binary encoders/decoders (v2) for Standalone Quest <-> PC Host LAN sync.
 */

#include "VR/VrNetProtocol.h"

#include <algorithm>
#include <cstring>

namespace FRCBananaSim::VR::Net
{
    namespace
    {
        class Writer
        {
        public:
            std::vector<uint8_t> buf;

            template <typename T>
            void Put(const T& v)
            {
                const size_t off = buf.size();
                buf.resize(off + sizeof(T));
                std::memcpy(buf.data() + off, &v, sizeof(T));
            }

            void PutBytes(const void* data, size_t n)
            {
                if (n == 0) return;
                const size_t off = buf.size();
                buf.resize(off + n);
                std::memcpy(buf.data() + off, data, n);
            }

            void PutString(const std::string& s)
            {
                const uint32_t len = static_cast<uint32_t>(std::min<size_t>(s.size(), 65535u));
                Put(len);
                PutBytes(s.data(), len);
            }
        };

        class Reader
        {
        public:
            const uint8_t* ptr = nullptr;
            size_t len = 0;
            size_t pos = 0;

            Reader(const uint8_t* p, size_t n) : ptr(p), len(n) {}

            template <typename T>
            bool Get(T& out)
            {
                if (pos + sizeof(T) > len) return false;
                std::memcpy(&out, ptr + pos, sizeof(T));
                pos += sizeof(T);
                return true;
            }

            bool GetBytes(void* dst, size_t n)
            {
                if (pos + n > len) return false;
                if (n > 0) std::memcpy(dst, ptr + pos, n);
                pos += n;
                return true;
            }

            bool GetString(std::string& out)
            {
                uint32_t n = 0;
                if (!Get(n) || n > 65535u || pos + n > len) return false;
                out.assign(reinterpret_cast<const char*>(ptr + pos), n);
                pos += n;
                return true;
            }
        };
    } // namespace

    std::vector<uint8_t> EncodeWorldDelta(const WorldDeltaPacket& pkt)
    {
        Writer w;
        const uint32_t count = static_cast<uint32_t>(std::min<size_t>(pkt.entities.size(), kMaxDeltaEntities));
        w.buf.reserve(128 + count * sizeof(PackedEntityPose));

        w.Put(pkt.magic);
        w.Put(pkt.version);
        w.Put(pkt.presentationMode);
        w.Put(pkt.activeStation);
        w.Put(pkt.seq);
        w.Put(pkt.simTimeS);
        w.Put(pkt.dsFlags);
        w.Put(pkt.matchTimeS);
        w.Put(pkt.matchElapsedS);
        w.Put(pkt.blueScore);
        w.Put(pkt.redScore);
        w.Put(pkt.batteryVoltage);
        w.Put(pkt.busCurrentA);
        w.Put(pkt.matchRunning);
        w.Put(pkt.brownedOut);
        w.PutBytes(pkt.matchPhase, sizeof(pkt.matchPhase));
        w.PutBytes(pkt.gameSpecificMessage, sizeof(pkt.gameSpecificMessage));
        w.Put(pkt.indicatorLitMask);
        w.Put(count);
        for (uint32_t i = 0; i < count; ++i)
        {
            const auto& e = pkt.entities[i];
            w.Put(e.entityId);
            w.Put(e.kind);
            w.Put(e.flags);
            w.PutBytes(e.pos, sizeof(e.pos));
            w.PutBytes(e.quat, sizeof(e.quat));
        }
        return w.buf;
    }

    bool DecodeWorldDelta(const uint8_t* data, size_t len, WorldDeltaPacket& out)
    {
        if (!data || len < 64) return false;
        Reader r(data, len);

        WorldDeltaPacket tmp{};
        if (!r.Get(tmp.magic) || tmp.magic != kVrNetMagic) return false;
        if (!r.Get(tmp.version) || tmp.version != kVrNetVersion) return false;
        if (!r.Get(tmp.presentationMode)) return false;
        if (!r.Get(tmp.activeStation)) return false;
        if (!r.Get(tmp.seq)) return false;
        if (!r.Get(tmp.simTimeS)) return false;
        if (!r.Get(tmp.dsFlags)) return false;
        if (!r.Get(tmp.matchTimeS)) return false;
        if (!r.Get(tmp.matchElapsedS)) return false;
        if (!r.Get(tmp.blueScore)) return false;
        if (!r.Get(tmp.redScore)) return false;
        if (!r.Get(tmp.batteryVoltage)) return false;
        if (!r.Get(tmp.busCurrentA)) return false;
        if (!r.Get(tmp.matchRunning)) return false;
        if (!r.Get(tmp.brownedOut)) return false;
        if (!r.GetBytes(tmp.matchPhase, sizeof(tmp.matchPhase))) return false;
        if (!r.GetBytes(tmp.gameSpecificMessage, sizeof(tmp.gameSpecificMessage))) return false;
        if (!r.Get(tmp.indicatorLitMask)) return false;

        uint32_t count = 0;
        if (!r.Get(count) || count > kMaxDeltaEntities) return false;
        tmp.entities.resize(count);
        for (uint32_t i = 0; i < count; ++i)
        {
            auto& e = tmp.entities[i];
            if (!r.Get(e.entityId) || !r.Get(e.kind) || !r.Get(e.flags)
                || !r.GetBytes(e.pos, sizeof(e.pos))
                || !r.GetBytes(e.quat, sizeof(e.quat)))
            {
                return false;
            }
        }
        tmp.matchPhase[sizeof(tmp.matchPhase) - 1] = '\0';
        tmp.gameSpecificMessage[sizeof(tmp.gameSpecificMessage) - 1] = '\0';
        out = std::move(tmp);
        return true;
    }

    std::vector<uint8_t> EncodeSessionManifest(const SessionManifestPacket& pkt)
    {
        Writer w;
        w.Put(kVrNetMagic);
        w.Put(kVrNetVersion);
        w.PutString(pkt.fieldSeasonName);
        w.PutString(pkt.robotDisplayName);
        w.Put(pkt.fieldLengthM);
        w.Put(pkt.fieldWidthM);
        w.Put(static_cast<uint8_t>(pkt.presentationMode));
        w.Put(pkt.activeStation);

        const uint32_t stationCount = static_cast<uint32_t>(std::min<size_t>(pkt.stations.size(), 32u));
        w.Put(stationCount);
        for (uint32_t i = 0; i < stationCount; ++i)
        {
            w.PutString(pkt.stations[i].first);
            const auto& st = pkt.stations[i].second;
            w.Put(st.xM);
            w.Put(st.yM);
            w.Put(st.headingDeg);
            w.Put(static_cast<uint8_t>(st.hasStartPose ? 1 : 0));
            w.Put(st.camXM);
            w.Put(st.camYM);
            w.Put(st.camZM);
            w.Put(st.camHeadingDeg);
            w.Put(st.camPitchDeg);
            w.Put(st.camFovDeg);
        }

        const uint32_t assetCount = static_cast<uint32_t>(std::min<size_t>(pkt.assets.size(), 256u));
        w.Put(assetCount);
        for (uint32_t i = 0; i < assetCount; ++i)
        {
            w.PutString(pkt.assets[i].logicalId);
            w.PutString(pkt.assets[i].relativePath);
            w.PutString(pkt.assets[i].sha256);
            w.Put(pkt.assets[i].byteSize);
        }

        const uint32_t visCount = static_cast<uint32_t>(std::min<size_t>(pkt.entityVisuals.size(), kMaxDeltaEntities));
        w.Put(visCount);
        for (uint32_t i = 0; i < visCount; ++i)
        {
            const auto& v = pkt.entityVisuals[i];
            w.Put(v.entityId);
            w.Put(v.visualKind);
            w.Put(v.primitiveShape);
            w.PutString(v.assetLogicalId);
            w.PutString(v.assetScopeKey);
            w.PutBytes(v.scale, sizeof(v.scale));
            w.PutBytes(v.colorRgba, sizeof(v.colorRgba));
        }

        const uint32_t indCount = static_cast<uint32_t>(std::min<size_t>(pkt.indicatorLights.size(), 64u));
        w.Put(indCount);
        for (uint32_t i = 0; i < indCount; ++i)
        {
            const auto& ind = pkt.indicatorLights[i];
            w.Put(ind.allianceIsRed);
            w.PutBytes(ind.centerEngine, sizeof(ind.centerEngine));
            w.PutBytes(ind.halfExtentsEngine, sizeof(ind.halfExtentsEngine));
            w.PutBytes(ind.quatEngine, sizeof(ind.quatEngine));
        }
        return w.buf;
    }

    bool DecodeSessionManifest(const uint8_t* data, size_t len, SessionManifestPacket& out)
    {
        if (!data || len < 16) return false;
        Reader r(data, len);
        uint32_t magic = 0;
        uint16_t ver = 0;
        if (!r.Get(magic) || magic != kVrNetMagic) return false;
        if (!r.Get(ver) || ver != kVrNetVersion) return false;

        SessionManifestPacket tmp{};
        uint8_t mode = 0;
        if (!r.GetString(tmp.fieldSeasonName)
            || !r.GetString(tmp.robotDisplayName)
            || !r.Get(tmp.fieldLengthM)
            || !r.Get(tmp.fieldWidthM)
            || !r.Get(mode)
            || !r.Get(tmp.activeStation))
        {
            return false;
        }
        tmp.presentationMode = (mode == 0) ? VrPresentationMode::SoloFullHud : VrPresentationMode::CompetitionCoach;

        uint32_t stationCount = 0;
        if (!r.Get(stationCount) || stationCount > 32u) return false;
        tmp.stations.resize(stationCount);
        for (uint32_t i = 0; i < stationCount; ++i)
        {
            Field::AllianceStationPose st{};
            uint8_t hasStart = 0;
            if (!r.GetString(tmp.stations[i].first)
                || !r.Get(st.xM) || !r.Get(st.yM) || !r.Get(st.headingDeg)
                || !r.Get(hasStart)
                || !r.Get(st.camXM) || !r.Get(st.camYM) || !r.Get(st.camZM)
                || !r.Get(st.camHeadingDeg) || !r.Get(st.camPitchDeg) || !r.Get(st.camFovDeg))
            {
                return false;
            }
            st.hasStartPose = (hasStart != 0);
            tmp.stations[i].second = st;
        }

        uint32_t assetCount = 0;
        if (!r.Get(assetCount) || assetCount > 256u) return false;
        tmp.assets.resize(assetCount);
        for (uint32_t i = 0; i < assetCount; ++i)
        {
            if (!r.GetString(tmp.assets[i].logicalId)
                || !r.GetString(tmp.assets[i].relativePath)
                || !r.GetString(tmp.assets[i].sha256)
                || !r.Get(tmp.assets[i].byteSize))
            {
                return false;
            }
        }

        uint32_t visCount = 0;
        if (!r.Get(visCount) || visCount > kMaxDeltaEntities) return false;
        tmp.entityVisuals.resize(visCount);
        for (uint32_t i = 0; i < visCount; ++i)
        {
            auto& v = tmp.entityVisuals[i];
            if (!r.Get(v.entityId)
                || !r.Get(v.visualKind)
                || !r.Get(v.primitiveShape)
                || !r.GetString(v.assetLogicalId)
                || !r.GetString(v.assetScopeKey)
                || !r.GetBytes(v.scale, sizeof(v.scale))
                || !r.GetBytes(v.colorRgba, sizeof(v.colorRgba)))
            {
                return false;
            }
        }

        uint32_t indCount = 0;
        if (!r.Get(indCount) || indCount > 64u) return false;
        tmp.indicatorLights.resize(indCount);
        for (uint32_t i = 0; i < indCount; ++i)
        {
            auto& ind = tmp.indicatorLights[i];
            if (!r.Get(ind.allianceIsRed)
                || !r.GetBytes(ind.centerEngine, sizeof(ind.centerEngine))
                || !r.GetBytes(ind.halfExtentsEngine, sizeof(ind.halfExtentsEngine))
                || !r.GetBytes(ind.quatEngine, sizeof(ind.quatEngine)))
            {
                return false;
            }
        }

        out = std::move(tmp);
        return true;
    }

    std::vector<uint8_t> EncodeClientControl(const ClientControlPacket& pkt)
    {
        Writer w;
        w.Put(kVrNetMagic);
        w.Put(kVrNetVersion);
        w.Put(static_cast<uint8_t>(pkt.kind));
        w.Put(pkt.argU8);
        w.Put(pkt.argF32);
        return w.buf;
    }

    bool DecodeClientControl(const uint8_t* data, size_t len, ClientControlPacket& out)
    {
        if (!data || len < 12) return false;
        Reader r(data, len);
        uint32_t magic = 0;
        uint16_t ver = 0;
        uint8_t kind = 0;
        ClientControlPacket tmp{};
        if (!r.Get(magic) || magic != kVrNetMagic) return false;
        if (!r.Get(ver) || ver != kVrNetVersion) return false;
        if (!r.Get(kind) || !r.Get(tmp.argU8) || !r.Get(tmp.argF32)) return false;
        tmp.kind = static_cast<ClientCommandKind>(kind);
        out = tmp;
        return true;
    }
}
