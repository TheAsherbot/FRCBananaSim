/**
 * @file VrNetProtocol.h
 * @brief Compact binary LAN protocol (v2) connecting the PC Host (Physics + Driver Station + Coach)
 *        with Standalone Meta Quest VR clients (UDP 90 Hz per-link world deltas + TCP manifest/assets/controls).
 */

#pragma once

#include "Bridge/SharedMemoryProtocol.h"
#include "Field/FieldSchema.h"
#include "VR/VrTypes.h"

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace FRCBananaSim::VR::Net
{
    inline constexpr uint32_t kVrNetMagic = 0x42565232; // "BVR2"
    inline constexpr uint16_t kVrNetVersion = 2;
    inline constexpr uint16_t kDefaultUdpPort = 3320;
    inline constexpr uint16_t kDefaultTcpPort = 3321;
    inline constexpr size_t kMaxDeltaEntities = 512; // Up to 6 full multi-link robots + 250+ game pieces

    enum class TcpMsgType : uint8_t
    {
        Hello = 1,
        SessionManifest = 2,
        AssetRequest = 3,
        AssetChunk = 4,
        ClientControl = 5,
        Ping = 6
    };

    enum class ClientCommandKind : uint8_t
    {
        None = 0,
        SetPresentationMode = 1,
        SetAllianceStation = 2,
        StartMatch = 3,
        StopMatch = 4,
        ResetField = 5,
        ClearScore = 6,
        SpawnBall = 7
    };

    struct PackedEntityPose
    {
        uint16_t entityId = 0;
        uint8_t kind = 0;      ///< 0=RobotLink, 1=GamePiece, 2=Field/Static
        uint8_t flags = 0;     ///< bit0=visible
        float pos[3]{ 0.0f, 0.0f, 0.0f };
        float quat[4]{ 1.0f, 0.0f, 0.0f, 0.0f }; // w, x, y, z
    };

    struct WorldDeltaPacket
    {
        uint32_t magic = kVrNetMagic;
        uint16_t version = kVrNetVersion;
        uint8_t presentationMode = static_cast<uint8_t>(VrPresentationMode::CompetitionCoach);
        uint8_t activeStation = 3; // Blue1 default (Control::AllianceStation)

        uint64_t seq = 0;
        double simTimeS = 0.0;

        // Driver Station & Match telemetry (mirrored from SharedMemoryProtocol v4 + MatchController)
        uint32_t dsFlags = 0; // Uses Bridge::Shared::kDs* bitmask
        double matchTimeS = -1.0;
        double matchElapsedS = 0.0;
        int32_t blueScore = 0;
        int32_t redScore = 0;
        float batteryVoltage = 12.6f;
        float busCurrentA = 0.0f;
        uint8_t matchRunning = 0;
        uint8_t brownedOut = 0;
        char matchPhase[16]{};
        char gameSpecificMessage[16]{};

        // Field indicator lights lit bitmask (up to 64 lights)
        uint64_t indicatorLitMask = 0;

        std::vector<PackedEntityPose> entities;
    };

    struct AssetDescriptor
    {
        std::string logicalId;    ///< e.g. "field_glb", "robot_glb_0", "field_manifest"
        std::string relativePath; ///< File extension/name hint for Quest local cache
        std::string sha256;       ///< SHA-256 hex digest for cache validation
        uint64_t byteSize = 0;
    };

    struct EntityVisualDescriptor
    {
        uint16_t entityId = 0;
        uint8_t visualKind = 0;       ///< 0 = PrimitiveShape, 1 = GlbMesh
        uint8_t primitiveShape = 0;   ///< Matches Renderer::Components::PrimitiveShape
        std::string assetLogicalId;   ///< Non-empty when visualKind == 1 (GlbMesh)
        std::string assetScopeKey;    ///< "field" or "robot"
        float scale[3]{ 1.0f, 1.0f, 1.0f };
        float colorRgba[4]{ 1.0f, 1.0f, 1.0f, 1.0f };
    };

    struct IndicatorLightDescriptor
    {
        uint8_t allianceIsRed = 0;
        float centerEngine[3]{ 0.0f, 1.0f, 0.0f };
        float halfExtentsEngine[3]{ 0.25f, 0.05f, 0.05f };
        float quatEngine[4]{ 1.0f, 0.0f, 0.0f, 0.0f };
    };

    struct SessionManifestPacket
    {
        std::string fieldSeasonName;
        std::string robotDisplayName;
        double fieldLengthM = 16.54;
        double fieldWidthM = 8.21;
        VrPresentationMode presentationMode = VrPresentationMode::CompetitionCoach;
        uint8_t activeStation = 3;
        std::vector<std::pair<std::string, Field::AllianceStationPose>> stations;
        std::vector<AssetDescriptor> assets;
        std::vector<EntityVisualDescriptor> entityVisuals;
        std::vector<IndicatorLightDescriptor> indicatorLights;
    };

    struct ClientControlPacket
    {
        ClientCommandKind kind = ClientCommandKind::None;
        uint8_t argU8 = 0;
        float argF32 = 0.0f;
    };

    // Binary serializers/deserializers (little-endian, bounds-checked)
    std::vector<uint8_t> EncodeWorldDelta(const WorldDeltaPacket& pkt);
    bool DecodeWorldDelta(const uint8_t* data, size_t len, WorldDeltaPacket& out);

    std::vector<uint8_t> EncodeSessionManifest(const SessionManifestPacket& pkt);
    bool DecodeSessionManifest(const uint8_t* data, size_t len, SessionManifestPacket& out);

    std::vector<uint8_t> EncodeClientControl(const ClientControlPacket& pkt);
    bool DecodeClientControl(const uint8_t* data, size_t len, ClientControlPacket& out);
}
