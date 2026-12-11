#pragma once
#include <glm/vec3.hpp>
#include <string>
#include <vector>
#include <map>
namespace FRCBananaSim::Field {
// WPILib Blue-origin NWU: x Blue->Red, y South->North, z Up.
// Engine frame: +X right, +Y up, +Z front (see README). Conversion
// places field center at engine origin: engine = (y-W/2, z, x-L/2).
struct FieldCoords {
    static glm::dvec3 WpiNwuToEngine(glm::dvec3 p, double lengthM, double widthM) {
        return {p.y - widthM/2, p.z, p.x - lengthM/2};
    }
    static glm::dvec3 EngineToWpiNwu(glm::dvec3 p, double lengthM, double widthM) {
        return {p.z + lengthM/2, p.x + widthM/2, p.y};
    }
};
struct TimelineSegment { std::string name, phase, rule; double startS=0,endS=0; };
struct MatchTiming { double autoDurationS=15, postAutoGraceS=0, teleopDurationS=135;
    std::vector<TimelineSegment> segments; };
struct Collider { std::string name, shape="Box", material;
    glm::dvec3 centerM{0,0,0}, halfExtentsM{0.5,0.5,0.5}; double yawDeg=0, radiusM=0, halfHeightM=0; };
// Game piece configuration lives in the field pack (FieldBuilder
// Game Pieces tab); the calibration app calibrates these values later.
struct PieceType { std::string id, name, shape="Sphere", material;
    double diameterM=0.15, massKg=0.22, friction=0.65, restitution=0.35, complianceK=45000;
    // Full size for non-spherical pieces; zero component = use diameterM.
    glm::dvec3 sizeM{0,0,0};
    int count=0; // intended starting count (0 = unspecified)
    glm::dvec3 colorRgb{1,0.78,0.10}; };
struct PieceSpawn { std::string typeId; glm::dvec3 positionM{0,0,0}; };
struct ScoringZone { std::string id, alliance, type, shape="Box";
    glm::dvec3 centerM{0,0,0}, halfExtentsM{0.5,0.5,0.5}, entryPlaneNormal{0,0,-1};
    double radiusM=0, halfHeightM=0, minRobotZHeightM=0, cooldownS=0.5;
    bool requireEntryDirection=false, gatedByTimeline=false, evalAtEndOfPhase=false;
    int pointsAuto=0, pointsTeleop=0, pointsEndgame=0;
    std::string onScorePieceAction="Keep";
    glm::dvec3 exitPositionM{0,0,0}, exitVelocityMps{0,0,0}; };
struct AllianceStationPose { double xM=0,yM=0,headingDeg=0;
    // Driver-station camera for this station (preview / DS view).
    // Defaults to the station pose at eye height when absent in JSON.
    double camXM=0,camYM=0,camZM=1.6,camHeadingDeg=0,camPitchDeg=-8,camFovDeg=60; };
struct FieldManifest {
    std::string schemaVersion="1.0.0", seasonName, gameRulesId;
    double fieldLengthM=16.54, fieldWidthM=8.21;
    std::string coordinateFrame="WPILibBlueOriginNWU", visualGlb, aprilTagLayout,
        fallbackStaticManifest, carpetMaterial;
    MatchTiming matchTiming;
    std::vector<Collider> colliders;
    std::vector<PieceType> pieceTypes;
    std::vector<PieceSpawn> pieceSpawns;
    std::vector<ScoringZone> scoringZones;
    std::map<std::string, AllianceStationPose> allianceStations;
};
// Fail-closed: returns false + error on any invalid field.
bool LoadFieldManifest(const std::string& path, FieldManifest& out, std::string& error);
bool ParseFieldManifest(const std::string& jsonText, FieldManifest& out, std::string& error);
bool ValidateFieldManifest(const FieldManifest& m, std::string& error);
std::string SerializeFieldManifest(const FieldManifest& m);
}
