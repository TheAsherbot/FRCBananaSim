#pragma once
#include <glm/vec3.hpp>
#include <string>
#include <algorithm>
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
// Shape: Box | Wedge (Ramp alias) | Cylinder | Capsule | Bar
// (horizontal cylinder along local Y, e.g. tower climb bar;
// radiusM = bar radius, halfHeightM = half length).
// Wedge: triangular prism, high edge at local +X, slope faces
// down toward local -X; yawDeg rotates the slope direction
// (downhill = yaw+180). Half extents are the bounding box.
// group: composite pieces (hub walls/ramp/exit, bump ramps)
// share a group name so the editor shows they belong together;
// every piece stays individually editable.
struct Collider { std::string name, shape="Box", material;
    glm::dvec3 centerM{0,0,0}, halfExtentsM{0.5,0.5,0.5}; double yawDeg=0, radiusM=0, halfHeightM=0;
    std::string group; };
// Game piece configuration lives in the field pack (FieldBuilder
// Game Pieces tab); the calibration app calibrates these values later.
// One primitive of a compound game piece (2023 cone, FTC indented
// prism). Shape: Box|Sphere|Cylinder|Cone|Frustum|Wedge.
// offsetM/sizeM NWU relative to piece center; radiusM = bottom
// radius (sphere/cylinder/cone/frustum), topRadiusM frustum top.
struct PieceSubShape { std::string shape="Box";
    glm::dvec3 offsetM{0,0,0}, sizeM{0.1,0.1,0.1};
    double radiusM=0.05, topRadiusM=0.02, yawDeg=0; };
struct PieceType { std::string id, name, shape="Sphere", material;
    double diameterM=0.15, massKg=0.22, friction=0.65, restitution=0.35, complianceK=45000;
    // Full size XYZ (NWU meters) for non-spherical pieces; a zero
    // component falls back to diameterM (old packs have no sizeM).
    glm::dvec3 sizeM{0,0,0};
    int count=0; // intended starting count (0 = unspecified)
    // Size tolerance: pieces vary within [min,max] diameter.
    // sizeToleranceM = +/- meters around nominal; sizeMinM/
    // sizeMaxM override when >0. Sim spawns each piece at a
    // deterministic seeded size inside the range.
    double sizeToleranceM=0, sizeMinM=0, sizeMaxM=0;
    double SizeMinM() const {
        return sizeMinM>0?sizeMinM:std::max(0.001,diameterM-sizeToleranceM); }
    double SizeMaxM() const {
        return sizeMaxM>0?sizeMaxM:diameterM+sizeToleranceM; }
    std::vector<PieceSubShape> subShapes; // empty = single primitive
    glm::dvec3 colorRgb{1,0.78,0.10};
    // Resolved full size: sizeM where set, diameterM elsewhere.
    glm::dvec3 EffectiveSizeM() const {
        double d=diameterM>0?diameterM:0.15;
        return {sizeM.x>0?sizeM.x:d, sizeM.y>0?sizeM.y:d,
                sizeM.z>0?sizeM.z:d};
    }
    // Center height when resting on the carpet: half the vertical
    // size (diameter/2 for a sphere). Spawn Z auto-sets to this.
    double RestHeightM() const { return EffectiveSizeM().z*0.5; }
};
struct PieceSpawn { std::string typeId; glm::dvec3 positionM{0,0,0};
    // Human-readable label shown in FieldBuilder headers (optional
    // in JSON; empty = fall back to "<type> spawn #n").
    std::string name; };
// Persistent editable spawn grid: ONE object in the pack, expanded
// to pieces by preview/sim at load. positionM is the anchor point;
// anchor "Corner" = first piece there, grid extends +X/+Y local;
// "Center" = grid centered there. yawDeg rotates the grid.
struct SpawnGrid { std::string name, typeId;
    glm::dvec3 positionM{0,0,0};
    std::string anchor="Center"; double yawDeg=0;
    double spacingXM=0.3, spacingYM=0.3; int countX=6, countY=4; };
// Expand a grid to piece positions (NWU). Z from positionM.z
// (<=0 = resting height, resolved by the consumer).
std::vector<glm::dvec3> ExpandSpawnGrid(const SpawnGrid& g);
struct ScoringZone { std::string id, alliance, type, shape="Box";
    // Human-readable label for FieldBuilder headers (optional in
    // JSON; empty = fall back to id). id stays the stable key.
    std::string name;
    glm::dvec3 centerM{0,0,0}, halfExtentsM{0.5,0.5,0.5}, entryPlaneNormal{0,0,-1};
    double radiusM=0, halfHeightM=0, minRobotZHeightM=0, cooldownS=0.5;
    // Yaw around Z up (deg CCW from above). Box/Wedge halfExtents
    // are local pre-yaw; wedge high edge is local +X, slope falls
    // toward local -X. Old packs: absent = 0.
    double yawDeg=0;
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
    // Manual visual.glb alignment nudge (NWU meters: x Blue->Red,
    // y South->North, z up; yaw CCW seen from above), edited in
    // FieldBuilder's left panel. Zero for old packs. Automatic
    // alignment centers the GLB's dense field cluster (ignoring
    // outlier geometry like a scoring table); this is only the
    // residual correction Asher dials in and saves from the GUI.
    glm::dvec3 visualOffsetM{0,0,0}; double visualYawDeg=0;
    MatchTiming matchTiming;
    std::vector<Collider> colliders;
    std::vector<PieceType> pieceTypes;
    std::vector<PieceSpawn> pieceSpawns;
    std::vector<SpawnGrid> spawnGrids;
    std::vector<ScoringZone> scoringZones;
    std::map<std::string, AllianceStationPose> allianceStations;
};
// Fail-closed: returns false + error on any invalid field.
bool LoadFieldManifest(const std::string& path, FieldManifest& out, std::string& error);
bool ParseFieldManifest(const std::string& jsonText, FieldManifest& out, std::string& error);
bool ValidateFieldManifest(const FieldManifest& m, std::string& error);
// Every validation problem, not just the first (FieldBuilder Save
// shows the full list). Empty = valid.
std::vector<std::string> ValidateFieldManifestAll(const FieldManifest& m);
// Non-blocking problems: scoring zones / piece spawns outside the
// field rectangle. These are seeded/editable defaults (and a
// colliders-only rotate can strand them), so they must never block
// saving a pack - they warn instead. Empty = all in bounds.
std::vector<std::string> ValidateFieldManifestWarnings(const FieldManifest& m);
// Non-fatal warnings: intended piece count (count>0) vs actual
// spawn count per type. Empty = all match / unspecified.
std::vector<std::string> PieceCountMismatchWarnings(const FieldManifest& m);
std::string SerializeFieldManifest(const FieldManifest& m);
}
