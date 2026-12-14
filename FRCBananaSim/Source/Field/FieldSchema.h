#pragma once
#include <glm/vec3.hpp>
#include <glm/mat3x3.hpp>
#include <cmath>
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
// Shape: Box | Wedge (Ramp alias) | Cylinder | Capsule | Bar |
// Sphere (radiusM; handy as a Boolean cutter)
// (horizontal cylinder along local Y, e.g. tower climb bar;
// radiusM = bar radius, halfHeightM = half length) | Hull
// (convex hull of hullVerticesM, for weird-shaped pieces like
// the hub's wire-shaped back covers that no primitive fits).
// Wedge: triangular prism, high edge at local +X, slope faces
// down toward local -X; yawDeg rotates the slope direction
// (downhill = yaw+180). Half extents are the bounding box.
// group: legacy grouped pieces (old preset conversions) share
// a group name so the editor shows they belong together; every
// piece stays individually editable and the group can be merged
// into one Compound or split back out. New composite objects
// are parametric (compositeType below), not groups.
struct Collider { std::string name, shape="Box", material;
    glm::dvec3 centerM{0,0,0}, halfExtentsM{0.5,0.5,0.5};
    // Full orientation, NWU degrees. yaw about Z up (CCW from
    // above), pitch about local Y (positive = local +X side
    // raised, a ramp rising toward yaw), roll about local X
    // (positive = local +Y side raised). Applied yaw, then
    // pitch, then roll: R = Rz(yaw) * Ry(-pitch) * Rx(roll).
    // pitchDeg/rollDeg absent in old packs = 0 (yaw-only).
    double yawDeg=0, pitchDeg=0, rollDeg=0, radiusM=0, halfHeightM=0;
    // Hull only: convex-hull vertices in LOCAL NWU coords
    // relative to centerM, before yaw/pitch/roll. World point
    // = centerM + R(yaw,pitch,roll) * v. halfExtentsM is the
    // local bounding-box half size (kept in sync by the
    // generator/editor; editing it scales the vertices).
    // Convex only: concave notches are filled in. Empty for
    // every other shape; absent in old packs.
    std::vector<glm::dvec3> hullVerticesM;
    // Compound only: sub-hull vertex lists, same local frame
    // as hullVerticesM. ONE editor entry / one physics body
    // (Jolt static compound) whose solid is the union of the
    // convex parts - e.g. a Boolean-cut ramp: the pieces
    // touch, so they are one collider, not 24 list entries.
    // halfExtentsM bounds all parts. Absent in old packs;
    // old grouped hull pieces still load and can be merged
    // into a Compound from the editor.
    std::vector<std::vector<glm::dvec3>> subHullsM;
    // Parametric composite object: ONE editor entry whose solid
    // is regenerated from compositeType + compositeParams +
    // halfExtentsM into subHullsM (shape stays "Compound", so
    // physics/preview/picking/measure/mirror all reuse the
    // compound path). One generic type, no game-specific
    // presets: "TwoWayRamp". Editing a parameter or the
    // half-size regenerates the parts live; Split converts it
    // to ordinary grouped pieces when hand-editing is needed.
    // It is symmetric in local Y, so a Left<->Right mirror
    // (which reflects sub-hull Y) regenerates identically.
    // Empty type = ordinary collider; absent in old packs.
    std::string compositeType;
    std::map<std::string,double> compositeParams;
    std::string group;
    // Hidden colliders render ghosted in FieldBuilder and get
    // NO physics body. Boolean Cut keeps the original base +
    // cutter hidden this way so the cut can be redone from
    // them without the originals double-colliding. Absent in
    // old packs = false.
    bool hidden=false;
    // One-way gate: bodies may pass through this collider
    // moving along the allowed direction, and collide with
    // it moving against that direction (hub deposit: balls
    // drop in, a shot from the deposit side cannot score
    // back out). Jolt has no one-way shape; the contact
    // listener rejects contacts whose approach velocity is
    // along the allowed direction. Direction is world NWU:
    // oneWayYawDeg CCW from +X (Blue->Red) seen from above,
    // oneWayPitchDeg up from horizontal (-90 = straight
    // down, the drop-in gate). oneWayAppliesTo: "Pieces"
    // (game pieces only, robot still collides both ways) or
    // "All" (pieces + robot). Absent in old packs = off.
    bool oneWay=false;
    double oneWayYawDeg=0, oneWayPitchDeg=-90;
    std::string oneWayAppliesTo="Pieces"; };
// Allowed travel direction of a one-way collider, unit NWU.
inline glm::dvec3 OneWayDirectionNwu(const Collider& c){
    const double k=3.141592653589793/180.0;
    double cp=std::cos(c.oneWayPitchDeg*k);
    return {cp*std::cos(c.oneWayYawDeg*k),
            cp*std::sin(c.oneWayYawDeg*k),
            std::sin(c.oneWayPitchDeg*k)};
}
// Set oneWayYawDeg/PitchDeg from a NWU direction vector
// (mirror/rotate transforms carry the gate with the field).
inline void SetOneWayDirectionNwu(Collider& c,glm::dvec3 d){
    double len=std::sqrt(d.x*d.x+d.y*d.y+d.z*d.z);
    if(len<1e-12) return;
    d/=len;
    const double k=180.0/3.141592653589793;
    c.oneWayPitchDeg=std::asin(std::clamp(d.z,-1.0,1.0))*k;
    if(std::abs(d.z)<0.999999)
        c.oneWayYawDeg=std::atan2(d.y,d.x)*k;
    // Straight up/down: yaw is meaningless, keep it.
}
// One triangulated hull face: indices into the vertex list,
// outward unit normal, plane normal.x = d.
struct HullFace { int v[3]={0,0,0};
    glm::dvec3 normal{0,0,1}; double d=0; };
// Convex hull faces of a point set (a box gives 12
// triangles). Empty when the points are degenerate (fewer
// than 4, flat, or collinear). Incremental beneath-beyond
// triangulation: near-coplanar vertices (float32 GLB noise
// on flat cover faces) cannot open holes in the surface,
// unlike the old supporting-plane polygon merge.
std::vector<HullFace> ConvexHullFaces(
    const std::vector<glm::dvec3>& points);
double HullVolumeM3(const std::vector<glm::dvec3>& points,
                    const std::vector<HullFace>& faces);
// Signed distance estimate: max over faces of (n.p - d).
// Negative inside (exact depth to nearest face), positive
// outside. Faces must be in the same frame as p.
double HullSignedDistanceM(const std::vector<HullFace>& faces,
                           glm::dvec3 p);
bool HullContains(const std::vector<HullFace>& faces,glm::dvec3 p,
                  double epsM=1e-9);
// Reduce a point cloud to at most maxVerts hull vertices:
// cluster points within tolM, keep hull-extreme points, then
// farthest-point-sample down to the cap. tolM<=0 = exact-ish
// (only duplicate removal). Result has no interior points.
std::vector<glm::dvec3> SimplifyHullPoints(
    const std::vector<glm::dvec3>& points,size_t maxVerts,
    double tolM);
// Build a Hull collider from world-NWU points: simplified to
// maxVerts/tolM, centered on the hull bounding-box center.
// A (nearly) flat selection - one cover face clicked - is
// extruded to minThicknessM along its dominant normal, so a
// thin weird polygon becomes a thin solid cover. Returns
// false when the points cannot form a hull at all.
bool BuildHullCollider(const std::vector<glm::dvec3>& pointsNwu,
                       size_t maxVerts,double tolM,
                       double minThicknessM,Collider& out,
                       std::string& note);
// Convex decomposition: recursively split the point set at
// the median along its largest PCA axis (points near the
// split plane go to BOTH sides, so parts overlap at the seam
// instead of leaving a slit) and keep the split only when
// the parts' total hull volume beats the single hull by
// >=12% - i.e. the selection is genuinely concave/curved
// (a funnel cover segment, an L) and one convex hull would
// fill the notch. Returns 1 part when a single hull is
// already tight. Parts are ordinary Hull colliders; group
// them in the editor so they mirror/move together.
bool BuildHullDecomposition(
    const std::vector<glm::dvec3>& pointsNwu,size_t maxParts,
    size_t maxVertsPerPart,double tolM,double minThicknessM,
    std::vector<Collider>& out,std::string& note);
// Point-in-collider test, world NWU, every shape (Box/Wedge/
// Cylinder/Bar/Capsule/Sphere/Hull) with full yaw/pitch/roll.
bool ColliderContainsPoint(const Collider& c,glm::dvec3 worldNwu,
                           double epsM=1e-9);
// Merge hull colliders (Boolean pieces, decomposition
// parts, an old group) into ONE Compound collider entry:
// each piece becomes a sub-hull in the compound's local
// frame (world geometry unchanged). A single piece is
// returned as-is. name/material/group come from the args /
// first piece.
Collider MakeCompoundCollider(
    const std::vector<Collider>& pieces,
    const std::string& name);
// --- Parametric composite objects ---------------------------
// One editable object (a Two-Way Ramp) instead of two
// separate wedge pieces.
// Stored as type + parameters; the solid is regenerated into
// Compound sub-hulls, so it edits/mirrors/moves as one thing
// and can be split into ordinary pieces later.
struct CompositeParamSpec {
    std::string key;    // stored name in compositeParams
    std::string label;  // editor label (meters)
    double defaultValue=0, minValue=0, maxValue=10;
};
// Known type ids, in editor order.
std::vector<std::string> ParametricCompositeTypes();
// Display label ("TwoWayRamp" -> "Two-Way Ramp"); unknown
// ids return themselves, empty returns "".
std::string ParametricCompositeLabel(const std::string& type);
// Parameter specs for a type, defaults sized to the object's
// half extents. Empty for an unknown type.
std::vector<CompositeParamSpec> ParametricCompositeParams(
    const std::string& type,glm::dvec3 halfExtentsM);
bool IsParametricComposite(const Collider& c);
// The object's pieces in its LOCAL frame (center at origin,
// extra yaw only), as ordinary Box/Wedge colliders named
// "<name> <part>". This is what Split inserts into the pack
// (transformed to world) and what regeneration hulls.
std::vector<Collider> BuildParametricPieces(const Collider& c);
// Regenerate c.subHullsM from compositeType/params/half-size,
// filling missing params with defaults and clamping values
// into range. Sets shape="Compound". False + note for an
// unknown type. Center/orientation/name are untouched.
bool RegenerateParametricCollider(Collider& c,std::string& note);
// Solid volume estimate (exact for Hull/Compound/Box/Wedge).
double ColliderVolumeM3(const Collider& c);
// Hull parts in the solid: Compound = subHullsM count,
// Hull = 1, anything else = 0.
size_t ColliderHullPartCount(const Collider& c);
// Hull Simplifier parameters (editor tool): condense hull
// meshes without moving the surface more than toleranceMm
// (vertex-removal error), drop vertices whose incident
// faces are within coplanarAngleDeg of each other, cluster
// vertices closer than minEdgeMm, cap each part at
// maxVerticesPerPart (0 = no cap beyond the 128 stored
// limit), and merge touching compound parts when the
// merged hull adds no more volume than the tolerance
// allows (so a Boolean hole is never filled at sane
// tolerances). Preview stats are before/after so the user
// sees the trade before applying.
struct HullSimplifyParams {
    double toleranceMm=2.0;
    int maxVerticesPerPart=64;
    double coplanarAngleDeg=5.0;
    double minEdgeMm=2.0;
    bool mergeParts=true;
};
struct HullSimplifyStats {
    size_t partsBefore=0,partsAfter=0;
    size_t verticesBefore=0,verticesAfter=0;
    size_t facesBefore=0,facesAfter=0;
    double volumeBeforeM3=0,volumeAfterM3=0;
    double maxErrorMm=0;
};
// Simplify a Hull or Compound collider in place-frame (same
// center/orientation/name). A Compound condensed to one
// part becomes a plain Hull. False + note for other shapes
// or degenerate results (input left in `out` unchanged).
bool SimplifyHullCollider(const Collider& in,
                          const HullSimplifyParams& params,
                          Collider& out,
                          HullSimplifyStats& stats,
                          std::string& note);
// Boolean subtract: base minus cutter as a group of convex
// Hull pieces (e.g. a ramp with a cylinder cut out of the
// middle - the hole is real, balls fall/roll through it).
// The cutter is a convex polyhedron (Box/Wedge/Hull exact;
// Cylinder/Bar as a circumscribed `segments`-gon prism, so
// the hole is never smaller than the cylinder; Sphere as a
// scaled sampled hull containing the sphere; Capsule as a
// sampled hull). The base polyhedron is partitioned by the
// cutter's face planes - piece i is outside cutter face i
// and inside faces 0..i-1 - so pieces are convex, disjoint,
// and their union is exactly base minus the cutter
// polyhedron. Higher `segments` (6..64) = rounder hole, more
// pieces. Pieces share a group so mirror/move carry them
// together; each is an ordinary Hull collider with real
// Jolt physics. False (note says why) when the cutter does
// not overlap the base or covers it entirely.
bool BooleanCutColliders(const Collider& base,const Collider& cutter,
                         int segments,std::vector<Collider>& out,
                         std::string& note);
// Volume (m3) shared by base and cutter, using the same
// faceted cutter polyhedron BooleanCutColliders subtracts.
// 0 = they do not touch, so a cut would remove nothing.
// FieldBuilder uses this to list which colliders a cutter
// actually overlaps before the user applies a cut.
double BooleanOverlapVolumeM3(const Collider& base,
                              const Collider& cutter,
                              int segments);
// Local->world NWU rotation for a collider orientation.
// Columns are the local X/Y/Z axes in world NWU.
inline glm::dmat3 ColliderRotationDeg(double yawDeg,double pitchDeg,
                                      double rollDeg){
    const double k=3.141592653589793/180.0;
    double cy=std::cos(yawDeg*k), sy=std::sin(yawDeg*k);
    double cp=std::cos(pitchDeg*k), sp=std::sin(pitchDeg*k);
    double cr=std::cos(rollDeg*k), sr=std::sin(rollDeg*k);
    glm::dmat3 rz{glm::dvec3{cy,sy,0},glm::dvec3{-sy,cy,0},
                  glm::dvec3{0,0,1}};
    // Ry(-pitch): local +X tilts up for positive pitch.
    glm::dmat3 ry{glm::dvec3{cp,0,sp},glm::dvec3{0,1,0},
                  glm::dvec3{-sp,0,cp}};
    glm::dmat3 rx{glm::dvec3{1,0,0},glm::dvec3{0,cr,sr},
                  glm::dvec3{0,-sr,cr}};
    return rz*ry*rx;
}
inline glm::dmat3 ColliderRotationDeg(const Collider& c){
    return ColliderRotationDeg(c.yawDeg,c.pitchDeg,c.rollDeg);
}
// Inverse of ColliderRotationDeg (pitch in [-90,90]).
inline void ColliderEulerDeg(const glm::dmat3& r,double& yawDeg,
                             double& pitchDeg,double& rollDeg){
    const double k=180.0/3.141592653589793;
    double sp=std::clamp(r[0][2],-1.0,1.0); // local X world z
    pitchDeg=std::asin(sp)*k;
    if(std::abs(sp)<0.999999){
        yawDeg=std::atan2(r[0][1],r[0][0])*k;
        rollDeg=std::atan2(r[1][2],r[2][2])*k;
    }else{ // gimbal: fold roll into yaw
        yawDeg=std::atan2(-r[1][0],r[1][1])*k;
        rollDeg=0;
    }
}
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
// Human Player Station: a person behind the alliance wall
// feeds game pieces in at a rate. Balls appear at the TOP of
// the station (dropHeightM), just behind the flap gate, with
// a gentle forward velocity (dropVelocityMps, capped by
// validation - feeding, never shooting) and fall/roll in.
// positionM is the gate center on the wall (z ignored, the
// gate/drop use dropHeightM); yawDeg is the direction balls
// travel INTO the field (CCW from +X Blue->Red, from above).
// The flap gate is a one-way wall: SOLID both ways while
// closed, and only while it is open for a feed can a piece
// pass - and then only outward (into the field), so a ball
// shot from the field side can never go back through it.
// The robot collides with the gate both ways always.
// maxBalls 0 = unlimited. gateIntervalS is the closed time
// between gate openings (0 = feed rate alone paces it).
// enabled=false removes the feed AND the gate body.
struct HumanPlayerStation {
    std::string name, alliance="Blue", typeId;
    glm::dvec3 positionM{0,0,0};
    double yawDeg=0;
    double feedRatePerSec=1.0, startDelayS=0;
    int maxBalls=0;
    double dropHeightM=1.2, dropVelocityMps=0.5;
    double gateWidthM=0.6, gateHeightM=0.6, gateThicknessM=0.05;
    double gateOpenDurationS=0.8, gateIntervalS=0;
    bool enabled=true;
    // Event-driven gate (generic, any season/piece): when
    // either name is set, the gate no longer cycles on its
    // own - FireEvent(gateOpenEvent) opens it (latched) and
    // FireEvent(gateCloseEvent) closes it. Where events come
    // from (match clock, scoring, a key, robot code) is the
    // caller's business; the station only listens by name.
    // Spawn-feeding (coral/note style) then runs only while
    // the gate is open. Empty names = legacy auto-cycle.
    std::string gateOpenEvent, gateCloseEvent;
    bool gateStartsOpen=false;
    // Return intake + lift (generic): pieces of typeId that
    // enter the intake box are carried - still real bodies,
    // never deleted/teleported - along the straight path
    // from intakePositionM to the staging point behind the
    // gate, taking liftTimeS per piece, queueing behind
    // each other, and exit through the gate only while it
    // is open. With intakeEnabled the station does not
    // spawn-feed; it only returns pieces that came in.
    bool intakeEnabled=false;
    glm::dvec3 intakePositionM{0,0,0.3};
    double intakeWidthM=0.6, intakeHeightM=0.6,
           intakeDepthM=0.6;
    double liftTimeS=0.5;
    int queueCapacity=0; // 0 = as many as fit on the path
};
// Direction balls travel into the field, unit NWU.
inline glm::dvec3 HumanPlayerForwardNwu(
        const HumanPlayerStation& s){
    const double k=3.141592653589793/180.0;
    return {std::cos(s.yawDeg*k),std::sin(s.yawDeg*k),0};
}
// Where a fed piece appears: just behind the gate plane at
// drop height, clear of the flap by its own radius.
inline glm::dvec3 HumanPlayerDropPositionM(
        const HumanPlayerStation& s,double pieceRadiusM){
    glm::dvec3 p=s.positionM-
        HumanPlayerForwardNwu(s)*
            (s.gateThicknessM/2+pieceRadiusM+0.03);
    p.z=s.dropHeightM;
    return p;
}
// The flap gate as an ordinary one-way Box collider (local
// +X = into the field, turned by yawDeg), so physics,
// preview and measure all reuse the collider path. The
// runtime registers it CLOSED and opens it per feed.
inline Collider HumanPlayerGateCollider(
        const HumanPlayerStation& s){
    Collider c;
    c.name=(s.name.empty()?"Human Player":s.name)+" gate";
    c.shape="Box";
    c.centerM={s.positionM.x,s.positionM.y,s.dropHeightM};
    c.halfExtentsM={s.gateThicknessM/2,s.gateWidthM/2,
                    s.gateHeightM/2};
    c.yawDeg=s.yawDeg;
    c.oneWay=true; c.oneWayYawDeg=s.yawDeg;
    c.oneWayPitchDeg=0; c.oneWayAppliesTo="Pieces";
    return c;
}
// Intake flap: one-way wall across the intake mouth.
// Pieces pass INTO the station (against the feed
// direction) and cannot bounce back out; robot collides
// both ways. Always "open" in its one allowed direction.
inline Collider HumanPlayerIntakeCollider(
        const HumanPlayerStation& s){
    Collider c;
    c.name=(s.name.empty()?"Human Player":s.name)+" intake";
    c.shape="Box";
    glm::dvec3 fwd=HumanPlayerForwardNwu(s);
    c.centerM=s.intakePositionM+fwd*(s.intakeDepthM/2);
    c.halfExtentsM={0.025,s.intakeWidthM/2,
                    s.intakeHeightM/2};
    c.yawDeg=s.yawDeg;
    c.oneWay=true; c.oneWayYawDeg=s.yawDeg+180.0;
    c.oneWayPitchDeg=0; c.oneWayAppliesTo="Pieces";
    return c;
}
inline bool HumanPlayerEventDriven(
        const HumanPlayerStation& s){
    return !s.gateOpenEvent.empty()||
           !s.gateCloseEvent.empty();
}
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
    std::vector<HumanPlayerStation> humanPlayerStations;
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
