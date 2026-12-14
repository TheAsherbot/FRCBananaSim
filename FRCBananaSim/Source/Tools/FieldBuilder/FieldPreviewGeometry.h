#pragma once
// Headless 3D preview geometry + free-fly camera for FieldBuilder.
// No GL/ImGui here so the projection and scene-building logic is
// unit-testable; FieldBuilderApplication only uploads/draws this.
//
// Scene space is the engine frame (+X right/north, +Y up, +Z toward
// Red, field center at origin) via Field::FieldCoords, matching Main.
#include "Field/FieldSchema.h"
#include "Field/FieldLoader.h"
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>
#include <string>
#include <utility>
#include <vector>
namespace FRCBananaSim::Tools::FieldBuilder {

enum class PreviewLayer { Carpet, Colliders, Zones, Spawns, Stations, AprilTags };
// Layer visibility toggles for the preview (visuals = GLB mesh,
// handled by the application since it owns the GL buffers).
struct PreviewLayers {
    bool visuals=true, carpet=true, colliders=true, zones=true,
         spawns=true, stations=true, aprilTags=true, labels=true;
    bool Visible(PreviewLayer l) const {
        switch(l){ case PreviewLayer::Carpet: return carpet;
            case PreviewLayer::Colliders: return colliders;
            case PreviewLayer::Zones: return zones;
            case PreviewLayer::Spawns: return spawns;
            case PreviewLayer::Stations: return stations;
            case PreviewLayer::AprilTags: return aprilTags; }
        return true;
    }
};
// Click-to-select identity: which editor entry a preview item is.
enum class PickKind { None, Collider, Zone, Spawn, Spawner, StartZone };
struct PreviewSelection {
    PickKind kind=PickKind::None; int index=-1;
    bool Valid() const { return kind!=PickKind::None&&index>=0; }
    bool operator==(const PreviewSelection& o) const {
        return kind==o.kind&&index==o.index; }
};
enum class PreviewShape { Box, Wedge };
// Measure Faces can pick any of these (plus Visual GLB faces).
enum class FaceKind { None, Collider, Visual, Zone, Spawn,
                      SpawnGrid, Station, AprilTag,
                      Spawner, StartZone };
struct PreviewBox {
    PreviewLayer layer=PreviewLayer::Colliders;
    glm::vec3 center{0,0,0};       // engine frame, meters
    glm::vec3 halfExtents{0.5f,0.5f,0.5f};
    float yawDeg=0;                // NWU yaw (around Z up)
    glm::vec4 color{0.7f,0.7f,0.75f,1.0f};
    bool overlay=false;            // drawn even over a GLB visual
    PickKind pickKind=PickKind::None; int pickIndex=-1;
    PreviewShape shape=PreviewShape::Box;
    // Measure identity (kind/index/sub + display label).
    FaceKind faceKind=FaceKind::None; int faceIndex=-1, faceSubIndex=-1;
    std::string faceLabel;
    // NWU pitch/roll (colliders; 0 for zones/spawns/etc), at
    // the end so positional aggregate inits keep working.
    // Engine rotation = Ry(yaw) * Rx(-pitch) * Rz(roll).
    float pitchDeg=0, rollDeg=0;
};
struct PreviewCylinder {
    PreviewLayer layer=PreviewLayer::Zones;
    glm::vec3 center{0,0,0};
    float radius=0.5f, halfHeight=0.5f;
    glm::vec4 color{0.3f,0.4f,0.9f,0.45f};
    bool overlay=true;
    PickKind pickKind=PickKind::None; int pickIndex=-1;
    // Bar colliders: axis horizontal (NWU local +Y, turned by
    // yawDeg). Cylinder/capsule/zones: axis vertical (Z up).
    bool horizontal=false; float yawDeg=0;
    FaceKind faceKind=FaceKind::None; int faceIndex=-1, faceSubIndex=-1;
    std::string faceLabel;
    float pitchDeg=0, rollDeg=0; // NWU, colliders only
};
// Convex-hull collider: world-space engine triangles (the
// hull faces, already rotated/translated), drawn solid with
// wireframe edges so the weird outline reads clearly.
struct PreviewHull {
    PreviewLayer layer=PreviewLayer::Colliders;
    glm::vec3 center{0,0,0};       // engine frame, meters
    std::vector<glm::vec3> tris;   // engine world, 3 per face
    glm::vec4 color{0.70f,0.70f,0.75f,1.0f};
    PickKind pickKind=PickKind::None; int pickIndex=-1;
    FaceKind faceKind=FaceKind::None; int faceIndex=-1, faceSubIndex=-1;
    std::string faceLabel;
};
struct PreviewLabel {
    glm::vec3 world{0,0,0}; std::string text;
    int priority=0; // higher wins when labels overlap (zones>stations>tags)
};
struct PreviewScene {
    std::vector<PreviewBox> boxes;
    std::vector<PreviewCylinder> cylinders;
    std::vector<PreviewHull> hulls;
    std::vector<PreviewLabel> labels;
};

// Field plane + center line + alliance walls, colliders as boxes with
// real height/yaw, scoring zones (cylinder or box), piece spawns,
// alliance stations with heading tick, AprilTag plates when loaded.
// Selected item (if valid) is highlighted bright in the scene.
// Boolean Cut feedback: booleanCutterIndex >= 0 draws that
// collider magenta translucent with a CUTTER label (even if
// hidden), and booleanOverlapIndices draw orange, so the
// user can see the cutter and exactly what it touches
// instead of guessing why a cut was refused.
PreviewScene BuildPreviewScene(const Field::FieldManifest& m,
                               const std::vector<Field::AprilTag>& tags,
                               PreviewSelection selection={},
                               int booleanCutterIndex=-1,
                               const std::vector<int>&
                                   booleanOverlapIndices={},
                               const std::vector<PreviewSelection>&
                                   multiSelection={});
// Ray through a screen point inside a viewport rect.
bool RayFromScreen(glm::vec2 screen,glm::vec2 viewportMin,glm::vec2 viewportSize,
                   const glm::mat4& viewProj,glm::vec3& outOrigin,glm::vec3& outDir);
// Nearest pickable collider/zone/spawn along the ray (invalid = miss).
// Small spawns get a minimum pick size so they are clickable.
PreviewSelection PickPreview(const PreviewScene& scene,
                             glm::vec3 rayOrigin,glm::vec3 rayDir);
// --- Face measure tool -------------------------------------------
// A picked face: exact hit point + face plane (normal), engine
// frame. corners = face outline for highlight (quad for a box
// face, triangle for a GLB face).
struct FaceHit {
    FaceKind kind=FaceKind::None;
    int index=-1;              // entry index / visual triangle index
    int subIndex=-1;           // visual submesh / grid piece / station part
    std::string label;         // e.g. Zone "red_score", Tag 7
    glm::vec3 point{0,0,0};    // exact ray hit, engine frame
    glm::vec3 center{0,0,0};   // face center, engine frame
    float distance=1e30f;      // ray distance to hit (nearest wins)
    glm::vec3 normal{0,1,0};   // face plane normal, engine frame
    glm::vec3 corners[4]{}; int cornerCount=0;
    bool Valid() const { return kind!=FaceKind::None; }
};
// Nearest collider box face along the ray (exact slab face, not
// the min-pick-size inflated box PickPreview uses).
FaceHit PickColliderFace(const PreviewScene& scene,
                         glm::vec3 rayOrigin,glm::vec3 rayDir);
// Nearest face of ANY preview item (collider, scoring zone,
// spawn/piece, spawn-grid piece, station, AprilTag) along the
// ray. Caller filters the scene by layer toggles first, so
// hidden layers are not pickable.
FaceHit PickSceneFace(const PreviewScene& scene,
                      glm::vec3 rayOrigin,glm::vec3 rayDir);
// Nearer of two face hits (either kind) - Measure Faces picks
// whichever of collider/visual the ray hits first, any pair.
FaceHit NearestFaceHit(const FaceHit& a,const FaceHit& b);
// Nearest GLB triangle along the ray. Triangles are ENGINE frame
// (caller transforms GLB verts by the model matrix); a flat list
// keeps this headless/testable. Caller may pre-cull by submesh.
FaceHit PickVisualFace(const std::vector<glm::vec3>& triVerts,
                       glm::vec3 rayOrigin,glm::vec3 rayDir);
struct FaceMeasure {
    bool valid=false;
    glm::dvec3 deltaEngineM{0,0,0}; // second point - first point
    glm::dvec3 deltaNwuM{0,0,0};    // same, NWU axes (x len,y wid,z up)
    double distanceM=0;             // |delta| point to point (clicks)
    double planeDistanceM=0;        // signed, along first face normal
    glm::dvec3 centerDeltaNwuM{0,0,0}; // second center - first, NWU
    double centerDistanceM=0;       // face center to face center
    // Move second face onto first / first onto second, normal
    // component only (NWU).
    glm::dvec3 moveSecondDeltaNwuM{0,0,0};
    glm::dvec3 moveFirstDeltaNwuM{0,0,0};
    // Snap movement: ONLY the face-normal component of delta.
    // The tangential part is just where on each face you clicked
    // and must never move anything. Visuals move by
    // -planeDistance*normal so the visual face lands ON the
    // collider face; colliders move the opposite way onto the
    // visual face. For an axis-aligned face this is a single
    // NWU axis (snapAxis 0=x,1=y,2=z; snapAmountM is the signed
    // visual movement along that axis).
    glm::dvec3 snapVisualDeltaNwuM{0,0,0};
    glm::dvec3 snapColliderDeltaNwuM{0,0,0};
    int snapAxis=-1;
    double snapAmountM=0;
    bool snapAxisAligned=false;
};
// Exact separation between any two faces (visual-visual,
// collider-collider, or mixed, in any order).
FaceMeasure MeasureFaces(const FaceHit& first,const FaceHit& second);
// --- Align collider center to a visual face center -------------
// One CAD face is many triangles. Group = connected coplanar
// triangles grown from the clicked seed: same plane (normal
// within ~1.8 deg, every vertex within planeTolM of the seed
// plane) AND sharing an edge (2 quantized vertices) with the
// group, so a separate coplanar face elsewhere is NOT merged.
// centroid = area-weighted center (the align target);
// boundsCenter shown too (differs on L-shaped faces).
struct FaceGroup {
    bool valid=false;
    std::vector<int> triIndices; // into the indexed mesh
    glm::dvec3 centroid{0,0,0}, boundsCenter{0,0,0};
    glm::dvec3 boundsMin{0,0,0}, boundsMax{0,0,0};
    glm::dvec3 normal{0,1,0};
    double areaM2=0;
};
// Indexed mesh in any frame; result in the same frame. Candidate
// scan is O(triangles) with early-out, adjacency only among
// coplanar candidates, so a multi-million-triangle GLB submesh
// groups in one click without building a full adjacency graph.
FaceGroup GroupCoplanarFace(const std::vector<glm::vec3>& positions,
                            const std::vector<unsigned>& indices,
                            int seedTri,double planeTolM=0.001);
// Whole visual object containing the seed triangle: connected
// triangles (shared edges, no sharp-edge crossing), bounds
// center = object center (e.g. center of one Fuel ball in a
// grid). centroid is set to boundsCenter.
FaceGroup ConnectedObjectGroup(const std::vector<glm::vec3>& positions,
                               const std::vector<unsigned>& indices,
                               int seedTri);

// --- Generate collider from visual faces ----------------------
// Surrounding geometry: connected triangles (shared edge) grown
// from the selected seed triangles, bounded to the seed bounds
// expanded by marginM (triangle centroids) so a click on one
// part of a color-batched field GLB does not swallow the field.
// Growth does not cross sharp feature edges (dihedral > 75 deg):
// that is where one part ends and the assembly it touches begins
// (a hub back cover crawled into the whole hub, 7757 triangles,
// and its hull became a diamond filling the assembly).
// Same indexed-mesh frame in/out; capped at maxTris.
std::vector<int> ExpandConnectedTriangles(
    const std::vector<glm::vec3>& positions,
    const std::vector<unsigned>& indices,
    const std::vector<int>& seedTris,double marginM,
    size_t maxTris=20000);
// One triangle in NWU field coords (x Blue->Red, y South->North,
// z up) - the frame colliders are authored in.
struct FitTriangle { glm::dvec3 v[3]; };
// A fitted primitive candidate. rmsM = area-weighted RMS
// distance from the sampled surface points to the candidate
// surface; coverage = fraction within tolerance; score ranks
// candidates (lower = better, best first).
struct ColliderCandidate {
    Field::Collider collider;
    // Compound candidate (convex decomposition): when parts
    // has >1 entry, Generate creates all of them as one
    // grouped set; collider then carries the parts' bounding
    // box for display. Empty = single collider candidate.
    std::vector<Field::Collider> parts;
    double rmsM=0,coverage=0,volumeM3=0,score=0;
    std::string note;
};
// Fit Box / Wedge / Cylinder (vertical) / Capsule (vertical,
// also the sphere approximation - the schema has no Sphere
// collider) / Bar (horizontal cylinder, axis from surface
// normals + PCA) / Hull (convex hull of the selection
// vertices, for weird-shaped pieces like hub back covers)
// to the triangles and rank by surface residual + coverage.
// Empty when there is nothing to fit.
// autoRotate=true (default) fits full orientation (yaw/
// pitch/roll) from PCA / face normals so a sloped ramp face
// gets a pitched box or a wedge whose slope matches the
// face; false forces axis-aligned yaw-0 candidates
// (box/wedge unrotated, bar axis along Y; the Hull keeps the
// exact outline either way - its vertices carry the shape).
// Hull candidates: one simplified to hullTolM (editor slider)
// and, when that loses vertices, an exact-ish one at 1 mm,
// both capped at hullMaxVerts. A flat selection is extruded
// to a thin solid. Hulls carry a small score penalty so a
// clean primitive still wins when it fits well.
// seedTrisNwu: the faces the user actually clicked, when
// trisNwu also includes surrounding geometry. The Hull
// candidate is built from the seed faces ONLY (surrounding
// geometry is for inferring primitives; hulling it fills the
// whole assembly). Empty = hull uses trisNwu.
std::vector<ColliderCandidate> FitColliderCandidates(
    const std::vector<FitTriangle>& trisNwu,
    bool autoRotate=true,double hullTolM=0.01,
    size_t hullMaxVerts=64,
    const std::vector<FitTriangle>& seedTrisNwu={});
// Ghost-preview triangles (NWU) for a candidate collider.
std::vector<glm::dvec3> ColliderGhostTriangles(
    const Field::Collider& c);
// Ghost triangles for a whole candidate (all compound parts).
std::vector<glm::dvec3> CandidateGhostTriangles(
    const ColliderCandidate& cand);
// One translucent draw item, for back-to-front sorted rendering.
struct TranslucentItem { bool isCylinder=false; bool isHull=false;
                         size_t index=0; float distSq=0; };
// Translucent boxes/cylinders sorted far-to-near from the eye, so
// overlapping translucent colliders/zones blend correctly. Boxes
// with alpha>=0.99 are included only if includeOpaqueBoxes (the
// GLB-overlay collider pass draws them translucent).
std::vector<TranslucentItem> SortTranslucentBackToFront(
    const PreviewScene& scene,glm::vec3 eye,bool includeOpaqueBoxes=false);
// Label declutter: projected labels in, visible labels out with
// possibly offset positions. Higher priority / nearer labels win;
// overlapping lower ones are offset to a free slot or hidden.
struct ScreenLabel { glm::vec2 pos{0,0}; std::string text;
                     int priority=0; float distanceM=0; };
std::vector<ScreenLabel> DeclutterLabels(std::vector<ScreenLabel> labels);
// Unit meshes (centered, size 1) for preview rendering, headless
// so winding/normals are unit-testable. Wedge: high edge at +Z
// (engine), slope down toward -Z, matching NWU wedge high at +X.
struct PreviewMesh { std::vector<float> verts; // pos+normal
                     std::vector<unsigned> indices; };
PreviewMesh MakeBoxMesh();
PreviewMesh MakeWedgeMesh();
PreviewMesh MakeCylinderMesh();
// Copy with hidden layers removed (labels kept only if layers.labels).
PreviewScene FilterPreviewScene(const PreviewScene& s,const PreviewLayers& layers);

// Model matrix placing a field visual.glb flat on the carpet, centered.
// Onshape GLB is Z-up (x=length,y=width,z=height); glTF-standard is
// Y-up (x=length,y=height,z=width). Engine is x=width,y=up,z=length.
// Detected from bounds extents (smallest extent = height axis).
glm::mat4 GlbPreviewModelMatrix(glm::vec3 boundsMin, glm::vec3 boundsMax);

// Dense-cluster bounds of a GLB vertex sample: per axis, the largest
// contiguous run of populated histogram bins. Outlier geometry that
// is sparse and separated by empty space (the scoring table beside
// the field, stray end tables) falls outside the run, so centering
// on these bounds aligns the FIELD, not the whole export. Centering
// on total bounds dragged Asher's field ~0.84 m sideways.
struct GlbRobustBounds { glm::vec3 mn{0,0,0}, mx{0,0,0}; bool valid=false; };
// Weighted sample point: triangle centroid + triangle area. Area
// weighting is essential - vertex density is dominated by detailed
// mechanisms (hubs), while the carpet/perimeter are few huge
// triangles; area makes the field rectangle the dominant cluster.
struct GlbSamplePoint { glm::vec3 pos{0,0,0}; float weight=1.0f; };
GlbRobustBounds RobustGlbBounds(const std::vector<GlbSamplePoint>& samples);

// Alignment-aware matrix: rotation/base from total bounds, center
// from robust bounds, plus the pack's manual nudge (NWU offset +
// yaw, FieldManifest::visualOffsetM/visualYawDeg).
glm::mat4 GlbPreviewModelMatrix(glm::vec3 boundsMin, glm::vec3 boundsMax,
                                const GlbRobustBounds& robust,
                                glm::dvec3 visualOffsetM, double visualYawDeg);

// Free-fly camera: an eye position plus look yaw/pitch. There is
// no orbit target - dragging turns the view from where the eye
// is, WASD/QE translates the eye. Engine coords: +Y up, +Z
// toward Red. yawDeg 0 looks toward -Z (Blue), positive yaw
// turns right; pitchDeg positive looks up, clamped [-89,89].
struct FreeFlyCamera {
    glm::vec3 eyePos{0,8,14};
    float yawDeg=0.0f;
    float pitchDeg=-25.0f;
    float fovDeg=45.0f;
    float flySpeedMps=6.0f;   // wheel adjusts, clamped [0.5,30]
    glm::vec3 Eye() const { return eyePos; }
    glm::vec3 Forward() const;
    // Point 10 m ahead of the eye. Eye()+LookTarget() is what
    // "Set alliance camera to current view" captures.
    glm::vec3 LookTarget() const { return eyePos+Forward()*10.0f; }
    glm::mat4 View() const;
    glm::mat4 Projection(float aspect) const;
    // Drag = look around from the eye (eye does not move).
    void Look(float dxPixels,float dyPixels);
    // WASD fly: translate the eye along the view direction
    // (forward, incl. pitch), view-right, and world up.
    // Amounts are -1..1 axes; speedMps is scaled by dt.
    void MoveLocal(float forward,float right,float up,
                   float dtSeconds,float speedMps);
    // Mouse wheel: adjust fly speed (multiplicative per step).
    void AdjustFlySpeed(float wheelSteps);
    void SetFov(float fovDegIn);
    // Presets set a free-fly pose (eye + look direction).
    void FrameField(double lengthM,double widthM);
    void PresetTop(double lengthM,double widthM);
    // Look from a definable driver-station camera saved in the pack.
    bool PresetStationCamera(const Field::FieldManifest& m,const std::string& stationKey);
    void LookFrom(glm::vec3 eye,glm::vec3 target,float fovDegIn);
};

// World -> ImGui screen pixels inside a viewport rect. False when the
// point is behind the camera (labels must not wrap around).
bool ProjectToScreen(const glm::vec3& world,const glm::mat4& viewProj,
                     glm::vec2 viewportMin,glm::vec2 viewportSize,
                     glm::vec2& outScreen);
}
