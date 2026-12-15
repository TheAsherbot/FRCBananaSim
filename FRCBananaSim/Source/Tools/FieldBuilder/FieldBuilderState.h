
#pragma once
#include "Field/FieldSchema.h"
#include "Field/FieldImport.h"
#include "Field/FieldLoader.h"
#include "Field/WpilibAprilTagImport.h"
#include <deque>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>
namespace FRCBananaSim::Tools::FieldBuilder {
// One selectable entry in the dropdown: either a field pack (folder
// with field.json) or a Fusion export not yet imported (folder with
// field_import.json, shown as "<name> (import)"; selecting it runs
// the import automatically). A folder with both counts as a pack.
struct FieldPackEntry {
    std::string name;
    std::filesystem::path dir;
    bool isImport=false;
    std::string Label() const { return isImport?name+" (import)":name; }
};
// All packs and un-imported Fusion exports under a Fields root,
// sorted by name. Missing root yields an empty list.
std::vector<FieldPackEntry> DiscoverFieldPacks(const std::filesystem::path& fieldsRoot);
// Locate Resources/Fields relative to the working directory (repo root
// or build folder). Returns the first candidate that exists, else the
// repo-root candidate.
std::filesystem::path FindFieldsRoot();

// Headless-testable editor state (no GLFW/OpenGL).
struct FieldBuilderState {
    Field::FieldManifest manifest;
    std::vector<Field::AprilTag> aprilTags; // loaded from pack, for preview
    bool aprilTagsDirty=false;
    void MoveAllAprilTags(double dx,double dy,double dz,
                          double yawDeltaDeg);
    void UndoAprilTagMove();
private:
    std::vector<Field::AprilTag> aprilTagUndo_;
public:
    std::filesystem::path packDir;
    std::string lastError;
    bool LoadPack(const std::filesystem::path& dir);
    void ReloadAprilTags(); // packDir/apriltags.json if present
    Field::FieldImportReport lastImport;
    // One-click automatic setup from a Fusion field export folder/file.
    bool ImportFusionExport(const std::filesystem::path& input,
                            const std::filesystem::path& fieldsRoot);
    bool SavePack();
    // Full validation error list from the last SavePack attempt
    // (Save refuses and reports every problem, not just the first).
    std::vector<std::string> lastValidationErrors;
    // --- Undo/redo: bounded manifest snapshots -------------------
    // Discrete edits (add/delete/mirror/generate) call
    // PushUndoSnapshot() before mutating, then SyncHistoryBaseline()
    // after. Continuous GUI edits (dragging a number) are captured
    // by ObserveManifestEdit(nowS) each frame, coalesced: a burst of
    // changes within 0.6 s becomes one undo step.
    static constexpr size_t kMaxUndoSteps=100;
    void ResetHistory();
    void PushUndoSnapshot();
    void SyncHistoryBaseline();
    void ObserveManifestEdit(double nowS);
    bool Undo();
    bool Redo();
    bool CanUndo() const { return !undoStack_.empty()||historyDirty_; }
    bool CanRedo() const { return !redoStack_.empty(); }
    size_t UndoDepth() const { return undoStack_.size(); }
    size_t RedoDepth() const { return redoStack_.size(); }
    // AprilTags, automatic any season: scan the WPILib install for the
    // official layouts inside its library archives, then import the pick
    // into the current pack as apriltags.json.
    std::vector<Field::WpilibLayoutCandidate> wpilibLayouts;
    std::string aprilTagStatus;
    void ScanWpilibAprilTags();
    bool ImportWpilibAprilTags(size_t candidateIndex);
    std::vector<std::string> Validate() const;
    void MirrorColliderX(size_t i);   // Blue<->Red across field length
    // --- Mirror red<->blue / left<->right ------------------------
    // RedBlue: rotational symmetry of a real field - 180 deg yaw
    // about field center (x'=L-x, y'=W-y, yaw+=180), names swap
    // RED<->BLUE. LeftRight: mirror across the width centerline
    // (y'=W-y, yaw=-yaw), names swap LEFT<->RIGHT / L<->R.
    // MirrorCollider mirrors collider i plus every collider in
    // its group (composite pieces travel together). The copy's
    // group name is swapped the same way. With replaceExisting,
    // a collider already carrying the target name is overwritten
    // in place instead of adding a duplicate. One undo step.
    // Returns pieces created/replaced (0 = bad index).
    enum class MirrorMode { RedBlue, LeftRight };
    int MirrorCollider(size_t i,MirrorMode mode,
                       bool replaceExisting=false);
    // Mirror every collider on one side to the other:
    //   RedBlue, fromPositiveSide=true  -> Red half to Blue
    //   RedBlue, fromPositiveSide=false -> Blue half to Red
    //   LeftRight, true  -> Left (north, y>W/2) to Right
    //   LeftRight, false -> Right (south) to Left
    // Source side is decided by collider center; centerline
    // colliders are skipped. includeZonesSpawns also mirrors
    // scoring zones (alliance flips for RedBlue) and piece
    // spawns/grids from that side. One undo step. Returns
    // colliders created/replaced.
    int MirrorAllColliders(MirrorMode mode,bool fromPositiveSide,
                           bool replaceExisting=false,
                           bool includeZonesSpawns=false);
    // --- Parametric composite objects ------------------------
    // Convert collider i into ONE parametric Two-Way Ramp
    // object:
    // a single Compound entry whose parts regenerate live from
    // type + parameters + half-size. Nothing is deleted or
    // respawned at runtime; the parts are real sub-hull
    // colliders in one physics body. Name/center/size/
    // orientation/material/one-way carry over. One undo step.
    // Returns parts generated, 0 = bad index/type.
    int ConvertToParametricComposite(size_t i,
                                     const std::string& type);
    // Edit one parameter of a parametric object and regenerate
    // its parts. No undo push (continuous GUI edit; the
    // observe/coalesce history captures the burst). False when
    // i is not parametric or the key is unknown.
    bool SetParametricParam(size_t i,const std::string& key,
                            double value);
    // Regenerate a parametric object's parts after its
    // half-size changed in the GUI. No undo push.
    bool RegenerateParametric(size_t i);
    // Resize a parametric object: parameters scale with the
    // half-size (ridge offset/flat top with X, ridge height
    // with Z) so dragging the size actually resizes the
    // object instead of leaving a same-height ridge inside a
    // taller box. No undo push (continuous GUI edit).
    bool ResizeParametric(size_t i,glm::dvec3 oldHalf,
                          glm::dvec3 newHalf);
    // Split collider i into ordinary grouped pieces: a
    // Two-Way Ramp becomes its wedge/box pieces, a
    // plain Compound becomes one Hull piece per sub-hull.
    // Pieces share group = original name and mirror/move
    // together; edit them freely afterwards. One undo step.
    // Returns pieces created, 0 = not splittable / bad index.
    int SplitColliderIntoParts(size_t i);
    // Duplicate a collider as an editable piece of the same group.
    bool AddColliderPiece(size_t i);
    // Add a new editable box collider at field center (one undo
    // step). Returns its index.
    size_t AddCollider();
    // Duplicate collider i (offset +0.2 m in x, unique name, one
    // undo step). Returns new index, or colliders.size() if bad i.
    size_t DuplicateCollider(size_t i);
    // Add a collider fitted from visual faces (Generate
    // Collider tool): unique name from its shape, one undo
    // step. Returns its index.
    size_t AddGeneratedCollider(const Field::Collider& fitted);
    // Add a compound generated set (convex decomposition
    // parts) as one group, one undo step. Returns first index.
    size_t AddGeneratedColliders(
        const std::vector<Field::Collider>& fitted);
    // Boolean subtract: base collider minus cutter collider
    // (ramp with a cylinder cut out of the middle). Creates
    // the hull pieces as one group, one undo step. With
    // keepOriginalsHidden the base + cutter stay in the list
    // hidden (ghosted preview, no physics) so the cut can be
    // redone; otherwise both are deleted. Returns pieces
    // created (0 = failed, note says why). firstPieceOut
    // receives the first piece index when non-null.
    int ApplyBooleanCut(size_t baseIndex,size_t cutterIndex,
                        int segments,bool keepOriginalsHidden,
                        std::string& note,
                        size_t* firstPieceOut=nullptr);
    // Every non-hidden collider (except the cutter itself)
    // the cutter overlaps, as (index, shared volume m3),
    // largest overlap first. This is what the Boolean Cut
    // panel lists so "cutter does not overlap the base" is
    // never a mystery: the user sees which colliders the
    // cutter actually touches.
    std::vector<std::pair<size_t,double>> BooleanOverlaps(
        size_t cutterIndex,int segments) const;
    // Cut EVERY collider the cutter overlaps in one undo
    // step (e.g. one Hub Cutter through all 6 hub hull
    // segments). All pieces land in one group. A base the
    // cutter covers entirely is consumed (hidden/deleted
    // with the other originals, no pieces). Returns total
    // pieces created; 0 = nothing overlapped, note says so.
    int ApplyBooleanCutAllOverlapping(size_t cutterIndex,
                        int segments,bool keepOriginalsHidden,
                        std::string& note,
                        size_t* firstPieceOut=nullptr);
    // Merge collider i plus every collider sharing its
    // group (old Boolean/decomposition pieces) into ONE
    // Compound entry, one undo step. Returns sub-hull
    // parts in the result (0 = nothing to merge / bad i).
    // firstOut receives the compound's index.
    int MergeGroupIntoCompound(size_t i,std::string& note,
                               size_t* firstOut=nullptr);
    // Hull Simplifier: preview stats for collider i (or
    // every Hull/Compound when i<0) without mutating, and
    // apply with one undo step. Returns colliders changed
    // (apply) / that would change (preview).
    int PreviewHullSimplify(int i,
        const Field::HullSimplifyParams& params,
        Field::HullSimplifyStats& stats,std::string& note) const;
    int ApplyHullSimplify(int i,
        const Field::HullSimplifyParams& params,
        Field::HullSimplifyStats& stats,std::string& note);
    // Move a collider plus every piece of its group (boolean
    // cut pieces, hub composite) by a NWU delta, one undo
    // step. Ungrouped collider moves alone.
    bool MoveColliderGroup(size_t i,glm::dvec3 deltaNwuM);
    void MirrorColliderXY(size_t i);
    void MirrorZoneX(size_t i);
    // Rotate ALL colliders by quarter turns around the field center
    // (viewed from above, +x Blue->Red, +y South->North):
    //   +1 = 90 CW, -1 = 90 CCW, 2 = 180. Odd turns swap field
    // length/width so the rotated content still fits the rectangle.
    // Collider centers rotate and yaw shifts by the turn; half
    // extents are local (pre-yaw) so they stay. With
    // includeZonesSpawnsStations, scoring zones (centers, sizes,
    // exit pose/velocity, entry normal), piece spawns, and alliance
    // stations + DS cameras rotate together; colliders-only is the
    // default. One undo step. Returns false for a 0/360 turn.
    // Move ALL colliders by a NWU delta (x Blue->Red, y
    // South->North, z up), like Rotate All but translation.
    // includeRest also moves zones (center+exit), spawns, spawn
    // grids, stations + DS cameras. One undo step; zero = no-op.
    // This moves COLLIDERS; visualOffsetM (left panel) moves only
    // the GLB visuals - the two are independent on purpose.
    bool TranslateAllColliders(glm::dvec3 deltaM,
                               bool includeRest=false);
    // Apply a measured snap movement (NWU, already projected
    // onto the collider face normal with the correct sign for
    // the target - see FaceMeasure::snapVisual/ColliderDeltaNwuM):
    // snapVisuals adds it to visualOffsetM (GLB face lands on the
    // collider face); otherwise colliders (+rest if asked) move
    // by it onto the visual face. One undo step.
    bool ApplyMeasureSnap(glm::dvec3 deltaNwuM,bool snapVisuals,
                          bool includeRest=false);
    // Align one collider's center to a target point (NWU, e.g.
    // the centroid of a grouped visual face), moving only the
    // axes whose mask entry is true. One undo step. Returns the
    // applied delta (zero when index invalid / nothing to move).
    // Move one collider by a delta (NWU), one undo step.
    bool MoveCollider(int colliderIndex,glm::dvec3 deltaNwuM);
    // Move one measured item by a NWU delta, one undo step.
    // kind: "collider"|"zone"|"spawn"|"grid"|"station"
    // (station index = map order; subIndex 1 = its DS camera).
    // Visuals/AprilTags are not movable here (GLB offset /
    // official tag layout), returns false for them.
    bool MoveMeasuredItem(const std::string& kind,int index,
                          int subIndex,glm::dvec3 deltaNwuM);
    // Center of a measured item (collider/zone/spawn/grid/
    // spawner/start zone/station), NWU. False if unknown.
    bool MeasuredItemCenter(const std::string& kind,int index,
                            int subIndex,glm::dvec3& out) const;
    glm::dvec3 AlignColliderCenter(int colliderIndex,
                                   glm::dvec3 targetNwuM,
                                   bool axisMask[3]);
    bool RotateAllColliders(int quarterTurnsCW,
                            bool includeZonesSpawnsStations=false);
    // Rotate ALL colliders 90 degrees around ANY field axis.
    // Field coords are WPILib NWU: X = length (Blue->Red),
    // Y = width (South->North), Z = up. (Engine Y-up is a
    // different frame; the UI labels say roll/pitch/yaw + axis
    // meaning so nobody has to guess.)
    //   X = roll around the length axis: width <-> height
    //   Y = pitch around the width axis: length <-> height
    //   Z = yaw around up: the original RotateAllColliders
    // quarterTurns is right-hand-rule about the +axis
    // (+1 = +90, -1 = -90, 2 = 180); Z +90 = old 90 CCW.
    // X/Y turns keep field length/width (the carpet does not
    // move): content is re-centered on the affected horizontal
    // axis and re-grounded (lowest collider point at z=0), so a
    // field imported standing on end lays flat on the carpet.
    // Colliders are yaw-only boxes: a box whose yaw is not a
    // multiple of 90 (or a Cylinder/Ramp/Capsule) tips into an
    // orientation a yaw box cannot represent. Those become the
    // axis-aligned bounding box of the rotated shape (never
    // smaller) and are counted/named in the result warning -
    // check them by hand. One undo step.
    enum class RotateAxis { X, Y, Z };
    struct RotateResult { bool ok=false; int approximated=0;
                          std::string warning; };
    RotateResult RotateAllCollidersAxis(RotateAxis axis,int quarterTurns,
                            bool includeZonesSpawnsStations=false);
    // Last X/Y rotation approximation warning ("" = exact).
    std::string rotateWarning;
    // Capture the current preview camera as a station's
    // driver-station camera ("Set alliance camera to current
    // view"). Eye/look-target are ENGINE frame (+X north/+Y up/
    // +Z toward Red, field center origin, as FreeFlyCamera uses);
    // stored cam* fields are NWU. One undo step. False (no
    // change) for unknown station or eye==target.
    // Start poses are optional (rules may only require
    // bumpers on a start line = a start zone): delete a
    // station, or add one back with seeded defaults.
    bool DeleteStation(const std::string& key);
    bool AddStation(const std::string& key);
    bool SetStationCameraFromView(const std::string& stationKey,
                                  glm::dvec3 eyeEngine,
                                  glm::dvec3 lookTargetEngine,
                                  double fovDeg);
    // Legacy scrambled-pack detection: packs imported before the
    // coordinate-frame fix have height as length / carpet length as
    // width (e.g. 3.06 x 22.55 m). Non-empty = warning to show,
    // suggesting re-import; empty = looks sane.
    std::string packWarning;
    std::string DetectLegacyScrambledPack() const;
    // One-click repair of a legacy scrambled pack (also runs
    // automatically on LoadPack). One undo step. False = pack does
    // not look legacy, nothing changed.
    bool RepairLegacyPack();
    // Non-blocking validator warnings (OOB zones/spawns).
    std::vector<std::string> ValidateWarnings() const;
    void AddSpawnGrid(const std::string& typeId, glm::dvec3 origin, int nx, int ny, double spacingM);
    // Grid spawner: start point + per-axis spacing/count. Optionally
    // clears existing spawns of this type first. Returns spawns added;
    // also syncs the piece type's intended count.
    // Bounds-checked grid: every spawn center must land inside the
    // field rectangle. On any out-of-bounds spawn (or bad counts /
    // unknown type) NOTHING is generated or cleared and the result
    // message says why. Spawn Z auto-sets to the piece's resting
    // height (diameter/2 for a sphere); edit Z afterwards per spawn.
    struct GridResult { bool ok=false; int added=0; int outOfBounds=0;
                        std::string message; };
    GridResult GenerateSpawnGridChecked(const std::string& typeId, glm::dvec3 start,
                          int countX, int countY, double spacingXM, double spacingYM,
                          bool clearExistingOfType);
    int GenerateSpawnGrid(const std::string& typeId, glm::dvec3 start,
                          int countX, int countY, double spacingXM, double spacingYM,
                          bool clearExistingOfType);
    // Single spawn at (x,y) with Z auto-set to resting height.
    // Refuses out-of-field positions. Returns false + lastError.
    bool AddSpawn(const std::string& typeId, double xM, double yM);
    int SpawnCountForType(const std::string& typeId) const;
    // Persistent spawn grid object (editable later, expands at
    // preview/sim load). Returns grid index or -1.
    int AddSpawnGrid(const std::string& typeId);
    // Piece Spawner object (Game Pieces tab): stocked
    // section released by events. Add places a Blue
    // spawner; mirror it for Red (event names follow).
    // Returns index or -1.
    int AddPieceSpawner(const std::string& typeId);
    int MirrorPieceSpawner(size_t i,MirrorMode mode,
                                 bool replaceExisting=false);
    // --- Mirror planes -------------------------------------
    // Reflect an item across manifest.mirrorPlanes[plane].
    // kind: collider/zone/spawn/grid/spawner/start zone.
    // Collider mirrors its whole group. Alliance/name/event
    // tokens swap when the copy lands on the other field
    // half. One undo step. Returns copies made.
    int MirrorItemAcrossPlane(const std::string& kind,size_t i,
                              size_t plane,bool replaceExisting=true,
                              bool inPlace=false);
    int MirrorAllAcrossPlane(size_t plane,bool includeRest,
                             bool replaceExisting=true);
    int AddMirrorPlane(glm::dvec3 point,glm::dvec3 normal,
                       const std::string& name="");
    int MirrorScoringZone(size_t i,MirrorMode mode,
                          bool replaceExisting=false);
    int MirrorSpawn(size_t i,MirrorMode mode,
                    bool replaceExisting=false);
    int MirrorSpawnGrid(size_t i,MirrorMode mode,
                        bool replaceExisting=false);
    std::string RenamePieceSpawner(
        size_t i,const std::string& newName);
    std::string PieceSpawnerLabel(size_t i) const;
    int AddStartZone();
    int MirrorStartZone(size_t i,MirrorMode mode,
                        bool replaceExisting=false);
    std::string RenameStartZone(size_t i,
                                const std::string& newName);
    std::string StartZoneLabel(size_t i) const;
    // Compound piece presets (editable sub-shapes after).
    bool ApplyConePreset(size_t pieceTypeIndex);
    bool ApplyIndentedPrismPreset(size_t pieceTypeIndex);
    std::string RenameGrid(size_t i,const std::string& newName);
    std::string GridLabel(size_t i) const;
    // --- Renaming (collapsible-header labels) --------------------
    // Every editor entry has a human-readable name shown in its
    // collapsible header. Rename* trims whitespace, rejects empty
    // (returns ""), and makes duplicates unique with a " (2)",
    // " (3)", ... suffix within that entry kind, so headers are
    // never ambiguous. Returns the final name; one undo step when
    // the name actually changes. Station rename re-keys the map
    // (the key IS the station name). Piece-type rename changes the
    // display name only; the id (spawn typeId key) is separate.
    std::string RenameCollider(size_t i,const std::string& newName);
    std::string RenameZone(size_t i,const std::string& newName);
    std::string RenamePieceType(size_t i,const std::string& newName);
    std::string RenameSpawn(size_t i,const std::string& newName);
    std::string RenameStation(const std::string& oldName,
                              const std::string& newName);
    // Header labels with fallbacks for unnamed entries.
    std::string ColliderLabel(size_t i) const;
    std::string ZoneLabel(size_t i) const;
    std::string PieceTypeLabel(size_t i) const;
    std::string SpawnLabel(size_t i) const;
    // Intended-count vs actual-spawn-count warnings (Game Pieces tab).
    std::vector<std::string> CountMismatchWarnings() const;
private:
    std::deque<Field::FieldManifest> undoStack_, redoStack_;
    // AprilTags ride along with manifest snapshots so Ctrl+Z
    // undoes tag moves too.
    std::deque<std::vector<Field::AprilTag>> tagUndoStack_,
        tagRedoStack_;
    std::vector<Field::AprilTag> historyBaselineTags_;
    Field::FieldManifest historyBaseline_; // manifest at last checkpoint
    std::string historyBaselineJson_, historyObservedJson_;
    bool historyDirty_=false; double historyDirtySinceS_=0;
    void PushBounded(std::deque<Field::FieldManifest>& stack,
                     const Field::FieldManifest& snap);
    void FlushPendingEdit();
};
}
