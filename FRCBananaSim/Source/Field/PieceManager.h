
#pragma once
#include "Field/FieldSchema.h"
#include "Field/ScoringEngine.h"
#include <functional>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>
namespace FRCBananaSim::Field {
// Fully resolved piece configuration from the pack's PieceType:
// shape, size XYZ (diameter fallback for old packs), mass,
// friction, restitution, compliance, color, intended count.
// The sim spawns bodies from this, not from diameter alone.
struct ResolvedPieceConfig {
    std::string typeId, name, shape="Sphere", material;
    double diameterM=0.15;
    glm::dvec3 sizeM{0.15,0.15,0.15}; // NWU full size, resolved
    double massKg=0.22, friction=0.65, restitution=0.35, complianceK=45000;
    glm::dvec3 colorRgb{1,0.78,0.10};
    int intendedCount=0; // 0 = unspecified
    double sizeMinM=0, sizeMaxM=0; // tolerance range (diameter)
    std::vector<PieceSubShape> subShapes;
    double RestHeightM() const { return sizeM.z*0.5; }
};
ResolvedPieceConfig ResolvePieceConfig(const PieceType& t);

// Pooled game pieces. Host owns Jolt bodies; manager owns layout,
// reset, CCD policy, and scoring state. Body callbacks keep this
// plant-side (no Jolt include) while PhysicsSystem applies motion
// quality/sleep via RigidBodyComponent::useCCD + allowSleeping.
struct ManagedPiece { PieceState state; std::string typeId; glm::dvec3 spawn{0,0,0};
    ResolvedPieceConfig config;
    double speedMps=0; bool launched=false, intaking=false, stored=false;
    int spawnerIndex=-1; }; // -1 = placed spawn/grid piece
// One piece a spawner just released. Host creates the
// physics body at positionM with velocityMps (whatever
// the caller passed when firing; default zero).
struct SpawnerSpawnEvent {
    int spawnerIndex=-1, pieceIndex=-1;
    glm::dvec3 positionM{0,0,0}, velocityMps{0,0,0};
};
struct PieceSpawnerState { int stock=0; int spawnedCount=0; };
class PieceManager {
public:
    // Pieces come from the pack's spawns. A type with an intended
    // count but no placed spawns gets that many pieces in a centered
    // grid (count config is consumed, not ignored); a type with some
    // spawns but a mismatched count is left as placed and reported
    // by CountMismatchWarnings() instead of silently topped up.
    explicit PieceManager(const FieldManifest& m);
    std::vector<ManagedPiece>& Pieces(){ return pieces_; }
    const std::vector<ManagedPiece>& Pieces() const { return pieces_; }
    // Config for a type id; unknown ids (old/partial packs) resolve
    // to the documented sphere defaults rather than failing.
    ResolvedPieceConfig ConfigFor(const std::string& typeId) const;
    int IntendedCount(const std::string& typeId) const;
    int ActualCount(const std::string& typeId) const;
    std::vector<std::string> CountMismatchWarnings() const;
    double CcdThresholdMps=2.5;
    bool NeedsCcd(const ManagedPiece& p) const {
        return p.launched||p.intaking||p.speedMps>CcdThresholdMps; }
    std::function<void(ManagedPiece&)> onBodyReset; // host: wake + SetPositionAndRotation
    void ResetToStartingLayout();
    // pos.z<=0 auto-sets to the piece's resting height.
    ManagedPiece& SpawnPiece(const std::string& typeId, glm::dvec3 pos);
    ManagedPiece& SpawnBall(const std::string& typeId, glm::dvec3 pos){
        return SpawnPiece(typeId,pos); }
    void RecoverOutOfBounds(const FieldManifest& m);
    // Fire a named event. Spawners whose addEvent matches
    // gain one stock (up to capacity); spawners whose
    // spawnEvent matches release one piece with
    // velocityMps (default zero), if they have stock and
    // the spawn point is not blocked. Position: caller
    // may pass a specific drop position, or randomPosition
    // for a random drop - either way the piece is clamped
    // so the WHOLE piece fits inside the spawner's spawn
    // area. No position = area center.
    std::vector<SpawnerSpawnEvent> FireEvent(
        const std::string& name,
        glm::dvec3 velocityMps={0,0,0},
        std::optional<glm::dvec3> positionM=std::nullopt,
        bool randomPosition=false);
    // Direct calls, same rules as the events.
    bool AddToSpawner(int spawnerIndex, int count=1);
    std::vector<SpawnerSpawnEvent> SpawnFromSpawner(
        int spawnerIndex, glm::dvec3 velocityMps={0,0,0},
        std::optional<glm::dvec3> positionM=std::nullopt,
        bool randomPosition=false);
    // Clamp a requested center so the whole piece fits in
    // the spawner's area (area smaller than the piece on
    // an axis pins that axis to the area center).
    glm::dvec3 ClampToSpawnArea(int spawnerIndex,
                                glm::dvec3 requestedM) const;
    int SpawnerStock(int spawnerIndex) const {
        return spawnerIndex>=0&&
            spawnerIndex<(int)spawnerStates_.size()
            ?spawnerStates_[spawnerIndex].stock:0; }
private:
    std::vector<ManagedPiece> pieces_; int nextId_=0;
    int startingPieceCount_=0; // spawned pieces are appended
    std::vector<PieceSpawnerState> spawnerStates_;
    std::map<std::string,ResolvedPieceConfig> configs_;
    FieldManifest manifest_; // for count warnings
    std::mt19937 rng_{2352};
};
}
