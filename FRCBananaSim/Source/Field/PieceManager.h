
#pragma once
#include "Field/FieldSchema.h"
#include "Field/ScoringEngine.h"
#include <functional>
#include <map>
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
    // Human-player-fed pieces: owning alliance + station
    // index (-1 = placed spawn/grid piece).
    std::string alliance; int humanPlayerStation=-1;
    // On a station lift queue: station index (-1 = free),
    // progress 0 (intake) .. 1 (staging behind the gate),
    // and a short post-release capture grace so an exiting
    // piece is not instantly re-captured.
    int liftStation=-1; double liftProgress=0;
    double liftCooldownS=0; };
// One piece a Human Player Station just fed. The host
// creates the physics body at positionM with velocityMps
// (gentle, into the field - feeding, not shooting).
struct HumanPlayerFeedEvent {
    int stationIndex=-1, pieceIndex=-1;
    glm::dvec3 positionM{0,0,0}, velocityMps{0,0,0};
    // True: an existing piece was released from the lift
    // queue (host sets its body pose/velocity, no spawn).
    bool releasedExisting=false;
};
struct HumanPlayerStationState {
    int fedCount=0; bool gateOpen=false;
    double elapsedS=0, nextFeedS=0, gateCloseS=0;
    std::vector<int> liftQueue; // piece indices, front first
};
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
    // Human Player Stations: advance every station's feed
    // clock by dtS (Practice and Match both call this each
    // outer step). A station feeds when its start delay has
    // passed, its rate/gate cycle allows, its maxBalls cap
    // (0 = unlimited) is not reached, and the drop point is
    // not blocked by a piece already there (blocked feeds
    // retry next update, cap/gate untouched). Feeding opens
    // the flap gate for gateOpenDurationS; the host mirrors
    // StationState(i).gateOpen onto the gate body. Returns
    // the pieces fed this update (already in Pieces()).
    std::vector<HumanPlayerFeedEvent> UpdateHumanPlayerStations(
        double dtS);
    const std::vector<HumanPlayerStationState>&
        HumanPlayerStates() const { return hpStates_; }
    // Fire a named event: every station whose gateOpenEvent
    // matches opens its gate (latched), every station whose
    // gateCloseEvent matches closes it. Returns how many
    // stations reacted. Event source is the caller's
    // business (match clock, scoring, key, robot code...).
    int FireEvent(const std::string& name);
    // Direct gate control for one station (same latch).
    bool SetStationGateOpen(int stationIndex, bool open);
    int HumanPlayerFedCount(int stationIndex) const {
        return stationIndex>=0&&
            stationIndex<(int)hpStates_.size()
            ?hpStates_[stationIndex].fedCount:0; }
private:
    std::vector<ManagedPiece> pieces_; int nextId_=0;
    int startingPieceCount_=0; // fed pieces are appended
    std::vector<HumanPlayerStationState> hpStates_;
    std::map<std::string,ResolvedPieceConfig> configs_;
    FieldManifest manifest_; // for count warnings
};
}
