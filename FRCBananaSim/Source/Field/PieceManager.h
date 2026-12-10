
#pragma once
#include "Field/FieldSchema.h"
#include "Field/ScoringEngine.h"
#include <functional>
#include <vector>
namespace FRCBananaSim::Field {
// Pooled game pieces. Host owns Jolt bodies; manager owns layout,
// reset, CCD policy, and scoring state. Body callbacks keep this
// plant-side (no Jolt include) while PhysicsSystem applies motion
// quality/sleep via RigidBodyComponent::useCCD + allowSleeping.
struct ManagedPiece { PieceState state; std::string typeId; glm::dvec3 spawn{0,0,0};
    double speedMps=0; bool launched=false, intaking=false, stored=false; };
class PieceManager {
public:
    explicit PieceManager(const FieldManifest& m);
    std::vector<ManagedPiece>& Pieces(){ return pieces_; }
    double CcdThresholdMps=2.5;
    bool NeedsCcd(const ManagedPiece& p) const {
        return p.launched||p.intaking||p.speedMps>CcdThresholdMps; }
    std::function<void(ManagedPiece&)> onBodyReset; // host: wake + SetPositionAndRotation
    void ResetToStartingLayout();
    ManagedPiece& SpawnBall(const std::string& typeId, glm::dvec3 pos);
    void RecoverOutOfBounds(const FieldManifest& m);
private:
    std::vector<ManagedPiece> pieces_; int nextId_=0;
};
}
