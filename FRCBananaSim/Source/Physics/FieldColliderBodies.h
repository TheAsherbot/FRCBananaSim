#pragma once
// Static Jolt bodies for field-pack colliders (Box / Wedge /
// Cylinder / Capsule / Hull / Compound) plus Human Player
// Station flap gates. This is what makes a ball physically
// fall into a hub, roll down its ramp, and exit the back
// opening - no delete/respawn/teleport.
#include "Field/FieldSchema.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <vector>
namespace FRCBananaSim::Physics {
class JoltContext;
// Bodies created for a pack. humanPlayerGates is parallel
// to manifest.humanPlayerStations (invalid ID for a
// disabled station, which gets no gate body); gates start
// CLOSED (solid both ways) and the host opens each one
// with JoltContext::SetOneWayBodyOpen while it feeds.
struct FieldBodies {
    std::vector<JPH::BodyID> colliders;
    std::vector<JPH::BodyID> humanPlayerGates;
    // Parallel to stations; invalid unless intakeEnabled.
    std::vector<JPH::BodyID> humanPlayerIntakes;
    bool Empty() const {
        return colliders.empty()&&humanPlayerGates.empty()&&
               humanPlayerIntakes.empty(); }
};
// Create one static body per manifest collider in engine
// frame, plus one flap-gate body per enabled Human Player
// Station. Caller owns removal via RemoveFieldColliderBodies.
FieldBodies CreateFieldColliderBodies(
    JoltContext& jolt, const Field::FieldManifest& manifest);
void RemoveFieldColliderBodies(JoltContext& jolt,
                               FieldBodies& bodies);
}
