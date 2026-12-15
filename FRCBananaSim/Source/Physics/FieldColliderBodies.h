#pragma once
// Static Jolt bodies for field-pack colliders (Box / Wedge /
// Cylinder / Capsule / Hull / Compound). This is what makes
// a ball physically
// fall into a hub, roll down its ramp, and exit the back
// opening - no delete/respawn/teleport.
#include "Field/FieldSchema.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <vector>
namespace FRCBananaSim::Physics {
class JoltContext;
struct FieldBodies {
    std::vector<JPH::BodyID> colliders;
    bool Empty() const { return colliders.empty(); }
};
// Create one static body per manifest collider in engine
// frame. Caller owns removal via RemoveFieldColliderBodies.
FieldBodies CreateFieldColliderBodies(
    JoltContext& jolt, const Field::FieldManifest& manifest);
void RemoveFieldColliderBodies(JoltContext& jolt,
                               FieldBodies& bodies);
}
