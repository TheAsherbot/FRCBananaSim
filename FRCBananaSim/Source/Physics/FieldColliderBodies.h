#pragma once
// Static Jolt bodies for field-pack colliders (Box / Wedge /
// Cylinder / Capsule, incl. composite hub/bump pieces). This is
// what makes a ball physically fall into a hub, roll down its
// ramp, and exit the back opening - no delete/respawn/teleport.
#include "Field/FieldSchema.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <vector>
namespace FRCBananaSim::Physics {
class JoltContext;
// Create one static body per manifest collider in engine frame.
// Returns created body IDs (caller owns removal via
// RemoveFieldColliderBodies). Wedge = convex hull prism, high
// edge at local +X (NWU), slope down toward -X, yaw rotates it.
std::vector<JPH::BodyID> CreateFieldColliderBodies(
    JoltContext& jolt, const Field::FieldManifest& manifest);
void RemoveFieldColliderBodies(JoltContext& jolt,
                               std::vector<JPH::BodyID>& bodies);
}
