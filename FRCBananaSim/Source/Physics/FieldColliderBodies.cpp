#include "Physics/FieldColliderBodies.h"
#include "Physics/JoltContext.h"
#include "Physics/PhysicsConfig.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <algorithm>
#include <cmath>
namespace FRCBananaSim::Physics {
namespace {
// NWU local point (x length, y width, z up) -> engine local
// (x width, y up, z length), matching FieldCoords.
JPH::Vec3 EngLocal(glm::dvec3 p) {
    return JPH::Vec3((float)p.y, (float)p.z, (float)p.x);
}
JPH::Ref<JPH::Shape> MakeShape(const Field::Collider& c) {
    glm::dvec3 h = c.halfExtentsM;
    h.x = std::max(0.005, h.x); h.y = std::max(0.005, h.y);
    h.z = std::max(0.005, h.z);
    if (c.shape == "Compound" && !c.subHullsM.empty()) {
        // One body, one convex hull per sub-part: a Boolean-
        // cut ramp is ONE collider entry whose hole is real.
        JPH::StaticCompoundShapeSettings compound;
        int added = 0;
        for (auto& part : c.subHullsM) {
            if (part.size() < 4) continue;
            std::vector<JPH::Vec3> pts;
            pts.reserve(part.size());
            for (auto& v : part) pts.push_back(EngLocal(v));
            JPH::ConvexHullShapeSettings hull(
                pts.data(), (int)pts.size(), 0.0f);
            auto hr = hull.Create();
            if (!hr.IsValid()) continue;
            compound.AddShape(JPH::Vec3::sZero(),
                              JPH::Quat::sIdentity(),
                              hr.Get());
            ++added;
        }
        if (added > 0) {
            auto result = compound.Create();
            if (result.IsValid()) return result.Get();
        }
        // Fall through to bounding box rather than vanish.
    }
    if (c.shape == "Hull" && c.hullVerticesM.size() >= 4) {
        // Convex hull of the local vertices (weird-shaped
        // covers). Body rotation applies yaw/pitch/roll.
        std::vector<JPH::Vec3> pts;
        pts.reserve(c.hullVerticesM.size());
        for (auto& v : c.hullVerticesM) pts.push_back(EngLocal(v));
        JPH::ConvexHullShapeSettings settings(
            pts.data(), (int)pts.size(), 0.0f);
        auto result = settings.Create();
        if (result.IsValid()) return result.Get();
        // Invalid hull: fall through to the bounding box so
        // the piece still collides instead of vanishing.
    }
    if (c.shape == "Wedge" || c.shape == "Ramp") {
        // Triangular prism: bottom rectangle, high edge at +X.
        JPH::Vec3 pts[6] = {
            EngLocal({-h.x, -h.y, -h.z}), EngLocal({h.x, -h.y, -h.z}),
            EngLocal({h.x, h.y, -h.z}),   EngLocal({-h.x, h.y, -h.z}),
            EngLocal({h.x, -h.y, h.z}),   EngLocal({h.x, h.y, h.z}),
        };
        JPH::ConvexHullShapeSettings settings(pts, 6, 0.0f);
        auto result = settings.Create();
        return result.IsValid() ? result.Get() : nullptr;
    }
    if (c.shape == "Bar") {
        // Horizontal cylinder along local Y (NWU width = engine X).
        // CylinderShape axis is engine Y; body rotation tips it.
        float r = (float)(c.radiusM > 0 ? c.radiusM : h.x);
        float hh = (float)(c.halfHeightM > 0 ? c.halfHeightM : h.y);
        JPH::CylinderShapeSettings settings(hh, r);
        auto result = settings.Create();
        return result.IsValid() ? result.Get() : nullptr;
    }
    if (c.shape == "Cylinder") {
        float r = (float)(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
        float hh = (float)(c.halfHeightM > 0 ? c.halfHeightM : h.z);
        JPH::CylinderShapeSettings settings(hh, r);
        auto result = settings.Create();
        return result.IsValid() ? result.Get() : nullptr;
    }
    if (c.shape == "Capsule") {
        float r = (float)(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
        float hh = (float)(c.halfHeightM > 0 ? c.halfHeightM
                                             : std::max(0.01, h.z - r));
        JPH::CapsuleShapeSettings settings(hh, r);
        auto result = settings.Create();
        return result.IsValid() ? result.Get() : nullptr;
    }
    if (c.shape == "Sphere") {
        float r = (float)(c.radiusM > 0 ? c.radiusM
            : std::max({h.x, h.y, h.z}));
        JPH::SphereShapeSettings settings(r);
        auto result = settings.Create();
        return result.IsValid() ? result.Get() : nullptr;
    }
    // Box (default): engine half extents swap length/width.
    JPH::BoxShapeSettings settings(
        JPH::Vec3((float)h.y, (float)h.z, (float)h.x));
    auto result = settings.Create();
    return result.IsValid() ? result.Get() : nullptr;
}
} // namespace

FieldBodies CreateFieldColliderBodies(
        JoltContext& jolt, const Field::FieldManifest& m) {
    FieldBodies bodies;
    bodies.humanPlayerGates.assign(
        m.humanPlayerStations.size(), JPH::BodyID());
    bodies.humanPlayerIntakes.assign(
        m.humanPlayerStations.size(), JPH::BodyID());
    if (!jolt.IsInitialized()) return bodies;
    auto& bi = jolt.GetBodyInterface();
    auto addBody = [&](const Field::Collider& c,
                       bool gateStartOpen) -> JPH::BodyID {
        auto shape = MakeShape(c);
        if (!shape) return JPH::BodyID();
        auto e = Field::FieldCoords::WpiNwuToEngine(
            c.centerM, m.fieldLengthM, m.fieldWidthM);
        // NWU yaw/pitch/roll -> engine Ry(yaw) Rx(-pitch)
        // Rz(roll), matching FieldBuilder preview/picking.
        const float kDeg = 3.14159265358979f / 180.0f;
        JPH::Quat rot =
            JPH::Quat::sRotation(JPH::Vec3::sAxisY(),
                                 (float)c.yawDeg * kDeg) *
            JPH::Quat::sRotation(JPH::Vec3::sAxisX(),
                                 -(float)c.pitchDeg * kDeg) *
            JPH::Quat::sRotation(JPH::Vec3::sAxisZ(),
                                 (float)c.rollDeg * kDeg);
        if (c.shape == "Bar")
            rot = rot * JPH::Quat::sRotation(JPH::Vec3::sAxisZ(),
                                             1.5707963f);
        JPH::BodyCreationSettings settings(
            shape, JPH::RVec3(e.x, e.y, e.z), rot,
            JPH::EMotionType::Static, ObjectLayers::NonMoving);
        settings.mFriction = 0.6f;
        settings.mRestitution = 0.1f;
        JPH::BodyID id = bi.CreateAndAddBody(
            settings, JPH::EActivation::DontActivate);
        if (!id.IsInvalid()) {
            if (c.oneWay) {
                // NWU direction -> engine (x=width,y=up,
                // z=length), same swap as EngLocal.
                glm::dvec3 d = Field::OneWayDirectionNwu(c);
                jolt.RegisterOneWayBody(
                    id, JPH::Vec3((float)d.y, (float)d.z,
                                  (float)d.x),
                    JPH::Vec3((float)e.x, (float)e.y, (float)e.z),
                    c.oneWayAppliesTo != "All",
                    gateStartOpen);
            }
        }
        return id;
    };
    for (const auto& c : m.colliders) {
        // Hidden = kept Boolean originals / disabled pieces:
        // ghosted in the editor, no physics body.
        if (c.hidden) continue;
        JPH::BodyID id = addBody(c, true);
        if (!id.IsInvalid()) bodies.colliders.push_back(id);
    }
    // Human Player flap gates: one-way wall, CLOSED (solid
    // both ways) until the station feeds.
    for (size_t i = 0; i < m.humanPlayerStations.size(); ++i) {
        const auto& st = m.humanPlayerStations[i];
        if (!st.enabled) continue;
        bodies.humanPlayerGates[i] =
            addBody(Field::HumanPlayerGateCollider(st),
                    st.gateStartsOpen);
        if (st.intakeEnabled)
            bodies.humanPlayerIntakes[i] =
                addBody(Field::HumanPlayerIntakeCollider(st),
                        true);
    }
    if (!bodies.Empty()) jolt.OptimizeBroadPhase();
    return bodies;
}
void RemoveFieldColliderBodies(JoltContext& jolt,
                               FieldBodies& bodies) {
    if (!jolt.IsInitialized()) { bodies = FieldBodies{}; return; }
    auto& bi = jolt.GetBodyInterface();
    auto removeAll = [&](std::vector<JPH::BodyID>& list) {
        for (auto id : list) {
            if (id.IsInvalid()) continue;
            jolt.UnregisterOneWayBody(id);
            bi.RemoveBody(id);
            bi.DestroyBody(id);
        }
        list.clear();
    };
    removeAll(bodies.colliders);
    removeAll(bodies.humanPlayerGates);
    removeAll(bodies.humanPlayerIntakes);
}
} // namespace FRCBananaSim::Physics
