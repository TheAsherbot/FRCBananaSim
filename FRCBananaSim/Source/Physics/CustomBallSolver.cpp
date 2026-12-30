/**
 * @file CustomBallSolver.cpp
 * @brief Level 3 custom lightweight spatial-hash sphere solver implementation.
 */

#include "Physics/CustomBallSolver.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/JoltContext.h"
#include "Physics/Components/RigidBodyComponent.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace FRCBananaSim::Physics
{
    namespace
    {
        constexpr float kGravity = 9.80665f;
        constexpr float kAirDensity = 1.225f;
        constexpr float kFloorFriction = 0.85f;
        constexpr float kFloorRestitution = 0.05f;
        constexpr float kRestitutionVelThresh = 0.35f;
        constexpr float kPenetrationSlop = 0.0005f;
        constexpr float kPosCorrectionPercent = 0.80f;

        inline glm::vec3 EngLocalVec(const glm::dvec3& p)
        {
            return glm::vec3(static_cast<float>(p.y), static_cast<float>(p.z), static_cast<float>(p.x));
        }

        // Exact closest point on triangle (a, b, c) to point p (Ericson, Real-Time Collision Detection).
        glm::vec3 ClosestPointOnTriangle(
            const glm::vec3& p,
            const glm::vec3& a,
            const glm::vec3& b,
            const glm::vec3& c)
        {
            const glm::vec3 ab = b - a;
            const glm::vec3 ac = c - a;
            const glm::vec3 ap = p - a;

            const float d1 = glm::dot(ab, ap);
            const float d2 = glm::dot(ac, ap);
            if (d1 <= 0.0f && d2 <= 0.0f) return a;

            const glm::vec3 bp = p - b;
            const float d3 = glm::dot(ab, bp);
            const float d4 = glm::dot(ac, bp);
            if (d3 >= 0.0f && d4 <= d3) return b;

            const float vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
            {
                const float v = d1 / (d1 - d3);
                return a + v * ab;
            }

            const glm::vec3 cp = p - c;
            const float d5 = glm::dot(ab, cp);
            const float d6 = glm::dot(ac, cp);
            if (d6 >= 0.0f && d5 <= d6) return c;

            const float vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
            {
                const float w = d2 / (d2 - d6);
                return a + w * ac;
            }

            const float va = d3 * d6 - d5 * d4;
            if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)
            {
                const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                return b + w * (c - b);
            }

            const float denom = 1.0f / (va + vb + vc);
            const float v = vb * denom;
            const float w = vc * denom;
            return a + ab * v + ac * w;
        }

        glm::quat SafeQuatNormalize(const glm::quat& q)
        {
            const float lenSq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if (lenSq < 1e-12f || !std::isfinite(lenSq))
            {
                return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            }
            const float inv = 1.0f / std::sqrt(lenSq);
            return glm::quat(q.w * inv, q.x * inv, q.y * inv, q.z * inv);
        }

        void ExpandAabbPoint(glm::vec3& mn, glm::vec3& mx, const glm::vec3& p)
        {
            mn = glm::min(mn, p);
            mx = glm::max(mx, p);
        }

        void ComputeObbAabb(
            const glm::vec3& pos,
            const glm::quat& rot,
            const glm::vec3& halfExtents,
            glm::vec3& outMin,
            glm::vec3& outMax)
        {
            const glm::mat3 r = glm::mat3_cast(rot);
            const glm::vec3 ax = glm::abs(r[0]) * halfExtents.x
                               + glm::abs(r[1]) * halfExtents.y
                               + glm::abs(r[2]) * halfExtents.z;
            outMin = pos - ax;
            outMax = pos + ax;
        }
    } // namespace

    uint32_t CustomBallSolver::HashCell(int cx, int cy, int cz)
    {
        const uint32_t ux = static_cast<uint32_t>(cx) * 73856093u;
        const uint32_t uy = static_cast<uint32_t>(cy) * 19349663u;
        const uint32_t uz = static_cast<uint32_t>(cz) * 83492791u;
        return (ux ^ uy ^ uz) & static_cast<uint32_t>(kHashBuckets - 1);
    }

    void CustomBallSolver::Reset()
    {
        balls_.clear();
        entityToBallIdx_.clear();
        hashNext_.clear();
        ClearFieldColliders();
        for (auto& rc : robotCaches_)
        {
            rc = RobotCache{};
        }
    }

    void CustomBallSolver::ClearFieldColliders()
    {
        fieldShapes_.clear();
        triPool_.clear();
        oneWayGateCount_ = 0;
        for (auto& c : fieldCells_) c.clear();
        fieldOversizeIndices_.clear();
        for (auto& rc : robotCaches_)
        {
            rc.built = false;
            rc.parts.clear();
        }
    }

    void CustomBallSolver::AppendConvexHullTriangles(const JPH::Shape* shape, uint32_t& outStart, uint32_t& outCount)
    {
        outStart = static_cast<uint32_t>(triPool_.size());
        outCount = 0;
        if (!shape || shape->GetSubType() != JPH::EShapeSubType::ConvexHull)
        {
            return;
        }
        const auto* hull = static_cast<const JPH::ConvexHullShape*>(shape);
        const JPH::Vec3 hullCom = hull->GetCenterOfMass();
        const JPH::uint numFaces = hull->GetNumFaces();
        JPH::uint idxBuf[64];
        for (JPH::uint f = 0; f < numFaces; ++f)
        {
            const JPH::uint count = hull->GetFaceVertices(f, 64, idxBuf);
            if (count < 3) continue;
            const JPH::Vec3 jv0 = hull->GetPoint(idxBuf[0]) + hullCom;
            const glm::vec3 v0(jv0.GetX(), jv0.GetY(), jv0.GetZ());
            for (JPH::uint i = 1; i + 1 < count; ++i)
            {
                const JPH::Vec3 jv1 = hull->GetPoint(idxBuf[i]) + hullCom;
                const JPH::Vec3 jv2 = hull->GetPoint(idxBuf[i + 1]) + hullCom;
                const glm::vec3 v1(jv1.GetX(), jv1.GetY(), jv1.GetZ());
                const glm::vec3 v2(jv2.GetX(), jv2.GetY(), jv2.GetZ());
                const glm::vec3 crossN = glm::cross(v1 - v0, v2 - v0);
                const float len = glm::length(crossN);
                if (len < 1e-8f) continue;
                HullTri tri;
                tri.v0 = v0;
                tri.v1 = v1;
                tri.v2 = v2;
                tri.normal = crossN / len;
                tri.planeD = glm::dot(tri.normal, v0);
                triPool_.push_back(tri);
                ++outCount;
            }
        }
    }

    void CustomBallSolver::BuildFieldColliders(const Field::FieldManifest& manifest)
    {
        fieldShapes_.clear();
        oneWayGateCount_ = 0;
        for (auto& c : fieldCells_) c.clear();
        fieldOversizeIndices_.clear();
        // Preserve any robot triPool entries cleanly? Actually robots rebuild lazily if triPool cleared,
        // so mark robot caches stale if triPool is reset.
        triPool_.clear();
        for (auto& rc : robotCaches_)
        {
            rc.built = false;
            rc.parts.clear();
        }

        constexpr float kDeg = 3.14159265358979f / 180.0f;
        for (const auto& c : manifest.colliders)
        {
            if (c.hidden) continue;

            const glm::dvec3 e = Field::FieldCoords::WpiNwuToEngine(
                c.centerM, manifest.fieldLengthM, manifest.fieldWidthM);
            const glm::vec3 pos(static_cast<float>(e.x), static_cast<float>(e.y), static_cast<float>(e.z));
            glm::quat rot =
                glm::angleAxis(static_cast<float>(c.yawDeg) * kDeg, glm::vec3(0, 1, 0)) *
                glm::angleAxis(-static_cast<float>(c.pitchDeg) * kDeg, glm::vec3(1, 0, 0)) *
                glm::angleAxis(static_cast<float>(c.rollDeg) * kDeg, glm::vec3(0, 0, 1));
            if (c.shape == "Bar")
            {
                rot = rot * glm::angleAxis(1.5707963268f, glm::vec3(0, 0, 1));
            }
            rot = SafeQuatNormalize(rot);
            const glm::quat invRot = glm::conjugate(rot);

            glm::dvec3 h = c.halfExtentsM;
            h.x = std::max(0.005, h.x);
            h.y = std::max(0.005, h.y);
            h.z = std::max(0.005, h.z);

            auto setupOneWay = [&](StaticShape& ss)
            {
                if (c.oneWay)
                {
                    ss.oneWay = true;
                    ss.oneWayGateIndex = (oneWayGateCount_ < 64) ? oneWayGateCount_++ : -1;
                    const glm::dvec3 d = Field::OneWayDirectionNwu(c);
                    glm::vec3 ed(static_cast<float>(d.y), static_cast<float>(d.z), static_cast<float>(d.x));
                    const float len = glm::length(ed);
                    ss.oneWayDir = (len > 1e-6f) ? (ed / len) : glm::vec3(0, -1, 0);
                    ss.oneWayCenter = pos;
                    ss.oneWayPiecesOnly = (c.oneWayAppliesTo != "All");
                }
            };

            if (c.shape == "Compound" && !c.subHullsM.empty())
            {
                bool anyAdded = false;
                for (const auto& part : c.subHullsM)
                {
                    if (part.size() < 4) continue;
                    std::vector<JPH::Vec3> pts;
                    pts.reserve(part.size());
                    for (const auto& v : part)
                    {
                        const glm::vec3 ev = EngLocalVec(v);
                        pts.push_back(JPH::Vec3(ev.x, ev.y, ev.z));
                    }
                    JPH::ConvexHullShapeSettings hullSettings(pts.data(), static_cast<int>(pts.size()), 0.0f);
                    auto res = hullSettings.Create();
                    if (!res.IsValid()) continue;
                    StaticShape ss;
                    ss.kind = PrimKind::Hull;
                    ss.pos = pos;
                    ss.rot = rot;
                    ss.invRot = invRot;
                    AppendConvexHullTriangles(res.Get().GetPtr(), ss.triStart, ss.triCount);
                    if (ss.triCount == 0) continue;
                    glm::vec3 mn(1e9f), mx(-1e9f);
                    for (uint32_t ti = 0; ti < ss.triCount; ++ti)
                    {
                        const auto& tr = triPool_[ss.triStart + ti];
                        ExpandAabbPoint(mn, mx, pos + rot * tr.v0);
                        ExpandAabbPoint(mn, mx, pos + rot * tr.v1);
                        ExpandAabbPoint(mn, mx, pos + rot * tr.v2);
                    }
                    ss.aabbMin = mn - glm::vec3(0.02f);
                    ss.aabbMax = mx + glm::vec3(0.02f);
                    setupOneWay(ss);
                    fieldShapes_.push_back(ss);
                    anyAdded = true;
                }
                if (anyAdded) continue;
            }

            if (c.shape == "Hull" && c.hullVerticesM.size() >= 4)
            {
                std::vector<JPH::Vec3> pts;
                pts.reserve(c.hullVerticesM.size());
                for (const auto& v : c.hullVerticesM)
                {
                    const glm::vec3 ev = EngLocalVec(v);
                    pts.push_back(JPH::Vec3(ev.x, ev.y, ev.z));
                }
                JPH::ConvexHullShapeSettings hullSettings(pts.data(), static_cast<int>(pts.size()), 0.0f);
                auto res = hullSettings.Create();
                if (res.IsValid())
                {
                    StaticShape ss;
                    ss.kind = PrimKind::Hull;
                    ss.pos = pos;
                    ss.rot = rot;
                    ss.invRot = invRot;
                    AppendConvexHullTriangles(res.Get().GetPtr(), ss.triStart, ss.triCount);
                    if (ss.triCount > 0)
                    {
                        glm::vec3 mn(1e9f), mx(-1e9f);
                        for (uint32_t ti = 0; ti < ss.triCount; ++ti)
                        {
                            const auto& tr = triPool_[ss.triStart + ti];
                            ExpandAabbPoint(mn, mx, pos + rot * tr.v0);
                            ExpandAabbPoint(mn, mx, pos + rot * tr.v1);
                            ExpandAabbPoint(mn, mx, pos + rot * tr.v2);
                        }
                        ss.aabbMin = mn - glm::vec3(0.02f);
                        ss.aabbMax = mx + glm::vec3(0.02f);
                        setupOneWay(ss);
                        fieldShapes_.push_back(ss);
                        continue;
                    }
                }
            }

            if (c.shape == "Wedge" || c.shape == "Ramp")
            {
                const float hx = static_cast<float>(h.x);
                const float hy = static_cast<float>(h.y);
                const float hz = static_cast<float>(h.z);
                const glm::vec3 p[6] = {
                    EngLocalVec({-hx, -hy, -hz}), EngLocalVec({hx, -hy, -hz}),
                    EngLocalVec({hx, hy, -hz}),   EngLocalVec({-hx, hy, -hz}),
                    EngLocalVec({hx, -hy, hz}),   EngLocalVec({hx, hy, hz}),
                };
                JPH::Vec3 pts[6];
                for (int i = 0; i < 6; ++i) pts[i] = JPH::Vec3(p[i].x, p[i].y, p[i].z);
                JPH::ConvexHullShapeSettings wedgeSettings(pts, 6, 0.0f);
                auto res = wedgeSettings.Create();
                if (res.IsValid())
                {
                    StaticShape ss;
                    ss.kind = PrimKind::Hull;
                    ss.pos = pos;
                    ss.rot = rot;
                    ss.invRot = invRot;
                    AppendConvexHullTriangles(res.Get().GetPtr(), ss.triStart, ss.triCount);
                    if (ss.triCount > 0)
                    {
                        glm::vec3 mn(1e9f), mx(-1e9f);
                        for (uint32_t ti = 0; ti < ss.triCount; ++ti)
                        {
                            const auto& tr = triPool_[ss.triStart + ti];
                            ExpandAabbPoint(mn, mx, pos + rot * tr.v0);
                            ExpandAabbPoint(mn, mx, pos + rot * tr.v1);
                            ExpandAabbPoint(mn, mx, pos + rot * tr.v2);
                        }
                        ss.aabbMin = mn - glm::vec3(0.02f);
                        ss.aabbMax = mx + glm::vec3(0.02f);
                        setupOneWay(ss);
                        fieldShapes_.push_back(ss);
                        continue;
                    }
                }
            }

            StaticShape ss;
            ss.pos = pos;
            ss.rot = rot;
            ss.invRot = invRot;
            if (c.shape == "Bar")
            {
                ss.kind = PrimKind::CylinderY;
                ss.radius = static_cast<float>(c.radiusM > 0 ? c.radiusM : h.x);
                ss.halfHeight = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : h.y);
                ComputeObbAabb(pos, rot, glm::vec3(ss.radius, ss.halfHeight, ss.radius), ss.aabbMin, ss.aabbMax);
            }
            else if (c.shape == "Cylinder")
            {
                ss.kind = PrimKind::CylinderY;
                ss.radius = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
                ss.halfHeight = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : h.z);
                ComputeObbAabb(pos, rot, glm::vec3(ss.radius, ss.halfHeight, ss.radius), ss.aabbMin, ss.aabbMax);
            }
            else if (c.shape == "Capsule")
            {
                ss.kind = PrimKind::CapsuleY;
                ss.radius = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
                ss.halfHeight = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : std::max(0.01, h.z - ss.radius));
                ComputeObbAabb(pos, rot, glm::vec3(ss.radius, ss.halfHeight + ss.radius, ss.radius), ss.aabbMin, ss.aabbMax);
            }
            else if (c.shape == "Sphere")
            {
                ss.kind = PrimKind::Sphere;
                ss.radius = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max({h.x, h.y, h.z}));
                ss.aabbMin = pos - glm::vec3(ss.radius);
                ss.aabbMax = pos + glm::vec3(ss.radius);
            }
            else
            {
                ss.kind = PrimKind::Box;
                ss.halfExtents = glm::vec3(static_cast<float>(h.y), static_cast<float>(h.z), static_cast<float>(h.x));
                ComputeObbAabb(pos, rot, ss.halfExtents, ss.aabbMin, ss.aabbMax);
            }
            ss.aabbMin -= glm::vec3(0.02f);
            ss.aabbMax += glm::vec3(0.02f);
            setupOneWay(ss);
            fieldShapes_.push_back(ss);
        }

        RebuildFieldCellGrid();
    }

    void CustomBallSolver::RebuildFieldCellGrid()
    {
        for (auto& c : fieldCells_) c.clear();
        fieldOversizeIndices_.clear();

        for (size_t i = 0; i < fieldShapes_.size(); ++i)
        {
            const auto& ss = fieldShapes_[i];
            const int ix0 = static_cast<int>(std::floor(ss.aabbMin.x - 0.25f - kFieldGridMin));
            const int ix1 = static_cast<int>(std::floor(ss.aabbMax.x + 0.25f - kFieldGridMin));
            const int iz0 = static_cast<int>(std::floor(ss.aabbMin.z - 0.25f - kFieldGridMin));
            const int iz1 = static_cast<int>(std::floor(ss.aabbMax.z + 0.25f - kFieldGridMin));
            if (ix0 < 0 || ix1 >= kFieldGridN || iz0 < 0 || iz1 >= kFieldGridN)
            {
                fieldOversizeIndices_.push_back(static_cast<uint16_t>(i));
                // Also clamp-insert inside grid so interior tests still find it quickly
            }
            const int cx0 = std::max(0, ix0);
            const int cx1 = std::min(kFieldGridN - 1, ix1);
            const int cz0 = std::max(0, iz0);
            const int cz1 = std::min(kFieldGridN - 1, iz1);
            for (int gz = cz0; gz <= cz1; ++gz)
            {
                for (int gx = cx0; gx <= cx1; ++gx)
                {
                    fieldCells_[static_cast<size_t>(gz) * kFieldGridN + gx].push_back(static_cast<uint16_t>(i));
                }
            }
        }
    }

    void CustomBallSolver::ExtractJoltShapeTree(
        const JPH::Shape* shape,
        const glm::vec3& localPos,
        const glm::quat& localRot,
        uint32_t inheritedFlags,
        Core::ECS::Core::Entity ownerEnt,
        bool isNetSegment,
        std::vector<RobotShapePart>& outParts)
    {
        if (!shape) { return; }
        const uint32_t flags = inheritedFlags | static_cast<uint32_t>(shape->GetUserData());
        constexpr uint32_t kSkipBallMask =
            Components::ColliderRoleFlags::IgnoreBall |
            Components::ColliderRoleFlags::RollerHousing |
            Components::ColliderRoleFlags::AnalyticArcRamp;
        if ((flags & kSkipBallMask) != 0u)
        {
            return;
        }

        const JPH::EShapeSubType sub = shape->GetSubType();
        if (sub == JPH::EShapeSubType::OffsetCenterOfMass)
        {
            const auto* dec = static_cast<const JPH::DecoratedShape*>(shape);
            ExtractJoltShapeTree(dec->GetInnerShape(), localPos, localRot, flags, ownerEnt, isNetSegment, outParts);
            return;
        }
        if (sub == JPH::EShapeSubType::StaticCompound || sub == JPH::EShapeSubType::MutableCompound)
        {
            const auto* comp = static_cast<const JPH::CompoundShape*>(shape);
            const JPH::Vec3 compCom = comp->GetCenterOfMass();
            for (const auto& s : comp->GetSubShapes())
            {
                if (!s.mShape) continue;
                const JPH::Quat jr = s.GetRotation();
                const glm::quat sRot = SafeQuatNormalize(glm::quat(jr.GetW(), jr.GetX(), jr.GetY(), jr.GetZ()));
                const JPH::Vec3 jCom = s.mShape->GetCenterOfMass();
                const JPH::Vec3 jOrigin = compCom + s.GetPositionCOM() - jr * jCom;
                const glm::vec3 sPos(jOrigin.GetX(), jOrigin.GetY(), jOrigin.GetZ());

                const glm::vec3 nextPos = localPos + localRot * sPos;
                const glm::quat nextRot = SafeQuatNormalize(localRot * sRot);
                const uint32_t nextFlags = flags | static_cast<uint32_t>(s.mUserData);
                ExtractJoltShapeTree(s.mShape.GetPtr(), nextPos, nextRot, nextFlags, ownerEnt, isNetSegment, outParts);
            }
            return;
        }

        RobotShapePart part;
        part.ownerEntity = ownerEnt;
        part.localPos = localPos;
        part.localRot = localRot;
        part.roleFlags = flags;
        part.isNetSegment = isNetSegment;

        if (sub == JPH::EShapeSubType::Box)
        {
            const auto* box = static_cast<const JPH::BoxShape*>(shape);
            const JPH::Vec3 he = box->GetHalfExtent();
            part.kind = PrimKind::Box;
            part.halfExtents = glm::vec3(he.GetX(), he.GetY(), he.GetZ());
            outParts.push_back(part);
        }
        else if (sub == JPH::EShapeSubType::Sphere)
        {
            const auto* sph = static_cast<const JPH::SphereShape*>(shape);
            part.kind = PrimKind::Sphere;
            part.radius = sph->GetRadius();
            outParts.push_back(part);
        }
        else if (sub == JPH::EShapeSubType::Cylinder)
        {
            const auto* cyl = static_cast<const JPH::CylinderShape*>(shape);
            part.kind = PrimKind::CylinderY;
            part.radius = cyl->GetRadius();
            part.halfHeight = cyl->GetHalfHeight();
            outParts.push_back(part);
        }
        else if (sub == JPH::EShapeSubType::Capsule)
        {
            const auto* cap = static_cast<const JPH::CapsuleShape*>(shape);
            part.kind = PrimKind::CapsuleY;
            part.radius = cap->GetRadius();
            part.halfHeight = cap->GetHalfHeightOfCylinder();
            outParts.push_back(part);
        }
        else if (sub == JPH::EShapeSubType::ConvexHull)
        {
            part.kind = PrimKind::Hull;
            AppendConvexHullTriangles(shape, part.triStart, part.triCount);
            if (part.triCount > 0)
            {
                outParts.push_back(part);
            }
        }
    }

    void CustomBallSolver::RebuildRobotCache(
        const CustomRobotSlotDesc& desc,
        JoltContext& jolt,
        const Core::ECS::Core::Scene& scene)
    {
        if (desc.slotIndex >= robotCaches_.size()) return;
        RobotCache& cache = robotCaches_[desc.slotIndex];
        cache.parts.clear();
        cache.built = true;
        cache.active = desc.active;
        cache.setupMode = desc.setupCollisionMode;
        cache.chassisEntity = desc.chassisEntity;
        cache.chassisBodyID = desc.chassisBodyID;

        if (!desc.active || desc.chassisEntity == Core::ECS::Core::invalidEntity || desc.chassisBodyID.IsInvalid() || !jolt.IsInitialized())
        {
            return;
        }

        const auto& lockIface = jolt.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
        const JPH::Body* body = lockIface.TryGetBody(desc.chassisBodyID);
        if (!body || !body->GetShape())
        {
            return;
        }

        const JPH::Shape* rootShape = body->GetShape();
        if (rootShape->GetSubType() == JPH::EShapeSubType::OffsetCenterOfMass)
        {
            rootShape = static_cast<const JPH::DecoratedShape*>(rootShape)->GetInnerShape();
        }
        if (!rootShape) return;

        if (rootShape->GetSubType() == JPH::EShapeSubType::MutableCompound ||
            rootShape->GetSubType() == JPH::EShapeSubType::StaticCompound)
        {
            const auto* comp = static_cast<const JPH::CompoundShape*>(rootShape);
            const JPH::Vec3 compCom = comp->GetCenterOfMass();
            const auto& subs = comp->GetSubShapes();
            for (uint32_t sIdx = 0; sIdx < subs.size(); ++sIdx)
            {
                const auto& sub = subs[sIdx];
                if (!sub.mShape) continue;

                Core::ECS::Core::Entity ownerEnt = desc.chassisEntity;
                bool isAttached = false;
                bool isNet = false;
                for (const auto& att : desc.attachedParts)
                {
                    if (att.subShapeIndex == sIdx && att.entity != Core::ECS::Core::invalidEntity)
                    {
                        ownerEnt = att.entity;
                        isAttached = true;
                        isNet = att.isNetSegment;
                        break;
                    }
                }
                if (!scene.IsEntityValid(ownerEnt)) continue;

                const uint32_t outerFlags = static_cast<uint32_t>(sub.mUserData) | static_cast<uint32_t>(sub.mShape->GetUserData());
                if (isAttached)
                {
                    // Attached part's StaticCompoundShape is already authored in ownerEnt's local frame.
                    ExtractJoltShapeTree(sub.mShape.GetPtr(), glm::vec3(0.0f), glm::quat(1, 0, 0, 0),
                                         outerFlags, ownerEnt, isNet, cache.parts);
                }
                else
                {
                    const JPH::Quat jr = sub.GetRotation();
                    const glm::quat sRot = SafeQuatNormalize(glm::quat(jr.GetW(), jr.GetX(), jr.GetY(), jr.GetZ()));
                    const JPH::Vec3 jCom = sub.mShape->GetCenterOfMass();
                    const JPH::Vec3 jOrigin = compCom + sub.GetPositionCOM() - jr * jCom;
                    const glm::vec3 sPos(jOrigin.GetX(), jOrigin.GetY(), jOrigin.GetZ());
                    ExtractJoltShapeTree(sub.mShape.GetPtr(), sPos, sRot,
                                         outerFlags, desc.chassisEntity, false, cache.parts);
                }
            }
        }
        else
        {
            ExtractJoltShapeTree(rootShape, glm::vec3(0.0f), glm::quat(1, 0, 0, 0), 0u,
                                 desc.chassisEntity, false, cache.parts);
        }
    }

    void CustomBallSolver::ClearRobotCache(uint32_t slotIndex)
    {
        if (slotIndex < robotCaches_.size())
        {
            robotCaches_[slotIndex] = RobotCache{};
        }
    }

    void CustomBallSolver::ActivateForScene(Core::ECS::Core::Scene& scene, JoltContext& jolt)
    {
        balls_.clear();
        entityToBallIdx_.clear();

        if (!jolt.IsInitialized()) return;
        const auto& lockIface = jolt.GetPhysicsSystem().GetBodyLockInterfaceNoLock();
        auto& bi = jolt.GetBodyInterface();

        scene.Each<Interaction::Components::GamePieceComponent>(
            [&](Core::ECS::Core::Entity e, Interaction::Components::GamePieceComponent& gp)
        {
            auto* rb = scene.GetComponent<Components::RigidBodyComponent>(e);
            auto* t = scene.GetComponent<Core::ECS::Components::TransformComponent>(e);
            if (!t) return;

            CustomBall b;
            b.entity = e;
            b.bodyID = (rb && !rb->bodyID.IsInvalid()) ? rb->bodyID : gp.bodyID;
            b.pos = t->position;
            b.prevSyncedPos = t->position;
            b.rot = SafeQuatNormalize(t->rotation);
            b.vel = gp.linearVelocity;
            b.omega = gp.angularVelocity;
            if (rb)
            {
                if (rb->isCreated && !rb->bodyID.IsInvalid())
                {
                    if (const JPH::Body* jb = lockIface.TryGetBody(rb->bodyID))
                    {
                        if (jb->IsInBroadPhase())
                        {
                            const JPH::RVec3 jp = jb->GetPosition();
                            const JPH::Quat jr = jb->GetRotation();
                            const JPH::Vec3 jv = jb->GetLinearVelocity();
                            const JPH::Vec3 jw = jb->GetAngularVelocity();
                            b.pos = glm::vec3(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                            b.prevSyncedPos = b.pos;
                            b.rot = SafeQuatNormalize(glm::quat(jr.GetW(), jr.GetX(), jr.GetY(), jr.GetZ()));
                            b.vel = glm::vec3(jv.GetX(), jv.GetY(), jv.GetZ());
                            b.omega = glm::vec3(jw.GetX(), jw.GetY(), jw.GetZ());
                            b.sleeping = !jb->IsActive();
                        }
                    }
                    if (bi.IsAdded(rb->bodyID))
                    {
                        bi.RemoveBody(rb->bodyID);
                    }
                }
                rb->syncedSleepingPose = b.sleeping;
                b.linearDamping = rb->linearDamping;
                b.angularDamping = rb->angularDamping;
                b.friction = std::max(0.05f, rb->friction);
                b.restitution = std::clamp(rb->restitution, 0.0f, 0.95f);
            }

            b.radius = static_cast<float>(std::max(0.02, gp.spec.outerRadiusM));
            b.restHeight = static_cast<float>(std::max(0.02, gp.spec.thicknessM > 0.02 ? gp.spec.thicknessM * 0.5 : gp.spec.outerRadiusM));
            b.mass = static_cast<float>(std::max(0.05, gp.spec.massKg));
            b.invMass = 1.0f / b.mass;
            const float I = std::max(1e-5f, 0.4f * b.mass * b.radius * b.radius);
            b.invInertia = 1.0f / I;
            b.complianceK = static_cast<float>(gp.spec.complianceK);
            b.dragCd = static_cast<float>(gp.spec.dragCoefficientCd);
            b.areaM2 = static_cast<float>(gp.spec.crossSectionalAreaM2);
            b.liftSlope = static_cast<float>(gp.spec.liftSlopeClAlpha);
            b.state = gp.state;
            b.ownerRobotSlot = gp.ownerRobotSlot;
            b.muzzleMaskTicks = gp.muzzleCollisionMaskTicks;

            gp.customSolverManaged = true;
            gp.linearVelocity = b.vel;
            gp.angularVelocity = b.omega;

            const size_t newIdx = balls_.size();
            balls_.push_back(b);
            if (e >= entityToBallIdx_.size()) entityToBallIdx_.resize(e + 1, -1);
            entityToBallIdx_[e] = static_cast<int32_t>(newIdx);
        });

        hashNext_.resize(balls_.size(), -1);
    }

    void CustomBallSolver::RestoreToJolt(Core::ECS::Core::Scene& scene, JoltContext& jolt)
    {
        if (jolt.IsInitialized())
        {
            auto& bi = jolt.GetBodyInterface();
            for (const auto& b : balls_)
            {
                if (!scene.IsEntityValid(b.entity)) continue;
                auto* rb = scene.GetComponent<Components::RigidBodyComponent>(b.entity);
                auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(b.entity);
                auto* t = scene.GetComponent<Core::ECS::Components::TransformComponent>(b.entity);
                auto* wt = scene.GetComponent<Core::ECS::Components::WorldTransformComponent>(b.entity);

                if (t) { t->position = b.pos; t->rotation = b.rot; }
                if (wt) { wt->worldPosition = b.pos; wt->worldRotation = b.rot; }

                if (gp)
                {
                    gp->customSolverManaged = false;
                    gp->customRollerPending = false;
                    gp->customAnalyticApplied = false;
                    gp->linearVelocity = b.vel;
                    gp->angularVelocity = b.omega;
                    gp->state = b.state;
                    gp->muzzleCollisionMaskTicks = b.muzzleMaskTicks;
                }
                if (rb)
                {
                    rb->syncedSleepingPose = false;
                    rb->linearVelocity = b.vel;
                    rb->angularVelocity = b.omega;
                    if (rb->isCreated && !rb->bodyID.IsInvalid())
                    {
                        const JPH::RVec3 jp(b.pos.x, b.pos.y, b.pos.z);
                        const JPH::Quat jr(b.rot.x, b.rot.y, b.rot.z, b.rot.w);
                        if (!bi.IsAdded(rb->bodyID))
                        {
                            bi.AddBody(rb->bodyID, b.sleeping ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
                        }
                        bi.SetPositionAndRotation(rb->bodyID, jp, jr, b.sleeping ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
                        bi.SetLinearAndAngularVelocity(rb->bodyID,
                            JPH::Vec3(b.vel.x, b.vel.y, b.vel.z),
                            JPH::Vec3(b.omega.x, b.omega.y, b.omega.z));
                    }
                }
            }
        }
        balls_.clear();
        entityToBallIdx_.clear();
        hashNext_.clear();
    }

    void CustomBallSolver::AddOrSyncBallEntity(Core::ECS::Core::Entity e, Core::ECS::Core::Scene& scene, JoltContext& jolt)
    {
        if (!scene.IsEntityValid(e)) return;
        auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(e);
        auto* rb = scene.GetComponent<Components::RigidBodyComponent>(e);
        auto* t = scene.GetComponent<Core::ECS::Components::TransformComponent>(e);
        if (!gp || !t) return;

        CustomBall b;
        b.entity = e;
        b.bodyID = (rb && !rb->bodyID.IsInvalid()) ? rb->bodyID : gp->bodyID;
        b.pos = t->position;
        b.prevSyncedPos = t->position;
        b.rot = SafeQuatNormalize(t->rotation);
        b.vel = rb ? rb->linearVelocity : gp->linearVelocity;
        b.omega = rb ? rb->angularVelocity : gp->angularVelocity;
        b.radius = static_cast<float>(std::max(0.02, gp->spec.outerRadiusM));
        b.restHeight = static_cast<float>(std::max(0.02, gp->spec.thicknessM > 0.02 ? gp->spec.thicknessM * 0.5 : gp->spec.outerRadiusM));
        b.mass = static_cast<float>(std::max(0.05, gp->spec.massKg));
        b.invMass = 1.0f / b.mass;
        b.invInertia = 1.0f / std::max(1e-5f, 0.4f * b.mass * b.radius * b.radius);
        b.complianceK = static_cast<float>(gp->spec.complianceK);
        b.dragCd = static_cast<float>(gp->spec.dragCoefficientCd);
        b.areaM2 = static_cast<float>(gp->spec.crossSectionalAreaM2);
        b.liftSlope = static_cast<float>(gp->spec.liftSlopeClAlpha);
        b.state = gp->state;
        b.ownerRobotSlot = gp->ownerRobotSlot;
        b.muzzleMaskTicks = gp->muzzleCollisionMaskTicks;

        if (rb)
        {
            b.linearDamping = rb->linearDamping;
            b.angularDamping = rb->angularDamping;
            b.friction = std::max(0.05f, rb->friction);
            b.restitution = std::clamp(rb->restitution, 0.0f, 0.95f);
            b.sleeping = rb->spawnAsleep && glm::length(b.vel) < 1e-5f;
            if (jolt.IsInitialized() && rb->isCreated && !rb->bodyID.IsInvalid() && jolt.GetBodyInterface().IsAdded(rb->bodyID))
            {
                jolt.GetBodyInterface().RemoveBody(rb->bodyID);
            }
            rb->syncedSleepingPose = b.sleeping;
        }
        gp->customSolverManaged = true;

        if (e < entityToBallIdx_.size() && entityToBallIdx_[e] >= 0)
        {
            balls_[static_cast<size_t>(entityToBallIdx_[e])] = b;
            return;
        }
        const size_t idx = balls_.size();
        balls_.push_back(b);
        if (e >= entityToBallIdx_.size()) entityToBallIdx_.resize(e + 1, -1);
        entityToBallIdx_[e] = static_cast<int32_t>(idx);
        hashNext_.resize(balls_.size(), -1);
    }

    void CustomBallSolver::TeleportBall(Core::ECS::Core::Entity e, const glm::vec3& posEngine, const glm::quat& rotEngine)
    {
        if (e >= entityToBallIdx_.size() || entityToBallIdx_[e] < 0) return;
        CustomBall& b = balls_[static_cast<size_t>(entityToBallIdx_[e])];
        b.pos = posEngine;
        b.prevSyncedPos = posEngine;
        b.rot = SafeQuatNormalize(rotEngine);
        b.vel = glm::vec3(0.0f);
        b.omega = glm::vec3(0.0f);
        b.state = Interaction::Components::GamePieceState::Free;
        b.ownerRobotSlot = -1;
        b.muzzleMaskTicks = 0;
        b.sleeping = false;
        b.sleepTimer = 0.0f;
        b.hasAnalyticChannelState = false;
        b.pendingForce = glm::vec3(0.0f);
        b.pendingTorque = glm::vec3(0.0f);
        b.oneWayLatchMask = 0;
        b.dirtyEcs = true;
    }

    void CustomBallSolver::PullAnalyticPostStep(Core::ECS::Core::Scene& scene)
    {
        for (CustomBall& b : balls_)
        {
            if (!b.hasAnalyticChannelState && b.state == Interaction::Components::GamePieceState::Free) continue;
            if (!scene.IsEntityValid(b.entity)) continue;
            auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(b.entity);
            if (!gp) continue;
            b.state = gp->state;
            b.ownerRobotSlot = gp->ownerRobotSlot;
            b.muzzleMaskTicks = gp->muzzleCollisionMaskTicks;
            if (gp->customAnalyticApplied)
            {
                b.vel = gp->linearVelocity;
                b.omega = gp->angularVelocity;
                b.sleeping = false;
                b.sleepTimer = 0.0f;
                gp->customAnalyticApplied = false;
                b.hasAnalyticChannelState = false;
            }
        }
    }

    bool CustomBallSolver::FindShapeClosestPoint(
        PrimKind kind,
        const glm::vec3& shapePos,
        const glm::quat& shapeRot,
        const glm::quat& invShapeRot,
        const glm::vec3& halfExtents,
        float shapeRadius,
        float shapeHalfHeight,
        uint32_t triStart,
        uint32_t triCount,
        const glm::vec3& sphereCenter,
        float sphereRadius,
        glm::vec3& outNormal,
        float& outDepth,
        glm::vec3& outContactPoint) const
    {
        if (kind == PrimKind::Sphere)
        {
            const glm::vec3 d = sphereCenter - shapePos;
            const float distSq = glm::dot(d, d);
            const float rSum = sphereRadius + shapeRadius;
            if (distSq >= rSum * rSum) return false;
            const float dist = std::sqrt(distSq);
            outNormal = (dist > 1e-6f) ? (d / dist) : glm::vec3(0.0f, 1.0f, 0.0f);
            outDepth = rSum - dist;
            outContactPoint = shapePos + outNormal * shapeRadius;
            return true;
        }

        const glm::vec3 pL = invShapeRot * (sphereCenter - shapePos);
        glm::vec3 normalL(0.0f, 1.0f, 0.0f);
        glm::vec3 contactL(0.0f);
        float depth = 0.0f;

        if (kind == PrimKind::Box)
        {
            const glm::vec3 clamped = glm::clamp(pL, -halfExtents, halfExtents);
            const glm::vec3 d = pL - clamped;
            const float distSq = glm::dot(d, d);
            if (distSq > sphereRadius * sphereRadius) return false;
            if (distSq > 1e-10f)
            {
                const float dist = std::sqrt(distSq);
                normalL = d / dist;
                depth = sphereRadius - dist;
                contactL = clamped;
            }
            else
            {
                // Center inside box: push out closest face
                const float dx = halfExtents.x - std::abs(pL.x);
                const float dy = halfExtents.y - std::abs(pL.y);
                const float dz = halfExtents.z - std::abs(pL.z);
                if (dx <= dy && dx <= dz)
                {
                    normalL = glm::vec3(pL.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
                    depth = sphereRadius + dx;
                    contactL = glm::vec3(normalL.x * halfExtents.x, pL.y, pL.z);
                }
                else if (dy <= dz)
                {
                    normalL = glm::vec3(0.0f, pL.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
                    depth = sphereRadius + dy;
                    contactL = glm::vec3(pL.x, normalL.y * halfExtents.y, pL.z);
                }
                else
                {
                    normalL = glm::vec3(0.0f, 0.0f, pL.z >= 0.0f ? 1.0f : -1.0f);
                    depth = sphereRadius + dz;
                    contactL = glm::vec3(pL.x, pL.y, normalL.z * halfExtents.z);
                }
            }
        }
        else if (kind == PrimKind::CapsuleY)
        {
            const float cy = std::clamp(pL.y, -shapeHalfHeight, shapeHalfHeight);
            const glm::vec3 segPt(0.0f, cy, 0.0f);
            const glm::vec3 d = pL - segPt;
            const float distSq = glm::dot(d, d);
            const float rSum = shapeRadius + sphereRadius;
            if (distSq >= rSum * rSum) return false;
            const float dist = std::sqrt(distSq);
            normalL = (dist > 1e-6f) ? (d / dist) : glm::vec3(0.0f, 1.0f, 0.0f);
            depth = rSum - dist;
            contactL = segPt + normalL * shapeRadius;
        }
        else if (kind == PrimKind::CylinderY)
        {
            const float radialSq = pL.x * pL.x + pL.z * pL.z;
            const float clampedY = std::clamp(pL.y, -shapeHalfHeight, shapeHalfHeight);
            const bool insideRadial = (radialSq <= shapeRadius * shapeRadius);
            const bool insideY = (std::abs(pL.y) <= shapeHalfHeight);

            if (insideRadial && insideY)
            {
                const float rad = std::sqrt(radialSq);
                const float penRad = shapeRadius - rad;
                const float penCap = shapeHalfHeight - std::abs(pL.y);
                if (penRad < penCap)
                {
                    normalL = (rad > 1e-6f) ? glm::vec3(pL.x / rad, 0.0f, pL.z / rad) : glm::vec3(1.0f, 0.0f, 0.0f);
                    depth = sphereRadius + penRad;
                    contactL = glm::vec3(normalL.x * shapeRadius, pL.y, normalL.z * shapeRadius);
                }
                else
                {
                    normalL = glm::vec3(0.0f, pL.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
                    depth = sphereRadius + penCap;
                    contactL = glm::vec3(pL.x, normalL.y * shapeHalfHeight, pL.z);
                }
            }
            else
            {
                float cx = pL.x;
                float cz = pL.z;
                if (!insideRadial)
                {
                    const float invR = shapeRadius / std::sqrt(radialSq);
                    cx *= invR;
                    cz *= invR;
                }
                contactL = glm::vec3(cx, clampedY, cz);
                const glm::vec3 d = pL - contactL;
                const float distSq = glm::dot(d, d);
                if (distSq >= sphereRadius * sphereRadius) return false;
                const float dist = std::sqrt(distSq);
                normalL = (dist > 1e-6f) ? (d / dist) : glm::vec3(0.0f, 1.0f, 0.0f);
                depth = sphereRadius - dist;
            }
        }
        else // PrimKind::Hull
        {
            if (triCount == 0) return false;
            float bestDistSq = sphereRadius * sphereRadius;
            bool hit = false;
            glm::vec3 bestPt(0.0f);
            glm::vec3 bestFaceN(0.0f, 1.0f, 0.0f);

            bool allInside = true;
            float minInsideDepth = 1e9f;
            glm::vec3 insideNormal(0.0f, 1.0f, 0.0f);
            glm::vec3 insidePt(0.0f);

            for (uint32_t i = 0; i < triCount; ++i)
            {
                const HullTri& tr = triPool_[triStart + i];
                const float signedD = glm::dot(tr.normal, pL) - tr.planeD;
                if (signedD > 0.0f)
                {
                    allInside = false;
                }
                else
                {
                    const float dIn = -signedD;
                    if (dIn < minInsideDepth)
                    {
                        minInsideDepth = dIn;
                        insideNormal = tr.normal;
                        insidePt = pL + tr.normal * dIn;
                    }
                }
                if (signedD > sphereRadius) continue;

                const glm::vec3 cp = ClosestPointOnTriangle(pL, tr.v0, tr.v1, tr.v2);
                const glm::vec3 d = pL - cp;
                const float dSq = glm::dot(d, d);
                if (dSq < bestDistSq)
                {
                    bestDistSq = dSq;
                    bestPt = cp;
                    bestFaceN = tr.normal;
                    hit = true;
                }
            }

            if (allInside)
            {
                normalL = insideNormal;
                depth = sphereRadius + minInsideDepth;
                contactL = insidePt;
            }
            else if (hit)
            {
                const float dist = std::sqrt(bestDistSq);
                normalL = (dist > 1e-6f) ? ((pL - bestPt) / dist) : bestFaceN;
                depth = sphereRadius - dist;
                contactL = bestPt;
            }
            else
            {
                return false;
            }
        }

        outNormal = shapeRot * normalL;
        outDepth = depth;
        outContactPoint = shapePos + shapeRot * contactL;
        return true;
    }

    void CustomBallSolver::ResolveSphereStaticCollision(
        CustomBall& ball,
        const glm::vec3& normal,
        float depth,
        const glm::vec3& contactPoint,
        const glm::vec3& surfVel,
        float surfFriction,
        float surfRestitution,
        glm::vec3* outImpulseOnBall)
    {
        if (depth <= 0.0f) return;

        // Position stabilization (with mild slop to avoid resting vibration)
        if (depth > kPenetrationSlop)
        {
            ball.pos += normal * ((depth - kPenetrationSlop) * kPosCorrectionPercent);
        }

        const glm::vec3 rArm = -normal * ball.radius;
        const glm::vec3 vContact = ball.vel + glm::cross(ball.omega, rArm);
        const glm::vec3 vRel = vContact - surfVel;
        const float vn = glm::dot(vRel, normal);

        glm::vec3 impulse(0.0f);
        if (vn < 0.0f)
        {
            const float e = (-vn > kRestitutionVelThresh)
                ? std::max(ball.restitution, surfRestitution)
                : 0.0f;
            const float jn = -(1.0f + e) * vn * ball.mass;
            impulse += normal * jn;

            // Tangential Coulomb friction with rotational surface coupling
            const glm::vec3 vt = vRel - normal * vn;
            const float vtLen = glm::length(vt);
            if (vtLen > 1e-5f)
            {
                const glm::vec3 tDir = vt / vtLen;
                const glm::vec3 rxT = glm::cross(rArm, tDir);
                const float denom = ball.invMass + ball.invInertia * glm::dot(rxT, rxT);
                const float mu = std::sqrt(ball.friction * surfFriction);
                float jt = -vtLen / std::max(denom, 1e-6f);
                const float maxJt = mu * jn;
                jt = std::clamp(jt, -maxJt, maxJt);
                impulse += tDir * jt;
                ball.omega += glm::cross(rArm, tDir * jt) * ball.invInertia;
            }

            ball.vel += impulse * ball.invMass;
        }
        (void)contactPoint;
        if (outImpulseOnBall)
        {
            *outImpulseOnBall = impulse;
        }
    }

    void CustomBallSolver::Step(
        double physicsDtS,
        Core::ECS::Core::Scene& scene,
        JoltContext& jolt,
        const std::array<CustomRobotSlotDesc, 6>& robots)
    {
        if (balls_.empty() || physicsDtS <= 0.0)
        {
            return;
        }

        const float dt = static_cast<float>(physicsDtS);
        const float subDt = dt / static_cast<float>(kSubSteps);

        // 1. Update RobotCaches & world poses once per 200 Hz tick
        for (uint32_t ri = 0; ri < 6; ++ri)
        {
            const auto& desc = robots[ri];
            RobotCache& rc = robotCaches_[ri];
            rc.active = desc.active;
            rc.setupMode = desc.setupCollisionMode;
            rc.reactionImpulse = glm::vec3(0.0f);
            rc.reactionTorque = glm::vec3(0.0f);
            if (!desc.active || desc.setupCollisionMode)
            {
                continue;
            }
            if (!rc.built || rc.chassisEntity != desc.chassisEntity || rc.chassisBodyID != desc.chassisBodyID)
            {
                RebuildRobotCache(desc, jolt, scene);
            }
            if (rc.parts.empty()) continue;

            rc.chassisPos = glm::vec3(0.0f);
            rc.chassisInvMass = 0.0f;
            if (const auto* cTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(rc.chassisEntity))
            {
                rc.chassisPos = cTc->position;
            }
            if (const auto* cRb = scene.GetComponent<Components::RigidBodyComponent>(rc.chassisEntity))
            {
                rc.chassisVel = cRb->linearVelocity;
                rc.chassisAngVel = cRb->angularVelocity;
            }
            if (!rc.chassisBodyID.IsInvalid())
            {
                JPH::BodyLockRead lock(jolt.GetPhysicsSystem().GetBodyLockInterfaceNoLock(), rc.chassisBodyID);
                if (lock.Succeeded())
                {
                    const JPH::Body& body = lock.GetBody();
                    const JPH::RVec3 jcom = body.GetCenterOfMassPosition();
                    rc.chassisPos = glm::vec3(
                        static_cast<float>(jcom.GetX()),
                        static_cast<float>(jcom.GetY()),
                        static_cast<float>(jcom.GetZ()));
                    rc.chassisInvMass = body.IsDynamic()
                        ? body.GetMotionProperties()->GetInverseMass()
                        : 0.0f;
                }
            }

            glm::vec3 totalMin(1e9f), totalMax(-1e9f);
            for (auto& part : rc.parts)
            {
                const auto* oTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(part.ownerEntity);
                if (!oTc) continue;
                const glm::quat oRot = SafeQuatNormalize(oTc->rotation);
                part.worldPos = oTc->position + oRot * part.localPos;
                part.worldRot = SafeQuatNormalize(oRot * part.localRot);
                part.invWorldRot = glm::conjugate(part.worldRot);

                if (part.ownerEntity == rc.chassisEntity)
                {
                    part.linVel = rc.chassisVel;
                    part.angVel = rc.chassisAngVel;
                    part.comPos = rc.chassisPos;
                }
                else if (part.isNetSegment)
                {
                    // Net segments are re-posed kinematically without JointKinematicsSystem velocity writes;
                    // derive exact rigid-body world velocity at the segment center from chassis motion.
                    part.linVel = rc.chassisVel + glm::cross(rc.chassisAngVel, part.worldPos - rc.chassisPos);
                    part.angVel = rc.chassisAngVel;
                    part.comPos = part.worldPos;
                }
                else if (const auto* oRb = scene.GetComponent<Components::RigidBodyComponent>(part.ownerEntity))
                {
                    // JointKinematicsSystem already writes full world velocity (parent + joint) into oRb.
                    part.linVel = oRb->linearVelocity;
                    part.angVel = oRb->angularVelocity;
                    part.comPos = oTc->position;
                }
                else
                {
                    part.linVel = rc.chassisVel;
                    part.angVel = rc.chassisAngVel;
                    part.comPos = rc.chassisPos;
                }

                if (part.kind == PrimKind::Box)
                {
                    ComputeObbAabb(part.worldPos, part.worldRot, part.halfExtents, part.aabbMin, part.aabbMax);
                }
                else if (part.kind == PrimKind::Sphere)
                {
                    part.aabbMin = part.worldPos - glm::vec3(part.radius);
                    part.aabbMax = part.worldPos + glm::vec3(part.radius);
                }
                else if (part.kind == PrimKind::CylinderY || part.kind == PrimKind::CapsuleY)
                {
                    const float hy = (part.kind == PrimKind::CapsuleY) ? (part.halfHeight + part.radius) : part.halfHeight;
                    ComputeObbAabb(part.worldPos, part.worldRot, glm::vec3(part.radius, hy, part.radius), part.aabbMin, part.aabbMax);
                }
                else
                {
                    glm::vec3 mn(1e9f), mx(-1e9f);
                    for (uint32_t ti = 0; ti < part.triCount; ++ti)
                    {
                        const auto& tr = triPool_[part.triStart + ti];
                        ExpandAabbPoint(mn, mx, part.worldPos + part.worldRot * tr.v0);
                        ExpandAabbPoint(mn, mx, part.worldPos + part.worldRot * tr.v1);
                        ExpandAabbPoint(mn, mx, part.worldPos + part.worldRot * tr.v2);
                    }
                    part.aabbMin = mn;
                    part.aabbMax = mx;
                }
                part.aabbMin -= glm::vec3(0.01f);
                part.aabbMax += glm::vec3(0.01f);
                totalMin = glm::min(totalMin, part.aabbMin);
                totalMax = glm::max(totalMax, part.aabbMax);
            }
            rc.aabbMin = totalMin - glm::vec3(0.25f);
            rc.aabbMax = totalMax + glm::vec3(0.25f);
        }

        // 2. Wake sleeping balls overlapped by moving robots & pull pending RollerContactSystem overrides
        uint32_t awakeCount = 0;
        for (CustomBall& b : balls_)
        {
            if (b.muzzleMaskTicks > 0)
            {
                --b.muzzleMaskTicks;
            }
            bool nearRobot = false;
            for (uint32_t ri = 0; ri < 6; ++ri)
            {
                const RobotCache& rc = robotCaches_[ri];
                if (!rc.active || rc.setupMode || rc.parts.empty()) continue;
                if (b.pos.x + b.radius + 0.50f >= rc.aabbMin.x && b.pos.x - b.radius - 0.50f <= rc.aabbMax.x &&
                    b.pos.y + b.radius + 0.50f >= rc.aabbMin.y && b.pos.y - b.radius - 0.50f <= rc.aabbMax.y &&
                    b.pos.z + b.radius + 0.50f >= rc.aabbMin.z && b.pos.z - b.radius - 0.50f <= rc.aabbMax.z)
                {
                    nearRobot = true;
                    if (b.sleeping &&
                        b.pos.x + b.radius >= rc.aabbMin.x && b.pos.x - b.radius <= rc.aabbMax.x &&
                        b.pos.y + b.radius >= rc.aabbMin.y && b.pos.y - b.radius <= rc.aabbMax.y &&
                        b.pos.z + b.radius >= rc.aabbMin.z && b.pos.z - b.radius <= rc.aabbMax.z)
                    {
                        b.sleeping = false;
                        b.sleepTimer = 0.0f;
                    }
                    break;
                }
            }

            if (b.sleeping && !nearRobot && b.state == Interaction::Components::GamePieceState::Free)
            {
                continue;
            }

            if (!scene.IsEntityValid(b.entity)) continue;
            auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(b.entity);
            if (!gp) continue;

            gp->muzzleCollisionMaskTicks = b.muzzleMaskTicks;
            b.state = gp->state;
            b.ownerRobotSlot = gp->ownerRobotSlot;
            b.hasAnalyticChannelState = false;
            b.pendingForce = glm::vec3(0.0f);
            b.pendingTorque = glm::vec3(0.0f);

            if (gp->customRollerPending)
            {
                gp->customRollerPending = false;
                b.sleeping = false;
                b.sleepTimer = 0.0f;
                if (gp->hasAnalyticChannelState)
                {
                    b.hasAnalyticChannelState = true;
                    b.analyticSecantVel = gp->customSecantVel;
                    b.vel = gp->customSecantVel;
                    b.omega = gp->angularVelocity;
                }
                else
                {
                    b.pendingForce = gp->customPendingForce;
                    b.pendingTorque = gp->customPendingTorque;
                }
            }
            if (!b.sleeping)
            {
                ++awakeCount;
            }
        }

        if (awakeCount == 0)
        {
            return;
        }

        // 3. Sub-stepped deterministic sphere simulation (4 x 1.25 ms)
        const int numBalls = static_cast<int>(balls_.size());
        if (static_cast<int>(hashNext_.size()) < numBalls) hashNext_.resize(numBalls, -1);

        for (int sub = 0; sub < kSubSteps; ++sub)
        {
            // 3a. Gravity, flight aerodynamics, roller forces & integration
            const float linDampFactor = std::max(0.0f, 1.0f - 0.01f * subDt);
            const float angDampFactor = std::max(0.0f, 1.0f - 0.30f * subDt);

            for (int i = 0; i < numBalls; ++i)
            {
                CustomBall& b = balls_[i];
                if (b.sleeping) continue;

                if (b.hasAnalyticChannelState)
                {
                    b.pos += b.analyticSecantVel * subDt;
                }
                else
                {
                    glm::vec3 force = b.pendingForce;
                    force.y -= b.mass * kGravity;

                    // Inline FlightAerodynamicsSystem (quadratic drag + clamped Magnus lift)
                    const float speedSq = glm::dot(b.vel, b.vel);
                    if (speedSq > 1e-4f)
                    {
                        const float speed = std::sqrt(speedSq);
                        force += (-0.5f * kAirDensity * b.dragCd * b.areaM2 * speed) * b.vel;
                        const glm::vec3 wCrossV = glm::cross(b.omega, b.vel);
                        glm::vec3 magnus = (0.5f * kAirDensity * b.liftSlope * b.areaM2 * b.radius) * wCrossV;
                        const float maxMagnus = 0.45f * b.mass * kGravity;
                        const float mLen = glm::length(magnus);
                        if (mLen > maxMagnus && mLen > 1e-6f)
                        {
                            magnus *= (maxMagnus / mLen);
                        }
                        force += magnus;
                    }

                    const glm::vec3 spinDrag = -0.005f * b.omega + b.pendingTorque;
                    b.vel = (b.vel + force * (b.invMass * subDt)) * linDampFactor;
                    b.omega = (b.omega + spinDrag * (b.invInertia * subDt)) * angDampFactor;
                    b.pos += b.vel * subDt;
                }

                // Integrate quaternion orientation
                const float wSq = glm::dot(b.omega, b.omega);
                if (wSq > 1e-8f)
                {
                    const glm::quat dq(0.0f, b.omega.x * 0.5f * subDt, b.omega.y * 0.5f * subDt, b.omega.z * 0.5f * subDt);
                    b.rot = SafeQuatNormalize(b.rot + dq * b.rot);
                }
            }

            // 3b. Rebuild uniform spatial hash (cell = 0.20 m)
            std::fill(hashHead_.begin(), hashHead_.end(), static_cast<int16_t>(-1));
            for (int i = 0; i < numBalls; ++i)
            {
                const glm::vec3& p = balls_[i].pos;
                const int cx = static_cast<int>(std::floor(p.x * (1.0f / kCellSizeM)));
                const int cy = static_cast<int>(std::floor(p.y * (1.0f / kCellSizeM)));
                const int cz = static_cast<int>(std::floor(p.z * (1.0f / kCellSizeM)));
                const uint32_t bucket = HashCell(cx, cy, cz);
                hashNext_[i] = hashHead_[bucket];
                hashHead_[bucket] = static_cast<int16_t>(i);
            }

            // 3c. Ball-to-ball collisions
            for (int i = 0; i < numBalls; ++i)
            {
                CustomBall& bi = balls_[i];
                if (bi.sleeping) continue;

                const int cx = static_cast<int>(std::floor(bi.pos.x * (1.0f / kCellSizeM)));
                const int cy = static_cast<int>(std::floor(bi.pos.y * (1.0f / kCellSizeM)));
                const int cz = static_cast<int>(std::floor(bi.pos.z * (1.0f / kCellSizeM)));

                for (int dz = -1; dz <= 1; ++dz)
                {
                    for (int dy = -1; dy <= 1; ++dy)
                    {
                        for (int dx = -1; dx <= 1; ++dx)
                        {
                            int j = hashHead_[HashCell(cx + dx, cy + dy, cz + dz)];
                            while (j >= 0)
                            {
                                if (j == i || (!balls_[j].sleeping && j < i))
                                {
                                    j = hashNext_[j];
                                    continue;
                                }
                                CustomBall& bj = balls_[j];
                                const glm::vec3 delta = bj.pos - bi.pos;
                                const float rSum = bi.radius + bj.radius;
                                const float distSq = glm::dot(delta, delta);
                                if (distSq < rSum * rSum)
                                {
                                    const float dist = std::sqrt(distSq);
                                    const glm::vec3 n = (dist > 1e-6f) ? (delta / dist) : glm::vec3(0.0f, 1.0f, 0.0f);
                                    const float pen = rSum - dist;

                                    if (bj.sleeping)
                                    {
                                        const float speedSq = glm::dot(bi.vel, bi.vel);
                                        if (pen > 0.002f || speedSq > 0.02f)
                                        {
                                            bj.sleeping = false;
                                            bj.sleepTimer = 0.0f;
                                        }
                                        else
                                        {
                                            j = hashNext_[j];
                                            continue;
                                        }
                                    }

                                    const float invMassSum = bi.invMass + bj.invMass;
                                    if (pen > kPenetrationSlop)
                                    {
                                        const float corr = (pen - kPenetrationSlop) * kPosCorrectionPercent / invMassSum;
                                        bi.pos -= n * (corr * bi.invMass);
                                        bj.pos += n * (corr * bj.invMass);
                                    }

                                    const glm::vec3 armI = n * bi.radius;
                                    const glm::vec3 armJ = -n * bj.radius;
                                    const glm::vec3 vRel = (bj.vel + glm::cross(bj.omega, armJ)) - (bi.vel + glm::cross(bi.omega, armI));
                                    const float vn = glm::dot(vRel, n);
                                    if (vn < 0.0f)
                                    {
                                        const float e = (-vn > kRestitutionVelThresh) ? std::max(bi.restitution, bj.restitution) : 0.0f;
                                        const float jn = -(1.0f + e) * vn / invMassSum;
                                        const glm::vec3 impN = n * jn;
                                        bi.vel -= impN * bi.invMass;
                                        bj.vel += impN * bj.invMass;

                                        const glm::vec3 vt = vRel - n * vn;
                                        const float vtLen = glm::length(vt);
                                        if (vtLen > 1e-5f)
                                        {
                                            const glm::vec3 tDir = vt / vtLen;
                                            const glm::vec3 rxTi = glm::cross(armI, tDir);
                                            const glm::vec3 rxTj = glm::cross(armJ, tDir);
                                            const float denom = invMassSum
                                                + bi.invInertia * glm::dot(rxTi, rxTi)
                                                + bj.invInertia * glm::dot(rxTj, rxTj);
                                            const float mu = std::sqrt(bi.friction * bj.friction);
                                            const float jt = std::clamp(-vtLen / std::max(denom, 1e-6f), -mu * jn, mu * jn);
                                            const glm::vec3 impT = tDir * jt;
                                            bi.vel -= impT * bi.invMass;
                                            bj.vel += impT * bj.invMass;
                                            bi.omega -= glm::cross(armI, impT) * bi.invInertia;
                                            bj.omega += glm::cross(armJ, impT) * bj.invInertia;
                                        }
                                    }
                                }
                                j = hashNext_[j];
                            }
                        }
                    }
                }
            }

            // 3d. Ball-to-field collisions (ground y = 0 + field colliders + one-way gates)
            for (int i = 0; i < numBalls; ++i)
            {
                CustomBall& b = balls_[i];
                if (b.sleeping) continue;

                // Floor plane y = 0
                if (b.pos.y < b.restHeight)
                {
                    const float depth = b.restHeight - b.pos.y;
                    ResolveSphereStaticCollision(
                        b, glm::vec3(0.0f, 1.0f, 0.0f), depth,
                        glm::vec3(b.pos.x, 0.0f, b.pos.z), glm::vec3(0.0f),
                        kFloorFriction, kFloorRestitution, nullptr);
                    // Slight rolling resistance torque proportional to speed on carpet
                    b.omega *= std::max(0.0f, 1.0f - 1.5f * subDt);
                }

                if (!fieldShapes_.empty())
                {
                    const int gx = static_cast<int>(std::floor(b.pos.x - kFieldGridMin));
                    const int gz = static_cast<int>(std::floor(b.pos.z - kFieldGridMin));
                    const auto testFieldList = [&](const std::vector<uint16_t>& list)
                    {
                        for (uint16_t sIdx : list)
                        {
                            const StaticShape& ss = fieldShapes_[sIdx];
                            if (b.pos.x + b.radius < ss.aabbMin.x || b.pos.x - b.radius > ss.aabbMax.x ||
                                b.pos.y + b.radius < ss.aabbMin.y || b.pos.y - b.radius > ss.aabbMax.y ||
                                b.pos.z + b.radius < ss.aabbMin.z || b.pos.z - b.radius > ss.aabbMax.z)
                            {
                                continue;
                            }

                            if (ss.oneWay && ss.oneWayGateIndex >= 0)
                            {
                                const uint64_t bit = 1ULL << static_cast<uint32_t>(ss.oneWayGateIndex);
                                const bool latched = (b.oneWayLatchMask & bit) != 0ULL;
                                if (latched)
                                {
                                    const float signedDist = std::abs(glm::dot(b.pos - ss.oneWayCenter, ss.oneWayDir));
                                    if (signedDist > 0.30f)
                                    {
                                        b.oneWayLatchMask &= ~bit;
                                    }
                                    continue;
                                }
                                if (glm::dot(b.vel, ss.oneWayDir) > 0.0f)
                                {
                                    // Check actual overlap before latching pass-through
                                    glm::vec3 n, cp; float depth = 0.0f;
                                    if (FindShapeClosestPoint(ss.kind, ss.pos, ss.rot, ss.invRot,
                                        ss.halfExtents, ss.radius, ss.halfHeight, ss.triStart, ss.triCount,
                                        b.pos, b.radius, n, depth, cp))
                                    {
                                        b.oneWayLatchMask |= bit;
                                    }
                                    continue;
                                }
                            }

                            glm::vec3 n, cp;
                            float depth = 0.0f;
                            if (FindShapeClosestPoint(ss.kind, ss.pos, ss.rot, ss.invRot,
                                ss.halfExtents, ss.radius, ss.halfHeight, ss.triStart, ss.triCount,
                                b.pos, b.radius, n, depth, cp))
                            {
                                ResolveSphereStaticCollision(b, n, depth, cp, glm::vec3(0.0f),
                                    ss.friction, ss.restitution, nullptr);
                            }
                        }
                    };

                    if (gx >= 0 && gx < kFieldGridN && gz >= 0 && gz < kFieldGridN)
                    {
                        testFieldList(fieldCells_[static_cast<size_t>(gz) * kFieldGridN + gx]);
                    }
                    else if (!fieldOversizeIndices_.empty())
                    {
                        testFieldList(fieldOversizeIndices_);
                    }
                }

                // 3e. Ball-to-robot exterior & interior collisions
                for (uint32_t ri = 0; ri < 6; ++ri)
                {
                    RobotCache& rc = robotCaches_[ri];
                    if (!rc.active || rc.setupMode || rc.parts.empty()) continue;
                    if (b.muzzleMaskTicks > 0 && b.ownerRobotSlot == static_cast<int32_t>(ri)) continue;

                    if (b.pos.x + b.radius < rc.aabbMin.x || b.pos.x - b.radius > rc.aabbMax.x ||
                        b.pos.y + b.radius < rc.aabbMin.y || b.pos.y - b.radius > rc.aabbMax.y ||
                        b.pos.z + b.radius < rc.aabbMin.z || b.pos.z - b.radius > rc.aabbMax.z)
                    {
                        continue;
                    }

                    for (const RobotShapePart& part : rc.parts)
                    {
                        if (b.pos.x + b.radius < part.aabbMin.x || b.pos.x - b.radius > part.aabbMax.x ||
                            b.pos.y + b.radius < part.aabbMin.y || b.pos.y - b.radius > part.aabbMax.y ||
                            b.pos.z + b.radius < part.aabbMin.z || b.pos.z - b.radius > part.aabbMax.z)
                        {
                            continue;
                        }

                        glm::vec3 n, cp;
                        float depth = 0.0f;
                        if (FindShapeClosestPoint(part.kind, part.worldPos, part.worldRot, part.invWorldRot,
                            part.halfExtents, part.radius, part.halfHeight, part.triStart, part.triCount,
                            b.pos, b.radius, n, depth, cp))
                        {
                            const glm::vec3 surfVel = part.linVel + glm::cross(part.angVel, cp - part.comPos);
                            const glm::vec3 rArm = -n * b.radius;
                            const glm::vec3 vContact = b.vel + glm::cross(b.omega, rArm);
                            const glm::vec3 vRel = vContact - surfVel;
                            const float relSpeedSq = glm::dot(vRel, vRel);

                            // Mirror JoltContext::HandleCompliantOrSupport: floor-backed balls hitting
                            // non-net robot geometry below 5 m/s use soft Hunt-Crossley compliance so
                            // intake rollers/lips can pinch and vault the ball rather than snapping rigidly.
                            const bool hasFloorSupport = (b.pos.y <= b.restHeight + 0.02f);
                            const bool compliantPinch =
                                hasFloorSupport && !part.isNetSegment && b.complianceK > 0.0f &&
                                depth > 0.0f && depth <= 0.065f && relSpeedSq <= 25.0f;

                            glm::vec3 imp(0.0f);
                            if (compliantPinch)
                            {
                                const float vn = glm::dot(vRel, n);
                                const float sqrtDelta = std::sqrt(depth);
                                const float fSpring = b.complianceK * depth * sqrtDelta;
                                const float kLin = 1.5f * b.complianceK * sqrtDelta;
                                const float eComp = std::min(b.restitution, 0.25f);
                                const float alpha = 1.5f * (1.0f - std::clamp(eComp, 0.0f, 0.99f)) /
                                                    std::max(std::abs(vn), 0.50f);
                                const float cTotal = kLin * subDt + fSpring * alpha;
                                const float freeBallLenSq = (hasFloorSupport && n.y < 0.0f)
                                    ? std::max(0.0f, 1.0f - n.y * n.y)
                                    : 1.0f;
                                const float effInvMassN = std::max(b.invMass * freeBallLenSq + rc.chassisInvMass, 1e-6f);
                                const float denomN = 1.0f + cTotal * subDt * effInvMassN;
                                const float fN = std::max(0.0f, (fSpring - cTotal * vn) / denomN);
                                const float jn = fN * subDt;
                                if (jn > 0.0f)
                                {
                                    imp += n * jn;
                                    const glm::vec3 vt = vRel - n * vn;
                                    const float vtLen = glm::length(vt);
                                    if (vtLen > 1e-5f)
                                    {
                                        const glm::vec3 tDir = vt / vtLen;
                                        const glm::vec3 rxT = glm::cross(rArm, tDir);
                                        const float denomT = b.invMass + b.invInertia * glm::dot(rxT, rxT);
                                        const float mu = std::sqrt(b.friction * 0.55f);
                                        float jt = -vtLen / std::max(denomT, 1e-6f);
                                        const float maxJt = mu * jn;
                                        jt = std::clamp(jt, -maxJt, maxJt);
                                        imp += tDir * jt;
                                        b.omega += glm::cross(rArm, tDir * jt) * b.invInertia;
                                    }
                                    b.vel += imp * b.invMass;
                                    if (hasFloorSupport && b.vel.y < 0.0f)
                                    {
                                        b.vel.y = 0.0f;
                                    }
                                }
                            }
                            else
                            {
                                ResolveSphereStaticCollision(b, n, depth, cp, surfVel, 0.55f, 0.25f, &imp);
                            }

                            if (glm::dot(imp, imp) > 1e-12f)
                            {
                                rc.reactionImpulse -= imp;
                                rc.reactionTorque -= glm::cross(cp - rc.chassisPos, imp);
                            }
                        }
                    }
                }
            }
        }

        // 4. End-of-tick sleep transition + push awake poses back into ECS
        for (CustomBall& b : balls_)
        {
            if (b.sleeping) continue;

            if (!b.hasAnalyticChannelState &&
                b.state == Interaction::Components::GamePieceState::Free &&
                b.muzzleMaskTicks == 0)
            {
                const float vSq = glm::dot(b.vel, b.vel);
                const float wSq = glm::dot(b.omega, b.omega);
                if (vSq < 0.045f * 0.045f && wSq < 0.35f * 0.35f && b.pos.y <= b.restHeight + 0.02f)
                {
                    b.sleepTimer += dt;
                    if (b.sleepTimer >= 0.35f)
                    {
                        b.sleeping = true;
                        b.vel = glm::vec3(0.0f);
                        b.omega = glm::vec3(0.0f);
                    }
                }
                else
                {
                    b.sleepTimer = 0.0f;
                }
            }
            else
            {
                b.sleepTimer = 0.0f;
            }

            if (!scene.IsEntityValid(b.entity)) continue;
            if (auto* t = scene.GetComponent<Core::ECS::Components::TransformComponent>(b.entity))
            {
                t->position = b.pos;
                t->rotation = b.rot;
            }
            if (auto* wt = scene.GetComponent<Core::ECS::Components::WorldTransformComponent>(b.entity))
            {
                wt->worldPosition = b.pos;
                wt->worldRotation = b.rot;
            }
            if (auto* rb = scene.GetComponent<Components::RigidBodyComponent>(b.entity))
            {
                rb->linearVelocity = b.vel;
                rb->angularVelocity = b.omega;
                rb->syncedSleepingPose = b.sleeping;
            }
            if (auto* gp = scene.GetComponent<Interaction::Components::GamePieceComponent>(b.entity))
            {
                gp->linearVelocity = b.vel;
                gp->angularVelocity = b.omega;
            }
        }

        // 5. Apply accumulated two-way ball reaction impulses onto dynamic Jolt robot chassis bodies
        if (jolt.IsInitialized())
        {
            auto& bi = jolt.GetBodyInterface();
            for (uint32_t ri = 0; ri < 6; ++ri)
            {
                const RobotCache& rc = robotCaches_[ri];
                if (!rc.active || rc.setupMode || rc.chassisBodyID.IsInvalid()) continue;
                if (glm::dot(rc.reactionImpulse, rc.reactionImpulse) > 1e-10f)
                {
                    bi.AddImpulse(rc.chassisBodyID,
                        JPH::Vec3(rc.reactionImpulse.x, rc.reactionImpulse.y, rc.reactionImpulse.z));
                }
                if (glm::dot(rc.reactionTorque, rc.reactionTorque) > 1e-10f)
                {
                    bi.AddAngularImpulse(rc.chassisBodyID,
                        JPH::Vec3(rc.reactionTorque.x, rc.reactionTorque.y, rc.reactionTorque.z));
                }
            }
        }
    }

    bool CustomBallSolver::RaycastAny(const glm::vec3& origin, const glm::vec3& unitDir, float maxDistM) const
    {
        for (const CustomBall& b : balls_)
        {
            const glm::vec3 oc = origin - b.pos;
            const float proj = glm::dot(oc, unitDir);
            const float c = glm::dot(oc, oc) - b.radius * b.radius;
            if (c > 0.0f && proj > 0.0f) continue;
            const float disc = proj * proj - c;
            if (disc < 0.0f) continue;
            float t = -proj - std::sqrt(disc);
            if (t < 0.0f) t = 0.0f;
            if (t <= maxDistM) return true;
        }
        return false;
    }

    uint32_t CustomBallSolver::ActiveBallCount() const
    {
        uint32_t count = 0;
        for (const auto& b : balls_)
        {
            if (!b.sleeping) ++count;
        }
        return count;
    }
}
