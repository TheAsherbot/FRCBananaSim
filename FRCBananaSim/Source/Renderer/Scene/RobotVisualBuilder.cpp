/**
 * @file RobotVisualBuilder.cpp
 * @brief Shared ECS visual builder for AssembledRobot entities.
 */

#include "Renderer/Scene/RobotVisualBuilder.h"

#include <algorithm>
#include <cmath>
#include <system_error>
#include <unordered_map>

#include "Core/ECS/Components/HierarchyComponent.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Renderer/Components/MeshComponent.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Components/SwerveModuleComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/RobotAssembler.h"

namespace FRCBananaSim::Renderer
{
    using Core::ECS::Components::HierarchyComponent;
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Core::ECS::Core::Entity;
    using Core::ECS::Core::Scene;
    using Core::ECS::Core::invalidEntity;
    using Robot::Mechanisms::Components::RollerComponent;
    using Physics::Components::ColliderComponent;
    namespace ColliderRoleFlags = Physics::Components::ColliderRoleFlags;
    using Physics::Components::ColliderShape;
    using Components::MeshComponent;
    using Components::PrimitiveShape;
    using Robot::Drivetrain::Components::SwerveChassisComponent;
    using Robot::Drivetrain::Components::SwerveModuleComponent;

    void ApplyRobotVisualVisibility(
        Scene& scene,
        const RobotVisualSets& sets,
        bool hideSolidMeshes,
        bool renderRobotGlbMeshes,
        bool renderBumpersOnGlb)
    {
        auto setAlpha = [&](const std::vector<Entity>& list, float alpha)
        {
            for (Entity vis : list)
            {
                if (auto* m = scene.GetComponent<MeshComponent>(vis))
                {
                    m->alpha = alpha;
                }
            }
        };

        if (hideSolidMeshes)
        {
            setAlpha(sets.allEntities, 0.0f);
            return;
        }
        setAlpha(sets.glbEntities, renderRobotGlbMeshes ? 1.0f : 0.0f);
        setAlpha(sets.bumperPrimitiveEntities, (!renderRobotGlbMeshes || renderBumpersOnGlb) ? 1.0f : 0.0f);
        setAlpha(sets.coveredPrimitiveEntities, renderRobotGlbMeshes ? 0.0f : 1.0f);
        setAlpha(sets.uncoveredPrimitiveEntities, 1.0f);
    }

    void BuildAutoVisualsForRobot(
        Scene& scene,
        const Robot::AssembledRobot& robot,
        const std::filesystem::path& robotDir,
        bool hideSolidMeshes,
        bool renderRobotGlbMeshes,
        bool renderBumpersOnGlb,
        RobotVisualSets& outVisuals,
        std::vector<RollerVisualBinding>& outRollerVisuals,
        bool buildNetStrandEntities)
    {
        outVisuals = RobotVisualSets{};
        outRollerVisuals.clear();

        auto ensureParentHierarchy = [&](Entity parent)
        {
            if (!scene.GetComponent<HierarchyComponent>(parent))
            {
                scene.AddComponent(parent, HierarchyComponent{});
            }
        };

        auto attachChildVisual = [&](Entity parentLink,
            PrimitiveShape shape,
            const glm::vec3& localPos,
            const glm::quat& localRot,
            const glm::vec3& scale,
            const glm::vec3& color,
            const std::string& glbPath = std::string(),
            const std::string& scopeKey = std::string()) -> Entity
        {
            if (parentLink == invalidEntity) return invalidEntity;
            ensureParentHierarchy(parentLink);

            Entity vis = scene.CreateEntity();

            TransformComponent tc;
            tc.position = localPos;
            tc.rotation = localRot;
            tc.scale = scale;
            scene.AddComponent(vis, tc);

            WorldTransformComponent wt;
            if (auto* pWt = scene.GetComponent<WorldTransformComponent>(parentLink))
            {
                wt.worldPosition = pWt->worldPosition + pWt->worldRotation * localPos;
                wt.worldRotation = pWt->worldRotation * localRot;
            }
            else if (auto* pT = scene.GetComponent<TransformComponent>(parentLink))
            {
                wt.worldPosition = pT->position + pT->rotation * localPos;
                wt.worldRotation = pT->rotation * localRot;
            }
            wt.worldScale = scale;
            scene.AddComponent(vis, wt);

            HierarchyComponent childHc;
            childHc.parent = parentLink;
            scene.AddComponent(vis, childHc);

            if (auto* parentHc = scene.GetComponent<HierarchyComponent>(parentLink))
            {
                parentHc->children.push_back(vis);
            }

            MeshComponent mesh;
            mesh.shape = shape;
            mesh.color = color;
            mesh.alpha = 1.0f;
            mesh.glbAssetPath = glbPath;
            mesh.assetScopeKey = scopeKey;
            scene.AddComponent(vis, mesh);

            outVisuals.allEntities.push_back(vis);
            return vis;
        };

        // 0. Attach CAD GLB link visual meshes when present
        std::unordered_map<Entity, bool> linkHasGlb;
        if (!robotDir.empty())
        {
            for (const auto& [linkName, linkEntity] : robot.linkEntities)
            {
                auto vit = robot.linkVisualMeshes.find(linkName);
                if (vit == robot.linkVisualMeshes.end() || vit->second.empty()) continue;
                std::error_code ec;
                const std::filesystem::path meshPath = robotDir / std::filesystem::path(vit->second);
                if (!std::filesystem::exists(meshPath, ec)) continue;

                Entity vis = attachChildVisual(
                    linkEntity,
                    PrimitiveShape::GlbMesh,
                    glm::vec3(0.0f),
                    glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                    glm::vec3(1.0f),
                    glm::vec3(1.0f),
                    meshPath.string(),
                    "robot:" + linkName);
                if (vis != invalidEntity)
                {
                    outVisuals.glbEntities.push_back(vis);
                    linkHasGlb[linkEntity] = true;
                }
            }
        }

        auto colorForCollider = [](uint32_t roleFlags, const std::string& mat, ColliderShape shape) -> glm::vec3
        {
            if ((roleFlags & ColliderRoleFlags::Bumper) != 0u || mat.find("bumper") != std::string::npos)
                return glm::vec3(0.84f, 0.14f, 0.16f);

            if ((roleFlags & ColliderRoleFlags::IgnoreBall) != 0u)
                return glm::vec3(0.22f, 0.24f, 0.28f);
            if ((roleFlags & ColliderRoleFlags::BallGuide) != 0u || shape == ColliderShape::ArcRamp || mat.find("polycarbonate") != std::string::npos)
                return glm::vec3(0.18f, 0.65f, 0.88f);
            if (mat.find("aluminum") != std::string::npos)
                return glm::vec3(0.74f, 0.77f, 0.82f);
            if (mat.find("steel") != std::string::npos)
                return glm::vec3(0.42f, 0.45f, 0.50f);
            return glm::vec3(0.58f, 0.62f, 0.68f);
        };

        auto emitColliderVisual = [&](Entity linkEntity,
            ColliderShape shape,
            const glm::vec3& boxHalfExt,
            float radius,
            float halfHeight,
            const std::vector<glm::vec3>& hullPts,
            const glm::vec3& offset,
            const glm::quat& rot,
            uint32_t roleFlags,
            const std::string& mat,
            float arcRadius,
            float arcSweepDeg,
            float arcStartDeg,
            float arcWidth,
            float arcThickness,
            const glm::vec3& arcInAxis)
        {
            glm::vec3 color = colorForCollider(roleFlags, mat, shape);
            const bool isBumper = (roleFlags & ColliderRoleFlags::Bumper) != 0u || mat.find("bumper") != std::string::npos;
            auto recordPrim = [&](Entity vis)
            {
                if (vis == invalidEntity) return;
                if (isBumper) outVisuals.bumperPrimitiveEntities.push_back(vis);
                else if (linkHasGlb[linkEntity]) outVisuals.coveredPrimitiveEntities.push_back(vis);
                else outVisuals.uncoveredPrimitiveEntities.push_back(vis);
            };

            if (shape == ColliderShape::Box)
            {
                if (glm::length(boxHalfExt) > 1e-4f)
                {
                    recordPrim(attachChildVisual(linkEntity, PrimitiveShape::Cube,
                        offset, rot, boxHalfExt * 2.0f, color));
                }
            }
            else if (shape == ColliderShape::Sphere)
            {
                if (radius > 1e-4f)
                {
                    recordPrim(attachChildVisual(linkEntity, PrimitiveShape::Sphere,
                        offset, rot, glm::vec3(radius * 2.0f), color));
                }
            }
            else if (shape == ColliderShape::Cylinder || shape == ColliderShape::Capsule)
            {
                if (radius > 1e-4f && halfHeight > 1e-4f)
                {
                    recordPrim(attachChildVisual(linkEntity, PrimitiveShape::Cylinder,
                        offset, rot, glm::vec3(radius * 2.0f, halfHeight * 2.0f, radius * 2.0f), color));
                }
            }
            else if (shape == ColliderShape::ConvexHull)
            {
                if (!hullPts.empty())
                {
                    glm::vec3 minP = hullPts[0];
                    glm::vec3 maxP = hullPts[0];
                    for (const auto& pt : hullPts)
                    {
                        minP = glm::min(minP, pt);
                        maxP = glm::max(maxP, pt);
                    }
                    glm::vec3 centerLocal = 0.5f * (minP + maxP);
                    glm::vec3 sizeLocal = glm::max(maxP - minP, glm::vec3(0.01f));
                    recordPrim(attachChildVisual(linkEntity, PrimitiveShape::Cube,
                        offset + rot * centerLocal, rot, sizeLocal, color));
                }
            }
            else if (shape == ColliderShape::ArcRamp)
            {
                if (arcRadius > 1e-4f && arcSweepDeg > 1e-4f && arcWidth > 1e-4f)
                {
                    constexpr int N = 12;
                    float sweepRad = glm::radians(arcSweepDeg);
                    float startRad = glm::radians(arcStartDeg);
                    float stepRad = sweepRad / static_cast<float>(N);

                    glm::vec3 axis = glm::length(arcInAxis) > 1e-5f ? glm::normalize(arcInAxis) : glm::vec3(0.0f, 1.0f, 0.0f);
                    glm::vec3 ref = (std::abs(axis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
                    glm::vec3 u = glm::normalize(ref - glm::dot(ref, axis) * axis);
                    glm::vec3 v = glm::cross(axis, u);

                    float midRadius = arcRadius + arcThickness * 0.5f;
                    float chordHalf = (midRadius + arcThickness * 0.5f) * std::tan(stepRad * 0.5f) * 1.02f;

                    for (int k = 0; k < N; ++k)
                    {
                        float theta = startRad + (static_cast<float>(k) + 0.5f) * stepRad;
                        glm::vec3 r_k = std::cos(theta) * u + std::sin(theta) * v;
                        glm::vec3 t_k = -std::sin(theta) * u + std::cos(theta) * v;

                        glm::vec3 pLocal = midRadius * r_k;
                        glm::mat3 rotMat(t_k, axis, r_k);
                        glm::quat qSeg = glm::quat_cast(rotMat);

                        glm::vec3 finalPos = offset + (rot * pLocal);
                        glm::quat finalRot = rot * qSeg;

                        recordPrim(attachChildVisual(linkEntity, PrimitiveShape::Cube,
                            finalPos, finalRot, glm::vec3(chordHalf * 2.0f, arcWidth, arcThickness), color));
                    }
                }
            }
        };

        // 1. Auto-generate solid primitive visuals from every link's real ColliderComponent
        for (const auto& [linkName, linkEntity] : robot.linkEntities)
        {
            auto* col = scene.GetComponent<ColliderComponent>(linkEntity);
            if (!col) continue;

            emitColliderVisual(linkEntity, col->shape, col->boxHalfExtents, col->radius, col->halfHeight,
                col->hullPoints, col->localOffset, col->localRotation, col->GetEffectiveRoleFlags(), col->materialName,
                col->arcRadius, col->arcSweepAngleDeg, col->arcStartAngleDeg, col->arcWidth, col->arcThickness, col->arcAxis);

            for (const auto& sub : col->subColliders)
            {
                emitColliderVisual(linkEntity, sub.shape, sub.boxHalfExtents, sub.radius, sub.halfHeight,
                    sub.hullPoints, sub.localOffset, sub.localRotation, sub.GetEffectiveRoleFlags(), sub.materialName,
                    sub.arcRadius, sub.arcSweepAngleDeg, sub.arcStartAngleDeg, sub.arcWidth, sub.arcThickness, sub.arcAxis);
            }
        }

        // 2. Auto-generate cylindrical visuals for every real RollerComponent, parented to its linkEntity
        for (const auto& [rollerName, rollerEntity] : robot.rollerEntities)
        {
            auto* roller = scene.GetComponent<RollerComponent>(rollerEntity);
            if (!roller) continue;

            Entity parentLink = roller->linkEntity != invalidEntity
                ? roller->linkEntity
                : (robot.chassisEntity != invalidEntity ? robot.chassisEntity : robot.rootLinkEntity);

            glm::vec3 localAxis = glm::length(roller->axisLocal) > 1e-4f
                ? glm::normalize(roller->axisLocal)
                : glm::vec3(1.0f, 0.0f, 0.0f);

            glm::vec3 uY(0.0f, 1.0f, 0.0f);
            float dot = glm::dot(uY, localAxis);
            glm::quat qAlign(1.0f, 0.0f, 0.0f, 0.0f);
            if (std::abs(dot - 1.0f) > 1e-4f)
            {
                if (std::abs(dot + 1.0f) < 1e-4f)
                {
                    qAlign = glm::angleAxis(glm::radians(180.0f), glm::vec3(1.0f, 0.0f, 0.0f));
                }
                else
                {
                    glm::vec3 rotAxis = glm::normalize(glm::cross(uY, localAxis));
                    float angle = std::acos(std::clamp(dot, -1.0f, 1.0f));
                    qAlign = glm::angleAxis(angle, rotAxis);
                }
            }

            float radius = static_cast<float>(roller->radiusM > 0.001 ? roller->radiusM : 0.0508);
            float length = static_cast<float>(roller->lengthM > 0.001 ? roller->lengthM : 0.300);

            glm::vec3 rollerColor = roller->rigid
                ? glm::vec3(0.92f, 0.72f, 0.15f)
                : (roller->surfaceMaterial == "silicone_green"
                    ? glm::vec3(0.12f, 0.85f, 0.28f)
                    : glm::vec3(0.25f, 0.72f, 0.85f));

            Entity vis = attachChildVisual(parentLink, PrimitiveShape::Cylinder,
                roller->centerLocalM, qAlign, glm::vec3(radius * 2.0f, length, radius * 2.0f), rollerColor);

            if (vis != invalidEntity)
            {
                if (linkHasGlb[parentLink]) outVisuals.coveredPrimitiveEntities.push_back(vis);
                else outVisuals.uncoveredPrimitiveEntities.push_back(vis);

                RollerVisualBinding rv;
                rv.visualEntity = vis;
                rv.driverEntity = roller->driverEntity;
                rv.rollerEntity = rollerEntity;
                rv.baseLocalRot = qAlign;
                rv.spinAxisLocal = localAxis;
                rv.baseLocalScale = glm::vec3(radius * 2.0f, length, radius * 2.0f);
                rv.baseRadiusM = radius;
                rv.maxDiameterExpansionM = roller->maxDiameterExpansionM;
                rv.expansionRefRpm = roller->expansionRefRpm;
                rv.speedRatio = roller->speedRatio;
                rv.inverted = roller->inverted;
                outRollerVisuals.push_back(rv);
            }
        }

        // 3. Optional net/cover segments as black strand child entities
        if (buildNetStrandEntities)
        {
            const glm::vec3 black(0.02f, 0.02f, 0.02f);
            for (const auto& net : robot.nets)
            {
                for (const auto& segment : net.segments)
                {
                    const float hx = segment.halfExtents.x;
                    const float hz = segment.halfExtents.z;
                    const int across = std::max(2, static_cast<int>(std::lround(2.0f * hx / 0.045f)) + 1);
                    for (int i = 0; i < across; ++i)
                    {
                        const float x = -hx + 2.0f * hx * static_cast<float>(i) / static_cast<float>(across - 1);
                        Entity vis = attachChildVisual(segment.entity, PrimitiveShape::Cube,
                            glm::vec3(x, 0.0f, 0.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                            glm::vec3(0.005f, 0.005f, 2.0f * hz), black);
                        if (vis != invalidEntity) outVisuals.uncoveredPrimitiveEntities.push_back(vis);
                    }
                    const int along = std::max(2, static_cast<int>(std::lround(2.0f * hz / 0.045f)) + 1);
                    for (int i = 0; i < along; ++i)
                    {
                        const float z = -hz + 2.0f * hz * static_cast<float>(i) / static_cast<float>(along - 1);
                        Entity vis = attachChildVisual(segment.entity, PrimitiveShape::Cube,
                            glm::vec3(0.0f, 0.0f, z), glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                            glm::vec3(2.0f * hx, 0.005f, 0.005f), black);
                        if (vis != invalidEntity) outVisuals.uncoveredPrimitiveEntities.push_back(vis);
                    }
                }
            }
        }

        ApplyRobotVisualVisibility(scene, outVisuals, hideSolidMeshes, renderRobotGlbMeshes, renderBumpersOnGlb);
    }

    void AttachSwerveWheelVisuals(
        Scene& scene,
        Robot::AssembledRobot& robot,
        RobotVisualSets& ioVisuals,
        bool visible)
    {
        if (robot.chassisEntity == invalidEntity) return;
        auto* chassis = scene.GetComponent<SwerveChassisComponent>(robot.chassisEntity);
        if (!chassis || !chassis->drivetrainModel) return;

        const auto& cfg = chassis->drivetrainModel->GetConfig();
        const float wheelR = static_cast<float>(cfg.tire.wheelRadius > 0.01 ? cfg.tire.wheelRadius : 0.0508);
        const float wheelW = static_cast<float>(cfg.tire.wheelWidth > 0.005 ? cfg.tire.wheelWidth : 0.0381);
        const float alpha = visible ? 1.0f : 0.0f;

        auto makeUnparentedMesh = [&](PrimitiveShape shape, const glm::vec3& scale, const glm::vec3& color) -> Entity
        {
            Entity e = scene.CreateEntity();
            TransformComponent t;
            t.scale = scale;
            scene.AddComponent(e, t);

            WorldTransformComponent wt;
            wt.worldScale = scale;
            scene.AddComponent(e, wt);

            MeshComponent m;
            m.shape = shape;
            m.color = color;
            m.alpha = alpha;
            scene.AddComponent(e, m);

            robot.ownedEntities.push_back(e);
            ioVisuals.allEntities.push_back(e);
            return e;
        };

        for (uint32_t i = 0; i < 4; ++i)
        {
            if (chassis->moduleEntities[i] != invalidEntity) continue;

            Entity modEnt = scene.CreateEntity();
            SwerveModuleComponent modComp;
            modComp.moduleIndex = i;
            const auto& placement = chassis->drivetrainModel->GetModule(i).GetPlacement();
            // SwerveDriveSystem::RenderUpdate reads (moduleLocation.x, y, moduleLocation.y) in Engine frame (+X Left, +Z Forward)
            modComp.moduleLocation = glm::vec2(placement.locationOnChassis.y, placement.locationOnChassis.x);
            modComp.wheelRadius = wheelR;
            modComp.steerEntity = makeUnparentedMesh(
                PrimitiveShape::Cube,
                glm::vec3(0.065f, 0.050f, 0.095f),
                glm::vec3(0.22f, 0.25f, 0.30f));
            modComp.wheelEntity = makeUnparentedMesh(
                PrimitiveShape::CylinderX,
                glm::vec3(wheelW, wheelR * 2.0f, wheelR * 2.0f),
                glm::vec3(0.12f, 0.13f, 0.15f));

            scene.AddComponent(modEnt, modComp);
            robot.ownedEntities.push_back(modEnt);
            chassis->moduleEntities[i] = modEnt;

            ioVisuals.coveredPrimitiveEntities.push_back(modComp.steerEntity);
            ioVisuals.coveredPrimitiveEntities.push_back(modComp.wheelEntity);
        }

        if (robot.swerveSystem)
        {
            robot.swerveSystem->RenderUpdate();
        }
    }
}
