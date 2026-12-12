/**
 * @file Main.cpp
 * @brief Interactive 3D HALSim-driven full-robot test station.
 *
 * The robot is selected with --robot/--manifest, $BANANASIM_ROBOT,
 * banana_sim.cfg, or single-robot discovery under Resources/Robots/
 * (see Playground/RobotSession.h); no robot identity is hardcoded.
 *
 * All robot controls (drivetrain, mechanisms, servos) are driven exclusively by
 * robot code through the shared-memory bridge (halsim_bananasim HALSim
 * extension) when it is connected, falling back to WPILib HALSim WebSocket
 * commands (ws://127.0.0.1:3300/wpilibws). The ImGui HUD
 * provides read-only live telemetry and basic simulation tools (floor ball spawning,
 * diagnostic CSV export, simulation speed/reset, camera, and debug draw toggles).
 * The test station starts and resets with no floor balls; spawn them explicitly.
 */

#include "Core/Engine.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Components/HierarchyComponent.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Physics/PhysicsConfig.h"
#include "Physics/JoltContext.h"
#include "Physics/FieldColliderBodies.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Sensors/Components/IMUComponent.h"
#include "Robot/Sensors/Components/EncoderComponent.h"
#include "Robot/Sensors/Components/LimitSwitchComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Components/AnalogInputComponent.h"
#include "Interaction/Components/GamePieceComponent.h"
#include "Renderer/Renderer.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Systems/RenderSystem.h"
#include "Telemetry/DrivetrainLogger.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Telemetry/TelemeteryViewer/TelemetryOverlay.h"
#include "Telemetry/TelemeteryViewer/ProfilerWindow.h"
#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/SharedMemoryBridge.h"
#include "Playground/RobotSession.h"
#include "Robot/DeviceSlotMap.h"
#include "Control/SimControlBoundary.h"
#include "Field/FieldLoader.h"
#include "Field/MatchController.h"
#include "Field/PieceManager.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"

#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

using namespace FRCBananaSim::Core::ECS::Core;
using namespace FRCBananaSim::Core::ECS::Components;
using namespace FRCBananaSim::Physics::Components;
using namespace FRCBananaSim::Renderer::Components;
using namespace FRCBananaSim::Control;
using namespace FRCBananaSim::Robot::Mechanisms::Components;
using namespace FRCBananaSim::Robot::Sensors::Components;
using namespace FRCBananaSim::Interaction::Components;

namespace
{
    struct RollerVisualBinding
    {
        Entity visualEntity{ invalidEntity };
        Entity driverEntity{ invalidEntity };
        glm::quat baseLocalRot{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 spinAxisLocal{ 1.0f, 0.0f, 0.0f };
        double speedRatio{ 1.0 };
        bool inverted{ false };
    };

    struct ShotRecord
    {
        double exitSpeedMPerS{ 0.0 };
        double exitElevDeg{ 0.0 };
        double exitAzimDeg{ 0.0 };
        glm::vec3 landPos{ 0.0f };
    };

    struct BallTracker
    {
        Entity entity{ invalidEntity };
        bool launched{ false };
        bool landed{ false };
        double exitSpeedMPerS{ 0.0 };
        glm::vec3 launchVel{ 0.0f };
        double lifeTimeS{ 0.0 };
    };

    void DrawOrientedBox(const glm::vec3& center, const glm::quat& orientation,
        const glm::vec3& halfExtents, const glm::vec3& color, bool depthTest)
    {
        glm::vec3 c[8] = {
            center + orientation * glm::vec3(-halfExtents.x, -halfExtents.y, -halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x, -halfExtents.y, -halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x,  halfExtents.y, -halfExtents.z),
            center + orientation * glm::vec3(-halfExtents.x,  halfExtents.y, -halfExtents.z),
            center + orientation * glm::vec3(-halfExtents.x, -halfExtents.y,  halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x, -halfExtents.y,  halfExtents.z),
            center + orientation * glm::vec3( halfExtents.x,  halfExtents.y,  halfExtents.z),
            center + orientation * glm::vec3(-halfExtents.x,  halfExtents.y,  halfExtents.z)
        };

        FRCBananaSim::Utils::DebugDraw::Line(c[0], c[1], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[1], c[2], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[2], c[3], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[3], c[0], color, depthTest);

        FRCBananaSim::Utils::DebugDraw::Line(c[4], c[5], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[5], c[6], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[6], c[7], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[7], c[4], color, depthTest);

        FRCBananaSim::Utils::DebugDraw::Line(c[0], c[4], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[1], c[5], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[2], c[6], color, depthTest);
        FRCBananaSim::Utils::DebugDraw::Line(c[3], c[7], color, depthTest);
    }

    void BuildAutoVisualsForRobot(
        Scene& scene,
        const FRCBananaSim::Robot::AssembledRobot& robot,
        bool hideSolidMeshes,
        std::vector<Entity>& outVisualEntities,
        std::vector<RollerVisualBinding>& outRollerVisuals)
    {
        outVisualEntities.clear();
        outRollerVisuals.clear();

        const float visAlpha = hideSolidMeshes ? 0.0f : 1.0f;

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
            const glm::vec3& color) -> Entity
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
            mesh.alpha = visAlpha;
            scene.AddComponent(vis, mesh);

            outVisualEntities.push_back(vis);
            return vis;
        };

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

            if (shape == ColliderShape::Box)
            {
                if (glm::length(boxHalfExt) > 1e-4f)
                {
                    attachChildVisual(linkEntity, PrimitiveShape::Cube,
                        offset, rot, boxHalfExt * 2.0f, color);
                }
            }
            else if (shape == ColliderShape::Sphere)
            {
                if (radius > 1e-4f)
                {
                    attachChildVisual(linkEntity, PrimitiveShape::Sphere,
                        offset, rot, glm::vec3(radius * 2.0f), color);
                }
            }
            else if (shape == ColliderShape::Cylinder || shape == ColliderShape::Capsule)
            {
                if (radius > 1e-4f && halfHeight > 1e-4f)
                {
                    attachChildVisual(linkEntity, PrimitiveShape::Cylinder,
                        offset, rot, glm::vec3(radius * 2.0f, halfHeight * 2.0f, radius * 2.0f), color);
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
                    attachChildVisual(linkEntity, PrimitiveShape::Cube,
                        offset + rot * centerLocal, rot, sizeLocal, color);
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


                        attachChildVisual(linkEntity, PrimitiveShape::Cube,
                            finalPos, finalRot, glm::vec3(chordHalf * 2.0f, arcWidth, arcThickness), color);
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
                RollerVisualBinding rv;
                rv.visualEntity = vis;
                rv.driverEntity = roller->driverEntity;
                rv.baseLocalRot = qAlign;
                rv.spinAxisLocal = localAxis;
                rv.speedRatio = roller->speedRatio;
                rv.inverted = roller->inverted;
                outRollerVisuals.push_back(rv);
            }
        }
    }

    void RenderSceneDebugDraw(
        Scene& scene,
        bool showColliders,
        bool showWheelContacts,
        bool showBeamBreakLasers,
        bool showTrajectoryTrails,
        bool alwaysOnTop,
        const FRCBananaSim::Robot::AssembledRobot& robot,
        const std::unordered_map<Entity, std::vector<glm::vec3>>& trajectoryHistory)
    {
        bool depthTest = !alwaysOnTop;

        if (showColliders)
        {
            auto entities = scene.Query<ColliderComponent, TransformComponent>();
            for (Entity e : entities)
            {
                auto* col = scene.GetComponent<ColliderComponent>(e);
                auto* t = scene.GetComponent<TransformComponent>(e);
                if (!col || !t) continue;

                glm::vec3 center = t->position + (t->rotation * col->localOffset);
                glm::quat rot = t->rotation * col->localRotation;

                glm::vec3 color(0.2f, 0.9f, 0.3f);
                if (e == robot.chassisEntity)
                {
                    color = glm::vec3(0.2f, 0.5f, 1.0f);
                }

                switch (col->shape)
                {
                case ColliderShape::Box:
                    DrawOrientedBox(center, rot, col->boxHalfExtents, color, depthTest);
                    break;
                case ColliderShape::Sphere:
                    FRCBananaSim::Utils::DebugDraw::Sphere(center, col->radius, color, 16, depthTest);
                    break;
                case ColliderShape::Cylinder:
                case ColliderShape::Capsule:
                    FRCBananaSim::Utils::DebugDraw::Cylinder(center, rot, col->radius, col->halfHeight, color, 16, depthTest);
                    break;
                default:
                    break;
                }
            }
        }

        if (showBeamBreakLasers)
        {
            auto bbEntities = scene.Query<BeamBreakComponent>();
            for (Entity e : bbEntities)
            {
                auto* bb = scene.GetComponent<BeamBreakComponent>(e);
                if (!bb) continue;

                glm::vec3 linkPos(0.0f);
                glm::quat linkRot(1.0f, 0.0f, 0.0f, 0.0f);
                if (bb->parentLink != invalidEntity)
                {
                    auto* wt = scene.GetComponent<WorldTransformComponent>(bb->parentLink);
                    auto* t = scene.GetComponent<TransformComponent>(bb->parentLink);
                    if (wt)
                    {
                        linkPos = wt->worldPosition;
                        linkRot = wt->worldRotation;
                    }
                    else if (t)
                    {
                        linkPos = t->position;
                        linkRot = t->rotation;
                    }
                }

                glm::vec3 p0 = linkPos + (linkRot * bb->emitterLocalPosM);
                glm::vec3 p1 = linkPos + (linkRot * bb->receiverLocalPosM);
                if (glm::distance(p0, p1) < 1e-4f) continue;

                bool isTripped = bb->isBroken || bb->dioState;
                glm::vec3 laserColor = isTripped
                    ? glm::vec3(1.0f, 0.15f, 0.15f)
                    : glm::vec3(0.1f, 0.95f, 0.3f);

                FRCBananaSim::Utils::DebugDraw::Line(p0, p1, laserColor, false);
                FRCBananaSim::Utils::DebugDraw::Sphere(p0, 0.015f, laserColor, 8, false);
                FRCBananaSim::Utils::DebugDraw::Sphere(p1, 0.015f, laserColor, 8, false);
            }
        }

        if (showTrajectoryTrails)
        {
            for (const auto& [pe, trail] : trajectoryHistory)
            {
                if (trail.size() < 2) continue;
                glm::vec3 trailColor(1.0f, 0.55f, 0.1f);
                for (size_t i = 0; i + 1 < trail.size(); ++i)
                {
                    FRCBananaSim::Utils::DebugDraw::Line(trail[i], trail[i + 1], trailColor, depthTest);
                }
            }
        }

        if (showWheelContacts && robot.swerveSystem)
        {
            auto* model = robot.swerveSystem->GetModel();
            auto* chassisT = scene.GetComponent<TransformComponent>(robot.chassisEntity);
            if (model && chassisT)
            {
                const auto& cfg = model->GetConfig();
                const float wheelR = static_cast<float>(cfg.tire.wheelRadius);
                const float wheelW = static_cast<float>(cfg.tire.wheelWidth);
                // chassisT is the base_link origin (at ground level; module
                // pos_m Y = 0), not the plant CG. The plant hub offset
                // (-centerOfMassHeight + wheelRadius) is relative to the
                // CG, which sits centerOfMassOffset.z above the origin, so
                // relative to the origin the hub is at wheelRadius. Using
                // the CG-relative offset here drew the wheels one CG
                // height below the carpet once CompositeMassSystem set
                // centerOfMassHeight to the composite CG height.
                const float hubLocalY = static_cast<float>(
                    cfg.chassis.centerOfMassOffset.z -
                    cfg.chassis.centerOfMassHeight + cfg.tire.wheelRadius);

                for (uint32_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
                {
                    const auto& modState = model->GetModule(i).GetState();
                    const auto& modPlacement = model->GetModule(i).GetPlacement();

                    // NWU (+X Forward, +Y Left) -> Engine (+X Left, +Y Up, +Z Forward)
                    glm::vec3 modHubEng(modPlacement.locationOnChassis.y, hubLocalY, modPlacement.locationOnChassis.x);
                    glm::vec3 worldHubPos = chassisT->position + (chassisT->rotation * modHubEng);
                    glm::vec3 worldContactPos = worldHubPos + (chassisT->rotation * glm::vec3(0.0f, -wheelR, 0.0f));

                    // Draw oriented swerve wheel wireframe cylinder
                    // NWU steer CCW+ is rotation about engine -Y.
                    glm::quat steerLocal = glm::angleAxis(static_cast<float>(-modState.steerAngle), glm::vec3(0.0f, 1.0f, 0.0f));
                    glm::quat wheelAlign = glm::angleAxis(glm::radians(90.0f), glm::vec3(0.0f, 0.0f, 1.0f));
                    glm::quat worldWheelRot = chassisT->rotation * steerLocal * wheelAlign;
                    FRCBananaSim::Utils::DebugDraw::Cylinder(
                        worldHubPos, worldWheelRot, wheelR, wheelW * 0.5f,
                        glm::vec3(0.95f, 0.85f, 0.25f), 14, depthTest);

                    double normalF = modState.contactState.normalForce;
                    if (normalF > 0.0)
                    {
                        float spikeH = static_cast<float>(std::min(0.25, normalF / 600.0));
                        glm::vec3 spikeColor = (modState.contactState.saturationRatio > 1.0)
                            ? glm::vec3(1.0f, 0.2f, 0.2f)
                            : glm::vec3(0.2f, 1.0f, 0.3f);
                        FRCBananaSim::Utils::DebugDraw::Line(
                            worldContactPos, worldContactPos + glm::vec3(0.0f, spikeH, 0.0f), spikeColor, depthTest);
                    }
                    else
                    {
                        FRCBananaSim::Utils::DebugDraw::Line(
                            worldContactPos, worldContactPos + glm::vec3(0.0f, 0.03f, 0.0f),
                            glm::vec3(0.8f, 0.2f, 0.2f), depthTest);
                    }
                }
            }
        }
    }
}

int main(int argc, char* argv[])
{
    // 0. Select the robot (CLI/config/discovery; no hardcoded identity).
    const auto robotSelection =
        FRCBananaSim::Session::ResolveRobotSelection(argc, argv);
    if (robotSelection.helpRequested)
    {
        std::cout << FRCBananaSim::Session::RobotSelectionUsage();
        return 0;
    }
    if (!robotSelection.ok)
    {
        std::cerr << robotSelection.error;
        return 2;
    }
    const std::string robotDisplayName = robotSelection.paths.displayName;

    // 1. Initialize Telemetry & Profiler Subsystems
    FRCBananaSim::Telemetry::TelemetryManager::Get().Initialize();
    FRCBananaSim::Telemetry::TelemetryManager::Get().SetMode(FRCBananaSim::Telemetry::TelemetryMode::Minimal);

    FRCBananaSim::Telemetry::TelemetryOverlay telemetryOverlay;
    FRCBananaSim::Telemetry::ProfilerWindow profilerWindow;

    // 2. Initialize Hardware Renderer (1600x900 OpenGL 3.3 Core)
    const std::string windowTitle =
        "FRC Banana Simulator — " + robotDisplayName + " HALSim Test Station";
    FRCBananaSim::Renderer::Renderer renderer(1600, 900, windowTitle.c_str());
    if (!renderer.IsValid())
    {
        SIM_LOG_FATAL("Failed to initialize OpenGL renderer window");
        return -1;
    }

    // 3. Initialize Jolt Physics Subsystem
    FRCBananaSim::Physics::JoltContext joltContext;
    if (!joltContext.Initialize())
    {
        SIM_LOG_FATAL("Failed to initialize Jolt Physics Context");
        return -1;
    }

    // 4. ECS Scene & Core Presentation Systems
    Scene scene;
    scene.SetFixedDeltaTime(FRCBananaSim::Physics::PhysicsConfig::fixedDeltaTime);
    scene.AddSystem(std::make_unique<FRCBananaSim::Core::ECS::Systems::TransformPropagationSystem>(scene));
    scene.AddSystem(std::make_unique<FRCBananaSim::Renderer::Systems::RenderSystem>(scene, renderer));

    auto assignTransforms = [&](Entity entity, const glm::vec3& pos, const glm::vec3& scale,
        const glm::quat& rot = glm::quat(1.0f, 0.0f, 0.0f, 0.0f))
    {
        TransformComponent transform;
        transform.position = pos;
        transform.scale = scale;
        transform.rotation = rot;
        scene.AddComponent(entity, transform);

        WorldTransformComponent worldTransform;
        worldTransform.worldPosition = pos;
        worldTransform.worldScale = scale;
        worldTransform.worldRotation = rot;
        scene.AddComponent(entity, worldTransform);
    };

    // 5. Flat FRC Field Carpet (28m x 18m, top surface at Y = 0.0m).
    // Shared with the Playground robot scene (same carpet friction).
    FRCBananaSim::Session::CreateFieldGround(scene,
        glm::vec3(0.0f, 0.0f, 0.0f), glm::vec2(28.0f, 18.0f),
        glm::vec3(0.18f, 0.45f, 0.22f)); // FRC Carpet Green

    // 6. Robot paths from the selection resolved above.
    const std::string manifestPath = robotSelection.paths.manifestPath;
    const std::string sidecarPath = robotSelection.paths.sidecarPath;
    const std::string materialsPath = robotSelection.paths.materialsPath;

    // 7. Assemble the selected robot + sidecar metadata
    const glm::vec3 robotSpawnPos(0.0f, 0.002f, 0.0f);
    FRCBananaSim::Robot::Schema::RobotSidecar loadedSidecar;
    FRCBananaSim::Robot::AssembledRobot robot;
    std::vector<Entity> robotVisualEntities;
    std::vector<RollerVisualBinding> rollerVisuals;

    SimInputs robotInputs{};
    SimOutputs robotOutputs{};

    // Visual debug options
    bool showColliders = false;
    bool showWheelContacts = true;
    bool showBeamBreakLasers = true;
    bool showTrajectoryTrails = true;
    bool debugDrawAlwaysOnTop = false;
    bool hideSolidMeshes = false;

    auto assembleRobot = [&]() -> bool
    {
        FRCBananaSim::Robot::Schema::RobotSchemaLoader loader;
        if (!loader.LoadRobot(manifestPath, sidecarPath, materialsPath))
        {
            SIM_LOG_FATAL("Failed to load " << robotDisplayName << " manifest/sidecar.");
            for (const auto& err : loader.GetErrors())
            {
                SIM_LOG_ERROR("  Schema error: " << err);
            }
            return false;
        }

        for (const auto& warn : loader.GetWarnings())
        {
            SIM_LOG_WARN("  Schema/Calibration warning: " << warn);
        }

        const auto* calPtr = loader.GetCalibrationOverlay().IsEmpty()
            ? nullptr
            : &loader.GetCalibrationOverlay();
        loadedSidecar = loader.GetSidecar();
        FRCBananaSim::Robot::RobotAssembler assembler(scene, &joltContext);
        robot = assembler.Assemble(
            loader.GetManifest(), loadedSidecar, loader.GetMaterials(),
            robotSpawnPos, glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
            calPtr, &loader.GetBaseSourceHashes());
        if (!robot.isSuccess)
        {
            SIM_LOG_FATAL("Failed to assemble " << robotDisplayName << ": " << robot.errorMessage);
            return false;
        }
        if (calPtr)
        {
            std::cout << "[Simulator] Applied calibrated.json overlay ("
                      << calPtr->subsystems.size() << " subsystem(s)).\n";
        }

        robotInputs = SimInputs{};
        if (robot.dispatcher) robot.dispatcher->SeedInputLimits(robotInputs);
        robotOutputs = SimOutputs{};
        if (robot.electricalSystem) robot.electricalSystem->SetOutputs(&robotOutputs);
        if (robot.sensorSystem) robot.sensorSystem->SetOutputs(&robotOutputs);

        BuildAutoVisualsForRobot(scene, robot, hideSolidMeshes, robotVisualEntities, rollerVisuals);
        return true;
    };

    if (!assembleRobot())
    {
        return -1;
    }

    std::cout << "[Simulator] " << robotDisplayName
              << " assembled successfully.\n";

    // 8. Start WPILib HALSim WebSocket Server (:3300/wpilibws) bound to sidecar dispatcher
    FRCBananaSim::Bridge::HALSimWebSocketServer wsServer;
    FRCBananaSim::Bridge::SharedMemoryBridge sharedBridge;
    if (robot.dispatcher)
    {
        wsServer.SetDispatcher(robot.dispatcher);
        sharedBridge.SetDispatcher(robot.dispatcher);
    }
    wsServer.Start();
    if (sharedBridge.Start())
    {
        std::cout << "[Simulator] Shared-memory bridge ready (halsim_bananasim extension).\n";
    }

    // 9. Camera Configuration
    auto& camera = renderer.GetCamera();
    camera.position = glm::vec3(0.0f, 2.2f, -3.4f);
    camera.pitchDegrees = -18.0f;
    camera.yawDegrees = 90.0f;
    camera.moveSpeed = 6.0f;
    camera.SetMode(FRCBananaSim::Renderer::Camera::Mode::Orbit);
    camera.orbitTarget = robotSpawnPos + glm::vec3(0.0f, 0.30f, 0.0f);
    camera.orbitDistance = 3.2f;
    glm::vec3 lastChassisPos = robotSpawnPos;
    int cameraModeIndex = 1;

    // 10. Floor 6" Ball Spawner, Ballistic Telemetry & Diagnostic Log
    std::vector<BallTracker> ballTrackers;
    std::vector<ShotRecord> shotRecords;
    std::unordered_map<Entity, std::vector<glm::vec3>> projectileTrajectoryHistory;
    int totalBallsSpawned = 0;

    // Diagnostic logging is opt-in: nothing records until the user
    // clicks Start Log in the HUD. Always-on recording cost frames as
    // samples built up.
    FRCBananaSim::Telemetry::DrivetrainLogger diagnosticLogger;
    double diagnosticLogTimeS = 0.0;
    double nextDiagnosticSampleTimeS = 0.0;
    double simTimeS = 0.0;
    std::string diagnosticLogStatus;

    auto spawnFloorBall = [&](const glm::vec3& pos) -> Entity
    {
        // Shared ball creation + physics registration (Playground robot
        // scene uses the same helper and defaults).
        Entity ball = FRCBananaSim::Session::SpawnGamePieceBall(
            scene, robot, pos, glm::vec3(0.0f));

        BallTracker tracker;
        tracker.entity = ball;
        ballTrackers.push_back(tracker);
        ++totalBallsSpawned;
        return ball;
    };

    // Spawn one field-pack piece from its resolved pack config
    // (shape/size XYZ/mass/friction/restitution/color), NWU -> engine.
    auto spawnPackPiece = [&](const FRCBananaSim::Field::FieldManifest& fm,
                              const FRCBananaSim::Field::ManagedPiece& piece)
    {
        auto e = FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
            piece.spawn, fm.fieldLengthM, fm.fieldWidthM);
        FRCBananaSim::Session::BallParams params;
        params.diameterM = static_cast<float>(piece.config.diameterM);
        params.massKg = static_cast<float>(piece.config.massKg);
        params.friction = static_cast<float>(piece.config.friction);
        params.restitution = static_cast<float>(piece.config.restitution);
        params.complianceK = piece.config.complianceK;
        params.shape = piece.config.shape;
        params.sizeM = glm::vec3(static_cast<float>(piece.config.sizeM.x),
                                 static_cast<float>(piece.config.sizeM.y),
                                 static_cast<float>(piece.config.sizeM.z));
        params.colorRgb = glm::vec3(static_cast<float>(piece.config.colorRgb.x),
                                    static_cast<float>(piece.config.colorRgb.y),
                                    static_cast<float>(piece.config.colorRgb.z));
        params.name = piece.config.name;
        params.subShapes = piece.config.subShapes;
        Entity ball = FRCBananaSim::Session::SpawnGamePieceBall(
            scene, robot,
            glm::vec3(static_cast<float>(e.x), static_cast<float>(e.y),
                      static_cast<float>(e.z)),
            glm::vec3(0.0f), params);
        BallTracker tracker;
        tracker.entity = ball;
        ballTrackers.push_back(tracker);
        ++totalBallsSpawned;
    };
    auto spawnPackPieces = [&](const FRCBananaSim::Field::FieldManifest& fm)
    {
        // PieceManager consumes spawns + intended count + config.
        FRCBananaSim::Field::PieceManager pieces(fm);
        for (const auto& piece : pieces.Pieces()) spawnPackPiece(fm, piece);
    };

    auto clearFloorBalls = [&]()
    {
        for (const auto& bt : ballTrackers)
        {
            if (bt.entity != invalidEntity && scene.IsEntityValid(bt.entity))
            {
                if (robot.physicsSystem)
                {
                    robot.physicsSystem->DestroyBody(bt.entity);
                }
                scene.DestroyEntity(bt.entity);
            }
        }
        ballTrackers.clear();
        projectileTrajectoryHistory.clear();
        shotRecords.clear();
    };

    auto resetSimulation = [&]()
    {
        clearFloorBalls();
        // Preserve recording state across reset, but start a fresh capture
        // so pre-reset timestamps cannot decimate away post-reset samples.
        if (diagnosticLogger.IsRecording())
            diagnosticLogger.StartRecording();
        else
            diagnosticLogger.Clear();
        diagnosticLogTimeS = 0.0;
        nextDiagnosticSampleTimeS = 0.0;
        simTimeS = 0.0;
        diagnosticLogStatus.clear();

        for (Entity vis : robotVisualEntities)
        {
            if (vis != invalidEntity && scene.IsEntityValid(vis))
            {
                scene.DestroyEntity(vis);
            }
        }
        robotVisualEntities.clear();
        rollerVisuals.clear();

        FRCBananaSim::Robot::RobotAssembler::TeardownRobot(robot);

        if (assembleRobot())
        {
            if (robot.dispatcher)
            {
                wsServer.SetDispatcher(robot.dispatcher);
                sharedBridge.SetDispatcher(robot.dispatcher);
            }
            lastChassisPos = robotSpawnPos;
            if (camera.GetMode() == FRCBananaSim::Renderer::Camera::Mode::Orbit)
            {
                camera.orbitTarget = robotSpawnPos + glm::vec3(0.0f, 0.30f, 0.0f);
            }
        }
    };

    // 11. Simulation Timing & HALSim Connection State
    double simSpeed = 1.0;
    double simAccumulator = 0.0;
    bool doSingleStep = false;
    uint64_t totalSimSteps = 0;
    FRCBananaSim::Session::TransportState lastTransportState{};
    FRCBananaSim::Session::TransportSession transportSession{};

    auto executeSimulationStep = [&](double dt)
    {
        SIM_PROFILE_SCOPE("SimulationStep");

        // 1. Poll the active transport (shared memory owns the session
        // when connected; the WebSocket fallback is not polled then).
        // No transport connected means disabled in Main.
        const auto transport = FRCBananaSim::Session::PollTransports(
            transportSession, sharedBridge, wsServer, robotInputs);
        lastTransportState = transport;
        // PollTransports already cleared demands when disconnected or
        // stale; Main has no manual fallback, so nothing else to do.

        // 2. DriverStation enable/e-stop gate on a working copy.
        SimInputs effectiveInputs =
            FRCBananaSim::Session::ApplyEnableGate(robotInputs);

        // 3. Closed-loop controllers, pipeline, visual/ball hook, outputs.
        FRCBananaSim::Session::StepRobotSession(robot, scene,
            effectiveInputs, robotOutputs, dt, [&]()
        {
        // 4. Sync visual roller spins from FlywheelComponent::angularPositionRad
        for (const auto& rv : rollerVisuals)
        {
            if (rv.visualEntity == invalidEntity || rv.driverEntity == invalidEntity) continue;
            auto* fw = scene.GetComponent<FlywheelComponent>(rv.driverEntity);
            auto* t = scene.GetComponent<TransformComponent>(rv.visualEntity);
            if (!fw || !t) continue;

            float spinRad = static_cast<float>(fw->angularPositionRad * rv.speedRatio * (rv.inverted ? -1.0 : 1.0));
            t->rotation = glm::angleAxis(spinRad, rv.spinAxisLocal) * rv.baseLocalRot;
        }

        // 5. Track ball flight & trajectory trails
        for (auto& bt : ballTrackers)
        {
            if (bt.entity == invalidEntity || !scene.IsEntityValid(bt.entity)) continue;
            bt.lifeTimeS += dt;

            auto* rb = scene.GetComponent<RigidBodyComponent>(bt.entity);
            if (rb && !rb->bodyID.IsInvalid() && joltContext.IsInitialized())
            {
                JPH::RVec3 jp = joltContext.GetBodyInterface().GetPosition(rb->bodyID);
                JPH::Vec3 jv = joltContext.GetBodyInterface().GetLinearVelocity(rb->bodyID);
                glm::vec3 pos(static_cast<float>(jp.GetX()), static_cast<float>(jp.GetY()), static_cast<float>(jp.GetZ()));
                glm::vec3 vel(jv.GetX(), jv.GetY(), jv.GetZ());

                if (!bt.launched && pos.y > 0.65f && glm::length(vel) > 3.0f)
                {
                    bt.launched = true;
                    bt.exitSpeedMPerS = glm::length(vel);
                    bt.launchVel = vel;
                }
                else if (bt.launched && !bt.landed && pos.y <= 0.14f && bt.lifeTimeS > 0.35)
                {
                    bt.landed = true;
                    ShotRecord rec;
                    rec.exitSpeedMPerS = bt.exitSpeedMPerS;
                    rec.exitElevDeg = glm::degrees(std::atan2(bt.launchVel.y, std::hypot(bt.launchVel.x, bt.launchVel.z)));
                    rec.exitAzimDeg = glm::degrees(std::atan2(bt.launchVel.x, bt.launchVel.z));
                    rec.landPos = pos;
                    shotRecords.push_back(rec);
                    if (shotRecords.size() > 12)
                    {
                        shotRecords.erase(shotRecords.begin());
                    }
                }
            }

            if (totalSimSteps % 2 == 0)
            {
                if (auto* tc = scene.GetComponent<TransformComponent>(bt.entity))
                {
                    if (bt.launched || glm::length(rb ? rb->linearVelocity : glm::vec3(0.0f)) > 0.25f)
                    {
                        auto& trail = projectileTrajectoryHistory[bt.entity];
                        if (trail.empty() || glm::distance(trail.back(), tc->position) > 0.02f)
                        {
                            trail.push_back(tc->position);
                            if (trail.size() > 250) trail.erase(trail.begin());
                        }
                    }
                }
            }
        }

        });

        // Opt-in diagnostic log, decimated to at most 200 Hz during the
        // constant 1 kHz plant substeps (logger enforces the same interval).
        if (diagnosticLogger.IsRecording() &&
            diagnosticLogTimeS + 1e-9 >= nextDiagnosticSampleTimeS)
        {
            nextDiagnosticSampleTimeS = diagnosticLogTimeS +
                FRCBananaSim::Telemetry::DrivetrainLogger::kMinSampleIntervalS;
            FRCBananaSim::Telemetry::DrivetrainLogSample sample;
            sample.timestamp = diagnosticLogTimeS;
            sample.batteryVoltage = robotOutputs.batteryTerminalVoltage;
            sample.totalBusCurrent = robotOutputs.totalBusCurrent;
            sample.dsEnabled = effectiveInputs.robotEnabled;
            sample.dsAutonomous = transport.autonomous;
            sample.dsTest = transport.testMode;
            sample.ballCount = static_cast<int>(ballTrackers.size());
            sample.gyroYawDeg = glm::degrees(robotOutputs.gyroYaw);
            sample.gyroPitchDeg = glm::degrees(robotOutputs.gyroPitch);
            sample.gyroRollDeg = glm::degrees(robotOutputs.gyroRoll);
            sample.gyroYawRateDegS = glm::degrees(robotOutputs.gyroYawRate);

            if (auto* chassisTransform = scene.GetComponent<TransformComponent>(robot.chassisEntity))
            {
                sample.chassisEngineXM = chassisTransform->position.x;
                sample.chassisEngineYM = chassisTransform->position.y;
                sample.chassisEngineZM = chassisTransform->position.z;
                sample.chassisElevation = chassisTransform->position.y;
            }

            auto* model = robot.swerveSystem ? robot.swerveSystem->GetModel() : nullptr;
            if (model)
            {
                const auto& motion = model->GetChassisState();
                sample.chassisSpeed = std::hypot(motion.linearVelocity.x, motion.linearVelocity.y);
                sample.chassisVelocityNwuXMps = motion.linearVelocity.x;
                sample.chassisVelocityNwuYMps = motion.linearVelocity.y;
                sample.chassisVelocityNwuZMps = motion.linearVelocity.z;
            }

            double driveDemandSum = 0.0;
            for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
            {
                const auto& steerCommand = effectiveInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                const auto& driveCommand = effectiveInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                driveDemandSum += driveCommand.demand;

                sample.steerAnglesDeg[i] = glm::degrees(robotOutputs.encoderPositions[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)]);
                sample.steerVelocitiesDegS[i] = glm::degrees(robotOutputs.encoderVelocities[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)]);
                sample.steerCommandDemands[i] = steerCommand.demand;
                sample.steerCommandModes[i] = static_cast<int>(steerCommand.mode);
                sample.driveCommandDemands[i] = driveCommand.demand;
                sample.driveCommandModes[i] = static_cast<int>(driveCommand.mode);
                sample.steerRotorPositionsRot[i] = robotOutputs.rotorPositionsRot[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                sample.steerRotorVelocitiesRps[i] = robotOutputs.rotorVelocitiesRps[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                sample.cancoderPositionsRot[i] = robotOutputs.cancoderPositionsRot[FRCBananaSim::Robot::DeviceSlotMap::CancoderSlot(i)];
                sample.cancoderVelocitiesRps[i] = robotOutputs.cancoderVelocitiesRps[FRCBananaSim::Robot::DeviceSlotMap::CancoderSlot(i)];
                sample.driveRotorPositionsRot[i] = robotOutputs.rotorPositionsRot[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                sample.driveRotorVelocitiesRps[i] = robotOutputs.rotorVelocitiesRps[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                sample.steerCurrentsA[i] = robotOutputs.motorCurrents[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)];
                sample.wheelVelocitiesRadS[i] = robotOutputs.encoderVelocities[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];
                sample.driveCurrentsA[i] = robotOutputs.motorCurrents[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)];

                if (model)
                {
                    const auto& moduleState = model->GetModule(static_cast<uint32_t>(i)).GetState();
                    sample.normalForcesN[i] = moduleState.contactState.normalForce;
                    sample.slipRatios[i] = moduleState.contactState.saturationRatio;
                }
            }
            sample.commandedVoltage = driveDemandSum / static_cast<double>(SWERVE_MODULE_COUNT);

            diagnosticLogger.RecordSample(sample);
        }
        diagnosticLogTimeS += dt;
        simTimeS += dt;

        FRCBananaSim::Session::SendTransportOutputs(
            transport, sharedBridge, wsServer, robotOutputs);

        ++totalSimSteps;
    };

    // 12. Engine Loop Configuration (200 Hz outer loop; the plant always
    // substeps at the constant 1 kHz rate in RobotSession.h, regardless of
    // which transport -- if any -- is connected).
    FRCBananaSim::Core::Engine engine(
        FRCBananaSim::Session::kOuterStepHz, 0.0);

    engine.SetFixedUpdateCallback([&](double dt)
    {
        if (simSpeed == 0.0)
        {
            if (doSingleStep)
            {
                doSingleStep = false;
                // Single-step advances one outer step at the same constant
                // plant substep rate as normal running.
                constexpr int substeps =
                    FRCBananaSim::Session::kPlantSubstepsPerOuterStep;
                for (int substep = 0; substep < substeps; ++substep)
                    executeSimulationStep(dt / substeps);
            }
        }
        else
        {
            simAccumulator += dt * simSpeed;
            int steps = 0;
            while (simAccumulator >= dt && steps < 4)
            {
                simAccumulator -= dt;
                constexpr int substeps =
                    FRCBananaSim::Session::kPlantSubstepsPerOuterStep;
                for (int substep = 0; substep < substeps; ++substep)
                    executeSimulationStep(dt / substeps);
                ++steps;
            }
        }
    });

    engine.SetUpdateCallback([&](double dt)
    {
        if (renderer.ShouldClose())
        {
            engine.RequestExit();
            return;
        }

        renderer.BeginFrame();
        cameraModeIndex = (camera.GetMode() == FRCBananaSim::Renderer::Camera::Mode::FreeFly) ? 0 : 1;

        auto& input = renderer.GetInput();

        // Non-robot simulation hotkeys (speed, single-step, reset, profiler)
        if (input.WasKeyPressed(GLFW_KEY_0)) simSpeed = 0.0;
        else if (input.WasKeyPressed(GLFW_KEY_1)) simSpeed = 0.25;
        else if (input.WasKeyPressed(GLFW_KEY_7)) simSpeed = 1.0;
        else if (input.WasKeyPressed(GLFW_KEY_8)) simSpeed = 2.0;

        if (input.WasKeyPressed(GLFW_KEY_PERIOD) && simSpeed == 0.0)
        {
            doSingleStep = true;
        }

        if (input.WasKeyPressed(GLFW_KEY_R))
        {
            resetSimulation();
        }

        if (input.WasKeyPressed(GLFW_KEY_F3))
        {
            auto mode = FRCBananaSim::Telemetry::TelemetryManager::Get().GetMode();
            auto next = (mode == FRCBananaSim::Telemetry::TelemetryMode::Off)
                ? FRCBananaSim::Telemetry::TelemetryMode::Minimal
                : ((mode == FRCBananaSim::Telemetry::TelemetryMode::Minimal)
                    ? FRCBananaSim::Telemetry::TelemetryMode::Full
                    : FRCBananaSim::Telemetry::TelemetryMode::Off);

            if (next == FRCBananaSim::Telemetry::TelemetryMode::Full) profilerWindow.Open(renderer.GetWindow());
            else if (profilerWindow.IsOpen()) profilerWindow.Close(renderer.GetWindow());

            FRCBananaSim::Telemetry::TelemetryManager::Get().SetMode(next);
        }

        // Orbit camera tracks chassis displacement while preserving user pan/orbit
        auto* chassisT = scene.GetComponent<TransformComponent>(robot.chassisEntity);
        if (chassisT)
        {
            glm::vec3 chassisDelta = chassisT->position - lastChassisPos;
            if (camera.GetMode() == FRCBananaSim::Renderer::Camera::Mode::Orbit)
            {
                camera.orbitTarget += chassisDelta;
            }
            lastChassisPos = chassisT->position;
        }
    });

    // Diagnostics snapshot is comparatively expensive to build; refresh the
    // cached copy at 4 Hz instead of every render frame.
    auto cachedWsDiag = wsServer.GetDiagnosticsSnapshot();
    auto nextWsDiagRefresh = std::chrono::steady_clock::now();

    engine.SetRenderCallback([&](double alpha)
    {
        if (renderer.ShouldClose()) return;

        // A. Sync mechanism/swerve visual transforms before propagation
        // and mesh rendering; running these after RenderUpdateSystems
        // rendered every flywheel/wheel visual one frame stale.
        if (robot.flywheelSystem) robot.flywheelSystem->RenderUpdate();
        if (robot.swerveSystem) robot.swerveSystem->RenderUpdate();

        // B. Propagate world transforms and render solid 3D meshes.
        scene.RenderUpdateSystems();

        // C. Immediate-mode debug wireframes (queued lines, flushed
        // below; after propagation so beam-break world transforms and
        // link poses are this frame's, not last frame's).
        RenderSceneDebugDraw(scene, showColliders, showWheelContacts,
            showBeamBreakLasers, showTrajectoryTrails, debugDrawAlwaysOnTop, robot,
            projectileTrajectoryHistory);

        // D. Flush Line Buffer to GPU
        renderer.FlushDebugDraw();

        // E. Telemetry Overlay
        telemetryOverlay.Render();

        // F. Read-Only Telemetry & Sim Tools HUD
        ImGui::SetNextWindowPos(ImVec2(12.0f, 12.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(560.0f, 800.0f), ImGuiCond_FirstUseEver);

        if (ImGui::Begin(("FRCBananaSim — " + robotDisplayName +
                " HALSim Test Station").c_str()))
        {
            // HALSim Bridge & DriverStation Status (Read-Only)
            if (std::chrono::steady_clock::now() >= nextWsDiagRefresh)
            {
                cachedWsDiag = wsServer.GetDiagnosticsSnapshot();
                nextWsDiagRefresh = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(250);
            }
            const auto& wsDiag = cachedWsDiag;
            const bool sharedActive =
                lastTransportState.active == FRCBananaSim::Session::ActiveTransport::SharedMemory;
            if (sharedActive)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "Shared memory: CONNECTED (active transport; WebSocket suppressed)");
                if (lastTransportState.eStopped)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.25f, 0.25f, 1.0f), "[DS: E-STOPPED]");
                }
                else if (lastTransportState.robotEnabled)
                {
                    const char* modeLabel = lastTransportState.autonomous ? "AUTO" :
                        (lastTransportState.testMode ? "TEST" : "TELEOP");
                    ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[DS: ENABLED %s]", modeLabel);
                }
                else
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[DS: DISABLED]");
                }
            }
            const bool wsRunning = wsDiag.running;
            const bool wsConnected = !sharedActive && wsDiag.connected;
            const auto& wsStats = wsDiag.stats;

            auto motorCmdUnit = [](MotorControlMode m) -> const char*
            {
                switch (m)
                {
                case MotorControlMode::TorqueCurrent: return "A";
                case MotorControlMode::DutyCycle: return "%";
                case MotorControlMode::Disabled: return "OFF";
                default: return "V";
                }
            };

            if (wsConnected)
            {
                ImGui::TextColored(ImVec4(0.15f, 0.95f, 0.35f, 1.0f),
                    "HALSim: CONNECTED (RX: %llu | TX: %llu)",
                    static_cast<unsigned long long>(wsStats.packetsReceived),
                    static_cast<unsigned long long>(wsStats.packetsSent));
                ImGui::SameLine();
                bool anyMotorDriven = false;
                for (size_t s = 0; s < MAX_MOTOR_SLOTS; ++s)
                {
                    if (robotInputs.motorCommands[s].mode != MotorControlMode::Disabled &&
                        std::abs(robotInputs.motorCommands[s].demand) > 1e-4)
                    {
                        anyMotorDriven = true;
                        break;
                    }
                }

                if (wsDiag.dsEstop)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.25f, 0.25f, 1.0f), "[DS: E-STOPPED]");
                }
                else if (wsDiag.dsEnabled)
                {
                    const char* modeLabel = wsDiag.dsAutonomous ? "AUTO" : (wsDiag.dsTest ? "TEST" : "TELEOP");
                    ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[DS: ENABLED %s]", modeLabel);
                }
                else if (anyMotorDriven || wsDiag.motorActivityDetected)
                {
                    ImGui::TextColored(ImVec4(0.2f, 0.95f, 0.4f, 1.0f), "[HALSIM: ACTIVE]");
                }
                else if (wsDiag.dsStateReceived)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[DS: DISABLED]");
                }
                else if (wsDiag.dsAttached || wsDiag.joystickActive)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[DS ATTACHED: IDLE]");
                }
                else if (wsStats.packetsReceived == 0)
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.2f, 1.0f), "[WAITING FOR DATA]");
                }
                else
                {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "[IDLE / DISABLED]");
                }
            }
            else if (!sharedActive && wsRunning)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.20f, 1.0f),
                    "HALSim WebSocket: Waiting on ws://127.0.0.1:3300/wpilibws (Robot Idle)");
            }
            else if (!sharedActive)
            {
                ImGui::TextColored(ImVec4(0.95f, 0.30f, 0.25f, 1.0f),
                    "HALSim WebSocket: Port 3300 Unavailable");
            }

            // Sim Time & Speed Bar
            ImGui::Text("Sim Time: %.2f s | Speed: %.2fx", simTimeS, simSpeed);

            if (ImGui::Button("Pause (0)")) simSpeed = 0.0; ImGui::SameLine();
            if (ImGui::Button("0.25x")) simSpeed = 0.25; ImGui::SameLine();
            if (ImGui::Button("1.0x")) simSpeed = 1.0; ImGui::SameLine();
            if (ImGui::Button("2.0x")) simSpeed = 2.0; ImGui::SameLine();
            if (ImGui::Button("Step (.)")) { if (simSpeed == 0.0) doSingleStep = true; } ImGui::SameLine();
            if (ImGui::Button("Reset (R)")) resetSimulation();

            // Floor Ball Spawner Tools
            if (ImGui::Button("Spawn Ball on Floor"))
            {
                auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity);
                glm::vec3 cPos = ct ? ct->position : glm::vec3(0.0f);
                glm::quat cRot = ct ? ct->rotation : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                glm::vec3 spawnPos = cPos + (cRot * glm::vec3(0.0f, 0.0f, 1.25f));
                spawnPos.y = 0.0762f + 0.002f;
                spawnFloorBall(spawnPos);
            }
            ImGui::SameLine();
            if (ImGui::Button("Spawn 5 Balls"))
            {
                auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity);
                glm::vec3 cPos = ct ? ct->position : glm::vec3(0.0f);
                glm::quat cRot = ct ? ct->rotation : glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
                for (int b = 0; b < 5; ++b)
                {
                    float xOff = (static_cast<float>(b) - 2.0f) * 0.25f;
                    glm::vec3 p = cPos + (cRot * glm::vec3(xOff, 0.0f, 1.40f + 0.15f * static_cast<float>(b % 2)));
                    p.y = 0.0762f + 0.002f;
                    spawnFloorBall(p);
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Clear Balls"))
            {
                clearFloorBalls();
            }
            ImGui::SameLine();
            if (ImGui::Button(diagnosticLogger.IsRecording() ? "Stop Recording" : "Start Recording"))
            {
                if (diagnosticLogger.IsRecording())
                {
                    diagnosticLogger.StopRecording();
                    diagnosticLogStatus = "Stopped with " +
                        std::to_string(diagnosticLogger.GetSampleCount()) +
                        " samples; Export Log CSV writes them";
                }
                else
                {
                    nextDiagnosticSampleTimeS = diagnosticLogTimeS;
                    diagnosticLogger.StartRecording();
                    diagnosticLogStatus = "Recording fresh capture";
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("Export Log CSV"))
            {
                constexpr const char* kDiagnosticLogPath = "banana_sim_log.csv";
                if (diagnosticLogger.GetSampleCount() == 0)
                {
                    diagnosticLogStatus = diagnosticLogger.IsRecording()
                        ? "No samples yet; let the sim run, then export"
                        : "No samples; press Start Recording, run the sim, then export";
                }
                else if (diagnosticLogger.ExportToCsv(kDiagnosticLogPath))
                {
                    diagnosticLogStatus = "Wrote " +
                        std::to_string(diagnosticLogger.GetSampleCount()) +
                        " samples to " +
                        std::filesystem::absolute(kDiagnosticLogPath).string();
                }
                else
                {
                    diagnosticLogStatus = "Failed to write banana_sim_log.csv";
                }
            }
            ImGui::Text("Diagnostic recording: %s, %zu samples%s%s",
                diagnosticLogger.IsRecording() ? "recording" : "stopped",
                diagnosticLogger.GetSampleCount(),
                diagnosticLogStatus.empty() ? "" : " | ",
                diagnosticLogStatus.c_str());

            // Battery & Servo Rail Telemetry
            double vBat = robotOutputs.batteryTerminalVoltage;
            double iBus = robotOutputs.totalBusCurrent;
            float vFraction = static_cast<float>(vBat / 13.0);
            ImVec4 vColor = (vBat > 11.0) ? ImVec4(0.2f, 0.85f, 0.25f, 1.0f) :
                ((vBat > 6.8) ? ImVec4(0.95f, 0.80f, 0.15f, 1.0f) : ImVec4(0.95f, 0.20f, 0.20f, 1.0f));

            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, vColor);
            char vBuf[96];
            std::snprintf(vBuf, sizeof(vBuf), "Battery: %.2f V | Bus: %.1f A | 6V Rail: %.2f V (%.2f A) %s",
                vBat, iBus, robotOutputs.regulatedRailVoltageV, robotOutputs.regulatedRailCurrentA,
                robotOutputs.isBrownedOut ? "[BROWNOUT]" : "");
            ImGui::ProgressBar(vFraction, ImVec2(-1.0f, 20.0f), vBuf);
            ImGui::PopStyleColor();

            ImGui::Separator();

            if (ImGui::BeginTabBar("TelemetryTabs"))
            {
                // TAB 1: SWERVE DRIVETRAIN (READ-ONLY)
                if (ImGui::BeginTabItem("Swerve Drivetrain"))
                {
                    auto* model = robot.swerveSystem ? robot.swerveSystem->GetModel() : nullptr;
                    auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity);
                    if (ct)
                    {
                        double speedMps = 0.0;
                        if (model)
                        {
                            const auto& motion = model->GetChassisState();
                            speedMps = std::hypot(motion.linearVelocity.x, motion.linearVelocity.y);
                        }
                        ImGui::Text("Chassis World Pos: (%.2f, %.2f, %.2f) m | Speed: %.2f m/s | Yaw: %.1f deg",
                            ct->position.x, ct->position.y, ct->position.z,
                            speedMps, glm::degrees(robotOutputs.gyroYaw));
                    }

                    ImGui::Spacing();
                    if (ImGui::BeginTable("SwerveTable", 8, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg))
                    {
                        ImGui::TableSetupColumn("Module");
                        ImGui::TableSetupColumn("Steer");
                        ImGui::TableSetupColumn("Cmd (S / D)");
                        ImGui::TableSetupColumn("m/s");
                        ImGui::TableSetupColumn("Drive RPM");
                        ImGui::TableSetupColumn("Current");
                        ImGui::TableSetupColumn("Normal (N)");
                        ImGui::TableSetupColumn("Traction");
                        ImGui::TableHeadersRow();

                        const char* modLabels[] = { "FL", "FR", "BL", "BR" };
                        for (size_t i = 0; i < SWERVE_MODULE_COUNT; ++i)
                        {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            ImGui::Text("%s", modLabels[i]);

                            ImGui::TableSetColumnIndex(1);
                            ImGui::Text("%.1f deg", glm::degrees(robotOutputs.encoderPositions[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)]));

                            ImGui::TableSetColumnIndex(2);
                            ImGui::Text("%.1f%s / %.1f%s",
                                robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)].demand, motorCmdUnit(robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::SteerSlot(i)].mode),
                                robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)].demand, motorCmdUnit(robotInputs.motorCommands[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)].mode));

                            double vLinear = 0.0;
                            double driveRpm = (robotOutputs.encoderVelocities[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)] * 60.0) / 6.283185307179586;
                            double normalF = 0.0;
                            double slipRatio = 0.0;
                            if (model)
                            {
                                const auto& st = model->GetModule(static_cast<uint32_t>(i)).GetState();
                                vLinear = st.linearVelocity;
                                normalF = st.contactState.normalForce;
                                slipRatio = st.contactState.saturationRatio;
                            }

                            ImGui::TableSetColumnIndex(3);
                            ImGui::Text("%.2f", vLinear);

                            ImGui::TableSetColumnIndex(4);
                            ImGui::Text("%.0f", driveRpm);

                            ImGui::TableSetColumnIndex(5);
                            ImGui::Text("%.1f A", robotOutputs.motorCurrents[FRCBananaSim::Robot::DeviceSlotMap::DriveSlot(i)]);

                            ImGui::TableSetColumnIndex(6);
                            ImGui::Text("%.1f N", normalF);

                            ImGui::TableSetColumnIndex(7);
                            if (slipRatio > 1.0)
                                ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "%.2f (SLIP)", slipRatio);
                            else
                                ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.3f, 1.0f), "%.2f (OK)", slipRatio);
                        }
                        ImGui::EndTable();
                    }

                    ImGui::EndTabItem();
                }

                // TAB 2: MECHANISMS (READ-ONLY)
                if (ImGui::BeginTabItem("Mechanisms"))
                {
                    for (const auto& mechCfg : loadedSidecar.mechanisms)
                    {
                        auto mIt = robot.mechanismEntities.find(mechCfg.name);
                        if (mIt == robot.mechanismEntities.end()) continue;
                        Entity mechEntity = mIt->second;

                        if (auto* arm = scene.GetComponent<ArmComponent>(mechEntity))
                        {
                            if (arm->actuatorType == ActuatorType::Servo)
                            {
                                ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                                    "%s [%s | PWM %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), arm->pwmChannel);
                                ImGui::Text("  Angle: %.1f deg | Vel: %.1f deg/s | Current: %.2f A",
                                    glm::degrees(arm->currentAngleRad),
                                    glm::degrees(arm->currentVelocityRadPerSec),
                                    arm->statorCurrentA);
                            }
                            else
                            {
                                ImGui::TextColored(ImVec4(0.95f, 0.78f, 0.25f, 1.0f),
                                    "%s [%s | Slot %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), arm->GetPrimaryMotorSlot());
                                ImGui::Text("  Angle: %.1f deg | Vel: %.1f deg/s | V: %.2f V | I: %.1f A",
                                    glm::degrees(arm->currentAngleRad),
                                    glm::degrees(arm->currentVelocityRadPerSec),
                                    arm->appliedVoltage,
                                    arm->statorCurrentA);
                            }
                        }
                        else if (auto* fw = scene.GetComponent<FlywheelComponent>(mechEntity))
                        {
                            ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.55f, 1.0f),
                                "%s [%s | Slot %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), fw->GetPrimaryMotorSlot());
                            ImGui::Text("  RPM: %.0f | V: %.2f V | I: %.1f A | Load: %.2f N*m",
                                fw->angularVelocityRpm,
                                fw->appliedVoltage,
                                fw->statorCurrentA,
                                fw->lastExternalLoadTorqueNm);
                        }
                        else if (auto* elev = scene.GetComponent<ElevatorComponent>(mechEntity))
                        {
                            double posM = elev->stages.empty() ? 0.0 : elev->stages[0].currentPositionM;
                            ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f),
                                "%s [%s | Slot %u]", mechCfg.name.c_str(), mechCfg.role.c_str(), elev->GetPrimaryMotorSlot());
                            ImGui::Text("  Height: %.3f m | Force: %.1f N", posM, elev->appliedLinearForceN);
                        }
                        ImGui::Separator();
                    }

                    ImGui::EndTabItem();
                }

                // TAB 3: SENSORS & BALLISTICS (READ-ONLY)
                if (ImGui::BeginTabItem("Sensors & Ballistics"))
                {
                    ImGui::TextColored(ImVec4(0.2f, 1.0f, 0.4f, 1.0f), "IMU & SIDECAR SENSORS");
                    for (const auto& [sensorName, sensorEntity] : robot.sensorEntities)
                    {
                        if (scene.GetComponent<IMUComponent>(sensorEntity))
                        {
                            ImGui::BulletText("IMU [%s]: Yaw=%.1f deg | Pitch=%.1f deg | Roll=%.1f deg | YawRate=%.1f deg/s",
                                sensorName.c_str(),
                                glm::degrees(robotOutputs.gyroYaw),
                                glm::degrees(robotOutputs.gyroPitch),
                                glm::degrees(robotOutputs.gyroRoll),
                                glm::degrees(robotOutputs.gyroYawRate));
                        }
                        else if (auto* enc = scene.GetComponent<EncoderComponent>(sensorEntity))
                        {
                            double posRot = enc->model.GetPositionRotations();
                            double velRps = enc->model.GetVelocityRps();
                            ImGui::BulletText("Encoder [%s]: %.4f rot (%.1f deg) | Vel=%.3f rps",
                                sensorName.c_str(), posRot, posRot * 360.0, velRps);
                        }
                        else if (auto* bb = scene.GetComponent<BeamBreakComponent>(sensorEntity))
                        {
                            ImGui::BulletText("BeamBreak [%s | DIO %u]: %s",
                                sensorName.c_str(), bb->dioChannel, bb->dioState ? "BROKEN" : "CLEAR");
                        }
                        else if (auto* lim = scene.GetComponent<LimitSwitchComponent>(sensorEntity))
                        {
                            ImGui::BulletText("LimitSwitch [%s | DIO %u]: %s",
                                sensorName.c_str(), lim->dioChannel, lim->isTriggered ? "TRIGGERED" : "OPEN");
                        }
                        else if (auto* ai = scene.GetComponent<AnalogInputComponent>(sensorEntity))
                        {
                            ImGui::BulletText("AnalogIn [%s | AI %u]: %.3f V",
                                sensorName.c_str(), ai->analogChannel, ai->voltage);
                        }
                    }

                    ImGui::Spacing();
                    ImGui::Separator();
                    ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), "FLOOR BALLS & SHOT TELEMETRY");
                    ImGui::Text("Active Balls: %zu (Total Spawned: %d)",
                        scene.Query<GamePieceComponent>().size(), totalBallsSpawned);

                    if (!shotRecords.empty())
                    {
                        const auto& last = shotRecords.back();
                        ImGui::Text("Last Shot: |v| = %.2f m/s | Elev = %.1f deg | Azim = %.1f deg | Land = (%.2f, %.2f) m",
                            last.exitSpeedMPerS, last.exitElevDeg, last.exitAzimDeg, last.landPos.x, last.landPos.z);
                    }
                    else
                    {
                        ImGui::TextDisabled("No launched shots recorded yet.");
                    }

                    ImGui::EndTabItem();
                }

                // TAB 4: VISUALS & CAMERA
                if (ImGui::BeginTabItem("Visuals & Camera"))
                {
                    ImGui::Checkbox("Draw Colliders (Wireframe)", &showColliders);
                    ImGui::Checkbox("Draw Swerve Wheels & Contact Spikes", &showWheelContacts);
                    ImGui::Checkbox("Draw Beam-Break Lasers", &showBeamBreakLasers);
                    ImGui::Checkbox("Draw Ball Trajectory Trails", &showTrajectoryTrails);
                    ImGui::Checkbox("Always On Top (No Depth Occlusion)", &debugDrawAlwaysOnTop);

                    if (ImGui::Checkbox("Colliders Only (Hide Solid Meshes)", &hideSolidMeshes))
                    {
                        float meshAlpha = hideSolidMeshes ? 0.0f : 1.0f;
                        for (Entity vis : robotVisualEntities)
                        {
                            if (auto* m = scene.GetComponent<MeshComponent>(vis))
                            {
                                m->alpha = meshAlpha;
                            }
                        }
                    }

                    ImGui::Separator();
                    const char* camModes[] = { "Free-Fly (WASD + RMB)", "Orbit Robot (RMB Drag + Zoom)" };
                    if (ImGui::Combo("Camera Mode (Tab)", &cameraModeIndex, camModes, IM_ARRAYSIZE(camModes)))
                    {
                        camera.SetMode((cameraModeIndex == 0)
                            ? FRCBananaSim::Renderer::Camera::Mode::FreeFly
                            : FRCBananaSim::Renderer::Camera::Mode::Orbit);
                    }
                    ImGui::BulletText("F3: Toggle Flame Graph Profiler");
                    ImGui::BulletText("0 / 1 / 7 / 8: Sim Speed (Pause / 0.25x / 1x / 2x)");
                    ImGui::BulletText("R: Reset Robot (floor balls stay cleared)");

                    ImGui::EndTabItem();
                }

                // TAB 5: HALSIM BRIDGE DIAGNOSTICS (READ-ONLY)
                if (ImGui::BeginTabItem("HALSim Bridge"))
                {
                    if (sharedActive)
                    {
                        ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f),
                            "Active transport: Shared memory. Values below are WebSocket fallback diagnostics only.");
                    }
                    const char* protoLabel = "CTRE Phoenix 6 (v6); Spark/navX SimDevice";

                    ImGui::Text("Protocol: %s | Discovered Devices: %zu",
                        protoLabel, wsDiag.discoveredDeviceCount);
                    ImGui::Text("Traffic: RX %llu pkts (%.1f KB) | TX %llu pkts (%.1f KB)",
                        static_cast<unsigned long long>(wsStats.packetsReceived),
                        static_cast<double>(wsStats.bytesReceived) / 1024.0,
                        static_cast<unsigned long long>(wsStats.packetsSent),
                        static_cast<double>(wsStats.bytesSent) / 1024.0);
                    ImGui::Text("Counts: DS=%llu | Motors=%llu (Unmatched=%llu) | PWM=%llu | Joy=%llu",
                        static_cast<unsigned long long>(wsStats.driverStationPackets),
                        static_cast<unsigned long long>(wsStats.motorPackets),
                        static_cast<unsigned long long>(wsStats.unmatchedMotorPackets),
                        static_cast<unsigned long long>(wsStats.pwmPackets),
                        static_cast<unsigned long long>(wsStats.joystickPackets));
                    ImGui::Text("Ages: LastPkt=%.2fs | LastDS=%.2fs | LastMotor=%.2fs",
                        wsDiag.secondsSinceLastPacket,
                        wsDiag.secondsSinceLastDsPacket,
                        wsDiag.secondsSinceLastMotorPacket);

                    ImGui::Separator();
                    ImGui::Text("DriverStation: Seen=%s | Attached=%s | Enabled=%s | Auto=%s | Test=%s | EStop=%s | Joy=%s",
                        wsDiag.dsStateReceived ? "YES" : "NO",
                        wsDiag.dsAttached ? "YES" : "NO",
                        wsDiag.dsEnabled ? "YES" : "NO",
                        wsDiag.dsAutonomous ? "YES" : "NO",
                        wsDiag.dsTest ? "YES" : "NO",
                        wsDiag.dsEstop ? "YES" : "NO",
                        wsDiag.joystickActive ? "YES" : "NO");
                    if (!wsDiag.lastDriverStationJson.empty())
                    {
                        ImGui::TextWrapped("Last DS Payload: %s", wsDiag.lastDriverStationJson.c_str());
                    }
                    else
                    {
                        ImGui::TextDisabled("No DriverStation JSON payload received yet.");
                    }

                    ImGui::Separator();
                    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f),
                        "Discovered Motor Controllers (%zu)", wsDiag.motorDevices.size());

                    if (ImGui::BeginTable("HALSimMotorDiagTable", 4,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY,
                        ImVec2(0.0f, 240.0f)))
                    {
                        ImGui::TableSetupColumn("Device", ImGuiTableColumnFlags_WidthFixed, 145.0f);
                        ImGui::TableSetupColumn("CAN", ImGuiTableColumnFlags_WidthFixed, 34.0f);
                        ImGui::TableSetupColumn("Slot", ImGuiTableColumnFlags_WidthFixed, 38.0f);
                        ImGui::TableSetupColumn("Observed Keys & Values", ImGuiTableColumnFlags_WidthStretch);
                        ImGui::TableHeadersRow();

                        for (const auto& m : wsDiag.motorDevices)
                        {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            if (m.hasActiveCommand)
                                ImGui::TextColored(ImVec4(0.25f, 0.95f, 0.45f, 1.0f), "%s", m.deviceName.c_str());
                            else
                                ImGui::Text("%s", m.deviceName.c_str());

                            ImGui::TableSetColumnIndex(1);
                            if (m.canId >= 0) ImGui::Text("%d", m.canId);
                            else ImGui::TextDisabled("-");

                            ImGui::TableSetColumnIndex(2);
                            if (m.mappedSlot >= 0) ImGui::Text("%d", m.mappedSlot);
                            else ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "NONE");

                            ImGui::TableSetColumnIndex(3);
                            ImGui::TextUnformatted(m.rawKeysSummary.c_str());
                        }
                        ImGui::EndTable();
                    }

                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Practice / Match"))
                {
                    static FRCBananaSim::Field::FieldManifest fieldManifest;
                    static std::unique_ptr<FRCBananaSim::Field::MatchController> matchCtl;
                    static std::string fieldStatus = "no field pack loaded";
                    if (!matchCtl) {
                        std::optional<std::filesystem::path> pack;
                        for (auto root : {"FRCBananaSim/Resources", "Resources",
                                          "../FRCBananaSim/Resources", "../../FRCBananaSim/Resources"}) {
                            pack = FRCBananaSim::Field::DiscoverFieldPack("", root);
                            if (pack) break;
                        }
                        std::string err;
                        if (pack && FRCBananaSim::Field::LoadFieldManifest(
                                (pack.value()/"field.json").string(), fieldManifest, err)) {
                            matchCtl = std::make_unique<FRCBananaSim::Field::MatchController>(fieldManifest);
                            fieldStatus = fieldManifest.seasonName;
                            // Field colliders as static Jolt bodies:
                            // balls physically enter hub, roll down
                            // ramp, exit back. No teleport/respawn.
                            static std::vector<JPH::BodyID> fieldBodies;
                            FRCBananaSim::Physics::RemoveFieldColliderBodies(
                                joltContext, fieldBodies);
                            fieldBodies = FRCBananaSim::Physics::
                                CreateFieldColliderBodies(joltContext, fieldManifest);
                            spawnPackPieces(fieldManifest);
                        } else fieldStatus = err.empty() ? "no field pack found" : err;
                    }
                    ImGui::Text("Field: %s", fieldStatus.c_str());
                    if (matchCtl) {
                        static int modeIdx = 0;
                        if (ImGui::RadioButton("Practice", &modeIdx, 0))
                            matchCtl->SetMode(FRCBananaSim::Field::Mode::Practice);
                        ImGui::SameLine();
                        if (ImGui::RadioButton("Match", &modeIdx, 1))
                            matchCtl->SetMode(FRCBananaSim::Field::Mode::Match);
                        auto& pose = matchCtl->PracticePose();
                        ImGui::InputDouble("X (m)", &pose.xM);
                        ImGui::InputDouble("Y (m)", &pose.yM);
                        ImGui::InputDouble("Heading (deg)", &pose.headingDeg);
                        auto teleport = [&]() {
                            if (auto* ct = scene.GetComponent<TransformComponent>(robot.chassisEntity)) {
                                auto e = FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
                                    {pose.xM, pose.yM, 0.002}, fieldManifest.fieldLengthM,
                                    fieldManifest.fieldWidthM);
                                ct->position = glm::vec3((float)e.x, (float)e.y, (float)e.z);
                                float yaw = glm::radians((float)pose.headingDeg);
                                ct->rotation = glm::angleAxis(yaw, glm::vec3(0,1,0));
                            }
                        };
                        matchCtl->onTeleport = [&](const FRCBananaSim::Field::PoseConfig&){ teleport(); };
                        matchCtl->onResetPieces = [&](){
                            clearFloorBalls();
                            spawnPackPieces(fieldManifest);
                        };
                        if (ImGui::Button("Teleport")) matchCtl->TeleportRobot();
                        ImGui::SameLine();
                        if (ImGui::Button("Reset Field")) matchCtl->ResetField();
                        ImGui::SameLine();
                        if (ImGui::Button("Clear Score")) matchCtl->ClearScore();
                        for (const auto& t : fieldManifest.pieceTypes) {
                            auto cfg = FRCBananaSim::Field::ResolvePieceConfig(t);
                            int placed = 0;
                            for (const auto& sp : fieldManifest.pieceSpawns)
                                if (sp.typeId == t.id) ++placed;
                            ImGui::Text("Piece %s: %s %.3f x %.3f x %.3f m, %.3f kg, "
                                        "friction %.2f, restitution %.2f, intended %d, placed %d",
                                cfg.name.c_str(), cfg.shape.c_str(),
                                cfg.sizeM.x, cfg.sizeM.y, cfg.sizeM.z, cfg.massKg,
                                cfg.friction, cfg.restitution,
                                cfg.intendedCount, placed);
                        }
                        for (const auto& w :
                             FRCBananaSim::Field::PieceCountMismatchWarnings(fieldManifest))
                            ImGui::TextColored(ImVec4(1, 0.8f, 0.2f, 1),
                                               "Count warning: %s", w.c_str());
                        ImGui::Text("Phase: %s  Blue %d  Red %d", matchCtl->Phase().c_str(),
                            matchCtl->Scoring().BlueScore(), matchCtl->Scoring().RedScore());
                        if (!matchCtl->TimingWarning().empty())
                            ImGui::TextColored(ImVec4(1,0.8f,0.2f,1), "%s",
                                matchCtl->TimingWarning().c_str());
                        matchCtl->Update(0.005, {robotInputs.robotEnabled,
                            robotInputs.isAutonomous, robotInputs.testMode,
                            robotInputs.eStopped, robotInputs.matchTimeValid,
                            robotInputs.matchTime});
                    }
                    ImGui::EndTabItem();
                }

                ImGui::EndTabBar();
            }
        }
        ImGui::End();

    });

    // Presentation (ImGui draw + buffer swap) runs in the untimed
    // post-render callback so swap/DWM queue wait is not counted as
    // CPU render time in the frame summary.
    engine.SetPostRenderCallback([&]()
    {
        renderer.EndFrame();
        if (FRCBananaSim::Telemetry::TelemetryManager::Get().GetMode() == FRCBananaSim::Telemetry::TelemetryMode::Full
            && profilerWindow.IsOpen())
        {
            profilerWindow.Render(renderer.GetWindow());
        }
    });


    // 13. Run Main Engine Loop
    engine.Run();

    // 14. Clean Teardown
    sharedBridge.Stop();
    wsServer.Stop();
    if (profilerWindow.IsOpen())
    {
        profilerWindow.Close(renderer.GetWindow());
    }

    clearFloorBalls();
    FRCBananaSim::Robot::RobotAssembler::TeardownRobot(robot);
    scene.Clear();

    joltContext.Shutdown();
    FRCBananaSim::Telemetry::TelemetryManager::Get().Shutdown();

    SIM_LOG_INFO("FRC Banana Simulator " << robotDisplayName << " Test Station shut down cleanly.");
    return 0;
}
