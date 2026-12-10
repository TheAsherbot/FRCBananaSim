/**
 * @file SimulatedRobotSession.cpp
 * @brief Embedded FRCBananaEngine physics + HALSim transport session inside CalibrationConfigurator.
 */

#include "Tools/CalibrationConfigurator/SimulatedRobotSession.h"

#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Renderer/Components/MeshComponent.h"
#include "Robot/LinkFrame.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    namespace
    {
        Calibration::PrimitiveShapeType ToReconstructedShape(Renderer::Components::PrimitiveShape shape)
        {
            using PS = Renderer::Components::PrimitiveShape;
            switch (shape)
            {
            case PS::Sphere:
                return Calibration::PrimitiveShapeType::Sphere;
            case PS::Cylinder:
            case PS::CylinderX:
                return Calibration::PrimitiveShapeType::Cylinder;
            case PS::Cube:
            case PS::Plane:
            default:
                return Calibration::PrimitiveShapeType::Box;
            }
        }
    }

    SimulatedRobotSession::~SimulatedRobotSession()
    {
        Stop();
    }

    bool SimulatedRobotSession::Start(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& materials,
        const Calibration::CalibrationOverlay& overlay,
        const Calibration::CalibrationSourceHashes& sourceHashes,
        std::string& outError)
    {
        Stop();

        m_jolt = std::make_unique<Physics::JoltContext>();
        if (!m_jolt->Initialize())
        {
            outError = "Failed to initialize Jolt physics context.";
            m_jolt.reset();
            return false;
        }

        if (!BuildSceneAndRobot(manifest, sidecar, materials, overlay, sourceHashes, outError))
        {
            Stop();
            return false;
        }

        if (!m_sharedBridge.Start())
        {
            // Non-fatal if another process already created shared memory or if WS fallback will be used
        }
        if (!m_wsServer.Start())
        {
            // Non-fatal if port 3300 is occupied; SharedMemory can still run
        }

        m_active = true;
        m_simTimeS = 0.0;
        m_stepAccumS = 0.0;
        return true;
    }

    bool SimulatedRobotSession::Rebuild(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& materials,
        const Calibration::CalibrationOverlay& overlay,
        const Calibration::CalibrationSourceHashes& sourceHashes,
        std::string& outError)
    {
        if (!m_active || !m_jolt)
        {
            return Start(manifest, sidecar, materials, overlay, sourceHashes, outError);
        }

        m_sharedBridge.SetDispatcher(nullptr);
        m_wsServer.SetDispatcher(nullptr);
        m_spawnedBalls.clear();
        m_groundEntity = Core::ECS::Core::invalidEntity;
        m_robot = Robot::AssembledRobot{};
        if (m_scene)
        {
            m_scene->Clear();
        }
        m_jolt->Shutdown();
        if (!m_jolt->Initialize())
        {
            outError = "Failed to re-initialize Jolt physics context during rebuild.";
            m_active = false;
            return false;
        }

        if (!BuildSceneAndRobot(manifest, sidecar, materials, overlay, sourceHashes, outError))
        {
            m_active = false;
            return false;
        }

        m_simTimeS = 0.0;
        m_stepAccumS = 0.0;
        return true;
    }

    void SimulatedRobotSession::Stop()
    {
        m_active = false;
        m_sharedBridge.SetDispatcher(nullptr);
        m_wsServer.SetDispatcher(nullptr);
        m_sharedBridge.Stop();
        m_wsServer.Stop();

        m_spawnedBalls.clear();
        m_groundEntity = Core::ECS::Core::invalidEntity;
        m_robot = Robot::AssembledRobot{};
        if (m_scene)
        {
            m_scene->Clear();
            m_scene.reset();
        }
        if (m_jolt)
        {
            m_jolt->Shutdown();
            m_jolt.reset();
        }
        m_transportState = Session::TransportState{};
        m_inputs = Control::SimInputs{};
        m_outputs = Control::SimOutputs{};
        m_simTimeS = 0.0;
        m_stepAccumS = 0.0;
    }

    bool SimulatedRobotSession::BuildSceneAndRobot(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& materials,
        const Calibration::CalibrationOverlay& overlay,
        const Calibration::CalibrationSourceHashes& sourceHashes,
        std::string& outError)
    {
        m_scene = std::make_unique<Core::ECS::Core::Scene>();
        m_spawnedBalls.clear();

        m_groundEntity = Session::CreateFieldGround(
            *m_scene,
            glm::vec3(0.0f, 0.0f, 0.0f),
            glm::vec2(18.0f, 10.0f),
            glm::vec3(0.14f, 0.16f, 0.19f));

        Robot::RobotAssembler assembler(*m_scene, m_jolt.get());
        m_robot = assembler.Assemble(
            manifest,
            sidecar,
            materials,
            glm::vec3(0.0f, 0.0f, 0.0f),
            glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
            &overlay,
            &sourceHashes);

        if (!m_robot.isSuccess)
        {
            outError = m_robot.errorMessage.empty()
                ? "RobotAssembler failed to construct simulated robot."
                : m_robot.errorMessage;
            return false;
        }

        m_sharedBridge.SetDispatcher(m_robot.dispatcher);
        m_wsServer.SetDispatcher(m_robot.dispatcher);
        m_inputs = Control::SimInputs{};
        m_outputs = Control::SimOutputs{};
        return true;
    }

    std::string SimulatedRobotSession::GetTransportLabel() const
    {
        if (!m_active) return "Off";
        if (m_transportState.active == Session::ActiveTransport::SharedMemory) return "SharedMemory";
        if (m_transportState.active == Session::ActiveTransport::WebSocket) return "WebSocket";
        return "Waiting for robot code";
    }

    void SimulatedRobotSession::StepFrame(double wallDtS)
    {
        if (!m_active || !m_scene || !m_robot.isSuccess)
        {
            return;
        }

        const double clampedDt = std::clamp(wallDtS, 0.0, 0.025);
        m_stepAccumS += clampedDt;

        constexpr double outerDt = 1.0 / Session::kOuterStepHz;
        int outerSteps = 0;
        while (m_stepAccumS >= outerDt && outerSteps < 5)
        {
            m_stepAccumS -= outerDt;
            ++outerSteps;

            m_transportState = Session::PollTransports(
                m_transportSession,
                m_sharedBridge,
                m_wsServer,
                m_inputs);

            Control::SimInputs effective = Session::ApplyEnableGate(m_inputs);
            for (int sub = 0; sub < Session::kPlantSubstepsPerOuterStep; ++sub)
            {
                Session::StepRobotSession(
                    m_robot,
                    *m_scene,
                    effective,
                    m_outputs,
                    Session::kPlantStepDt);
                m_simTimeS += Session::kPlantStepDt;
            }

            Session::SendTransportOutputs(m_transportState, m_sharedBridge, m_wsServer, m_outputs);
        }
    }

    void SimulatedRobotSession::SpawnGamePieceBall(
        const glm::vec3& localOffsetFromChassis,
        const glm::vec3& localVelocityFromChassis)
    {
        if (!m_active || !m_scene || !m_robot.isSuccess)
        {
            return;
        }

        glm::vec3 chassisPos(0.0f);
        glm::quat chassisRot(1.0f, 0.0f, 0.0f, 0.0f);
        if (m_robot.rootLinkEntity != Core::ECS::Core::invalidEntity)
        {
            const auto lt = Robot::LinkFrame::GetWorld(*m_scene, m_robot.rootLinkEntity, m_jolt.get());
            chassisPos = lt.position;
            chassisRot = lt.rotation;
        }

        const glm::vec3 worldPos = chassisPos + (chassisRot * localOffsetFromChassis);
        const glm::vec3 worldVel = chassisRot * localVelocityFromChassis;
        const auto ball = Session::SpawnGamePieceBall(*m_scene, m_robot, worldPos, worldVel);
        m_spawnedBalls.push_back(ball);
    }

    void SimulatedRobotSession::ClearGamePieces()
    {
        if (!m_scene)
        {
            m_spawnedBalls.clear();
            return;
        }
        for (const auto e : m_spawnedBalls)
        {
            if (m_scene->IsEntityValid(e))
            {
                m_scene->DestroyEntity(e);
            }
        }
        m_spawnedBalls.clear();
    }

    void SimulatedRobotSession::ExtractSceneSnapshot(
        const Robot::Schema::RobotManifest* manifest,
        Calibration::ReconstructedRobotScene& outScene) const
    {
        outScene = Calibration::ReconstructedRobotScene{};
        if (!m_active || !m_scene || !m_robot.isSuccess)
        {
            return;
        }

        if (m_robot.rootLinkEntity != Core::ECS::Core::invalidEntity)
        {
            const auto lt = Robot::LinkFrame::GetWorld(*m_scene, m_robot.rootLinkEntity, m_jolt.get());
            outScene.chassisPosWorld = lt.position;
            outScene.chassisRotWorld = lt.rotation;
        }

        // Record world poses for every link entity (used for .glb mesh rendering & collider fallbacks)
        for (const auto& [linkName, entity] : m_robot.linkEntities)
        {
            if (entity == Core::ECS::Core::invalidEntity || !m_scene->IsEntityValid(entity))
            {
                continue;
            }
            const auto lt = Robot::LinkFrame::GetWorld(*m_scene, entity, m_jolt.get());
            outScene.linkWorldPosesGL[linkName] = {lt.position, lt.rotation};

            const auto* col = m_scene->GetComponent<Physics::Components::ColliderComponent>(entity);
            const auto* mesh = m_scene->GetComponent<Renderer::Components::MeshComponent>(entity);
            const glm::vec4 rgba = mesh
                ? glm::vec4(mesh->color, mesh->alpha)
                : glm::vec4(0.45f, 0.52f, 0.62f, 1.0f);

            auto emitColliderPrim = [&](
                Physics::Components::ColliderShape shape,
                const glm::vec3& localOff,
                const glm::quat& localRot,
                const glm::vec3& boxHalf,
                float rad,
                float halfH) {
                Calibration::ReconstructedPrimitive prim;
                prim.centerWorld = lt.position + (lt.rotation * localOff);
                prim.rotWorld = lt.rotation * localRot;
                prim.rgba = rgba;
                prim.roleTag = "link";
                prim.ownerLinkName = linkName;
                if (shape == Physics::Components::ColliderShape::Sphere)
                {
                    prim.type = Calibration::PrimitiveShapeType::Sphere;
                    prim.sizeParam = glm::vec3(std::max(0.008f, rad));
                }
                else if (shape == Physics::Components::ColliderShape::Cylinder ||
                         shape == Physics::Components::ColliderShape::Capsule)
                {
                    prim.type = Calibration::PrimitiveShapeType::Cylinder;
                    prim.sizeParam = glm::vec3(std::max(0.008f, rad), std::max(0.008f, halfH), std::max(0.008f, rad));
                }
                else
                {
                    prim.type = Calibration::PrimitiveShapeType::Box;
                    prim.sizeParam = glm::max(boxHalf, glm::vec3(0.008f));
                }
                outScene.primitives.push_back(std::move(prim));
            };

            if (col)
            {
                if (col->IsCompound())
                {
                    for (const auto& sc : col->subColliders)
                    {
                        emitColliderPrim(sc.shape, sc.localOffset, sc.localRotation, sc.boxHalfExtents, sc.radius, sc.halfHeight);
                    }
                }
                else
                {
                    emitColliderPrim(col->shape, col->localOffset, col->localRotation, col->boxHalfExtents, col->radius, col->halfHeight);
                }
            }
            else if (manifest)
            {
                if (const auto* linkDef = manifest->FindLink(linkName))
                {
                    (void)linkDef;
                }
            }
        }

        // Emit all RollerComponents (matching Main.cpp non-CAD visuals)
        for (const auto& [rName, rEntity] : m_robot.rollerEntities)
        {
            (void)rName;
            if (rEntity == Core::ECS::Core::invalidEntity || !m_scene->IsEntityValid(rEntity)) continue;
            const auto* roller = m_scene->GetComponent<Robot::Mechanisms::Components::RollerComponent>(rEntity);
            if (!roller) continue;

            const auto parentEntity = (roller->linkEntity != Core::ECS::Core::invalidEntity && m_scene->IsEntityValid(roller->linkEntity))
                ? roller->linkEntity
                : m_robot.rootLinkEntity;
            if (parentEntity == Core::ECS::Core::invalidEntity) continue;

            const auto lt = Robot::LinkFrame::GetWorld(*m_scene, parentEntity, m_jolt.get());
            const glm::vec3 axisLocal = glm::length(roller->axisLocal) > 1e-4f
                ? glm::normalize(roller->axisLocal)
                : glm::vec3(1.0f, 0.0f, 0.0f);
            const glm::vec3 uY(0.0f, 1.0f, 0.0f);
            const float dot = glm::dot(uY, axisLocal);
            glm::quat qAlign(1.0f, 0.0f, 0.0f, 0.0f);
            if (std::abs(dot - 1.0f) > 1e-4f)
            {
                if (std::abs(dot + 1.0f) < 1e-4f) qAlign = glm::angleAxis(glm::radians(180.0f), glm::vec3(1.0f, 0.0f, 0.0f));
                else qAlign = glm::angleAxis(std::acos(std::clamp(dot, -1.0f, 1.0f)), glm::normalize(glm::cross(uY, axisLocal)));
            }

            const float rad = static_cast<float>(roller->radiusM > 0.001 ? roller->radiusM : 0.0508);
            const float len = static_cast<float>(roller->lengthM > 0.001 ? roller->lengthM : 0.300);
            Calibration::ReconstructedPrimitive rp;
            rp.type = Calibration::PrimitiveShapeType::Cylinder;
            rp.centerWorld = lt.position + (lt.rotation * roller->centerLocalM);
            rp.rotWorld = lt.rotation * qAlign;
            rp.sizeParam = glm::vec3(rad, len * 0.5f, rad);
            rp.rgba = roller->rigid
                ? glm::vec4(0.92f, 0.72f, 0.15f, 1.0f)
                : (roller->surfaceMaterial == "silicone_green"
                    ? glm::vec4(0.12f, 0.85f, 0.28f, 1.0f)
                    : glm::vec4(0.25f, 0.72f, 0.85f, 1.0f));
            rp.roleTag = "roller";
            rp.ownerLinkName = roller->linkName.empty() ? "base_link" : roller->linkName;
            outScene.primitives.push_back(std::move(rp));
        }

        // Emit swerve wheel & module hubs from swerve model + SimOutputs
        if (auto* model = m_robot.swerveSystem ? m_robot.swerveSystem->GetModel() : nullptr)
        {
            std::string chassisLinkName = "base_link";
            if (manifest)
            {
                if (const auto* rl = manifest->GetRootLink()) chassisLinkName = rl->name;
            }
            const auto& cfg = model->GetConfig();
            const double wR = cfg.tire.wheelRadius;
            const double wW = cfg.tire.wheelWidth;
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                auto& mp = outScene.modules[i];
                mp.valid = true;
                mp.wheelRadiusM = wR;
                mp.wheelWidthM = wW;
                mp.steerAngleRad = m_outputs.encoderPositions[i];
                mp.wheelRollRad = m_outputs.encoderPositions[Control::SWERVE_MODULE_COUNT + i];
                const glm::vec2 locNWU = cfg.modules[i].locationOnChassis;
                const glm::vec3 hubLocalGL(static_cast<float>(-locNWU.y), static_cast<float>(wR), static_cast<float>(locNWU.x));
                mp.hubWorld = outScene.chassisPosWorld + (outScene.chassisRotWorld * hubLocalGL);
                mp.steerRotWorld = outScene.chassisRotWorld *
                    glm::angleAxis(static_cast<float>(mp.steerAngleRad), glm::vec3(0.0f, 1.0f, 0.0f));

                // Wheel cylinder (only drawn as primitive if no base_link .glb overrides it)
                const glm::quat rollRot = mp.steerRotWorld *
                    glm::angleAxis(static_cast<float>(mp.wheelRollRad), glm::vec3(1.0f, 0.0f, 0.0f)) *
                    glm::angleAxis(1.5707963f, glm::vec3(0.0f, 0.0f, 1.0f));
                Calibration::ReconstructedPrimitive tire;
                tire.type = Calibration::PrimitiveShapeType::Cylinder;
                tire.centerWorld = mp.hubWorld;
                tire.rotWorld = rollRot;
                tire.sizeParam = glm::vec3(static_cast<float>(wR), static_cast<float>(wW * 0.5), static_cast<float>(wR));
                tire.rgba = glm::vec4(0.16f, 0.17f, 0.20f, 1.0f);
                tire.roleTag = "tire";
                tire.ownerLinkName = chassisLinkName;
                outScene.primitives.push_back(std::move(tire));
            }
        }

        // Render any spawned dynamic game pieces
        for (const auto e : m_spawnedBalls)
        {
            if (!m_scene->IsEntityValid(e))
            {
                continue;
            }
            const auto lt = Robot::LinkFrame::GetWorld(*m_scene, e, m_jolt.get());
            const auto* mesh = m_scene->GetComponent<Renderer::Components::MeshComponent>(e);
            const auto* col = m_scene->GetComponent<Physics::Components::ColliderComponent>(e);
            Calibration::ReconstructedPrimitive prim;
            prim.type = mesh ? ToReconstructedShape(mesh->shape) : Calibration::PrimitiveShapeType::Sphere;
            prim.centerWorld = lt.position;
            prim.rotWorld = lt.rotation;
            const float rad = col ? std::max(0.02f, col->radius) : 0.0762f;
            prim.sizeParam = glm::vec3(rad);
            prim.rgba = mesh ? glm::vec4(mesh->color, mesh->alpha) : glm::vec4(1.0f, 0.5f, 0.05f, 1.0f);
            prim.roleTag = "game_piece";
            outScene.primitives.push_back(std::move(prim));
        }
    }
}
