/**
 * @file KinematicRobotPuppet.cpp
 * @brief Kinematic ECS robot display puppet driven by recorded frames or replay predictions.
 */

#include "Renderer/Scene/KinematicRobotPuppet.h"

#include <algorithm>
#include <cmath>

#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Field/FieldSchema.h"
#include "Physics/Components/JointComponent.h"
#include "Physics/Systems/JointKinematicsSystem.h"
#include "Recording/UnitConversion.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Drivetrain/Systems/SwerveDriveSystem.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/CouplingComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/FourBarComponent.h"
#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/Schema/RobotSchemaLoader.h"

namespace FRCBananaSim::Renderer
{
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Core::ECS::Core::Entity;
    using Core::ECS::Core::Scene;
    using Core::ECS::Core::invalidEntity;
    using Core::ECS::Systems::TransformPropagationSystem;
    using Physics::Components::JointComponent;
    using Robot::Drivetrain::Components::SwerveChassisComponent;
    using namespace Robot::Mechanisms::Components;

    namespace
    {
        double ReadChannel(const Recording::Frame& frame, const Recording::RecordingSchema& schema,
                           const std::string& mech, const std::string& key, double fallback)
        {
            const int idx = schema.ChannelIndex(mech, key);
            if (idx < 0 || static_cast<size_t>(idx) >= frame.values.size()) return fallback;
            const float v = frame.values[static_cast<size_t>(idx)];
            return std::isfinite(v) ? static_cast<double>(v) : fallback;
        }
    }

    KinematicRobotPuppet::~KinematicRobotPuppet()
    {
        Teardown();
    }

    void KinematicRobotPuppet::Teardown()
    {
        if (scene_ && built_)
        {
            for (Entity vis : visualSets_.allEntities)
            {
                if (vis != invalidEntity && scene_->IsEntityValid(vis))
                {
                    scene_->DestroyEntity(vis);
                }
            }
            Robot::RobotAssembler::TeardownRobot(robot_);
        }
        visualSets_ = RobotVisualSets{};
        rollerVisuals_.clear();
        robot_ = Robot::AssembledRobot{};
        scene_ = nullptr;
        built_ = false;
    }

    bool KinematicRobotPuppet::Build(
        Scene& scene,
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& materials,
        const std::filesystem::path& robotDir,
        bool renderRobotGlbMeshes,
        bool renderBumpersOnGlb,
        std::string* outError)
    {
        Teardown();
        scene_ = &scene;

        Robot::RobotAssembler assembler(scene, nullptr);
        robot_ = assembler.Assemble(
            manifest,
            sidecar,
            materials,
            glm::vec3(0.0f),
            glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        if (!robot_.isSuccess)
        {
            if (outError) *outError = robot_.errorMessage;
            Robot::RobotAssembler::TeardownRobot(robot_);
            robot_ = Robot::AssembledRobot{};
            scene_ = nullptr;
            return false;
        }

        BuildAutoVisualsForRobot(
            scene,
            robot_,
            robotDir,
            /*hideSolidMeshes=*/false,
            renderRobotGlbMeshes,
            renderBumpersOnGlb,
            visualSets_,
            rollerVisuals_,
            /*buildNetStrandEntities=*/true);

        AttachSwerveWheelVisuals(scene, robot_, visualSets_, /*visible=*/true);
        ApplyRobotVisualVisibility(scene, visualSets_, false, renderRobotGlbMeshes, renderBumpersOnGlb);

        // Capture rest poses at origin before any pose/joint overrides.
        if (robot_.jointKinematicsSystem)
        {
            robot_.jointKinematicsSystem->FixedUpdate(0.0);
        }
        Robot::RobotAssembler::UpdateNetTransforms(robot_);
        TransformPropagationSystem prop(scene);
        prop.RenderUpdate();

        built_ = true;
        return true;
    }

    void KinematicRobotPuppet::SetFieldDimensions(bool hasField, double fieldLengthM, double fieldWidthM)
    {
        hasField_ = hasField;
        fieldLengthM_ = fieldLengthM;
        fieldWidthM_ = fieldWidthM;
    }

    void KinematicRobotPuppet::SetVisualVisibility(
        bool hideSolidMeshes,
        bool renderRobotGlbMeshes,
        bool renderBumpersOnGlb)
    {
        if (!scene_ || !built_) return;
        ApplyRobotVisualVisibility(*scene_, visualSets_, hideSolidMeshes, renderRobotGlbMeshes, renderBumpersOnGlb);
    }

    void KinematicRobotPuppet::SetChassisPoseNwu(
        double xM, double yM, double zM,
        double rollRad, double pitchRad, double yawRad)
    {
        if (!scene_ || !built_) return;

        const glm::dvec3 pNwu(xM, yM, zM);
        const glm::dvec3 pEngD = hasField_
            ? Field::FieldCoords::WpiNwuToEngine(pNwu, fieldLengthM_, fieldWidthM_)
            : Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(pNwu);
        const glm::vec3 posEngine(static_cast<float>(pEngD.x), static_cast<float>(pEngD.y), static_cast<float>(pEngD.z));

        const glm::dquat qRoll = glm::angleAxis(rollRad, glm::dvec3(1.0, 0.0, 0.0));
        const glm::dquat qPitch = glm::angleAxis(pitchRad, glm::dvec3(0.0, 1.0, 0.0));
        const glm::dquat qYaw = glm::angleAxis(yawRad, glm::dvec3(0.0, 0.0, 1.0));
        const glm::dquat qNwu = qYaw * qPitch * qRoll;
        const glm::quat rotEngine(Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(qNwu));

        auto applyEntityPose = [&](Entity e)
        {
            if (e == invalidEntity || !scene_->IsEntityValid(e)) return;
            if (auto* t = scene_->GetComponent<TransformComponent>(e))
            {
                t->position = posEngine;
                t->rotation = rotEngine;
            }
            if (auto* wt = scene_->GetComponent<WorldTransformComponent>(e))
            {
                wt->worldPosition = posEngine;
                wt->worldRotation = rotEngine;
            }
        };

        applyEntityPose(robot_.rootLinkEntity);
        if (robot_.chassisEntity != robot_.rootLinkEntity)
        {
            applyEntityPose(robot_.chassisEntity);
        }
    }

    void KinematicRobotPuppet::SetMechanismState(
        const std::string& mechName,
        double pos, double vel,
        double posB, double velB,
        bool hasB)
    {
        if (!scene_ || !built_) return;
        auto it = robot_.mechanismEntities.find(mechName);
        if (it == robot_.mechanismEntities.end()) return;
        const Entity mechEntity = it->second;

        if (auto* elev = scene_->GetComponent<ElevatorComponent>(mechEntity))
        {
            if (elev->riggingMode == ElevatorRiggingMode::Cascade)
            {
                const double stageCount = static_cast<double>(std::max<size_t>(1, elev->stages.size()));
                // If total carriage pos is passed, cascade stage pos = pos / stageCount?
                // Note: ElevatorPlantState.positionM in single/continuous is total height;
                // in Robot/Recording SI, pos is total carriage height (m).
                const double stagePos = pos / stageCount;
                const double stageVel = vel / stageCount;
                for (auto& stage : elev->stages)
                {
                    stage.currentPositionM = stagePos;
                    stage.currentVelocityMps = stageVel;
                    if (auto* jc = scene_->GetComponent<JointComponent>(stage.jointEntity))
                    {
                        jc->SetState(stagePos, stageVel);
                    }
                }
            }
            else if (elev->riggingMode == ElevatorRiggingMode::Continuous)
            {
                double remaining = pos;
                for (auto& stage : elev->stages)
                {
                    const double limit = stage.maxTravelM > 0.0 ? stage.maxTravelM : elev->maxHeightM;
                    const double stagePos = std::clamp(remaining, 0.0, limit);
                    const bool moving = remaining > 0.0 && remaining < limit;
                    stage.currentPositionM = stagePos;
                    stage.currentVelocityMps = moving ? vel : 0.0;
                    if (auto* jc = scene_->GetComponent<JointComponent>(stage.jointEntity))
                    {
                        jc->SetState(stagePos, stage.currentVelocityMps);
                    }
                    remaining -= stagePos;
                }
            }
            else if (!elev->stages.empty())
            {
                auto& stage = elev->stages[0];
                stage.currentPositionM = pos;
                stage.currentVelocityMps = vel;
                if (auto* jc = scene_->GetComponent<JointComponent>(stage.jointEntity))
                {
                    jc->SetState(pos, vel);
                }
            }
            elev->totalCarriageHeightM = pos;
            elev->totalCarriageVelocityMps = vel;
            return;
        }

        if (auto* arm = scene_->GetComponent<ArmComponent>(mechEntity))
        {
            arm->currentAngleRad = pos;
            arm->currentVelocityRadPerSec = vel;
            if (auto* jc = scene_->GetComponent<JointComponent>(arm->jointEntity))
            {
                jc->SetState(pos, vel);
            }
            return;
        }

        if (auto* diff = scene_->GetComponent<DifferentialComponent>(mechEntity))
        {
            diff->jointPositionsRad = { pos, hasB ? posB : diff->jointPositionsRad.y };
            diff->jointVelocitiesRadS = { vel, hasB ? velB : diff->jointVelocitiesRadS.y };
            if (auto* jcA = scene_->GetComponent<JointComponent>(diff->jointEntityA))
            {
                jcA->SetState(pos, vel);
            }
            if (hasB)
            {
                if (auto* jcB = scene_->GetComponent<JointComponent>(diff->jointEntityB))
                {
                    jcB->SetState(posB, velB);
                }
            }
            return;
        }

        if (auto* fw = scene_->GetComponent<FlywheelComponent>(mechEntity))
        {
            fw->angularPositionRad = pos;
            fw->angularVelocityRadPerSec = vel;
            return;
        }
    }

    void KinematicRobotPuppet::SetSwerveModuleState(uint32_t moduleIdx, double steerPosRad, double drivePosRad)
    {
        if (!scene_ || !built_ || !robot_.swerveSystem) return;
        auto* model = robot_.swerveSystem->GetModel();
        if (!model || moduleIdx >= 4) return;
        auto& st = model->GetModule(moduleIdx).GetState();
        st.steerAngle = steerPosRad;
        st.unwrappedSteerAngle = steerPosRad;
        st.wheelPosition = drivePosRad;
    }

    void KinematicRobotPuppet::RunKinematicsUpdate()
    {
        if (!scene_ || !built_) return;

        // Propagate four-bar follower/coupler and unactuated coupling slave joints
        for (Entity e : scene_->Query<FourBarComponent>())
        {
            auto* fb = scene_->GetComponent<FourBarComponent>(e);
            if (!fb || fb->crankJoint == invalidEntity) continue;
            auto* crankJc = scene_->GetComponent<JointComponent>(fb->crankJoint);
            if (!crankJc) continue;
            const double crankRest = crankJc->restCaptured ? crankJc->restPosition : 0.0;
            const double crankDelta = crankJc->currentPosition - crankRest;
            if (auto* followerJc = scene_->GetComponent<JointComponent>(fb->followerJoint))
            {
                const double r = followerJc->restCaptured ? followerJc->restPosition : 0.0;
                followerJc->SetState(r + crankDelta, crankJc->currentVelocity);
            }
            if (auto* couplerJc = scene_->GetComponent<JointComponent>(fb->couplerJoint))
            {
                const double r = couplerJc->restCaptured ? couplerJc->restPosition : 0.0;
                couplerJc->SetState(r - crankDelta, -crankJc->currentVelocity);
            }
        }

        for (Entity e : scene_->Query<CouplingComponent>())
        {
            auto* c = scene_->GetComponent<CouplingComponent>(e);
            if (!c || c->masterJoint == invalidEntity || c->slaveJoint == invalidEntity) continue;
            auto* masterJc = scene_->GetComponent<JointComponent>(c->masterJoint);
            auto* slaveJc = scene_->GetComponent<JointComponent>(c->slaveJoint);
            if (!masterJc || !slaveJc) continue;
            const double sign = c->inverted ? -1.0 : 1.0;
            const double masterRest = masterJc->restCaptured ? masterJc->restPosition : 0.0;
            const double slaveRest = slaveJc->restCaptured ? slaveJc->restPosition : 0.0;
            const double targetSlave = slaveRest + sign * c->ratio * (masterJc->currentPosition - masterRest);
            slaveJc->SetState(targetSlave, sign * c->ratio * masterJc->currentVelocity);
        }

        if (robot_.jointKinematicsSystem)
        {
            robot_.jointKinematicsSystem->FixedUpdate(0.0);
        }
        if (robot_.swerveSystem)
        {
            robot_.swerveSystem->RenderUpdate();
        }
        if (robot_.flywheelSystem)
        {
            robot_.flywheelSystem->RenderUpdate();
        }

        // Spin roller visuals driven by flywheel/arm positions
        for (const auto& rv : rollerVisuals_)
        {
            if (rv.visualEntity == invalidEntity || rv.driverEntity == invalidEntity) continue;
            double angle = 0.0;
            if (const auto* fw = scene_->GetComponent<FlywheelComponent>(rv.driverEntity))
            {
                angle = fw->angularPositionRad;
            }
            else if (const auto* arm = scene_->GetComponent<ArmComponent>(rv.driverEntity))
            {
                angle = arm->currentAngleRad;
            }
            if (auto* t = scene_->GetComponent<TransformComponent>(rv.visualEntity))
            {
                const double dir = rv.inverted ? -1.0 : 1.0;
                const float spin = static_cast<float>(angle * rv.speedRatio * dir);
                t->rotation = glm::angleAxis(spin, rv.spinAxisLocal) * rv.baseLocalRot;
            }
        }

        Robot::RobotAssembler::UpdateNetTransforms(robot_);
        TransformPropagationSystem prop(*scene_);
        prop.RenderUpdate();
    }

    void KinematicRobotPuppet::Apply(
        const Recording::Frame& frame,
        const Recording::RecordingSchema& schema,
        const Robot::Schema::RobotSidecar& sidecar,
        const glm::dvec3* overridePoseNwu,
        const double* overrideYawRad)
    {
        if (!scene_ || !built_) return;

        const Recording::Frame* effectiveFrame = &frame;
        const Recording::RecordingSchema* effectiveSchema = &schema;

        if (Recording::HasMotorUnitChannels(schema))
        {
            unitScratch_.schema = schema;
            unitScratch_.frames.resize(1);
            unitScratch_.frames[0] = frame;
            auto conv = Recording::ConvertMotorUnitsToSI(unitScratch_, sidecar);
            if (conv.Ok() && !conv.recording.frames.empty())
            {
                unitScratch_ = std::move(conv.recording);
                effectiveFrame = &unitScratch_.frames[0];
                effectiveSchema = &unitScratch_.schema;
            }
        }

        // 1. Chassis pose
        double px = ReadChannel(*effectiveFrame, *effectiveSchema, "Pose", "x", 0.0);
        double py = ReadChannel(*effectiveFrame, *effectiveSchema, "Pose", "y", 0.0);
        double pz = ReadChannel(*effectiveFrame, *effectiveSchema, "Pose", "z", 0.0);
        double roll = ReadChannel(*effectiveFrame, *effectiveSchema, "Pose", "roll", 0.0);
        double pitch = ReadChannel(*effectiveFrame, *effectiveSchema, "Pose", "pitch", 0.0);
        double yaw = ReadChannel(*effectiveFrame, *effectiveSchema, "Pose", "yaw", 0.0);

        if (overridePoseNwu)
        {
            px = overridePoseNwu->x;
            py = overridePoseNwu->y;
            pz = overridePoseNwu->z;
        }
        if (overrideYawRad)
        {
            yaw = *overrideYawRad;
        }

        SetChassisPoseNwu(px, py, pz, roll, pitch, yaw);

        // 2. Mechanisms & Swerve
        static constexpr const char* kModNames[4] = { "FL", "FR", "BL", "BR" };
        for (const auto& mech : effectiveSchema->mechanisms)
        {
            if (mech.name == "Pose" || mech.name == "Battery") continue;
            if (mech.kind == "swerve")
            {
                for (uint32_t m = 0; m < 4; ++m)
                {
                    const std::string p = kModNames[m];
                    const double steerPos = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, p + ".steer.pos", 0.0);
                    const double drivePos = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, p + ".drive.pos", 0.0);
                    SetSwerveModuleState(m, steerPos, drivePos);
                }
                continue;
            }

            if (mech.kind == "differential" || mech.kind == "coupling")
            {
                const double posA = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, "A.pos", 0.0);
                const double velA = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, "A.vel", 0.0);
                const double posB = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, "B.pos", 0.0);
                const double velB = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, "B.vel", 0.0);
                SetMechanismState(mech.name, posA, velA, posB, velB, true);
                continue;
            }

            const double pos = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, "pos", 0.0);
            const double vel = ReadChannel(*effectiveFrame, *effectiveSchema, mech.name, "vel", 0.0);
            SetMechanismState(mech.name, pos, vel, 0.0, 0.0, false);
        }

        RunKinematicsUpdate();
    }

    void KinematicRobotPuppet::ApplyReplayPoint(
        const std::string& activeMechName,
        const Calibration::ReplayPredictedPoint& pt,
        const Robot::Schema::RobotSidecar& sidecar)
    {
        if (!scene_ || !built_) return;

        SetChassisPoseNwu(pt.chassisX_m, pt.chassisY_m, 0.0, 0.0, 0.0, pt.chassisYawRad);
        for (uint32_t m = 0; m < 4; ++m)
        {
            SetSwerveModuleState(m, pt.steerPosRad[m], pt.drivePosRad[m]);
        }

        if (!activeMechName.empty())
        {
            bool isTwoAxis = false;
            if (const auto* sm = sidecar.FindMechanism(activeMechName))
            {
                isTwoAxis = (sm->role == "differential" || sm->role == "coupling");
            }
            if (!isTwoAxis)
            {
                for (const auto& c : sidecar.couplings)
                {
                    if (c.name == activeMechName) { isTwoAxis = true; break; }
                }
            }
            SetMechanismState(activeMechName, pt.mechPosSI, pt.mechVelSI, pt.mechPosBSI, pt.mechVelBSI, isTwoAxis);
        }

        RunKinematicsUpdate();
    }

    glm::vec3 KinematicRobotPuppet::GetChassisWorldPosEngine() const
    {
        if (!scene_ || !built_) return glm::vec3(0.0f);
        const Entity target = robot_.chassisEntity != invalidEntity ? robot_.chassisEntity : robot_.rootLinkEntity;
        if (const auto* wt = scene_->GetComponent<WorldTransformComponent>(target)) return wt->worldPosition;
        if (const auto* t = scene_->GetComponent<TransformComponent>(target)) return t->position;
        return glm::vec3(0.0f);
    }

    glm::quat KinematicRobotPuppet::GetChassisWorldRotEngine() const
    {
        if (!scene_ || !built_) return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        const Entity target = robot_.chassisEntity != invalidEntity ? robot_.chassisEntity : robot_.rootLinkEntity;
        if (const auto* wt = scene_->GetComponent<WorldTransformComponent>(target)) return wt->worldRotation;
        if (const auto* t = scene_->GetComponent<TransformComponent>(target)) return t->rotation;
        return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    }
}
