/**
 * @file SimulatedRobotSession.cpp
 * @brief Embedded FRCBananaEngine physics + HALSim transport session inside CalibrationConfigurator.
 */

#include "Tools/CalibrationConfigurator/SimulatedRobotSession.h"

#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Systems/TransformPropagationSystem.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Systems/JointKinematicsSystem.h"
#include "Recording/UnitConversion.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Renderer.h"
#include "Renderer/Scene/FieldVisualBuilder.h"
#include "Renderer/Scene/RobotVisualBuilder.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/LinkFrame.h"
#include "Robot/Drivetrain/Model/SwerveDrivetrainModel.h"
#include "Robot/Drivetrain/Systems/SwerveDriveSystem.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/Sensors/Systems/SensorSystem.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>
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

        double ReadChannel(
            const Recording::Frame& frame,
            const Recording::RecordingSchema& schema,
            const std::string& mech,
            const std::string& key,
            double fallback = std::numeric_limits<double>::quiet_NaN())
        {
            const int idx = schema.ChannelIndex(mech, key);
            if (idx < 0 || static_cast<size_t>(idx) >= frame.values.size()) return fallback;
            const float v = frame.values[static_cast<size_t>(idx)];
            return std::isfinite(v) ? static_cast<double>(v) : fallback;
        }

        Control::MotorControlMode MapRecorderCmdMode(double codeVal)
        {
            if (!std::isfinite(codeVal)) return Control::MotorControlMode::Disabled;
            const int code = static_cast<int>(std::lround(codeVal));
            switch (code)
            {
            case Recording::kCmdDutyCycle:       return Control::MotorControlMode::DutyCycle;
            case Recording::kCmdVoltage:         return Control::MotorControlMode::Voltage;
            case Recording::kCmdTorqueCurrent:   return Control::MotorControlMode::TorqueCurrent;
            case Recording::kCmdPositionVoltage: return Control::MotorControlMode::PositionVoltage;
            case Recording::kCmdVelocityVoltage: return Control::MotorControlMode::VelocityVoltage;
            case Recording::kCmdMotionMagic:     return Control::MotorControlMode::PositionVoltage;
            default:                             return Control::MotorControlMode::Disabled;
            }
        }

        Control::MotorCommand BuildMotorCmdFromChannels(
            const Recording::Frame& frame,
            const Recording::RecordingSchema& schema,
            const std::string& mechName,
            const std::string& prefix,
            Recording::ReplayInputPolicy policy,
            double statorLimitA,
            double supplyLimitA,
            Control::NeutralMode defaultNeutral)
        {
            Control::MotorCommand cmd;
            cmd.statorCurrentLimit = statorLimitA;
            cmd.supplyCurrentLimit = supplyLimitA;

            const double appliedV = ReadChannel(frame, schema, mechName, prefix + "appliedV");
            const double cmdMode = ReadChannel(frame, schema, mechName, prefix + "cmdMode");
            const double cmdDemand = ReadChannel(frame, schema, mechName, prefix + "cmdDemand");
            const double brake = ReadChannel(frame, schema, mechName, prefix + "brake");

            if (std::isfinite(brake))
            {
                cmd.neutralMode = (brake >= 0.5) ? Control::NeutralMode::Brake : Control::NeutralMode::Coast;
            }
            else
            {
                cmd.neutralMode = defaultNeutral;
            }

            const bool useApplied =
                (policy == Recording::ReplayInputPolicy::AppliedVoltage) ||
                (policy == Recording::ReplayInputPolicy::Auto && std::isfinite(appliedV));

            if (useApplied)
            {
                cmd.mode = Control::MotorControlMode::Voltage;
                cmd.demand = std::isfinite(appliedV) ? appliedV : 0.0;
            }
            else
            {
                cmd.mode = MapRecorderCmdMode(cmdMode);
                cmd.demand = std::isfinite(cmdDemand) ? cmdDemand : 0.0;
            }
            return cmd;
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

        if (m_inputSource == InputSource::HalTransport)
        {
            if (!m_sharedBridge.Start())
            {
                // Non-fatal if another process already created shared memory or if WS fallback will be used
            }
            if (!m_wsServer.Start())
            {
                // Non-fatal if port 3300 is occupied; SharedMemory can still run
            }
        }

        m_active = true;
        m_simTimeS = 0.0;
        m_stepAccumS = 0.0;
        m_hasLastFrameTime = false;
        m_lastFrameTimeS = 0.0;
        return true;
    }

    void SimulatedRobotSession::SetInputSource(InputSource source)
    {
        if (m_inputSource == source) return;
        m_inputSource = source;
        m_hasLastFrameTime = false;
        m_inputs = Control::SimInputs{};
        if (m_active && m_inputSource == InputSource::HalTransport)
        {
            m_sharedBridge.Start();
            m_wsServer.Start();
        }
        else if (m_inputSource == InputSource::ExternalFrames)
        {
            m_sharedBridge.Stop();
            m_wsServer.Stop();
            m_transportState = Session::TransportState{};
        }
    }

    void SimulatedRobotSession::SetVisualVisibility(
        bool hideSolidMeshes,
        bool renderRobotGlbMeshes,
        bool renderBumpersOnGlb)
    {
        m_hideSolidMeshes = hideSolidMeshes;
        m_renderRobotGlbMeshes = renderRobotGlbMeshes;
        m_renderBumpersOnGlb = renderBumpersOnGlb;
        if (m_scene && m_robot.isSuccess)
        {
            Renderer::ApplyRobotVisualVisibility(
                *m_scene, m_visualSets, m_hideSolidMeshes, m_renderRobotGlbMeshes, m_renderBumpersOnGlb);
        }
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
        if (m_jolt && !m_fieldBodies.Empty())
        {
            Physics::RemoveFieldColliderBodies(*m_jolt, m_fieldBodies);
        }
        m_fieldVisualEntities.clear();
        m_fieldIndicators.clear();
        m_hasFieldVisualGlb = false;
        m_spawnedBalls.clear();
        m_visualSets = Renderer::RobotVisualSets{};
        m_rollerVisuals.clear();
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
        m_hasLastFrameTime = false;
        m_lastFrameTimeS = 0.0;
        return true;
    }

    void SimulatedRobotSession::Stop()
    {
        m_active = false;
        m_sharedBridge.SetDispatcher(nullptr);
        m_wsServer.SetDispatcher(nullptr);
        m_sharedBridge.Stop();
        m_wsServer.Stop();

        if (m_jolt && !m_fieldBodies.Empty())
        {
            Physics::RemoveFieldColliderBodies(*m_jolt, m_fieldBodies);
        }
        m_fieldVisualEntities.clear();
        m_fieldIndicators.clear();
        m_hasFieldVisualGlb = false;
        m_spawnedBalls.clear();
        m_visualSets = Renderer::RobotVisualSets{};
        m_rollerVisuals.clear();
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
        m_hasLastFrameTime = false;
        m_lastFrameTimeS = 0.0;
    }

    bool SimulatedRobotSession::BuildSceneAndRobot(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& materials,
        const Calibration::CalibrationOverlay& overlay,
        const Calibration::CalibrationSourceHashes& sourceHashes,
        std::string& outError)
    {
        m_sidecar = sidecar;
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

        Renderer::BuildAutoVisualsForRobot(
            *m_scene,
            m_robot,
            m_robotDir,
            m_hideSolidMeshes,
            m_renderRobotGlbMeshes,
            m_renderBumpersOnGlb,
            m_visualSets,
            m_rollerVisuals,
            /*buildNetStrandEntities=*/true);
        Renderer::AttachSwerveWheelVisuals(*m_scene, m_robot, m_visualSets, /*visible=*/!m_hideSolidMeshes);
        Renderer::ApplyRobotVisualVisibility(
            *m_scene, m_visualSets, m_hideSolidMeshes, m_renderRobotGlbMeshes, m_renderBumpersOnGlb);

        if (m_hasField && m_jolt)
        {
            m_fieldBodies = Physics::CreateFieldColliderBodies(*m_jolt, m_fieldManifest);
        }

        m_sharedBridge.SetDispatcher(m_robot.dispatcher);
        m_wsServer.SetDispatcher(m_robot.dispatcher);
        m_inputs = Control::SimInputs{};
        m_outputs = Control::SimOutputs{};
        UpdateVisualsBeforeRender();
        return true;
    }

    std::string SimulatedRobotSession::GetTransportLabel() const
    {
        if (!m_active) return "Off";
        if (m_inputSource == InputSource::ExternalFrames) return "ExternalFrames";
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
        if (m_inputSource == InputSource::ExternalFrames)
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

    void SimulatedRobotSession::InjectFrame(
        const Recording::Frame& frame,
        const Recording::RecordingSchema& schema)
    {
        if (!m_active || !m_scene || !m_robot.isSuccess || m_inputSource != InputSource::ExternalFrames)
        {
            return;
        }

        const Recording::Frame* effectiveFrame = &frame;
        const Recording::RecordingSchema* effectiveSchema = &schema;

        if (Recording::HasMotorUnitChannels(schema))
        {
            m_unitScratch.schema = schema;
            m_unitScratch.frames.resize(1);
            m_unitScratch.frames[0] = frame;
            auto conv = Recording::ConvertMotorUnitsToSI(m_unitScratch, m_sidecar);
            if (conv.Ok() && !conv.recording.frames.empty())
            {
                m_unitScratch = std::move(conv.recording);
                effectiveFrame = &m_unitScratch.frames[0];
                effectiveSchema = &m_unitScratch.schema;
            }
        }

        m_inputs = Control::SimInputs{};
        m_inputs.robotEnabled = (effectiveFrame->flags & Recording::kFrameEnabled) != 0;

        static constexpr const char* kModPrefixes[Control::SWERVE_MODULE_COUNT] = { "FL.", "FR.", "BL.", "BR." };

        for (const auto& mech : effectiveSchema->mechanisms)
        {
            if (mech.name == "Pose" || mech.name == "Battery") continue;
            if (mech.kind == "swerve")
            {
                const double steerStator = m_sidecar.swerve.steerStatorLimitA > 0.0
                    ? m_sidecar.swerve.steerStatorLimitA : 60.0;
                const double steerSupply = m_sidecar.swerve.steerSupplyLimitA > 0.0
                    ? m_sidecar.swerve.steerSupplyLimitA : 40.0;
                const double driveStator = m_sidecar.swerve.driveStatorLimitA > 0.0
                    ? m_sidecar.swerve.driveStatorLimitA : 80.0;
                const double driveSupply = m_sidecar.swerve.driveSupplyLimitA > 0.0
                    ? m_sidecar.swerve.driveSupplyLimitA : 60.0;

                for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                {
                    const std::string p(kModPrefixes[m]);
                    m_inputs.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)] = BuildMotorCmdFromChannels(
                        *effectiveFrame, *effectiveSchema, mech.name, p + "steer.",
                        m_replayPolicy, steerStator, steerSupply, Control::NeutralMode::Brake);
                    m_inputs.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)] = BuildMotorCmdFromChannels(
                        *effectiveFrame, *effectiveSchema, mech.name, p + "drive.",
                        m_replayPolicy, driveStator, driveSupply, Control::NeutralMode::Brake);
                }
                continue;
            }

            // Map mechanism channels to sidecar DeviceSlotMap slots
            for (size_t idx = 0; idx < m_sidecar.mechanisms.size(); ++idx)
            {
                const auto& sm = m_sidecar.mechanisms[idx];
                if (sm.name != mech.name) continue;
                const auto* ma = m_robot.deviceSlotMap
                    ? m_robot.deviceSlotMap->Mechanism(idx)
                    : nullptr;
                if (!ma || ma->motorSlots.empty()) break;

                if (sm.role == "differential" || mech.kind == "differential")
                {
                    const double limA = !sm.statorCurrentLimits.empty() ? sm.statorCurrentLimits[0]
                        : (sm.statorCurrentLimitA > 0.0 ? sm.statorCurrentLimitA : 60.0);
                    const double supA = !sm.supplyCurrentLimits.empty() ? sm.supplyCurrentLimits[0]
                        : (sm.supplyCurrentLimitA > 0.0 ? sm.supplyCurrentLimitA : 40.0);
                    m_inputs.motorCommands[ma->motorSlots[0]] = BuildMotorCmdFromChannels(
                        *effectiveFrame, *effectiveSchema, mech.name, "A.",
                        m_replayPolicy, limA, supA, Control::NeutralMode::Brake);
                    if (ma->motorSlots.size() > 1)
                    {
                        const double limB = sm.statorCurrentLimits.size() > 1 ? sm.statorCurrentLimits[1] : limA;
                        const double supB = sm.supplyCurrentLimits.size() > 1 ? sm.supplyCurrentLimits[1] : supA;
                        m_inputs.motorCommands[ma->motorSlots[1]] = BuildMotorCmdFromChannels(
                            *effectiveFrame, *effectiveSchema, mech.name, "B.",
                            m_replayPolicy, limB, supB, Control::NeutralMode::Brake);
                    }
                }
                else
                {
                    const double lim = sm.statorCurrentLimitA > 0.0 ? sm.statorCurrentLimitA : 60.0;
                    const double sup = sm.supplyCurrentLimitA > 0.0 ? sm.supplyCurrentLimitA : 40.0;
                    const Control::NeutralMode defNeutral = (sm.role == "flywheel" || sm.role == "shooter")
                        ? Control::NeutralMode::Coast
                        : Control::NeutralMode::Brake;
                    const Control::MotorCommand cmd = BuildMotorCmdFromChannels(
                        *effectiveFrame, *effectiveSchema, mech.name, "",
                        m_replayPolicy, lim, sup, defNeutral);
                    for (uint32_t slot : ma->motorSlots)
                    {
                        if (slot < Control::MAX_MOTOR_SLOTS)
                        {
                            m_inputs.motorCommands[slot] = cmd;
                        }
                    }
                }
                break;
            }
        }

        double dt = 0.0;
        if (!m_hasLastFrameTime)
        {
            m_hasLastFrameTime = true;
            m_lastFrameTimeS = effectiveFrame->fpgaTimeS;
        }
        else
        {
            dt = std::clamp(effectiveFrame->fpgaTimeS - m_lastFrameTimeS, 0.0, 0.1);
            m_lastFrameTimeS = effectiveFrame->fpgaTimeS;
        }

        Control::SimInputs effective = Session::ApplyEnableGate(m_inputs);
        double remaining = dt;
        while (remaining > 1e-7)
        {
            const double subDt = std::min(Session::kPlantStepDt, remaining);
            Session::StepRobotSession(
                m_robot,
                *m_scene,
                effective,
                m_outputs,
                subDt);
            m_simTimeS += subDt;
            remaining -= subDt;
        }
    }

    void SimulatedRobotSession::ResetToPose(double xM, double yM, double headingRad, bool rezeroGyro)
    {
        if (!m_active || !m_scene || !m_robot.isSuccess) return;

        const glm::dvec3 pNwu(xM, yM, 0.0);
        const glm::dvec3 pEngD = m_hasField
            ? Field::FieldCoords::WpiNwuToEngine(pNwu, m_fieldManifest.fieldLengthM, m_fieldManifest.fieldWidthM)
            : Robot::Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(pNwu);
        const glm::vec3 posEngine(static_cast<float>(pEngD.x), static_cast<float>(pEngD.y), static_cast<float>(pEngD.z));
        const glm::dquat qNwu = glm::angleAxis(headingRad, glm::dvec3(0.0, 0.0, 1.0));
        const glm::quat rotEngine(Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(qNwu));

        const auto targetEntity = (m_robot.chassisEntity != Core::ECS::Core::invalidEntity)
            ? m_robot.chassisEntity
            : m_robot.rootLinkEntity;

        if (targetEntity != Core::ECS::Core::invalidEntity && m_scene->IsEntityValid(targetEntity))
        {
            if (auto* t = m_scene->GetComponent<Core::ECS::Components::TransformComponent>(targetEntity))
            {
                t->position = posEngine;
                t->rotation = rotEngine;
            }
            if (auto* wt = m_scene->GetComponent<Core::ECS::Components::WorldTransformComponent>(targetEntity))
            {
                wt->worldPosition = posEngine;
                wt->worldRotation = rotEngine;
            }
            if (auto* rb = m_scene->GetComponent<Physics::Components::RigidBodyComponent>(targetEntity))
            {
                rb->linearVelocity = glm::vec3(0.0f);
                rb->angularVelocity = glm::vec3(0.0f);
                if (!rb->bodyID.IsInvalid() && m_jolt && m_jolt->IsInitialized())
                {
                    auto& bi = m_jolt->GetBodyInterface();
                    if (bi.IsAdded(rb->bodyID))
                    {
                        bi.SetPositionAndRotation(
                            rb->bodyID,
                            JPH::RVec3(posEngine.x, posEngine.y, posEngine.z),
                            JPH::Quat(rotEngine.x, rotEngine.y, rotEngine.z, rotEngine.w),
                            JPH::EActivation::Activate);
                        bi.SetLinearAndAngularVelocity(rb->bodyID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                    }
                }
            }
        }

        if (m_robot.swerveSystem)
        {
            const glm::vec3 chassisEngineNwu = Robot::Schema::RobotSchemaLoader::ConvertEngineVectorToNWU(posEngine);
            m_robot.swerveSystem->ResetPose(chassisEngineNwu, headingRad);
        }
        if (m_robot.sensorSystem)
        {
            m_robot.sensorSystem->ResetPose(qNwu, rezeroGyro);
        }
        if (m_robot.jointKinematicsSystem)
        {
            m_robot.jointKinematicsSystem->FixedUpdate(0.0);
        }

        m_simTimeS = 0.0;
        m_stepAccumS = 0.0;
        m_hasLastFrameTime = false;
        m_lastFrameTimeS = 0.0;
        UpdateVisualsBeforeRender();
    }

    bool SimulatedRobotSession::LoadField(
        const Field::FieldManifest& manifest,
        const std::filesystem::path& packDir,
        Renderer::Renderer* renderer,
        bool hideSolidMeshes)
    {
        ClearField();
        m_hasField = true;
        m_fieldManifest = manifest;
        m_fieldPackDir = packDir;

        if (!m_active || !m_scene) return true;
        if (m_jolt && m_jolt->IsInitialized())
        {
            m_fieldBodies = Physics::CreateFieldColliderBodies(*m_jolt, m_fieldManifest);
        }
        if (renderer)
        {
            Renderer::BuildFieldVisuals(
                *m_scene,
                *renderer,
                m_fieldManifest,
                m_fieldPackDir,
                hideSolidMeshes,
                m_fieldVisualEntities,
                m_hasFieldVisualGlb,
                m_fieldIndicators);
        }
        return true;
    }

    void SimulatedRobotSession::ClearField()
    {
        if (m_jolt && m_jolt->IsInitialized() && !m_fieldBodies.Empty())
        {
            Physics::RemoveFieldColliderBodies(*m_jolt, m_fieldBodies);
        }
        if (m_scene)
        {
            for (auto vis : m_fieldVisualEntities)
            {
                if (vis != Core::ECS::Core::invalidEntity && m_scene->IsEntityValid(vis))
                {
                    m_scene->DestroyEntity(vis);
                }
            }
            Renderer::SetGroundVisualAlpha(*m_scene, 1.0f);
        }
        m_fieldVisualEntities.clear();
        m_fieldIndicators.clear();
        m_hasFieldVisualGlb = false;
        m_hasField = false;
        m_fieldManifest = Field::FieldManifest{};
        m_fieldPackDir.clear();
    }

    void SimulatedRobotSession::UpdateVisualsBeforeRender()
    {
        if (!m_active || !m_scene || !m_robot.isSuccess) return;
        if (m_robot.flywheelSystem) m_robot.flywheelSystem->RenderUpdate();
        if (m_robot.swerveSystem) m_robot.swerveSystem->RenderUpdate();

        for (const auto& rv : m_rollerVisuals)
        {
            if (rv.visualEntity == Core::ECS::Core::invalidEntity || rv.driverEntity == Core::ECS::Core::invalidEntity) continue;
            double angle = 0.0;
            if (const auto* fw = m_scene->GetComponent<Robot::Mechanisms::Components::FlywheelComponent>(rv.driverEntity))
            {
                angle = fw->angularPositionRad;
            }
            else if (const auto* arm = m_scene->GetComponent<Robot::Mechanisms::Components::ArmComponent>(rv.driverEntity))
            {
                angle = arm->currentAngleRad;
            }
            if (auto* t = m_scene->GetComponent<Core::ECS::Components::TransformComponent>(rv.visualEntity))
            {
                const double dir = rv.inverted ? -1.0 : 1.0;
                const float spin = static_cast<float>(angle * rv.speedRatio * dir);
                t->rotation = glm::angleAxis(spin, rv.spinAxisLocal) * rv.baseLocalRot;
            }
        }

        Robot::RobotAssembler::UpdateNetTransforms(m_robot);
        Core::ECS::Systems::TransformPropagationSystem prop(*m_scene);
        prop.RenderUpdate();
    }

    glm::vec3 SimulatedRobotSession::GetChassisWorldPosEngine() const
    {
        if (!m_active || !m_scene || !m_robot.isSuccess) return glm::vec3(0.0f);
        const auto target = (m_robot.chassisEntity != Core::ECS::Core::invalidEntity)
            ? m_robot.chassisEntity
            : m_robot.rootLinkEntity;
        if (const auto* wt = m_scene->GetComponent<Core::ECS::Components::WorldTransformComponent>(target))
        {
            return wt->worldPosition;
        }
        if (const auto* t = m_scene->GetComponent<Core::ECS::Components::TransformComponent>(target))
        {
            return t->position;
        }
        return glm::vec3(0.0f);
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
