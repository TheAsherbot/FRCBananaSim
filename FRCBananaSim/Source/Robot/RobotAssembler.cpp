/**
 * @file RobotAssembler.cpp
 * @brief Implementation of Schema v1 robot programmatic assembly and 8-stage pipeline stepping.
 */

#include "Robot/RobotAssembler.h"
#include "Robot/RobotOwnershipComponent.h"
#include "Robot/LinkFrame.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/Components/ColliderComponent.h"
#include "Physics/Components/JointComponent.h"
#include "Robot/Drivetrain/Components/SwerveChassisComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Actuation/Components/ServoComponent.h"
#include "Robot/Mechanisms/Components/FourBarComponent.h"
#include "Robot/Mechanisms/Components/FlywheelComponent.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"
#include "Robot/Mechanisms/Components/CouplingComponent.h"
#include "Robot/Mechanisms/Components/CompositeMassComponent.h"
#include "Robot/Mechanisms/Components/DifferentialComponent.h"
#include "Robot/Sensors/Components/IMUComponent.h"
#include "Robot/Sensors/Components/EncoderComponent.h"
#include "Robot/Sensors/Components/LimitSwitchComponent.h"
#include "Robot/Sensors/Components/BeamBreakComponent.h"
#include "Robot/Sensors/Components/AnalogInputComponent.h"
#include "Interaction/Systems/RollerContactSystem.h"
#include "Actuation/Components/BatteryComponent.h"
#include "Actuation/DCMotorModel.h"
#include "Telemetry/SliceProfileStats.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include <unordered_set>
#include <unordered_set>
#include "Utils/Log.h"

#include <iostream>
#include <algorithm>
#include <cmath>

namespace
{
    /**
     * @brief Helper to instantiate a DCMotorModel from a Schema motorPreset string.
     */
    FRCBananaSim::Actuation::DCMotorModel CreateMotorFromPreset(const std::string& preset,
        double gearRatio,
        double efficiency,
        const FRCBananaSim::Robot::Schema::CustomMotorSpec* customSpec = nullptr)
    {
        using namespace FRCBananaSim::Actuation;
        if ((preset == "Custom" || preset == "custom") && customSpec != nullptr)
        {
            const double freeSpeedRadS = customSpec->freeSpeedRpm * (6.28318530717958647692 / 60.0);
            constexpr double defaultRotorInertiaKgm2 = 2.5e-5;
            return DCMotorModel(
                customSpec->nominalVoltageV,
                customSpec->stallTorqueNm,
                customSpec->stallCurrentA,
                freeSpeedRadS,
                customSpec->freeCurrentA,
                defaultRotorInertiaKgm2,
                gearRatio,
                efficiency);
        }
        if (preset == "KrakenX60FOC") return DCMotorModel::KrakenX60FOC(gearRatio, efficiency);
        if (preset == "KrakenX44")    return DCMotorModel::KrakenX44(gearRatio, efficiency);
        if (preset == "KrakenX44FOC") return DCMotorModel::KrakenX44FOC(gearRatio, efficiency);
        if (preset == "Falcon500")   return DCMotorModel::Falcon500(gearRatio, efficiency);
        if (preset == "NEO1" || preset == "NEO") return DCMotorModel::NEO1(gearRatio, efficiency);
        if (preset == "NEO2")        return DCMotorModel::NEO2(gearRatio, efficiency);
        if (preset == "NEO550")      return DCMotorModel::NEO550(gearRatio, efficiency);
        if (preset == "NEOVortex" || preset == "NEO_Vortex") return DCMotorModel::NEOVortex(gearRatio, efficiency);
        if (preset == "Minion")      return DCMotorModel::Minion(gearRatio, efficiency);
        if (preset == "GoBilda5202") return DCMotorModel::GoBilda5202(gearRatio, efficiency);
        if (preset != "KrakenX60")
            SIM_LOG_WARN("Unknown motor preset '" + preset + "'; using KrakenX60. Fix the sidecar preset.");
        return DCMotorModel::KrakenX60(gearRatio, efficiency);
    }

    /**
     * @brief Resolves the effective parent link name for a CAD joint, honoring explicit jointOverrides
     *        first, then sidecar mechanism parentLink overrides.
     */
    std::string ResolveEffectiveJointParentLink(
        const FRCBananaSim::Robot::Schema::JointDefinition& joint,
        const FRCBananaSim::Robot::Schema::RobotSidecar& sidecar,
        const std::unordered_map<std::string, FRCBananaSim::Core::ECS::Core::Entity>& linkEntities)
    {
        if (const auto* ov = sidecar.FindJointOverride(joint.name))
        {
            if (!ov->parentLink.empty() &&
                ov->parentLink != joint.childLink &&
                linkEntities.find(ov->parentLink) != linkEntities.end())
            {
                return ov->parentLink;
            }
        }

        const FRCBananaSim::Robot::Schema::MechanismConfig* fallbackMatch = nullptr;
        for (const auto& mech : sidecar.mechanisms)
        {
            if (mech.role == "differential" || mech.targetJoint != joint.name || mech.parentLink.empty())
            {
                continue;
            }
            if (mech.parentLink == joint.childLink || linkEntities.find(mech.parentLink) == linkEntities.end())
            {
                continue;
            }

            const bool isArticulated = (mech.role == "arm" || mech.role == "hood" || mech.role == "wrist" ||
                                        mech.role == "turret" || mech.role == "elevator" ||
                                        mech.role == "four_bar");
            if (isArticulated)
            {
                return mech.parentLink;
            }
            if (!fallbackMatch)
            {
                fallbackMatch = &mech;
            }
        }
        return fallbackMatch ? fallbackMatch->parentLink : joint.parentLink;
    }

    /**
     * @brief Returns true if a flywheel/intake mechanism owns this joint's child link kinematically as visualLink.
     */
    bool IsFlywheelVisualLinkJoint(
        const FRCBananaSim::Robot::Schema::JointDefinition& joint,
        const FRCBananaSim::Robot::Schema::RobotSidecar& sidecar)
    {
        for (const auto& mech : sidecar.mechanisms)
        {
            if ((mech.role == "flywheel" || mech.role == "intake") &&
                !mech.visualLink.empty() &&
                mech.visualLink == joint.childLink)
            {
                return true;
            }
        }
        return false;
    }
}

namespace FRCBananaSim::Robot
{
    RobotAssembler::RobotAssembler(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt)
        : scene(scene),
        joltContext(jolt)
    {}

    RobotAssembler::~RobotAssembler()
    {}

    AssembledRobot RobotAssembler::Assemble(const Schema::RobotManifest& manifest,
        const Schema::RobotSidecar& sidecar,
        const Schema::MaterialLibrary& materials,
        const glm::vec3& worldSpawnPosition,
        const glm::quat& worldSpawnOrientation,
        const Calibration::CalibrationOverlay* calibration,
        const Calibration::CalibrationSourceHashes* baseSourceHashes,
        Physics::Systems::PhysicsSystem* externalPhysicsSystem,
        uint32_t robotSlotIndex,
        Interaction::Systems::FlightAerodynamicsSystem* externalFlightAeroSystem,
        const AssembleOptions& options)
    {
        SIM_PROFILE_SCOPE("RobotAssembler::Assemble");

        const Calibration::CalibrationSourceHashes computedHashes =
            (calibration && !calibration->IsEmpty() && !baseSourceHashes)
                ? Calibration::CalibrationOverlay::ComputeSourceHashes(manifest, sidecar, materials)
                : Calibration::CalibrationSourceHashes{};
        const Calibration::CalibrationSourceHashes& effSourceHashes =
            baseSourceHashes ? *baseSourceHashes : computedHashes;

        Schema::MaterialLibrary effMaterials = materials;
        if (calibration && !calibration->IsEmpty())
        {
            calibration->ApplyToMaterialLibrary(effMaterials, effSourceHashes);
        }
        if (joltContext)
        {
            joltContext->SetMaterialLibrary(effMaterials);
        }

        AssembledRobot result;
        result.robotName = manifest.robotName;
        result.scene = &scene;
        result.slotIndex = robotSlotIndex;

        if (!sidecar.swerve.modules.empty() &&
            sidecar.swerve.modules.size() != Control::SWERVE_MODULE_COUNT)
        {
            result.isSuccess = false;
            result.errorMessage = "Swerve module count must be 0 or 4 (explicit product constraint), got " +
                std::to_string(sidecar.swerve.modules.size());
            return result;
        }
        // Single validated slot allocation; fail before spawning anything.
        auto builtMap = DeviceSlotMap::Build(sidecar);
        // Surface slot-map warnings in production (includes the non-X60
        // TalonFX preset warning); previously only the test-only
        // ConfigureFromSidecar path printed them and assembly dropped them.
        for (const auto& warning : builtMap.warnings)
            SIM_LOG_WARN(warning);
        if (!builtMap.ok())
        {
            result.isSuccess = false;
            result.errorMessage = "DeviceSlotMap validation failed:";
            for (const auto& e : builtMap.errors) result.errorMessage += "\n - " + e;
            return result;
        }
        // Explicit rollers are the only roller path. The effective list is
        // the top-level sidecar.rollers plus any declared mechanism roller
        // geometry materialized by ResolveDeclaredRollers (already applied
        // by the loader migration; re-resolving here covers sidecars built
        // in memory and is idempotent). Validate up front; a flywheel/intake
        // mechanism with neither form of declaration gets a clear warning
        // and no roller.
        const Schema::DeclaredRollerResolution declaredRollers =
            Schema::ResolveDeclaredRollers(sidecar);
        for (const auto& warning : declaredRollers.warnings)
            SIM_LOG_WARN(warning);
        for (const auto& name : declaredRollers.generatedNames)
            SIM_LOG_WARN("Materialized declared mechanism roller '" + name +
                "' as an explicit roller from its mechanism roller fields.");
        {
            std::unordered_set<std::string> mechsWithRollers;
            std::unordered_set<std::string> rollerNames;
            for (const auto& r : declaredRollers.rollers)
            {
                std::string problem;
                if (r.name.empty()) problem = "roller with empty name";
                else if (!rollerNames.insert(r.name).second)
                    problem = "duplicate roller name '" + r.name + "'";
                else if (!sidecar.FindMechanism(r.mechanism))
                    problem = "roller '" + r.name + "' drives unknown mechanism '" + r.mechanism + "'";
                else if (r.radiusM <= 0.001 || r.lengthM <= 0.001)
                    problem = "roller '" + r.name + "' needs explicit radius_m/length_m > 0";
                else if (glm::length(r.axisLocal) < 1e-6)
                    problem = "roller '" + r.name + "' needs a non-zero axisLocal";
                else if (r.surface.empty())
                    problem = "roller '" + r.name + "' needs an explicit surface";
                else if (!r.rigid && r.complianceK <= 0.0)
                    problem = "roller '" + r.name + "' needs complianceK > 0 (or rigid=true)";
                else if (r.speedRatio <= 0.0)
                    problem = "roller '" + r.name + "' needs speedRatio > 0";
                else if (r.maxDiameterExpansionM < 0.0 || r.maxDiameterExpansionM > 0.15)
                    problem = "roller '" + r.name + "' needs maxDiameterExpansion_m in [0, 0.15]";
                else if (r.expansionRefRpm < 0.0)
                    problem = "roller '" + r.name + "' needs expansionRefRpm >= 0";
                else if (r.coreRadiusM < 0.0 || (r.coreRadiusM > 0.0 && r.coreRadiusM >= r.radiusM - 0.001))
                    problem = "roller '" + r.name + "' needs coreRadius_m in [0, radius_m)";
                if (!problem.empty())
                {
                    result.isSuccess = false;
                    result.errorMessage = "Explicit roller validation failed: " + problem;
                    return result;
                }
                mechsWithRollers.insert(r.mechanism);
            }
            for (const auto& mech : sidecar.mechanisms)
            {
                if ((mech.role == "flywheel" || mech.role == "intake") &&
                    mechsWithRollers.find(mech.name) == mechsWithRollers.end())
                {
                    SIM_LOG_WARN("Mechanism '" + mech.name + "' (" + mech.role +
                        ") has no explicit roller in sidecar.rollers and no complete "
                        "declared roller geometry (rollerRadius_m/rollerLength_m); no "
                        "roller contact will be simulated for it.");
                }
            }
        }
        // Nets validate up front like rollers, so an in-memory sidecar
        // (configurator) fails before anything spawns, same as a bad file.
        {
            std::vector<std::string> netErrors;
            std::unordered_set<std::string> netNames;
            for (const auto& net : sidecar.nets)
            {
                Schema::ValidateNetConfig(net, manifest, netErrors);
                if (!net.name.empty() && !netNames.insert(net.name).second)
                    netErrors.push_back("Duplicate net name: '" + net.name + "'");
            }
            if (!netErrors.empty())
            {
                result.isSuccess = false;
                result.errorMessage = "Net validation failed:";
                for (const auto& e : netErrors) result.errorMessage += "\n - " + e;
                return result;
            }
        }
        result.deviceSlotMap = *builtMap.map;
        const std::vector<Core::ECS::Core::Entity> preExistingEntities = scene.GetEntities();

        // 1. Spawn Battery Component Entity (apply non-stale calibrated electrical overrides if present)
        const Schema::ElectricalConfig effElectrical = (calibration && !calibration->IsEmpty())
            ? calibration->ResolveElectrical(sidecar.electrical, effSourceHashes)
            : sidecar.electrical;

        result.batteryEntity = scene.CreateEntity();
        Actuation::Components::BatteryComponent batteryComp;
        batteryComp.bus = std::make_shared<Actuation::BatteryBus>(Actuation::BatteryModel(
            effElectrical.openCircuitVoltageV,
            effElectrical.internalResistanceOhm,
            effElectrical.quiescentCurrentA,
            60.0,
            40.0,
            effElectrical.brownoutWarningV,
            effElectrical.brownoutShutoffV,
            effElectrical.brownoutRecoveryV
        ));
        scene.AddComponent(result.batteryEntity, batteryComp);

        // 2. Compute Initial World Poses for All Links from Kinematic Joint Tree
        struct LinkPose
        {
            glm::vec3 worldPos{ 0.0f };
            glm::quat worldRot{ 1.0f, 0.0f, 0.0f, 0.0f };
        };
        std::unordered_map<std::string, LinkPose> linkPoses;

        std::string rootLinkName = "base_link";
        for (const auto& link : manifest.links)
        {
            if (link.isRoot)
            {
                rootLinkName = link.name;
                break;
            }
        }
        linkPoses[rootLinkName] = { worldSpawnPosition, worldSpawnOrientation };

        bool expanded = true;
        while (expanded)
        {
            expanded = false;
            for (const auto& joint : manifest.joints)
            {
                const auto* ov = sidecar.FindJointOverride(joint.name);
                const bool useOverrideOrigin = (ov && ov->hasOriginOverride);
                const std::string& treeParent = (useOverrideOrigin && !ov->parentLink.empty() && ov->parentLink != joint.childLink)
                    ? ov->parentLink
                    : joint.parentLink;
                const glm::dvec3& treeOriginM = useOverrideOrigin ? ov->originM : joint.originM;

                auto pIt = linkPoses.find(treeParent);
                if (pIt != linkPoses.end() && linkPoses.find(joint.childLink) == linkPoses.end())
                {
                    glm::vec3 originEngine = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(treeOriginM));
                    glm::vec3 childWorldPos = pIt->second.worldPos + (pIt->second.worldRot * originEngine);
                    glm::quat childWorldRot = pIt->second.worldRot;
                    linkPoses[joint.childLink] = { childWorldPos, childWorldRot };
                    expanded = true;
                }
            }
        }

        // Attach visual links of flywheels/intakes to their parent links
        for (const auto& mech : sidecar.mechanisms)
        {
            if ((mech.role == "flywheel" || mech.role == "intake") && !mech.visualLink.empty() && !mech.parentLink.empty())
            {
                auto pIt = linkPoses.find(mech.parentLink);
                if (pIt != linkPoses.end() && linkPoses.find(mech.visualLink) == linkPoses.end())
                {
                    glm::vec3 jointOrigin(0.0f);
                    if (!mech.targetJoint.empty())
                    {
                        for (const auto& j : manifest.joints)
                        {
                            if (j.name == mech.targetJoint)
                            {
                                jointOrigin = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(
                                    glm::vec3(sidecar.GetEffectiveJointOrigin(j.name, manifest)));
                                break;
                            }
                        }
                    }
                    else if (!mech.visualLink.empty())
                    {
                        for (const auto& j : manifest.joints)
                        {
                            if (j.childLink == mech.visualLink)
                            {
                                jointOrigin = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(j.originM));
                                break;
                            }
                        }
                    }

                    glm::vec3 userOffset(0.0f);
                    if (glm::length(mech.mountOffsetM) > 1e-6)
                    {
                        userOffset = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(mech.mountOffsetM));
                    }
                    glm::vec3 mountOffset = jointOrigin + userOffset;
                    linkPoses[mech.visualLink] = {
                        pIt->second.worldPos + (pIt->second.worldRot * mountOffset),
                        pIt->second.worldRot
                    };
                }
            }
        }

        for (const auto& link : manifest.links)
        {
            if (linkPoses.find(link.name) == linkPoses.end())
            {
                SIM_LOG_WARN("Link '" + link.name +
                    "' is not reachable from the root joint tree; placing it at the spawn pose.");
                linkPoses[link.name] = { worldSpawnPosition, worldSpawnOrientation };
            }
        }

        // 3. Spawn Links (RigidBodies, Transforms, Colliders)
        uint32_t linkSubGroupIndex = 1;
        for (const auto& link : manifest.links)
        {
            Core::ECS::Core::Entity linkEntity = scene.CreateEntity();
            result.linkEntities[link.name] = linkEntity;
            if (!link.visualMesh.empty())
            {
                result.linkVisualMeshes[link.name] = link.visualMesh;
            }

            if (link.isRoot)
            {
                result.rootLinkEntity = linkEntity;
                result.chassisEntity = linkEntity;
            }

            const auto& pose = linkPoses[link.name];
            glm::vec3 worldPos = pose.worldPos;
            glm::quat worldRot = pose.worldRot;

            Core::ECS::Components::TransformComponent tc;
            tc.position = worldPos;
            tc.rotation = worldRot;
            tc.scale = glm::vec3(1.0f);
            scene.AddComponent(linkEntity, tc);

            Core::ECS::Components::WorldTransformComponent wt;
            wt.worldPosition = worldPos;
            wt.worldRotation = worldRot;
            wt.worldScale = glm::vec3(1.0f);
            scene.AddComponent(linkEntity, wt);

            // Add Physical RigidBodyComponent
            Physics::Components::RigidBodyComponent rb;
            // Only the chassis root is a Jolt dynamic/kinematic handoff body.
            // Mechanism links are kinematic colliders placed by forward
            // kinematics from ODE mechanism state; Jolt never drives them.
            rb.motionType = (link.isRoot && !options.pinRootKinematic)
                ? Physics::Components::BodyMotionType::Dynamic
                : Physics::Components::BodyMotionType::Kinematic;
            rb.useMutableCompound = link.isRoot;
            rb.isKinematicTracker = !link.isRoot;

            double effectiveMass = link.massKg;
            bool hasCustomOverride = false;
            if (sidecar.massReconciliation.enabled)
            {
                auto oIt = sidecar.massReconciliation.linkMassOverrides.find(link.name);
                if (oIt != sidecar.massReconciliation.linkMassOverrides.end() && oIt->second > 0.0)
                {
                    effectiveMass = oIt->second;
                    hasCustomOverride = true;
                }
                else if (sidecar.massReconciliation.linkMassMultiplier > 0.0)
                {
                    effectiveMass *= sidecar.massReconciliation.linkMassMultiplier;
                }
            }

            rb.debugKind = link.isRoot
                ? Physics::ContactDiag::BodyKind::Chassis
                : Physics::ContactDiag::BodyKind::RobotLink;
            rb.debugName = link.name;
            rb.mass = static_cast<float>(effectiveMass);
            rb.collisionGroupID = 1 + robotSlotIndex; // Per-robot group: self-collisions disabled, robot-to-robot collisions active
            rb.collisionSubGroupID = linkSubGroupIndex++;

            rb.allowSleeping = false;
            rb.gravityFactor = 0.0f; // Analytic drivetrain and mechanism solvers own gravity

            // Inertia tensor calculation
            glm::dmat3 inertiaNWU(0.0);
            bool hasInertia = link.inertiaTensor.IsPositiveDefinite();
            if (hasInertia)
            {
                inertiaNWU = link.inertiaTensor.ToMatrix();
                if (hasCustomOverride && link.massKg > 0.0)
                {
                    inertiaNWU *= (effectiveMass / link.massKg);
                }
                else if (sidecar.massReconciliation.enabled && sidecar.massReconciliation.linkMassMultiplier > 0.0)
                {
                    inertiaNWU *= sidecar.massReconciliation.linkMassMultiplier;
                }
            }

            glm::dvec3 linkComNWU = link.centerOfMassM;

            // Check for unmodeled ballast injection onto target link (defaulting to root chassis if empty)
            bool isBallastTarget = false;
            if (sidecar.massReconciliation.enabled && sidecar.massReconciliation.unmodeledBallast.massKg > 0.0)
            {
                const auto& target = sidecar.massReconciliation.unmodeledBallast.targetLink;
                if ((target.empty() && link.isRoot) || target == link.name)
                {
                    isBallastTarget = true;
                }
            }

            if (isBallastTarget)
            {
                const double mOld = effectiveMass;
                const glm::dvec3 oldComNWU = linkComNWU;
                double mBallast = sidecar.massReconciliation.unmodeledBallast.massKg;
                glm::dvec3 rBallastNWU = sidecar.massReconciliation.unmodeledBallast.offsetM;

                // Reconcile center of mass: c_new = (m0 * c0 + mb * rb) / (m0 + mb)
                double totalMass = mOld + mBallast;
                if (totalMass > 1e-9)
                {
                    linkComNWU = (mOld * oldComNWU + mBallast * rBallastNWU) / totalMass;
                }
                effectiveMass = totalMass;
                rb.mass = static_cast<float>(effectiveMass);

                // Shift existing link inertia from oldComNWU to new linkComNWU and add
                // ballast parallel-axis contribution about new linkComNWU.
                auto parallelAxis = [](double m, const glm::dvec3& d) -> glm::dmat3
                {
                    const double dSq = glm::dot(d, d);
                    return glm::dmat3(
                        m * (dSq - d.x * d.x), m * (-d.x * d.y), m * (-d.x * d.z),
                        m * (-d.y * d.x), m * (dSq - d.y * d.y), m * (-d.y * d.z),
                        m * (-d.z * d.x), m * (-d.z * d.y), m * (dSq - d.z * d.z)
                    );
                };
                if (hasInertia && mOld > 1e-9)
                {
                    inertiaNWU += parallelAxis(mOld, oldComNWU - linkComNWU);
                }
                inertiaNWU += parallelAxis(mBallast, rBallastNWU - linkComNWU);
                hasInertia = true;
            }

            // Check for bumper mass injection onto target link (defaulting to root chassis if empty)
            bool isBumperTarget = false;
            if (sidecar.bumpers.enabled && sidecar.bumpers.massKg > 0.0)
            {
                const auto& target = sidecar.bumpers.targetLink;
                if ((target.empty() && link.isRoot) || target == link.name)
                {
                    isBumperTarget = true;
                }
            }

            if (isBumperTarget)
            {
                const double mOld = effectiveMass;
                const glm::dvec3 oldComNWU = linkComNWU;
                double mBumper = sidecar.bumpers.massKg;
                glm::dvec3 rBumperNWU = Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(sidecar.bumpers.offsetM);

                double totalMass = mOld + mBumper;
                if (totalMass > 1e-9)
                {
                    linkComNWU = (mOld * oldComNWU + mBumper * rBumperNWU) / totalMass;
                }
                effectiveMass = totalMass;
                rb.mass = static_cast<float>(effectiveMass);

                // Rotational inertia of the bumper bounding cuboid in Robot frame (+X Right, +Y Up, +Z Front)
                double lx = std::max(0.1, sidecar.bumpers.widthM);   // Width across X
                double ly = std::max(0.05, sidecar.bumpers.heightM); // Height across Y
                double lz = std::max(0.1, sidecar.bumpers.lengthM);  // Length across Z
                glm::dmat3 iBumperBodyRobot(0.0);
                iBumperBodyRobot[0][0] = (mBumper / 12.0) * (ly * ly + lz * lz);
                iBumperBodyRobot[1][1] = (mBumper / 12.0) * (lx * lx + lz * lz);
                iBumperBodyRobot[2][2] = (mBumper / 12.0) * (lx * lx + ly * ly);

                glm::dmat3 iBumperBodyNWU = Schema::RobotSchemaLoader::ConvertRobotFrameInertiaToNWU(iBumperBodyRobot);

                // Shift existing link inertia from oldComNWU to new linkComNWU and add
                // bumper parallel-axis contribution about new linkComNWU.
                auto parallelAxis = [](double m, const glm::dvec3& d) -> glm::dmat3
                {
                    const double dSq = glm::dot(d, d);
                    return glm::dmat3(
                        m * (dSq - d.x * d.x), m * (-d.x * d.y), m * (-d.x * d.z),
                        m * (-d.y * d.x), m * (dSq - d.y * d.y), m * (-d.y * d.z),
                        m * (-d.z * d.x), m * (-d.z * d.y), m * (dSq - d.z * d.z)
                    );
                };
                if (hasInertia && mOld > 1e-9)
                {
                    inertiaNWU += parallelAxis(mOld, oldComNWU - linkComNWU);
                }
                inertiaNWU += (iBumperBodyNWU + parallelAxis(mBumper, rBumperNWU - linkComNWU));
                hasInertia = true;
            }

            if (hasInertia)
            {
                glm::dmat3 inertiaEngine = Schema::RobotSchemaLoader::ConvertNWUInertiaToEngine(inertiaNWU);
                rb.hasCustomInertia = true;
                rb.inertiaTensor = glm::mat3(inertiaEngine);
            }

            // Set decoupled center of mass in Engine frame
            rb.hasCustomCenterOfMass = true;
            rb.centerOfMassOffset = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(linkComNWU));

            rb.materialName = link.material;
            const auto* mat = effMaterials.GetMaterial(link.material);
            if (mat)
            {
                rb.friction = static_cast<float>(mat->friction);
                rb.restitution = static_cast<float>(mat->restitution);
            }

            // Prepare colliders list, optionally injecting virtual bumper colliders
            std::vector<Schema::ColliderDefinition> effectiveColliders;
            bool isBumperColliderTarget = false;
            if (sidecar.bumpers.enabled)
            {
                const auto& target = sidecar.bumpers.targetLink;
                if ((target.empty() && link.isRoot) || target == link.name)
                {
                    isBumperColliderTarget = true;
                }
            }

            const Schema::CollisionOverrideConfig* colOverride = nullptr;
            for (const auto& co : sidecar.collisionOverrides)
            {
                if (co.link == link.name)
                {
                    colOverride = &co;
                    break;
                }
            }

            for (const auto& cDef : link.colliders)
            {
                // Check if removed via manifestOverrides (sidecar.json)
                if (sidecar.manifestOverrides.IsColliderRemoved(link.name, cDef.name))
                {
                    continue;
                }

                // If virtual bumpers are enabled on this target, ignore any existing CAD bumper colliders
                if (isBumperColliderTarget &&
                    (cDef.HasRoleFlag("bumper") ||
                     cDef.material == "bumper_fabric"))
                {
                    continue;
                }

                if (colOverride)
                {
                    // custom_proxy/manual: sidecar extra colliders replace
                    // the manifest CAD colliders entirely; none: no
                    // collision at all. Both skip every manifest collider.
                    if (!Schema::CollisionModeUsesManifestColliders(colOverride->mode))
                    {
                        continue;
                    }

                    bool excluded = false;
                    for (const auto& eb : colOverride->excludeBodies)
                    {
                        if (cDef.name.find(eb) != std::string::npos)
                        {
                            excluded = true;
                            break;
                        }
                    }
                    if (excluded) continue;
                }

                // Check if modified via manifestOverrides (sidecar.json)
                const auto* modCol = sidecar.manifestOverrides.FindModifiedCollider(link.name, cDef.name);
                if (modCol)
                {
                    effectiveColliders.push_back(*modCol);
                }
                else
                {
                    effectiveColliders.push_back(cDef);
                }
            }

            if (colOverride && Schema::CollisionModeUsesExtraColliders(colOverride->mode))
            {
                for (const auto& extraCol : colOverride->extra)
                {
                    effectiveColliders.push_back(extraCol);
                }
            }

            if (isBumperColliderTarget)
            {
                const auto& b = sidecar.bumpers;
                std::string bMat = b.material.empty() ? "bumper_fabric" : b.material;

                auto addBumperBoxEngine = [&](const std::string& nameSuffix, const glm::dvec3& originRob, const glm::dvec3& dimsRob)
                {
                    Schema::ColliderDefinition def;
                    def.name = "bumper_" + nameSuffix;
                    def.type = "box";
                    def.originM = Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(originRob);
                    def.dimensionsM = glm::abs(Schema::RobotSchemaLoader::ConvertRobotFrameToNWU(dimsRob));
                    def.material = bMat;
                    def.roles = { "bumper" };
                    effectiveColliders.push_back(def);
                };

                if (b.shape == "box")
                {
                    addBumperBoxEngine("solid_box", b.offsetM, glm::dvec3(b.widthM, b.heightM, b.lengthM));
                }
                else if (b.shape == "perimeter")
                {
                    // Front (+Z)
                    addBumperBoxEngine("front",
                        glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                        glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                    // Back (-Z)
                    addBumperBoxEngine("back",
                        glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                        glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                    // Left (-X)
                    double sideLen = std::max(0.01, b.lengthM - 2.0 * b.thicknessM);
                    addBumperBoxEngine("left",
                        glm::dvec3(b.offsetM.x - b.widthM * 0.5 + b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                        glm::dvec3(b.thicknessM, b.heightM, sideLen));
                    // Right (+X)
                    addBumperBoxEngine("right",
                        glm::dvec3(b.offsetM.x + b.widthM * 0.5 - b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                        glm::dvec3(b.thicknessM, b.heightM, sideLen));
                }
                else if (b.shape == "u_shape" || b.shape == "u_shape_front")
                {
                    // Back (-Z)
                    addBumperBoxEngine("back",
                        glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                        glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                    // Left (-X)
                    double sideLen = std::max(0.01, b.lengthM - 2.0 * b.thicknessM);
                    addBumperBoxEngine("left",
                        glm::dvec3(b.offsetM.x - b.widthM * 0.5 + b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                        glm::dvec3(b.thicknessM, b.heightM, sideLen));
                    // Right (+X)
                    addBumperBoxEngine("right",
                        glm::dvec3(b.offsetM.x + b.widthM * 0.5 - b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                        glm::dvec3(b.thicknessM, b.heightM, sideLen));
                    // Front corners if cutout is narrower than the inside width
                    double innerWidth = b.widthM - 2.0 * b.thicknessM;
                    if (b.cutoutWidthM < innerWidth && innerWidth > 0.02)
                    {
                        double cornerW = (innerWidth - b.cutoutWidthM) * 0.5 + b.thicknessM;
                        // Front-Left (-X, +Z)
                        addBumperBoxEngine("front_left",
                            glm::dvec3(b.offsetM.x - (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                            glm::dvec3(cornerW, b.heightM, b.thicknessM));
                        // Front-Right (+X, +Z)
                        addBumperBoxEngine("front_right",
                            glm::dvec3(b.offsetM.x + (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                            glm::dvec3(cornerW, b.heightM, b.thicknessM));
                    }
                }
                else if (b.shape == "u_shape_rear" || b.shape == "u_shape_back")
                {
                    // Front (+Z)
                    addBumperBoxEngine("front",
                        glm::dvec3(b.offsetM.x, b.offsetM.y, b.offsetM.z + b.lengthM * 0.5 - b.thicknessM * 0.5),
                        glm::dvec3(b.widthM, b.heightM, b.thicknessM));
                    // Left (-X)
                    double sideLen = std::max(0.01, b.lengthM - 2.0 * b.thicknessM);
                    addBumperBoxEngine("left",
                        glm::dvec3(b.offsetM.x - b.widthM * 0.5 + b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                        glm::dvec3(b.thicknessM, b.heightM, sideLen));
                    // Right (+X)
                    addBumperBoxEngine("right",
                        glm::dvec3(b.offsetM.x + b.widthM * 0.5 - b.thicknessM * 0.5, b.offsetM.y, b.offsetM.z),
                        glm::dvec3(b.thicknessM, b.heightM, sideLen));
                    // Rear corners if cutout is narrower than the inside width
                    double innerWidth = b.widthM - 2.0 * b.thicknessM;
                    if (b.cutoutWidthM < innerWidth && innerWidth > 0.02)
                    {
                        double cornerW = (innerWidth - b.cutoutWidthM) * 0.5 + b.thicknessM;
                        // Back-Left (-X, -Z)
                        addBumperBoxEngine("back_left",
                            glm::dvec3(b.offsetM.x - (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                            glm::dvec3(cornerW, b.heightM, b.thicknessM));
                        // Back-Right (+X, -Z)
                        addBumperBoxEngine("back_right",
                            glm::dvec3(b.offsetM.x + (b.widthM - cornerW) * 0.5, b.offsetM.y, b.offsetM.z - b.lengthM * 0.5 + b.thicknessM * 0.5),
                            glm::dvec3(cornerW, b.heightM, b.thicknessM));
                    }
                }
            }

            // If this link has no physical colliders (e.g. internal shafts, sprockets, visual-only linkages),
            // flag its rigid body as a sensor so it does not generate ghost collision impulses with the ground or game pieces.
            if (effectiveColliders.empty())
            {
                rb.isSensor = true;
            }
            else
            {
                rb.isSensor = false;
            }

            scene.AddComponent(linkEntity, rb);

            // Add Colliders if defined (Primary + Sub-colliders for Compound Shape)
            if (!effectiveColliders.empty())
            {
                Physics::Components::ColliderComponent col;

                auto populateColliderDef = [&effMaterials, &link](const Schema::ColliderDefinition& def,
                                              Physics::Components::ColliderShape& outShape,
                                              glm::vec3& outBoxHalfExtents,
                                              float& outRadius,
                                              float& outHalfHeight,
                                              std::vector<glm::vec3>& outHullPoints,
                                              float& outArcRadius,
                                              float& outArcSweepAngleDeg,
                                              float& outArcStartAngleDeg,
                                              float& outArcWidth,
                                              float& outArcThickness,
                                              glm::vec3& outArcAxis,
                                              float& outArcFriction,
                                              float& outArcRestitution,
                                              uint32_t& outRoleFlags,
                                              std::string& outMaterial,
                                              glm::vec3& outOffset,
                                              glm::quat& outRot)
                {
                    uint32_t parsedFlags = Physics::Components::ColliderRoleFlags::None;
                    for (const auto& flagToken : def.GetNormalizedFlags())
                    {
                        parsedFlags |= Physics::Components::StringToColliderRoleFlag(flagToken);
                    }
                    outRoleFlags = parsedFlags;
                    outMaterial = def.material;
                    const auto* colMat = !def.material.empty()
                        ? effMaterials.GetMaterial(def.material)
                        : effMaterials.GetMaterial(link.material);
                    if (!def.material.empty())
                    {
                        const auto pairProps = effMaterials.ResolveContactProperties(def.material, "game_piece_foam");
                        outArcFriction = static_cast<float>(pairProps.dynamicFriction);
                        outArcRestitution = static_cast<float>(pairProps.restitution);
                    }
                    else
                    {
                        outArcFriction = colMat ? static_cast<float>(colMat->friction) : -1.0f;
                        outArcRestitution = colMat ? static_cast<float>(colMat->restitution) : -1.0f;
                    }
                    outHullPoints.clear();
                    outArcRadius = 0.0f;
                    outArcSweepAngleDeg = 0.0f;
                    outArcStartAngleDeg = 0.0f;
                    outArcWidth = 0.0f;
                    outArcThickness = 0.00635f;
                    outArcAxis = glm::vec3(0.0f, 1.0f, 0.0f);

                    if (def.type == "sphere")
                    {
                        outShape = Physics::Components::ColliderShape::Sphere;
                        outRadius = static_cast<float>(def.dimensionsM.x);
                    }
                    else if (def.type == "cylinder")
                    {
                        outShape = Physics::Components::ColliderShape::Cylinder;
                        outRadius = static_cast<float>(def.dimensionsM.x);
                        outHalfHeight = static_cast<float>(def.dimensionsM.y * 0.5);
                    }
                    else if (def.type == "capsule")
                    {
                        outShape = Physics::Components::ColliderShape::Capsule;
                        outRadius = static_cast<float>(def.dimensionsM.x);
                        outHalfHeight = static_cast<float>(def.dimensionsM.y * 0.5);
                    }
                    else if (def.type == "convex_hull")
                    {
                        outShape = Physics::Components::ColliderShape::ConvexHull;
                        outHullPoints.reserve(def.pointsM.size());
                        for (const auto& pt : def.pointsM)
                        {
                            outHullPoints.push_back(Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(pt)));
                        }
                    }
                    else if (def.type == "arc_ramp")
                    {
                        outShape = Physics::Components::ColliderShape::ArcRamp;
                        outArcRadius = static_cast<float>(def.radiusM > 0.0 ? def.radiusM : def.dimensionsM.x);
                        outArcSweepAngleDeg = static_cast<float>(def.sweepAngleDeg);
                        outArcStartAngleDeg = static_cast<float>(def.startAngleDeg);
                        outArcWidth = static_cast<float>(def.widthM > 0.0 ? def.widthM : def.dimensionsM.y);
                        outArcThickness = static_cast<float>(def.thicknessM > 0.0 ? def.thicknessM : 0.00635);

                        const bool isQuatIdentity = (std::abs(def.rotationQuat.w - 1.0) < 1e-4 &&
                                                     std::abs(def.rotationQuat.x) < 1e-4 &&
                                                     std::abs(def.rotationQuat.y) < 1e-4 &&
                                                     std::abs(def.rotationQuat.z) < 1e-4);
                        if (isQuatIdentity && glm::length(def.axis) > 1e-4)
                        {
                            outArcAxis = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(def.axis));
                        }
                        else
                        {
                            // When rotationQuat is non-identity (edited in Sidecar Configurator),
                            // rotationQuat encodes the full orientation from canonical local axis (+1, 0, 0).
                            outArcAxis = glm::vec3(1.0f, 0.0f, 0.0f);
                        }

                        outRadius = outArcRadius;
                        outBoxHalfExtents = glm::vec3(outArcRadius, outArcWidth * 0.5f, outArcRadius);
                    }
                    else
                    {
                        outShape = Physics::Components::ColliderShape::Box;
                        glm::vec3 dimsEngine = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(def.dimensionsM));
                        outBoxHalfExtents = glm::abs(dimsEngine) * 0.5f;
                    }

                    outOffset = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(def.originM));
                    outRot = glm::quat(Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(glm::dquat(def.rotationQuat)));

                    if (def.type == "cylinder" || def.type == "capsule")
                    {
                        // Jolt CylinderShape/CapsuleShape are aligned along
                        // local +Y. Align that axis to the authored NWU
                        // axis (default +Y NWU = left, which converts to
                        // engine +X); ignoring def.axis put every cylinder
                        // across the robot regardless of authoring.
                        glm::vec3 axisEngine = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(def.axis));
                        if (glm::length(axisEngine) < 1e-6f)
                        {
                            axisEngine = glm::vec3(1.0f, 0.0f, 0.0f);
                        }
                        const glm::vec3 targetAxis = glm::normalize(axisEngine);
                        const glm::vec3 fromAxis(0.0f, 1.0f, 0.0f);
                        const float cosAngle = glm::clamp(glm::dot(fromAxis, targetAxis), -1.0f, 1.0f);
                        glm::quat qBase(1.0f, 0.0f, 0.0f, 0.0f);
                        if (cosAngle < -0.9999f)
                        {
                            qBase = glm::angleAxis(3.14159265f, glm::vec3(1.0f, 0.0f, 0.0f));
                        }
                        else if (cosAngle < 0.9999f)
                        {
                            qBase = glm::angleAxis(std::acos(cosAngle),
                                glm::normalize(glm::cross(fromAxis, targetAxis)));
                        }
                        outRot = outRot * qBase;
                    }
                };

                // Populate primary collider
                populateColliderDef(
                    effectiveColliders[0],
                    col.shape,
                    col.boxHalfExtents,
                    col.radius,
                    col.halfHeight,
                    col.hullPoints,
                    col.arcRadius,
                    col.arcSweepAngleDeg,
                    col.arcStartAngleDeg,
                    col.arcWidth,
                    col.arcThickness,
                    col.arcAxis,
                    col.arcFriction,
                    col.arcRestitution,
                    col.roleFlags,
                    col.materialName,
                    col.localOffset,
                    col.localRotation
                );

                // Populate additional colliders as compound sub-colliders
                for (size_t i = 1; i < effectiveColliders.size(); ++i)
                {
                    Physics::Components::ColliderPrimitive sub;
                    populateColliderDef(
                        effectiveColliders[i],
                        sub.shape,
                        sub.boxHalfExtents,
                        sub.radius,
                        sub.halfHeight,
                        sub.hullPoints,
                        sub.arcRadius,
                        sub.arcSweepAngleDeg,
                        sub.arcStartAngleDeg,
                        sub.arcWidth,
                        sub.arcThickness,
                        sub.arcAxis,
                        sub.arcFriction,
                        sub.arcRestitution,
                        sub.roleFlags,
                        sub.materialName,
                        sub.localOffset,
                        sub.localRotation
                    );
                    col.subColliders.push_back(sub);
                }

                scene.AddComponent(linkEntity, col);
            }
        }

        // 4. Attach CompositeMassComponent to Chassis for Dynamic Parallel Axis Tracking
        if (result.chassisEntity != Core::ECS::Core::invalidEntity)
        {
            Mechanisms::Components::CompositeMassComponent compMass;
            compMass.chassisEntity = result.chassisEntity;
            for (const auto& [name, entity] : result.linkEntities)
            {
                if (entity != result.chassisEntity)
                {
                    compMass.mechanismLinks.push_back(entity);
                }
            }
            scene.AddComponent(result.chassisEntity, compMass);
        }

        // 5. Spawn Joints (Hinges, Sliders, Fixed)
        for (const auto& joint : manifest.joints)
        {
            Core::ECS::Core::Entity jointEntity = scene.CreateEntity();
            result.jointEntities[joint.name] = jointEntity;

            // FlywheelSystem kinematically drives visualLink transforms relative to mech.parentLink;
            // spawning a Jolt hinge on that same body fights spin/offset transforms.
            if (IsFlywheelVisualLinkJoint(joint, sidecar))
            {
                continue;
            }

            const std::string effectiveParentLink = ResolveEffectiveJointParentLink(joint, sidecar, result.linkEntities);
            auto pIt = result.linkEntities.find(effectiveParentLink);
            auto cIt = result.linkEntities.find(joint.childLink);

            if (pIt != result.linkEntities.end() && cIt != result.linkEntities.end())
            {
                Physics::Components::JointComponent jc;
                jc.parentEntity = pIt->second;
                jc.childEntity = cIt->second;

                Schema::JointLimitOverride effLimits = sidecar.GetEffectiveLimits(joint.name, manifest);

                // Use effective parent frame when an explicit sidecar origin_m override is active;
                // otherwise honor CAD rest frame origin authored in joint.parentLink.
                const std::string& anchorRefLink = effLimits.hasOriginOverride ? effectiveParentLink : joint.parentLink;
                const auto& anchorParentPose = linkPoses[anchorRefLink];
                const glm::dvec3& effectiveOriginNWU = effLimits.hasOriginOverride ? effLimits.originM : joint.originM;
                glm::vec3 axisEngine = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(joint.axis));
                glm::vec3 originEngine = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(effectiveOriginNWU));
                glm::vec3 worldAnchor = anchorParentPose.worldPos + (anchorParentPose.worldRot * originEngine);
                glm::vec3 worldAxis = glm::normalize(linkPoses[joint.parentLink].worldRot * axisEngine);

                if (joint.type == "revolute" || joint.type == "continuous")
                {
                    jc.type = Physics::Components::JointType::Hinge;
                    jc.SetWorldSpace(worldAnchor, worldAxis);
                    jc.hasLimits = effLimits.hasLimits;
                    if (effLimits.hasLimits)
                    {
                        jc.minLimit = static_cast<float>(effLimits.lower);
                        jc.maxLimit = static_cast<float>(effLimits.upper);
                    }
                }
                else if (joint.type == "prismatic")
                {
                    jc.type = Physics::Components::JointType::Slider;
                    float minL = static_cast<float>(effLimits.lower);
                    float maxL = static_cast<float>(effLimits.upper);
                    jc.SetWorldSpaceSlider(worldAnchor, worldAxis, minL, maxL);
                    jc.hasLimits = effLimits.hasLimits;
                }
                else if (joint.type == "fixed")
                {
                    jc.type = Physics::Components::JointType::Fixed;
                    jc.SetWorldSpace(worldAnchor, worldAxis);
                    jc.hasLimits = true;
                    jc.minLimit = 0.0f;
                    jc.maxLimit = 0.0f;
                }

                // Rest-pose capture for forward kinematics at spawn.
                // The CAD rest pose is q = 0 unless the joint limits
                // exclude 0 (e.g. a turret authored over [pi/2, 3pi/2]):
                // then the mechanism plant's hard stop forces q to the
                // nearest limit on its first step, so seed the joint
                // state and the FK rest position at that same limit.
                // Seeding q = 0 with restPosition = 0 left the plant to
                // snap q to the limit while FK rotated the link subtree
                // (q - restPosition) away from its CAD pose.
                // Hinges only: arm/differential plants enforce the joint
                // limits as hard stops; the elevator plant's stops are
                // its own height limits, not the slider joint limits.
                const float restQ = (jc.type == Physics::Components::JointType::Hinge &&
                        jc.hasLimits && jc.minLimit <= jc.maxLimit)
                    ? std::clamp(0.0f, jc.minLimit, jc.maxLimit)
                    : 0.0f;
                jc.SetState(restQ, 0.0);
                jc.restCaptured = true;
                jc.restParentPosition = linkPoses[effectiveParentLink].worldPos;
                jc.restParentRotation = linkPoses[effectiveParentLink].worldRot;
                jc.restChildPosition = linkPoses[joint.childLink].worldPos;
                jc.restChildRotation = linkPoses[joint.childLink].worldRot;
                jc.restAnchorWorld = worldAnchor;
                jc.restAxisWorld = worldAxis;
                jc.restPosition = restQ;

                scene.AddComponent(jointEntity, jc);
            }
        }

        // 6. Spawn Mechanisms (Elevators, Arms, Wrists, Flywheels, Intakes)
        for (size_t mechIndex = 0; mechIndex < sidecar.mechanisms.size(); ++mechIndex)
        {
            const auto& mech = sidecar.mechanisms[mechIndex];
            Core::ECS::Core::Entity mechEntity = scene.CreateEntity();
            result.mechanismEntities[mech.name] = mechEntity;
            const auto* mechAssign = result.deviceSlotMap->Mechanism(mechIndex);
            uint32_t mechSlot = mechAssign->motorSlots[0];

            if (mech.role == "elevator")
            {
                Mechanisms::Components::ElevatorComponent elev;
                elev.name = mech.name;
                elev.gearRatio = mech.gearRatio;
                elev.drumRadiusM = mech.drumRadiusM;
                elev.motorCount = static_cast<uint32_t>(mech.controllers.empty() ? 1 : mech.controllers.size());
                elev.coulombFrictionN = mech.coulombFriction;
                elev.viscousDampingNspm = mech.viscousDamping;
                elev.springPreloadForceN = mech.springAssist.forceN;
                elev.statorCurrentLimitA = mech.statorCurrentLimitA;
                elev.supplyCurrentLimitA = mech.supplyCurrentLimitA;
                elev.efficiency = mech.efficiency;
                elev.motorSlots = { mechSlot };
                elev.motorModel = CreateMotorFromPreset(mech.motorPreset, elev.gearRatio, elev.efficiency, &mech.customMotor);

                if (mech.actuatorType == "servo")
                {
                    elev.actuatorType = Mechanisms::Components::ActuatorType::Servo;
                    elev.pwmChannel = mech.servo.pwmChannel;
                    Actuation::ServoMode sMode = (mech.servo.mode == "continuous") ? Actuation::ServoMode::Continuous : Actuation::ServoMode::Positional;
                    elev.servoModel = Actuation::ServoModel::FromPreset(mech.servo.preset, sMode);

                    Actuation::Components::ServoComponent sc;
                                        sc.pwmChannel = elev.pwmChannel;
                    sc.servoModel = elev.servoModel;
                    scene.AddComponent(mechEntity, sc);
                }

                auto buildElevatorStage = [&](const std::string& jointName) -> Mechanisms::Components::ElevatorStageInfo
                {
                    Mechanisms::Components::ElevatorStageInfo stage;
                    auto jIt = result.jointEntities.find(jointName);
                    if (jIt != result.jointEntities.end())
                    {
                        stage.jointEntity = jIt->second;
                    }
                    const auto* jDef = manifest.FindJoint(jointName);
                    if (jDef)
                    {
                        auto lIt = result.linkEntities.find(jDef->childLink);
                        if (lIt != result.linkEntities.end())
                        {
                            stage.stageEntity = lIt->second;
                        }
                        const auto* lDef = manifest.FindLink(jDef->childLink);
                        if (lDef)
                        {
                            stage.stageMassKg = lDef->massKg;
                        }
                        Schema::JointLimitOverride effLimits = sidecar.GetEffectiveLimits(jDef->name, manifest);
                        if (effLimits.hasLimits)
                        {
                            stage.maxTravelM = effLimits.upper - effLimits.lower;
                        }
                    }
                    return stage;
                };

                const Schema::CouplingConfig* cascadeCoupling = nullptr;
                for (const auto& coup : sidecar.couplings)
                {
                    if (coup.type == "elevator_cascade" && !coup.cascadeStages.empty())
                    {
                        for (const auto& st : coup.cascadeStages)
                        {
                            if (st.joint == mech.targetJoint)
                            {
                                cascadeCoupling = &coup;
                                break;
                            }
                        }
                        if (cascadeCoupling) break;
                    }
                }

                if (cascadeCoupling)
                {
                    elev.riggingMode = Mechanisms::Components::ElevatorRiggingMode::Cascade;
                    for (const auto& st : cascadeCoupling->cascadeStages)
                    {
                        if (result.jointEntities.find(st.joint) != result.jointEntities.end())
                        {
                            elev.stages.push_back(buildElevatorStage(st.joint));
                        }
                    }
                }
                else
                {
                    auto jIt = result.jointEntities.find(mech.targetJoint);
                    if (jIt != result.jointEntities.end())
                    {
                        auto stage = buildElevatorStage(mech.targetJoint);
                        // Accumulate directly coupled child slider stage mass when not modeled as explicit cascade
                        const auto* jDef = manifest.FindJoint(mech.targetJoint);
                        if (jDef)
                        {
                            for (const auto& childJ : manifest.joints)
                            {
                                if (childJ.parentLink == jDef->childLink && childJ.type == "prismatic")
                                {
                                    const auto* childLDef = manifest.FindLink(childJ.childLink);
                                    if (childLDef) stage.stageMassKg += childLDef->massKg;
                                }
                            }
                        }
                        elev.stages.push_back(stage);
                    }
                }

                if (calibration && !calibration->IsEmpty())
                {
                    const std::string subKey = "mechanisms." + mech.name;
                    double calVal = 0.0;
                    if (calibration->TryGetValidSI(subKey, subKey + ".effectiveMassKg", effSourceHashes, calVal))
                        elev.effectiveMassOverrideKg = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".gravityScale", effSourceHashes, calVal))
                        elev.gravityScale = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".staticFrictionN", effSourceHashes, calVal))
                        elev.coulombFrictionN = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".viscousDampingNsPerM", effSourceHashes, calVal))
                        elev.viscousDampingNspm = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".drumRadiusM", effSourceHashes, calVal))
                        elev.drumRadiusM = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".springPreloadForceN", effSourceHashes, calVal))
                        elev.springPreloadForceN = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".efficiency", effSourceHashes, calVal))
                    {
                        elev.efficiency = calVal;
                        elev.motorModel = CreateMotorFromPreset(mech.motorPreset, elev.gearRatio, elev.efficiency, &mech.customMotor);
                    }
                }

                scene.AddComponent(mechEntity, elev);
            }
            else if (mech.role == "arm" || mech.role == "hood" || mech.role == "wrist" || mech.role == "turret" || mech.role == "four_bar")
            {
                Mechanisms::Components::ArmComponent arm;
                arm.name = mech.name;
                arm.gearRatio = mech.gearRatio;
                arm.motorCount = static_cast<uint32_t>(mech.controllers.empty() ? 1 : mech.controllers.size());
                arm.coulombFrictionNm = mech.coulombFriction;
                arm.viscousDampingNms = mech.viscousDamping;
                arm.statorCurrentLimitA = mech.statorCurrentLimitA;
                arm.supplyCurrentLimitA = mech.supplyCurrentLimitA;
                arm.efficiency = mech.efficiency;
                arm.motorSlots = { mechSlot };
                arm.motorModel = CreateMotorFromPreset(mech.motorPreset, arm.gearRatio, arm.efficiency, &mech.customMotor);

                if (mech.actuatorType == "servo")
                {
                    arm.actuatorType = Mechanisms::Components::ActuatorType::Servo;
                    arm.pwmChannel = mech.servo.pwmChannel;
                    Actuation::ServoMode sMode = (mech.servo.mode == "continuous") ? Actuation::ServoMode::Continuous : Actuation::ServoMode::Positional;
                    arm.servoModel = Actuation::ServoModel::FromPreset(mech.servo.preset, sMode);

                    Actuation::Components::ServoComponent sc;
                                        sc.pwmChannel = arm.pwmChannel;
                    sc.servoModel = arm.servoModel;
                    scene.AddComponent(mechEntity, sc);
                }

                auto jIt = result.jointEntities.find(mech.targetJoint);
                if (jIt != result.jointEntities.end())
                {
                    arm.jointEntity = jIt->second;
                }

                const auto* jDef = manifest.FindJoint(mech.targetJoint);
                if (jDef)
                {
                    auto lIt = result.linkEntities.find(jDef->childLink);
                    if (lIt != result.linkEntities.end())
                    {
                        arm.linkEntity = lIt->second;
                    }
                    const auto* lDef = manifest.FindLink(jDef->childLink);
                    if (lDef)
                    {
                        arm.linkMassKg = lDef->massKg;
                        arm.centerOfMassDistanceM = glm::length(lDef->centerOfMassM);
                        // Spring assist / gas strut is strictly opt-in from sidecar (never fabricated automatically).
                        if (std::abs(mech.springAssist.forceN) > 1e-6)
                        {
                            if (mech.springAssist.type == "gas_strut")
                            {
                                arm.springType = Mechanisms::Components::ArmSpringType::GasStrut;
                            }
                            else
                            {
                                arm.springType = Mechanisms::Components::ArmSpringType::ConstantTorque;
                            }
                            arm.springPreloadTorqueNm = mech.springAssist.forceN;
                            arm.springRestAngleRad = 0.0;
                        }

                        const glm::dvec3 jAxis = (glm::length(jDef->axis) > 1e-6)
                            ? glm::normalize(jDef->axis)
                            : glm::dvec3(0.0, 1.0, 0.0);
                        const glm::dmat3 iBody = lDef->inertiaTensor.ToMatrix();
                        const double axisInertia = std::max(0.0, glm::dot(jAxis, iBody * jAxis));
                        const double reflInertia =
                            arm.motorModel.GetRotorInertia() * arm.motorCount * arm.gearRatio * arm.gearRatio;
                        arm.reflectedRotorInertiaKgm2 = reflInertia;
                        arm.lumpedEffectiveInertiaKgm2 = axisInertia + reflInertia;

                        if (arm.linkEntity != Core::ECS::Core::invalidEntity)
                        {
                            auto* linkRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(arm.linkEntity);
                            if (linkRb)
                            {
                                float reflI = static_cast<float>(reflInertia);
                                linkRb->hasCustomInertia = true;
                                linkRb->inertiaTensor[0][0] += reflI;
                                linkRb->inertiaTensor[1][1] += reflI;
                                linkRb->inertiaTensor[2][2] += reflI;
                            }
                        }
                    }
                    Schema::JointLimitOverride effLimits = sidecar.GetEffectiveLimits(jDef->name, manifest);
                    if (effLimits.hasLimits)
                    {
                        arm.minAngleRad = effLimits.lower;
                        arm.maxAngleRad = effLimits.upper;
                    }
                }

                if (calibration && !calibration->IsEmpty())
                {
                    const std::string subKey = "mechanisms." + mech.name;
                    double calVal = 0.0;
                    if (calibration->TryGetValidSI(subKey, subKey + ".coulombFrictionTorqueNm", effSourceHashes, calVal))
                        arm.coulombFrictionNm = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".viscousDampingNmsPerRad", effSourceHashes, calVal))
                        arm.viscousDampingNms = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".gravityTorquePeakNm", effSourceHashes, calVal))
                        arm.gravityTorquePeakNmOverride = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".comAngleOffsetRad", effSourceHashes, calVal))
                        arm.comAngleOffsetRad = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".springStiffnessNmPerRad", effSourceHashes, calVal))
                    {
                        arm.springType = Mechanisms::Components::ArmSpringType::TorsionalSpring;
                        arm.torsionalSpringRateNmPerRad = calVal;
                    }
                    if (calibration->TryGetValidSI(subKey, subKey + ".springZeroAngleRad", effSourceHashes, calVal))
                        arm.springRestAngleRad = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".constantSpringPreloadNm", effSourceHashes, calVal))
                    {
                        if (arm.springType == Mechanisms::Components::ArmSpringType::None)
                            arm.springType = Mechanisms::Components::ArmSpringType::ConstantTorque;
                        arm.springPreloadTorqueNm = calVal;
                    }
                    if (calibration->TryGetValidSI(subKey, subKey + ".effectiveInertiaKgM2", effSourceHashes, calVal))
                        arm.lumpedEffectiveInertiaKgm2 = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".efficiency", effSourceHashes, calVal))
                    {
                        arm.efficiency = calVal;
                        arm.motorModel = CreateMotorFromPreset(mech.motorPreset, arm.gearRatio, arm.efficiency, &mech.customMotor);
                    }
                }

                scene.AddComponent(mechEntity, arm);
            }
            else if (mech.role == "flywheel" || mech.role == "intake")
            {
                Mechanisms::Components::FlywheelComponent fw;
                fw.name = mech.name;
                fw.gearRatio = mech.gearRatio;
                fw.motorCount = static_cast<uint32_t>(mech.controllers.empty() ? 1 : mech.controllers.size());
                fw.flywheelInertiaKgm2 = mech.flywheelInertiaKgm2;
                fw.rollerRadiusM = mech.rollerRadiusM; // surface-speed; contact uses explicit/declared rollers
                fw.maxDiameterExpansionM = mech.maxDiameterExpansionM;
                fw.expansionRefRpm = (mech.expansionRefRpm > 1.0) ? mech.expansionRefRpm : 1500.0;
                fw.efficiency = mech.efficiency;
                fw.coulombFrictionNm = mech.coulombFriction;
                fw.viscousDampingNms = mech.viscousDamping;
                bool calSetDrag = false;
                if (calibration && !calibration->IsEmpty())
                {
                    const std::string subKey = "mechanisms." + mech.name;
                    double calVal = 0.0;
                    if (calibration->TryGetValidSI(subKey, subKey + ".momentOfInertiaKgM2", effSourceHashes, calVal))
                        fw.flywheelInertiaKgm2 = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".coulombFrictionTorqueNm", effSourceHashes, calVal))
                    {
                        fw.coulombFrictionNm = calVal;
                        calSetDrag = true;
                    }
                    if (calibration->TryGetValidSI(subKey, subKey + ".viscousDampingNmsPerRad", effSourceHashes, calVal))
                    {
                        fw.viscousDampingNms = calVal;
                        calSetDrag = true;
                    }
                    if (calibration->TryGetValidSI(subKey, subKey + ".efficiency", effSourceHashes, calVal))
                        fw.efficiency = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".rollerInertiaKgM2", effSourceHashes, calVal))
                        fw.flywheelInertiaKgm2 += calVal;
                }
                if (mech.role == "intake" && !calSetDrag &&
                    fw.coulombFrictionNm <= 1e-7 && fw.viscousDampingNms <= 1e-7)
                {
                    // Uncalibrated intake/funnel rollers default to realistic bearing/belt/gearbox drag
                    // instead of zero-friction freewheeling when Coast mode is commanded, while keeping
                    // high-speed viscous drag low enough not to rob powered multi-ball feeding torque.
                    fw.coulombFrictionNm = std::clamp(0.04 * std::abs(fw.gearRatio), 0.04, 0.35);
                    fw.viscousDampingNms = std::clamp(0.00015 * std::abs(fw.gearRatio), 0.00015, 0.0015);
                }
                fw.statorCurrentLimitA = mech.statorCurrentLimitA;
                fw.supplyCurrentLimitA = mech.supplyCurrentLimitA;
                fw.motorSlots = { mechSlot };
                fw.motorModel = CreateMotorFromPreset(mech.motorPreset, fw.gearRatio, fw.efficiency, &mech.customMotor);

                auto pIt = result.linkEntities.find(mech.parentLink);
                if (pIt != result.linkEntities.end())
                {
                    fw.parentEntity = pIt->second;
                }
                else
                {
                    fw.parentEntity = result.chassisEntity;
                }

                auto vIt = result.linkEntities.find(mech.visualLink);
                if (vIt != result.linkEntities.end())
                {
                    fw.visualEntity = vIt->second;
                }

                glm::vec3 spinAxisEng = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(mech.spinAxis));
                if (glm::length(spinAxisEng) > 1e-4f)
                {
                    fw.spinAxis = glm::normalize(spinAxisEng);
                }
                glm::vec3 jointOrigin(0.0f);
                if (!mech.targetJoint.empty())
                {
                    for (const auto& j : manifest.joints)
                    {
                        if (j.name == mech.targetJoint)
                        {
                            jointOrigin = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(
                                glm::vec3(sidecar.GetEffectiveJointOrigin(j.name, manifest)));
                            break;
                        }
                    }
                }
                else if (!mech.visualLink.empty())
                {
                    for (const auto& j : manifest.joints)
                    {
                        if (j.childLink == mech.visualLink)
                        {
                            jointOrigin = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(j.originM));
                            break;
                        }
                    }
                }

                glm::vec3 userOffset(0.0f);
                if (glm::length(mech.mountOffsetM) > 1e-6)
                {
                    userOffset = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(mech.mountOffsetM));
                }
                fw.rollerLengthM = mech.rollerLengthM;
                fw.visualLocalOffset = jointOrigin + userOffset;

                scene.AddComponent(mechEntity, fw);
            }
            else if (mech.role == "differential")
            {
                Mechanisms::Components::DifferentialComponent diff;
                diff.name = mech.name;

                uint32_t slotA = mechAssign->motorSlots[0];
                uint32_t slotB = mechAssign->motorSlots[1];

                diff.motorSlotA = slotA;
                diff.motorSlotB = slotB;

                diff.efficiency = mech.efficiency;
                diff.statorCurrentLimitA = mech.statorCurrentLimitA;
                diff.statorCurrentLimitB = mech.statorCurrentLimitA;
                diff.supplyCurrentLimitA = mech.supplyCurrentLimitA;
                diff.supplyCurrentLimitB = mech.supplyCurrentLimitA;

                if (!mech.coulombFrictions.empty())
                {
                    diff.coulombFrictionNm.x = mech.coulombFrictions[0];
                    diff.coulombFrictionNm.y = (mech.coulombFrictions.size() > 1) ? mech.coulombFrictions[1] : mech.coulombFrictions[0];
                }
                else
                {
                    diff.coulombFrictionNm = { mech.coulombFriction, mech.coulombFriction };
                }

                if (!mech.viscousDampings.empty())
                {
                    diff.viscousDampingNms.x = mech.viscousDampings[0];
                    diff.viscousDampingNms.y = (mech.viscousDampings.size() > 1) ? mech.viscousDampings[1] : mech.viscousDampings[0];
                }
                else
                {
                    diff.viscousDampingNms = { mech.viscousDamping, mech.viscousDamping };
                }

                std::string presetA = (!mech.motorPresets.empty()) ? mech.motorPresets[0] : mech.motorPreset;
                std::string presetB = (mech.motorPresets.size() > 1) ? mech.motorPresets[1] : mech.motorPreset;
                const auto* customA = (!mech.customMotors.empty()) ? &mech.customMotors[0] : &mech.customMotor;
                const auto* customB = (mech.customMotors.size() > 1) ? &mech.customMotors[1] : &mech.customMotor;
                diff.motorModelA = CreateMotorFromPreset(presetA, 1.0, 1.0, customA);
                diff.motorModelB = CreateMotorFromPreset(presetB, 1.0, 1.0, customB);

                if (!mech.statorCurrentLimits.empty())
                {
                    diff.statorCurrentLimitA = mech.statorCurrentLimits[0];
                    diff.statorCurrentLimitB = (mech.statorCurrentLimits.size() > 1) ? mech.statorCurrentLimits[1] : mech.statorCurrentLimits[0];
                }
                if (!mech.supplyCurrentLimits.empty())
                {
                    diff.supplyCurrentLimitA = mech.supplyCurrentLimits[0];
                    diff.supplyCurrentLimitB = (mech.supplyCurrentLimits.size() > 1) ? mech.supplyCurrentLimits[1] : mech.supplyCurrentLimits[0];
                }

                if (mech.actuatorType == "servo")
                {
                    diff.actuatorType = Mechanisms::Components::ActuatorType::Servo;
                    if (mech.servos.size() >= 2)
                    {
                        diff.pwmChannelA = mech.servos[0].pwmChannel;
                        diff.pwmChannelB = mech.servos[1].pwmChannel;
                        Actuation::ServoMode sModeA = (mech.servos[0].mode == "continuous") ? Actuation::ServoMode::Continuous : Actuation::ServoMode::Positional;
                        Actuation::ServoMode sModeB = (mech.servos[1].mode == "continuous") ? Actuation::ServoMode::Continuous : Actuation::ServoMode::Positional;
                        diff.servoModelA = Actuation::ServoModel::FromPreset(mech.servos[0].preset, sModeA);
                        diff.servoModelB = Actuation::ServoModel::FromPreset(mech.servos[1].preset, sModeB);
                    }
                    else
                    {
                        diff.pwmChannelA = mech.servo.pwmChannel;
                        diff.pwmChannelB = mech.servo.pwmChannel + 1;
                        Actuation::ServoMode sMode = (mech.servo.mode == "continuous") ? Actuation::ServoMode::Continuous : Actuation::ServoMode::Positional;
                        diff.servoModelA = Actuation::ServoModel::FromPreset(mech.servo.preset, sMode);
                        diff.servoModelB = Actuation::ServoModel::FromPreset(mech.servo.preset, sMode);
                    }

                    Actuation::Components::ServoComponent scA;
                                        scA.pwmChannel = diff.pwmChannelA;
                    scA.servoModel = diff.servoModelA;
                    scene.AddComponent(mechEntity, scA);
                }

                // Configure Kinematics (Symmetric Bevel vs Custom Matrix)
                if (mech.differentialType == "custom_matrix" && mech.couplingMatrix.size() >= 2 && mech.couplingMatrix[0].size() >= 2)
                {
                    glm::dmat2 matMq(
                        mech.couplingMatrix[0][0], mech.couplingMatrix[1][0],
                        mech.couplingMatrix[0][1], mech.couplingMatrix[1][1]
                    );
                    Mechanisms::Systems::DifferentialMechanismSystem::ConfigureCustomMatrix(diff, matMq);
                }
                else
                {
                    double gp = (!mech.gearRatios.empty()) ? mech.gearRatios[0] : mech.gearRatio;
                    double gr = (mech.gearRatios.size() > 1) ? mech.gearRatios[1] : mech.gearRatio;
                    Mechanisms::Systems::DifferentialMechanismSystem::ConfigureSymmetricBevel(diff, gp, gr, false);
                }

                // Resolve Target Joints and Child Links
                if (mech.targetJoints.size() >= 2)
                {
                    auto jItA = result.jointEntities.find(mech.targetJoints[0]);
                    if (jItA != result.jointEntities.end()) { diff.jointEntityA = jItA->second; }

                    auto jItB = result.jointEntities.find(mech.targetJoints[1]);
                    if (jItB != result.jointEntities.end()) { diff.jointEntityB = jItB->second; }

                    const auto* jDefA = manifest.FindJoint(mech.targetJoints[0]);
                    if (jDefA)
                    {
                        auto lItA = result.linkEntities.find(jDefA->childLink);
                        if (lItA != result.linkEntities.end()) { diff.linkEntityA = lItA->second; }
                    }

                    const auto* jDefB = manifest.FindJoint(mech.targetJoints[1]);
                    if (jDefB)
                    {
                        auto lItB = result.linkEntities.find(jDefB->childLink);
                        if (lItB != result.linkEntities.end()) { diff.linkEntityB = lItB->second; }
                    }
                }

                if (calibration && !calibration->IsEmpty())
                {
                    const std::string subKey = "mechanisms." + mech.name;
                    double calVal = 0.0;
                    if (calibration->TryGetValidSI(subKey, subKey + ".inertiaAKgM2", effSourceHashes, calVal))
                        diff.customInertiaA = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".inertiaBKgM2", effSourceHashes, calVal))
                        diff.customInertiaB = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".coulombFrictionANm", effSourceHashes, calVal))
                        diff.coulombFrictionNm.x = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".coulombFrictionBNm", effSourceHashes, calVal))
                        diff.coulombFrictionNm.y = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".viscousDampingANmsPerRad", effSourceHashes, calVal))
                        diff.viscousDampingNms.x = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".viscousDampingBNmsPerRad", effSourceHashes, calVal))
                        diff.viscousDampingNms.y = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".efficiency", effSourceHashes, calVal))
                        diff.efficiency = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".crossAxisFrictionCoupling", effSourceHashes, calVal))
                        diff.crossAxisFrictionCoupling = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".crossAxisViscousDragNmsPerRad", effSourceHashes, calVal))
                        diff.crossAxisViscousDragNmsPerRad = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".meshEfficiencyLoss", effSourceHashes, calVal))
                        diff.meshEfficiencyLoss = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".backlashRad", effSourceHashes, calVal))
                        diff.backlashRad = calVal;
                }

                scene.AddComponent(mechEntity, diff);
            }
            else
            {
                SIM_LOG_WARN("Mechanism '" + mech.name + "' has unknown role '" + mech.role +
                    "'; no mechanism component was created for it.");
            }
        }

        // 7. Spawn Couplings (PowerCoupling, FourBarLoop)
        for (const auto& coup : sidecar.couplings)
        {
            Core::ECS::Core::Entity coupEntity = scene.CreateEntity();

            if (coup.type == "power_coupling")
            {
                Mechanisms::Components::CouplingComponent comp;
                comp.name = coup.name;
                comp.ratio = coup.powerCoupling.ratio;
                comp.inverted = coup.powerCoupling.inverted;
                comp.efficiency = coup.powerCoupling.efficiency;
                comp.backlashRad = coup.powerCoupling.backlashRad;

                auto mIt = result.jointEntities.find(coup.powerCoupling.masterJoint);
                if (mIt != result.jointEntities.end())
                {
                    comp.masterJoint = mIt->second;
                }

                auto sIt = result.jointEntities.find(coup.powerCoupling.slaveJoint);
                if (sIt != result.jointEntities.end())
                {
                    comp.slaveJoint = sIt->second;
                }

                if (coup.powerCoupling.transmissionType == "belt")
                {
                    comp.transmissionType = Mechanisms::Components::TransmissionType::TimingBelt;
                }
                else if (coup.powerCoupling.transmissionType == "chain")
                {
                    comp.transmissionType = Mechanisms::Components::TransmissionType::RollerChain;
                }
                else if (coup.powerCoupling.transmissionType == "cable")
                {
                    comp.transmissionType = Mechanisms::Components::TransmissionType::Cable;
                }
                else if (coup.powerCoupling.transmissionType == "virtual_fourbar")
                {
                    comp.transmissionType = Mechanisms::Components::TransmissionType::VirtualFourBar;
                }
                else
                {
                    comp.transmissionType = Mechanisms::Components::TransmissionType::Gear;
                }

                if (calibration && !calibration->IsEmpty())
                {
                    const std::string subKey = "couplings." + coup.name;
                    double calVal = 0.0;
                    if (calibration->TryGetValidSI(subKey, subKey + ".efficiency", effSourceHashes, calVal))
                        comp.efficiency = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".backlashRad", effSourceHashes, calVal))
                        comp.backlashRad = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".couplingStiffnessNmPerRad", effSourceHashes, calVal))
                        comp.couplingStiffness = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".couplingDampingNmsPerRad", effSourceHashes, calVal))
                        comp.couplingDamping = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".coaxialBearingDragNm", effSourceHashes, calVal))
                        comp.coaxialBearingDragNm = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".coaxialViscousCouplingNmsPerRad", effSourceHashes, calVal))
                        comp.coaxialViscousCouplingNmsPerRad = calVal;
                    if (calibration->TryGetValidSI(subKey, subKey + ".loadTransferFrictionCoeff", effSourceHashes, calVal))
                        comp.loadTransferFrictionCoeff = calVal;
                }

                scene.AddComponent(coupEntity, comp);
            }
            else if (coup.type == "four_bar_loop")
            {
                Mechanisms::Components::FourBarComponent fb;
                fb.name = coup.name;

                auto cjIt = result.jointEntities.find(coup.fourBar.crankJoint);
                if (cjIt != result.jointEntities.end()) fb.crankJoint = cjIt->second;

                auto cpjIt = result.jointEntities.find(coup.fourBar.couplerJoint);
                if (cpjIt != result.jointEntities.end()) fb.couplerJoint = cpjIt->second;

                auto fjIt = result.jointEntities.find(coup.fourBar.followerJoint);
                if (fjIt != result.jointEntities.end()) fb.followerJoint = fjIt->second;

                auto plIt = result.linkEntities.find(coup.fourBar.closureParentLink);
                if (plIt != result.linkEntities.end()) fb.followerEntity = plIt->second;

                auto clIt = result.linkEntities.find(coup.fourBar.closureChildLink);
                if (clIt != result.linkEntities.end()) fb.couplerEntity = clIt->second;

                fb.closureParentAnchor = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(coup.fourBar.closureParentAnchorM));
                fb.closureChildAnchor = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(coup.fourBar.closureChildAnchorM));
                glm::vec3 closureAxisEngine = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(coup.fourBar.closureAxis));
                fb.hingeAxis = closureAxisEngine;

                if (fb.followerEntity != Core::ECS::Core::invalidEntity && fb.couplerEntity != Core::ECS::Core::invalidEntity)
                {
                    Core::ECS::Core::Entity closureJointEntity = scene.CreateEntity();
                    Physics::Components::JointComponent closureJc;
                    closureJc.type = Physics::Components::JointType::Hinge;
                    closureJc.parentEntity = fb.followerEntity;
                    closureJc.childEntity = fb.couplerEntity;

                    const auto& followerPose = linkPoses[coup.fourBar.closureParentLink];
                    const auto& couplerPose = linkPoses[coup.fourBar.closureChildLink];

                    // Place closure pivot to form an exact parallelogram with crank -> coupler
                    glm::vec3 followerTipLocal = glm::vec3(0.0f, 0.0f, 0.24f);
                    const auto* couplerJointDef = manifest.FindJoint(coup.fourBar.couplerJoint);
                    if (couplerJointDef)
                    {
                        followerTipLocal = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(couplerJointDef->originM));
                    }

                    glm::vec3 worldClosurePivot = followerPose.worldPos + (followerPose.worldRot * followerTipLocal);
                    glm::vec3 worldClosureAxis = glm::normalize(followerPose.worldRot * closureAxisEngine);

                    closureJc.SetWorldSpace(worldClosurePivot, worldClosureAxis);
                    closureJc.hasLimits = false;
                    closureJc.isLoopClosure = true;
                    scene.AddComponent(closureJointEntity, closureJc);

                    fb.closureJoint = closureJointEntity;

                    auto* folRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(fb.followerEntity);
                    if (folRb)
                    {
                        folRb->hasCustomInertia = true;
                        folRb->inertiaTensor[0][0] = std::max(folRb->inertiaTensor[0][0], 0.05f);
                        folRb->inertiaTensor[1][1] = std::max(folRb->inertiaTensor[1][1], 0.05f);
                        folRb->inertiaTensor[2][2] = std::max(folRb->inertiaTensor[2][2], 0.05f);
                    }

                    glm::vec3 com1Pos;
                    glm::quat com1Rot;
                    LinkFrame::ToBodyPose(scene, fb.followerEntity, followerPose.worldPos, followerPose.worldRot, com1Pos, com1Rot);
                    fb.closureParentAnchor = glm::inverse(followerPose.worldRot) * (worldClosurePivot - com1Pos);

                    glm::vec3 com2Pos;
                    glm::quat com2Rot;
                    LinkFrame::ToBodyPose(scene, fb.couplerEntity, couplerPose.worldPos, couplerPose.worldRot, com2Pos, com2Rot);
                    fb.closureChildAnchor = glm::inverse(couplerPose.worldRot) * (worldClosurePivot - com2Pos);
                }

                scene.AddComponent(coupEntity, fb);
            }
        }

        // 8. Spawn Sensors (CANcoders, IMUs, Limit Switches, Beam Breaks, Analog Inputs)
        for (size_t sensorIndex = 0; sensorIndex < sidecar.sensors.size(); ++sensorIndex)
        {
            const auto& s = sidecar.sensors[sensorIndex];
            const auto* sensorAssign = result.deviceSlotMap->Sensor(sensorIndex);

            Core::ECS::Core::Entity se = scene.CreateEntity();
            result.sensorEntities[s.name] = se;

            if (s.type == "cancoder" || s.type == "rev_through_bore")
            {
                Sensors::Components::EncoderComponent enc;
                enc.name = s.name;
                enc.bindingType = (s.type == "cancoder")
                    ? Sensors::Components::EncoderBindingType::CANcoder
                    : Sensors::Components::EncoderBindingType::DutyCycle;
                enc.slot = sensorAssign->slotOrChannel;
                auto jIt = result.jointEntities.find(s.targetJoint);
                if (jIt != result.jointEntities.end())
                {
                    enc.targetJoint = jIt->second;
                }
                enc.model = Sensors::Models::EncoderSensorModel(s.cpr, s.sensorToMechanismRatio, s.inverted, s.offsetRad);
                enc.model.SetNoiseParams(s.encoderPositionNoiseStdDevRot, s.encoderVelocityNoiseStdDevRps, s.name);
                scene.AddComponent(se, enc);
            }
            else if (s.type == "imu_pigeon2" || s.type == "imu_navx")
            {
                Sensors::Components::IMUComponent imu;
                imu.name = s.name;
                imu.isPrimary = sensorAssign->route == SensorRoute::PrimaryImu;
                imu.parentChassis = result.chassisEntity;
                Sensors::Models::IMUConfig cfg;
                cfg.mountOffsetM = s.mountOffsetM;
                cfg.mountRotationQuat = s.mountRotationQuat;
                cfg.gyroNoiseStdDevRadS = s.gyroNoiseStdDevRadS;
                cfg.gyroBiasRandomWalkRadS2 = s.gyroBiasRandomWalkRadS2;
                cfg.accelNoiseStdDevMS2 = s.accelNoiseStdDevMS2;
                cfg.gyroWhiteNoiseDensity = s.gyroWhiteNoiseDensity;
                cfg.gyroBiasInstability = s.gyroBiasInstability;
                cfg.gyroBiasCorrelationTimeS = s.gyroBiasCorrelationTimeS;
                cfg.gyroInitialBiasStdDev = s.gyroInitialBiasStdDev;
                cfg.gyroScaleFactorErrorPpm = s.gyroScaleFactorErrorPpm;
                cfg.accelWhiteNoiseDensity = s.accelWhiteNoiseDensity;
                cfg.accelBiasStdDev = s.accelBiasStdDev;
                cfg.accelScaleFactorErrorPpm = s.accelScaleFactorErrorPpm;
                cfg.sensorName = s.name;
                cfg.enableNoise = false; // engine toggle turns on (Main/headless/Fleet)
                imu.model = Sensors::Models::IMUSensorModel(cfg);
                imu.model.Reset(Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(worldSpawnOrientation));
                scene.AddComponent(se, imu);
            }
            else if (s.type == "limit_switch")
            {
                Sensors::Components::LimitSwitchComponent lim;
                lim.name = s.name;
                lim.dioChannel = s.dioChannel;
                lim.attachToMotorSlot = sensorAssign->attachMotorSlot;
                lim.triggerMin = s.triggerMin;
                lim.triggerMax = s.triggerMax;
                lim.normallyClosed = s.normallyClosed;
                lim.direction = (s.limitDirection == "reverse")
                    ? Sensors::Components::LimitSwitchDirection::Reverse
                    : Sensors::Components::LimitSwitchDirection::Forward;
                auto jIt = result.jointEntities.find(s.targetJoint);
                if (jIt != result.jointEntities.end())
                {
                    lim.targetJoint = jIt->second;
                }
                scene.AddComponent(se, lim);
            }
            else if (s.type == "beam_break")
            {
                Sensors::Components::BeamBreakComponent bb;
                bb.name = s.name;
                bb.dioChannel = s.dioChannel;
                bb.normallyClosed = s.normallyClosed;
                bb.debounceTimeS = s.debounceTimeS;
                auto lIt = result.linkEntities.find(s.parentLink);
                if (lIt != result.linkEntities.end())
                {
                    bb.parentLink = lIt->second;
                }
                else
                {
                    bb.parentLink = result.chassisEntity != Core::ECS::Core::invalidEntity ? result.chassisEntity : result.rootLinkEntity;
                }
                bb.emitterLocalPosM = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(s.emitterM));
                bb.receiverLocalPosM = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(s.receiverM));
                scene.AddComponent(se, bb);
            }
            else if (s.type == "analog_input")
            {
                Sensors::Components::AnalogInputComponent aic;
                aic.name = s.name;
                aic.analogChannel = s.analogChannel;
                aic.mode = Sensors::Components::AnalogInputMode::JointPosition;
                aic.minInputValue = s.triggerMin;
                aic.maxInputValue = (s.triggerMax > s.triggerMin) ? s.triggerMax : (s.triggerMin + 1.0);
                aic.minVoltage = 0.0;
                aic.maxVoltage = 5.0;
                auto jIt = result.jointEntities.find(s.targetJoint);
                if (jIt != result.jointEntities.end())
                {
                    aic.targetJoint = jIt->second;
                }
                scene.AddComponent(se, aic);
            }
            else
            {
                SIM_LOG_WARN("Sensor '" + s.name + "' has unknown/unmodeled type '" + s.type +
                    "'; no sensor component was created for it.");
            }
        }

        // 10. Configure Swerve Drivetrain Subsystem & Attach SwerveChassisComponent
        if (!options.disableSwerve &&
            sidecar.swerve.modules.size() == Control::SWERVE_MODULE_COUNT &&
            result.chassisEntity != Core::ECS::Core::invalidEntity)
        {
            result.swerveSystem = std::make_shared<Drivetrain::Systems::SwerveDriveSystem>(scene, joltContext);
            result.swerveSystem->SetChassisEntity(result.chassisEntity);

            Drivetrain::Components::SwerveChassisComponent chassisComp;
            chassisComp.batteryEntity = result.batteryEntity;
            chassisComp.chassisMass = manifest.massSummary.totalMassKg;
            if (chassisComp.chassisMass <= 0.0)
            {
                SIM_LOG_WARN("Manifest totalMass_kg is missing/non-positive; using 54.0 kg for the swerve chassis.");
                chassisComp.chassisMass = 54.0;
            }

            Drivetrain::Model::SwerveDrivetrainConfig swerveCfg = Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
            swerveCfg.chassis.mass = chassisComp.chassisMass;

            // If chassis is spawned at ground level (e.g. Robot Comp 2 at Y ~ 0.0 m),
            // wheel hubs sit at +wheelRadius relative to base_link origin (centerOfMassHeight = 0).
            if (worldSpawnPosition.y < 0.05f)
            {
                swerveCfg.chassis.centerOfMassHeight = 0.0;
            }

            if (sidecar.swerve.steerActuatorType == "servo")
            {
                swerveCfg.steer.actuatorType = Drivetrain::Model::ModuleActuatorType::Servo;
                swerveCfg.steer.servo = Actuation::ServoModel::FromPreset(sidecar.swerve.steerServoPreset, Actuation::ServoMode::Positional);
            }
            if (sidecar.swerve.driveActuatorType == "servo")
            {
                swerveCfg.drive.actuatorType = Drivetrain::Model::ModuleActuatorType::Servo;
                swerveCfg.drive.servo = Actuation::ServoModel::FromPreset(sidecar.swerve.driveServoPreset, Actuation::ServoMode::Continuous);
            }

            // Sidecar swerve values are authoritative; the MK5n reference
            // only supplies tire/contact physics constants the sidecar has
            // no fields for. Missing robot values warn instead of silently
            // inheriting reference gearing/efficiency/wheel size.
            if (sidecar.swerve.driveGearRatio > 0.1 && sidecar.swerve.driveEfficiency > 0.0)
                swerveCfg.drive.motor = CreateMotorFromPreset(sidecar.swerve.driveMotorPreset,
                    sidecar.swerve.driveGearRatio, sidecar.swerve.driveEfficiency, &sidecar.swerve.customDriveMotor);
            else
                SIM_LOG_WARN("Sidecar swerve driveGearRatio/driveEfficiency missing or invalid; using MK5n reference drive motor.");
            if (sidecar.swerve.steerGearRatio > 0.1 && sidecar.swerve.steerEfficiency > 0.0)
                swerveCfg.steer.motor = CreateMotorFromPreset(sidecar.swerve.steerMotorPreset,
                    sidecar.swerve.steerGearRatio, sidecar.swerve.steerEfficiency, &sidecar.swerve.customSteerMotor);
            else
                SIM_LOG_WARN("Sidecar swerve steerGearRatio/steerEfficiency missing or invalid; using MK5n reference steer motor.");
            if (sidecar.swerve.wheelRadiusM > 0.001)
                swerveCfg.tire.wheelRadius = sidecar.swerve.wheelRadiusM;
            else
                SIM_LOG_WARN("Sidecar swerve wheelRadius_m missing or invalid; using MK5n reference wheel radius.");

            // Resolve tire-carpet contact pair from MaterialLibrary when explicitly authored
            const Schema::MaterialPairProperties* tirePair = effMaterials.GetMaterialPair("tire", "carpet");
            if (!tirePair) tirePair = effMaterials.GetMaterialPair("colson_performa", "bilinear_carpet");
            if (tirePair)
            {
                swerveCfg.tire.muStatic = tirePair->staticFriction;
                swerveCfg.tire.muKinetic = tirePair->dynamicFriction;
                if (tirePair->rollingResistance > 0.0)
                {
                    swerveCfg.tire.rollingResistance = tirePair->rollingResistance;
                }
            }

            if (calibration && !calibration->IsEmpty())
            {
                calibration->ApplyToSwerveConfig(swerveCfg, effSourceHashes);
            }

            for (uint32_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < sidecar.swerve.modules.size(); ++i)
            {
                const auto& mod = sidecar.swerve.modules[i];
                swerveCfg.modules[i].name = mod.name;
                swerveCfg.modules[i].drivePwmChannel = mod.drivePwmChannel;
                swerveCfg.modules[i].steerPwmChannel = mod.steerPwmChannel;
                swerveCfg.modules[i].driveCANId = mod.driveCanId;
                swerveCfg.modules[i].steerCANId = mod.steerCanId;
                swerveCfg.modules[i].canCoderId = mod.cancoderId;
                swerveCfg.modules[i].driveMotorInverted = mod.driveMotorInverted;

                // Support both Engine frame (+X Right, +Y Up, +Z Front) and NWU (+X Fwd, +Y Left, +Z Up)
                { auto loc = Schema::ModuleLocationNWU(mod.posM); swerveCfg.modules[i].locationOnChassis = glm::vec2(loc.x, loc.y); }
            }

            std::shared_ptr<Actuation::BatteryBus> bus;
            if (result.batteryEntity != Core::ECS::Core::invalidEntity)
            {
                auto* bComp = scene.GetComponent<Actuation::Components::BatteryComponent>(result.batteryEntity);
                if (bComp) { bus = bComp->bus; }
            }

            chassisComp.drivetrainModel = std::make_shared<Drivetrain::Model::SwerveDrivetrainModel>(swerveCfg, bus);
            scene.AddComponent(result.chassisEntity, chassisComp);
        }

        // 11. Explicit rollers only (validated above; includes declared
        // mechanism rollers materialized by ResolveDeclaredRollers)
        for (const auto& rConfig : declaredRollers.rollers)
        {

            auto rollerEntity = scene.CreateEntity();
            Mechanisms::Components::RollerComponent roller;
            roller.name = rConfig.name;

            std::string linkName = rConfig.link;
            if (linkName.empty() && !rConfig.targetJoint.empty())
            {
                for (const auto& j : manifest.joints)
                {
                    if (j.name == rConfig.targetJoint)
                    {
                        linkName = j.parentLink;
                        break;
                    }
                }
            }
            if (linkName.empty() && !rConfig.mechanism.empty())
            {
                const auto* mech = sidecar.FindMechanism(rConfig.mechanism);
                if (mech) linkName = mech->parentLink;
            }

            roller.linkName = linkName;
            auto lIt = result.linkEntities.find(linkName);
            if (lIt != result.linkEntities.end())
            {
                roller.linkEntity = lIt->second;
            }
            else
            {
                SIM_LOG_WARN("Explicit roller '" + rConfig.name + "' link '" + linkName +
                    "' not found; attaching to the chassis link.");
                roller.linkEntity = (result.chassisEntity != Core::ECS::Core::invalidEntity) ? result.chassisEntity : result.rootLinkEntity;
            }

            roller.driverMechanism = rConfig.mechanism;
            auto mIt = result.mechanismEntities.find(rConfig.mechanism);
            if (mIt != result.mechanismEntities.end())
            {
                roller.driverEntity = mIt->second;
            }

            roller.axisLocal = glm::normalize(Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(rConfig.axisLocal)));

            glm::vec3 jointOrigin(0.0f);
            if (!rConfig.targetJoint.empty())
            {
                for (const auto& j : manifest.joints)
                {
                    if (j.name == rConfig.targetJoint)
                    {
                        jointOrigin = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(j.originM));
                        break;
                    }
                }
                roller.centerLocalM = jointOrigin + Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(rConfig.mountOffsetM));
            }
            else
            {
                roller.centerLocalM = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(rConfig.centerLocalM));
            }

            roller.radiusM = rConfig.radiusM;
            roller.lengthM = rConfig.lengthM;
            roller.maxDiameterExpansionM = rConfig.maxDiameterExpansionM;
            roller.expansionRefRpm = (rConfig.expansionRefRpm > 1.0) ? rConfig.expansionRefRpm : 1500.0;
            roller.coreRadiusM = rConfig.coreRadiusM;
            roller.effectiveRadiusM = roller.radiusM;
            roller.surfaceMaterial = rConfig.surface;
            roller.rigid = rConfig.rigid;
            roller.complianceK = rConfig.rigid ? 0.0 : rConfig.complianceK;
            roller.restitutionE = rConfig.rigid ? 0.30 : 0.20;
            {
                const auto contactProps = effMaterials.ResolveContactProperties(roller.surfaceMaterial, "game_piece_foam");
                if (contactProps.dynamicFriction > 1e-4)
                {
                    roller.frictionMu = contactProps.dynamicFriction;
                    roller.restitutionE = contactProps.restitution;
                    roller.isPairResolvedFriction = true;
                }
                else
                {
                    roller.frictionMu = (roller.surfaceMaterial == "silicone_green") ? 0.85 : 0.80;
                    roller.isPairResolvedFriction = false;
                }
            }
            roller.speedRatio = rConfig.speedRatio;
            roller.inverted = rConfig.inverted;

            if (calibration && !calibration->IsEmpty())
            {
                const std::string subKey = "rollers." + rConfig.name;
                double calVal = 0.0;
                if (calibration->TryGetValidSI(subKey, subKey + ".complianceK", effSourceHashes, calVal))
                    roller.complianceK = calVal;
                if (calibration->TryGetValidSI(subKey, subKey + ".frictionMu", effSourceHashes, calVal))
                    roller.frictionMu = calVal;
                if (calibration->TryGetValidSI(subKey, subKey + ".restitutionE", effSourceHashes, calVal))
                    roller.restitutionE = calVal;
                if (calibration->TryGetValidSI(subKey, subKey + ".speedRatio", effSourceHashes, calVal))
                    roller.speedRatio = calVal;
                if (calibration->TryGetValidSI(subKey, subKey + ".maxDiameterExpansionM", effSourceHashes, calVal))
                    roller.maxDiameterExpansionM = calVal;
                if (calibration->TryGetValidSI(subKey, subKey + ".expansionRefRadPerSec", effSourceHashes, calVal))
                    roller.expansionRefRpm = calVal * (60.0 / (2.0 * 3.14159265358979323846));
                if (calibration->TryGetValidSI(subKey, subKey + ".coreRadiusM", effSourceHashes, calVal))
                    roller.coreRadiusM = calVal;
            }

            if (roller.driverEntity != Core::ECS::Core::invalidEntity)
            {
                if (auto* fw = scene.GetComponent<Mechanisms::Components::FlywheelComponent>(roller.driverEntity))
                {
                    if (fw->rollerRadiusM <= 1e-4)
                    {
                        fw->rollerRadiusM = roller.radiusM;
                    }
                    if (fw->maxDiameterExpansionM <= 1e-6 && roller.maxDiameterExpansionM > 1e-6)
                    {
                        fw->maxDiameterExpansionM = roller.maxDiameterExpansionM;
                        fw->expansionRefRpm = roller.expansionRefRpm;
                    }
                }
            }

            scene.AddComponent(rollerEntity, roller);
            result.rollerEntities[rConfig.name] = rollerEntity;
        }

        // 11b. Nets / flexible covers. Each span between consecutive anchor
        // stations becomes segmentsPerSpan pre-created kinematic box
        // colliders; UpdateNetTransforms re-poses them from the live anchor
        // positions after joint FK every step. Segments share the robot's
        // collision group with fresh unique subgroups: the group filter
        // disables every subgroup pair inside a group, so the net never
        // fights the robot's own links (or itself) while balls (group 0)
        // and other robots still collide with it.
        for (const auto& netConfig : sidecar.nets)
        {
            if (!netConfig.enabled) continue;

            NetRuntime net;
            net.config = netConfig;

            auto resolveAnchor = [&](const Schema::NetAnchorConfig& anchor) {
                NetAnchorRuntime runtime;
                auto lIt = result.linkEntities.find(anchor.link);
                runtime.linkEntity = (lIt != result.linkEntities.end())
                    ? lIt->second : result.rootLinkEntity;
                // Sidecar points are link-local NWU; runtime offsets are
                // link-local engine frame, same as roller centerLocalM.
                runtime.localOffsetEngine = Schema::RobotSchemaLoader::ConvertNWUVectorToEngine(
                    glm::vec3(anchor.pointM));
                return runtime;
            };
            for (const auto& station : netConfig.stations)
                net.stations.push_back({ resolveAnchor(station.left), resolveAnchor(station.right) });

            // Rest-pose station edges (engine frame) size the segment boxes
            // once; overlap factors keep coverage when the strip stretches.
            std::vector<Schema::NetGeometry::StationEdge> restEdges;
            for (size_t s = 0; s < netConfig.stations.size(); ++s)
            {
                auto anchorWorld = [&](const Schema::NetAnchorConfig& anchor,
                                       const NetAnchorRuntime& runtime) {
                    auto pIt = linkPoses.find(anchor.link);
                    if (pIt == linkPoses.end())
                        return glm::dvec3(worldSpawnPosition);
                    return glm::dvec3(pIt->second.worldPos +
                                      pIt->second.worldRot * runtime.localOffsetEngine);
                };
                restEdges.push_back({
                    anchorWorld(netConfig.stations[s].left, net.stations[s].left),
                    anchorWorld(netConfig.stations[s].right, net.stations[s].right) });
            }

            const glm::dvec3 downEngine(0.0, -1.0, 0.0);
            const int segmentsPerSpan = netConfig.segmentsPerSpan;
            for (size_t span = 0; span + 1 < restEdges.size(); ++span)
            {
                for (int seg = 0; seg < segmentsPerSpan; ++seg)
                {
                    const auto pose = Schema::NetGeometry::SegmentPoseAt(
                        restEdges[span], restEdges[span + 1], seg, segmentsPerSpan,
                        netConfig.sagM, downEngine);
                    const double n = static_cast<double>(segmentsPerSpan);
                    const auto e0 = Schema::NetGeometry::EdgeAt(
                        restEdges[span], restEdges[span + 1], seg / n, netConfig.sagM, downEngine);
                    const auto e1 = Schema::NetGeometry::EdgeAt(
                        restEdges[span], restEdges[span + 1], (seg + 1) / n, netConfig.sagM, downEngine);
                    const double segLength = glm::length(
                        (e1.left + e1.right) * 0.5 - (e0.left + e0.right) * 0.5);

                    NetSegmentRuntime segment;
                    segment.spanIndex = static_cast<int>(span);
                    segment.segmentIndex = seg;
                    segment.halfExtents = glm::vec3(
                        std::max(0.0025, pose.widthM * 0.5 * 1.05 + 0.005),
                        std::max(0.0025, netConfig.thicknessM * 0.5),
                        std::max(0.0025, segLength * 0.5 * 1.30 + 0.005));
                    segment.entity = scene.CreateEntity();

                    Core::ECS::Components::TransformComponent tc;
                    tc.position = glm::vec3(pose.center);
                    tc.rotation = glm::quat(pose.rotation);
                    tc.scale = glm::vec3(1.0f);
                    scene.AddComponent(segment.entity, tc);

                    Core::ECS::Components::WorldTransformComponent wt;
                    wt.worldPosition = tc.position;
                    wt.worldRotation = tc.rotation;
                    wt.worldScale = glm::vec3(1.0f);
                    scene.AddComponent(segment.entity, wt);

                    Physics::Components::RigidBodyComponent rb;
                    rb.motionType = Physics::Components::BodyMotionType::Kinematic;
                    rb.mass = 1.0f;
                    rb.materialName = netConfig.material;
                    if (const auto* mat = effMaterials.GetMaterial(netConfig.material))
                    {
                        rb.friction = static_cast<float>(mat->friction);
                        rb.restitution = static_cast<float>(mat->restitution);
                    }
                    rb.debugKind = Physics::ContactDiag::BodyKind::NetSegment;
                    rb.debugName = netConfig.name + "_span" +
                        std::to_string(span) + "_seg" + std::to_string(seg);
                    rb.collisionGroupID = 1 + robotSlotIndex;
                    rb.collisionSubGroupID = linkSubGroupIndex++;
                    rb.allowSleeping = false;
                    rb.gravityFactor = 0.0f;
                    rb.isKinematicTracker = true;
                    scene.AddComponent(segment.entity, rb);

                    Physics::Components::ColliderComponent collider;
                    collider.shape = Physics::Components::ColliderShape::Box;
                    collider.boxHalfExtents = segment.halfExtents;
                    collider.roleFlags = Physics::Components::ColliderRoleFlags::BallGuide;
                    collider.materialName = netConfig.material;
                    scene.AddComponent(segment.entity, collider);

                    net.segments.push_back(segment);
                }
            }
            result.nets.push_back(std::move(net));
        }

        for (auto entity : scene.GetEntities())
        {
            if (std::find(preExistingEntities.begin(), preExistingEntities.end(), entity) ==
                preExistingEntities.end())
            {
                result.ownedEntities.push_back(entity);
                if (!scene.GetComponent<RobotOwnershipComponent>(entity))
                {
                    scene.AddComponent(entity, RobotOwnershipComponent{ robotSlotIndex });
                }
            }
        }

        // 12. Configure SimDeviceDispatcher
        result.dispatcher = std::make_shared<Bridge::SimDeviceDispatcher>();
        if (!result.dispatcher->ConfigureFromSlotMap(*result.deviceSlotMap))
            SIM_LOG_WARN("SimDeviceDispatcher configuration failed; see dispatcher diagnostics.");

        // 13. Instantiate Official 8-Stage Execution Pipeline Systems
        if (result.swerveSystem)
        {
            result.swerveSystem->RegisterOwnedEntities(result.ownedEntities);
        }
        result.electricalSystem = std::make_shared<Actuation::Systems::ElectricalSystem>(scene, result.swerveSystem.get());
        result.electricalSystem->RegisterOwnedEntities(result.ownedEntities);
        if (auto* bComp = scene.GetComponent<Actuation::Components::BatteryComponent>(result.batteryEntity))
            result.electricalSystem->SetBatteryBus(bComp->bus);
        result.electricalSystem->SetRegulatedRail(
            sidecar.electrical.regulatedRailVoltageV,
            sidecar.electrical.regulatedRailCurrentLimitA,
            sidecar.electrical.regulatedRailEfficiency);
        result.elevatorSystem = std::make_shared<Mechanisms::Systems::ElevatorSystem>(scene);
        result.elevatorSystem->RegisterOwnedEntities(result.ownedEntities);
        result.mechanismSystem = std::make_shared<Mechanisms::Systems::MechanismSystem>(scene);
        result.mechanismSystem->RegisterOwnedEntities(result.ownedEntities);
        result.differentialSystem = std::make_shared<Mechanisms::Systems::DifferentialMechanismSystem>(scene);
        result.differentialSystem->RegisterOwnedEntities(result.ownedEntities);
        result.jointKinematicsSystem = std::make_shared<Physics::Systems::JointKinematicsSystem>(scene);
        result.jointKinematicsSystem->RegisterOwnedEntities(result.ownedEntities);
        result.flywheelSystem = std::make_shared<Mechanisms::Systems::FlywheelSystem>(scene, joltContext);
        result.flywheelSystem->RegisterOwnedEntities(result.ownedEntities);
        result.compositeMassSystem = std::make_shared<Mechanisms::Systems::CompositeMassSystem>(
            scene, result.swerveSystem ? result.swerveSystem->GetModel() : nullptr, joltContext);
        result.compositeMassSystem->RegisterOwnedEntities(result.ownedEntities);

        if (externalFlightAeroSystem != nullptr)
        {
            result.flightAerodynamicsSystem = std::shared_ptr<Interaction::Systems::FlightAerodynamicsSystem>(
                externalFlightAeroSystem, [](Interaction::Systems::FlightAerodynamicsSystem*) {});
            result.usesExternalFlightAero = true;
        }
        else
        {
            result.flightAerodynamicsSystem = std::make_shared<Interaction::Systems::FlightAerodynamicsSystem>(scene, joltContext);
        }

        if (joltContext && joltContext->IsInitialized())
        {
            joltContext->SetAnalyticArcRampsEnabled(true);
            if (externalPhysicsSystem != nullptr)
            {
                result.physicsSystem = std::shared_ptr<Physics::Systems::PhysicsSystem>(
                    externalPhysicsSystem, [](Physics::Systems::PhysicsSystem*) {});
                result.usesExternalPhysics = true;
                externalPhysicsSystem->RegisterOwnedEntities(result.ownedEntities);
                externalPhysicsSystem->RegisterExternalEntities(preExistingEntities);
                // Match pre-multi-bot init exactly: create bodies,
                // push kinematic transforms, zero-step Jolt, pull
                // transforms back. CreateBodiesNow alone left the
                // chassis/plant handoff in a state that tipped the
                // robot over from rest.
                externalPhysicsSystem->FixedUpdate(0.0);
            }
            else
            {
                result.physicsSystem = std::make_shared<Physics::Systems::PhysicsSystem>(scene, *joltContext);
                result.physicsSystem->RegisterOwnedEntities(result.ownedEntities);
                result.physicsSystem->RegisterExternalEntities(preExistingEntities);
                result.physicsSystem->FixedUpdate(0.0);
            }

            // Mount child link colliders and net segments onto the chassis MutableCompoundShape
            // so internal ball-link-net-roller-chassis forces solve with exact two-way Newton's Third Law.
            auto* chassisRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(result.chassisEntity);
            auto* chassisTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(result.chassisEntity);
            if (chassisRb && chassisTc && !chassisRb->bodyID.IsInvalid())
            {
                const glm::vec3 basePos = chassisTc->position;
                const glm::quat baseRot = chassisTc->rotation;
                const glm::quat invBaseRot = glm::inverse(baseRot);
                // Reserve tags 1..63 for root body's own per-subcollider material overrides
                // (e.g. virtual bumpers with "bumper_fabric" on base_link).
                uint16_t nextTag = 64;

                auto attachPart = [&](Core::ECS::Core::Entity ent, Physics::ContactDiag::BodyKind kind,
                                      const std::string& name, uint32_t extraRoleFlags)
                {
                    auto* partCol = scene.GetComponent<Physics::Components::ColliderComponent>(ent);
                    auto* partTc = scene.GetComponent<Core::ECS::Components::TransformComponent>(ent);
                    auto* partRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(ent);
                    if (!partCol || !partTc || (partRb && partRb->isSensor)) return;

                    const uint16_t tag = nextTag++;
                    auto subShape = result.physicsSystem->BuildEntityColliderShape(ent, extraRoleFlags, tag);
                    if (!subShape) return;

                    const glm::vec3 localPos = invBaseRot * (partTc->position - basePos);
                    const glm::quat localRot = glm::normalize(invBaseRot * partTc->rotation);
                    const uint32_t subIdx = result.physicsSystem->AddMutableCompoundSubShape(
                        chassisRb->bodyID, localPos, localRot, subShape.GetPtr());
                    if (subIdx == UINT32_MAX) return;

                    Physics::SubShapeOverride ov;
                    ov.kind = kind;
                    ov.robotSlot = static_cast<int>(robotSlotIndex);
                    ov.name = name;
                    ov.materialName = partCol->materialName;
                    ov.localOrigin = JPH::Vec3(localPos.x, localPos.y, localPos.z);
                    joltContext->RegisterSubShapeOverride(chassisRb->bodyID, tag, ov);

                    AttachedChassisSubShape entry;
                    entry.entity = ent;
                    entry.subShapeIndex = subIdx;
                    entry.subShapeTag = tag;
                    entry.lastLocalPos = localPos;
                    entry.lastLocalRot = localRot;
                    result.attachedChassisSubShapes.push_back(entry);
                };

                for (const auto& link : manifest.links)
                {
                    if (link.isRoot) continue;
                    auto it = result.linkEntities.find(link.name);
                    if (it != result.linkEntities.end())
                    {
                        uint32_t linkFlags = Physics::Components::ColliderRoleFlags::IgnoreGround;
                        const auto* lc = scene.GetComponent<Physics::Components::ColliderComponent>(it->second);
                        if (!lc || (lc->roleFlags & Physics::Components::ColliderRoleFlags::Bumper) == 0u)
                        {
                            linkFlags |= Physics::Components::ColliderRoleFlags::IgnoreOtherRobot;
                        }
                        // Internal links (shafts, sprockets, hex stock)
                        // are not ball-facing surfaces. Attaching their
                        // solid auto-hulls to the dynamic chassis gave
                        // balls low internal levers to wedge under and
                        // lift/pitch the robot -- geometry a real ball
                        // can never reach past the frame/intake/basket.
                        // A link is ball-facing only if a mechanism or
                        // declared roller lives on it or it carries a
                        // ball_guide/bumper collider; those keep full
                        // two-way ball contact. Others still collide
                        // with field/other robots as before.
                        bool ballFacing = false;
                        for (const auto& mech : sidecar.mechanisms)
                        {
                            if (mech.parentLink == link.name || mech.visualLink == link.name)
                                ballFacing = true;
                        }
                        for (const auto& roller : declaredRollers.rollers)
                        {
                            if (roller.link == link.name)
                                ballFacing = true;
                        }
                        if (lc)
                        {
                            const uint32_t guideFlags =
                                Physics::Components::ColliderRoleFlags::BallGuide |
                                Physics::Components::ColliderRoleFlags::Bumper;
                            if ((lc->roleFlags & guideFlags) != 0u)
                                ballFacing = true;
                            for (const auto& sub : lc->subColliders)
                            {
                                if ((sub.roleFlags & guideFlags) != 0u)
                                    ballFacing = true;
                            }
                        }
                        if (!ballFacing)
                        {
                            linkFlags |= Physics::Components::ColliderRoleFlags::IgnoreBall;
                        }
                        attachPart(it->second, Physics::ContactDiag::BodyKind::RobotLink,
                                   link.name, linkFlags);
                    }
                }
                for (const auto& net : result.nets)
                {
                    for (const auto& seg : net.segments)
                    {
                        const std::string segName = net.config.name + "_span" + std::to_string(seg.spanIndex)
                            + "_seg" + std::to_string(seg.segmentIndex);
                        attachPart(seg.entity, Physics::ContactDiag::BodyKind::NetSegment,
                                   segName,
                                   Physics::Components::ColliderRoleFlags::IgnoreGround |
                                   Physics::Components::ColliderRoleFlags::IgnoreField |
                                   Physics::Components::ColliderRoleFlags::IgnoreOtherRobot);
                    }
                }
            }
        }

        result.sensorSystem = std::make_shared<Sensors::Systems::SensorSystem>(scene, joltContext);
        result.sensorSystem->RegisterOwnedEntities(result.ownedEntities);
        result.sensorSystem->SetChassisEntity(result.chassisEntity);
        for (const auto& [name, entity] : result.linkEntities)
        {
            result.sensorSystem->AddRobotLink(entity);
        }

        result.isSuccess = true;
        return result;
    }

    AssembledRobot RobotAssembler::AssembleFromFiles(const std::string& manifestPath,
        const std::string& sidecarPath,
        const std::string& materialsPath,
        const glm::vec3& worldSpawnPosition,
        const glm::quat& worldSpawnOrientation,
        const std::string& calibratedPath,
        Physics::Systems::PhysicsSystem* externalPhysicsSystem,
        uint32_t robotSlotIndex,
        Interaction::Systems::FlightAerodynamicsSystem* externalFlightAeroSystem)
    {
        Schema::RobotSchemaLoader loader;
        if (!loader.LoadRobot(manifestPath, sidecarPath, materialsPath, calibratedPath))
        {
            AssembledRobot failure;
            failure.isSuccess = false;
            failure.errorMessage = "Failed to load and validate Schema v1 files";
            return failure;
        }

        const auto* calPtr = loader.GetCalibrationOverlay().IsEmpty() ? nullptr : &loader.GetCalibrationOverlay();
        return Assemble(loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(),
            worldSpawnPosition, worldSpawnOrientation, calPtr, &loader.GetBaseSourceHashes(),
            externalPhysicsSystem, robotSlotIndex, externalFlightAeroSystem);
    }

    AssembledRobot RobotAssembler::AssembleFromStrings(std::string_view manifestStr,
        std::string_view sidecarStr,
        std::string_view materialsStr,
        const glm::vec3& worldSpawnPosition,
        const glm::quat& worldSpawnOrientation,
        Physics::Systems::PhysicsSystem* externalPhysicsSystem,
        uint32_t robotSlotIndex,
        Interaction::Systems::FlightAerodynamicsSystem* externalFlightAeroSystem)
    {
        Schema::RobotSchemaLoader loader;
        if (!loader.LoadRobotFromStrings(manifestStr, sidecarStr, materialsStr))
        {
            AssembledRobot failure;
            failure.isSuccess = false;
            std::string err = "Failed to load and validate Schema v1 from embedded strings:\n";
            for (const auto& error : loader.GetErrors())
            {
                err += " - " + error + "\n";
            }
            failure.errorMessage = err;
            return failure;
        }

        return Assemble(loader.GetManifest(), loader.GetSidecar(), loader.GetMaterials(),
            worldSpawnPosition, worldSpawnOrientation, nullptr, nullptr,
            externalPhysicsSystem, robotSlotIndex, externalFlightAeroSystem);
    }

    void RobotAssembler::UpdateNetTransforms(AssembledRobot& robot)
    {
        if (!robot.scene || robot.nets.empty()) return;
        Core::ECS::Core::Scene& scene = *robot.scene;
        const glm::dvec3 downEngine(0.0, -1.0, 0.0);

        struct CachedLinkPose
        {
            Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
            glm::vec3 pos{ 0.0f };
            glm::quat rot{ 1.0f, 0.0f, 0.0f, 0.0f };
        };

        std::array<CachedLinkPose, 8> linkCache;
        size_t linkCacheCount = 0;

        auto anchorWorld = [&](const NetAnchorRuntime& anchor) -> glm::dvec3 {
            const auto e = anchor.linkEntity;
            if (e == Core::ECS::Core::invalidEntity)
            {
                return glm::dvec3(anchor.localOffsetEngine);
            }
            for (size_t i = 0; i < linkCacheCount; ++i)
            {
                if (linkCache[i].entity == e)
                {
                    return glm::dvec3(linkCache[i].pos + (linkCache[i].rot * anchor.localOffsetEngine));
                }
            }
            glm::vec3 pos(0.0f);
            glm::quat rot(1.0f, 0.0f, 0.0f, 0.0f);
            if (scene.IsEntityValid(e))
            {
                if (const auto* wt = scene.GetComponent<Core::ECS::Components::WorldTransformComponent>(e))
                {
                    pos = wt->worldPosition;
                    rot = wt->worldRotation;
                }
                else if (const auto* tc = scene.GetComponent<Core::ECS::Components::TransformComponent>(e))
                {
                    pos = tc->position;
                    rot = tc->rotation;
                }
            }
            if (linkCacheCount < linkCache.size())
            {
                linkCache[linkCacheCount++] = { e, pos, rot };
            }
            return glm::dvec3(pos + (rot * anchor.localOffsetEngine));
        };

        std::array<Schema::NetGeometry::StationEdge, 32> stationStack;
        std::vector<Schema::NetGeometry::StationEdge> stationHeap;

        for (const auto& net : robot.nets)
        {
            const size_t stationCount = net.stations.size();
            if (stationCount < 2) continue;

            Schema::NetGeometry::StationEdge* stationEdges = stationStack.data();
            if (stationCount > stationStack.size())
            {
                stationHeap.resize(stationCount);
                stationEdges = stationHeap.data();
            }
            for (size_t s = 0; s < stationCount; ++s)
            {
                stationEdges[s] = { anchorWorld(net.stations[s].left), anchorWorld(net.stations[s].right) };
            }

            const double sagM = net.config.sagM;
            const int segsPerSpan = net.config.segmentsPerSpan > 0 ? net.config.segmentsPerSpan : 1;
            const double invN = 1.0 / static_cast<double>(segsPerSpan);

            int cachedSpan = -1;
            int expectedNextSeg = -1;
            Schema::NetGeometry::StationEdge edgeA, edgeB, prevEndEdge;

            for (const auto& segment : net.segments)
            {
                if (segment.spanIndex != cachedSpan)
                {
                    cachedSpan = segment.spanIndex;
                    edgeA = stationEdges[static_cast<size_t>(cachedSpan)];
                    edgeB = stationEdges[static_cast<size_t>(cachedSpan) + 1];
                    expectedNextSeg = -1;
                }

                const int idx = segment.segmentIndex;
                const Schema::NetGeometry::StationEdge e0 = (idx == expectedNextSeg)
                    ? prevEndEdge
                    : Schema::NetGeometry::EdgeAt(edgeA, edgeB, static_cast<double>(idx) * invN, sagM, downEngine);
                const Schema::NetGeometry::StationEdge e1 = Schema::NetGeometry::EdgeAt(
                    edgeA, edgeB, static_cast<double>(idx + 1) * invN, sagM, downEngine);
                prevEndEdge = e1;
                expectedNextSeg = idx + 1;

                const auto pose = Schema::NetGeometry::PoseBetweenEdges(e0, e1);
                const glm::vec3 centerF(pose.center);
                const glm::quat rotF(pose.rotation);

                if (auto* tc = scene.GetComponent<Core::ECS::Components::TransformComponent>(segment.entity))
                {
                    tc->position = centerF;
                    tc->rotation = rotF;
                }
                if (auto* wt = scene.GetComponent<Core::ECS::Components::WorldTransformComponent>(segment.entity))
                {
                    wt->worldPosition = centerF;
                    wt->worldRotation = rotF;
                }
            }
        }
    }

    void RobotAssembler::StepPrePhysicsIsolatedPlant(AssembledRobot& robot, double dt, bool includeJointAndNetFk)
    {
        const bool prof = Telemetry::SliceProfiler::IsEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();

        // Stage 2: ElevatorSystem, MechanismSystem, DifferentialMechanismSystem
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preElevMechDiffNs);
            if (robot.mechanismsEnabled && robot.elevatorSystem)
            {
                robot.elevatorSystem->FixedUpdate(dt);
            }
            if (robot.mechanismsEnabled && robot.mechanismSystem)
            {
                robot.mechanismSystem->FixedUpdate(dt);
            }
            if (robot.mechanismsEnabled && robot.differentialSystem)
            {
                robot.differentialSystem->FixedUpdate(dt);
            }
        }

        // Stage 3c: JointKinematicsSystem & net visuals when Jolt will step.
        if (includeJointAndNetFk && robot.jointKinematicsSystem)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preJointKinematics1Ns);
            robot.jointKinematicsSystem->FixedUpdate(dt);
        }
        if (includeJointAndNetFk)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preNetTransforms1Ns);
            UpdateNetTransforms(robot);
        }
    }

    void RobotAssembler::StepPrePhysicsRollersAndDynamics(AssembledRobot& robot, double dt, double rollerDt)
    {
        const bool prof = Telemetry::SliceProfiler::IsEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();

        const double effectiveRollerDt = (rollerDt < 0.0) ? dt : rollerDt;
        const bool joltStepActive = (effectiveRollerDt > 0.0);

        // Keep child-link and net subshapes inside the chassis MutableCompoundShape synchronized
        // with their forward-kinematic transforms in base_link local coordinates.
        if (joltStepActive && robot.scene && robot.physicsSystem && !robot.attachedChassisSubShapes.empty())
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preAttachedSubShapesNs);
            auto* chassisRb = robot.scene->GetComponent<Physics::Components::RigidBodyComponent>(robot.chassisEntity);
            auto* chassisTc = robot.scene->GetComponent<Core::ECS::Components::TransformComponent>(robot.chassisEntity);
            if (chassisRb && chassisTc && !chassisRb->bodyID.IsInvalid())
            {
                const glm::vec3 basePos = chassisTc->position;
                const glm::quat baseRot = chassisTc->rotation;
                const glm::quat invBaseRot = glm::conjugate(baseRot);
                auto& updates = robot.scratchSubShapeUpdates;
                updates.clear();
                Physics::JoltContext& joltCtx = robot.physicsSystem->GetJoltContext();

                for (auto& entry : robot.attachedChassisSubShapes)
                {
                    auto* partTc = robot.scene->GetComponent<Core::ECS::Components::TransformComponent>(entry.entity);
                    if (!partTc) continue;

                    const glm::vec3 localPos = invBaseRot * (partTc->position - basePos);
                    glm::quat localRot = glm::normalize(invBaseRot * partTc->rotation);
                    if (glm::dot(localRot, entry.lastLocalRot) < 0.0f)
                    {
                        localRot = -localRot;
                    }

                    if (localPos == entry.lastLocalPos && localRot == entry.lastLocalRot)
                    {
                        if (entry.hadMotionLastStep)
                        {
                            joltCtx.UpdateSubShapeMotion(
                                chassisRb->bodyID, entry.subShapeTag,
                                JPH::Vec3(localPos.x, localPos.y, localPos.z),
                                JPH::Vec3::sZero(), JPH::Vec3::sZero());
                            entry.hadMotionLastStep = false;
                        }
                        continue;
                    }

                    const glm::vec3 dPos = localPos - entry.lastLocalPos;
                    const float cosHalf = std::clamp(std::abs(glm::dot(localRot, entry.lastLocalRot)), 0.0f, 1.0f);
                    const float angleRad = (cosHalf >= 1.0f) ? 0.0f : (2.0f * std::acos(cosHalf));
                    const bool moved = (glm::dot(dPos, dPos) > 1e-12f) || (angleRad > 1e-6f);

                    if (moved)
                    {
                        updates.push_back({ entry.subShapeIndex, localPos, localRot });
                        if (effectiveRollerDt > 1e-7)
                        {
                            const float invSubshapeDt = 1.0f / static_cast<float>(effectiveRollerDt);
                            const glm::vec3 vRel = dPos * invSubshapeDt;
                            glm::vec3 wRel(0.0f);
                            if (angleRad > 1e-6f)
                            {
                                const glm::quat dq = localRot * glm::conjugate(entry.lastLocalRot);
                                const glm::vec3 dqVec(dq.x, dq.y, dq.z);
                                const float vecLen = glm::length(dqVec);
                                if (vecLen > 1e-6f)
                                {
                                    wRel = (dqVec / vecLen) * (angleRad * invSubshapeDt);
                                }
                            }
                            joltCtx.UpdateSubShapeMotion(
                                chassisRb->bodyID, entry.subShapeTag,
                                JPH::Vec3(localPos.x, localPos.y, localPos.z),
                                JPH::Vec3(vRel.x, vRel.y, vRel.z),
                                JPH::Vec3(wRel.x, wRel.y, wRel.z));
                        }
                        entry.lastLocalPos = localPos;
                        entry.lastLocalRot = localRot;
                        entry.hadMotionLastStep = true;
                    }
                    else if (entry.hadMotionLastStep)
                    {
                        joltCtx.UpdateSubShapeMotion(
                            chassisRb->bodyID, entry.subShapeTag,
                            JPH::Vec3(localPos.x, localPos.y, localPos.z),
                            JPH::Vec3::sZero(), JPH::Vec3::sZero());
                        entry.hadMotionLastStep = false;
                    }
                }

                if (!updates.empty())
                {
                    robot.physicsSystem->UpdateMutableCompoundSubShapes(chassisRb->bodyID, updates);
                }
            }
        }

        // Stage 3c: RollerContactSystem (Physical compliant roller contact & signed motor load torque).
        // Only runs when Jolt will step this substep (effectiveRollerDt > 0), preventing
        // multiple Jolt AddForce accumulations across 1 kHz plant substeps.
        if (robot.mechanismsEnabled && robot.collisionEnabled && robot.scene && joltStepActive)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preRollerUpdateNs);
            Interaction::Systems::RollerContactSystem::UpdateRollerContacts(*robot.scene, robot, effectiveRollerDt);
        }

        // Stage 4: FlywheelSystem (Sub-stepped 1D rotational ODEs and 200 Hz accumulated body reaction recoil)
        if (robot.mechanismsEnabled && robot.flywheelSystem)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preFlywheelNs);
            robot.flywheelSystem->FixedUpdate(dt, joltStepActive, joltStepActive);
        }

        // Stage 5: CompositeMassSystem (Dynamic CoM and Parallel Axis Theorem handoff to swerve model).
        // Reads Jolt body poses updated on the previous outer Jolt step (or initial spawn), so refreshing
        // more than once per Jolt step only re-reads frozen poses.
        if (robot.compositeMassNeedsRefresh && robot.compositeMassSystem)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preCompositeMassNs);
            robot.compositeMassSystem->FixedUpdate(dt);
            robot.compositeMassNeedsRefresh = false;
        }

        // Stage 6: SwerveDriveSystem (6-DOF analytic swerve solver and midpoint velocity handoff)
        if (robot.swerveSystem)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preSwerveNs);
            robot.swerveSystem->FixedUpdate(dt, rollerDt);
        }

        // Stage 6a: ElectricalSystem aggregates this step's fresh swerve +
        // mechanism currents and updates the single battery bus once.
        // Consumers read the new voltage next step (1 ms coupling latency).
        if (robot.electricalSystem)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.preElectricalNs);
            robot.electricalSystem->FixedUpdate(dt);
        }
    }

    void RobotAssembler::StepPrePhysicsPipeline(AssembledRobot& robot, double dt, double rollerDt)
    {
        SIM_PROFILE_SCOPE("RobotAssembler::StepPrePhysicsPipeline");
        const double effectiveRollerDt = (rollerDt < 0.0) ? dt : rollerDt;
        const bool joltStepActive = (effectiveRollerDt > 0.0);
        StepPrePhysicsIsolatedPlant(robot, dt, joltStepActive);
        StepPrePhysicsRollersAndDynamics(robot, dt, rollerDt);
    }

    void RobotAssembler::FinalizeAnalyticRollers(AssembledRobot& robot)
    {
        if (robot.mechanismsEnabled && robot.collisionEnabled && robot.scene)
        {
            const bool prof = Telemetry::SliceProfiler::IsEnabled();
            auto& profStats = Telemetry::SliceProfiler::Mutable();
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.postRollerFinalizeNs);
            Interaction::Systems::RollerContactSystem::FinalizeAnalyticContacts(*robot.scene, robot);
        }
    }

    void RobotAssembler::StepPostPhysicsIsolated(AssembledRobot& robot, double dt, bool runPostJoltFk)
    {
        const bool prof = Telemetry::SliceProfiler::IsEnabled();
        auto& profStats = Telemetry::SliceProfiler::Mutable();

        if (runPostJoltFk)
        {
            if (robot.jointKinematicsSystem)
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.postJointKinematics2Ns);
                robot.jointKinematicsSystem->FixedUpdate(dt);
            }
            {
                Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.postNetTransforms2Ns);
                UpdateNetTransforms(robot);
            }
        }

        if (robot.sensorSystem)
        {
            Telemetry::SliceProfiler::ScopedNs scope(prof, profStats.postSensorsNs);
            robot.sensorSystem->FixedUpdate(dt, runPostJoltFk);
        }

        if (runPostJoltFk)
        {
            robot.compositeMassNeedsRefresh = true;
        }
    }

    void RobotAssembler::StepPostPhysicsPipeline(AssembledRobot& robot, double dt, bool finalizeRollers)
    {
        SIM_PROFILE_SCOPE("RobotAssembler::StepPostPhysicsPipeline");
        if (finalizeRollers)
        {
            FinalizeAnalyticRollers(robot);
        }
        StepPostPhysicsIsolated(robot, dt, finalizeRollers);
    }

    void RobotAssembler::StepPipeline(AssembledRobot& robot, double dt)
    {
        SIM_PROFILE_SCOPE("RobotAssembler::StepPipeline");

        StepPrePhysicsPipeline(robot, dt);

        // Stage 6b: FlightAerodynamicsSystem (Scene-level aerodynamic drag & Magnus lift pass)
        if (!robot.usesExternalFlightAero && robot.flightAerodynamicsSystem)
        {
            robot.flightAerodynamicsSystem->FixedUpdate(dt);
        }

        // Stage 7: PhysicsSystem (Jolt rigid body step and ECS transform sync)
        if (!robot.usesExternalPhysics && robot.physicsSystem)
        {
            robot.physicsSystem->FixedUpdate(dt);
        }

        StepPostPhysicsPipeline(robot, dt);
    }

    void RobotAssembler::ApplyInputs(AssembledRobot& robot, const Control::SimInputs& inputs, Core::ECS::Core::Scene& scene)
    {
        SIM_PROFILE_SCOPE("RobotAssembler::ApplyInputs");

        const double busVoltage = (robot.electricalSystem && robot.electricalSystem->GetTerminalVoltage() > 1.0)
            ? robot.electricalSystem->GetTerminalVoltage()
            : 12.6;

        auto resolveCommandVoltage = [&](const Control::MotorCommand& cmd,
            const Actuation::DCMotorModel& motor, double rotorRadPerSec) -> double
        {
            switch (cmd.mode)
            {
            case Control::MotorControlMode::Voltage:
                return std::clamp(cmd.demand, -busVoltage, busVoltage);
            case Control::MotorControlMode::DutyCycle:
                return std::clamp(cmd.demand, -1.0, 1.0) * busVoltage;
            case Control::MotorControlMode::TorqueCurrent:
            {
                double r = motor.GetResistance();
                double ke = motor.GetBackEmfConstantKe();
                double amps = std::clamp(cmd.demand, -cmd.statorCurrentLimit, cmd.statorCurrentLimit);
                return std::clamp(amps * r + ke * rotorRadPerSec, -busVoltage, busVoltage);
            }
            case Control::MotorControlMode::Disabled:
                return 0.0;
            default:
                return std::clamp(cmd.demand, -busVoltage, busVoltage);
            }
        };

        auto resolveElevatorVoltage = [&](const Control::MotorCommand& cmd,
            const Mechanisms::Components::ElevatorComponent& elev) -> double
        {
            if (cmd.mode == Control::MotorControlMode::TorqueCurrent)
            {
                const double drumRadS = elev.totalCarriageVelocityMps / std::max(1e-4, elev.drumRadiusM);
                return resolveCommandVoltage(cmd, elev.motorModel, drumRadS * elev.gearRatio);
            }
            return resolveCommandVoltage(cmd, elev.motorModel, 0.0);
        };

        // 1. Forward to Swerve Drivetrain System
        if (robot.swerveSystem)
        {
            robot.swerveSystem->SetInputs(inputs);
        }

        // Mechanisms off (drive-only environment): mechanism
        // demands are ignored entirely, so no phantom mechanism
        // current reaches the battery either.
        if (!robot.mechanismsEnabled)
        {
            return;
        }

        auto applyElevator = [&](Mechanisms::Components::ElevatorComponent& elev)
        {
            if (elev.actuatorType == Mechanisms::Components::ActuatorType::Servo)
            {
                if (elev.pwmChannel < Control::MAX_PWM_CHANNELS && inputs.pwmCommands[elev.pwmChannel].isServo)
                {
                    elev.servoModel.SetTargetNormalized(inputs.pwmCommands[elev.pwmChannel].position);
                }
                else
                {
                    uint32_t slot = elev.GetPrimaryMotorSlot();
                    if (slot < Control::MAX_MOTOR_SLOTS && inputs.motorCommands[slot].mode != Control::MotorControlMode::Disabled)
                    {
                        elev.servoModel.SetTargetNormalized(0.5 + 0.5 * std::clamp(inputs.motorCommands[slot].demand / 12.0, -1.0, 1.0));
                    }
                }
            }
            else
            {
                uint32_t slot = elev.GetPrimaryMotorSlot();
                if (slot < Control::MAX_MOTOR_SLOTS)
                {
                    elev.commandedVoltage = resolveElevatorVoltage(inputs.motorCommands[slot], elev);
                    elev.brakeMode = (inputs.motorCommands[slot].neutralMode == Control::NeutralMode::Brake);
                    elev.statorCurrentLimitA = inputs.motorCommands[slot].statorCurrentLimit;
                    elev.supplyCurrentLimitA = inputs.motorCommands[slot].supplyCurrentLimit;
                }
            }
        };

        auto applyArm = [&](Mechanisms::Components::ArmComponent& arm)
        {
            if (arm.actuatorType == Mechanisms::Components::ActuatorType::Servo)
            {
                if (arm.pwmChannel < Control::MAX_PWM_CHANNELS && inputs.pwmCommands[arm.pwmChannel].isServo)
                {
                    arm.servoModel.SetTargetNormalized(inputs.pwmCommands[arm.pwmChannel].position);
                }
                else
                {
                    uint32_t slot = arm.GetPrimaryMotorSlot();
                    if (slot < Control::MAX_MOTOR_SLOTS && inputs.motorCommands[slot].mode != Control::MotorControlMode::Disabled)
                    {
                        arm.servoModel.SetTargetAngle(inputs.motorCommands[slot].demand);
                    }
                }
            }
            else
            {
                uint32_t slot = arm.GetPrimaryMotorSlot();
                if (slot < Control::MAX_MOTOR_SLOTS)
                {
                    const auto& cmd = inputs.motorCommands[slot];
                    const double rotorRadS = (cmd.mode == Control::MotorControlMode::TorqueCurrent)
                        ? (arm.currentVelocityRadPerSec * arm.gearRatio)
                        : 0.0;
                    arm.commandedVoltage = resolveCommandVoltage(cmd, arm.motorModel, rotorRadS);
                    arm.brakeMode = (cmd.neutralMode == Control::NeutralMode::Brake);
                    arm.statorCurrentLimitA = cmd.statorCurrentLimit;
                    arm.supplyCurrentLimitA = cmd.supplyCurrentLimit;
                }
            }
        };

        auto applyDifferential = [&](Mechanisms::Components::DifferentialComponent& diff)
        {
            if (diff.actuatorType == Mechanisms::Components::ActuatorType::Servo)
            {
                if (diff.pwmChannelA < Control::MAX_PWM_CHANNELS && inputs.pwmCommands[diff.pwmChannelA].isServo)
                {
                    diff.servoModelA.SetTargetNormalized(inputs.pwmCommands[diff.pwmChannelA].position);
                }
                if (diff.pwmChannelB < Control::MAX_PWM_CHANNELS && inputs.pwmCommands[diff.pwmChannelB].isServo)
                {
                    diff.servoModelB.SetTargetNormalized(inputs.pwmCommands[diff.pwmChannelB].position);
                }
            }
            else
            {
                if (diff.motorSlotA < Control::MAX_MOTOR_SLOTS)
                {
                    diff.commandedVoltageA = resolveCommandVoltage(
                        inputs.motorCommands[diff.motorSlotA], diff.motorModelA, diff.motorRotorSpeedsRadS.x);
                    diff.brakeModeA = (inputs.motorCommands[diff.motorSlotA].neutralMode == Control::NeutralMode::Brake);
                    diff.statorCurrentLimitA = inputs.motorCommands[diff.motorSlotA].statorCurrentLimit;
                    diff.supplyCurrentLimitA = inputs.motorCommands[diff.motorSlotA].supplyCurrentLimit;
                }
                if (diff.motorSlotB < Control::MAX_MOTOR_SLOTS)
                {
                    diff.commandedVoltageB = resolveCommandVoltage(
                        inputs.motorCommands[diff.motorSlotB], diff.motorModelB, diff.motorRotorSpeedsRadS.y);
                    diff.brakeModeB = (inputs.motorCommands[diff.motorSlotB].neutralMode == Control::NeutralMode::Brake);
                    diff.statorCurrentLimitB = inputs.motorCommands[diff.motorSlotB].statorCurrentLimit;
                    diff.supplyCurrentLimitB = inputs.motorCommands[diff.motorSlotB].supplyCurrentLimit;
                }
            }
        };

        auto applyServo = [&](Actuation::Components::ServoComponent& servo)
        {
            if (servo.pwmChannel < Control::MAX_PWM_CHANNELS && inputs.pwmCommands[servo.pwmChannel].isServo)
            {
                if (servo.servoModel.GetMode() == Actuation::ServoMode::Continuous)
                {
                    servo.servoModel.SetSpeed(inputs.pwmCommands[servo.pwmChannel].speed);
                }
                else
                {
                    servo.servoModel.SetTargetNormalized(inputs.pwmCommands[servo.pwmChannel].position);
                }
            }
        };

        auto applyFlywheel = [&](Mechanisms::Components::FlywheelComponent& fw)
        {
            uint32_t slot = fw.GetPrimaryMotorSlot();
            if (slot < Control::MAX_MOTOR_SLOTS)
            {
                const auto& cmd = inputs.motorCommands[slot];
                const double rotorRadS = (cmd.mode == Control::MotorControlMode::TorqueCurrent)
                    ? (fw.angularVelocityRadPerSec * fw.gearRatio)
                    : 0.0;
                fw.commandedVoltage = resolveCommandVoltage(cmd, fw.motorModel, rotorRadS);
                fw.brakeMode = (cmd.neutralMode == Control::NeutralMode::Brake);
                fw.statorCurrentLimitA = cmd.statorCurrentLimit;
                fw.supplyCurrentLimitA = cmd.supplyCurrentLimit;
            }
        };

        if (robot.ownedEntities.empty())
        {
            scene.Each<Mechanisms::Components::ElevatorComponent>(
                [&](Core::ECS::Core::Entity, Mechanisms::Components::ElevatorComponent& elev) { applyElevator(elev); });
            scene.Each<Mechanisms::Components::ArmComponent>(
                [&](Core::ECS::Core::Entity, Mechanisms::Components::ArmComponent& arm) { applyArm(arm); });
            scene.Each<Mechanisms::Components::DifferentialComponent>(
                [&](Core::ECS::Core::Entity, Mechanisms::Components::DifferentialComponent& diff) { applyDifferential(diff); });
            scene.Each<Actuation::Components::ServoComponent>(
                [&](Core::ECS::Core::Entity, Actuation::Components::ServoComponent& servo) { applyServo(servo); });
            scene.Each<Mechanisms::Components::FlywheelComponent>(
                [&](Core::ECS::Core::Entity, Mechanisms::Components::FlywheelComponent& fw) { applyFlywheel(fw); });
        }
        else
        {
            if (robot.cachedInputOwnedCount != robot.ownedEntities.size())
            {
                robot.cachedInputElevators.clear();
                robot.cachedInputArms.clear();
                robot.cachedInputDifferentials.clear();
                robot.cachedInputServos.clear();
                robot.cachedInputFlywheels.clear();
                for (auto entity : robot.ownedEntities)
                {
                    if (scene.HasComponent<Mechanisms::Components::ElevatorComponent>(entity)) robot.cachedInputElevators.push_back(entity);
                    if (scene.HasComponent<Mechanisms::Components::ArmComponent>(entity)) robot.cachedInputArms.push_back(entity);
                    if (scene.HasComponent<Mechanisms::Components::DifferentialComponent>(entity)) robot.cachedInputDifferentials.push_back(entity);
                    if (scene.HasComponent<Actuation::Components::ServoComponent>(entity)) robot.cachedInputServos.push_back(entity);
                    if (scene.HasComponent<Mechanisms::Components::FlywheelComponent>(entity)) robot.cachedInputFlywheels.push_back(entity);
                }
                robot.cachedInputOwnedCount = robot.ownedEntities.size();
            }

            for (auto entity : robot.cachedInputElevators)
            {
                if (auto* elev = scene.GetComponent<Mechanisms::Components::ElevatorComponent>(entity)) applyElevator(*elev);
            }
            for (auto entity : robot.cachedInputArms)
            {
                if (auto* arm = scene.GetComponent<Mechanisms::Components::ArmComponent>(entity)) applyArm(*arm);
            }
            for (auto entity : robot.cachedInputDifferentials)
            {
                if (auto* diff = scene.GetComponent<Mechanisms::Components::DifferentialComponent>(entity)) applyDifferential(*diff);
            }
            for (auto entity : robot.cachedInputServos)
            {
                if (auto* servo = scene.GetComponent<Actuation::Components::ServoComponent>(entity)) applyServo(*servo);
            }
            for (auto entity : robot.cachedInputFlywheels)
            {
                if (auto* fw = scene.GetComponent<Mechanisms::Components::FlywheelComponent>(entity)) applyFlywheel(*fw);
            }
        }
    }

    void RobotAssembler::AssembleOutputs(AssembledRobot& robot, Control::SimOutputs& out)
    {
        if (robot.sensorSystem && &robot.sensorSystem->GetOutputs() != &out)
        {
            out = robot.sensorSystem->GetOutputs();
        }
        if (robot.swerveSystem)
        {
            const auto& swerveOut = robot.swerveSystem->GetOutputs();
            for (uint32_t i = 0; i < DeviceSlotMap::SwerveMotorSlotCount(); ++i)
            {
                out.encoderPositions[i] = swerveOut.encoderPositions[i];
                out.encoderVelocities[i] = swerveOut.encoderVelocities[i];
                out.rotorPositionsRot[i] = swerveOut.rotorPositionsRot[i];
                out.rotorVelocitiesRps[i] = swerveOut.rotorVelocitiesRps[i];
                out.motorCurrents[i] = swerveOut.motorCurrents[i];
            }
            const size_t moduleCount = robot.deviceSlotMap ? robot.deviceSlotMap->SwerveModuleCount() : 0;
            for (size_t i = 0; i < moduleCount && i < Control::MAX_CANCODER_SLOTS; ++i)
            {
                out.cancoderPositionsRot[i] = swerveOut.cancoderPositionsRot[i];
                out.cancoderVelocitiesRps[i] = swerveOut.cancoderVelocitiesRps[i];
            }
            // Gyro fields are NOT copied from the swerve plant: the
            // SensorSystem primary IMU is the single gyro producer.
        }
        if (robot.electricalSystem)
        {
            out.batteryTerminalVoltage = robot.electricalSystem->GetTerminalVoltage();
            out.totalBusCurrent = robot.electricalSystem->GetTotalCurrent();
            out.isBrownedOut = robot.electricalSystem->IsBrownedOut();
            out.regulatedRailVoltageV = robot.electricalSystem->GetRegulatedRailVoltage();
            out.regulatedRailCurrentA = robot.electricalSystem->GetRegulatedRailCurrent();
            out.isRegulatedRailBrownedOut = robot.electricalSystem->IsRegulatedRailBrownedOut();
            
        }
    }

    void RobotAssembler::TeardownRobot(AssembledRobot& robot)
    {
        if (robot.jointKinematicsSystem) { robot.jointKinematicsSystem.reset(); }
        robot.swerveSystem.reset();
        robot.dispatcher.reset();
        robot.electricalSystem.reset();
        robot.elevatorSystem.reset();
        robot.mechanismSystem.reset();
        robot.differentialSystem.reset();
        robot.flywheelSystem.reset();
        robot.compositeMassSystem.reset();
        robot.flightAerodynamicsSystem.reset();
        robot.sensorSystem.reset();

        if (robot.scene)
        {
            // Destroy exactly the entities Assemble created (incl. coupling /
            // four-bar closure entities absent from the named maps), newest
            // first. Pre-existing scene entities (ground) are untouched.
            for (auto it = robot.ownedEntities.rbegin(); it != robot.ownedEntities.rend(); ++it)
            {
                if (*it != Core::ECS::Core::invalidEntity && robot.scene->IsEntityValid(*it))
                {
                    if (robot.physicsSystem) robot.physicsSystem->DestroyBody(*it);
                    robot.scene->DestroyEntity(*it);
                }
            }
        }
        if (robot.usesExternalPhysics && robot.physicsSystem)
        {
            robot.physicsSystem->UnregisterOwnedEntities(robot.ownedEntities);
        }
        robot.scratchSubShapeUpdates.clear();
        robot.rollerScratch.reset();
        robot.physicsSystem.reset();
        robot.slotIndex = 0;
        robot.usesExternalPhysics = false;
        robot.usesExternalFlightAero = false;
        robot.ownedEntities.clear();
        robot.nets.clear();
        robot.rollerEntities.clear();
        robot.sensorEntities.clear();
        robot.mechanismEntities.clear();
        robot.jointEntities.clear();
        robot.linkEntities.clear();
        robot.chassisEntity = Core::ECS::Core::invalidEntity;
        robot.batteryEntity = Core::ECS::Core::invalidEntity;
        robot.rootLinkEntity = Core::ECS::Core::invalidEntity;
        robot.deviceSlotMap.reset();
        robot.robotName.clear();
        robot.scene = nullptr;
        robot.isSuccess = false;
    }
}