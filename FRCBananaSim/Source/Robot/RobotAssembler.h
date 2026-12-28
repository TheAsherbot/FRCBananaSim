/**

 * @file RobotAssembler.h

 * @brief Master programmatic robot assembly constructing ECS hierarchies, physical bodies, and the 8-stage execution pipeline from Schema v1 data.

 */



#pragma once



#include "Core/ECS/Core/Scene.h"

#include "Core/ECS/Core/Entity.h"

#include "Physics/JoltContext.h"

#include "Robot/Schema/RobotManifest.h"

#include "Robot/Schema/RobotSidecar.h"

#include "Robot/Schema/MaterialLibrary.h"

#include "Robot/Schema/RobotSchemaLoader.h"
#include "Calibration/CalibrationOverlay.h"

#include "Bridge/SimDeviceDispatcher.h"
#include "Robot/DeviceSlotMap.h"

#include "Actuation/Systems/ElectricalSystem.h"

#include "Robot/Mechanisms/Systems/ElevatorSystem.h"

#include "Robot/Mechanisms/Systems/MechanismSystem.h"

#include "Robot/Mechanisms/Systems/FlywheelSystem.h"
#include "Robot/Mechanisms/Components/RollerComponent.h"

#include "Robot/Mechanisms/Systems/DifferentialMechanismSystem.h"

#include "Robot/Mechanisms/Systems/CompositeMassSystem.h"

#include "Robot/Drivetrain/Systems/SwerveDriveSystem.h"

#include "Physics/Systems/PhysicsSystem.h"
#include "Physics/Systems/JointKinematicsSystem.h"

#include "Robot/Sensors/Systems/SensorSystem.h"

#include "Interaction/Systems/FlightAerodynamicsSystem.h"

#include "Control/SimControlBoundary.h"



#include <glm/vec3.hpp>

#include <glm/gtc/quaternion.hpp>

#include <memory>
#include <optional>
#include <vector>

#include <string>

#include <unordered_map>



namespace FRCBananaSim::Interaction::Systems
{
    struct RollerContactScratch;
}

namespace FRCBananaSim::Robot

{

    /**

     * @struct AssembledRobot

     * @brief Collection of ECS entity handles, subsystems, and metadata for a Schema v1 assembled robot.

     */

    struct AttachedChassisSubShape
    {
        Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
        uint32_t subShapeIndex = 0;
        uint16_t subShapeTag = 0;
        glm::vec3 lastLocalPos{ 0.0f };
        glm::quat lastLocalRot{ 1.0f, 0.0f, 0.0f, 0.0f };
        bool hadMotionLastStep = false;
    };

    /** Runtime anchor: a link entity plus the anchor point in that link's
     * local ENGINE frame (converted from sidecar NWU at assembly, same
     * convention as roller centerLocalM). */
    struct NetAnchorRuntime
    {
        Core::ECS::Core::Entity linkEntity = Core::ECS::Core::invalidEntity;
        glm::vec3 localOffsetEngine{ 0.0f };
    };

    struct NetStationRuntime
    {
        NetAnchorRuntime left;
        NetAnchorRuntime right;
    };

    /** One pre-created kinematic segment box. Half-extents are fixed at
     * assembly (with overlap) so stretching never rebuilds shapes. */
    struct NetSegmentRuntime
    {
        Core::ECS::Core::Entity entity = Core::ECS::Core::invalidEntity;
        int spanIndex = 0;     ///< Station span: stations[span] -> stations[span+1]
        int segmentIndex = 0;  ///< Index within the span
        glm::vec3 halfExtents{ 0.0f };
    };

    /** A spawned net: config copy plus resolved anchors and segment entities.
     * Segment transforms are recomputed from live anchor positions after
     * joint FK each step; nothing allocates per frame. */
    struct NetRuntime
    {
        Schema::NetConfig config;
        std::vector<NetStationRuntime> stations;
        std::vector<NetSegmentRuntime> segments;
    };

    struct AssembledRobot

    {

        std::string robotName;

        Core::ECS::Core::Entity rootLinkEntity = Core::ECS::Core::invalidEntity;

        Core::ECS::Core::Entity chassisEntity = Core::ECS::Core::invalidEntity;

        Core::ECS::Core::Entity batteryEntity = Core::ECS::Core::invalidEntity;
        Core::ECS::Core::Scene* scene = nullptr;



        // Named lookup maps for links, joints, mechanisms, and sensors

        std::unordered_map<std::string, Core::ECS::Core::Entity> linkEntities;

        std::unordered_map<std::string, std::string> linkVisualMeshes;

        std::unordered_map<std::string, Core::ECS::Core::Entity> jointEntities;

        std::unordered_map<std::string, Core::ECS::Core::Entity> mechanismEntities;

        std::unordered_map<std::string, Core::ECS::Core::Entity> sensorEntities;

        std::unordered_map<std::string, Core::ECS::Core::Entity> rollerEntities;

        std::vector<NetRuntime> nets; ///< Spawned nets/covers (enabled only)
        std::vector<AttachedChassisSubShape> attachedChassisSubShapes; ///< Child link & net shapes mounted on chassis MutableCompoundShape.

        // Swerve Drivetrain Subsystem

        std::shared_ptr<Drivetrain::Systems::SwerveDriveSystem> swerveSystem;



        // SimDevice Dispatcher configured with CAN IDs from sidecar

        std::shared_ptr<Bridge::SimDeviceDispatcher> dispatcher;
        std::optional<DeviceSlotMap> deviceSlotMap;
        std::vector<Core::ECS::Core::Entity> ownedEntities; ///< Every entity Assemble created.

        // Lazy-cached component entity sublists for zero-allocation 1 kHz ApplyInputs.
        std::vector<Core::ECS::Core::Entity> cachedInputElevators;
        std::vector<Core::ECS::Core::Entity> cachedInputArms;
        std::vector<Core::ECS::Core::Entity> cachedInputDifferentials;
        std::vector<Core::ECS::Core::Entity> cachedInputServos;
        std::vector<Core::ECS::Core::Entity> cachedInputFlywheels;
        std::size_t cachedInputOwnedCount = 0;

        // Per-robot scratch storage for zero-alloc 200 Hz subshape & roller updates.
        std::vector<Physics::Systems::PhysicsSystem::MutableSubShapePoseUpdate> scratchSubShapeUpdates;
        std::shared_ptr<Interaction::Systems::RollerContactScratch> rollerScratch;



        // System Pointers in 8-Stage Order

        std::shared_ptr<Actuation::Systems::ElectricalSystem> electricalSystem;

        std::shared_ptr<Mechanisms::Systems::ElevatorSystem> elevatorSystem;

        std::shared_ptr<Mechanisms::Systems::MechanismSystem> mechanismSystem;

        std::shared_ptr<Mechanisms::Systems::DifferentialMechanismSystem> differentialSystem;

        std::shared_ptr<Mechanisms::Systems::FlywheelSystem> flywheelSystem;

        std::shared_ptr<Mechanisms::Systems::CompositeMassSystem> compositeMassSystem;

        std::shared_ptr<Interaction::Systems::FlightAerodynamicsSystem> flightAerodynamicsSystem;

        std::shared_ptr<Physics::Systems::PhysicsSystem> physicsSystem;
        std::shared_ptr<Physics::Systems::JointKinematicsSystem> jointKinematicsSystem;

        std::shared_ptr<Sensors::Systems::SensorSystem> sensorSystem;

        uint32_t slotIndex = 0;
        // Block 8C environment: mechanisms off = drive-only worker.
        // Elevator/mechanism/differential/flywheel/roller stages are
        // skipped (links hold pose via JointKinematics, mass still
        // counts); swerve + electrical always run.
        bool mechanismsEnabled = true;
        // Roster setup mode: chassis Jolt layer is SetupRobot
        // (Ground only) and analytic roller contact is off, so
        // start poses can overlap while configuring a match.
        bool collisionEnabled = true;
        bool usesExternalPhysics = false;
        bool usesExternalFlightAero = false;
        // True after Assemble() or after a Jolt physics step so CompositeMassSystem
        // refreshes once per Jolt update rather than re-reading frozen bodies at 1 kHz.
        bool compositeMassNeedsRefresh = true;

        bool isSuccess = false;

        std::string errorMessage;

    };



    /**
     * @struct AssembleOptions
     * @brief Optional behavioral overrides for specialized environments like MechanismBench.
     */
    struct AssembleOptions
    {
        bool pinRootKinematic = false; ///< Pin root/chassis link as BodyMotionType::Kinematic (zero gravity/recoil, active collisions)
        bool disableSwerve = false;    ///< Skip SwerveDriveSystem creation even if 4 swerve modules exist
    };

    /**
     * @class RobotAssembler

     * @brief Programmatically constructs the complete robot entity hierarchy and 8-stage pipeline from Schema v1 data.

     */

    class RobotAssembler

    {

    public:

        /**

         * @brief Constructs an assembler instance.

         * @param scene Reference to the governing ECS scene.

         * @param jolt Optional pointer to JoltContext for physical bodies and constraints.

         */

        RobotAssembler(Core::ECS::Core::Scene& scene, Physics::JoltContext* jolt = nullptr);



        /**

         * @brief Destructor.

         */

        ~RobotAssembler();



        /**

         * @brief Assembles a complete robot from pre-loaded Schema v1 structures.

         * @param manifest Loaded manifest.json specification.

         * @param sidecar Loaded sidecar.json electromechanical specification.

         * @param materials Loaded materials.json library.

         * @param worldSpawnPosition Spawn point in Engine world space (+Y Up, +Z Forward).

         * @param worldSpawnOrientation Spawn rotation quaternion in Engine world space.

         * @return AssembledRobot containing entity handles and system references.

         */

        AssembledRobot Assemble(const Schema::RobotManifest& manifest,
            const Schema::RobotSidecar& sidecar,
            const Schema::MaterialLibrary& materials,
            const glm::vec3& worldSpawnPosition = glm::vec3(0.0f, 0.20f, 0.0f),
            const glm::quat& worldSpawnOrientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
            const Calibration::CalibrationOverlay* calibration = nullptr,
            const Calibration::CalibrationSourceHashes* baseSourceHashes = nullptr,
            Physics::Systems::PhysicsSystem* externalPhysicsSystem = nullptr,
            uint32_t robotSlotIndex = 0,
            Interaction::Systems::FlightAerodynamicsSystem* externalFlightAeroSystem = nullptr,
            const AssembleOptions& options = AssembleOptions{});



        /**

         * @brief Convenience overload assembling directly from filepaths.

         * @param manifestPath Path to manifest.json.

         * @param sidecarPath Path to sidecar.json (or empty to infer from manifest directory).

         * @param materialsPath Path to materials.json (or empty to infer from Resources/Config/materials.json).

         * @param worldSpawnPosition Spawn point.

         * @param worldSpawnOrientation Spawn rotation.

         * @return AssembledRobot.

         */

        AssembledRobot AssembleFromFiles(const std::string& manifestPath,

            const std::string& sidecarPath = "",

            const std::string& materialsPath = "",

            const glm::vec3& worldSpawnPosition = glm::vec3(0.0f, 0.20f, 0.0f),

            const glm::quat& worldSpawnOrientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f),

            const std::string& calibratedPath = "",

            Physics::Systems::PhysicsSystem* externalPhysicsSystem = nullptr,

            uint32_t robotSlotIndex = 0,

            Interaction::Systems::FlightAerodynamicsSystem* externalFlightAeroSystem = nullptr);

        /**
         * @brief Convenience overload assembling directly from raw JSON strings (for standalone execution).
         * @param manifestStr Manifest JSON string.
         * @param sidecarStr Sidecar JSON string.
         * @param materialsStr Materials JSON string.
         * @param worldSpawnPosition Spawn point.
         * @param worldSpawnOrientation Spawn rotation.
         * @return AssembledRobot.
         */
        AssembledRobot AssembleFromStrings(std::string_view manifestStr,
            std::string_view sidecarStr = "",
            std::string_view materialsStr = "",
            const glm::vec3& worldSpawnPosition = glm::vec3(0.0f, 0.20f, 0.0f),
            const glm::quat& worldSpawnOrientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
            Physics::Systems::PhysicsSystem* externalPhysicsSystem = nullptr,
            uint32_t robotSlotIndex = 0,
            Interaction::Systems::FlightAerodynamicsSystem* externalFlightAeroSystem = nullptr);

        /** Advances stages 2..6a (mechanisms, rollers, flywheels, composite mass, swerve, electrical).
         *  rollerDt > 0 steps RollerContactSystem with rollerDt; rollerDt == 0 skips it (between Jolt steps);
         *  rollerDt < 0 defaults to dt. */
        static void StepPrePhysicsPipeline(AssembledRobot& robot, double dt, double rollerDt = -1.0);

        /** Stage 2..3c isolated pre-physics (Elev/Mech/Diff and optional JointKinematics + NetTransforms FK). */
        static void StepPrePhysicsIsolatedPlant(AssembledRobot& robot, double dt, bool includeJointAndNetFk);

        /** Stage 3c..6a shared-scene/Jolt pre-physics (attached subshapes, rollers, flywheel recoil, composite mass, swerve, electrical). */
        static void StepPrePhysicsRollersAndDynamics(AssembledRobot& robot, double dt, double rollerDt);

        /** Advances stages 7b..8 (analytic roller finalization, post-Jolt joint FK, sensors). */
        static void StepPostPhysicsPipeline(AssembledRobot& robot, double dt, bool finalizeRollers = true);

        /** Stage 7b shared-scene analytic roller finalization. */
        static void FinalizeAnalyticRollers(AssembledRobot& robot);

        /** Stage 7.5..8 isolated post-physics (post-Jolt JointKinematics + NetTransforms FK, sensors, refresh flag). */
        static void StepPostPhysicsIsolated(AssembledRobot& robot, double dt, bool runPostJoltFk);



        /**

         * @brief Advances all 8 pipeline systems for a step of duration dt.

         * @param robot Assembled robot structure holding system pointers.

         * @param dt Timestep in seconds (0.005 s for 200 Hz).

         */

        static void StepPipeline(AssembledRobot& robot, double dt);

        /** Recomputes every net segment transform from the current anchor
         * link poses. Called by the pipelines after joint FK; also safe to
         * call directly after moving links by hand. No allocations. */
        static void UpdateNetTransforms(AssembledRobot& robot);
        /** Shared Main/Playground output assembly. The SensorSystem
         * primary IMU is the single gyro producer; swerve plant gyro
         * fields are never copied over it. */
        static void AssembleOutputs(AssembledRobot& robot, Control::SimOutputs& out);



        /**

         * @brief Dispatches simulation inputs (CAN motor demands and PWM servo commands) to assembled subsystems and mechanisms.

         * @param robot Assembled robot structure holding subsystem references.

         * @param inputs Incoming control demands from bridge or autonomous scripts.

         * @param scene Reference to ECS scene.

         */

        static void ApplyInputs(AssembledRobot& robot, const Control::SimInputs& inputs, Core::ECS::Core::Scene& scene);

        /**
         * @brief Safely unloads and tears down an assembled robot, destroying physical constraints, rigid bodies, and ECS entities in proper dependency order.
         * @param robot Assembled robot to tear down.
         */
        static void TeardownRobot(AssembledRobot& robot);



    private:

        Core::ECS::Core::Scene& scene;

        Physics::JoltContext* joltContext = nullptr;

    };

}