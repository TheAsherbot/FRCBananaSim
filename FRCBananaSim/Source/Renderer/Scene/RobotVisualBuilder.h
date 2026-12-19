/**
 * @file RobotVisualBuilder.h
 * @brief Shared ECS visual builder for AssembledRobot entities (GLB meshes, colliders, rollers, swerve wheels, and nets).
 */

#pragma once

#include <filesystem>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include "Core/ECS/Core/Entity.h"

namespace FRCBananaSim::Core::ECS::Core
{
    class Scene;
}

namespace FRCBananaSim::Robot
{
    struct AssembledRobot;
}

namespace FRCBananaSim::Renderer
{
    struct RollerVisualBinding
    {
        Core::ECS::Core::Entity visualEntity{ Core::ECS::Core::invalidEntity };
        Core::ECS::Core::Entity driverEntity{ Core::ECS::Core::invalidEntity };
        glm::quat baseLocalRot{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 spinAxisLocal{ 1.0f, 0.0f, 0.0f };
        double speedRatio{ 1.0 };
        bool inverted{ false };
    };

    struct RobotVisualSets
    {
        std::vector<Core::ECS::Core::Entity> allEntities;
        std::vector<Core::ECS::Core::Entity> glbEntities;
        std::vector<Core::ECS::Core::Entity> bumperPrimitiveEntities;
        std::vector<Core::ECS::Core::Entity> coveredPrimitiveEntities;
        std::vector<Core::ECS::Core::Entity> uncoveredPrimitiveEntities;
    };

    void ApplyRobotVisualVisibility(
        Core::ECS::Core::Scene& scene,
        const RobotVisualSets& sets,
        bool hideSolidMeshes,
        bool renderRobotGlbMeshes,
        bool renderBumpersOnGlb);

    /**
     * @brief Populates child visual entities for GLB meshes, link colliders, rollers, and optionally net strand meshes.
     */
    void BuildAutoVisualsForRobot(
        Core::ECS::Core::Scene& scene,
        const Robot::AssembledRobot& robot,
        const std::filesystem::path& robotDir,
        bool hideSolidMeshes,
        bool renderRobotGlbMeshes,
        bool renderBumpersOnGlb,
        RobotVisualSets& outVisuals,
        std::vector<RollerVisualBinding>& outRollerVisuals,
        bool buildNetStrandEntities = false,
        // Alliance bumper color for the primitive bumper visuals.
        // Default red (Main/Playground); the game passes blue for its
        // blue-alliance robot without touching the sidecar.
        const glm::vec3& bumperColor = glm::vec3(0.84f, 0.14f, 0.16f));

    /**
     * @brief Creates unparented steer/wheel visual entities and binds SwerveModuleComponent entries on @p robot.chassisEntity
     * so SwerveDriveSystem::RenderUpdate() drives solid swerve wheels in the scene.
     */
    void AttachSwerveWheelVisuals(
        Core::ECS::Core::Scene& scene,
        Robot::AssembledRobot& robot,
        RobotVisualSets& ioVisuals,
        bool visible = true);
}
