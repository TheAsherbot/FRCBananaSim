/**
 * @file PassageClearanceTest.h
 * @brief Headless verification of robot internal passage clearance for game pieces.
 */

#pragma once

#include "TestFramework.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"
#include <glm/vec3.hpp>
#include <vector>
#include <string>

namespace FRCBananaSim::Tests
{
    /**
     * @struct PassageClearanceResult
     * @brief Detailed result of passage clearance sweep along waypoints.
     */
    struct PassageClearanceResult
    {
        bool isClear{ false };
        double minClearanceM{ 0.0 };
        glm::vec3 worstPoint{ 0.0f };
        std::string worstColliderName;
        std::vector<std::string> blockingColliders;
        size_t totalWaypointsTested{ 0 };
        size_t waypointsBlocked{ 0 };
    };

    /**
     * @brief Evaluates clearance of a sphere of radius @p sphereRadiusM swept through @p waypointsM
     *        against all colliders defined in @p manifest.
     * @param manifest Loaded robot manifest.
     * @param waypointsM Sequence of 3D positions in robot space.
     * @param sphereRadiusM Radius of game piece (default 0.0762m for 6-inch ball).
     * @param requiredClearanceM Minimum positive clearance required (default 0.003m = 3mm).
     * @return Detailed clearance evaluation result.
     */
    PassageClearanceResult EvaluatePassageClearance(
        const Robot::Schema::RobotManifest& manifest,
        const std::vector<glm::vec3>& waypointsM,
        double sphereRadiusM = 0.0762,
        double requiredClearanceM = 0.003);

    /**
     * @brief Returns the manifest geometry the assembler actually builds:
     *        sidecar-removed colliders dropped, modified colliders
     *        substituted, collision-override extras appended, and
     *        mode-"none"/excluded-body links emptied, mirroring
     *        RobotAssembler's collider selection. Virtual bumper
     *        injection is not manifest geometry and stays out of this
     *        internal-passage lint.
     */
    Robot::Schema::RobotManifest BuildEffectivePassageManifest(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar);

    /**
     * @brief Executes the PassageClearanceTest suite.
     * @param ctx Test execution context.
     */
    void RunPassageClearanceTest(TestContext& ctx);
}
