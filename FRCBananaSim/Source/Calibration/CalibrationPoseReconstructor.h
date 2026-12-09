/**
 * @file CalibrationPoseReconstructor.h
 * @brief Headless articulated 3D pose reconstruction & bundle/replay interpolation for
 *        Left (Real Log) vs Right (1 kHz Sim Replay) side-by-side visualization and testing.
 */

#pragma once

#include "Calibration/LogBundleImporter.h"
#include "Calibration/ReplayRunner.h"
#include "Robot/Schema/RobotManifest.h"
#include "Robot/Schema/RobotSidecar.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <array>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace FRCBananaSim::Calibration
{
    enum class PrimitiveShapeType
    {
        Box = 0,
        Cylinder,
        Sphere
    };

    struct ReconstructedPrimitive
    {
        PrimitiveShapeType type = PrimitiveShapeType::Box;
        glm::vec3 centerWorld{0.0f};      ///< GL Y-Up Robot World frame (+X Right, +Y Up, +Z Front)
        glm::quat rotWorld{1.0f, 0.0f, 0.0f, 0.0f};
        glm::vec3 sizeParam{0.1f};        ///< Box: halfExtents xyz; Cylinder: (radius, halfLength along Y, radius); Sphere: radius
        glm::vec4 rgba{0.7f, 0.75f, 0.8f, 1.0f};
        std::string roleTag;
        std::string ownerLinkName;
    };

    struct ReconstructedModulePose
    {
        bool valid = false;
        glm::vec3 hubWorld{0.0f};
        glm::quat steerRotWorld{1.0f, 0.0f, 0.0f, 0.0f};
        double steerAngleRad = 0.0;
        double wheelRollRad = 0.0;
        double wheelRadiusM = 0.0508;
        double wheelWidthM = 0.0381;
    };

    struct ReconstructedRobotScene
    {
        glm::vec3 chassisPosWorld{0.0f};
        glm::quat chassisRotWorld{1.0f, 0.0f, 0.0f, 0.0f};
        std::array<ReconstructedModulePose, Control::SWERVE_MODULE_COUNT> modules{};
        std::vector<ReconstructedPrimitive> primitives;
        std::unordered_map<std::string, std::pair<glm::vec3, glm::quat>> linkWorldPosesGL;
    };

    class CalibrationPoseReconstructor
    {
    public:
        /**
         * @brief Converts a ReplayResult (aligned 1:1 with realBundle.samples timestamps) into a
         *        CalibrationLogBundle so Real & Sim timelines share one common sample schema.
         */
        static CalibrationLogBundle ReplayResultToBundle(
            const CalibrationLogBundle& referenceBundle,
            const ReplayResult& replay);

        /**
         * @brief Smoothly samples/interpolates a CalibrationLogBundle at arbitrary playback time t.
         *        Handles angle wrap cleanly on continuous steer/wheel/yaw channels.
         */
        static CalibrationLogSample SampleBundleAtTime(
            const CalibrationLogBundle& bundle,
            double timeS);

        /**
         * @brief Builds full articulated 3D scene primitives (chassis, articulated joints, bumpers,
         *        swerve steer azimuth pods, rolling tires + spoke bars, and fallback mechanisms) in Y-Up GL frame.
         * @param onGround If true, bottom of tires rests on carpet y = 0; if false, lifted y += 0.12 m on blocks.
         */
        static ReconstructedRobotScene ReconstructScene(
            const Robot::Schema::RobotManifest* manifest,
            const Robot::Schema::RobotSidecar* sidecar,
            const CalibrationLogSample& sample,
            LogTestType testType,
            bool onGround = true,
            float chassisHeightOffsetM = 0.0f);
    };
}
