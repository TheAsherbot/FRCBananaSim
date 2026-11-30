/**
 * @file RobotAcceptanceTest.h
 * @brief Robot-agnostic end-to-end game piece intake, transit, and shooter exit acceptance suite.
 */

#pragma once

#include "TestFramework.h"
#include <glm/vec3.hpp>
#include <string>

namespace FRCBananaSim::Tests
{
    /**
     * @struct FeedAttemptResult
     * @brief Detailed diagnostics for an individual ball transit attempt through a robot.
     */
    struct FeedAttemptResult
    {
        bool ingested{ false };
        bool intakeBeamBreakTriggered{ false };
        bool shooterBeamBreakTriggered{ false };
        int intakeTriggerStep{ -1 };
        int shooterTriggerStep{ -1 };
        bool exitedShooter{ false };
        double exitSpeedMS{ 0.0 };
        double flywheelRpmSagPercent{ 0.0 };
        glm::vec3 finalPosition{ 0.0f };
        std::string stuckDiagnostic;
        bool hasNaN{ false };
        bool hadSpawnOverlap{ false };
    };

    /**
     * @brief Executes the RobotAcceptanceTest suite.
     * @param ctx Test execution context.
     */
    void RunRobotAcceptanceTest(TestContext& ctx);
}
