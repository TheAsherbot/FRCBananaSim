/**
 * @file LinkFrameParityTest.cpp
 * @brief Implementation of LinkFrame FK parity verification and grep gate.
 */

#include "LinkFrameParityTest.h"
#include "Robot/LinkFrame.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Physics/Components/RigidBodyComponent.h"
#include "Physics/JoltContext.h"
#include "Physics/Systems/PhysicsSystem.h"
#include "Core/ECS/Core/Scene.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <cmath>
#include <regex>

namespace FRCBananaSim::Tests
{
    using namespace Robot;
    using namespace Robot::Schema;
    using namespace Core::ECS::Core;

    namespace
    {
        // Helper to compute analytic FK poses for all links given root pose
        std::unordered_map<std::string, std::pair<glm::vec3, glm::quat>> ComputeAnalyticFK(
            const RobotManifest& manifest,
            const glm::vec3& rootPos,
            const glm::quat& rootRot)
        {
            std::unordered_map<std::string, std::pair<glm::vec3, glm::quat>> poses;

            std::string rootLinkName = "base_link";
            for (const auto& link : manifest.links)
            {
                if (link.isRoot)
                {
                    rootLinkName = link.name;
                    break;
                }
            }
            poses[rootLinkName] = { rootPos, rootRot };

            bool expanded = true;
            while (expanded)
            {
                expanded = false;
                for (const auto& joint : manifest.joints)
                {
                    auto pIt = poses.find(joint.parentLink);
                    if (pIt != poses.end() && poses.find(joint.childLink) == poses.end())
                    {
                        glm::vec3 originEngine = RobotSchemaLoader::ConvertNWUVectorToEngine(glm::vec3(joint.originM));
                        glm::vec3 childPos = pIt->second.first + (pIt->second.second * originEngine);
                        glm::quat childRot = pIt->second.second;
                        poses[joint.childLink] = { childPos, childRot };
                        expanded = true;
                    }
                }
            }

            return poses;
        }

        double QuaternionAngularDistanceRad(const glm::quat& q1, const glm::quat& q2)
        {
            glm::dquat dq1(q1.w, q1.x, q1.y, q1.z);
            glm::dquat dq2(q2.w, q2.x, q2.y, q2.z);
            double dot = std::abs(glm::dot(glm::normalize(dq1), glm::normalize(dq2)));
            dot = std::clamp(dot, -1.0, 1.0);
            return 2.0 * std::acos(dot);
        }
    }

    void RunLinkFrameParityTest(TestContext& ctx)
    {
        std::cout << "[RUN ] LinkFrameParityTest (Block 6.5 Day 2 Authority Verification)\n";

        // =========================================================================
        // 1. Grep Gate: Zero ad-hoc CoM compensation outside LinkFrame & body builder
        // =========================================================================
        {
            std::cout << "  -> LF1: Grep Gate — hasCustomCenterOfMass allowed only in sanctioned files\n";

            int unauthorizedOccurrences = 0;
            std::vector<std::string> violations;

            std::filesystem::path srcRoot = "FRCBananaSim/Source";
            if (!std::filesystem::exists(srcRoot))
            {
                srcRoot = "../FRCBananaSim/Source";
            }

            std::regex pattern(R"(\bhasCustomCenterOfMass\b)");

            for (const auto& entry : std::filesystem::recursive_directory_iterator(srcRoot))
            {
                if (!entry.is_regular_file()) continue;
                auto ext = entry.path().extension().string();
                if (ext != ".cpp" && ext != ".h") continue;

                std::string filename = entry.path().filename().string();
                // Permitted files: LinkFrame.cpp, LinkFrame.h, PhysicsSystem.cpp, RobotAssembler.cpp, RigidBodyComponent.h
                if (filename == "LinkFrame.cpp" ||
                    filename == "LinkFrame.h" ||
                    filename == "PhysicsSystem.cpp" ||
                    filename == "RobotAssembler.cpp" ||
                    filename == "RigidBodyComponent.h")
                {
                    continue;
                }

                std::ifstream file(entry.path());
                std::string line;
                int lineNum = 0;
                while (std::getline(file, line))
                {
                    lineNum++;
                    if (std::regex_search(line, pattern))
                    {
                        unauthorizedOccurrences++;
                        violations.push_back(filename + ":" + std::to_string(lineNum) + " -> " + line);
                    }
                }
            }

            if (unauthorizedOccurrences > 0)
            {
                std::cerr << "  [GREP GATE FAIL] Found " << unauthorizedOccurrences
                          << " unauthorized occurrences of hasCustomCenterOfMass:\n";
                for (const auto& v : violations)
                {
                    std::cerr << "    " << v << "\n";
                }
            }
            else
            {
                std::cout << "     Grep Gate passed: 0 unauthorized occurrences found.\n";
            }

            TEST_EXPECT_EQ(ctx, unauthorizedOccurrences, 0);
        }

        // =========================================================================
        // 2. Analytic FK Parity across 3 Robots and 20 Randomized Poses
        // =========================================================================
        {
            std::cout << "  -> LF2: Analytic Forward Kinematics Parity (0.1 mm / 0.01 deg)\n";

            std::vector<std::string> robotPaths = {
                "FRCBananaSim/Resources/Robots/TestAssembly2026",
                "FRCBananaSim/Resources/Robots/Reference2026",
                "FRCBananaSim/Resources/Robots/Robot Comp 2"
            };

            std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";
            if (!std::filesystem::exists(materialsPath))
            {
                materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
                for (auto& p : robotPaths)
                {
                    p = "../" + p;
                }
            }

            std::mt19937 rng(42);
            std::uniform_real_distribution<float> distPos(-3.0f, 3.0f);
            std::uniform_real_distribution<float> distAngle(-180.0f, 180.0f);

            constexpr double maxPosErrorM = 0.0001; // 0.1 mm
            constexpr double maxAngleErrorRad = 0.01 * (3.14159265358979323846 / 180.0); // 0.01 deg

            for (const auto& rPath : robotPaths)
            {
                std::string manifestPath = rPath + "/manifest.json";
                std::string sidecarPath = rPath + "/sidecar.json";

                RobotSchemaLoader loader;
                if (!loader.LoadRobot(manifestPath, sidecarPath, materialsPath))
                {
                    continue;
                }

                const auto& manifest = loader.GetManifest();
                std::cout << "     Testing robot: " << manifest.robotName << "\n";

                // Test across 20 randomized chassis poses
                for (int trial = 0; trial < 20; ++trial)
                {
                    glm::vec3 testPos(distPos(rng), distPos(rng), distPos(rng));
                    glm::quat testRot = glm::normalize(
                        glm::angleAxis(glm::radians(distAngle(rng)), glm::vec3(0.0f, 1.0f, 0.0f)) *
                        glm::angleAxis(glm::radians(distAngle(rng) * 0.1f), glm::vec3(1.0f, 0.0f, 0.0f))
                    );

                    auto analyticFK = ComputeAnalyticFK(manifest, testPos, testRot);

                    Physics::JoltContext jolt;
                    if (!jolt.Initialize()) continue;

                    Scene scene;
                    RobotAssembler assembler(scene, &jolt);
                    auto robot = assembler.Assemble(manifest, loader.GetSidecar(), loader.GetMaterials(), testPos, testRot);
                    if (!robot.isSuccess) continue;

                    // Make chassis kinematic for the pure kinematic pose test so gravity doesn't tilt the free-floating chassis
                    auto* chassisRb = scene.GetComponent<Physics::Components::RigidBodyComponent>(robot.chassisEntity);
                    if (chassisRb && !chassisRb->bodyID.IsInvalid())
                    {
                        jolt.GetBodyInterface().SetMotionType(chassisRb->bodyID, JPH::EMotionType::Kinematic, JPH::EActivation::Activate);
                    }

                    // Step physics to populate and synchronize Jolt bodies
                    if (robot.physicsSystem)
                    {
                        robot.physicsSystem->FixedUpdate(0.005);
                    }

                    for (const auto& [linkName, entity] : robot.linkEntities)
                    {
                        auto it = analyticFK.find(linkName);
                        if (it == analyticFK.end()) continue;

                        LinkTransform query = LinkFrame::GetWorld(scene, entity, &jolt);

                        float posErr = glm::length(query.position - it->second.first);
                        double angErr = QuaternionAngularDistanceRad(query.rotation, it->second.second);

                        if (angErr > maxAngleErrorRad)
                        {
                            std::cout << "  [MISMATCH] " << linkName << " angErr: " << (angErr * 180.0 / 3.14159265)
                                      << " deg, posErr: " << (posErr * 1000.0) << " mm\n"
                                      << "    expected: (" << it->second.second.w << ", " << it->second.second.x << ", " << it->second.second.y << ", " << it->second.second.z << ")\n"
                                      << "    actual:   (" << query.rotation.w << ", " << query.rotation.x << ", " << query.rotation.y << ", " << query.rotation.z << ")\n";
                        }

                        TEST_EXPECT_TRUE(ctx, posErr <= maxPosErrorM);
                        TEST_EXPECT_TRUE(ctx, angErr <= maxAngleErrorRad);
                    }
                }
            }
        }
    }
}
