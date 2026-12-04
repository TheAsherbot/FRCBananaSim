/**
 * @file PassageClearanceTest.cpp
 * @brief Implementation of internal passage clearance verification for Block 6.5.
 */

#include "PassageClearanceTest.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include <filesystem>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace FRCBananaSim::Tests
{
    namespace
    {
        /**
         * @brief Computes signed Euclidean distance from a 3D point to an oriented bounding box in world space.
         * @return Positive distance if point is outside box, negative penetration if inside box.
         */
        double SignedDistanceToBox(
            const glm::dvec3& point,
            const glm::dvec3& boxCenterWorld,
            const glm::dquat& boxRotWorld,
            const glm::dvec3& dimensionsM)
        {
            // Transform point into box local coordinate frame
            glm::dvec3 rel = point - boxCenterWorld;
            glm::dquat invRot = glm::inverse(boxRotWorld);
            glm::dvec3 localPt = invRot * rel;

            glm::dvec3 halfExtents = dimensionsM * 0.5;
            glm::dvec3 d = glm::abs(localPt) - halfExtents;

            if (d.x <= 0.0 && d.y <= 0.0 && d.z <= 0.0)
            {
                // Inside the box: distance to nearest face (negative signed distance)
                return std::max({ d.x, d.y, d.z });
            }

            // Outside the box: Euclidean distance to clamped boundary
            glm::dvec3 clampedMax(std::max(d.x, 0.0), std::max(d.y, 0.0), std::max(d.z, 0.0));
            return glm::length(clampedMax);
        }
    }

    PassageClearanceResult EvaluatePassageClearance(
        const Robot::Schema::RobotManifest& manifest,
        const std::vector<glm::vec3>& waypointsM,
        double sphereRadiusM,
        double requiredClearanceM)
    {
        PassageClearanceResult res;
        res.totalWaypointsTested = waypointsM.size();
        res.minClearanceM = 1e9;
        res.isClear = true;

        // 1. Compute Link World Poses via Kinematic Joint Tree in NWU
        struct LinkPoseNWU
        {
            glm::dvec3 pos{ 0.0 };
            glm::dquat rot{ 1.0, 0.0, 0.0, 0.0 };
        };
        std::unordered_map<std::string, LinkPoseNWU> linkPosesNWU;

        std::string rootLinkName = "base_link";
        for (const auto& link : manifest.links)
        {
            if (link.isRoot)
            {
                rootLinkName = link.name;
                break;
            }
        }
        linkPosesNWU[rootLinkName] = { glm::dvec3(0.0), glm::dquat(1.0, 0.0, 0.0, 0.0) };

        bool expanded = true;
        while (expanded)
        {
            expanded = false;
            for (const auto& joint : manifest.joints)
            {
                auto pIt = linkPosesNWU.find(joint.parentLink);
                if (pIt != linkPosesNWU.end() && linkPosesNWU.find(joint.childLink) == linkPosesNWU.end())
                {
                    glm::dvec3 childPos = pIt->second.pos + (pIt->second.rot * joint.originM);
                    glm::dquat childRot = pIt->second.rot;
                    linkPosesNWU[joint.childLink] = { childPos, childRot };
                    expanded = true;
                }
            }
        }

        for (const auto& wp : waypointsM)
        {
            glm::dvec3 p(wp.x, wp.y, wp.z);
            bool waypointBlocked = false;

            for (const auto& link : manifest.links)
            {
                auto pIt = linkPosesNWU.find(link.name);
                glm::dvec3 lPos = (pIt != linkPosesNWU.end()) ? pIt->second.pos : glm::dvec3(0.0);
                glm::dquat lRot = (pIt != linkPosesNWU.end()) ? pIt->second.rot : glm::dquat(1.0, 0.0, 0.0, 0.0);

                for (const auto& col : link.colliders)
                {
                    // Ignore shapes explicitly tagged to not collide with the ball or driven rollers
                    if (col.HasRoleFlag("ignore_ball") || col.HasRoleFlag("roller_housing"))
                    {
                        continue;
                    }

                    glm::dvec3 colCenterWorld = lPos + (lRot * col.originM);
                    glm::dquat colRotWorld = lRot * col.rotationQuat;

                    double distToCol = 1e9;
                    if (col.type == "box")
                    {
                        distToCol = SignedDistanceToBox(p, colCenterWorld, colRotWorld, col.dimensionsM);
                    }
                    else if (col.type == "convex_hull")
                    {
                        if (!col.pointsM.empty())
                        {
                            glm::dvec3 minP(1e9), maxP(-1e9);
                            for (const auto& pt : col.pointsM)
                            {
                                minP = glm::min(minP, pt);
                                maxP = glm::max(maxP, pt);
                            }
                            glm::dvec3 hCenter = (minP + maxP) * 0.5;
                            glm::dvec3 hDims = maxP - minP;
                            glm::dvec3 hullCenterWorld = colCenterWorld + (colRotWorld * hCenter);
                            distToCol = SignedDistanceToBox(p, hullCenterWorld, colRotWorld, hDims);
                        }
                    }
                    else
                    {
                        continue;
                    }

                    double clearance = distToCol - sphereRadiusM;

                    if (clearance < res.minClearanceM)
                    {
                        res.minClearanceM = clearance;
                        res.worstPoint = wp;
                        res.worstColliderName = col.name.empty() ? (link.name + "_col") : col.name;
                    }

                    if (clearance < requiredClearanceM)
                    {
                        waypointBlocked = true;
                        std::string colId = col.name.empty() ? (link.name + "_col") : col.name;
                        if (std::find(res.blockingColliders.begin(), res.blockingColliders.end(), colId) == res.blockingColliders.end())
                        {
                            res.blockingColliders.push_back(colId);
                        }
                    }
                }
            }

            if (waypointBlocked)
            {
                res.waypointsBlocked++;
                res.isClear = false;
            }
        }

        return res;
    }

    void RunPassageClearanceTest(TestContext& ctx)
    {
        std::cout << "[RUN ] PassageClearanceTest (Block 6.5 Day 1 Red Test)\n";

        // Locate Robot Comp 2 manifest
        std::string comp2Manifest = "FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
        std::string comp2Sidecar = "FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
        std::string materialsPath = "FRCBananaSim/Resources/Config/materials.json";

        if (!std::filesystem::exists(comp2Manifest))
        {
            comp2Manifest = "../FRCBananaSim/Resources/Robots/Robot Comp 2/manifest.json";
            comp2Sidecar = "../FRCBananaSim/Resources/Robots/Robot Comp 2/sidecar.json";
            materialsPath = "../FRCBananaSim/Resources/Config/materials.json";
        }

        Robot::Schema::RobotSchemaLoader loader;
        TEST_EXPECT_TRUE(ctx, loader.LoadRobot(comp2Manifest, comp2Sidecar, materialsPath));
        const auto& manifest = loader.GetManifest();

        // Standard 6-inch ball transit path waypoints through Robot Comp 2 (NWU coordinates, in meters)
        // 1. Intake throat entrance
        // 2. Intake roller nip
        // 3. Bottom basket conveyor entry
        // 4. Basket hopper middle
        // 5. Funnel curved ramp entry
        // 6. Feeder ramp climb
        // 7. Shooter nip entrance
        // 8. Shooter muzzle exit
        std::vector<glm::vec3> comp2BallPath = {
            glm::vec3(-0.55f, 0.00f, 0.09f),
            glm::vec3(-0.38f, 0.00f, 0.12f),
            glm::vec3(-0.25f, 0.00f, 0.12f),
            glm::vec3(-0.10f, 0.00f, 0.12f),
            glm::vec3( 0.00f, 0.00f, 0.14f),
            glm::vec3( 0.08f, 0.00f, 0.25f),
            glm::vec3( 0.15f, 0.00f, 0.40f),
            glm::vec3( 0.22f, 0.00f, 0.52f)
        };

        constexpr double ballRadiusM = 0.0762; // 3.0 inches = 0.0762 m (6-inch diameter ball)
        constexpr double requiredClearanceM = 0.003; // 3 mm clearance required

        // =========================================================================
        // 1. Negative Control: Verify Raw auto_box Fails Clearance Check
        // =========================================================================
        {
            std::cout << "  -> PC1: Negative Control — Raw CAD auto_box must fail clearance check\n";

            // Construct baseline raw auto_box manifest if not already present
            Robot::Schema::RobotManifest rawAutoBoxManifest = manifest;
            bool hasAutoBox = false;
            for (const auto& l : rawAutoBoxManifest.links)
            {
                if (l.name == "base_link")
                {
                    for (const auto& c : l.colliders)
                    {
                        if (c.name == "base_link_auto_box") { hasAutoBox = true; break; }
                    }
                }
            }
            if (!hasAutoBox)
            {
                for (auto& l : rawAutoBoxManifest.links)
                {
                    if (l.name == "base_link")
                    {
                        l.colliders.clear();
                        Robot::Schema::ColliderDefinition autoBox;
                        autoBox.name = "base_link_auto_box";
                        autoBox.type = "box";
                        autoBox.originM = glm::dvec3(-0.151361, -0.028476, 0.26035);
                        autoBox.rotationQuat = glm::dquat(1.0, 0.0, 0.0, 0.0);
                        autoBox.dimensionsM = glm::dvec3(1.064722, 0.691952, 0.5207);
                        autoBox.material = "steel_4140";
                        autoBox.roles = { "structure" };
                        l.colliders.push_back(autoBox);
                        break;
                    }
                }
            }

            PassageClearanceResult res = EvaluatePassageClearance(rawAutoBoxManifest, comp2BallPath, ballRadiusM, requiredClearanceM);

            std::cout << "     Total waypoints: " << res.totalWaypointsTested << "\n";
            std::cout << "     Blocked waypoints: " << res.waypointsBlocked << "\n";
            std::cout << "     Min clearance: " << (res.minClearanceM * 1000.0) << " mm\n";
            std::cout << "     Worst collider: " << res.worstColliderName << "\n";

            // On raw CAD export, base_link_auto_box covers the entire robot, so waypoints are blocked!
            // Negative control passes if blockage is detected
            TEST_EXPECT_FALSE(ctx, res.isClear);
            TEST_EXPECT_TRUE(ctx, res.waypointsBlocked > 0);
            TEST_EXPECT_TRUE(ctx, res.minClearanceM < 0.0); // Penetration detected
            TEST_EXPECT_EQ(ctx, res.worstColliderName, "base_link_auto_box");
        }

        // =========================================================================
        // 2. Acceptance Gate: Passage Must Be Clear (Target for P2/P3, RED in P0)
        // =========================================================================
        {
            std::cout << "  -> PC2: Target Acceptance Clearance (GREEN when hulls loaded)\n";

            PassageClearanceResult res = EvaluatePassageClearance(manifest, comp2BallPath, ballRadiusM, requiredClearanceM);

            std::cout << "     Total waypoints: " << res.totalWaypointsTested << "\n";
            std::cout << "     Blocked waypoints: " << res.waypointsBlocked << "\n";
            std::cout << "     Min clearance: " << (res.minClearanceM * 1000.0) << " mm\n";
            std::cout << "     Worst collider: " << res.worstColliderName << "\n";

            // In P0, this assertion documents the exact blocking flaw
            if (!res.isClear)
            {
                std::cout << "  [P0 RED EXPECTED] Passage clearance blocked by: ";
                for (const auto& b : res.blockingColliders)
                {
                    std::cout << "'" << b << "' ";
                }
                std::cout << " (worst penetration: " << (-res.minClearanceM * 1000.0) << " mm at "
                          << "(" << res.worstPoint.x << ", " << res.worstPoint.y << ", " << res.worstPoint.z << "))\n";
            }

            // In P0, we assert that the passage is clear; on baseline CAD export this FAILS (RED).
            // Once P2/P3 implements convex hulls and per-body geometry, this turns GREEN.
            TEST_EXPECT_TRUE(ctx, res.isClear);
        }
    }
}
