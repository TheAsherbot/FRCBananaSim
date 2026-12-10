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

        // Closest point to the origin in the convex hull of a GJK simplex
        // (at most 4 points), by enumerating every subset and solving its
        // affine closest-point system. Reduces @p simplex to the subset
        // that realizes the closest point.
        glm::dvec3 ClosestPointInSimplex(std::vector<glm::dvec3>& simplex)
        {
            const size_t n = simplex.size();
            double bestNormSq = 1e100;
            size_t bestCount = n + 1;
            glm::dvec3 bestPoint(0.0);
            std::vector<glm::dvec3> bestSubset;

            for (size_t mask = 1; mask < (size_t{ 1 } << n); ++mask)
            {
                std::vector<glm::dvec3> subset;
                for (size_t i = 0; i < n; ++i)
                {
                    if (mask & (size_t{ 1 } << i)) subset.push_back(simplex[i]);
                }
                const size_t k = subset.size();

                // Solve [V^T V  1] [lambda]   [0]
                //       [1^T    0] [mu    ] = [1]
                const size_t m = k + 1;
                std::vector<std::vector<double>> a(m, std::vector<double>(m + 1, 0.0));
                for (size_t i = 0; i < k; ++i)
                {
                    for (size_t j = 0; j < k; ++j)
                    {
                        a[i][j] = glm::dot(subset[i], subset[j]);
                    }
                    a[i][k] = 1.0;
                    a[k][i] = 1.0;
                }
                a[k][m] = 1.0;

                bool singular = false;
                for (size_t col = 0; col < m && !singular; ++col)
                {
                    size_t pivot = col;
                    for (size_t row = col + 1; row < m; ++row)
                    {
                        if (std::abs(a[row][col]) > std::abs(a[pivot][col])) pivot = row;
                    }
                    if (std::abs(a[pivot][col]) < 1e-14) { singular = true; break; }
                    std::swap(a[pivot], a[col]);
                    for (size_t row = 0; row < m; ++row)
                    {
                        if (row == col) continue;
                        const double factor = a[row][col] / a[col][col];
                        for (size_t c = col; c <= m; ++c) a[row][c] -= factor * a[col][c];
                    }
                }
                if (singular) continue;

                std::vector<double> lambda(k);
                bool insideSubset = true;
                double lambdaSum = 0.0;
                for (size_t i = 0; i < k; ++i)
                {
                    lambda[i] = a[i][m] / a[i][i];
                    if (lambda[i] < -1e-9) { insideSubset = false; break; }
                    lambda[i] = std::max(lambda[i], 0.0);
                    lambdaSum += lambda[i];
                }
                if (!insideSubset || lambdaSum <= 0.0) continue;

                glm::dvec3 point(0.0);
                for (size_t i = 0; i < k; ++i) point += (lambda[i] / lambdaSum) * subset[i];

                const double normSq = glm::dot(point, point);
                if (normSq < bestNormSq - 1e-18 ||
                    (normSq <= bestNormSq + 1e-18 && k < bestCount))
                {
                    bestNormSq = normSq;
                    bestCount = k;
                    bestPoint = point;
                    bestSubset = subset;
                }
            }

            if (!bestSubset.empty()) simplex = bestSubset;
            return bestPoint;
        }

        // Exact unsigned distance from a point to a convex hull (GJK over
        // the hull vertices), not to the hull's axis-aligned bounding box:
        // a slanted hull face must not block the void beside it.
        double DistanceToConvexHull(const glm::dvec3& localPt,
            const std::vector<glm::dvec3>& pointsM)
        {
            auto support = [&](const glm::dvec3& dir) {
                glm::dvec3 best = pointsM[0];
                double bestDot = glm::dot(best, dir);
                for (const auto& pt : pointsM)
                {
                    const double d = glm::dot(pt, dir);
                    if (d > bestDot) { bestDot = d; best = pt; }
                }
                return best - localPt; // Minkowski difference hull - point
            };

            glm::dvec3 dir = pointsM[0] - localPt;
            if (glm::length(dir) < 1e-12) return 0.0;

            std::vector<glm::dvec3> simplex{ support(dir) };
            glm::dvec3 closest = simplex[0];
            for (int iter = 0; iter < 64; ++iter)
            {
                const double dist = glm::length(closest);
                if (dist < 1e-12) return 0.0;
                dir = -closest;
                const glm::dvec3 w = support(dir);
                // No support point extends past the closest point toward
                // the origin: converged.
                if (glm::dot(w - closest, dir) <= 1e-12 * dist) break;
                bool duplicate = false;
                for (const auto& s : simplex)
                {
                    if (glm::length(s - w) < 1e-12) { duplicate = true; break; }
                }
                if (duplicate) break;
                simplex.push_back(w);
                closest = ClosestPointInSimplex(simplex);
            }
            return glm::length(closest);
        }

        double SignedDistanceToConvexHull(
            const glm::dvec3& point,
            const glm::dvec3& hullCenterWorld,
            const glm::dquat& hullRotWorld,
            const std::vector<glm::dvec3>& pointsM)
        {
            const glm::dvec3 localPt = glm::inverse(hullRotWorld) * (point - hullCenterWorld);
            const double dist = DistanceToConvexHull(localPt, pointsM);
            if (dist > 1e-12) return dist;

            // Inside or on the hull: the AABB signed distance is a
            // conservative (more negative) penetration bound. Clearance
            // for non-penetrating waypoints uses the exact distance above.
            glm::dvec3 minP(1e9), maxP(-1e9);
            for (const auto& pt : pointsM)
            {
                minP = glm::min(minP, pt);
                maxP = glm::max(maxP, pt);
            }
            const glm::dvec3 hCenter = (minP + maxP) * 0.5;
            const glm::dvec3 hDims = maxP - minP;
            return std::min(0.0, SignedDistanceToBox(
                point, hullCenterWorld + (hullRotWorld * hCenter), hullRotWorld, hDims));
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
                            distToCol = SignedDistanceToConvexHull(
                                p, colCenterWorld, colRotWorld, col.pointsM);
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

    Robot::Schema::RobotManifest BuildEffectivePassageManifest(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar)
    {
        // Mirror RobotAssembler's collider selection so PC2 judges the
        // geometry that is actually assembled, not the raw CAD export:
        // raw *_auto_box colliders the sidecar removes must not block the
        // passage, and modified/extra colliders the assembler adds must.
        Robot::Schema::RobotManifest effective = manifest;
        for (auto& link : effective.links)
        {
            const Robot::Schema::CollisionOverrideConfig* colOverride = nullptr;
            for (const auto& co : sidecar.collisionOverrides)
            {
                if (co.link == link.name) { colOverride = &co; break; }
            }

            const bool isBumperColliderTarget = sidecar.bumpers.enabled &&
                (sidecar.bumpers.targetLink.empty()
                    ? link.isRoot
                    : sidecar.bumpers.targetLink == link.name);

            std::vector<Robot::Schema::ColliderDefinition> effectiveColliders;
            for (const auto& cDef : link.colliders)
            {
                if (sidecar.manifestOverrides.IsColliderRemoved(link.name, cDef.name))
                {
                    continue;
                }
                // Virtual bumpers replace CAD bumper colliders on the target.
                if (isBumperColliderTarget &&
                    (cDef.HasRoleFlag("bumper") || cDef.material == "bumper_fabric"))
                {
                    continue;
                }
                if (colOverride)
                {
                    if (colOverride->mode == "none") continue;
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

                const auto* modCol =
                    sidecar.manifestOverrides.FindModifiedCollider(link.name, cDef.name);
                effectiveColliders.push_back(modCol ? *modCol : cDef);
            }

            if (colOverride && colOverride->mode != "none")
            {
                for (const auto& extraCol : colOverride->extra)
                {
                    effectiveColliders.push_back(extraCol);
                }
            }

            link.colliders = effectiveColliders;
        }
        return effective;
    }

    void RunPassageClearanceTest(TestContext& ctx)
    {
        std::cout << "[RUN ] PassageClearanceTest\n";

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
        const bool loaded = loader.LoadRobot(comp2Manifest, comp2Sidecar, materialsPath);
        TEST_EXPECT_TRUE(ctx, loaded);
        if (!loaded)
        {
            // An empty manifest would trivially "clear" PC2; that is a
            // missing-fixture failure, not a passage result.
            std::cout << "  [SKIP] PassageClearanceTest: Robot Comp 2 failed to load\n";
            return;
        }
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
        // 2. Acceptance Gate: Assembled Passage Must Be Clear
        // =========================================================================
        {
            std::cout << "  -> PC2: Assembled-geometry clearance (sidecar overrides applied)\n";

            // The raw manifest still carries CAD auto_box colliders the
            // sidecar removes and lacks the modified/extra colliders the
            // assembler substitutes/adds, so judging it directly is an
            // expected-red artifact of the export, not of the robot.
            // Judge the effective geometry at the same 3 mm criterion;
            // a blocker here is a real clearance failure.
            const Robot::Schema::RobotManifest effectiveManifest =
                BuildEffectivePassageManifest(manifest, loader.GetSidecar());
            PassageClearanceResult res = EvaluatePassageClearance(
                effectiveManifest, comp2BallPath, ballRadiusM, requiredClearanceM);

            std::cout << "     Total waypoints: " << res.totalWaypointsTested << "\n";
            std::cout << "     Blocked waypoints: " << res.waypointsBlocked << "\n";
            std::cout << "     Min clearance: " << (res.minClearanceM * 1000.0) << " mm\n";
            std::cout << "     Worst collider: " << res.worstColliderName << "\n";

            if (!res.isClear)
            {
                std::cout << "  [PC2 BLOCKED] Assembled passage blocked by: ";
                for (const auto& b : res.blockingColliders)
                {
                    std::cout << "'" << b << "' ";
                }
                std::cout << " (worst clearance: " << (res.minClearanceM * 1000.0) << " mm at "
                          << "(" << res.worstPoint.x << ", " << res.worstPoint.y << ", " << res.worstPoint.z << "))\n";
            }

            TEST_EXPECT_TRUE(ctx, res.isClear);
        }
    }
}
