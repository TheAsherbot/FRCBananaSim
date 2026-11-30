/**
 * @file RollerContactModelTest.cpp
 * @brief Unit tests verifying physical properties, series stiffness, Newton's Third Law, and load torque coupling.
 */

#include "RollerContactModelTest.h"
#include "Interaction/Model/RollerBallContactModel.h"
#include "Interaction/Model/CompliantSurfaceModel.h"
#include <iostream>
#include <cmath>

namespace FRCBananaSim::Tests
{
    using namespace Interaction::Model;

    void RunRollerContactModelTest(TestContext& ctx)
    {
        std::cout << "\n=======================================================\n";
        std::cout << " Test Suite: RollerBallContactModel & CompliantSurface\n";
        std::cout << "=======================================================\n";

        constexpr double tolerance = 1e-5;

        // -------------------------------------------------------------
        // 1. Series Compliance & Equivalent Stiffness
        // -------------------------------------------------------------
        {
            std::cout << "  -> RM1: Series Compliance & Rigid vs Compliant Wheel\n";

            double kBall = 30000.0;
            double kWheel = 30000.0;

            // Rigid wheel: k_eff == kBall
            double kRigid = RollerBallContactModel::CalculateEffectiveStiffness(kBall, kWheel, true);
            TEST_EXPECT_NEAR(ctx, kRigid, 30000.0, tolerance);

            // Compliant wheel: 1/k_eff = 1/30000 + 1/30000 => k_eff = 15000.0
            double kCompliant = RollerBallContactModel::CalculateEffectiveStiffness(kBall, kWheel, false);
            TEST_EXPECT_NEAR(ctx, kCompliant, 15000.0, tolerance);

            // Unequal stiffness: 60000 and 30000 => (60000*30000)/90000 = 20000
            double kUnequal = RollerBallContactModel::CalculateEffectiveStiffness(60000.0, 30000.0, false);
            TEST_EXPECT_NEAR(ctx, kUnequal, 20000.0, tolerance);
        }

        // -------------------------------------------------------------
        // 2. Hunt-Crossley Contact Normal Force & Hysteresis
        // -------------------------------------------------------------
        {
            std::cout << "  -> RM2: Hunt-Crossley Penetration & Hysteresis\n";

            double k = 25000.0;
            double e = 0.30;
            double vApp = 10.0;

            // Zero penetration -> zero force
            double f0 = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.0, 0.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, f0, 0.0);

            // Negative penetration -> zero force
            double fNeg = RollerBallContactModel::CalculateHuntCrossleyNormalForce(-0.01, 1.0, k, e, vApp);
            TEST_EXPECT_EQ(ctx, fNeg, 0.0);

            // Positive penetration at rest
            double fStatic = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.01, 0.0, k, e, vApp);
            TEST_EXPECT_TRUE(ctx, fStatic > 0.0);

            // Loading (positive delta_dot) vs Unloading (negative delta_dot) hysteresis
            double fLoading = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.01, +2.0, k, e, vApp);
            double fUnloading = RollerBallContactModel::CalculateHuntCrossleyNormalForce(0.01, -2.0, k, e, vApp);
            TEST_EXPECT_TRUE(ctx, fLoading > fStatic);
            TEST_EXPECT_TRUE(ctx, fUnloading < fStatic);
            TEST_EXPECT_TRUE(ctx, fUnloading >= 0.0);
        }

        // -------------------------------------------------------------
        // 3. 3D Geometry & Newton's Third Law Pair
        // -------------------------------------------------------------
        {
            std::cout << "  -> RM3: 3D Contact Geometry & Action-Reaction Pair\n";

            RollerSpec roller;
            roller.radiusM = 0.0508;
            roller.lengthM = 0.400;
            roller.isRigidWheel = true;
            roller.frictionMu = 0.70;

            BallSpec ball;
            ball.radiusM = 0.080;
            ball.massKg = 0.235;
            ball.complianceK = 30000.0;
            ball.restitutionE = 0.30;
            ball.surfaceFriction = 0.70;

            RollerKinematics rKin;
            rKin.center = glm::vec3(0.0f, 0.0f, 0.0f);
            rKin.axis = glm::vec3(1.0f, 0.0f, 0.0f); // Along X
            rKin.angularVelocityRadS = 400.0;       // Spinning forward
            rKin.linearVelocity = glm::vec3(0.0f);

            BallKinematics bKin;
            // Place ball directly above roller at Y = 0.120 m (penetration = 0.0508 + 0.080 - 0.120 = 0.0108 m)
            bKin.position = glm::vec3(0.05f, 0.1208f, 0.0f);
            bKin.linearVelocity = glm::vec3(0.0f);
            bKin.angularVelocity = glm::vec3(0.0f);

            auto resp = RollerBallContactModel::EvaluateContact(roller, ball, rKin, bKin);
            TEST_EXPECT_TRUE(ctx, resp.hasContact);
            TEST_EXPECT_NEAR(ctx, resp.penetrationM, 0.010, 1e-4);
            TEST_EXPECT_TRUE(ctx, resp.normalForceN > 10.0);

            // Newton's Third Law on bearing: F_axle == -F_ball
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.x, -resp.forceOnBallN.x, tolerance);
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.y, -resp.forceOnBallN.y, tolerance);
            TEST_EXPECT_NEAR(ctx, resp.forceOnRollerAxleN.z, -resp.forceOnBallN.z, tolerance);

            // Tangential pull: with roller spinning along +X, top surface moves towards +Z
            // Ball is propelled along +Z, so forceOnBallN.z must be positive
            TEST_EXPECT_TRUE(ctx, resp.forceOnBallN.z > 0.0f);

            // Signed load torque: braking the roller (positive load torque)
            TEST_EXPECT_TRUE(ctx, resp.loadTorqueOnMotorNm > 0.0);
        }

        // -------------------------------------------------------------
        // 4. Compliant Planar Surface (Hood / Guide Plate)
        // -------------------------------------------------------------
        {
            std::cout << "  -> RM4: Compliant Guide Surface Physics\n";

            CompliantSurfaceSpec surf;
            surf.stiffnessK = 40000.0;
            surf.frictionMu = 0.10;
            surf.restitutionE = 0.25;

            CompliantSurfaceKinematics sKin;
            sKin.center = glm::vec3(0.0f, 0.20f, 0.0f);
            sKin.normal = glm::vec3(0.0f, -1.0f, 0.0f); // Downward normal
            sKin.linearVelocity = glm::vec3(0.0f);

            // Ball at Y = 0.13 m with radius 0.08 m touches hood at Y = 0.20 m (penetration = 0.01 m)
            glm::vec3 ballPos(0.0f, 0.13f, 0.0f);
            glm::vec3 ballVel(0.0f, 0.0f, 5.0f);
            glm::vec3 ballSpin(0.0f);

            auto resp = CompliantSurfaceModel::EvaluateContact(surf, 0.08, 30000.0, 0.30, 0.65,
                                                               sKin, ballPos, ballVel, ballSpin);

            TEST_EXPECT_TRUE(ctx, resp.hasContact);
            TEST_EXPECT_NEAR(ctx, resp.penetrationM, 0.010, 1e-4);
            TEST_EXPECT_TRUE(ctx, resp.normalForceN > 10.0);

            // Normal downward on ball: Y force is negative
            TEST_EXPECT_TRUE(ctx, resp.forceOnBallN.y < 0.0f);

            // Opposing friction along horizontal motion: Z force is negative
            TEST_EXPECT_TRUE(ctx, resp.forceOnBallN.z < 0.0f);

            // Newton's Third Law
            TEST_EXPECT_NEAR(ctx, resp.forceOnGuideN.x, -resp.forceOnBallN.x, tolerance);
            TEST_EXPECT_NEAR(ctx, resp.forceOnGuideN.y, -resp.forceOnBallN.y, tolerance);
            TEST_EXPECT_NEAR(ctx, resp.forceOnGuideN.z, -resp.forceOnBallN.z, tolerance);
        }

        std::cout << "  =======================================================\n";
        std::cout << "  RollerContactModelTest: ALL TESTS PASSED\n";
        std::cout << "  =======================================================\n";
    }
}
