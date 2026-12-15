/**
 * @file DrivetrainLoggerTest.cpp
 * @brief Implementation of unit tests for the DrivetrainLogger class.
 */

#include "DrivetrainLoggerTest.h"
#include "Telemetry/DrivetrainLogger.h"
#include <cstdio>
#include <fstream>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Telemetry;

    void RunDrivetrainLoggerTest(TestContext& ctx)
    {
        std::cout << "[RUN ] DrivetrainLoggerTest\n";

        // 1. Initial State & Recording Toggle
        {
            DrivetrainLogger logger(100);
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 0);
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetCapacity()), 100);
            TEST_EXPECT_FALSE(ctx, logger.IsRecording());

            DrivetrainLogSample sample;
            sample.timestamp = 0.05;
            logger.RecordSample(sample);
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 0);

            logger.StartRecording();
            TEST_EXPECT_TRUE(ctx, logger.IsRecording());

            logger.RecordSample(sample);
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 1);

            logger.StopRecording();
            TEST_EXPECT_FALSE(ctx, logger.IsRecording());
        }

        // 2. Ring Buffer Wrap-Around Correctness
        {
            DrivetrainLogger logger(5); // Capacity of 5
            logger.StartRecording();

            for (int i = 0; i < 8; ++i)
            {
                DrivetrainLogSample s;
                s.timestamp = static_cast<double>(i) * 0.1;
                s.commandedVoltage = static_cast<double>(i);
                logger.RecordSample(s);
            }

            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 5);

            // Oldest sample should be i=3, newest should be i=7
            TEST_EXPECT_NEAR(ctx, logger.GetSample(0).commandedVoltage, 3.0, 1e-4);
            TEST_EXPECT_NEAR(ctx, logger.GetSample(4).commandedVoltage, 7.0, 1e-4);
        }

        // 3. CSV File Export
        {
            DrivetrainLogger logger(10);
            logger.StartRecording();

            DrivetrainLogSample s1;
            s1.timestamp = 0.005;
            s1.commandedVoltage = 12.0;
            s1.batteryVoltage = 10.5;
            s1.totalBusCurrent = 45.0;
            s1.dsEnabled = true;
            s1.dsTest = true;
            s1.chassisEngineZM = 4.39;
            s1.steerAnglesDeg[0] = 8.1;
            s1.steerCommandDemands[0] = 0.7;
            s1.cancoderPositionsRot[0] = 0.0225;
            s1.wheelVelocitiesRadS[0] = 50.0;
            s1.wheelVelocitiesRadS[1] = 50.0;
            s1.wheelVelocitiesRadS[2] = 50.0;
            s1.wheelVelocitiesRadS[3] = 50.0;
            logger.RecordSample(s1);

            const std::string fullCsvPath = "test_full_log.csv";

            bool fullSuccess = logger.ExportToCsv(fullCsvPath);
            TEST_EXPECT_TRUE(ctx, fullSuccess);

            // Verify the diagnostic columns needed to separate DS state,
            // carpet position, steer commands, and CANcoder feedback.
            std::ifstream fullFile(fullCsvPath);
            std::string fullHeaderLine;
            std::getline(fullFile, fullHeaderLine);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("ds_test") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("chassis_engine_z_m") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("steer_cmd_fl") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("cancoder_pos_fl_rot") != std::string::npos);
            // Contact diagnostics columns ride the same export.
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("chassis_dv_engine_x_mps") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("contact_piece_chassis_penetration_impulse_est_ns") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("contact_piece_own_net_count") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("balls_inside_max_penetration_m") != std::string::npos);
            TEST_EXPECT_TRUE(ctx, fullHeaderLine.find("worst1_body2") != std::string::npos);
            fullFile.close();
            std::remove(fullCsvPath.c_str());
        }

        // 4. Decimation: 1 kHz calls record at most every 5 ms (200 Hz)
        {
            DrivetrainLogger logger(100);
            logger.StartRecording();
            for (int i = 0; i <= 20; ++i)
            {
                DrivetrainLogSample s;
                s.timestamp = static_cast<double>(i) * 0.001;
                logger.RecordSample(s);
            }
            // t = 0, 5, 10, 15, 20 ms
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 5);
            TEST_EXPECT_NEAR(ctx, logger.GetSample(4).timestamp, 0.020, 1e-9);

            // 1 kHz calibration mode
            logger.SetMinSampleIntervalS(0.001);
            logger.StartRecording();
            for (int i = 0; i <= 20; ++i)
            {
                DrivetrainLogSample s;
                s.timestamp = static_cast<double>(i) * 0.001;
                logger.RecordSample(s);
            }
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 21);
        }

        // 5. Empty export must not create/truncate a header-only CSV, and
        // restarting begins a fresh capture.
        {
            DrivetrainLogger logger(10);
            const std::string emptyCsvPath = "test_empty_log.csv";
            { std::ofstream existing(emptyCsvPath); existing << "previous\n"; }
            TEST_EXPECT_FALSE(ctx, logger.ExportToCsv(emptyCsvPath));
            std::ifstream existing(emptyCsvPath);
            std::string firstLine;
            std::getline(existing, firstLine);
            TEST_EXPECT_TRUE(ctx, firstLine == "previous");
            existing.close();
            std::remove(emptyCsvPath.c_str());

            logger.StartRecording();
            DrivetrainLogSample s;
            s.timestamp = 10.0;
            logger.RecordSample(s);
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 1);
            logger.StopRecording();
            logger.StartRecording();
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 0);
            s.timestamp = 0.0;
            logger.RecordSample(s);
            TEST_EXPECT_EQ(ctx, static_cast<int>(logger.GetSampleCount()), 1);
        }

        // 6. Contact diagnostics: classification, impulse estimates,
        // aggregation, worst-contact ordering.
        {
            using namespace FRCBananaSim::Physics::ContactDiag;
            const BodyDebugInfo piece{BodyKind::GamePiece, -1, "piece_1"};
            const BodyDebugInfo chassis{BodyKind::Chassis, 0, "base_link"};
            const BodyDebugInfo link{BodyKind::RobotLink, 0, "sidepannel"};
            const BodyDebugInfo net{BodyKind::NetSegment, 0, "net_span0_seg1"};
            const BodyDebugInfo otherChassis{BodyKind::Chassis, 1, "base_link"};
            const BodyDebugInfo field{BodyKind::Field, -1, "hub_wall"};
            const BodyDebugInfo ground{BodyKind::Ground, -1, "ground"};
            TEST_EXPECT_TRUE(ctx, Classify(piece, chassis, 0) == Category::PieceChassis);
            TEST_EXPECT_TRUE(ctx, Classify(chassis, piece, 0) == Category::PieceChassis);
            TEST_EXPECT_TRUE(ctx, Classify(piece, link, 0) == Category::PieceOwnLink);
            TEST_EXPECT_TRUE(ctx, Classify(piece, net, 0) == Category::PieceOwnNet);
            TEST_EXPECT_TRUE(ctx, Classify(piece, otherChassis, 0) == Category::PieceOtherRobot);
            TEST_EXPECT_TRUE(ctx, Classify(piece, field, 0) == Category::PieceField);
            TEST_EXPECT_TRUE(ctx, Classify(piece, ground, 0) == Category::PieceGround);
            TEST_EXPECT_TRUE(ctx, Classify(piece, piece, 0) == Category::PiecePiece);
            TEST_EXPECT_TRUE(ctx, Classify(chassis, field, 0) == Category::ChassisField);
            TEST_EXPECT_TRUE(ctx, Classify(chassis, ground, 0) == Category::ChassisGround);
            TEST_EXPECT_TRUE(ctx, Classify(chassis, otherChassis, 0) == Category::ChassisOtherRobot);
            TEST_EXPECT_TRUE(ctx, Classify(link, field, 0) == Category::Other);

            // Interior piece-vs-chassis rejection: deep + slow is
            // rejected (either body order, any robot's chassis);
            // surface-depth, fast-closing, and non-chassis pairs are
            // always solved (two-way surface reaction preserved).
            TEST_EXPECT_TRUE(ctx, ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis, 0.040, -0.1));
            TEST_EXPECT_TRUE(ctx, ShouldRejectInteriorPieceChassisContact(
                BodyKind::Chassis, BodyKind::GamePiece, 0.072, 0.3));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis, 0.002, -0.1));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis,
                kInteriorPieceChassisPenetrationM, -0.1));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis, 0.050, -8.0));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis, 0.050,
                -kInteriorPieceChassisMaxClosingSpeedMps));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::RobotLink, 0.040, -0.1));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::NetSegment, 0.040, -0.1));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Field, 0.040, -0.1));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::GamePiece, 0.027, -0.1));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::Chassis, BodyKind::Field, 0.040, -0.1));
            // Supporting floor contact (piece-out normal mostly up)
            // stays solid even when deep: it is the basket floor.
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis, 0.040, -0.1, 0.72));
            TEST_EXPECT_TRUE(ctx, !ShouldRejectInteriorPieceChassisContact(
                BodyKind::Chassis, BodyKind::GamePiece, 0.040, -0.1, 0.66));
            // Wall/ceiling squeeze (normal.y <= 0.5) still rejected.
            TEST_EXPECT_TRUE(ctx, ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis, 0.040, -0.1, -0.44));
            TEST_EXPECT_TRUE(ctx, ShouldRejectInteriorPieceChassisContact(
                BodyKind::GamePiece, BodyKind::Chassis, 0.040, -0.1,
                kInteriorPieceChassisSupportNormalY));

            // Ball (0.22 kg) closing at 2 m/s on kinematic link:
            // approach = 0.22*2; penetration 5 mm over 5 ms step adds
            // 0.22*0.005/0.005 = 0.22 N*s; friction = mu * total.
            const auto est = EstimateImpulse(0.005, -2.0, 1.0 / 0.22, 0.0,
                                             0.5, 0.005);
            TEST_EXPECT_NEAR(ctx, est.approachNs, 0.44, 1e-9);
            TEST_EXPECT_NEAR(ctx, est.penetrationNs, 0.22, 1e-9);
            TEST_EXPECT_NEAR(ctx, est.frictionNs, 0.33, 1e-9);
            // Separating, no penetration: no impulse.
            const auto none = EstimateImpulse(0.0, 1.0, 1.0 / 0.22, 0.0,
                                              0.5, 0.005);
            TEST_EXPECT_NEAR(ctx, none.TotalNormalNs(), 0.0, 1e-12);
            // Both infinite mass: no estimate, no divide-by-zero.
            TEST_EXPECT_NEAR(ctx,
                EstimateImpulse(0.01, -1.0, 0.0, 0.0, 0.5, 0.005)
                    .TotalNormalNs(), 0.0, 1e-12);

            CategoryAggregate agg;
            agg.Add(0.004, 2, est, {0.1, 0.0, -0.2});
            agg.Add(0.009, 1, est, {-0.1, 0.0, 0.2});
            TEST_EXPECT_EQ(ctx, static_cast<int>(agg.contactCount), 2);
            TEST_EXPECT_EQ(ctx, static_cast<int>(agg.contactPointCount), 3);
            TEST_EXPECT_NEAR(ctx, agg.penetrationMaxM, 0.009, 1e-12);
            TEST_EXPECT_NEAR(ctx, agg.netImpulseEstNs.Length(), 0.0, 1e-12);

            std::array<WorstContact, kWorstContactCount> worst{};
            for (double pen : {0.002, 0.010, 0.005, 0.001, 0.007})
            {
                WorstContact w;
                w.valid = true;
                w.penetrationM = pen;
                ConsiderWorst(worst, w);
            }
            TEST_EXPECT_NEAR(ctx, worst[0].penetrationM, 0.010, 1e-12);
            TEST_EXPECT_NEAR(ctx, worst[1].penetrationM, 0.007, 1e-12);
            TEST_EXPECT_NEAR(ctx, worst[3].penetrationM, 0.002, 1e-12);
        }

        std::cout << "[DONE] DrivetrainLoggerTest\n";
    }
}