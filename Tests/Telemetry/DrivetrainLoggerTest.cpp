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

        std::cout << "[DONE] DrivetrainLoggerTest\n";
    }
}