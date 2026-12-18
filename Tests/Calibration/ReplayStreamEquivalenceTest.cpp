#include "Calibration/ReplayStreamEquivalenceTest.h"

#include "Calibration/ReplayRunner.h"
#include "Calibration/ReplayStreams.h"
#include "Robot/DeviceSlotMap.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <iostream>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Calibration;
    using namespace FRCBananaSim::Robot::Mechanisms::Model;
    using namespace FRCBananaSim::Robot::Drivetrain::Model;

    namespace
    {
        bool BitEqual(double a, double b)
        {
            return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b);
        }

        bool PointsBitIdentical(const ReplayPredictedPoint& a, const ReplayPredictedPoint& b)
        {
            if (!BitEqual(a.timestampS, b.timestampS) ||
                !BitEqual(a.batteryVoltageV, b.batteryVoltageV) ||
                !BitEqual(a.chassisX_m, b.chassisX_m) ||
                !BitEqual(a.chassisY_m, b.chassisY_m) ||
                !BitEqual(a.chassisYawRad, b.chassisYawRad) ||
                !BitEqual(a.chassisVxMps, b.chassisVxMps) ||
                !BitEqual(a.chassisVyMps, b.chassisVyMps) ||
                !BitEqual(a.chassisOmegaRadps, b.chassisOmegaRadps) ||
                !BitEqual(a.mechPosSI, b.mechPosSI) ||
                !BitEqual(a.mechVelSI, b.mechVelSI) ||
                !BitEqual(a.mechCurrentA, b.mechCurrentA) ||
                !BitEqual(a.mechPosBSI, b.mechPosBSI) ||
                !BitEqual(a.mechVelBSI, b.mechVelBSI) ||
                !BitEqual(a.mechCurrentBA, b.mechCurrentBA))
            {
                return false;
            }
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
            {
                if (!BitEqual(a.steerPosRad[i], b.steerPosRad[i]) ||
                    !BitEqual(a.steerVelRadps[i], b.steerVelRadps[i]) ||
                    !BitEqual(a.steerCurrentA[i], b.steerCurrentA[i]) ||
                    !BitEqual(a.drivePosRad[i], b.drivePosRad[i]) ||
                    !BitEqual(a.driveVelRadps[i], b.driveVelRadps[i]) ||
                    !BitEqual(a.driveCurrentA[i], b.driveCurrentA[i]))
                {
                    return false;
                }
            }
            return true;
        }

        CalibrationLogBundle MakeMechBundle(LogTestType type, bool twoAxis)
        {
            CalibrationLogBundle b;
            b.testType = type;
            // Include 2 leading zero-placeholder samples to exercise seedIdx > 0
            for (int i = 0; i < 60; ++i)
            {
                CalibrationLogSample s;
                s.timestampS = i * 0.02;
                s.batteryVoltageV = 12.4;
                if (i >= 2)
                {
                    const double u = (i - 2) * 0.02;
                    s.totalCurrentA = 12.0 + 4.0 * std::sin(u * 2.0);
                    s.mechCmd.mode = Control::MotorControlMode::Voltage;
                    s.mechCmd.demand = 4.5 * std::sin(u * 3.0);
                    s.mechPosSI = 0.25 + 0.1 * u;
                    s.mechVelSI = 0.4;
                    if (twoAxis)
                    {
                        s.mechCmdB.mode = Control::MotorControlMode::Voltage;
                        s.mechCmdB.demand = -2.5 * std::cos(u * 2.0);
                        s.mechPosBSI = -0.15;
                        s.mechVelBSI = 0.2;
                    }
                }
                b.samples.push_back(s);
            }
            return b;
        }

        CalibrationLogBundle MakeSwerveBundle()
        {
            CalibrationLogBundle b;
            b.testType = LogTestType::FullSwerve;
            b.activeModuleMask = 0x0F;
            for (int i = 0; i < 50; ++i)
            {
                CalibrationLogSample s;
                s.timestampS = i * 0.02;
                s.batteryVoltageV = 12.3;
                if (i >= 1)
                {
                    const double u = (i - 1) * 0.02;
                    s.totalCurrentA = 24.0;
                    s.chassisX_m = 2.0;
                    s.chassisY_m = 1.5;
                    s.chassisYawRad = 0.35;
                    s.chassisVxMps = 0.2;
                    s.chassisVyMps = -0.1;
                    s.chassisOmegaRadps = 0.05;
                    for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                    {
                        s.steerPosRad[m] = 0.2 + 0.1 * m;
                        s.steerVelRadps[m] = 0.3;
                        s.drivePosRad[m] = 1.0 * u;
                        s.driveVelRadps[m] = 1.0;
                        s.steerCmds[m] = { Control::MotorControlMode::Voltage, 2.0 };
                        s.driveCmds[m] = { Control::MotorControlMode::Voltage, 4.0 };
                    }
                }
                b.samples.push_back(s);
            }
            return b;
        }
    }

    void RunReplayStreamEquivalenceTest(TestContext& ctx)
    {
        std::cout << "[Test] Running ReplayStreamEquivalenceTest...\n";

        Actuation::BatteryModel battery;

        // 1. Battery stream equivalence + bit-identical reference loop
        {
            const CalibrationLogBundle b = MakeMechBundle(LogTestType::BatteryLoad, false);
            const ReplayResult batch = ReplayRunner::ReplayBattery(battery, b);
            TEST_EXPECT_EQ(ctx, batch.predicted.size(), b.samples.size());

            BatteryReplayStream stream;
            stream.Reset(battery, b.samples[0]);
            std::vector<ReplayPredictedPoint> streamed;
            streamed.push_back(stream.CurrentPoint(b.samples[0].timestampS));
            for (size_t k = 0; k + 1 < b.samples.size(); ++k)
            {
                streamed.push_back(stream.Advance(
                    b.samples[k],
                    std::max(0.0, b.samples[k + 1].timestampS - b.samples[k].timestampS),
                    b.samples[k + 1].timestampS));
            }
            bool allMatch = (batch.predicted.size() == streamed.size());
            for (size_t i = 0; allMatch && i < batch.predicted.size(); ++i)
            {
                allMatch = PointsBitIdentical(batch.predicted[i], streamed[i]);
            }
            TEST_EXPECT_TRUE(ctx, allMatch);
        }

        // 2. Flywheel stream vs inline reference integration
        {
            const CalibrationLogBundle b = MakeMechBundle(LogTestType::Flywheel, false);
            FlywheelPlantParams params;
            params.motor = Actuation::DCMotorModel::KrakenX60();
            params.gearRatio = 2.0;
            params.flywheelInertiaKgm2 = 0.008;
            const ReplayResult batch = ReplayRunner::ReplayFlywheel(params, battery, b);

            const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(b);
            FlywheelPlantState refSt;
            refSt.angularPositionRad = b.samples[seedIdx].mechPosSI;
            refSt.angularVelocityRadps = b.samples[seedIdx].mechVelSI;

            bool allMatch = (batch.predicted.size() == b.samples.size());
            for (size_t k = 0; k <= seedIdx && allMatch; ++k)
            {
                allMatch = BitEqual(batch.predicted[k].mechPosSI, refSt.angularPositionRad) &&
                           BitEqual(batch.predicted[k].mechVelSI, refSt.angularVelocityRadps);
            }
            for (size_t k = seedIdx; k + 1 < b.samples.size() && allMatch; ++k)
            {
                const double busV = battery.CalculateTerminalVoltage(b.samples[k].totalCurrentA);
                double rem = std::max(0.0, b.samples[k + 1].timestampS - b.samples[k].timestampS);
                while (rem > 1e-7)
                {
                    const double subDt = std::min(0.001, rem);
                    FlywheelPlantModel::Step(params, refSt, b.samples[k].mechCmd, busV, subDt);
                    rem -= subDt;
                }
                allMatch = BitEqual(batch.predicted[k + 1].mechPosSI, refSt.angularPositionRad) &&
                           BitEqual(batch.predicted[k + 1].mechVelSI, refSt.angularVelocityRadps) &&
                           BitEqual(batch.predicted[k + 1].mechCurrentA, refSt.statorCurrentA) &&
                           BitEqual(batch.predicted[k + 1].batteryVoltageV, busV);
            }
            TEST_EXPECT_TRUE(ctx, allMatch);
        }

        // 3. Arm, Elevator, Differential, Coupled stream equivalence
        {
            const CalibrationLogBundle bArm = MakeMechBundle(LogTestType::Arm, false);
            ArmPlantParams armP;
            armP.motor = Actuation::DCMotorModel::KrakenX60();
            armP.gearRatio = 40.0;
            armP.effectiveInertiaKgm2 = 0.35;
            const ReplayResult batchArm = ReplayRunner::ReplayArm(armP, battery, bArm);

            const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(bArm);
            MechanismReplayStream stream;
            stream.Reset(armP, battery, bArm.samples[seedIdx]);
            TEST_EXPECT_TRUE(ctx, stream.ArmState() != nullptr);
            bool match = (batchArm.predicted.size() == bArm.samples.size());
            for (size_t k = 0; k <= seedIdx && match; ++k)
            {
                match = PointsBitIdentical(
                    batchArm.predicted[k],
                    stream.CurrentPoint(bArm.samples[k].timestampS, bArm.samples[seedIdx].batteryVoltageV));
            }
            for (size_t k = seedIdx; k + 1 < bArm.samples.size() && match; ++k)
            {
                match = PointsBitIdentical(
                    batchArm.predicted[k + 1],
                    stream.Advance(bArm.samples[k], bArm.samples[k + 1].timestampS - bArm.samples[k].timestampS, bArm.samples[k + 1].timestampS));
            }
            TEST_EXPECT_TRUE(ctx, match);
        }

        {
            const CalibrationLogBundle bElev = MakeMechBundle(LogTestType::Elevator, false);
            ElevatorPlantParams elevP;
            elevP.motor = Actuation::DCMotorModel::KrakenX60();
            elevP.gearRatio = 9.0;
            elevP.drumRadiusM = 0.0254;
            elevP.effectiveMassKg = 8.0;
            elevP.gravityMassKg = 6.0;
            const ReplayResult batchElev = ReplayRunner::ReplayElevator(elevP, battery, bElev);
            const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(bElev);
            MechanismReplayStream stream;
            stream.Reset(elevP, battery, bElev.samples[seedIdx]);
            TEST_EXPECT_TRUE(ctx, stream.ElevatorState() != nullptr);
            bool match = true;
            for (size_t k = seedIdx; k + 1 < bElev.samples.size() && match; ++k)
            {
                match = PointsBitIdentical(
                    batchElev.predicted[k + 1],
                    stream.Advance(bElev.samples[k], bElev.samples[k + 1].timestampS - bElev.samples[k].timestampS, bElev.samples[k + 1].timestampS));
            }
            TEST_EXPECT_TRUE(ctx, match);
        }

        {
            const CalibrationLogBundle bDiff = MakeMechBundle(LogTestType::Differential, true);
            DifferentialPlantParams diffP;
            diffP.motorA = Actuation::DCMotorModel::KrakenX60();
            diffP.motorB = Actuation::DCMotorModel::KrakenX60();
            diffP.gearRatioA = 12.0;
            diffP.gearRatioB = 12.0;
            const ReplayResult batchDiff = ReplayRunner::ReplayDifferential(diffP, battery, bDiff);
            const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(bDiff);
            MechanismReplayStream stream;
            stream.Reset(diffP, battery, bDiff.samples[seedIdx]);
            TEST_EXPECT_TRUE(ctx, stream.DifferentialState() != nullptr);
            bool match = true;
            for (size_t k = seedIdx; k + 1 < bDiff.samples.size() && match; ++k)
            {
                match = PointsBitIdentical(
                    batchDiff.predicted[k + 1],
                    stream.Advance(bDiff.samples[k], bDiff.samples[k + 1].timestampS - bDiff.samples[k].timestampS, bDiff.samples[k + 1].timestampS));
            }
            TEST_EXPECT_TRUE(ctx, match);
        }

        {
            const CalibrationLogBundle bCoup = MakeMechBundle(LogTestType::Coupled, true);
            CoupledPlantParams coupP;
            coupP.motorA = Actuation::DCMotorModel::KrakenX60();
            coupP.motorB = Actuation::DCMotorModel::KrakenX60();
            coupP.gearRatioA = 10.0;
            coupP.gearRatioB = 10.0;
            const ReplayResult batchCoup = ReplayRunner::ReplayCoupled(coupP, battery, bCoup);
            const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(bCoup);
            MechanismReplayStream stream;
            stream.Reset(coupP, battery, bCoup.samples[seedIdx]);
            TEST_EXPECT_TRUE(ctx, stream.CoupledState() != nullptr);
            bool match = true;
            for (size_t k = seedIdx; k + 1 < bCoup.samples.size() && match; ++k)
            {
                match = PointsBitIdentical(
                    batchCoup.predicted[k + 1],
                    stream.Advance(bCoup.samples[k], bCoup.samples[k + 1].timestampS - bCoup.samples[k].timestampS, bCoup.samples[k + 1].timestampS));
            }
            TEST_EXPECT_TRUE(ctx, match);
        }

        // 4. Swerve stream equivalence (onGround = true & false)
        {
            const CalibrationLogBundle bSw = MakeSwerveBundle();
            SwerveDrivetrainConfig cfg = SwerveDrivetrainConfig::CreateMK5nR3Reference();
            for (int groundMode = 0; groundMode < 2; ++groundMode)
            {
                const bool onGround = (groundMode == 0);
                const ReplayResult batch = ReplayRunner::ReplaySwerve(cfg, battery, bSw, onGround);
                const size_t seedIdx = ReplayRunner::FindFirstValidSampleIndex(bSw);
                SwerveReplayStream stream;
                stream.Reset(cfg, battery, bSw, seedIdx, onGround);
                bool match = (batch.predicted.size() == bSw.samples.size());
                for (size_t k = 0; k <= seedIdx && match; ++k)
                {
                    match = PointsBitIdentical(batch.predicted[k], stream.CurrentPoint(bSw.samples[k].timestampS));
                }
                for (size_t k = seedIdx; k + 1 < bSw.samples.size() && match; ++k)
                {
                    match = PointsBitIdentical(
                        batch.predicted[k + 1],
                        stream.Advance(bSw.samples[k], bSw.samples[k + 1].timestampS - bSw.samples[k].timestampS, bSw.samples[k + 1].timestampS));
                }
                TEST_EXPECT_TRUE(ctx, match);
            }
        }
    }
}
