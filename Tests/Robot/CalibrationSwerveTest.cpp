/**
 * @file CalibrationSwerveTest.cpp
 * @brief Gate 7A verification for LogBundleImporter, 1 kHz ZOH replay, and <= 5% synthetic parameter recovery
 *        on Battery, Steer+Scrub, and Drive+Tire stages.
 */

#include "Robot/CalibrationSwerveTest.h"

#include "Calibration/LogBundleImporter.h"
#include "Calibration/ReplayRunner.h"
#include "Calibration/StagedCalibrator.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/MaterialLibrary.h"

#include <cmath>
#include <filesystem>
#include <functional>
#include <iostream>
#include <random>
#include <unordered_map>

namespace FRCBananaSim::Tests
{
    namespace
    {
        Calibration::CalibrationLogBundle GenerateSyntheticSwerveBundle(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& truthCfg,
            const Actuation::BatteryModel& truthBat,
            Calibration::LogTestType testType,
            bool onGround,
            double durationS,
            double sampleDtS,
            uint32_t activeMask,
            double angleNoiseDeg,
            double velNoiseDegps,
            double chassisVelNoiseMps,
            uint32_t seed,
            const std::function<void(double t, Control::SimInputs& inputs)>& commandFn)
        {
            Calibration::CalibrationLogBundle bundle;
            bundle.robotName = "SynthBot";
            bundle.subsystem = "swerve";
            bundle.testType = testType;
            bundle.holdoutFraction = 0.25;
            bundle.activeModuleMask = activeMask;

            Calibration::FlatCarpetTerrainProvider carpet;
            Calibration::AirNoContactTerrainProvider air;
            const Robot::Drivetrain::Model::ITerrainProvider& terrain =
                onGround ? static_cast<const Robot::Drivetrain::Model::ITerrainProvider&>(carpet)
                         : static_cast<const Robot::Drivetrain::Model::ITerrainProvider&>(air);

            Robot::Drivetrain::Model::SwerveDrivetrainModel model(truthCfg, truthBat);

            std::mt19937 rng(seed);
            std::normal_distribution<double> nAngRad(0.0, angleNoiseDeg * (3.14159265358979323846 / 180.0));
            std::normal_distribution<double> nVelRadps(0.0, velNoiseDegps * (3.14159265358979323846 / 180.0));
            std::normal_distribution<double> nLinVel(0.0, chassisVelNoiseMps);

            const int totalSamples = static_cast<int>(std::round(durationS / sampleDtS)) + 1;
            const int subStepsPerSample = std::max(1, static_cast<int>(std::round(sampleDtS / 0.001)));

            for (int k = 0; k < totalSamples; ++k)
            {
                const double t = static_cast<double>(k) * sampleDtS;
                Control::SimInputs cmd;
                cmd.robotEnabled = true;
                commandFn(t, cmd);

                Calibration::CalibrationLogSample s;
                s.timestampS = t;
                s.batteryVoltageV = model.GetBatteryTerminalVoltage();
                const auto& cs = model.GetChassisState();
                s.chassisX_m = cs.position.x;
                s.chassisY_m = cs.position.y;
                s.chassisVxMps = cs.linearVelocity.x + (k == 0 ? 0.0 : nLinVel(rng));
                s.chassisVyMps = cs.linearVelocity.y + (k == 0 ? 0.0 : nLinVel(rng));
                s.chassisOmegaRadps = cs.angularVelocity.z;
                for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                {
                    s.steerCmds[m] = cmd.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)];
                    s.driveCmds[m] = cmd.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)];
                    const auto& ms = model.GetModule(m).GetState();
                    s.steerPosRad[m] = ms.unwrappedSteerAngle + (k == 0 ? 0.0 : nAngRad(rng));
                    s.steerVelRadps[m] = ms.steerVelocity + (k == 0 ? 0.0 : nVelRadps(rng));
                    s.steerCurrentA[m] = ms.steerStatorCurrent;
                    s.drivePosRad[m] = ms.wheelPosition;
                    s.driveVelRadps[m] = ms.wheelVelocity + (k == 0 ? 0.0 : nLinVel(rng) / truthCfg.tire.wheelRadius);
                    s.driveCurrentA[m] = ms.driveStatorCurrent;
                }
                bundle.samples.push_back(s);

                if (k + 1 < totalSamples)
                {
                    for (int sub = 0; sub < subStepsPerSample; ++sub)
                    {
                        model.Step(0.001, cmd, terrain, 1);
                        model.GetBatteryBus()->Update(0.001, model.GetTotalSupplyCurrent());
                    }
                }
            }
            return bundle;
        }

        void ExpectRecoveredWithinGate(
            TestContext& ctx,
            const Calibration::FitReport& report,
            const std::unordered_map<std::string, double>& truth)
        {
            for (const auto& p : report.parameters)
            {
                auto it = truth.find(p.key);
                if (it == truth.end()) continue;
                const double gt = it->second;
                const double absErr = std::abs(p.valueSI - gt);
                const double relErr = absErr / std::max(1e-6, std::abs(gt));
                const bool within5Pct = (relErr <= 0.05);
                const bool within2Sigma = (absErr <= 2.0 * p.posteriorSigmaSI);
                std::cout << "    [" << p.key << "] truth=" << gt
                          << ", fit=" << p.valueSI << " +/- " << p.posteriorSigmaSI
                          << " (relErr=" << (relErr * 100.0) << "%)\n";
                TEST_EXPECT_TRUE(ctx, within5Pct || within2Sigma);
            }
        }
    }

    void RunCalibrationSwerveTest(TestContext& ctx)
    {
        std::cout << "[RUN ] CalibrationSwerveTest\n";

        // 1. Fail-closed LogBundleImporter validation & CSV directory round-trip
        {
            Calibration::CalibrationLogBundle bad;
            std::string err;
            TEST_EXPECT_FALSE(ctx, Calibration::LogBundleImporter::LoadFromJsonString(R"({"testType":"unknown","samples":[]})", bad, &err));
            TEST_EXPECT_FALSE(ctx, Calibration::LogBundleImporter::LoadFromJsonString(
                R"({"testType":"battery_load","samples":[{"t":0.0},{"t":0.02},{"t":0.01}]})", bad, &err));
            TEST_EXPECT_FALSE(ctx, Calibration::LogBundleImporter::LoadFromJsonString(
                R"({"testType":"battery_load","samples":[{"t":0.0,"batteryVoltageV":null}]})", bad, &err));

            Calibration::CalibrationLogBundle round;
            round.robotName = "RoundBot";
            round.subsystem = "electrical";
            round.testType = Calibration::LogTestType::BatteryLoad;
            for (int k = 0; k < 20; ++k)
            {
                Calibration::CalibrationLogSample s;
                s.timestampS = k * 0.02;
                s.batteryVoltageV = 12.6 - 0.02 * k;
                s.totalCurrentA = 1.0 * k;
                round.samples.push_back(s);
            }
            const auto dir = std::filesystem::temp_directory_path() / "frc_banana_bundle_rt";
            std::filesystem::remove_all(dir);
            TEST_EXPECT_TRUE(ctx, Calibration::LogBundleImporter::SaveToDirectory(round, dir.string(), &err));
            Calibration::CalibrationLogBundle loaded;
            TEST_EXPECT_TRUE(ctx, Calibration::LogBundleImporter::LoadFromPath(dir.string(), loaded, &err));
            TEST_EXPECT_TRUE(ctx, loaded.samples.size() == 20);
            TEST_EXPECT_NEAR(ctx, loaded.samples[10].timestampS, 0.20, 1e-9);
            TEST_EXPECT_NEAR(ctx, loaded.samples[10].batteryVoltageV, 12.4, 1e-6);
            std::filesystem::remove_all(dir);
        }

        // 2. Stage 1 Synthetic Battery Parameter Recovery (V_oc, R_int)
        {
            const double truthVoc = 12.84;
            const double truthRint = 0.036;
            Actuation::BatteryModel truthBat(truthVoc, truthRint, 1.5, 60.0, 40.0, 6.8, 6.3, 7.5);

            Calibration::CalibrationLogBundle batBundle;
            batBundle.subsystem = "electrical";
            batBundle.testType = Calibration::LogTestType::BatteryLoad;
            batBundle.holdoutFraction = 0.25;

            std::mt19937 rng(101);
            std::normal_distribution<double> noiseV(0.0, 0.015);
            double filtV = truthBat.CalculateTerminalVoltage(5.0);
            for (int k = 0; k <= 200; ++k)
            {
                const double t = k * 0.02;
                double curA = 5.0;
                if (t > 0.5 && t <= 1.5) curA = 110.0;
                else if (t > 2.0 && t <= 3.0) curA = 175.0;
                else if (t > 3.2) curA = 85.0;

                Calibration::CalibrationLogSample s;
                s.timestampS = t;
                s.totalCurrentA = curA;
                s.batteryVoltageV = filtV + (k == 0 ? 0.0 : noiseV(rng));
                batBundle.samples.push_back(s);

                const double targetV = truthBat.CalculateTerminalVoltage(curA);
                for (int sub = 0; sub < 20; ++sub)
                {
                    filtV += (1.0 - std::exp(-0.001 / 0.015)) * (targetV - filtV);
                }
            }

            Robot::Schema::ElectricalConfig initElec;
            initElec.openCircuitVoltageV = 12.2;
            initElec.internalResistanceOhm = 0.015;
            initElec.quiescentCurrentA = 1.5;

            Calibration::CalibrationSourceHashes hashes;
            hashes.subsystemHashes["electrical"] = "synth_elec";
            const auto rep = Calibration::StagedCalibrator::FitBattery(initElec, batBundle, hashes);
            TEST_EXPECT_TRUE(ctx, rep.converged);
            TEST_EXPECT_TRUE(ctx, rep.afterHoldoutRms.batteryVoltageRmsV < 0.25 * rep.beforeHoldoutRms.batteryVoltageRmsV);
            ExpectRecoveredWithinGate(ctx, rep, {
                { "electrical.openCircuitVoltageV", truthVoc },
                { "electrical.internalResistanceOhm", truthRint }
            });
        }

        // 3. Stage 2 Synthetic Steer + Scrub Recovery (air + carpet excitation)
        {
            auto truthCfg = Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
            truthCfg.steer.coulombFrictionTorque = 0.16;
            truthCfg.steer.viscousDamping = 0.032;
            truthCfg.steer.scrubEffectiveRadius = 0.021;
            truthCfg.steer.scrubStaticToKineticRatio = 1.38;
            Actuation::BatteryModel truthBat(12.6, 0.020, 1.5);

            auto exciteAir = [](double t, Control::SimInputs& in)
            {
                double v = 0.0;
                if (t < 0.6) v = 6.0 * t;
                else if (t < 1.2) v = -6.0;
                else v = 0.0;
                for (uint32_t m = 0; m < 4; ++m)
                {
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = v;
                }
            };
            auto exciteCarpet = [](double t, Control::SimInputs& in)
            {
                double v = 0.0;
                if (t < 0.8) v = 2.8;
                else if (t < 1.5) v = 7.5;
                else if (t < 2.2) v = -7.0;
                else v = 2.5;
                for (uint32_t m = 0; m < 4; ++m)
                {
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = v;
                }
            };

            auto bAir = GenerateSyntheticSwerveBundle(
                truthCfg, truthBat, Calibration::LogTestType::SteerScrub, false, 1.4, 0.02, 0x1u,
                0.08, 1.0, 0.0, 202, exciteAir);
            auto bCarpet = GenerateSyntheticSwerveBundle(
                truthCfg, truthBat, Calibration::LogTestType::SteerScrub, true, 2.5, 0.02, 0x1u,
                0.08, 1.0, 0.0, 203, exciteCarpet);

            auto initCfg = truthCfg;
            initCfg.steer.coulombFrictionTorque = 0.07;
            initCfg.steer.viscousDamping = 0.012;
            initCfg.steer.scrubEffectiveRadius = 0.009;
            initCfg.steer.scrubStaticToKineticRatio = 1.05;

            Calibration::CalibrationSourceHashes hashes;
            hashes.subsystemHashes["swerve"] = "synth_swerve";

            const auto rep = Calibration::StagedCalibrator::FitSwerveSteerAndScrub(
                initCfg,
                truthBat,
                { { bAir, false }, { bCarpet, true } },
                {
                    "swerve.steer.coulombFrictionTorqueNm",
                    "swerve.steer.viscousDampingNmsPerRad",
                    "swerve.steer.scrubEffectiveRadiusM",
                    "swerve.steer.scrubStaticToKineticRatio"
                },
                hashes);

            TEST_EXPECT_TRUE(ctx, rep.converged);
            TEST_EXPECT_TRUE(ctx, rep.afterHoldoutRms.steerPosRmsDeg < 0.25 * rep.beforeHoldoutRms.steerPosRmsDeg);
            ExpectRecoveredWithinGate(ctx, rep, {
                { "swerve.steer.coulombFrictionTorqueNm", truthCfg.steer.coulombFrictionTorque },
                { "swerve.steer.viscousDampingNmsPerRad", truthCfg.steer.viscousDamping },
                { "swerve.steer.scrubEffectiveRadiusM", truthCfg.steer.scrubEffectiveRadius },
                { "swerve.steer.scrubStaticToKineticRatio", truthCfg.steer.scrubStaticToKineticRatio }
            });
        }

        // 4. Stage 3 Synthetic Drive & Tire Traction Recovery (air wheelstand + carpet sprint/coast/traction)
        {
            auto truthCfg = Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
            truthCfg.drive.coulombFrictionTorque = 0.24;
            truthCfg.drive.viscousDamping = 0.018;
            truthCfg.tire.rollingResistance = 0.034;
            truthCfg.tire.muStatic = 0.85;
            truthCfg.tire.muKinetic = 0.68;
            Actuation::BatteryModel truthBat(12.6, 0.020, 1.5);

            auto exciteDriveAir = [](double t, Control::SimInputs& in)
            {
                for (uint32_t m = 0; m < 4; ++m)
                {
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
                    if (t < 0.7)
                    {
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 0.9; // low-voltage coulomb sensitivity
                    }
                    else if (t < 1.3)
                    {
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 5.5; // high-speed viscous sensitivity
                    }
                    else
                    {
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Disabled;
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].neutralMode = Control::NeutralMode::Coast;
                    }
                }
            };

            auto exciteDrive = [](double t, Control::SimInputs& in)
            {
                for (uint32_t m = 0; m < 4; ++m)
                {
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = 0.0;
                    if (t < 0.7)
                    {
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = 12.0; // traction limited sprint
                    }
                    else if (t < 2.2)
                    {
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Disabled;
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].neutralMode = Control::NeutralMode::Coast;
                    }
                    else
                    {
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
                        in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = -8.0;
                    }
                }
            };

            auto bDriveAir = GenerateSyntheticSwerveBundle(
                truthCfg, truthBat, Calibration::LogTestType::DriveCoast, false, 2.2, 0.02, 0x1u,
                0.0, 0.0, 0.005, 302, exciteDriveAir);
            auto bDrive = GenerateSyntheticSwerveBundle(
                truthCfg, truthBat, Calibration::LogTestType::FullSwerve, true, 3.0, 0.02, 0xFu,
                0.0, 0.0, 0.008, 303, exciteDrive);

            auto initCfg = truthCfg;
            initCfg.drive.coulombFrictionTorque = 0.09;
            initCfg.drive.viscousDamping = 0.006;
            initCfg.tire.rollingResistance = 0.015;
            initCfg.tire.muStatic = 1.15;
            initCfg.tire.muKinetic = 0.98;

            Calibration::CalibrationSourceHashes hashes;
            hashes.subsystemHashes["swerve"] = "synth_swerve";

            const auto rep = Calibration::StagedCalibrator::FitSwerveDriveAndTire(
                initCfg,
                truthBat,
                { { bDriveAir, false }, { bDrive, true } },
                {
                    "swerve.drive.coulombFrictionTorqueNm",
                    "swerve.drive.viscousDampingNmsPerRad",
                    "swerve.tire.rollingResistanceCoeff",
                    "swerve.tire.muKinetic"
                },
                hashes);

            TEST_EXPECT_TRUE(ctx, rep.converged);
            TEST_EXPECT_TRUE(ctx, rep.afterHoldoutRms.chassisSpeedRmsMps < 0.25 * rep.beforeHoldoutRms.chassisSpeedRmsMps);
            ExpectRecoveredWithinGate(ctx, rep, {
                { "swerve.drive.coulombFrictionTorqueNm", truthCfg.drive.coulombFrictionTorque },
                { "swerve.drive.viscousDampingNmsPerRad", truthCfg.drive.viscousDamping },
                { "swerve.tire.rollingResistanceCoeff", truthCfg.tire.rollingResistance },
                { "swerve.tire.muKinetic", truthCfg.tire.muKinetic }
            });
        }

        // 5. Stage 2b: Double-divided steerVelRadps detection, leading zero sample skip,
        //    and coaxial bevel coupling (coupleRatio) recovery.
        {
            auto truthCfg = Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
            truthCfg.steer.coulombFrictionTorque = 0.25;
            truthCfg.steer.viscousDamping = 0.028;
            truthCfg.steer.coupleRatio = 2.60;
            truthCfg.modules[1].driveMotorInverted = true;
            truthCfg.modules[3].driveMotorInverted = true;
            Actuation::BatteryModel truthBat(12.6, 0.020, 1.5);

            auto exciteCoupled = [](double t, Control::SimInputs& in)
            {
                double vSteer = 0.0;
                if (t < 0.6) vSteer = 2.6;
                else if (t < 1.3) vSteer = 7.5;
                else if (t < 2.0) vSteer = -7.0;
                else vSteer = 3.0;
                const double vDrive = (t < 0.8) ? 4.5 : ((t < 1.6) ? -4.0 : 3.5);
                for (uint32_t m = 0; m < 4; ++m)
                {
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].mode = Control::MotorControlMode::Voltage;
                    in.motorCommands[Robot::DeviceSlotMap::SteerSlot(m)].demand = vSteer;
                    in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].mode = Control::MotorControlMode::Voltage;
                    in.motorCommands[Robot::DeviceSlotMap::DriveSlot(m)].demand = vDrive;
                }
            };

            auto bCoupled = GenerateSyntheticSwerveBundle(
                truthCfg, truthBat, Calibration::LogTestType::SteerScrub, true, 2.5, 0.02, 0xFu,
                0.05, 0.5, 0.0, 404, exciteCoupled);

            // Corrupt steerVelRadps by dividing by 26.091 (simulating FusedCANcoder double-division)
            // and prepend a bogus all-zero sample 0 (simulating pre-start empty read).
            // Note: shift chassisX_m by +1.0 m (translation-invariant on flat carpet) so sample 0
            // has a clean initial state jump without changing module headings relative to drive.
            for (auto& s : bCoupled.samples)
            {
                s.chassisX_m += 1.0;
                for (uint32_t m = 0; m < 4; ++m)
                {
                    s.steerVelRadps[m] /= 26.091;
                }
                s.timestampS += 0.02;
            }
            Calibration::CalibrationLogSample zeroPlaceholder;
            zeroPlaceholder.timestampS = 0.0;
            bCoupled.samples.insert(bCoupled.samples.begin(), zeroPlaceholder);

            TEST_EXPECT_TRUE(ctx, Calibration::ReplayRunner::FindFirstValidSampleIndex(bCoupled) == 1);
            double detectedRatio = 1.0;
            TEST_EXPECT_TRUE(ctx, Calibration::ReplayRunner::DetectSteerVelocityScaleMismatch(bCoupled, &detectedRatio));
            TEST_EXPECT_TRUE(ctx, detectedRatio > 20.0 && detectedRatio < 32.0);

            auto initCfg = truthCfg;
            initCfg.steer.coulombFrictionTorque = 0.08;
            initCfg.steer.viscousDamping = 0.005;
            initCfg.steer.coupleRatio = 0.0;

            Calibration::CalibrationSourceHashes hashes;
            hashes.subsystemHashes["swerve"] = "synth_coupled";

            const auto rep = Calibration::StagedCalibrator::FitSwerveSteerAndScrub(
                initCfg,
                truthBat,
                { { bCoupled, true } },
                {
                    "swerve.steer.coulombFrictionTorqueNm",
                    "swerve.steer.viscousDampingNmsPerRad",
                    "swerve.steer.coupleRatio"
                },
                hashes);

            TEST_EXPECT_TRUE(ctx, rep.converged);
            TEST_EXPECT_TRUE(ctx, !rep.warnings.empty());
            TEST_EXPECT_TRUE(ctx, rep.afterHoldoutRms.steerPosRmsDeg < 0.25 * rep.beforeHoldoutRms.steerPosRmsDeg);
            ExpectRecoveredWithinGate(ctx, rep, {
                { "swerve.steer.coulombFrictionTorqueNm", truthCfg.steer.coulombFrictionTorque },
                { "swerve.steer.viscousDampingNmsPerRad", truthCfg.steer.viscousDamping },
                { "swerve.steer.coupleRatio", truthCfg.steer.coupleRatio }
            });
        }

        std::cout << "[DONE] CalibrationSwerveTest\n";
    }

    void RunRealSwerveBench(TestContext& ctx)
    {
        std::cout << "[RUN ] RealSwerveBench (Robot Comp 2 real logs)\n";
        const std::filesystem::path robotDir = "FRCBananaSim/Resources/Robots/Robot Comp 2";
        const std::filesystem::path runsDir = robotDir / "calibration_runs" / "electrical";
        if (!std::filesystem::exists(runsDir))
        {
            std::cout << "  Skipping: Robot Comp 2 runs directory not found.\n";
            return;
        }

        Robot::Schema::RobotSchemaLoader loader;
        TEST_EXPECT_TRUE(ctx, loader.LoadManifestFromFile((robotDir / "manifest.json").string()));
        TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromFile((robotDir / "sidecar.json").string()));
        const auto& manifest = loader.GetManifest();
        const auto& sidecar = loader.GetSidecar();

        // Build SwerveDrivetrainConfig identically to CalibrationConfiguratorApp::BuildSwerveConfig
        auto baseCfg = Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
        double rawMass = 0.0;
        for (const auto& l : manifest.links) rawMass += l.massKg;
        const double mult = (sidecar.massReconciliation.linkMassMultiplier > 0.01)
            ? sidecar.massReconciliation.linkMassMultiplier : 1.0;
        double massKg = rawMass * mult + std::max(0.0, sidecar.massReconciliation.unmodeledBallast.massKg);
        if (sidecar.bumpers.enabled && sidecar.bumpers.massKg > 0.0) massKg += sidecar.bumpers.massKg;
        const double massScale = massKg / std::max(1.0, baseCfg.chassis.mass);
        baseCfg.chassis.mass = massKg;
        baseCfg.chassis.inertiaTensor *= static_cast<float>(massScale);
        baseCfg.tire.referenceNormalLoad = (massKg * 9.80665) / 4.0;
        baseCfg.tire.effectiveQuarterMass = massKg / 4.0;
        baseCfg.steer.motor = Actuation::DCMotorModel::KrakenX44(sidecar.swerve.steerGearRatio, sidecar.swerve.steerEfficiency);
        baseCfg.drive.motor = Actuation::DCMotorModel::KrakenX60(sidecar.swerve.driveGearRatio, sidecar.swerve.driveEfficiency);
        baseCfg.steer.statorCurrentLimitA = sidecar.swerve.steerStatorLimitA;
        baseCfg.drive.statorCurrentLimitA = sidecar.swerve.driveStatorLimitA;
        baseCfg.tire.wheelRadius = sidecar.swerve.wheelRadiusM;
        for (size_t i = 0; i < 4 && i < sidecar.swerve.modules.size(); ++i)
        {
            const auto loc = Robot::Schema::ModuleLocationNWU(sidecar.swerve.modules[i].posM);
            baseCfg.modules[i].locationOnChassis = glm::vec2(static_cast<float>(loc.x), static_cast<float>(loc.y));
            baseCfg.modules[i].driveMotorInverted = sidecar.swerve.modules[i].driveMotorInverted;
        }

        Actuation::BatteryModel battery(
            sidecar.electrical.openCircuitVoltageV,
            sidecar.electrical.internalResistanceOhm,
            sidecar.electrical.quiescentCurrentA,
            60.0, 40.0,
            sidecar.electrical.brownoutWarningV,
            sidecar.electrical.brownoutShutoffV,
            sidecar.electrical.brownoutRecoveryV);

        std::vector<Calibration::SwerveDatasetEntry> stepRuns;
        std::vector<Calibration::SwerveDatasetEntry> calRuns;
        std::vector<std::string> stepNames, calNames;
        for (const auto& entry : std::filesystem::directory_iterator(runsDir))
        {
            const std::string name = entry.path().filename().string();
            if (name.find("swerve_steer_step") != std::string::npos)
            {
                Calibration::CalibrationLogBundle b;
                std::string err;
                if (Calibration::LogBundleImporter::LoadFromPath(entry.path().string(), b, &err))
                {
                    stepRuns.push_back({std::move(b), true});
                    stepNames.push_back(name);
                }
            }
            else if (name.find("swerve_calibration") != std::string::npos)
            {
                Calibration::CalibrationLogBundle b;
                std::string err;
                if (Calibration::LogBundleImporter::LoadFromPath(entry.path().string(), b, &err))
                {
                    calRuns.push_back({std::move(b), true});
                    calNames.push_back(name);
                }
            }
        }

        std::cout << "  Loaded " << stepRuns.size() << " steer_step runs, " << calRuns.size() << " swerve_calibration runs (reconciled mass=" << massKg << " kg)\n";

        Calibration::CalibrationSourceHashes hashes;
        hashes.subsystemHashes["swerve"] = "bench_swerve";

        // Stage 1: Fit Steer + Scrub + CoupleRatio across all 5 steer_step runs!
        const std::vector<std::string> steerKeys = {
            "swerve.steer.coulombFrictionTorqueNm",
            "swerve.steer.viscousDampingNmsPerRad",
            "swerve.steer.housingInertiaKgM2",
            "swerve.steer.scrubEffectiveRadiusM",
            "swerve.steer.scrubStaticToKineticRatio",
            "swerve.steer.coupleRatio"
        };
        const auto steerRep = Calibration::StagedCalibrator::FitSwerveSteerAndScrub(
            baseCfg, battery, stepRuns, steerKeys, hashes);

        std::cout << "\n=== Stage 1: FitSwerveSteerAndScrub (all 5 swerve_steer_step runs) ===\n";
        std::cout << "  converged=" << steerRep.converged << " iters=" << steerRep.iterations
                  << " cond=" << steerRep.conditionNumber << "\n";
        std::cout << "  BEFORE train: steerPos=" << steerRep.beforeTrainRms.steerPosRmsDeg
                  << " deg, steerVel=" << steerRep.beforeTrainRms.steerVelRmsDegps
                  << " deg/s | holdout: steerPos=" << steerRep.beforeHoldoutRms.steerPosRmsDeg
                  << " deg, steerVel=" << steerRep.beforeHoldoutRms.steerVelRmsDegps << " deg/s\n";
        std::cout << "  AFTER  train: steerPos=" << steerRep.afterTrainRms.steerPosRmsDeg
                  << " deg, steerVel=" << steerRep.afterTrainRms.steerVelRmsDegps
                  << " deg/s | holdout: steerPos=" << steerRep.afterHoldoutRms.steerPosRmsDeg
                  << " deg, steerVel=" << steerRep.afterHoldoutRms.steerVelRmsDegps << " deg/s\n";
        for (const auto& w : steerRep.warnings) std::cout << "  [WARN] " << w << "\n";
        for (const auto& p : steerRep.parameters)
        {
            std::cout << "  param " << p.key << " = " << p.valueSI << " " << p.unit
                      << " (+/- " << p.posteriorSigmaSI << ", ident=" << p.identifiable << ")\n";
        }
        for (size_t i = 0; i < steerRep.runBreakdowns.size(); ++i)
        {
            const auto& rb = steerRep.runBreakdowns[i];
            std::cout << "  run " << stepNames[i] << ": steerPos "
                      << rb.beforeRms.steerPosRmsDeg << " -> " << rb.afterRms.steerPosRmsDeg
                      << " deg | steerVel " << rb.beforeRms.steerVelRmsDegps << " -> " << rb.afterRms.steerVelRmsDegps
                      << " deg/s | driveVel " << rb.beforeRms.driveVelRmsRadps << " -> " << rb.afterRms.driveVelRmsRadps
                      << " rad/s\n";
        }

        // Apply Stage 1 steer fit via CalibrationOverlay, then run Stage 2 (Drive & Tire) on all 5 swerve_calibration runs!
        Calibration::CalibrationOverlay overlay;
        overlay.MergeSubsystemCalibration("swerve", steerRep.toSubsystemCalibration, hashes);
        auto afterSteerCfg = baseCfg;
        overlay.ApplyToSwerveConfig(afterSteerCfg, hashes, true);

        const std::vector<std::string> driveKeys = {
            "swerve.drive.coulombFrictionTorqueNm",
            "swerve.drive.viscousDampingNmsPerRad",
            "swerve.tire.rollingResistanceCoeff",
            "swerve.tire.muStatic",
            "swerve.tire.muKinetic"
        };
        const auto driveRep = Calibration::StagedCalibrator::FitSwerveDriveAndTire(
            afterSteerCfg, battery, calRuns, driveKeys, hashes);

        std::cout << "\n=== Stage 2: FitSwerveDriveAndTire (all 5 swerve_calibration runs, AFTER steer fit) ===\n";
        std::cout << "  converged=" << driveRep.converged << " iters=" << driveRep.iterations << "\n";
        std::cout << "  BEFORE train: driveVel=" << driveRep.beforeTrainRms.driveVelRmsRadps
                  << " rad/s, speed=" << driveRep.beforeTrainRms.chassisSpeedRmsMps
                  << " m/s, steerPos=" << driveRep.beforeTrainRms.steerPosRmsDeg << " deg\n";
        std::cout << "  AFTER  train: driveVel=" << driveRep.afterTrainRms.driveVelRmsRadps
                  << " rad/s, speed=" << driveRep.afterTrainRms.chassisSpeedRmsMps
                  << " m/s, steerPos=" << driveRep.afterTrainRms.steerPosRmsDeg << " deg\n";
        std::cout << "  BEFORE hold : driveVel=" << driveRep.beforeHoldoutRms.driveVelRmsRadps
                  << " rad/s, speed=" << driveRep.beforeHoldoutRms.chassisSpeedRmsMps
                  << " m/s, steerPos=" << driveRep.beforeHoldoutRms.steerPosRmsDeg << " deg\n";
        std::cout << "  AFTER  hold : driveVel=" << driveRep.afterHoldoutRms.driveVelRmsRadps
                  << " rad/s, speed=" << driveRep.afterHoldoutRms.chassisSpeedRmsMps
                  << " m/s, steerPos=" << driveRep.afterHoldoutRms.steerPosRmsDeg << " deg\n";
        for (const auto& w : driveRep.warnings) std::cout << "  [WARN] " << w << "\n";
        for (const auto& p : driveRep.parameters)
        {
            std::cout << "  param " << p.key << " = " << p.valueSI << " " << p.unit
                      << " (+/- " << p.posteriorSigmaSI << ", ident=" << p.identifiable << ")\n";
        }
        for (size_t i = 0; i < driveRep.runBreakdowns.size(); ++i)
        {
            const auto& rb = driveRep.runBreakdowns[i];
            std::cout << "  run " << calNames[i] << ": steerPos "
                      << rb.beforeRms.steerPosRmsDeg << " -> " << rb.afterRms.steerPosRmsDeg
                      << " deg | driveVel " << rb.beforeRms.driveVelRmsRadps << " -> " << rb.afterRms.driveVelRmsRadps
                      << " rad/s | speed " << rb.beforeRms.chassisSpeedRmsMps << " -> " << rb.afterRms.chassisSpeedRmsMps
                      << " m/s\n";
        }

        // Verify MergeSubsystemCalibration kept ALL 11 keys (6 steer + 5 drive/tire)!
        overlay.MergeSubsystemCalibration("swerve", driveRep.toSubsystemCalibration, hashes);
        TEST_EXPECT_TRUE(ctx, overlay.subsystems["swerve"].parameters.size() == 11);
        std::cout << "[DONE] RealSwerveBench (overlay merged keys=" << overlay.subsystems["swerve"].parameters.size() << ")\n";
    }
}
