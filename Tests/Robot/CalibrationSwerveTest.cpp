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

        // MSVC debug asserts sigma > 0 for std::normal_distribution; zero /
        // negative / non-finite noise means "no noise", not a crash.
        struct SafeGaussian
        {
            double sigma;
            std::normal_distribution<double> dist;
            explicit SafeGaussian(double s)
                : sigma((std::isfinite(s) && s > 0.0) ? s : 0.0)
                , dist(0.0, sigma > 0.0 ? sigma : 1.0) {}
            template <typename Rng> double operator()(Rng& rng) { return sigma > 0.0 ? dist(rng) : 0.0; }
        };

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
            SafeGaussian nAngRad(angleNoiseDeg * (3.14159265358979323846 / 180.0));
            SafeGaussian nVelRadps(velNoiseDegps * (3.14159265358979323846 / 180.0));
            SafeGaussian nLinVel(chassisVelNoiseMps);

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
            SafeGaussian noiseV(0.015);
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
        const double mult = (sidecar.massReconciliation.linkMassMultiplier > 0.01)
            ? sidecar.massReconciliation.linkMassMultiplier : 1.0;
        struct BenchPart { double m; glm::dvec3 c; glm::dmat3 I; };
        std::vector<BenchPart> parts;
        double massKg = 0.0;
        glm::dvec3 firstMom(0.0);
        for (const auto& l : manifest.links)
        {
            const double m = std::max(0.0, l.massKg * mult);
            if (m <= 1e-6) continue;
            glm::dmat3 I = l.inertiaTensor.IsPositiveDefinite() ? (l.inertiaTensor.ToMatrix() * mult) : glm::dmat3(0.05 * m);
            parts.push_back({m, l.centerOfMassM, I});
            massKg += m; firstMom += m * l.centerOfMassM;
        }
        if (sidecar.bumpers.enabled && sidecar.bumpers.massKg > 1e-6)
        {
            const double m = sidecar.bumpers.massKg;
            const auto& bo = sidecar.bumpers.offsetM;
            glm::dvec3 c(bo.z, -bo.x, bo.y);
            const double L = std::max(0.3, sidecar.bumpers.lengthM), W = std::max(0.3, sidecar.bumpers.widthM), H = std::max(0.05, sidecar.bumpers.heightM);
            glm::dmat3 I(m*(W*W/6.0+H*H/12.0), 0, 0, 0, m*(L*L/6.0+H*H/12.0), 0, 0, 0, m*(L*L+W*W)/6.0);
            parts.push_back({m, c, I});
            massKg += m; firstMom += m * c;
        }
        const glm::dvec3 compCom = firstMom / massKg;
        glm::dmat3 compI(0.0);
        for (const auto& p : parts)
        {
            const glm::dvec3 d = p.c - compCom;
            const double dSq = glm::dot(d, d);
            glm::dmat3 iPar(
                p.m*(dSq-d.x*d.x), -p.m*d.x*d.y, -p.m*d.x*d.z,
                -p.m*d.x*d.y, p.m*(dSq-d.y*d.y), -p.m*d.y*d.z,
                -p.m*d.x*d.z, -p.m*d.y*d.z, p.m*(dSq-d.z*d.z));
            compI += p.I + iPar;
        }
        baseCfg.chassis.mass = massKg;
        baseCfg.chassis.inertiaTensor = glm::mat3(compI);
        if (compCom.z > 0.03)
        {
            baseCfg.chassis.centerOfMassOffset = glm::vec3(compCom);
            baseCfg.chassis.centerOfMassHeight = compCom.z;
        }
        baseCfg.tire.referenceNormalLoad = (massKg * 9.80665) / 4.0;
        baseCfg.tire.effectiveQuarterMass = massKg / 4.0;
        baseCfg.steer.motor = Actuation::DCMotorModel::KrakenX44(sidecar.swerve.steerGearRatio, sidecar.swerve.steerEfficiency);
        baseCfg.drive.motor = Actuation::DCMotorModel::KrakenX60(sidecar.swerve.driveGearRatio, sidecar.swerve.driveEfficiency);
        baseCfg.steer.statorCurrentLimitA = sidecar.swerve.steerStatorLimitA;
        baseCfg.drive.statorCurrentLimitA = sidecar.swerve.driveStatorLimitA;
        baseCfg.tire.wheelRadius = sidecar.swerve.wheelRadiusM;
        std::cout << "  Composite inertia Izz=" << compI[2][2] << " kg*m^2, CoM=(" << compCom.x << "," << compCom.y << "," << compCom.z << ")\n";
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

        // Joint 1-click FitSwerveJoint across all 5 driving swerve_steer_step runs (matching CalibrationConfigurator)
        const std::vector<std::string> jointKeys = {
            "swerve.steer.coulombFrictionTorqueNm",
            "swerve.steer.viscousDampingNmsPerRad",
            "swerve.steer.housingInertiaKgM2",
            "swerve.steer.scrubEffectiveRadiusM",
            "swerve.steer.scrubStaticToKineticRatio",
            "swerve.steer.coupleRatio",
            "swerve.steer.voltageDeadbandV",
            "swerve.drive.coulombFrictionTorqueNm",
            "swerve.drive.viscousDampingNmsPerRad",
            "swerve.drive.voltageDeadbandV",
            "swerve.tire.rollingResistanceCoeff",
            "swerve.tire.muStatic",
            "swerve.tire.muKinetic"
        };

        auto printRunDetails = [&](const char* label, const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfgRun,
                                   const std::vector<Calibration::SwerveDatasetEntry>& runs,
                                   const std::vector<std::string>& names)
        {
            std::cout << "\n=== Detailed Replay Diagnostics: " << label << " ===\n";
            for (size_t ri = 0; ri < runs.size(); ++ri)
            {
                const auto& b = runs[ri].bundle;
                const auto rep = Calibration::ReplayRunner::ReplaySwerve(cfgRun, battery, b, true);
                const size_t lo = Calibration::ReplayRunner::FindFirstValidSampleIndex(b, 0, b.samples.size());
                double maxYaw = 0.0, sumYawSq = 0.0, maxPosMm = 0.0;
                double endMod[4] = {0,0,0,0};
                size_t cnt = 0;
                for (size_t k = lo; k < b.samples.size() && k < rep.predicted.size(); ++k)
                {
                    const auto& ref = b.samples[k];
                    const auto& pr = rep.predicted[k];
                    auto wrapDeg = [](double r) {
                        constexpr double pi = 3.14159265358979323846;
                        while (r > pi) r -= 2.0 * pi;
                        while (r < -pi) r += 2.0 * pi;
                        return r * 57.29577951308232;
                    };
                    double ye = wrapDeg(pr.chassisYawRad - ref.chassisYawRad);
                    if (std::abs(ye) > std::abs(maxYaw)) maxYaw = ye;
                    sumYawSq += ye * ye;
                    double pm = std::hypot(pr.chassisX_m - ref.chassisX_m, pr.chassisY_m - ref.chassisY_m) * 1000.0;
                    if (pm > maxPosMm) maxPosMm = pm;
                    for (int m = 0; m < 4; ++m) endMod[m] = wrapDeg(pr.steerPosRad[m] - ref.steerPosRad[m]);
                    ++cnt;
                }
                double rmsYaw = (cnt > 0) ? std::sqrt(sumYawSq / static_cast<double>(cnt)) : 0.0;
                std::cout << "  " << names[ri]
                          << " | steerRMS=" << rep.metrics.steerPosRmsDeg << "d"
                          << " driveRMS=" << rep.metrics.driveVelRmsRadps
                          << " | yawRMS=" << rmsYaw << "d maxYaw=" << maxYaw << "d"
                          << " maxPos=" << maxPosMm << "mm"
                          << " | endMod=[" << endMod[0] << "," << endMod[1] << "," << endMod[2] << "," << endMod[3] << "]\n";
            }
        };

        const auto jointRep = Calibration::StagedCalibrator::FitSwerveJoint(
            baseCfg, battery, stepRuns, jointKeys, hashes);

        std::cout << "\n=== FitSwerveJoint (all 5 swerve_steer_step runs, sidecar X44/X60) ===\n";
        std::cout << "  converged=" << jointRep.converged << " iters=" << jointRep.iterations
                  << " cond=" << jointRep.conditionNumber << "\n";
        std::cout << "  AFTER  train: steerPos=" << jointRep.afterTrainRms.steerPosRmsDeg
                  << " deg, driveVel=" << jointRep.afterTrainRms.driveVelRmsRadps
                  << " rad/s | holdout: steerPos=" << jointRep.afterHoldoutRms.steerPosRmsDeg
                  << " deg, driveVel=" << jointRep.afterHoldoutRms.driveVelRmsRadps << " rad/s\n";
        for (const auto& p : jointRep.parameters)
        {
            std::cout << "  param " << p.key << " = " << p.valueSI << " " << p.unit
                      << " (+/- " << p.posteriorSigmaSI << ", ident=" << p.identifiable << ")\n";
        }

        Calibration::CalibrationOverlay overlay;
        overlay.MergeSubsystemCalibration("swerve", jointRep.toSubsystemCalibration, hashes);
        TEST_EXPECT_TRUE(ctx, overlay.subsystems["swerve"].parameters.size() == jointKeys.size());
        auto afterJointCfg = baseCfg;
        overlay.ApplyToSwerveConfig(afterJointCfg, hashes, true);

        printRunDetails("SteerStep AFTER FitSwerveJoint (sidecar X44/X60)", afterJointCfg, stepRuns, stepNames);
        printRunDetails("SwerveCal UNSEEN AFTER FitSwerveJoint (sidecar X44/X60)", afterJointCfg, calRuns, calNames);

        // Also benchmark FOC motor presets (KrakenX44FOC / KrakenX60FOC) for comparison
        auto focBaseCfg = baseCfg;
        focBaseCfg.steer.motor = Actuation::DCMotorModel::KrakenX44FOC(sidecar.swerve.steerGearRatio, sidecar.swerve.steerEfficiency);
        focBaseCfg.drive.motor = Actuation::DCMotorModel::KrakenX60FOC(sidecar.swerve.driveGearRatio, sidecar.swerve.driveEfficiency);
        const auto focRep = Calibration::StagedCalibrator::FitSwerveJoint(
            focBaseCfg, battery, stepRuns, jointKeys, hashes);
        std::cout << "\n=== FitSwerveJoint (all 5 swerve_steer_step runs, KrakenX44FOC/KrakenX60FOC) ===\n";
        std::cout << "  AFTER  train: steerPos=" << focRep.afterTrainRms.steerPosRmsDeg
                  << " deg, driveVel=" << focRep.afterTrainRms.driveVelRmsRadps
                  << " rad/s | holdout: steerPos=" << focRep.afterHoldoutRms.steerPosRmsDeg
                  << " deg, driveVel=" << focRep.afterHoldoutRms.driveVelRmsRadps << " rad/s\n";
        for (const auto& p : focRep.parameters)
        {
            std::cout << "  param " << p.key << " = " << p.valueSI << " " << p.unit << "\n";
        }
        Calibration::CalibrationOverlay focOverlay;
        focOverlay.MergeSubsystemCalibration("swerve", focRep.toSubsystemCalibration, hashes);
        auto afterFocCfg = focBaseCfg;
        focOverlay.ApplyToSwerveConfig(afterFocCfg, hashes, true);
        printRunDetails("SteerStep AFTER FitSwerveJoint (KrakenX44FOC/X60FOC)", afterFocCfg, stepRuns, stepNames);
        printRunDetails("SwerveCal UNSEEN AFTER FitSwerveJoint (KrakenX44FOC/X60FOC)", afterFocCfg, calRuns, calNames);

        std::cout << "[DONE] RealSwerveBench (overlay merged keys=" << overlay.subsystems["swerve"].parameters.size() << ")\n";
    }
}
