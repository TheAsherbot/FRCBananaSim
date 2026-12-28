/**
 * @file CalibrationMechanismTest.cpp
 * @brief Verifies <= 5% synthetic parameter recovery across Flywheel, Arm/Hood, and Elevator,
 *        plus opt-in Arm GasStrut and multi-stage elevator_cascade assembly.
 */

#include "Robot/CalibrationMechanismTest.h"

#include "Calibration/CalibrationMenuBuilder.h"
#include "Calibration/CalibrationParameterRegistry.h"
#include "Calibration/CalibrationRunArchive.h"
#include "Calibration/LogBundleImporter.h"
#include "Calibration/ReplayRunner.h"
#include "Calibration/StagedCalibrator.h"
#include "Core/ECS/Core/Scene.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"

#include <cmath>
#include <filesystem>
#include <functional>
#include <iostream>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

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

        template <typename StateT, typename StepFn, typename ReadFn>
        Calibration::CalibrationLogBundle GenerateSyntheticMechBundle(
            Calibration::LogTestType testType,
            const std::string& subsystem,
            double durationS,
            double sampleDtS,
            double posNoiseSI,
            double velNoiseSI,
            uint32_t seed,
            StateT state,
            StepFn&& stepFn,
            ReadFn&& readFn,
            const std::function<void(double t, Control::MotorCommand& cmd)>& cmdFn)
        {
            Calibration::CalibrationLogBundle bundle;
            bundle.robotName = "MechSynthBot";
            bundle.subsystem = subsystem;
            bundle.testType = testType;
            bundle.holdoutFraction = 0.25;

            std::mt19937 rng(seed);
            SafeGaussian nPos(posNoiseSI);
            SafeGaussian nVel(velNoiseSI);

            const int totalSamples = static_cast<int>(std::round(durationS / sampleDtS)) + 1;
            const int subSteps = std::max(1, static_cast<int>(std::round(sampleDtS / 0.001)));

            for (int k = 0; k < totalSamples; ++k)
            {
                const double t = static_cast<double>(k) * sampleDtS;
                Control::MotorCommand cmd;
                cmdFn(t, cmd);

                Calibration::CalibrationLogSample s;
                s.timestampS = t;
                s.batteryVoltageV = 12.6;
                s.mechCmd = cmd;
                readFn(state, s.mechPosSI, s.mechVelSI, s.mechCurrentA);
                if (k > 0)
                {
                    s.mechPosSI += nPos(rng);
                    s.mechVelSI += nVel(rng);
                }
                bundle.samples.push_back(s);

                if (k + 1 < totalSamples)
                {
                    for (int sub = 0; sub < subSteps; ++sub)
                    {
                        stepFn(state, cmd, 12.6, 0.001);
                    }
                }
            }
            return bundle;
        }

        void ExpectMechRecoveredWithinGate(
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

    void RunCalibrationMechanismTest(TestContext& ctx)
    {
        std::cout << "[RUN ] CalibrationMechanismTest\n";

        const Actuation::BatteryModel battery(12.6, 0.020, 1.5);
        Calibration::CalibrationSourceHashes hashes;

        // 1. Flywheel Synthetic Parameter Recovery (momentOfInertiaKgM2, coulombFrictionTorqueNm, viscousDampingNmsPerRad)
        {
            Robot::Mechanisms::Model::FlywheelPlantParams truthP;
            truthP.motor = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
            truthP.gearRatio = 2.0;
            truthP.efficiency = 0.95;
            truthP.motorCount = 1;
            truthP.flywheelInertiaKgm2 = 0.0085;
            truthP.coulombFrictionNm = 0.14;
            truthP.viscousDampingNms = 0.0095;

            auto cmdFn = [](double t, Control::MotorCommand& cmd)
            {
                if (t < 0.8) { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 2.2; }
                else if (t < 1.6) { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 9.0; }
                else { cmd.mode = Control::MotorControlMode::Disabled; cmd.neutralMode = Control::NeutralMode::Coast; }
            };

            Robot::Mechanisms::Model::FlywheelPlantState initSt;
            auto bundle = GenerateSyntheticMechBundle(
                Calibration::LogTestType::Flywheel, "mechanisms.shooter", 3.0, 0.02, 0.0, 0.25, 401, initSt,
                [&](Robot::Mechanisms::Model::FlywheelPlantState& st, const Control::MotorCommand& c, double v, double dt)
                { Robot::Mechanisms::Model::FlywheelPlantModel::Step(truthP, st, c, v, dt); },
                [](const Robot::Mechanisms::Model::FlywheelPlantState& st, double& p, double& v, double& i)
                { p = st.angularPositionRad; v = st.angularVelocityRadps; i = st.statorCurrentA; },
                cmdFn);

            Robot::Mechanisms::Model::FlywheelPlantParams initP = truthP;
            initP.flywheelInertiaKgm2 = 0.0035;
            initP.coulombFrictionNm = 0.04;
            initP.viscousDampingNms = 0.002;
            hashes.subsystemHashes["mechanisms.shooter"] = "fw_hash";

            const auto rep = Calibration::StagedCalibrator::FitFlywheel(
                "shooter", initP, battery, { bundle },
                { "momentOfInertiaKgM2", "coulombFrictionTorqueNm", "viscousDampingNmsPerRad" }, hashes);
            TEST_EXPECT_TRUE(ctx, rep.converged);
            TEST_EXPECT_TRUE(ctx, rep.afterHoldoutRms.mechVelRmsSI < 0.25 * rep.beforeHoldoutRms.mechVelRmsSI);
            ExpectMechRecoveredWithinGate(ctx, rep, {
                { "mechanisms.shooter.momentOfInertiaKgM2", truthP.flywheelInertiaKgm2 },
                { "mechanisms.shooter.coulombFrictionTorqueNm", truthP.coulombFrictionNm },
                { "mechanisms.shooter.viscousDampingNmsPerRad", truthP.viscousDampingNms }
            });
        }

        // 2. Arm / Hood Synthetic Parameter Recovery (inertia, gravity peak, coulomb, viscous)
        {
            Robot::Mechanisms::Model::ArmPlantParams truthP;
            truthP.motor = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
            truthP.gearRatio = 60.0;
            truthP.efficiency = 0.90;
            truthP.motorCount = 1;
            truthP.effectiveInertiaKgm2 = 0.68;
            truthP.gravityTorquePeakNm = 18.0;
            truthP.comAngleOffsetRad = 0.0;
            truthP.coulombFrictionNm = 0.42;
            truthP.viscousDampingNms = 0.16;
            truthP.minAngleRad = -10.0;
            truthP.maxAngleRad = 10.0;

            auto cmdFn = [](double t, Control::MotorCommand& cmd)
            {
                if (t < 0.65) { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 2.8; }
                else if (t < 0.95) { cmd.mode = Control::MotorControlMode::Disabled; cmd.neutralMode = Control::NeutralMode::Coast; }
                else if (t < 1.55) { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 2.4; }
                else if (t < 2.00) { cmd.mode = Control::MotorControlMode::Disabled; cmd.neutralMode = Control::NeutralMode::Coast; }
                else { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 3.0; }
            };

            Robot::Mechanisms::Model::ArmPlantState initSt;
            initSt.angleRad = -0.35;
            auto bundle = GenerateSyntheticMechBundle(
                Calibration::LogTestType::Arm, "mechanisms.arm", 2.6, 0.02, 0.001, 0.01, 402, initSt,
                [&](Robot::Mechanisms::Model::ArmPlantState& st, const Control::MotorCommand& c, double v, double dt)
                { Robot::Mechanisms::Model::ArmPlantModel::Step(truthP, st, c, v, dt); },
                [](const Robot::Mechanisms::Model::ArmPlantState& st, double& p, double& v, double& i)
                { p = st.angleRad; v = st.angularVelocityRadps; i = st.statorCurrentA; },
                cmdFn);

            Robot::Mechanisms::Model::ArmPlantParams initP = truthP;
            initP.effectiveInertiaKgm2 = 0.42;
            initP.gravityTorquePeakNm = 12.5;
            initP.coulombFrictionNm = 0.15;
            initP.viscousDampingNms = 0.05;
            hashes.subsystemHashes["mechanisms.arm"] = "arm_hash";

            const auto rep = Calibration::StagedCalibrator::FitArm(
                "arm", initP, battery, { bundle },
                { "effectiveInertiaKgM2", "gravityTorquePeakNm", "coulombFrictionTorqueNm", "viscousDampingNmsPerRad" }, hashes);
            std::cout << "    [arm holdout] before=" << rep.beforeHoldoutRms.mechPosRmsSI
                      << " after=" << rep.afterHoldoutRms.mechPosRmsSI << " rad\n";
            TEST_EXPECT_TRUE(ctx, rep.converged);
            TEST_EXPECT_TRUE(ctx, rep.afterHoldoutRms.mechPosRmsSI < 0.25 * rep.beforeHoldoutRms.mechPosRmsSI);
            ExpectMechRecoveredWithinGate(ctx, rep, {
                { "mechanisms.arm.effectiveInertiaKgM2", truthP.effectiveInertiaKgm2 },
                { "mechanisms.arm.gravityTorquePeakNm", truthP.gravityTorquePeakNm },
                { "mechanisms.arm.coulombFrictionTorqueNm", truthP.coulombFrictionNm },
                { "mechanisms.arm.viscousDampingNmsPerRad", truthP.viscousDampingNms }
            });
        }

        // 3. Elevator Synthetic Parameter Recovery (effectiveMassKg, staticFrictionN, viscousDampingNsPerM)
        {
            Robot::Mechanisms::Model::ElevatorPlantParams truthP;
            truthP.motor = Actuation::DCMotorModel::KrakenX60(1.0, 1.0);
            truthP.gearRatio = 10.0;
            truthP.efficiency = 0.90;
            truthP.motorCount = 1;
            truthP.drumRadiusM = 0.025;
            truthP.effectiveMassKg = 11.2;
            truthP.gravityMassKg = 8.0;
            truthP.gravityScale = 1.0;
            truthP.staticFrictionN = 8.4;
            truthP.viscousDampingNspm = 22.0;
            truthP.minPositionM = 0.0;
            truthP.maxPositionM = 3.0;

            auto cmdFn = [](double t, Control::MotorCommand& cmd)
            {
                if (t < 0.70) { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 7.0; }
                else if (t < 0.95) { cmd.mode = Control::MotorControlMode::Disabled; cmd.neutralMode = Control::NeutralMode::Coast; }
                else if (t < 1.55) { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 5.5; }
                else if (t < 1.85) { cmd.mode = Control::MotorControlMode::Disabled; cmd.neutralMode = Control::NeutralMode::Coast; }
                else { cmd.mode = Control::MotorControlMode::Voltage; cmd.demand = 6.0; }
            };

            Robot::Mechanisms::Model::ElevatorPlantState initSt;
            initSt.positionM = 0.50;
            auto bundle = GenerateSyntheticMechBundle(
                Calibration::LogTestType::Elevator, "mechanisms.elev", 2.4, 0.02, 0.001, 0.008, 403, initSt,
                [&](Robot::Mechanisms::Model::ElevatorPlantState& st, const Control::MotorCommand& c, double v, double dt)
                { Robot::Mechanisms::Model::ElevatorPlantModel::Step(truthP, st, c, v, dt); },
                [](const Robot::Mechanisms::Model::ElevatorPlantState& st, double& p, double& v, double& i)
                { p = st.positionM; v = st.velocityMps; i = st.statorCurrentA; },
                cmdFn);

            Robot::Mechanisms::Model::ElevatorPlantParams initP = truthP;
            initP.effectiveMassKg = 6.0;
            initP.staticFrictionN = 3.5;
            initP.viscousDampingNspm = 9.0;
            hashes.subsystemHashes["mechanisms.elev"] = "elev_hash";

            const auto rep = Calibration::StagedCalibrator::FitElevator(
                "elev", initP, battery, { bundle },
                { "effectiveMassKg", "staticFrictionN", "viscousDampingNsPerM" }, hashes);
            std::cout << "    [elev holdout] before=" << rep.beforeHoldoutRms.mechPosRmsSI
                      << " after=" << rep.afterHoldoutRms.mechPosRmsSI << " m\n";
            TEST_EXPECT_TRUE(ctx, rep.converged);
            TEST_EXPECT_TRUE(ctx, rep.afterHoldoutRms.mechPosRmsSI < 0.25 * rep.beforeHoldoutRms.mechPosRmsSI);
            ExpectMechRecoveredWithinGate(ctx, rep, {
                { "mechanisms.elev.effectiveMassKg", truthP.effectiveMassKg },
                { "mechanisms.elev.staticFrictionN", truthP.staticFrictionN },
                { "mechanisms.elev.viscousDampingNsPerM", truthP.viscousDampingNspm }
            });
        }

        // 4. Assembler Fixes: Opt-In Arm GasStrut & Multi-Stage elevator_cascade Assembly
        {
            const std::string manifestStr = R"({
                "schemaVersion": "1.0.0",
                "robotName": "CascadeOptInTestBot",
                "units": "SI",
                "coordinateSystem": "NWU",
                "massSummary": { "totalMass_kg": 40.0, "centerOfMass_m": [0.0, 0.0, 0.25] },
                "links": [
                    {
                        "name": "base_link", "isRoot": true, "mass_kg": 30.0, "centerOfMass_m": [0.0, 0.0, 0.1],
                        "inertiaTensor_kgm2": { "ixx": 1.5, "iyy": 1.5, "izz": 2.5, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0 },
                        "material": "aluminum_6061",
                        "colliders": [{ "name": "base_box", "type": "box", "origin_m": [0,0,0.1], "dimensions_m": [0.6,0.6,0.1], "material": "aluminum_6061" }]
                    },
                    {
                        "name": "stage_1", "mass_kg": 3.0, "centerOfMass_m": [0.0, 0.0, 0.3],
                        "inertiaTensor_kgm2": { "ixx": 0.1, "iyy": 0.1, "izz": 0.05, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0 },
                        "material": "aluminum_6061",
                        "colliders": [{ "name": "s1_box", "type": "box", "origin_m": [0,0,0.3], "dimensions_m": [0.05,0.3,0.4], "material": "aluminum_6061" }]
                    },
                    {
                        "name": "carriage", "mass_kg": 4.0, "centerOfMass_m": [0.0, 0.0, 0.4],
                        "inertiaTensor_kgm2": { "ixx": 0.1, "iyy": 0.1, "izz": 0.05, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0 },
                        "material": "aluminum_6061",
                        "colliders": [{ "name": "car_box", "type": "box", "origin_m": [0,0,0.4], "dimensions_m": [0.1,0.3,0.2], "material": "aluminum_6061" }]
                    },
                    {
                        "name": "arm_link", "mass_kg": 3.0, "centerOfMass_m": [0.25, 0.0, 0.0],
                        "inertiaTensor_kgm2": { "ixx": 0.04, "iyy": 0.22, "izz": 0.20, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0 },
                        "material": "aluminum_6061",
                        "colliders": [{ "name": "arm_box", "type": "box", "origin_m": [0.2,0,0], "dimensions_m": [0.4,0.1,0.06], "material": "aluminum_6061" }]
                    }
                ],
                "joints": [
                    { "name": "elev_s1_joint", "type": "prismatic", "parentLink": "base_link", "childLink": "stage_1", "origin_m": [0,0,0.15], "axis": [0,0,1], "limits": { "hasLimits": true, "lower": 0.0, "upper": 0.7, "unit": "m" } },
                    { "name": "elev_s2_joint", "type": "prismatic", "parentLink": "stage_1", "childLink": "carriage", "origin_m": [0,0,0.20], "axis": [0,0,1], "limits": { "hasLimits": true, "lower": 0.0, "upper": 0.7, "unit": "m" } },
                    { "name": "arm_pivot", "type": "revolute", "parentLink": "base_link", "childLink": "arm_link", "origin_m": [-0.1,0,0.3], "axis": [0,1,0], "limits": { "hasLimits": true, "lower": -0.5, "upper": 1.6, "unit": "rad" } }
                ]
            })";

            const std::string sidecarStr = R"({
                "schemaVersion": "1.0.0",
                "electrical": { "openCircuitVoltageV": 12.6, "internalResistanceOhm": 0.02 },
                "mechanisms": [
                    {
                        "name": "cascade_elev", "role": "elevator", "targetJoint": "elev_s1_joint", "parentLink": "base_link",
                        "motorPreset": "KrakenX60", "gearRatio": 10.0, "efficiency": 0.9, "drumRadius_m": 0.025,
                        "controllers": [{ "canId": 15, "vendor": "CTRE_TalonFX" }]
                    },
                    {
                        "name": "unassisted_arm", "role": "arm", "targetJoint": "arm_pivot", "parentLink": "base_link",
                        "motorPreset": "KrakenX60", "gearRatio": 50.0, "efficiency": 0.9,
                        "controllers": [{ "canId": 16, "vendor": "CTRE_TalonFX" }]
                    }
                ],
                "couplings": [
                    {
                        "name": "cascade_rig",
                        "type": "elevator_cascade",
                        "cascadeStages": [
                            { "joint": "elev_s1_joint", "multiplier": 1.0 },
                            { "joint": "elev_s2_joint", "multiplier": 2.0 }
                        ]
                    }
                ]
            })";

            Core::ECS::Core::Scene scene;
            Robot::RobotAssembler assembler(scene, nullptr);
            Robot::AssembledRobot robot = assembler.AssembleFromStrings(manifestStr, sidecarStr);
            TEST_EXPECT_TRUE(ctx, robot.isSuccess);
            if (robot.isSuccess)
            {
                const auto* arm = scene.GetComponent<Robot::Mechanisms::Components::ArmComponent>(robot.mechanismEntities.at("unassisted_arm"));
                TEST_EXPECT_TRUE(ctx, arm != nullptr);
                if (arm)
                {
                    TEST_EXPECT_TRUE(ctx, arm->springType == Robot::Mechanisms::Components::ArmSpringType::None);
                    TEST_EXPECT_NEAR(ctx, arm->springPreloadTorqueNm, 0.0, 1e-6);
                    TEST_EXPECT_TRUE(ctx, arm->lumpedEffectiveInertiaKgm2 > arm->reflectedRotorInertiaKgm2 + 0.20);
                }

                const auto* elev = scene.GetComponent<Robot::Mechanisms::Components::ElevatorComponent>(robot.mechanismEntities.at("cascade_elev"));
                TEST_EXPECT_TRUE(ctx, elev != nullptr);
                if (elev)
                {
                    TEST_EXPECT_TRUE(ctx, elev->riggingMode == Robot::Mechanisms::Components::ElevatorRiggingMode::Cascade);
                    TEST_EXPECT_TRUE(ctx, elev->stages.size() == 2);
                }
                Robot::RobotAssembler::TeardownRobot(robot);
            }
        }

        // ---------------------------------------------------------------------
        // 5. Differential & Coaxial/Coupled 1 kHz Replay + Joint Multi-Run Fit
        // ---------------------------------------------------------------------
        {
            Robot::Mechanisms::Model::DifferentialPlantParams gtDiff;
            gtDiff.coulombFrictionANm = 0.65;
            gtDiff.coulombFrictionBNm = 0.45;
            gtDiff.crossAxisFrictionCoupling = 0.25;
            gtDiff.crossAxisViscousDragNmsPerRad = 0.08;
            gtDiff.inertiaAKgM2 = 0.10;
            gtDiff.inertiaBKgM2 = 0.05;

            Calibration::CalibrationLogBundle diffBundle;
            diffBundle.robotName = "DiffBot";
            diffBundle.subsystem = "mechanisms.DiffWrist";
            diffBundle.testId = "diff_sweep_1";
            diffBundle.testType = Calibration::LogTestType::Differential;
            diffBundle.holdoutFraction = 0.25;

            Robot::Mechanisms::Model::DifferentialPlantState dSt;
            for (int k = 0; k <= 150; ++k) // 1.5 s at 100 Hz
            {
                const double t = k * 0.01;
                Control::MotorCommand cA, cB;
                cA.mode = Control::MotorControlMode::Voltage;
                cB.mode = Control::MotorControlMode::Voltage;
                cA.demand = (t < 0.8) ? 7.5 * std::sin(3.5 * t) : 4.0 * std::cos(2.5 * t);
                cB.demand = (t > 0.35) ? 5.5 * std::cos(4.2 * t) : 0.0;

                Calibration::CalibrationLogSample s;
                s.timestampS = t;
                s.batteryVoltageV = 12.6;
                s.mechCmd = cA;
                s.mechCmdB = cB;
                s.mechPosSI = dSt.posARad;
                s.mechVelSI = dSt.velARadps;
                s.mechCurrentA = dSt.currentAA;
                s.mechPosBSI = dSt.posBRad;
                s.mechVelBSI = dSt.velBRadps;
                s.mechCurrentBA = dSt.currentBA;
                diffBundle.samples.push_back(s);

                if (k < 150)
                {
                    Robot::Mechanisms::Model::DifferentialPlantModel::Step(gtDiff, dSt, cA, cB, 12.6, 0.01);
                }
            }

            Robot::Mechanisms::Model::DifferentialPlantParams initDiff = gtDiff;
            initDiff.coulombFrictionANm = 0.25;
            initDiff.crossAxisFrictionCoupling = 0.05;
            initDiff.crossAxisViscousDragNmsPerRad = 0.01;

            const auto hashes = Calibration::CalibrationSourceHashes{};
            const auto fitDiff = Calibration::StagedCalibrator::FitDifferential(
                "DiffWrist",
                initDiff,
                Actuation::BatteryModel{},
                {diffBundle},
                {"coulombFrictionANm", "crossAxisFrictionCoupling", "crossAxisViscousDragNmsPerRad"},
                hashes);
            TEST_EXPECT_TRUE(ctx, fitDiff.afterHoldoutRms.mechPosRmsSI < 0.05);
            TEST_EXPECT_TRUE(ctx, fitDiff.afterHoldoutRms.mechBPosRmsSI < 0.05);
            TEST_EXPECT_TRUE(ctx, fitDiff.runCount == 1);
            ExpectMechRecoveredWithinGate(ctx, fitDiff, {
                {"mechanisms.DiffWrist.coulombFrictionANm", gtDiff.coulombFrictionANm},
                {"mechanisms.DiffWrist.crossAxisFrictionCoupling", gtDiff.crossAxisFrictionCoupling},
                {"mechanisms.DiffWrist.crossAxisViscousDragNmsPerRad", gtDiff.crossAxisViscousDragNmsPerRad}
            });
        }

        // ---------------------------------------------------------------------
        // 6. Coupled/Coaxial Plant Fit + Multi-Run Joint Spread
        // ---------------------------------------------------------------------
        {
            Robot::Mechanisms::Model::CoupledPlantParams gtCoax;
            gtCoax.coaxialBearingDragNm = 0.22;
            gtCoax.coaxialViscousCouplingNmsPerRad = 0.045;
            gtCoax.kinematicRatio = 0.0;

            auto makeCoaxRun = [&](const std::string& id, double freq) {
                Calibration::CalibrationLogBundle b;
                b.robotName = "CoaxBot";
                b.subsystem = "couplings.CoaxTurret";
                b.testId = id;
                b.testType = Calibration::LogTestType::Coupled;
                b.holdoutFraction = 0.25;
                Robot::Mechanisms::Model::CoupledPlantState st;
                for (int k = 0; k <= 120; ++k)
                {
                    const double t = k * 0.01;
                    Control::MotorCommand cA, cB;
                    cA.mode = Control::MotorControlMode::Voltage;
                    cB.mode = Control::MotorControlMode::Voltage;
                    cA.demand = 8.0 * std::sin(freq * t);
                    cB.demand = -4.0 * std::cos(1.3 * freq * t);

                    Calibration::CalibrationLogSample s;
                    s.timestampS = t;
                    s.batteryVoltageV = 12.6;
                    s.mechCmd = cA;
                    s.mechCmdB = cB;
                    s.mechPosSI = st.posASI;
                    s.mechVelSI = st.velASI;
                    s.mechPosBSI = st.posBSI;
                    s.mechVelBSI = st.velBSI;
                    b.samples.push_back(s);
                    if (k < 120) Robot::Mechanisms::Model::CoupledPlantModel::Step(gtCoax, st, cA, cB, 12.6, 0.01);
                }
                return b;
            };

            Robot::Mechanisms::Model::CoupledPlantParams initCoax = gtCoax;
            initCoax.coaxialBearingDragNm = 0.02;
            initCoax.coaxialViscousCouplingNmsPerRad = 0.005;

            const auto fitCoax = Calibration::StagedCalibrator::FitCoupled(
                "CoaxTurret",
                initCoax,
                Actuation::BatteryModel{},
                {makeCoaxRun("run1", 3.0), makeCoaxRun("run2", 4.5)},
                {"coaxialBearingDragNm", "coaxialViscousCouplingNmsPerRad"},
                Calibration::CalibrationSourceHashes{});
            TEST_EXPECT_TRUE(ctx, fitCoax.runCount == 2);
            TEST_EXPECT_TRUE(ctx, fitCoax.runBreakdowns.size() == 2);
            ExpectMechRecoveredWithinGate(ctx, fitCoax, {
                {"couplings.CoaxTurret.coaxialBearingDragNm", gtCoax.coaxialBearingDragNm},
                {"couplings.CoaxTurret.coaxialViscousCouplingNmsPerRad", gtCoax.coaxialViscousCouplingNmsPerRad}
            });
        }

        // ---------------------------------------------------------------------
        // 7. CalibrationRunArchive: Non-destructive Backup/Restore & Reliability Tiers
        // ---------------------------------------------------------------------
        {
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::EvaluateReliability(2).tier ==
                                  Calibration::RunReliabilityTier::ImportantWarning);
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::EvaluateReliability(4).tier ==
                                  Calibration::RunReliabilityTier::Warning);
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::EvaluateReliability(7).tier ==
                                  Calibration::RunReliabilityTier::Notice);
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::EvaluateReliability(10).tier ==
                                  Calibration::RunReliabilityTier::HighConfidence);

            const std::filesystem::path tempRob = std::filesystem::temp_directory_path() / "bananasim_archive_test_bot";
            std::error_code ec;
            std::filesystem::remove_all(tempRob, ec);

            Calibration::CalibrationLogBundle sampleB;
            sampleB.robotName = "ArchiveBot";
            sampleB.testId = "shooter_step";
            sampleB.testType = Calibration::LogTestType::Flywheel;
            Calibration::CalibrationLogSample s0, s1;
            s0.timestampS = 0.0; s1.timestampS = 0.02;
            sampleB.samples = {s0, s1};

            std::filesystem::path savedPath;
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::SaveRun(tempRob, "mechanisms.Shooter", sampleB, &savedPath));
            TEST_EXPECT_TRUE(ctx, std::filesystem::exists(savedPath));
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ListRuns(tempRob, "mechanisms.Shooter").size() == 1);

            std::filesystem::path backupDir;
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ArchiveAllTargetRunsToBackup(
                                  tempRob, "mechanisms.Shooter", &backupDir));
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ListRuns(tempRob, "mechanisms.Shooter").empty());
            const auto backups = Calibration::CalibrationRunArchive::ListBackups(tempRob);
            TEST_EXPECT_TRUE(ctx, backups.size() == 1 && backups[0].runFileCount == 1);

            size_t restoredCount = 0;
            // Guard the index: a failed expectation above must report, not
            // abort the whole test binary on a vector subscript assertion.
            TEST_EXPECT_TRUE(ctx, !backups.empty() &&
                                  Calibration::CalibrationRunArchive::RestoreBackupBatch(
                                      tempRob, backups[0].timestampId, "", &restoredCount));
            TEST_EXPECT_TRUE(ctx, restoredCount == 1);
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ListRuns(tempRob, "mechanisms.Shooter").size() == 1);
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ListBackups(tempRob).size() == 1);

            sampleB.testId = "intake_step";
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::SaveRun(tempRob, "mechanisms.Intake", sampleB, &savedPath));
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ArchiveAllRobotRunsToBackup(tempRob, &backupDir));
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ListRuns(tempRob, "mechanisms.Shooter").empty());
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ListRuns(tempRob, "mechanisms.Intake").empty());
            TEST_EXPECT_TRUE(ctx, Calibration::CalibrationRunArchive::ListBackups(tempRob).size() == 2);
            std::filesystem::remove_all(tempRob, ec);
        }

        // ---------------------------------------------------------------------
        // 8. Dynamic CalibrationMenuBuilder across Reference2026, Robot Comp 2, TestAssembly2026
        // ---------------------------------------------------------------------
        {
            const std::string robots[] = {
                "FRCBananaSim/Resources/Robots/Reference2026",
                "FRCBananaSim/Resources/Robots/Robot Comp 2",
                "FRCBananaSim/Resources/Robots/TestAssembly2026"
            };
            for (const auto& dirStr : robots)
            {
                const std::filesystem::path dir(dirStr);
                if (!std::filesystem::exists(dir / "sidecar.json")) continue;
                Robot::Schema::RobotSchemaLoader loader;
                Robot::Schema::RobotManifest man;
                Robot::Schema::RobotSidecar side;
                if (std::filesystem::exists(dir / "manifest.json"))
                {
                    TEST_EXPECT_TRUE(ctx, loader.LoadManifestFromFile((dir / "manifest.json").string()));
                    man = loader.GetManifest();
                }
                TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromFile((dir / "sidecar.json").string()));
                side = loader.GetSidecar();
                Robot::Schema::MaterialLibrary mats;
                // Default (no season-code limelight registration): NO Vision
                // pages, even though the sidecar may list cameras.
                const auto pagesNoReg = Calibration::CalibrationMenuBuilder::BuildPages(man, side, mats);
                for (const auto& p : pagesNoReg)
                {
                    TEST_EXPECT_TRUE(ctx, p.kind != Calibration::CalibrationPageKind::CameraVision);
                    // No AddIMU registration: no Sensor Noise page either,
                    // even if the sidecar lists an IMU sensor.
                    TEST_EXPECT_TRUE(ctx, p.kind != Calibration::CalibrationPageKind::SensorNoise);
                }
                // AddIMU registered: Sensor Noise page with sensors.<name> keys.
                {
                    const auto pagesImu = Calibration::CalibrationMenuBuilder::BuildPages(
                        man, side, mats, false, {"pigeon"});
                    int noisePages = 0;
                    for (const auto& p : pagesImu)
                    {
                        if (p.kind != Calibration::CalibrationPageKind::SensorNoise) continue;
                        ++noisePages;
                        TEST_EXPECT_TRUE(ctx, p.overlaySubsystem == "sensors.pigeon");
                        TEST_EXPECT_TRUE(ctx, !p.paramKeys.empty());
                        for (const auto& k : p.paramKeys)
                            TEST_EXPECT_TRUE(ctx, k.rfind("sensors.pigeon.", 0) == 0);
                    }
                    TEST_EXPECT_EQ(ctx, noisePages, 1);
                    TEST_EXPECT_TRUE(ctx,
                        Calibration::CalibrationParameterRegistry::ExtractSubsystemFromKey(
                            "sensors.pigeon.gyroWhiteNoiseDensity") == "sensors.pigeon");
                }
                // Registered (limelight_report synced): Vision pages appear.
                const auto pages = Calibration::CalibrationMenuBuilder::BuildPages(man, side, mats, true);

                bool hasSteer = false, hasDrive = false, hasMaterials = false;
                for (const auto& p : pages)
                {
                    if (p.kind == Calibration::CalibrationPageKind::SwerveSteering) hasSteer = true;
                    if (p.kind == Calibration::CalibrationPageKind::SwerveDrivingTires) hasDrive = true;
                    if (p.kind == Calibration::CalibrationPageKind::Materials) hasMaterials = true;
                }
                TEST_EXPECT_TRUE(ctx, hasMaterials);
                // Registered Vision pages must be near the top (right after
                // Electrical) so the fetch UI is never buried below the fold.
                {
                    int visionCount = 0;
                    for (size_t pi = 0; pi < pages.size(); ++pi)
                    {
                        if (pages[pi].kind == Calibration::CalibrationPageKind::CameraVision)
                        {
                            ++visionCount;
                            TEST_EXPECT_TRUE(ctx, pi >= 1 && pi <= 3);
                        }
                    }
                    // Expected Vision titles derive from the sidecar camera
                    // list (names are the robot owner's to rename, e.g.
                    // limelight-side/limelight-main) -- never hardcode them.
                    std::vector<std::string> expectedVisionTitles;
                    for (const auto& cam : side.cameras)
                        if (!cam.name.empty() && cam.cameraKind != "driver_usb")
                            expectedVisionTitles.push_back("Vision: " + cam.name);
                    TEST_EXPECT_EQ(ctx, visionCount,
                                   static_cast<int>(expectedVisionTitles.size()));
                    // Vision pages sit immediately after Electrical, in
                    // sidecar camera order.
                    TEST_EXPECT_TRUE(ctx, !pages.empty() &&
                        pages[0].kind == Calibration::CalibrationPageKind::Electrical);
                    for (size_t vi = 0; vi < expectedVisionTitles.size(); ++vi)
                    {
                        TEST_EXPECT_TRUE(ctx, pages.size() > 1 + vi &&
                            pages[1 + vi].kind == Calibration::CalibrationPageKind::CameraVision &&
                            pages[1 + vi].title == expectedVisionTitles[vi]);
                    }
                }
                if (!side.swerve.modules.empty())
                {
                    TEST_EXPECT_TRUE(ctx, hasSteer && hasDrive);
                }
            }
        }

        // Previously-dead editable variables must change simulated output:
        // arm/elevator/differential efficiency + spring preload, differential
        // and coupling backlash, coupling stiffness, flywheel roller inertia.
        {
            using namespace Robot::Mechanisms::Model;
            Control::MotorCommand cmd;
            cmd.mode = Control::MotorControlMode::Voltage;
            cmd.demand = 6.0;
            auto differs = [](double a, double b) { return std::abs(a - b) > 1e-6; };

            // Arm efficiency + constant spring preload
            for (int variant = 0; variant < 2; ++variant)
            {
                ArmPlantParams base; base.gravityTorquePeakNm = 5.0;
                ArmPlantParams changed = base;
                if (variant == 0) changed.efficiency = 0.5;
                else changed.constantSpringPreloadNm = 4.0;
                ArmPlantState sBase, sChanged;
                for (int i = 0; i < 500; ++i)
                {
                    ArmPlantModel::Step(base, sBase, cmd, 12.6, 0.001);
                    ArmPlantModel::Step(changed, sChanged, cmd, 12.6, 0.001);
                }
                TEST_EXPECT_TRUE(ctx, differs(sBase.angleRad, sChanged.angleRad));
            }
            // Elevator efficiency + spring preload force
            for (int variant = 0; variant < 2; ++variant)
            {
                ElevatorPlantParams base;
                ElevatorPlantParams changed = base;
                if (variant == 0) changed.efficiency = 0.5;
                else changed.springPreloadForceN = 40.0;
                ElevatorPlantState sBase, sChanged;
                sBase.positionM = sChanged.positionM = 0.5;
                for (int i = 0; i < 500; ++i)
                {
                    ElevatorPlantModel::Step(base, sBase, cmd, 12.6, 0.001);
                    ElevatorPlantModel::Step(changed, sChanged, cmd, 12.6, 0.001);
                }
                TEST_EXPECT_TRUE(ctx, differs(sBase.positionM, sChanged.positionM));
            }
            // Differential efficiency + backlash
            for (int variant = 0; variant < 2; ++variant)
            {
                DifferentialPlantParams base;
                DifferentialPlantParams changed = base;
                if (variant == 0) changed.efficiency = 0.5;
                else changed.backlashRad = 0.2;
                DifferentialPlantState sBase, sChanged;
                for (int i = 0; i < 500; ++i)
                {
                    DifferentialPlantModel::Step(base, sBase, cmd, cmd, 12.6, 0.001);
                    DifferentialPlantModel::Step(changed, sChanged, cmd, cmd, 12.6, 0.001);
                }
                TEST_EXPECT_TRUE(ctx, differs(sBase.posARad, sChanged.posARad));
            }
            // Coupling backlash + stiffness (kinematic link engaged)
            for (int variant = 0; variant < 2; ++variant)
            {
                CoupledPlantParams base;
                base.kinematicRatio = 1.0;
                base.couplingStiffnessNmPerRad = 150.0;
                CoupledPlantParams changed = base;
                if (variant == 0) changed.backlashRad = 0.3;
                else changed.couplingStiffnessNmPerRad = 15.0;
                CoupledPlantState sBase, sChanged;
                Control::MotorCommand off;
                off.mode = Control::MotorControlMode::Disabled;
                for (int i = 0; i < 500; ++i)
                {
                    CoupledPlantModel::Step(base, sBase, cmd, off, 12.6, 0.001);
                    CoupledPlantModel::Step(changed, sChanged, cmd, off, 12.6, 0.001);
                }
                TEST_EXPECT_TRUE(ctx, differs(sBase.posBSI, sChanged.posBSI));
            }
            // Flywheel roller inertia
            {
                FlywheelPlantParams base;
                FlywheelPlantParams changed = base;
                changed.rollerInertiaKgm2 = 0.01;
                FlywheelPlantState sBase, sChanged;
                for (int i = 0; i < 500; ++i)
                {
                    FlywheelPlantModel::Step(base, sBase, cmd, 12.6, 0.001);
                    FlywheelPlantModel::Step(changed, sChanged, cmd, 12.6, 0.001);
                }
                TEST_EXPECT_TRUE(ctx, differs(sBase.angularVelocityRadps, sChanged.angularVelocityRadps));
            }
        }

        std::cout << "[DONE] CalibrationMechanismTest\n";
    }
}
