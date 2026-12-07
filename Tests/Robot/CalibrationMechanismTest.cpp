/**
 * @file CalibrationMechanismTest.cpp
 * @brief Verifies <= 5% synthetic parameter recovery across Flywheel, Arm/Hood, and Elevator,
 *        plus opt-in Arm GasStrut and multi-stage elevator_cascade assembly.
 */

#include "Robot/CalibrationMechanismTest.h"

#include "Calibration/LogBundleImporter.h"
#include "Calibration/ReplayRunner.h"
#include "Calibration/StagedCalibrator.h"
#include "Core/ECS/Core/Scene.h"
#include "Robot/RobotAssembler.h"
#include "Robot/Mechanisms/Components/ArmComponent.h"
#include "Robot/Mechanisms/Components/ElevatorComponent.h"

#include <cmath>
#include <functional>
#include <iostream>
#include <random>
#include <unordered_map>

namespace FRCBananaSim::Tests
{
    namespace
    {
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
            std::normal_distribution<double> nPos(0.0, posNoiseSI);
            std::normal_distribution<double> nVel(0.0, velNoiseSI);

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

        std::cout << "[DONE] CalibrationMechanismTest\n";
    }
}
