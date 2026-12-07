#include "Robot/DeviceSlotMapTest.h"
#include "Robot/DeviceSlotMap.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Bridge/DeviceFrame.h"
#include "Actuation/DCMotorModel.h"
#include <cmath>
#include <iostream>
#include <limits>

namespace FRCBananaSim::Tests
{
    using namespace Robot;
    using namespace Robot::Schema;

    static SwerveModuleConfig Mod(const char* name, uint32_t steer, uint32_t drive, uint32_t cc)
    {
        SwerveModuleConfig m; m.name = name; m.steerCanId = steer; m.driveCanId = drive;
        m.cancoderId = cc; m.canBus = "canivore"; return m;
    }
    static MechanismConfig Mech(const char* name, const char* role, std::vector<uint32_t> cans)
    {
        MechanismConfig m; m.name = name; m.role = role;
        for (size_t i = 0; i < cans.size(); ++i)
        {
            ControllerConfig c; c.canId = cans[i]; c.canBus = "canivore";
            c.role = i == 0 ? "leader" : "follower"; m.controllers.push_back(c);
        }
        return m;
    }

    void RunDeviceSlotMapTest(TestContext& ctx)
    {
        std::cout << "[TEST] DeviceSlotMapTest: slot allocation, clamp, device frame\n";
        // Comp2-shaped layout
        RobotSidecar sc;
        sc.swerve.modules = {Mod("FL",0,1,22), Mod("FR",2,3,23), Mod("BL",4,5,21), Mod("BR",6,7,20)};
        sc.swerve.modules[1].driveMotorInverted = true;
        sc.swerve.modules[3].driveMotorInverted = true;
        sc.mechanisms.push_back(Mech("Turret","turret",{14}));
        auto hood = Mech("Hood","arm",{}); hood.actuatorType = "servo"; hood.servo.pwmChannel = 9;
        sc.mechanisms.push_back(hood);
        sc.mechanisms.push_back(Mech("IntakePivot","arm",{12,11}));
        sc.mechanisms.push_back(Mech("Flywheel","flywheel",{15}));
        SensorConfig imu; imu.name="Pigeon"; imu.type="imu_pigeon2"; imu.bus="canivore"; imu.canId=24;
        sc.sensors.push_back(imu);
        SensorConfig pivot; pivot.name="PivotEncoder"; pivot.type="rev_through_bore";
        pivot.bus="rio"; pivot.dioChannel=0;
        pivot.customStringParams["encoderMode"]="duty_cycle";
        sc.sensors.push_back(pivot);
        auto built = DeviceSlotMap::Build(sc);
        TEST_EXPECT_TRUE(ctx, built.ok());
        if (built.ok())
        {
            const auto& map = *built.map;
            TEST_EXPECT_EQ(ctx, map.Mechanism(0)->motorSlots[0], DeviceSlotMap::MechanismBaseSlot());
            TEST_EXPECT_EQ(ctx, map.Mechanism(1)->motorSlots[0], DeviceSlotMap::MechanismBaseSlot() + 1); // Hood consumes slot
            TEST_EXPECT_EQ(ctx, map.Mechanism(2)->motorSlots[0], DeviceSlotMap::MechanismBaseSlot() + 2);
            TEST_EXPECT_EQ(ctx, map.Mechanism(3)->motorSlots[0], DeviceSlotMap::MechanismBaseSlot() + 3);
            TEST_EXPECT_TRUE(ctx, map.Sensor(0)->route == SensorRoute::PrimaryImu);
            TEST_EXPECT_TRUE(ctx, map.Sensor(1)->route == SensorRoute::DutyCycleEncoder);
            TEST_EXPECT_EQ(ctx, map.Sensor(1)->slotOrChannel, 0u);
        }
        // Differential = exactly 2 slots, next mechanism not shifted
        RobotSidecar diff;
        diff.mechanisms.push_back(Mech("Wrist","differential",{30,31}));
        diff.mechanisms.push_back(Mech("After","flywheel",{32}));
        auto diffBuilt = DeviceSlotMap::Build(diff);
        TEST_EXPECT_TRUE(ctx, diffBuilt.ok());
        if (diffBuilt.ok())
        {
            TEST_EXPECT_EQ(ctx, diffBuilt.map->Mechanism(0)->motorSlots.size(), static_cast<size_t>(2));
            TEST_EXPECT_EQ(ctx, diffBuilt.map->Mechanism(1)->motorSlots[0], DeviceSlotMap::MechanismBaseSlot() + 2);
        }
        // Standalone CANcoder identity slot after modules; duplicate CAN error
        RobotSidecar dup = sc;
        SensorConfig cc; cc.name="Extra"; cc.type="cancoder"; cc.bus="canivore"; cc.canId=25;
        dup.sensors.push_back(cc);
        auto dupBuilt = DeviceSlotMap::Build(dup);
        TEST_EXPECT_TRUE(ctx, dupBuilt.ok());
        if (dupBuilt.ok())
            TEST_EXPECT_EQ(ctx, dupBuilt.map->Sensor(2)->slotOrChannel, 4u);
        dup.sensors.back().canId = 22;
        TEST_EXPECT_FALSE(ctx, DeviceSlotMap::Build(dup).ok());
        // Duty DIO 3 stays 3
        RobotSidecar duty; SensorConfig d = pivot; d.dioChannel = 3; duty.sensors.push_back(d);
        auto dutyBuilt = DeviceSlotMap::Build(duty);
        TEST_EXPECT_TRUE(ctx, dutyBuilt.ok());
        if (dutyBuilt.ok()) TEST_EXPECT_EQ(ctx, dutyBuilt.map->Sensor(0)->slotOrChannel, 3u);

        // No REV shim: Comp2-shaped contradictory metadata (duty_cycle plus
        // I2C bus/address and quadrature secondary channel) fails clearly.
        RobotSidecar comp2Rev; SensorConfig bad = pivot;
        bad.bus = "i2c_onboard"; bad.i2cAddress = 1; bad.secondaryDioChannel = 3;
        comp2Rev.sensors.push_back(bad);
        auto badBuilt = DeviceSlotMap::Build(comp2Rev);
        TEST_EXPECT_FALSE(ctx, badBuilt.ok());
        TEST_EXPECT_TRUE(ctx, badBuilt.errors.size() >= 2);
        // Missing encoderMode is not inferred from other fields.
        RobotSidecar noMode; SensorConfig nm = pivot; nm.customStringParams.clear();
        noMode.sensors.push_back(nm);
        TEST_EXPECT_FALSE(ctx, DeviceSlotMap::Build(noMode).ok());

        // Clamp helper: holds constant torque ceiling (zero electrical damping slope)
        // when stator-current-limited, preserves damping when unsaturated, and honors 0/inf limits.
        auto motor = Actuation::DCMotorModel::KrakenX60(5.27, 0.92);
        auto terms = motor.CalculateAffineTorqueTerms(12.0);
        auto clamped = motor.ApplyStatorCurrentLimit(terms, 10.0, 40.0);
        double net = clamped.stallTorqueCommanded - clamped.electricalDamping * 10.0;
        TEST_EXPECT_NEAR(ctx, net, motor.CalculateStatorTorqueLimit(40.0), 1e-9);
        TEST_EXPECT_NEAR(ctx, clamped.electricalDamping, 0.0, 1e-12);
        auto unsatTerms = motor.CalculateAffineTorqueTerms(1.0);
        auto unsat = motor.ApplyStatorCurrentLimit(unsatTerms, 0.0, 40.0);
        TEST_EXPECT_NEAR(ctx, unsat.electricalDamping, unsatTerms.electricalDamping, 1e-12);
        auto zero = motor.ApplyStatorCurrentLimit(terms, 10.0, 0.0);
        TEST_EXPECT_NEAR(ctx, zero.stallTorqueCommanded - zero.electricalDamping * 10.0, 0.0, 1e-12);
        auto inf = motor.ApplyStatorCurrentLimit(terms, 10.0, std::numeric_limits<double>::infinity());
        TEST_EXPECT_NEAR(ctx, inf.stallTorqueCommanded, terms.stallTorqueCommanded, 1e-12);
        TEST_EXPECT_NEAR(ctx, Actuation::DCMotorModel::ClampStatorCurrent(-99.0, 40.0), -40.0, 1e-12);

        // Device frame: signed current, swapped limits, offset after sign
        Control::SimOutputs out; out.motorCurrents[0] = 10.0;
        out.forwardLimitTriggered[0] = true;
        Bridge::MotorDeviceFrame inv{true};
        auto fb = inv.Feedback(out, 0);
        TEST_EXPECT_NEAR(ctx, fb.torqueCurrentA, -10.0, 1e-12);
        TEST_EXPECT_TRUE(ctx, fb.reverseLimit);
        TEST_EXPECT_FALSE(ctx, fb.forwardLimit);
        Bridge::CancoderDeviceFrame ccFrame{true, -0.43603515625};
        TEST_EXPECT_NEAR(ctx, ccFrame.PositionRot(0.0), 0.435791015625, 1e-12);
        // Large magnet offsets get the one-tick Phoenix sim compensation; small offsets are exact.
        Bridge::CancoderDeviceFrame ccTruncated{false, -0.43603500723838806};
        TEST_EXPECT_NEAR(ctx, ccTruncated.PositionRot(0.0), 0.435791015625, 1e-12);
        Bridge::CancoderDeviceFrame ccSmall{false, -0.054443359375};
        TEST_EXPECT_NEAR(ctx, ccSmall.PositionRot(0.0), 0.054443359375, 1e-12);

        // Per-module inversion only; swerve-level inversion fields are ignored.
        nlohmann::json j;
        j["swerve"]["driveMotorInverted"] = true;
        j["swerve"]["steerMotorInverted"] = true;
        j["swerve"]["modules"] = nlohmann::json::array({
            {{"name","FL"},{"driveCanId",1},{"steerCanId",0},{"cancoderId",22},
             {"driveMotorInverted",true},{"cancoderOffsetRot",-0.054443359375}}});
        RobotSchemaLoader loader;
        TEST_EXPECT_TRUE(ctx, loader.LoadSidecarFromJson(j));
        const auto& mod = loader.GetSidecar().swerve.modules[0];
        TEST_EXPECT_TRUE(ctx, mod.driveMotorInverted);
        TEST_EXPECT_FALSE(ctx, mod.steerMotorInverted);
        TEST_EXPECT_FALSE(ctx, mod.cancoderInverted);
        TEST_EXPECT_NEAR(ctx, mod.cancoderOffsetRot, -0.054443359375, 1e-12);
    }
}
