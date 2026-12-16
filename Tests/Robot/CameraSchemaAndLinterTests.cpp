/**
 * @file CameraSchemaAndLinterTests.cpp
 * @brief Schema serialization, fail-closed validation, and Configurator linter tests for Block 10 sidecar.cameras[].
 */

#include "Robot/CameraSchemaAndLinterTests.h"

#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotSidecarSerializer.h"
#include "Tools/Configurator/ConfiguratorState.h"

#include <nlohmann/json.hpp>

#include <string>

namespace FRCBananaSim::Tests
{
    using namespace Robot::Schema;
    using Tools::Configurator::ConfiguratorState;

    namespace
    {
        std::string MakeMinimalManifestJson()
        {
            return R"({
                "schemaVersion": "1.1.0",
                "robotName": "Block10CamTestBot",
                "links": [
                    {
                        "name": "base_link",
                        "isRoot": true,
                        "mass_kg": 35.0,
                        "centerOfMass_m": [0.0, 0.0, 0.15],
                        "inertiaTensor_kgm2": { "ixx": 1.0, "iyy": 1.0, "izz": 1.5 },
                        "colliders": []
                    },
                    {
                        "name": "turret_link",
                        "isRoot": false,
                        "mass_kg": 3.0,
                        "centerOfMass_m": [0.0, 0.0, 0.3],
                        "inertiaTensor_kgm2": { "ixx": 0.1, "iyy": 0.1, "izz": 0.1 },
                        "colliders": []
                    }
                ],
                "joints": [
                    {
                        "name": "turret_yaw",
                        "type": "revolute",
                        "parentLink": "base_link",
                        "childLink": "turret_link",
                        "origin_m": [0.0, 0.0, 0.2],
                        "axis": [0.0, 0.0, 1.0],
                        "limits": { "hasLimits": false }
                    }
                ]
            })";
        }
    } // namespace

    void RunCameraSchemaAndLinterTests(TestContext& ctx)
    {
        // 1. Round-trip Serialization & Validation for limelight_hw, systemcore_usb, and driver_usb
        {
            RobotSidecar sc;
            sc.schemaVersion = "1.1.0";
            sc.targetManifest = "manifest.json";

            RobotCameraConfig ll;
            ll.name = "front_ll";
            ll.cameraKind = "limelight_hw";
            ll.ntTableName = "limelight";
            ll.parentLink = "turret_link";
            ll.mountOffsetM = { 0.22, -0.05, 0.42 };
            ApplyCameraHardwarePreset(ll, "limelight_3g");
            VisionPipelineConfig p0;
            p0.index = 0; p0.name = "Tags"; p0.type = "apriltag"; p0.jsonDumpEnabled = true;
            VisionPipelineConfig p1;
            p1.index = 1; p1.name = "Fuel"; p1.type = "detector"; p1.targetClasses = { "fuel" };
            ll.pipelines = { p0, p1 };
            sc.cameras.push_back(ll);

            RobotCameraConfig sc0;
            sc0.name = "syscore0";
            sc0.cameraKind = "systemcore_usb";
            sc0.systemcoreUsbPort = 0;
            sc0.ntTableName = "limelightsc0";
            sc0.parentLink = "base_link";
            ApplyCameraHardwarePreset(sc0, "arducam_ov9281");
            sc0.pipelines = { p0 };
            sc.cameras.push_back(sc0);

            RobotCameraConfig drv;
            drv.name = "driver_usb_0";
            drv.cameraKind = "driver_usb";
            drv.ntTableName = "";
            drv.parentLink = "base_link";
            ApplyCameraHardwarePreset(drv, "generic_usb_webcam");
            sc.cameras.push_back(drv);

            const std::string sidecarText = RobotSidecarSerializer::SerializeToString(sc, 2);

            RobotSchemaLoader loader;
            TEST_EXPECT_TRUE(ctx, loader.LoadRobotFromStrings(MakeMinimalManifestJson(), sidecarText));
            TEST_EXPECT_EQ(ctx, loader.GetErrors().size(), size_t(0));
            TEST_EXPECT_EQ(ctx, loader.GetSidecar().cameras.size(), size_t(3));

            const auto* parsedLl = loader.GetSidecar().FindCamera("front_ll");
            TEST_EXPECT_TRUE(ctx, parsedLl != nullptr);
            if (parsedLl)
            {
                TEST_EXPECT_EQ(ctx, parsedLl->intrinsics.widthPx, uint32_t(1280));
                TEST_EXPECT_EQ(ctx, parsedLl->intrinsics.heightPx, uint32_t(800));
                TEST_EXPECT_EQ(ctx, parsedLl->pipelines.size(), size_t(2));
                TEST_EXPECT_TRUE(ctx, parsedLl->pipelines[0].jsonDumpEnabled);
            }

            const auto* parsedDrv = loader.GetSidecar().FindCamera("driver_usb_0");
            TEST_EXPECT_TRUE(ctx, parsedDrv != nullptr);
            if (parsedDrv)
            {
                TEST_EXPECT_EQ(ctx, parsedDrv->optics.shutterMode, std::string("rolling"));
                TEST_EXPECT_NEAR(ctx, parsedDrv->targetFps, 30.0, 1e-6);
            }
        }

        // 2. Fail-Closed Errors on Invalid Configs
        {
            const std::string badSidecar = R"({
                "schemaVersion": "1.1.0",
                "targetManifest": "manifest.json",
                "cameras": [
                    {
                        "name": "camA",
                        "cameraKind": "systemcore_usb",
                        "systemcoreUsbPort": 1,
                        "ntTableName": "limelightsc1",
                        "parentLink": "missing_link",
                        "intrinsics": { "widthPx": 1280, "heightPx": 800, "horizontalFovDeg": 80.0, "verticalFovDeg": 56.0 }
                    },
                    {
                        "name": "camA",
                        "cameraKind": "systemcore_usb",
                        "systemcoreUsbPort": 1,
                        "ntTableName": "limelightsc1",
                        "parentLink": "base_link",
                        "intrinsics": { "widthPx": 1280, "heightPx": 800, "horizontalFovDeg": 80.0, "verticalFovDeg": 56.0 }
                    },
                    {
                        "name": "camOutOfRange",
                        "cameraKind": "systemcore_usb",
                        "systemcoreUsbPort": 5,
                        "ntTableName": "limelightsc5",
                        "parentLink": "base_link",
                        "intrinsics": { "widthPx": 1280, "heightPx": 800, "horizontalFovDeg": 80.0, "verticalFovDeg": 56.0 }
                    }
                ]
            })";

            RobotSchemaLoader loader;
            TEST_EXPECT_FALSE(ctx, loader.LoadRobotFromStrings(MakeMinimalManifestJson(), badSidecar));
            TEST_EXPECT_TRUE(ctx, loader.HasErrors());
            bool sawDupName = false, sawDupNt = false, sawDupPort = false, sawMissingLink = false, sawPortRange = false;
            for (const auto& err : loader.GetErrors())
            {
                if (err.find("duplicate camera name") != std::string::npos) sawDupName = true;
                if (err.find("duplicate ntTableName") != std::string::npos) sawDupNt = true;
                if (err.find("duplicate systemcoreUsbPort") != std::string::npos) sawDupPort = true;
                if (err.find("missing manifest link") != std::string::npos) sawMissingLink = true;
                if (err.find("systemcoreUsbPort must be in [0, 3]") != std::string::npos) sawPortRange = true;
            }
            TEST_EXPECT_TRUE(ctx, sawDupName);
            TEST_EXPECT_TRUE(ctx, sawDupNt);
            TEST_EXPECT_TRUE(ctx, sawDupPort);
            TEST_EXPECT_TRUE(ctx, sawMissingLink);
            TEST_EXPECT_TRUE(ctx, sawPortRange);
        }

        // 3. Configurator Linter SystemCore CM5 CPU & Rolling-Shutter Warnings
        {
            ConfiguratorState st;
            st.isCadLoaded = true;
            st.isSidecarLoaded = true;
            st.sidecar.schemaVersion = "1.1.0";
            st.sidecar.targetManifest = "manifest.json";

            RobotCameraConfig c0;
            c0.name = "sc0"; c0.cameraKind = "systemcore_usb"; c0.systemcoreUsbPort = 0; c0.ntTableName = "limelightsc0";
            ApplyCameraHardwarePreset(c0, "arducam_ov9281");
            RobotCameraConfig c1;
            c1.name = "sc1"; c1.cameraKind = "systemcore_usb"; c1.systemcoreUsbPort = 1; c1.ntTableName = "limelightsc1";
            ApplyCameraHardwarePreset(c1, "generic_usb_webcam");
            c1.intrinsics.fx = 0.0; c1.intrinsics.k1 = 0.0; c1.intrinsics.k2 = 0.0; c1.intrinsics.k3 = 0.0;
            VisionPipelineConfig tagPipe;
            tagPipe.index = 0; tagPipe.type = "apriltag";
            c1.pipelines.push_back(tagPipe);

            st.sidecar.cameras = { c0, c1 };
            st.RunLinter();

            bool sawSysWarn = false, sawMultiCpuWarn = false, sawRollingTagWarn = false;
            for (const auto& w : st.linterWarnings)
            {
                if (w.find("SystemCore CM5 CPU") != std::string::npos) sawSysWarn = true;
                if (w.find("simultaneous systemcore_usb") != std::string::npos) sawMultiCpuWarn = true;
                if (w.find("Rolling-shutter camera running an 'apriltag' pipeline") != std::string::npos) sawRollingTagWarn = true;
            }
            TEST_EXPECT_TRUE(ctx, sawSysWarn);
            TEST_EXPECT_TRUE(ctx, sawMultiCpuWarn);
            TEST_EXPECT_TRUE(ctx, sawRollingTagWarn);
        }
    }
}
