/**
 * @file RobotSidecar.cpp
 * @brief Implementation of RobotSidecar lookup helper methods.
 */

#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/RobotManifest.h"

#include <glm/geometric.hpp>
#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace FRCBananaSim::Robot::Schema
{
    const MechanismConfig* RobotSidecar::FindMechanism(const std::string& mechanismName) const
    {
        for (const auto& mech : mechanisms)
        {
            if (mech.name == mechanismName)
            {
                return &mech;
            }
        }
        return nullptr;
    }

    MechanismConfig* RobotSidecar::FindMechanism(const std::string& mechanismName)
    {
        for (auto& mech : mechanisms)
        {
            if (mech.name == mechanismName)
            {
                return &mech;
            }
        }
        return nullptr;
    }

    const SensorConfig* RobotSidecar::FindSensor(const std::string& sensorName) const
    {
        for (const auto& sensor : sensors)
        {
            if (sensor.name == sensorName)
            {
                return &sensor;
            }
        }
        return nullptr;
    }

    SensorConfig* RobotSidecar::FindSensor(const std::string& sensorName)
    {
        for (auto& sensor : sensors)
        {
            if (sensor.name == sensorName)
            {
                return &sensor;
            }
        }
        return nullptr;
    }

    const CouplingConfig* RobotSidecar::FindCoupling(const std::string& couplingName) const
    {
        for (const auto& coupling : couplings)
        {
            if (coupling.name == couplingName)
            {
                return &coupling;
            }
        }
        return nullptr;
    }

    CouplingConfig* RobotSidecar::FindCoupling(const std::string& couplingName)
    {
        for (auto& coupling : couplings)
        {
            if (coupling.name == couplingName)
            {
                return &coupling;
            }
        }
        return nullptr;
    }

    const NetConfig* RobotSidecar::FindNet(const std::string& netName) const
    {
        for (const auto& net : nets)
        {
            if (net.name == netName)
            {
                return &net;
            }
        }
        return nullptr;
    }

    NetConfig* RobotSidecar::FindNet(const std::string& netName)
    {
        for (auto& net : nets)
        {
            if (net.name == netName)
            {
                return &net;
            }
        }
        return nullptr;
    }

    bool ValidateNetConfig(const NetConfig& net, const RobotManifest& manifest,
                           std::vector<std::string>& errors)
    {
        bool ok = true;
        const std::string label = net.name.empty() ? std::string("<unnamed>") : net.name;
        auto fail = [&](const std::string& message) {
            errors.push_back("Net '" + label + "': " + message);
            ok = false;
        };

        if (net.name.empty())
            fail("name must not be empty.");
        if (net.stations.size() < 2)
            fail("needs at least 2 stations (has " +
                 std::to_string(net.stations.size()) + "); a net is a strip "
                 "between ordered anchor cross-edges.");
        if (net.segmentsPerSpan < 1 || net.segmentsPerSpan > 32)
            fail("segmentsPerSpan must be between 1 and 32 (is " +
                 std::to_string(net.segmentsPerSpan) + ").");
        if (!(net.thicknessM > 0.0))
            fail("thickness_m must be positive.");
        if (net.sagM < 0.0)
            fail("sag_m must not be negative.");
        if (net.material.empty())
            fail("material must not be empty.");

        for (size_t i = 0; i < net.stations.size(); ++i)
        {
            const auto& station = net.stations[i];
            const std::string stationLabel = station.name.empty()
                ? ("station " + std::to_string(i))
                : ("station '" + station.name + "'");
            const NetAnchorConfig* anchors[2] = { &station.left, &station.right };
            const char* sides[2] = { "left", "right" };
            for (int side = 0; side < 2; ++side)
            {
                if (anchors[side]->link.empty())
                    fail(stationLabel + " " + sides[side] + " anchor has no link.");
                else if (!manifest.FindLink(anchors[side]->link))
                    fail(stationLabel + " " + sides[side] +
                         " anchor references missing link: '" + anchors[side]->link + "'.");
            }
            // Same link on both ends: the cross-edge width is known here, so
            // a zero-width station is a setup mistake, not a runtime state.
            if (!station.left.link.empty() && station.left.link == station.right.link &&
                glm::length(station.right.pointM - station.left.pointM) < 1e-4)
            {
                fail(stationLabel + " left and right anchors coincide; "
                     "the cross-edge needs width.");
            }
        }
        return ok;
    }

    const JointLimitOverride* RobotSidecar::FindJointOverride(const std::string& jointName) const
    {
        auto it = jointOverrides.find(jointName);
        return (it != jointOverrides.end()) ? &it->second : nullptr;
    }

    JointLimitOverride* RobotSidecar::FindJointOverride(const std::string& jointName)
    {
        auto it = jointOverrides.find(jointName);
        return (it != jointOverrides.end()) ? &it->second : nullptr;
    }

    JointLimitOverride RobotSidecar::GetEffectiveLimits(const std::string& jointName, const RobotManifest& manifest) const
    {
        JointLimitOverride eff;
        eff.hasLimitOverride = false;

        const auto* j = manifest.FindJoint(jointName);
        if (j)
        {
            eff.hasLimits = j->limits.hasLimits;
            eff.lower = j->limits.lower;
            eff.upper = j->limits.upper;
            eff.unit = j->limits.unit;
        }
        else
        {
            eff.hasLimits = false;
        }

        auto it = jointOverrides.find(jointName);
        if (it != jointOverrides.end())
        {
            const auto& ov = it->second;
            if (ov.hasLimitOverride)
            {
                eff.hasLimitOverride = true;
                eff.hasLimits = ov.hasLimits;
                eff.lower = ov.lower;
                eff.upper = ov.upper;
                eff.unit = ov.unit;
            }
            if (!ov.parentLink.empty())
            {
                eff.parentLink = ov.parentLink;
            }
            if (ov.hasOriginOverride)
            {
                eff.hasOriginOverride = true;
                eff.originM = ov.originM;
            }
        }

        return eff;
    }

    std::string RobotSidecar::GetEffectiveJointParent(const std::string& jointName, const RobotManifest& manifest) const
    {
        auto it = jointOverrides.find(jointName);
        if (it != jointOverrides.end() && !it->second.parentLink.empty())
        {
            return it->second.parentLink;
        }
        const auto* j = manifest.FindJoint(jointName);
        return j ? j->parentLink : std::string{};
    }

    glm::dvec3 RobotSidecar::GetEffectiveJointOrigin(const std::string& jointName, const RobotManifest& manifest) const
    {
        auto it = jointOverrides.find(jointName);
        if (it != jointOverrides.end() && it->second.hasOriginOverride)
        {
            return it->second.originM;
        }
        const auto* j = manifest.FindJoint(jointName);
        return j ? j->originM : glm::dvec3(0.0);
    }

    const LinkManifestOverride* ManifestOverrides::FindLinkOverride(const std::string& linkName) const
    {
        for (const auto& lo : links)
        {
            if (lo.name == linkName)
            {
                return &lo;
            }
        }
        return nullptr;
    }

    LinkManifestOverride* ManifestOverrides::FindLinkOverride(const std::string& linkName)
    {
        for (auto& lo : links)
        {
            if (lo.name == linkName)
            {
                return &lo;
            }
        }
        return nullptr;
    }

    bool ManifestOverrides::IsColliderRemoved(const std::string& linkName, const std::string& colliderName) const
    {
        const auto* lo = FindLinkOverride(linkName);
        if (!lo) return false;
        for (const auto& rc : lo->removedColliders)
        {
            if (rc == colliderName) return true;
        }
        return false;
    }

    const ColliderDefinition* ManifestOverrides::FindModifiedCollider(const std::string& linkName, const std::string& colliderName) const
    {
        const auto* lo = FindLinkOverride(linkName);
        if (!lo) return nullptr;
        for (const auto& mc : lo->modifiedColliders)
        {
            if (mc.name == colliderName) return &mc;
        }
        return nullptr;
    }

    ColliderDefinition* ManifestOverrides::FindModifiedCollider(const std::string& linkName, const std::string& colliderName)
    {
        auto* lo = FindLinkOverride(linkName);
        if (!lo) return nullptr;
        for (auto& mc : lo->modifiedColliders)
        {
            if (mc.name == colliderName) return &mc;
        }
        return nullptr;
    }

    void ManifestOverrides::RemoveCADCollider(const std::string& linkName, const std::string& colliderName)
    {
        auto* lo = FindLinkOverride(linkName);
        if (!lo)
        {
            LinkManifestOverride newLo;
            newLo.name = linkName;
            newLo.removedColliders.push_back(colliderName);
            links.push_back(newLo);
            return;
        }

        // Erase from modified if it was modified
        for (auto it = lo->modifiedColliders.begin(); it != lo->modifiedColliders.end(); ++it)
        {
            if (it->name == colliderName)
            {
                lo->modifiedColliders.erase(it);
                break;
            }
        }

        // Add to removedColliders if not already present
        bool found = false;
        for (const auto& rc : lo->removedColliders)
        {
            if (rc == colliderName) { found = true; break; }
        }
        if (!found)
        {
            lo->removedColliders.push_back(colliderName);
        }
    }

    void ManifestOverrides::RestoreCADCollider(const std::string& linkName, const std::string& colliderName)
    {
        auto* lo = FindLinkOverride(linkName);
        if (!lo) return;

        for (auto it = lo->removedColliders.begin(); it != lo->removedColliders.end(); ++it)
        {
            if (*it == colliderName)
            {
                lo->removedColliders.erase(it);
                break;
            }
        }

        // Also check if any modified entry exists to clean up
        for (auto it = lo->modifiedColliders.begin(); it != lo->modifiedColliders.end(); ++it)
        {
            if (it->name == colliderName)
            {
                lo->modifiedColliders.erase(it);
                break;
            }
        }

        if (lo->removedColliders.empty() && lo->modifiedColliders.empty())
        {
            for (auto it = links.begin(); it != links.end(); ++it)
            {
                if (it->name == linkName)
                {
                    links.erase(it);
                    break;
                }
            }
        }
    }

    void ManifestOverrides::ModifyCADCollider(const std::string& linkName, const ColliderDefinition& col)
    {
        auto* lo = FindLinkOverride(linkName);
        if (!lo)
        {
            LinkManifestOverride newLo;
            newLo.name = linkName;
            newLo.modifiedColliders.push_back(col);
            links.push_back(newLo);
            return;
        }

        // Remove from removedColliders if present
        for (auto it = lo->removedColliders.begin(); it != lo->removedColliders.end(); ++it)
        {
            if (*it == col.name)
            {
                lo->removedColliders.erase(it);
                break;
            }
        }

        // Replace or add in modifiedColliders
        bool found = false;
        for (auto& mc : lo->modifiedColliders)
        {
            if (mc.name == col.name)
            {
                mc = col;
                found = true;
                break;
            }
        }
        if (!found)
        {
            lo->modifiedColliders.push_back(col);
        }
    }

    void ManifestOverrides::RevertCADCollider(const std::string& linkName, const std::string& colliderName)
    {
        RestoreCADCollider(linkName, colliderName);
    }

    void ManifestOverrides::RevertLinkCADColliders(const std::string& linkName)
    {
        for (auto it = links.begin(); it != links.end(); ++it)
        {
            if (it->name == linkName)
            {
                links.erase(it);
                break;
            }
        }
    }

    bool ManifestOverrides::IsLinkModified(const std::string& linkName) const
    {
        const auto* lo = FindLinkOverride(linkName);
        if (!lo) return false;
        return !lo->removedColliders.empty() || !lo->modifiedColliders.empty();
    }

    DeclaredRollerResolution ResolveDeclaredRollers(const RobotSidecar& sidecar)
    {
        // Same threshold assembler validation applies to explicit rollers.
        constexpr double kMinDeclaredM = 0.001;

        DeclaredRollerResolution result;
        result.rollers = sidecar.rollers;

        std::unordered_set<std::string> rollerNames;
        std::unordered_set<std::string> mechsWithRollers;
        for (const auto& r : sidecar.rollers)
        {
            rollerNames.insert(r.name);
            mechsWithRollers.insert(r.mechanism);
        }

        for (const auto& mech : sidecar.mechanisms)
        {
            const bool hasRadius = mech.rollerRadiusM > kMinDeclaredM;
            const bool hasLength = mech.rollerLengthM > kMinDeclaredM;
            if (!hasRadius && !hasLength)
                continue; // no roller geometry declared on this mechanism

            if (mech.role != "flywheel" && mech.role != "intake")
            {
                result.warnings.push_back("Mechanism '" + mech.name + "' (" + mech.role +
                    ") declares rollerRadius_m/rollerLength_m but only flywheel/intake "
                    "mechanisms drive rollers; declared roller geometry ignored.");
                continue;
            }
            // Detailed top-level rollers are canonical for this mechanism;
            // the shorthand fields generate nothing alongside them.
            if (mechsWithRollers.find(mech.name) != mechsWithRollers.end())
                continue;
            if (mech.name.empty() || !hasRadius || !hasLength)
            {
                result.warnings.push_back("Mechanism '" + mech.name + "' (" + mech.role +
                    ") declares partial roller geometry (rollerRadius_m and "
                    "rollerLength_m must both be > 0); no roller generated. "
                    "Declare both, or add an explicit sidecar.rollers entry.");
                continue;
            }
            if (glm::length(mech.spinAxis) < 1e-6)
            {
                result.warnings.push_back("Mechanism '" + mech.name + "' (" + mech.role +
                    ") declares roller geometry with a zero spinAxis; no roller generated.");
                continue;
            }

            RollerConfig generated;
            generated.name = mech.name + "_DeclaredRoller";
            if (rollerNames.find(generated.name) != rollerNames.end())
            {
                result.warnings.push_back("Declared roller name '" + generated.name +
                    "' collides with an existing sidecar.rollers entry; no roller "
                    "generated for mechanism '" + mech.name + "'.");
                continue;
            }
            generated.mechanism = mech.name;
            generated.link = mech.parentLink;
            generated.targetJoint = mech.targetJoint;
            generated.axisLocal = mech.spinAxis;
            generated.mountOffsetM = mech.mountOffsetM;
            // Without a targetJoint the assembler places a roller at
            // centerLocalM in its link frame; the declared mountOffset_m
            // is that center (same convention as the flywheel visual).
            generated.centerLocalM = mech.mountOffsetM;
            generated.radiusM = mech.rollerRadiusM;
            generated.lengthM = mech.rollerLengthM;
            generated.maxDiameterExpansionM = mech.maxDiameterExpansionM;
            generated.expansionRefRpm = mech.expansionRefRpm;
            // Not mechanism fields: configurator creation policy (see header).
            generated.surface = (mech.role == "flywheel") ? "neoprene_black" : "silicone_green";
            generated.rigid = (mech.role == "flywheel");
            generated.complianceK = generated.rigid ? 0.0 : 25000.0;
            generated.speedRatio = 1.0;
            generated.inverted = false;

            rollerNames.insert(generated.name);
            mechsWithRollers.insert(mech.name);
            result.generatedNames.push_back(generated.name);
            result.rollers.push_back(generated);
        }
        return result;
    }

    const RobotCameraConfig* RobotSidecar::FindCamera(const std::string& cameraName) const
    {
        for (const auto& cam : cameras)
        {
            if (cam.name == cameraName) return &cam;
        }
        return nullptr;
    }

    RobotCameraConfig* RobotSidecar::FindCamera(const std::string& cameraName)
    {
        for (auto& cam : cameras)
        {
            if (cam.name == cameraName) return &cam;
        }
        return nullptr;
    }

    void ApplyCameraHardwarePreset(RobotCameraConfig& cam, const std::string& preset)
    {
        cam.hardwarePreset = preset;
        if (preset == "custom") return;

        auto fillFocalFromFov = [](CameraIntrinsicsConfig& ci)
        {
            constexpr double kPi = 3.14159265358979323846;
            const double hfovRad = ci.horizontalFovDeg * (kPi / 180.0);
            const double vfovRad = ci.verticalFovDeg * (kPi / 180.0);
            ci.fx = (ci.widthPx * 0.5) / std::tan(std::max(0.05, hfovRad) * 0.5);
            ci.fy = (ci.heightPx * 0.5) / std::tan(std::max(0.05, vfovRad) * 0.5);
            ci.cx = ci.widthPx * 0.5;
            ci.cy = ci.heightPx * 0.5;
        };

        if (preset == "limelight_2_plus")
        {
            cam.intrinsics.widthPx = 640;
            cam.intrinsics.heightPx = 480;
            cam.intrinsics.horizontalFovDeg = 59.6;
            cam.intrinsics.verticalFovDeg = 45.7;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "rolling";
            cam.optics.rollingShutterReadoutS = 0.012;
            cam.targetFps = 90.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "limelight_3")
        {
            cam.intrinsics.widthPx = 1280;
            cam.intrinsics.heightPx = 960;
            cam.intrinsics.horizontalFovDeg = 62.5;
            cam.intrinsics.verticalFovDeg = 48.9;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "rolling";
            cam.optics.rollingShutterReadoutS = 0.012;
            cam.targetFps = 90.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "limelight_3a")
        {
            cam.intrinsics.widthPx = 1280;
            cam.intrinsics.heightPx = 800;
            cam.intrinsics.horizontalFovDeg = 54.5;
            cam.intrinsics.verticalFovDeg = 42.0;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "global";
            cam.optics.rollingShutterReadoutS = 0.0;
            cam.targetFps = 90.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "limelight_3g")
        {
            cam.intrinsics.widthPx = 1280;
            cam.intrinsics.heightPx = 800;
            cam.intrinsics.horizontalFovDeg = 82.0;
            cam.intrinsics.verticalFovDeg = 56.2;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "global";
            cam.optics.rollingShutterReadoutS = 0.0;
            cam.targetFps = 90.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "limelight_4")
        {
            cam.intrinsics.widthPx = 1280;
            cam.intrinsics.heightPx = 800;
            cam.intrinsics.horizontalFovDeg = 82.0;
            cam.intrinsics.verticalFovDeg = 56.2;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "global";
            cam.optics.rollingShutterReadoutS = 0.0;
            cam.targetFps = 120.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "arducam_ov9281" || preset == "innomaker_ov9281")
        {
            cam.intrinsics.widthPx = 1280;
            cam.intrinsics.heightPx = 800;
            cam.intrinsics.horizontalFovDeg = 70.0;
            cam.intrinsics.verticalFovDeg = 46.0;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "global";
            cam.optics.rollingShutterReadoutS = 0.0;
            cam.targetFps = 120.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "arducam_ov9782")
        {
            cam.intrinsics.widthPx = 1280;
            cam.intrinsics.heightPx = 800;
            cam.intrinsics.horizontalFovDeg = 75.0;
            cam.intrinsics.verticalFovDeg = 50.0;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "global";
            cam.optics.rollingShutterReadoutS = 0.0;
            cam.targetFps = 100.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "arducam_ov2311")
        {
            cam.intrinsics.widthPx = 1600;
            cam.intrinsics.heightPx = 1300;
            cam.intrinsics.horizontalFovDeg = 75.0;
            cam.intrinsics.verticalFovDeg = 62.0;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "global";
            cam.optics.rollingShutterReadoutS = 0.0;
            cam.targetFps = 60.0;
            fillFocalFromFov(cam.intrinsics);
        }
        else if (preset == "generic_usb_webcam")
        {
            cam.intrinsics.widthPx = 640;
            cam.intrinsics.heightPx = 480;
            cam.intrinsics.horizontalFovDeg = 60.0;
            cam.intrinsics.verticalFovDeg = 46.0;
            cam.intrinsics.k1 = 0.0; cam.intrinsics.k2 = 0.0; cam.intrinsics.k3 = 0.0;
            cam.intrinsics.p1 = 0.0; cam.intrinsics.p2 = 0.0;
            cam.optics.shutterMode = "rolling";
            cam.optics.rollingShutterReadoutS = 0.016;
            cam.targetFps = 30.0;
            fillFocalFromFov(cam.intrinsics);
        }

        ApplyCameraLatencyPreset(cam.optics, "hardware_typical", preset);
    }

    void ApplyCameraLatencyPreset(CameraOpticsConfig& optics, const std::string& latencyPreset, const std::string& hardwarePreset)
    {
        optics.latencyPreset = latencyPreset;
        if (latencyPreset == "custom") return;
        if (latencyPreset == "ideal_zero")
        {
            optics.extraPipelineDelayMs = 0.0;
            optics.latencyJitterMs = 0.0;
            optics.frameDropPct = 0.0;
            return;
        }
        if (latencyPreset == "systemcore_loaded")
        {
            optics.extraPipelineDelayMs = 26.0;
            optics.latencyJitterMs = 5.0;
            optics.frameDropPct = 1.5;
            return;
        }

        // "hardware_typical" baseline per camera hardware preset
        if (hardwarePreset == "limelight_4")
        {
            optics.extraPipelineDelayMs = 10.0;
            optics.latencyJitterMs = 1.5;
            optics.frameDropPct = 0.0;
        }
        else if (hardwarePreset == "limelight_3g" || hardwarePreset == "limelight_3a")
        {
            optics.extraPipelineDelayMs = 15.0;
            optics.latencyJitterMs = 2.5;
            optics.frameDropPct = 0.0;
        }
        else if (hardwarePreset == "limelight_3" || hardwarePreset == "limelight_2_plus")
        {
            optics.extraPipelineDelayMs = 18.0;
            optics.latencyJitterMs = 3.0;
            optics.frameDropPct = 0.0;
        }
        else
        {
            optics.extraPipelineDelayMs = 22.0;
            optics.latencyJitterMs = 4.0;
            optics.frameDropPct = 0.0;
        }
    }

    double EstimatePipelineFpsCap(const RobotCameraConfig& cam, const VisionPipelineConfig* pipe)
    {
        const double sensorFps = std::max(1.0, cam.targetFps);
        if (cam.cameraKind == "driver_usb") return sensorFps;

        const std::string& hp = cam.hardwarePreset;
        // Baseline AprilTag decimate=1 throughput at native preset resolution
        double baseAtFps = 30.0;
        double refPixels = 1280.0 * 800.0;
        if (hp == "limelight_2_plus") { baseAtFps = 40.0; refPixels = 640.0 * 480.0; }
        else if (hp == "limelight_3") { baseAtFps = 23.0; refPixels = 1280.0 * 960.0; }
        else if (hp == "limelight_3a") { baseAtFps = 28.0; refPixels = 1280.0 * 800.0; }
        else if (hp == "limelight_3g") { baseAtFps = 34.0; refPixels = 1280.0 * 800.0; }
        else if (hp == "limelight_4") { baseAtFps = 45.0; refPixels = 1280.0 * 800.0; }
        else if (hp == "arducam_ov9281" || hp == "innomaker_ov9281") { baseAtFps = 36.0; refPixels = 1280.0 * 800.0; }
        else if (hp == "arducam_ov9782") { baseAtFps = 34.0; refPixels = 1280.0 * 800.0; }
        else if (hp == "arducam_ov2311") { baseAtFps = 24.0; refPixels = 1600.0 * 1300.0; }
        else if (hp == "generic_usb_webcam") { baseAtFps = 25.0; refPixels = 640.0 * 480.0; }

        const double actualPixels = std::max(1.0, static_cast<double>(cam.intrinsics.widthPx) * static_cast<double>(cam.intrinsics.heightPx));
        const double resScale = std::clamp(refPixels / actualPixels, 0.35, 3.0);

        const std::string pType = pipe ? pipe->type : "apriltag";
        double pipeScale = 1.0;
        if (pType == "apriltag")
        {
            const double dec = (pipe && pipe->decimate >= 1.0) ? pipe->decimate : 1.0;
            pipeScale = 1.0 + 0.9 * (std::clamp(dec, 1.0, 4.0) - 1.0);
        }
        else if (pType == "color")
        {
            pipeScale = 2.6;
        }
        else if (pType == "detector" || pType == "classifier")
        {
            pipeScale = 0.85;
        }

        const double pipelineFps = std::clamp(baseAtFps * resScale * pipeScale, 4.0, 240.0);
        return std::min(sensorFps, pipelineFps);
    }

    bool ValidateCameraConfigs(
        const std::vector<RobotCameraConfig>& cameras,
        const RobotManifest& manifest,
        std::vector<std::string>& errors)
    {
        bool ok = true;
        std::unordered_set<std::string> seenNames;
        std::unordered_set<std::string> seenNtTables;
        std::unordered_set<int> seenUsbPorts;

        auto finiteD = [](double v) { return std::isfinite(v); };

        for (size_t i = 0; i < cameras.size(); ++i)
        {
            const auto& cam = cameras[i];
            const std::string label = cam.name.empty() ? ("cameras[" + std::to_string(i) + "]") : ("Camera '" + cam.name + "'");
            auto fail = [&](const std::string& msg)
            {
                errors.push_back(label + ": " + msg);
                ok = false;
            };

            if (cam.name.empty())
            {
                fail("name must not be empty.");
            }
            else if (!seenNames.insert(cam.name).second)
            {
                fail("duplicate camera name '" + cam.name + "'.");
            }

            const bool validKind = (cam.cameraKind == "limelight_hw"
                || cam.cameraKind == "systemcore_usb"
                || cam.cameraKind == "driver_usb");
            if (!validKind)
            {
                fail("invalid cameraKind '" + cam.cameraKind + "' (expected limelight_hw, systemcore_usb, or driver_usb).");
            }

            const bool visionEnabled = cam.enabled && cam.cameraKind != "driver_usb";
            if (visionEnabled)
            {
                if (cam.ntTableName.empty())
                {
                    fail("ntTableName must not be empty for vision-enabled cameras.");
                }
                else if (!seenNtTables.insert(cam.ntTableName).second)
                {
                    fail("duplicate ntTableName '" + cam.ntTableName + "' across vision-enabled cameras.");
                }
            }

            if (cam.cameraKind == "systemcore_usb")
            {
                if (cam.systemcoreUsbPort < 0 || cam.systemcoreUsbPort > 3)
                {
                    fail("systemcoreUsbPort must be in [0, 3] for systemcore_usb cameras.");
                }
                else if (!seenUsbPorts.insert(cam.systemcoreUsbPort).second)
                {
                    fail("duplicate systemcoreUsbPort " + std::to_string(cam.systemcoreUsbPort) + ".");
                }
            }

            if (!cam.parentLink.empty() && !manifest.links.empty() && !manifest.FindLink(cam.parentLink))
            {
                fail("parentLink references missing manifest link '" + cam.parentLink + "'.");
            }

            if (cam.intrinsics.widthPx == 0 || cam.intrinsics.heightPx == 0)
            {
                fail("resolution widthPx and heightPx must be positive.");
            }
            if (!finiteD(cam.intrinsics.horizontalFovDeg) || cam.intrinsics.horizontalFovDeg <= 5.0 || cam.intrinsics.horizontalFovDeg >= 175.0)
            {
                fail("horizontalFovDeg must be finite and within (5, 175).");
            }
            if (!finiteD(cam.intrinsics.verticalFovDeg) || cam.intrinsics.verticalFovDeg <= 5.0 || cam.intrinsics.verticalFovDeg >= 175.0)
            {
                fail("verticalFovDeg must be finite and within (5, 175).");
            }
            if (!finiteD(cam.optics.exposureTimeMs) || cam.optics.exposureTimeMs <= 0.0)
            {
                fail("optics.exposureTimeMs must be positive and finite.");
            }
            if (!finiteD(cam.targetFps) || cam.targetFps <= 0.0)
            {
                fail("targetFps must be positive and finite.");
            }
            if (cam.optics.shutterMode != "global" && cam.optics.shutterMode != "rolling")
            {
                fail("optics.shutterMode must be 'global' or 'rolling'.");
            }
            if (!finiteD(cam.mountOffsetM.x) || !finiteD(cam.mountOffsetM.y) || !finiteD(cam.mountOffsetM.z)
                || !finiteD(cam.mountRotationQuat.w) || !finiteD(cam.mountRotationQuat.x)
                || !finiteD(cam.mountRotationQuat.y) || !finiteD(cam.mountRotationQuat.z))
            {
                fail("mount pose contains non-finite values.");
            }

            if (cam.activePipeline < 0 || cam.activePipeline > 9)
            {
                fail("activePipeline must be in [0, 9].");
            }
            std::unordered_set<int> seenPipes;
            for (const auto& p : cam.pipelines)
            {
                if (p.index < 0 || p.index > 9)
                {
                    fail("pipeline index " + std::to_string(p.index) + " must be in [0, 9].");
                }
                else if (!seenPipes.insert(p.index).second)
                {
                    fail("duplicate pipeline index " + std::to_string(p.index) + ".");
                }
                if (p.type == "apriltag" && !IsKnownAprilTagFamily(p.tagFamily))
                {
                    fail("pipeline " + std::to_string(p.index) + " has unknown tagFamily '" + p.tagFamily
                        + "' (expected one of tag36h11, tag16h5, tag25h9, tagCircle21h7, tagCircle49h12, "
                          "tagCustom48h12, tagStandard41h12, tagStandard52h13).");
                }
            }
        }
        return ok;
    }
}