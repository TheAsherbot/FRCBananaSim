/**
 * @file RobotSidecar.cpp
 * @brief Implementation of RobotSidecar lookup helper methods.
 */

#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/RobotManifest.h"

#include <glm/geometric.hpp>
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
}