/**
 * @file RobotSidecar.cpp
 * @brief Implementation of RobotSidecar lookup helper methods.
 */

#include "Robot/Schema/RobotSidecar.h"
#include "Robot/Schema/RobotManifest.h"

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
        auto it = jointOverrides.find(jointName);
        if (it != jointOverrides.end())
        {
            return it->second;
        }

        const auto* j = manifest.FindJoint(jointName);
        if (j)
        {
            JointLimitOverride ov;
            ov.hasLimits = j->limits.hasLimits;
            ov.lower = j->limits.lower;
            ov.upper = j->limits.upper;
            ov.unit = j->limits.unit;
            ov.springFrequencyHz = (j->limits.springFrequencyHz > 0.0) ? j->limits.springFrequencyHz : 40.0;
            ov.springDampingRatio = (j->limits.springDampingRatio > 0.0) ? j->limits.springDampingRatio : 1.0;
            return ov;
        }

        JointLimitOverride def;
        def.hasLimits = false;
        return def;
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
}