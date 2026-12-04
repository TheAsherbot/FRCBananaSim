/**
 * @file RobotManifest.cpp
 * @brief Implementation of RobotManifest methods and inertia tensor positive-definiteness check.
 */

#include "Robot/Schema/RobotManifest.h"
#include <algorithm>
#include <array>

namespace FRCBananaSim::Robot::Schema
{
    namespace
    {
        std::string NormalizeFlagToken(std::string_view token)
        {
            while (!token.empty() && (token.front() == ' ' || token.front() == '\t')) token.remove_prefix(1);
            while (!token.empty() && (token.back() == ' ' || token.back() == '\t')) token.remove_suffix(1);
            return std::string(token);
        }

        void AppendToken(std::vector<std::string>& out, std::string_view token)
        {
            std::string norm = NormalizeFlagToken(token);
            if (!norm.empty() && std::find(out.begin(), out.end(), norm) == out.end())
            {
                out.push_back(std::move(norm));
            }
        }
    }

    std::vector<std::string> ColliderDefinition::GetNormalizedFlags() const
    {
        std::vector<std::string> raw;
        for (const auto& r : roles)
        {
            AppendToken(raw, r);
        }
        if (raw.empty())
        {
            AppendToken(raw, "structure");
        }

        static constexpr std::array<const char*, 7> kCanonicalOrder = {
            "ball_guide", "structure", "roller_housing", "ignore_ball", "bumper", "ignore_ground", "ignore_field"
        };

        std::vector<std::string> ordered;
        ordered.reserve(raw.size());
        for (const char* key : kCanonicalOrder)
        {
            if (std::find(raw.begin(), raw.end(), key) != raw.end())
            {
                ordered.emplace_back(key);
            }
        }
        for (const auto& extra : raw)
        {
            if (std::find(ordered.begin(), ordered.end(), extra) == ordered.end())
            {
                ordered.push_back(extra);
            }
        }
        return ordered;
    }

    bool ColliderDefinition::HasRoleFlag(std::string_view flag) const
    {
        const std::string target = NormalizeFlagToken(flag);
        const auto flags = GetNormalizedFlags();
        return std::find(flags.begin(), flags.end(), target) != flags.end();
    }

    void ColliderDefinition::SetRoleFlag(const std::string& flag, bool enabled)
    {
        const std::string target = NormalizeFlagToken(flag);
        if (target.empty())
        {
            return;
        }

        std::vector<std::string> updated = GetNormalizedFlags();
        auto it = std::find(updated.begin(), updated.end(), target);
        if (enabled && it == updated.end())
        {
            updated.push_back(target);
        }
        else if (!enabled && it != updated.end())
        {
            updated.erase(it);
        }

        roles = std::move(updated);
        roles = GetNormalizedFlags();
    }

    glm::dmat3 InertiaTensor::ToMatrix() const
    {
        return glm::dmat3(
            ixx, ixy, ixz,
            ixy, iyy, iyz,
            ixz, iyz, izz
        );
    }

    bool InertiaTensor::IsPositiveDefinite() const
    {
        // Sylvester's Criterion Minor 1: Ixx > 0
        if (ixx <= 1e-12)
        {
            return false;
        }

        // Minor 2: det([Ixx Ixy; Ixy Iyy]) > 0
        double det2 = (ixx * iyy) - (ixy * ixy);
        if (det2 <= 1e-20)
        {
            return false;
        }

        // Minor 3: det(I) > 0
        double det3 = ixx * (iyy * izz - iyz * iyz)
            - ixy * (ixy * izz - iyz * ixz)
            + ixz * (ixy * iyz - iyy * ixz);
        return det3 > 1e-30;
    }

    const LinkDefinition* RobotManifest::FindLink(const std::string& linkName) const
    {
        for (const auto& link : links)
        {
            if (link.name == linkName)
            {
                return &link;
            }
        }
        return nullptr;
    }

    LinkDefinition* RobotManifest::FindLink(const std::string& linkName)
    {
        for (auto& link : links)
        {
            if (link.name == linkName)
            {
                return &link;
            }
        }
        return nullptr;
    }

    const JointDefinition* RobotManifest::FindJoint(const std::string& jointName) const
    {
        for (const auto& joint : joints)
        {
            if (joint.name == jointName)
            {
                return &joint;
            }
        }
        return nullptr;
    }

    const LinkDefinition* RobotManifest::GetRootLink() const
    {
        for (const auto& link : links)
        {
            if (link.isRoot)
            {
                return &link;
            }
        }
        return nullptr;
    }
}