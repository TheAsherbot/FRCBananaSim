/**
 * @file ConfiguratorState.cpp
 * @brief Implementation of CAD ingestion, starter sidecar auto-generation, serialization, and linter.
 */

#include "Tools/Configurator/ConfiguratorState.h"
#include "Actuation/BatteryModel.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Schema/RobotSidecarSerializer.h"

#include <filesystem>
#include <algorithm>
#include <map>
#include <set>
#include <fstream>
#include <nlohmann/json.hpp>

namespace FRCBananaSim::Tools::Configurator
{
    using namespace Robot::Schema;

    namespace
    {
        std::string NormalizePath(const std::string& path)
        {
            std::error_code ec;
            std::filesystem::path p(path);
            std::filesystem::path abs = std::filesystem::absolute(p, ec);
            return (ec ? p : abs).lexically_normal().string();
        }

        bool SamePath(const std::string& a, const std::string& b)
        {
            return !a.empty() && !b.empty() && NormalizePath(a) == NormalizePath(b);
        }

        std::string ReadFileText(const std::string& path)
        {
            std::ifstream in(path);
            if (!in.is_open()) return "";
            return std::string(std::istreambuf_iterator<char>(in),
                               std::istreambuf_iterator<char>());
        }

        // Copy keys present in the original file but absent from the
        // serialized model (unknown/future fields) back into the output.
        // Objects recurse; arrays/scalars from the model always win.
        // Known top-level schema sections are never resurrected: the
        // serializer omits empty collections, so a section missing from
        // the output was emptied/deleted in the configurator (e.g. the
        // last net or roller removed) and must stay deleted on save.
        void MergeUnknownFields(nlohmann::json& out, const nlohmann::json& original,
                                bool topLevel = true)
        {
            static const std::set<std::string> kKnownTopLevelKeys = {
                "schemaVersion", "targetManifest", "electrical", "swerve",
                "mechanisms", "couplings", "sensors", "massReconciliation",
                "jointOverrides", "bumpers", "rollers", "collisionOverrides",
                "ballPath", "manifestOverrides", "nets", "cameras"
            };
            if (!out.is_object() || !original.is_object()) return;
            for (auto it = original.begin(); it != original.end(); ++it)
            {
                if (!out.contains(it.key()))
                {
                    if (topLevel && kKnownTopLevelKeys.count(it.key()))
                        continue;
                    out[it.key()] = it.value();
                }
                else
                {
                    MergeUnknownFields(out[it.key()], it.value(), false);
                }
            }
        }

        // Non-overwriting backup: sidecar.json.bak, .bak.1, .bak.2, ...
        bool BackupExistingFile(const std::string& targetPath)
        {
            if (!std::filesystem::exists(targetPath)) return true;
            std::filesystem::path backup = targetPath + ".bak";
            for (int i = 1; std::filesystem::exists(backup); ++i)
            {
                backup = targetPath + ".bak." + std::to_string(i);
            }
            std::error_code ec;
            std::filesystem::copy_file(targetPath, backup, ec);
            return !ec;
        }
    }

    void ConfiguratorState::CaptureSavedSnapshot()
    {
        savedSidecarJson = SerializeWithUnknownFields();
    }

    std::string ConfiguratorState::SerializeWithUnknownFields() const
    {
        nlohmann::json j = RobotSidecarSerializer::SerializeToJson(sidecar);
        if (!originalSidecarJson.empty())
        {
            try
            {
                MergeUnknownFields(j, nlohmann::json::parse(originalSidecarJson));
            }
            catch (...)
            {
                // Original was validated at load; ignore merge on parse failure.
            }
        }
        return j.dump(2);
    }

    bool ConfiguratorState::IsSidecarDirty() const
    {
        return SerializeWithUnknownFields() != savedSidecarJson;
    }

    ConfiguratorState::ConfiguratorState()
    {
        Clear();
    }

    void ConfiguratorState::Clear()
    {
        cadFolderPath.clear();
        manifestPath.clear();
        sidecarPath.clear();
        materialsPath.clear();

        manifest = RobotManifest();
        sidecar = RobotSidecar();
        materials = MaterialLibrary();

        isCadLoaded = false;
        isSidecarLoaded = false;
        sidecarLoadFailed = false;
        blockedSavePath.clear();
        originalSidecarJson.clear();
        CaptureSavedSnapshot();

        selectedLink.clear();
        selectedJoint.clear();
        selectedMechanism.clear();
        selectedCoupling.clear();
        selectedSensor.clear();
        selectedCollider.clear();
        selectedNet.clear();
        selectedCamera.clear();
        ClearHoverState();

        statusMessage = "Ready. Open a CAD folder or load Reference2026 to begin.";
        linterErrors.clear();
        linterWarnings.clear();
    }

    bool ConfiguratorState::LoadCADFolder(const std::string& folderPath)
    {
        std::string resolved = ResolveRobotPath(folderPath);
        std::filesystem::path folder(resolved.empty() ? folderPath : resolved);
        if (!std::filesystem::exists(folder) || !std::filesystem::is_directory(folder))
        {
            statusMessage = "Error: Folder path does not exist: " + folderPath;
            return false;
        }

        cadFolderPath = folder.string();
        std::filesystem::path mPath = folder / "manifest.json";
        std::filesystem::path sPath = folder / "sidecar.json";
        std::filesystem::path matPath = folder / "materials.json";

        if (!std::filesystem::exists(mPath))
        {
            statusMessage = "Error: Folder missing manifest.json: " + mPath.string();
            return false;
        }

        std::string sPathStr = std::filesystem::exists(sPath) ? sPath.string() : "";
        std::string matPathStr = std::filesystem::exists(matPath) ? matPath.string() : "";

        RobotSchemaLoader loader;
        if (!loader.LoadManifestFromFile(mPath.string()))
        {
            statusMessage = "Validation Error loading CAD manifest.json: ";
            if (loader.HasErrors())
            {
                statusMessage += loader.GetErrors()[0];
            }
            return false;
        }

        manifest = loader.GetManifest();
        manifestPath = mPath.string();
        isCadLoaded = true;

        if (!sPathStr.empty())
        {
            if (loader.LoadSidecarFromFile(sPathStr))
            {
                sidecar = loader.GetSidecar();
                sidecarPath = sPathStr;
                isSidecarLoaded = true;
                sidecarLoadFailed = false;
                blockedSavePath.clear();
                originalSidecarJson = ReadFileText(sPathStr);
                CaptureSavedSnapshot();
                sidecarVersion++;
            }
            else
            {
                // Never let the blank model overwrite the unparseable file.
                sidecar = RobotSidecar();
                sidecarPath = sPathStr;
                isSidecarLoaded = false;
                sidecarLoadFailed = true;
                blockedSavePath = sPathStr;
                originalSidecarJson.clear();
                CaptureSavedSnapshot();
                sidecarVersion++;
                statusMessage = "CAD loaded, but sidecar.json failed to parse";
                if (loader.HasErrors()) statusMessage += ": " + loader.GetErrors()[0];
                statusMessage += ". Saving over it is blocked; fix the file and reload.";
            }
        }
        else
        {
            sidecar = RobotSidecar();
            sidecarPath = (folder / "sidecar.json").string();
            isSidecarLoaded = false;
            sidecarLoadFailed = false;
            blockedSavePath.clear();
            originalSidecarJson.clear();
            CaptureSavedSnapshot();
            sidecarVersion++;
        }

        if (!matPathStr.empty())
        {
            materials.LoadFromFile(matPathStr);
            materialsPath = matPathStr;
        }

        if (!manifest.links.empty())
        {
            selectedLink = manifest.links[0].name;
        }
        if (!manifest.joints.empty())
        {
            selectedJoint = manifest.joints[0].name;
        }

        if (!sidecarLoadFailed)
        {
            statusMessage = "Loaded CAD robot '" + manifest.robotName + "' with " +
                std::to_string(manifest.links.size()) + " links, " +
                std::to_string(manifest.joints.size()) + " joints.";
        }

        RunLinter();
        return true;
    }

    bool ConfiguratorState::LoadManifest(const std::string& filePath)
    {
        RobotSchemaLoader loader;
        if (!loader.LoadManifestFromFile(filePath))
        {
            statusMessage = "Failed to parse manifest: " + filePath;
            return false;
        }

        manifest = loader.GetManifest();
        manifestPath = filePath;
        isCadLoaded = true;
        cadFolderPath = std::filesystem::path(filePath).parent_path().string();

        if (!manifest.links.empty())
        {
            selectedLink = manifest.links[0].name;
        }
        if (!manifest.joints.empty())
        {
            selectedJoint = manifest.joints[0].name;
        }

        statusMessage = "Loaded manifest '" + manifest.robotName + "'.";
        RunLinter();
        return true;
    }

    bool ConfiguratorState::LoadSidecar(const std::string& filePath)
    {
        RobotSchemaLoader loader;
        if (!loader.LoadSidecarFromFile(filePath))
        {
            // Keep the current model; block saving over the broken file.
            sidecarLoadFailed = true;
            blockedSavePath = filePath;
            statusMessage = "Failed to parse sidecar: " + filePath;
            if (loader.HasErrors()) statusMessage += " (" + loader.GetErrors()[0] + ")";
            statusMessage += ". Saving over it is blocked; fix the file and reload.";
            return false;
        }

        sidecar = loader.GetSidecar();
        sidecarPath = filePath;
        isSidecarLoaded = true;
        sidecarLoadFailed = false;
        blockedSavePath.clear();
        originalSidecarJson = ReadFileText(filePath);
        CaptureSavedSnapshot();
        sidecarVersion++;

        statusMessage = "Loaded sidecar: " + filePath;
        RunLinter();
        return true;
    }

    bool ConfiguratorState::SaveSidecar(const std::string& filePath)
    {
        std::string targetPath = filePath.empty() ? sidecarPath : filePath;
        if (targetPath.empty())
        {
            if (!cadFolderPath.empty())
            {
                targetPath = (std::filesystem::path(cadFolderPath) / "sidecar.json").string();
            }
            else
            {
                targetPath = "sidecar.json";
            }
        }

        // A file that failed to load must never be overwritten by the
        // (possibly blank) in-memory model.
        if (SamePath(targetPath, blockedSavePath))
        {
            statusMessage = "Save refused: " + targetPath +
                " failed to load, so saving would overwrite the original. "
                "Fix the file and reload it first.";
            return false;
        }

        // Validate before writing: the serialized sidecar must round-trip
        // through the schema loader, and the linter must be error-free.
        const std::string serialized = SerializeWithUnknownFields();
        {
            RobotSchemaLoader validator;
            bool ok = false;
            try
            {
                ok = validator.LoadSidecarFromJson(nlohmann::json::parse(serialized));
            }
            catch (const std::exception& e)
            {
                statusMessage = std::string("Save refused: serialized sidecar is invalid JSON: ") + e.what();
                return false;
            }
            if (!ok)
            {
                statusMessage = "Save refused: sidecar failed validation";
                if (validator.HasErrors()) statusMessage += ": " + validator.GetErrors()[0];
                return false;
            }
        }
        RunLinter();
        if (!linterErrors.empty())
        {
            statusMessage = "Save refused: " + std::to_string(linterErrors.size()) +
                " linter error(s). First: " + linterErrors[0];
            return false;
        }

        // Back up the existing file, then write atomically (temp + rename
        // in SerializeToFile) so a crash cannot truncate the original.
        if (!BackupExistingFile(targetPath))
        {
            statusMessage = "Save refused: could not back up existing " + targetPath;
            return false;
        }

        // Write the unknown-field-merged JSON, not a bare re-serialization.
        bool ok = false;
        {
            const std::string tempPath = targetPath + ".tmp";
            {
                std::ofstream out(tempPath, std::ios::trunc);
                if (out.is_open())
                {
                    out << serialized << "\n";
                    out.flush();
                    ok = out.good();
                }
            }
            if (ok)
            {
                std::error_code ec;
                std::filesystem::rename(tempPath, targetPath, ec);
                if (ec)
                {
                    // Windows rename cannot replace an existing file; the
                    // backup above already preserved the original.
                    std::filesystem::remove(targetPath, ec);
                    ec.clear();
                    std::filesystem::rename(tempPath, targetPath, ec);
                    ok = !ec;
                }
            }
            if (!ok)
            {
                std::error_code ec;
                std::filesystem::remove(tempPath, ec);
            }
        }

        if (ok)
        {
            sidecarPath = targetPath;
            isSidecarLoaded = true;
            originalSidecarJson = serialized;
            CaptureSavedSnapshot();
            statusMessage = "Successfully saved sidecar to " + targetPath +
                " (previous version backed up alongside it)";
        }
        else
        {
            statusMessage = "Error: Failed to write sidecar file to " + targetPath;
        }

        return ok;
    }

    void ConfiguratorState::RevertLinkCADColliders(const std::string& linkName)
    {
        sidecar.manifestOverrides.RevertLinkCADColliders(linkName);
        sidecarVersion++;
        RunLinter();
        statusMessage = "Reverted all CAD colliders on link '" + linkName + "' to default CAD values.";
    }

    void ConfiguratorState::RevertCADCollider(const std::string& linkName, const std::string& colliderName)
    {
        sidecar.manifestOverrides.RevertCADCollider(linkName, colliderName);
        sidecarVersion++;
        RunLinter();
        statusMessage = "Reverted collider '" + colliderName + "' on link '" + linkName + "' to default CAD values.";
    }

    void ConfiguratorState::RemoveCADCollider(const std::string& linkName, const std::string& colliderName)
    {
        sidecar.manifestOverrides.RemoveCADCollider(linkName, colliderName);
        sidecarVersion++;
        RunLinter();
        statusMessage = "Removed CAD collider '" + colliderName + "' from link '" + linkName + "'.";
    }

    void ConfiguratorState::RestoreCADCollider(const std::string& linkName, const std::string& colliderName)
    {
        sidecar.manifestOverrides.RestoreCADCollider(linkName, colliderName);
        sidecarVersion++;
        RunLinter();
        statusMessage = "Restored CAD collider '" + colliderName + "' on link '" + linkName + "'.";
    }

    bool ConfiguratorState::IsCADColliderModified(const std::string& linkName, const std::string& colliderName) const
    {
        return sidecar.manifestOverrides.FindModifiedCollider(linkName, colliderName) != nullptr;
    }

    bool ConfiguratorState::IsCADColliderRemoved(const std::string& linkName, const std::string& colliderName) const
    {
        return sidecar.manifestOverrides.IsColliderRemoved(linkName, colliderName);
    }

    bool ConfiguratorState::IsLinkCADModified(const std::string& linkName) const
    {
        return sidecar.manifestOverrides.IsLinkModified(linkName);
    }

    std::unordered_map<std::string, std::pair<glm::dvec3, glm::dquat>> ConfiguratorState::ComputeLinkPosesNWU() const
    {
        std::unordered_map<std::string, std::pair<glm::dvec3, glm::dquat>> poses;
        if (!isCadLoaded)
        {
            return poses;
        }

        std::string rootLinkName = "base_link";
        for (const auto& link : manifest.links)
        {
            if (link.isRoot)
            {
                rootLinkName = link.name;
                break;
            }
        }
        poses[rootLinkName] = { glm::dvec3(0.0), glm::dquat(1.0, 0.0, 0.0, 0.0) };

        bool expanded = true;
        while (expanded)
        {
            expanded = false;
            for (const auto& joint : manifest.joints)
            {
                auto pIt = poses.find(joint.parentLink);
                if (pIt != poses.end() && poses.find(joint.childLink) == poses.end())
                {
                    glm::dvec3 childPos = pIt->second.first + (pIt->second.second * joint.originM);
                    glm::dquat childRot = pIt->second.second;
                    poses[joint.childLink] = { childPos, childRot };
                    expanded = true;
                }
            }
        }
        for (const auto& link : manifest.links)
        {
            if (poses.find(link.name) == poses.end())
            {
                poses[link.name] = { glm::dvec3(0.0), glm::dquat(1.0, 0.0, 0.0, 0.0) };
            }
        }
        return poses;
    }

    bool ConfiguratorState::MoveColliderToLink(const std::string& fromLink, const std::string& toLink, const std::string& colliderName)
    {
        if (fromLink.empty() || toLink.empty() || colliderName.empty() || fromLink == toLink)
        {
            return false;
        }

        // 1. Locate source collider definition
        ColliderDefinition col;
        bool found = false;
        bool isCadCol = false;
        int customColIdx = -1;

        // Check modified CAD colliders
        const auto* modCol = sidecar.manifestOverrides.FindModifiedCollider(fromLink, colliderName);
        if (modCol)
        {
            col = *modCol;
            found = true;
            isCadCol = true;
        }

        // Check raw CAD colliders
        if (!found)
        {
            for (const auto& l : manifest.links)
            {
                if (l.name == fromLink)
                {
                    for (const auto& c : l.colliders)
                    {
                        if (c.name == colliderName && !sidecar.manifestOverrides.IsColliderRemoved(fromLink, colliderName))
                        {
                            col = c;
                            found = true;
                            isCadCol = true;
                            break;
                        }
                    }
                    break;
                }
            }
        }

        // Check custom colliders
        if (!found)
        {
            for (auto& co : sidecar.collisionOverrides)
            {
                if (co.link == fromLink)
                {
                    for (size_t i = 0; i < co.extra.size(); ++i)
                    {
                        if (co.extra[i].name == colliderName)
                        {
                            col = co.extra[i];
                            found = true;
                            customColIdx = static_cast<int>(i);
                            break;
                        }
                    }
                    break;
                }
            }
        }

        if (!found)
        {
            return false;
        }

        // 2. Transform coordinates from fromLink to toLink
        auto poses = ComputeLinkPosesNWU();
        glm::dvec3 pFrom(0.0);
        glm::dquat qFrom(1.0, 0.0, 0.0, 0.0);
        auto fIt = poses.find(fromLink);
        if (fIt != poses.end())
        {
            pFrom = fIt->second.first;
            qFrom = fIt->second.second;
        }

        glm::dvec3 pTo(0.0);
        glm::dquat qTo(1.0, 0.0, 0.0, 0.0);
        auto tIt = poses.find(toLink);
        if (tIt != poses.end())
        {
            pTo = tIt->second.first;
            qTo = tIt->second.second;
        }

        // World pose in NWU
        glm::dvec3 worldPos = pFrom + (qFrom * col.originM);
        glm::dquat worldRot = qFrom * col.rotationQuat;

        // Transform into toLink local space
        glm::dquat qToInv = glm::conjugate(qTo);
        col.originM = qToInv * (worldPos - pTo);
        col.rotationQuat = glm::normalize(qToInv * worldRot);

        if (col.type == "arc_ramp" && glm::length(col.axis) > 1e-4)
        {
            glm::dvec3 worldAxis = qFrom * col.axis;
            col.axis = glm::normalize(qToInv * worldAxis);
        }

        // 3. Remove from fromLink
        if (isCadCol)
        {
            sidecar.manifestOverrides.RemoveCADCollider(fromLink, colliderName);
        }
        else if (customColIdx >= 0)
        {
            for (auto& co : sidecar.collisionOverrides)
            {
                if (co.link == fromLink && customColIdx < static_cast<int>(co.extra.size()))
                {
                    co.extra.erase(co.extra.begin() + customColIdx);
                    break;
                }
            }
        }

        // 4. Add to toLink
        // If it was originally a CAD collider native to toLink that had been removed, restore it:
        bool isNativeToTarget = false;
        for (const auto& l : manifest.links)
        {
            if (l.name == toLink)
            {
                for (const auto& c : l.colliders)
                {
                    if (c.name == colliderName)
                    {
                        isNativeToTarget = true;
                        break;
                    }
                }
                break;
            }
        }

        if (isNativeToTarget && sidecar.manifestOverrides.IsColliderRemoved(toLink, colliderName))
        {
            sidecar.manifestOverrides.RestoreCADCollider(toLink, colliderName);
            sidecar.manifestOverrides.ModifyCADCollider(toLink, col);
        }
        else
        {
            CollisionOverrideConfig* targetCo = nullptr;
            for (auto& co : sidecar.collisionOverrides)
            {
                if (co.link == toLink)
                {
                    targetCo = &co;
                    break;
                }
            }
            if (!targetCo)
            {
                CollisionOverrideConfig newCo;
                newCo.link = toLink;
                newCo.mode = "auto_hulls";
                sidecar.collisionOverrides.push_back(newCo);
                targetCo = &sidecar.collisionOverrides.back();
            }
            targetCo->extra.push_back(col);
        }

        // 5. Update selection and notify
        selectedLink = toLink;
        selectedCollider = col.name;
        sidecarVersion++;
        RunLinter();
        statusMessage = "Moved collider '" + colliderName + "' from '" + fromLink + "' to '" + toLink + "'.";
        return true;
    }

    namespace
    {
        struct LinkPoseNWU
        {
            glm::dvec3 pos{ 0.0 };
            glm::dquat rot{ 1.0, 0.0, 0.0, 0.0 };
        };

        LinkPoseNWU LookupLinkPoseNWU(
            const std::unordered_map<std::string, std::pair<glm::dvec3, glm::dquat>>& poses,
            const std::string& linkName)
        {
            auto it = poses.find(linkName);
            if (it == poses.end())
            {
                return {};
            }
            return { it->second.first, it->second.second };
        }

        glm::dvec3 LookupJointOriginNWU(const Robot::Schema::RobotManifest& manifest, const std::string& jointName)
        {
            if (jointName.empty())
            {
                return glm::dvec3(0.0);
            }
            const auto* j = manifest.FindJoint(jointName);
            return j ? j->originM : glm::dvec3(0.0);
        }

        void ReanchorOffsetAndAxis(
            const LinkPoseNWU& fromPose,
            const LinkPoseNWU& toPose,
            const glm::dvec3& jointOrigin,
            glm::dvec3& mountOffsetM,
            glm::dvec3* localAxis)
        {
            // Keep worldPos = linkPos + linkRot * (jointOrigin + mountOffsetM) invariant across link re-parenting.
            const glm::dvec3 worldPos = fromPose.pos + (fromPose.rot * (jointOrigin + mountOffsetM));
            const glm::dquat qToInv = glm::conjugate(toPose.rot);
            mountOffsetM = qToInv * (worldPos - toPose.pos) - jointOrigin;

            if (localAxis && glm::length(*localAxis) > 1e-4)
            {
                const glm::dvec3 worldAxis = fromPose.rot * (*localAxis);
                *localAxis = glm::normalize(qToInv * worldAxis);
            }
        }
    }

    bool ConfiguratorState::SetMechanismParentLinkPreserveWorld(Robot::Schema::MechanismConfig& mech, const std::string& newParentLink)
    {
        if (newParentLink.empty())
        {
            return false;
        }

        const std::string defaultRoot = !manifest.links.empty() ? manifest.links[0].name : std::string();
        const std::string oldParent = mech.parentLink.empty() ? defaultRoot : mech.parentLink;
        if (oldParent == newParentLink)
        {
            if (mech.parentLink != newParentLink)
            {
                mech.parentLink = newParentLink;
                sidecarVersion++;
                return true;
            }
            return false;
        }

        if (mech.role == "flywheel" || mech.role == "intake")
        {
            const auto poses = ComputeLinkPosesNWU();
            const LinkPoseNWU fromPose = LookupLinkPoseNWU(poses, oldParent);
            const LinkPoseNWU toPose = LookupLinkPoseNWU(poses, newParentLink);
            const glm::dvec3 jointOrigin = LookupJointOriginNWU(manifest, mech.targetJoint);

            ReanchorOffsetAndAxis(fromPose, toPose, jointOrigin, mech.mountOffsetM, &mech.spinAxis);

            // Explicit rollers with no link or targetJoint inherit driverMech->parentLink in CADViewportPanel and RobotAssembler.
            for (auto& r : sidecar.rollers)
            {
                if (r.mechanism == mech.name && r.link.empty() && r.targetJoint.empty())
                {
                    ReanchorOffsetAndAxis(fromPose, toPose, glm::dvec3(0.0), r.mountOffsetM, &r.axisLocal);
                }
            }
        }

        mech.parentLink = newParentLink;
        sidecarVersion++;
        return true;
    }

    bool ConfiguratorState::SetRollerParentLinkPreserveWorld(Robot::Schema::RollerConfig& roller, const std::string& newParentLink)
    {
        if (newParentLink.empty())
        {
            return false;
        }

        std::string oldParent = roller.link;
        if (oldParent.empty() && !roller.targetJoint.empty())
        {
            const auto* j = manifest.FindJoint(roller.targetJoint);
            if (j) oldParent = j->parentLink;
        }
        if (oldParent.empty())
        {
            const auto* driverMech = sidecar.FindMechanism(roller.mechanism);
            if (driverMech) oldParent = driverMech->parentLink;
        }
        if (oldParent.empty() && !manifest.links.empty())
        {
            oldParent = manifest.links[0].name;
        }

        if (oldParent == newParentLink)
        {
            if (roller.link != newParentLink)
            {
                roller.link = newParentLink;
                sidecarVersion++;
                return true;
            }
            return false;
        }

        const auto poses = ComputeLinkPosesNWU();
        const LinkPoseNWU fromPose = LookupLinkPoseNWU(poses, oldParent);
        const LinkPoseNWU toPose = LookupLinkPoseNWU(poses, newParentLink);
        const glm::dvec3 jointOrigin = LookupJointOriginNWU(manifest, roller.targetJoint);

        ReanchorOffsetAndAxis(fromPose, toPose, jointOrigin, roller.mountOffsetM, &roller.axisLocal);
        roller.link = newParentLink;
        sidecarVersion++;
        return true;
    }

    bool ConfiguratorState::SetSensorParentLinkPreserveWorld(Robot::Schema::SensorConfig& sensor, const std::string& newParentLink)
    {
        if (newParentLink.empty())
        {
            return false;
        }

        const std::string defaultRoot = !manifest.links.empty() ? manifest.links[0].name : std::string();
        const std::string oldParent = sensor.parentLink.empty() ? defaultRoot : sensor.parentLink;
        if (oldParent == newParentLink)
        {
            if (sensor.parentLink != newParentLink)
            {
                sensor.parentLink = newParentLink;
                sidecarVersion++;
                return true;
            }
            return false;
        }

        const auto poses = ComputeLinkPosesNWU();
        const LinkPoseNWU fromPose = LookupLinkPoseNWU(poses, oldParent);
        const LinkPoseNWU toPose = LookupLinkPoseNWU(poses, newParentLink);
        const glm::dquat qToInv = glm::conjugate(toPose.rot);

        const glm::dvec3 worldMountPos = fromPose.pos + (fromPose.rot * sensor.mountOffsetM);
        sensor.mountOffsetM = qToInv * (worldMountPos - toPose.pos);

        const glm::dquat worldMountRot = fromPose.rot * sensor.mountRotationQuat;
        sensor.mountRotationQuat = glm::normalize(qToInv * worldMountRot);

        if (sensor.type == "beam_break")
        {
            const glm::dvec3 worldEm = fromPose.pos + (fromPose.rot * sensor.emitterM);
            const glm::dvec3 worldRec = fromPose.pos + (fromPose.rot * sensor.receiverM);
            sensor.emitterM = qToInv * (worldEm - toPose.pos);
            sensor.receiverM = qToInv * (worldRec - toPose.pos);
        }

        sensor.parentLink = newParentLink;
        sidecarVersion++;
        return true;
    }

    bool ConfiguratorState::SetCameraParentLinkPreserveWorld(Robot::Schema::RobotCameraConfig& cam, const std::string& newParentLink)
    {
        if (newParentLink.empty()) return false;

        const std::string defaultRoot = !manifest.links.empty() ? manifest.links[0].name : std::string();
        const std::string oldParent = cam.parentLink.empty() ? defaultRoot : cam.parentLink;
        if (oldParent == newParentLink)
        {
            if (cam.parentLink != newParentLink)
            {
                cam.parentLink = newParentLink;
                sidecarVersion++;
                return true;
            }
            return false;
        }

        const auto poses = ComputeLinkPosesNWU();
        const LinkPoseNWU fromPose = LookupLinkPoseNWU(poses, oldParent);
        const LinkPoseNWU toPose = LookupLinkPoseNWU(poses, newParentLink);
        const glm::dquat qToInv = glm::conjugate(toPose.rot);

        const glm::dvec3 worldMountPos = fromPose.pos + (fromPose.rot * cam.mountOffsetM);
        cam.mountOffsetM = qToInv * (worldMountPos - toPose.pos);

        const glm::dquat worldMountRot = fromPose.rot * cam.mountRotationQuat;
        cam.mountRotationQuat = glm::normalize(qToInv * worldMountRot);

        cam.parentLink = newParentLink;
        sidecarVersion++;
        return true;
    }

    void ConfiguratorState::AutoGenerateStarterSidecar(bool includeSwerve)
    {
        if (!isCadLoaded)
        {
            statusMessage = "Cannot auto-generate: No CAD manifest loaded!";
            return;
        }

        sidecar = RobotSidecar();

        // 1. Identify Root Link for Chassis
        std::string rootLinkName = "base_link";
        for (const auto& link : manifest.links)
        {
            if (link.isRoot)
            {
                rootLinkName = link.name;
                break;
            }
        }

        const auto* rootLink = manifest.FindLink(rootLinkName);
        double chassisMass = rootLink && rootLink->massKg > 0.0 ? rootLink->massKg : 35.0;

        // 2. Seed Swerve Drivetrain (skipped in Mechanism-Only mode)
        sidecar.swerve.chassisLink = rootLinkName;
        if (includeSwerve)
        {
            sidecar.swerve.driveMotorPreset = "KrakenX60";
            sidecar.swerve.steerMotorPreset = "KrakenX44";
            sidecar.swerve.driveGearRatio = 6.75;
            sidecar.swerve.steerGearRatio = 21.428;
            sidecar.swerve.wheelRadiusM = 0.0508; // 2 inch nominal
            sidecar.swerve.driveStatorLimitA = 60.0;
            sidecar.swerve.steerStatorLimitA = 40.0;

            constexpr double halfExt = 0.28; // Standard 22"x22" wheel placement
            sidecar.swerve.modules = {
                SwerveModuleConfig{ "FrontLeft",  glm::dvec3( halfExt,  halfExt, 0.0), 1, 2, 21, "rio" },
                SwerveModuleConfig{ "FrontRight", glm::dvec3( halfExt, -halfExt, 0.0), 3, 4, 22, "rio" },
                SwerveModuleConfig{ "BackLeft",   glm::dvec3(-halfExt,  halfExt, 0.0), 5, 6, 23, "rio" },
                SwerveModuleConfig{ "BackRight",  glm::dvec3(-halfExt, -halfExt, 0.0), 7, 8, 24, "rio" }
            };
        }

        // 3. Seed 1-DOF Mechanisms from Non-Swerve Joints
        uint32_t nextCanId = includeSwerve ? 9u : 1u;
        for (const auto& joint : manifest.joints)
        {
            std::string jNameLower = joint.name;
            std::transform(jNameLower.begin(), jNameLower.end(), jNameLower.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

            // Ignore internal swerve steer joints if named swerve_*
            if (jNameLower.find("steer") != std::string::npos && jNameLower.find("swerve") != std::string::npos)
            {
                continue;
            }

            MechanismConfig mech;
            mech.targetJoint = joint.name;
            mech.parentLink = joint.parentLink;
            mech.name = joint.name;
            // The CAD joint axis is the roller's real spin axis. Seeding
            // the schema default instead made rollers whose shaft is not
            // along NWU +Y spin around the wrong axis (visual + contact).
            if (glm::length(joint.axis) > 1e-4)
                mech.spinAxis = glm::normalize(joint.axis);

            if (nextCanId >= 20 && nextCanId <= 25)
            {
                nextCanId = 26;
            }
            ControllerConfig ctrl;
            ctrl.canId = nextCanId++;
            ctrl.vendor = "CTRE_TalonFX";
            ctrl.canBus = "rio";
            ctrl.inverted = false;
            ctrl.role = "leader";

            if (joint.type == "prismatic")
            {
                mech.role = "elevator";
                mech.motorPreset = "KrakenX60";
                mech.gearRatio = 9.0;
                mech.efficiency = 0.92;
                mech.drumRadiusM = 0.01905;
                mech.springAssist.type = "constant_force";
                mech.springAssist.forceN = 45.0;
                mech.statorCurrentLimitA = 60.0;
                mech.controllers.push_back(ctrl);
                sidecar.mechanisms.push_back(mech);
            }
            else if (joint.type == "revolute" || joint.type == "continuous")
            {
                if (jNameLower.find("wrist") != std::string::npos)
                {
                    mech.role = "wrist";
                    mech.motorPreset = "Falcon500";
                    mech.gearRatio = 25.0;
                    mech.efficiency = 0.95;
                    mech.statorCurrentLimitA = 40.0;
                }
                else if (jNameLower.find("flywheel") != std::string::npos || jNameLower.find("shooter") != std::string::npos)
                {
                    mech.role = "flywheel";
                    mech.motorPreset = "KrakenX60";
                    mech.gearRatio = 0.5;
                    mech.efficiency = 0.95;
                    mech.flywheelInertiaKgm2 = 0.0032;
                    mech.statorCurrentLimitA = 80.0;
                }
                else if (jNameLower.find("turret") != std::string::npos || jNameLower.find("azimuth") != std::string::npos)
                {
                    mech.role = "turret";
                    mech.motorPreset = "KrakenX44";
                    mech.gearRatio = 40.0;
                    mech.efficiency = 0.95;
                    mech.statorCurrentLimitA = 40.0;
                }
                else if (jNameLower.find("intake") != std::string::npos)
                {
                    mech.role = "intake";
                    mech.motorPreset = "KrakenX60";
                    mech.gearRatio = 12.0;
                    mech.efficiency = 0.95;
                    mech.statorCurrentLimitA = 40.0;
                }
                else
                {
                    mech.role = "arm";
                    mech.motorPreset = "KrakenX60";
                    mech.gearRatio = 65.0;
                    mech.efficiency = 0.95;
                    mech.statorCurrentLimitA = 60.0;
                }

                mech.controllers.push_back(ctrl);
                sidecar.mechanisms.push_back(mech);
            }
        }

        if (includeSwerve)
        {
            // 4. Seed Standard Pigeon 2 IMU
            SensorConfig imu;
            imu.name = "imu_pigeon2";
            imu.type = "imu_pigeon2";
            imu.canId = 25;
            imu.bus = "rio";
            imu.parentLink = rootLinkName;
            sidecar.sensors.push_back(imu);

            // 5. Seed Parametric FRC Bumpers (enabled if no CAD bumpers present)
            bool hasCadBumpers = false;
            for (const auto& l : manifest.links)
            {
                for (const auto& col : l.colliders)
                {
                    if (col.name.find("bumper") != std::string::npos || col.material == "bumper_fabric")
                    {
                        hasCadBumpers = true;
                        break;
                    }
                }
            }
            sidecar.bumpers.enabled = !hasCadBumpers;
            sidecar.bumpers.targetLink = rootLinkName;
            sidecar.bumpers.shape = "box";
            sidecar.bumpers.lengthM = 0.85;
            sidecar.bumpers.widthM = 0.85;
            sidecar.bumpers.heightM = 0.127;
            sidecar.bumpers.thicknessM = 0.0825;
            sidecar.bumpers.offsetM = glm::dvec3(0.0, 0.09, 0.0); // +Y Up: 0.09m elevation
            sidecar.bumpers.massKg = 6.0;
            sidecar.bumpers.material = "bumper_fabric";
            sidecar.bumpers.color = "red";
            sidecar.bumpers.cutoutWidthM = 0.40;
        }
        else
        {
            sidecar.bumpers.enabled = false;
        }

        isSidecarLoaded = true;
        sidecarVersion++;
        statusMessage = includeSwerve
            ? ("Auto-generated starter sidecar with Swerve, " +
               std::to_string(sidecar.mechanisms.size()) + " mechanisms, and Pigeon2.")
            : ("Auto-generated mechanism-only sidecar (no swerve) with " +
               std::to_string(sidecar.mechanisms.size()) + " mechanisms.");

        RunLinter();
    }

    void ConfiguratorState::ApplyBatteryPreset(bool isFtc)
    {
        const Actuation::BatteryModel model = isFtc
            ? Actuation::BatteryModel::FTCStandard()
            : Actuation::BatteryModel::FRCStandard();
        sidecar.electrical.openCircuitVoltageV = model.GetNominalVoltage();
        sidecar.electrical.internalResistanceOhm = model.GetInternalResistance();
        sidecar.electrical.quiescentCurrentA = model.GetQuiescentCurrent();
        sidecar.electrical.brownoutWarningV = model.GetBrownoutWarningVoltage();
        sidecar.electrical.brownoutShutoffV = model.GetBrownoutCutoffVoltage();
        sidecar.electrical.brownoutRecoveryV = model.GetBrownoutRecoveryVoltage();
        statusMessage = isFtc
            ? "Applied FTC Standard battery preset (12.0V, 0.120 ohm)."
            : "Applied FRC Standard battery preset (12.6V, 0.023 ohm).";
        RunLinter();
    }

    void ConfiguratorState::RunLinter()
    {
        linterErrors.clear();
        linterWarnings.clear();

        if (!isCadLoaded)
        {
            return;
        }

        // 1. CAN ID Collisions
        std::map<std::pair<uint32_t, std::string>, std::string> canMap;

        auto checkCanId = [&](uint32_t id, const std::string& bus, const std::string& owner)
        {
            if (id == 0) return; // 0 represents unassigned
            auto key = std::make_pair(id, bus);
            auto it = canMap.find(key);
            if (it != canMap.end())
            {
                linterErrors.push_back("CAN ID Collision: ID " + std::to_string(id) + " on bus '" + bus +
                    "' is claimed by both '" + it->second + "' and '" + owner + "'.");
            }
            else
            {
                canMap[key] = owner;
            }
        };

        // Check swerve controllers and encoders
        for (const auto& mod : sidecar.swerve.modules)
        {
            checkCanId(mod.driveCanId, mod.canBus, "Swerve " + mod.name + " Drive");
            checkCanId(mod.steerCanId, mod.canBus, "Swerve " + mod.name + " Steer");
            checkCanId(mod.cancoderId, mod.canBus, "Swerve " + mod.name + " CANcoder");
        }

        // Check mechanism controllers
        for (const auto& mech : sidecar.mechanisms)
        {
            for (const auto& ctrl : mech.controllers)
            {
                checkCanId(ctrl.canId, ctrl.canBus, "Mechanism '" + mech.name + "'");
            }
        }

        // Explicit rollers only: top-level entries plus declared mechanism
        // roller geometry (ResolveDeclaredRollers). Warn on partial
        // declarations and when a flywheel/intake has neither form.
        {
            const DeclaredRollerResolution declared = ResolveDeclaredRollers(sidecar);
            for (const auto& warning : declared.warnings)
                linterWarnings.push_back(warning);
            for (const auto& mech : sidecar.mechanisms)
            {
                if (mech.role != "flywheel" && mech.role != "intake") continue;
                bool hasRoller = false;
                for (const auto& r : declared.rollers)
                    if (r.mechanism == mech.name) hasRoller = true;
                if (!hasRoller)
                    linterWarnings.push_back("Mechanism '" + mech.name + "' (" + mech.role +
                        ") has no explicit roller in sidecar.rollers and no complete declared "
                        "roller geometry (rollerRadius_m/rollerLength_m); no roller contact "
                        "will be simulated.");
            }
        }

        // Recorder motor-unit conversion reads gearRatio/drumRadius_m
        // from here; missing values must be visible before recording.
        for (const auto& mech : sidecar.mechanisms)
        {
            if (!(mech.gearRatio > 0.0))
                linterWarnings.push_back("Mechanism '" + mech.name +
                    "' has no positive gearRatio; BananaSimRecorder motor-rotation "
                    "streams cannot be converted to mechanism SI on the desktop.");
            if (mech.role == "elevator" && !(mech.drumRadiusM > 0.0))
                linterWarnings.push_back("Elevator '" + mech.name +
                    "' has no drumRadius_m (Spool Radius); BananaSimRecorder "
                    "motor-rotation streams cannot be converted to meters.");
        }

        // Check sensor CAN IDs
        for (const auto& sensor : sidecar.sensors)
        {
            checkCanId(sensor.canId, sensor.bus, "Sensor '" + sensor.name + "'");
        }

        // 2. PWM Channel Collisions
        std::map<uint32_t, std::string> pwmMap;
        for (const auto& mech : sidecar.mechanisms)
        {
            if (mech.actuatorType == "servo")
            {
                uint32_t ch = mech.servo.pwmChannel;
                auto it = pwmMap.find(ch);
                if (it != pwmMap.end())
                {
                    linterErrors.push_back("PWM Channel Collision: Channel " + std::to_string(ch) +
                        " is claimed by both '" + it->second + "' and '" + mech.name + "'.");
                }
                else
                {
                    pwmMap[ch] = mech.name;
                }
            }
        }

        // 3. Orphan Joint References & Self-Parenting Check
        for (const auto& mech : sidecar.mechanisms)
        {
            if (!mech.targetJoint.empty())
            {
                const auto* j = manifest.FindJoint(mech.targetJoint);
                if (!j)
                {
                    linterErrors.push_back("Orphan Joint Reference: Mechanism '" + mech.name +
                        "' targets non-existent joint '" + mech.targetJoint + "'.");
                }
                else if (mech.role != "differential" && !mech.parentLink.empty() && mech.parentLink == j->childLink)
                {
                    linterErrors.push_back("Self-Parented Mechanism: Mechanism '" + mech.name +
                        "' cannot attach joint '" + mech.targetJoint + "' to its own child link '" + j->childLink + "'.");
                }
            }

            if (mech.role == "differential")
            {
                if (mech.targetJoints.size() < 2 || mech.targetJoints[0].empty() || mech.targetJoints[1].empty())
                {
                    linterErrors.push_back("Differential Wrist '" + mech.name +
                        "' requires both targetJoints[0] (pitch) and targetJoints[1] (roll) to be specified.");
                }
                else
                {
                    const auto* pj = manifest.FindJoint(mech.targetJoints[0]);
                    const auto* rj = manifest.FindJoint(mech.targetJoints[1]);
                    if (!pj)
                    {
                        linterErrors.push_back("Differential Wrist '" + mech.name +
                            "' references missing pitchJoint '" + mech.targetJoints[0] + "'.");
                    }
                    if (!rj)
                    {
                        linterErrors.push_back("Differential Wrist '" + mech.name +
                            "' references missing rollJoint '" + mech.targetJoints[1] + "'.");
                    }

                    // Differentials strictly require two revolute joints
                    if (pj && pj->type != "revolute" && pj->type != "continuous")
                    {
                        linterErrors.push_back("Differential Wrist '" + mech.name +
                            "' pitchJoint '" + pj->name + "' must be revolute (got " + pj->type + ").");
                    }
                    if (rj && rj->type != "revolute" && rj->type != "continuous")
                    {
                        linterErrors.push_back("Differential Wrist '" + mech.name +
                            "' rollJoint '" + rj->name + "' must be revolute (got " + rj->type + ").");
                    }
                }
            }
        }

        // 4. Missing Joint Limits (Warning)
        for (const auto& mech : sidecar.mechanisms)
        {
            if (mech.role == "arm" || mech.role == "elevator" || mech.role == "wrist")
            {
                const auto* j = manifest.FindJoint(mech.targetJoint);
                if (j)
                {
                    auto eff = sidecar.GetEffectiveLimits(mech.targetJoint, manifest);
                    if (!eff.hasLimits)
                    {
                        linterWarnings.push_back("Joint '" + j->name +
                            "' targeted by mechanism '" + mech.name + "' has no physical limits configured in CAD or sidecar overrides.");
                    }
                }
            }
            else if (mech.role == "differential" && mech.targetJoints.size() >= 2)
            {
                for (size_t i = 0; i < 2; ++i)
                {
                    const auto& jName = mech.targetJoints[i];
                    if (!jName.empty() && manifest.FindJoint(jName))
                    {
                        auto eff = sidecar.GetEffectiveLimits(jName, manifest);
                        if (!eff.hasLimits)
                        {
                            linterWarnings.push_back("Joint '" + jName +
                                "' (output " + (i == 0 ? "A/pitch" : "B/roll") + ") targeted by differential '" +
                                mech.name + "' has no physical limits configured in CAD or sidecar overrides.");
                        }
                    }
                }
            }
        }

        // 4b. Joint Overrides Validation (Limits, Parenting, & Origins)
        for (const auto& [jointName, ov] : sidecar.jointOverrides)
        {
            const auto* jDef = manifest.FindJoint(jointName);
            if (!jDef)
            {
                linterErrors.push_back("Orphan Joint Override: Joint '" + jointName +
                    "' referenced in jointOverrides does not exist in CAD manifest.");
            }
            else
            {
                if (ov.hasLimitOverride && ov.hasLimits && ov.lower > ov.upper)
                {
                    linterErrors.push_back("Joint Limits Error: Joint '" + jointName +
                        "' lower limit (" + std::to_string(ov.lower) + ") cannot be greater than upper limit (" +
                        std::to_string(ov.upper) + ").");
                }
                if (!ov.parentLink.empty())
                {
                    if (!manifest.FindLink(ov.parentLink))
                    {
                        linterErrors.push_back("Joint Parent Override Error: Joint '" + jointName +
                            "' references missing parentLink '" + ov.parentLink + "'.");
                    }
                    else if (ov.parentLink == jDef->childLink)
                    {
                        linterErrors.push_back("Joint Parent Override Error: Joint '" + jointName +
                            "' parentLink cannot equal childLink '" + jDef->childLink + "'.");
                    }
                }
            }
        }

        // 5. High Stator Current Warning (> 400A aggregate)
        double totalStatorLimitA = 0.0;
        totalStatorLimitA += (sidecar.swerve.driveStatorLimitA * 4.0);
        totalStatorLimitA += (sidecar.swerve.steerStatorLimitA * 4.0);
        for (const auto& mech : sidecar.mechanisms)
        {
            totalStatorLimitA += (mech.statorCurrentLimitA * std::max<size_t>(1, mech.controllers.size()));
        }

        if (totalStatorLimitA > 400.0)
        {
            linterWarnings.push_back("Aggregate stator current limits exceed 400 A (configured " +
                std::to_string(static_cast<int>(totalStatorLimitA)) + " A). Tune supply/stator limits to prevent brownout.");
        }

        // 6. Mass Reconciliation Target Link Validation
        if (sidecar.massReconciliation.enabled && sidecar.massReconciliation.unmodeledBallast.massKg > 0.0)
        {
            const auto& target = sidecar.massReconciliation.unmodeledBallast.targetLink;
            if (!target.empty() && !manifest.FindLink(target))
            {
                linterErrors.push_back("Mass Reconciliation unmodeledBallast references missing targetLink '" + target + "'.");
            }
        }

        // 7. Mechanical Couplings Validation
        for (const auto& coup : sidecar.couplings)
        {
            if (coup.type == "power_coupling")
            {
                if (coup.powerCoupling.masterJoint.empty())
                {
                    linterErrors.push_back("Power Coupling '" + coup.name + "' has no masterJoint specified.");
                }
                else if (!manifest.FindJoint(coup.powerCoupling.masterJoint))
                {
                    linterErrors.push_back("Power Coupling '" + coup.name + "' references missing masterJoint '" +
                        coup.powerCoupling.masterJoint + "'.");
                }

                if (coup.powerCoupling.slaveJoint.empty())
                {
                    linterErrors.push_back("Power Coupling '" + coup.name + "' has no slaveJoint specified.");
                }
                else if (!manifest.FindJoint(coup.powerCoupling.slaveJoint))
                {
                    linterErrors.push_back("Power Coupling '" + coup.name + "' references missing slaveJoint '" +
                        coup.powerCoupling.slaveJoint + "'.");
                }

                if (!coup.powerCoupling.masterJoint.empty() && coup.powerCoupling.masterJoint == coup.powerCoupling.slaveJoint)
                {
                    linterErrors.push_back("Power Coupling '" + coup.name + "' cannot couple joint '" +
                        coup.powerCoupling.masterJoint + "' to itself.");
                }
            }
            else if (coup.type == "elevator_cascade")
            {
                if (coup.cascadeStages.empty())
                {
                    linterWarnings.push_back("Elevator Cascade Coupling '" + coup.name + "' has no stages defined.");
                }
                for (size_t s = 0; s < coup.cascadeStages.size(); ++s)
                {
                    const auto& stage = coup.cascadeStages[s];
                    if (stage.joint.empty())
                    {
                        linterErrors.push_back("Elevator Cascade Coupling '" + coup.name + "' stage " +
                            std::to_string(s + 1) + " has no joint specified.");
                    }
                    else
                    {
                        const auto* j = manifest.FindJoint(stage.joint);
                        if (!j)
                        {
                            linterErrors.push_back("Elevator Cascade Coupling '" + coup.name + "' stage " +
                                std::to_string(s + 1) + " references missing joint '" + stage.joint + "'.");
                        }
                        else if (j->type != "prismatic")
                        {
                            linterErrors.push_back("Elevator Cascade Coupling '" + coup.name + "' stage joint '" +
                                stage.joint + "' must be prismatic (got " + j->type + ").");
                        }
                    }
                }
            }
            else if (coup.type == "four_bar_loop")
            {
                if (!coup.fourBar.crankJoint.empty() && !manifest.FindJoint(coup.fourBar.crankJoint))
                {
                    linterErrors.push_back("Four-Bar Coupling '" + coup.name + "' references missing crankJoint '" +
                        coup.fourBar.crankJoint + "'.");
                }
                if (!coup.fourBar.couplerJoint.empty() && !manifest.FindJoint(coup.fourBar.couplerJoint))
                {
                    linterErrors.push_back("Four-Bar Coupling '" + coup.name + "' references missing couplerJoint '" +
                        coup.fourBar.couplerJoint + "'.");
                }
                if (!coup.fourBar.followerJoint.empty() && !manifest.FindJoint(coup.fourBar.followerJoint))
                {
                    linterErrors.push_back("Four-Bar Coupling '" + coup.name + "' references missing followerJoint '" +
                        coup.fourBar.followerJoint + "'.");
                }
                if (!coup.fourBar.closureParentLink.empty() && !manifest.FindLink(coup.fourBar.closureParentLink))
                {
                    linterErrors.push_back("Four-Bar Coupling '" + coup.name + "' references missing closureParentLink '" +
                        coup.fourBar.closureParentLink + "'.");
                }
                if (!coup.fourBar.closureChildLink.empty() && !manifest.FindLink(coup.fourBar.closureChildLink))
                {
                    linterErrors.push_back("Four-Bar Coupling '" + coup.name + "' references missing closureChildLink '" +
                        coup.fourBar.closureChildLink + "'.");
                }
            }
        }

        // 8. Sensor Suite Validation
        std::map<uint32_t, std::string> dioMap;
        std::map<uint32_t, std::string> analogMap;
        std::map<std::string, std::string> i2cMap;

        std::set<uint32_t> activeControllerCanIds;
        for (const auto& mod : sidecar.swerve.modules)
        {
            if (mod.driveCanId > 0) activeControllerCanIds.insert(mod.driveCanId);
            if (mod.steerCanId > 0) activeControllerCanIds.insert(mod.steerCanId);
        }
        for (const auto& mech : sidecar.mechanisms)
        {
            for (const auto& ctrl : mech.controllers)
            {
                if (ctrl.canId > 0) activeControllerCanIds.insert(ctrl.canId);
            }
        }

        for (const auto& sensor : sidecar.sensors)
        {
            // Orphan Target Joint check
            if (!sensor.targetJoint.empty() && !manifest.FindJoint(sensor.targetJoint))
            {
                linterErrors.push_back("Orphan Joint Reference: Sensor '" + sensor.name +
                    "' targets non-existent joint '" + sensor.targetJoint + "'.");
            }

            // Orphan Parent Link check
            if (!sensor.parentLink.empty() && !manifest.FindLink(sensor.parentLink))
            {
                linterErrors.push_back("Orphan Link Reference: Sensor '" + sensor.name +
                    "' targets non-existent parent link '" + sensor.parentLink + "'.");
            }

            bool isRevI2C = (sensor.type == "rev_through_bore" && (sensor.bus == "i2c_onboard" || sensor.bus == "i2c_mxp"));

            // DIO Channel Validation
            bool checkPrimaryDio = false;
            if (sensor.type == "beam_break" ||
                (sensor.type == "limit_switch" && sensor.attachToControllerCanId == 0) ||
                (sensor.type == "rev_through_bore" && sensor.attachToControllerCanId == 0 && !isRevI2C) ||
                (sensor.type == "andymark_lidar3" && sensor.bus == "dio_pwm"))
            {
                checkPrimaryDio = true;
            }

            if (checkPrimaryDio)
            {
                if (sensor.dioChannel > 31)
                {
                    linterErrors.push_back("DIO Channel Out of Range: Sensor '" + sensor.name +
                        "' specifies DIO channel " + std::to_string(sensor.dioChannel) + " (valid [0..31]).");
                }
                else
                {
                    auto it = dioMap.find(sensor.dioChannel);
                    if (it != dioMap.end())
                    {
                        linterErrors.push_back("DIO Channel Collision: Channel " + std::to_string(sensor.dioChannel) +
                            " is claimed by both '" + it->second + "' and '" + sensor.name + "'.");
                    }
                    else
                    {
                        dioMap[sensor.dioChannel] = sensor.name;
                    }
                }
            }

            // REV Through Bore Secondary DIO (Quadrature Channel B)
            if (sensor.type == "rev_through_bore" && sensor.attachToControllerCanId == 0 && !isRevI2C)
            {
                bool isQuad = (sensor.customStringParams.count("encoderMode") && sensor.customStringParams.at("encoderMode") == "quadrature");
                if (isQuad)
                {
                    if (sensor.secondaryDioChannel > 31)
                    {
                        linterErrors.push_back("DIO Channel Out of Range: REV Through Bore '" + sensor.name +
                            "' specifies Channel B DIO " + std::to_string(sensor.secondaryDioChannel) + " (valid [0..31]).");
                    }
                    else if (sensor.secondaryDioChannel == sensor.dioChannel)
                    {
                        linterErrors.push_back("DIO Channel Collision: REV Through Bore '" + sensor.name +
                            "' Channel A and Channel B cannot share the same DIO channel (" + std::to_string(sensor.dioChannel) + ").");
                    }
                    else
                    {
                        auto it = dioMap.find(sensor.secondaryDioChannel);
                        if (it != dioMap.end())
                        {
                            linterErrors.push_back("DIO Channel Collision: Channel " + std::to_string(sensor.secondaryDioChannel) +
                                " is claimed by both '" + it->second + "' and '" + sensor.name + " (Channel B)'.");
                        }
                        else
                        {
                            dioMap[sensor.secondaryDioChannel] = sensor.name + " (Channel B)";
                        }
                    }
                }
            }

            // I2C Address Validation (Color sensor, LIDAR-3 I2C, REV Through Bore I2C)
            if (sensor.bus == "i2c_onboard" || sensor.bus == "i2c_mxp" || sensor.type == "color_sensor" || isRevI2C)
            {
                if (sensor.i2cAddress == 0 || sensor.i2cAddress > 127)
                {
                    linterErrors.push_back("I2C Address Out of Range: Sensor '" + sensor.name +
                        "' specifies invalid 7-bit I2C address " + std::to_string(sensor.i2cAddress) + " (valid [1..127]).");
                }
                else
                {
                    std::string effectiveBus = (sensor.bus == "i2c_mxp") ? "i2c_mxp" : "i2c_onboard";
                    std::string busKey = effectiveBus + ":" + std::to_string(sensor.i2cAddress);
                    auto it = i2cMap.find(busKey);
                    if (it != i2cMap.end())
                    {
                        linterErrors.push_back("I2C Address Collision: Address 0x" + std::to_string(sensor.i2cAddress) +
                            " on bus '" + effectiveBus + "' is claimed by both '" + it->second + "' and '" + sensor.name + "'.");
                    }
                    else
                    {
                        i2cMap[busKey] = sensor.name;
                    }
                }
            }

            // Limit switch & REV Through Bore hardware-attached controller validation
            if (sensor.type == "limit_switch" && sensor.attachToControllerCanId > 0)
            {
                if (activeControllerCanIds.find(sensor.attachToControllerCanId) == activeControllerCanIds.end())
                {
                    linterWarnings.push_back("Limit Switch '" + sensor.name +
                        "' is attached to motor controller CAN ID " + std::to_string(sensor.attachToControllerCanId) +
                        ", which is not assigned to any swerve module or mechanism.");
                }
            }
            else if (sensor.type == "rev_through_bore" && sensor.attachToControllerCanId > 0)
            {
                if (activeControllerCanIds.find(sensor.attachToControllerCanId) == activeControllerCanIds.end())
                {
                    linterWarnings.push_back("REV Through Bore Encoder '" + sensor.name +
                        "' is attached to SPARK data port CAN ID " + std::to_string(sensor.attachToControllerCanId) +
                        ", which is not assigned to any swerve module or mechanism.");
                }
            }

            // LIDAR Range Validation
            if ((sensor.type == "andymark_lidar3" || sensor.type == "laser_can") && sensor.triggerMax > 0.0)
            {
                if (sensor.triggerMin >= sensor.triggerMax)
                {
                    linterErrors.push_back("LIDAR Range Error: Sensor '" + sensor.name + "' Min Range (" +
                        std::to_string(sensor.triggerMin) + " m) must be strictly less than Max Range (" +
                        std::to_string(sensor.triggerMax) + " m).");
                }
            }

            // Analog Channel Validation
            if (sensor.type == "analog_input" || sensor.bus == "analog")
            {
                if (sensor.analogChannel > 7)
                {
                    linterErrors.push_back("Analog Channel Out of Range: Sensor '" + sensor.name +
                        "' specifies analog channel " + std::to_string(sensor.analogChannel) + " (valid [0..7]).");
                }
                else
                {
                    auto it = analogMap.find(sensor.analogChannel);
                    if (it != analogMap.end())
                    {
                        linterErrors.push_back("Analog Channel Collision: Channel " + std::to_string(sensor.analogChannel) +
                            " is claimed by both '" + it->second + "' and '" + sensor.name + "'.");
                    }
                    else
                    {
                        analogMap[sensor.analogChannel] = sensor.name;
                    }
                }
            }

            // Rotary encoder joint type checks
            if ((sensor.type == "cancoder" || sensor.type == "rev_through_bore") && !sensor.targetJoint.empty())
            {
                const auto* j = manifest.FindJoint(sensor.targetJoint);
                if (j && j->type == "prismatic")
                {
                    std::string label = (sensor.type == "cancoder") ? "CANcoder '" : "REV Through Bore Encoder '";
                    linterWarnings.push_back(label + sensor.name +
                        "' is bound to prismatic joint '" + sensor.targetJoint + "'. Rotary encoders measure angular revolute motion.");
                }
            }
        }

        // 9. Bumper Configuration Validation
        if (sidecar.bumpers.enabled)
        {
            if (!sidecar.bumpers.targetLink.empty() && !manifest.FindLink(sidecar.bumpers.targetLink))
            {
                linterErrors.push_back("Bumper Target Link Error: targetLink '" +
                    sidecar.bumpers.targetLink + "' does not exist in CAD manifest.");
            }

            if (sidecar.bumpers.lengthM <= 0.0 || sidecar.bumpers.widthM <= 0.0 || sidecar.bumpers.heightM <= 0.0)
            {
                linterErrors.push_back("Bumper Dimensions Error: Length, width, and height must be strictly positive.");
            }

            if (sidecar.bumpers.shape == "perimeter" || sidecar.bumpers.shape == "u_shape" ||
                sidecar.bumpers.shape == "u_shape_front" || sidecar.bumpers.shape == "u_shape_rear" ||
                sidecar.bumpers.shape == "u_shape_back")
            {
                if (sidecar.bumpers.thicknessM <= 0.0 ||
                    sidecar.bumpers.thicknessM * 2.0 >= sidecar.bumpers.lengthM ||
                    sidecar.bumpers.thicknessM * 2.0 >= sidecar.bumpers.widthM)
                {
                    linterErrors.push_back("Bumper Thickness Error: Wall thickness must be positive and less than half of outer bumper dimensions.");
                }
            }

            if ((sidecar.bumpers.shape == "u_shape" || sidecar.bumpers.shape == "u_shape_front" ||
                 sidecar.bumpers.shape == "u_shape_rear" || sidecar.bumpers.shape == "u_shape_back") &&
                sidecar.bumpers.cutoutWidthM <= 0.0)
            {
                linterWarnings.push_back("Bumper Cutout Warning: Cutout width is zero or negative.");
            }

            if (sidecar.bumpers.massKg > 6.804) // > 15 lbs
            {
                linterWarnings.push_back("Bumper Rule Warning: Bumper mass exceeds standard FRC 15 lb limit (" +
                    std::to_string(static_cast<int>(sidecar.bumpers.massKg * 2.20462)) + " lbs).");
            }
            if (sidecar.bumpers.heightM < 0.10)
            {
                linterWarnings.push_back("Bumper Rule Warning: Bumper height (" +
                    std::to_string(static_cast<int>(sidecar.bumpers.heightM * 39.3701)) + " in) is less than standard FRC 5-inch requirement.");
            }
        }

        // 9b. Collision mode override sanity: custom_proxy/manual drops
        // every manifest collider, so with no extra colliders the link
        // has no collision at all (virtual bumpers aside).
        for (const auto& co : sidecar.collisionOverrides)
        {
            if (!Robot::Schema::CollisionModeUsesManifestColliders(co.mode) &&
                Robot::Schema::CollisionModeUsesExtraColliders(co.mode) &&
                co.extra.empty())
            {
                linterWarnings.push_back("Collision Mode Warning: link '" + co.link +
                    "' is '" + co.mode + "' with no custom extra colliders, so it has no collision. "
                    "Add extra colliders or switch back to auto_hulls.");
            }
        }

        // 10. Net / flexible cover validation (same rules as loader/assembler)
        for (size_t i = 0; i < sidecar.nets.size(); ++i)
        {
            Robot::Schema::ValidateNetConfig(sidecar.nets[i], manifest, linterErrors);
            for (size_t j = i + 1; j < sidecar.nets.size(); ++j)
            {
                if (!sidecar.nets[i].name.empty() &&
                    sidecar.nets[i].name == sidecar.nets[j].name)
                {
                    linterErrors.push_back("Duplicate net name: '" + sidecar.nets[i].name + "'");
                }
            }
        }

        // 11. Cameras & Vision validation + SystemCore CM5 & Rolling-Shutter warnings
        Robot::Schema::ValidateCameraConfigs(sidecar.cameras, manifest, linterErrors);

        int activeSystemCoreCount = 0;
        for (const auto& cam : sidecar.cameras)
        {
            if (cam.cameraKind == "systemcore_usb")
            {
                linterWarnings.push_back(
                    "Camera '" + cam.name + "': SystemCore USB-as-Limelight runs vision pipelines on the SystemCore CM5 CPU; "
                    "not recommended for heavy workloads—consider dedicated Limelight hardware.");
                if (cam.enabled)
                {
                    ++activeSystemCoreCount;
                }
            }

            if (cam.optics.shutterMode == "rolling" && cam.enabled)
            {
                bool hasAprilTag = false;
                for (const auto& pipe : cam.pipelines)
                {
                    if (pipe.type == "apriltag") { hasAprilTag = true; break; }
                }
                const bool zeroCalib = (cam.intrinsics.fx <= 0.0)
                    || (std::abs(cam.intrinsics.k1) < 1e-9 && std::abs(cam.intrinsics.k2) < 1e-9 && std::abs(cam.intrinsics.k3) < 1e-9);
                if (hasAprilTag && zeroCalib)
                {
                    linterWarnings.push_back(
                        "Camera '" + cam.name + "': Rolling-shutter camera running an 'apriltag' pipeline without calibration intrinsics/distortion.");
                }
            }

            for (const auto& pipe : cam.pipelines)
            {
                if ((pipe.type == "detector" || pipe.type == "classifier") && !pipe.modelPath.empty())
                {
                    std::error_code ec;
                    if (!std::filesystem::exists(pipe.modelPath, ec))
                    {
                        linterWarnings.push_back(
                            "Camera '" + cam.name + "' pipeline " + std::to_string(pipe.index)
                            + ": ONNX model file '" + pipe.modelPath + "' was not found on disk (runtime will fall back to HSV+circularity).");
                    }
                }
            }
        }
        if (activeSystemCoreCount >= 2)
        {
            linterWarnings.push_back(
                "SystemCore CM5 CPU Budget Warning: " + std::to_string(activeSystemCoreCount)
                + " simultaneous systemcore_usb vision pipelines are enabled; simulated CPU latency (tl) inflation and FPS throttling will occur.");
        }
    }

    std::string ConfiguratorState::ResolveRobotPath(const std::string& inputPath)
    {
        if (inputPath.empty()) return "";

        std::error_code ec;

        // 1. Direct check
        std::filesystem::path p(inputPath);
        if (std::filesystem::exists(p, ec) && std::filesystem::is_directory(p, ec))
        {
            auto c = std::filesystem::canonical(p, ec);
            if (!ec) return c.string();
            auto a = std::filesystem::absolute(p, ec);
            if (!ec) return a.string();
            return p.string();
        }

        // 2. Try relative from parent directories
        std::filesystem::path p1 = std::filesystem::path("..") / inputPath;
        if (std::filesystem::exists(p1, ec) && std::filesystem::is_directory(p1, ec))
        {
            auto c = std::filesystem::canonical(p1, ec);
            if (!ec) return c.string();
            return p1.string();
        }

        std::filesystem::path p2 = std::filesystem::path("../..") / inputPath;
        if (std::filesystem::exists(p2, ec) && std::filesystem::is_directory(p2, ec))
        {
            auto c = std::filesystem::canonical(p2, ec);
            if (!ec) return c.string();
            return p2.string();
        }

        // 3. Strip leading relative prefixes (../ or ..\) and search known robot directories
        std::string stripped = inputPath;
        while (stripped.rfind("../", 0) == 0 || stripped.rfind("..\\", 0) == 0)
        {
            stripped = stripped.substr(3);
        }

        if (!stripped.empty())
        {
            std::filesystem::path ps(stripped);
            if (std::filesystem::exists(ps, ec) && std::filesystem::is_directory(ps, ec))
            {
                auto c = std::filesystem::canonical(ps, ec);
                if (!ec) return c.string();
            }

            std::vector<std::string> searchPrefixes = {
                "FRCBananaSim/Resources/Robots",
                "../FRCBananaSim/Resources/Robots",
                "../../FRCBananaSim/Resources/Robots",
                "Resources/Robots"
            };
            std::string folderName = ps.filename().string();
            for (const auto& prefix : searchPrefixes)
            {
                std::filesystem::path candidate = std::filesystem::path(prefix) / folderName;
                if (std::filesystem::exists(candidate, ec) && std::filesystem::is_directory(candidate, ec))
                {
                    auto c = std::filesystem::canonical(candidate, ec);
                    if (!ec) return c.string();
                    return candidate.string();
                }
            }
        }

        return inputPath;
    }

    bool ConfiguratorState::ArePathsEquivalent(const std::string& a, const std::string& b)
    {
        if (a.empty() && b.empty()) return true;
        if (a.empty() || b.empty()) return false;
        if (a == b) return true;

        // Fast path: normalize slashes, strip trailing slashes, and compare case-insensitively
        std::string na = a;
        std::string nb = b;
        for (char& c : na) if (c == '\\') c = '/';
        for (char& c : nb) if (c == '\\') c = '/';
        while (!na.empty() && na.back() == '/') na.pop_back();
        while (!nb.empty() && nb.back() == '/') nb.pop_back();

#ifdef _WIN32
        if (_stricmp(na.c_str(), nb.c_str()) == 0) return true;
#else
        if (na == nb) return true;
#endif

        std::string resA = ResolveRobotPath(na);
        std::string resB = ResolveRobotPath(nb);
        if (!resA.empty() && !resB.empty())
        {
            std::string nresA = resA;
            std::string nresB = resB;
            for (char& c : nresA) if (c == '\\') c = '/';
            for (char& c : nresB) if (c == '\\') c = '/';
            while (!nresA.empty() && nresA.back() == '/') nresA.pop_back();
            while (!nresB.empty() && nresB.back() == '/') nresB.pop_back();

#ifdef _WIN32
            if (_stricmp(nresA.c_str(), nresB.c_str()) == 0) return true;
#else
            if (nresA == nresB) return true;
#endif

            std::error_code ec;
            if (std::filesystem::exists(resA, ec) && std::filesystem::exists(resB, ec))
            {
                if (std::filesystem::equivalent(resA, resB, ec)) return true;
            }
        }

        // Compare folder leaf names if both are robot folders in Resources/Robots
        std::filesystem::path pa(na);
        std::filesystem::path pb(nb);
        std::string stemA = pa.filename().string();
        std::string stemB = pb.filename().string();
        if (!stemA.empty() && !stemB.empty())
        {
#ifdef _WIN32
            if (_stricmp(stemA.c_str(), stemB.c_str()) == 0)
#else
            if (stemA == stemB)
#endif
            {
                bool isRobA = (na.find("Robots/") != std::string::npos || na.find("Robots\\") != std::string::npos);
                bool isRobB = (nb.find("Robots/") != std::string::npos || nb.find("Robots\\") != std::string::npos);
                if (isRobA && isRobB)
                {
                    return true;
                }
            }
        }

        return false;
    }

    std::string ConfiguratorState::ResolveSettingsPath(const std::string& customPath)
    {
        if (!customPath.empty())
        {
            return customPath;
        }

        if (std::filesystem::exists("FRCBananaSim/Resources/Config"))
        {
            return "FRCBananaSim/Resources/Config/configurator_settings.json";
        }
        else if (std::filesystem::exists("../FRCBananaSim/Resources/Config"))
        {
            return "../FRCBananaSim/Resources/Config/configurator_settings.json";
        }
        else if (std::filesystem::exists("../../FRCBananaSim/Resources/Config"))
        {
            return "../../FRCBananaSim/Resources/Config/configurator_settings.json";
        }
        return "configurator_settings.json";
    }

    std::vector<std::string> ConfiguratorState::GetRecentRobots(const std::string& settingsFilePath)
    {
        std::vector<std::string> recents;
        std::string configPath = ResolveSettingsPath(settingsFilePath);

        if (!std::filesystem::exists(configPath))
        {
            return recents;
        }

        try
        {
            std::ifstream f(configPath);
            if (f.is_open())
            {
                nlohmann::json j;
                f >> j;

                if (j.contains("recentRobots") && j["recentRobots"].is_array())
                {
                    for (const auto& item : j["recentRobots"])
                    {
                        if (item.is_string())
                        {
                            std::string path = item.get<std::string>();
                            if (!path.empty())
                            {
                                std::string resolved = ResolveRobotPath(path);
                                bool duplicate = false;
                                for (const auto& existing : recents)
                                {
                                    if (ArePathsEquivalent(existing, resolved))
                                    {
                                        duplicate = true;
                                        break;
                                    }
                                }
                                if (!duplicate)
                                {
                                    recents.push_back(resolved);
                                }
                                if (recents.size() >= 3)
                                {
                                    break;
                                }
                            }
                        }
                    }
                }

                // If recentRobots wasn't populated or was empty, check lastRobotPath as fallback
                if (recents.empty() && j.contains("lastRobotPath") && j["lastRobotPath"].is_string())
                {
                    std::string lastPath = j["lastRobotPath"].get<std::string>();
                    if (!lastPath.empty())
                    {
                        recents.push_back(ResolveRobotPath(lastPath));
                    }
                }
            }
        }
        catch (...) {}

        return recents;
    }

    void ConfiguratorState::AddRecentRobot(const std::string& folderPath, const std::string& settingsFilePath)
    {
        if (folderPath.empty())
        {
            return;
        }

        std::string resolvedPath = ResolveRobotPath(folderPath);
        if (resolvedPath.empty()) resolvedPath = folderPath;

        std::string configPath = ResolveSettingsPath(settingsFilePath);

        // Load existing recents
        std::vector<std::string> current = GetRecentRobots(configPath);

        // Build updated list with folderPath at index 0 (max 3 items)
        std::vector<std::string> updated;
        updated.push_back(resolvedPath);

        for (const auto& p : current)
        {
            if (!ArePathsEquivalent(p, resolvedPath))
            {
                updated.push_back(p);
            }
            if (updated.size() >= 3)
            {
                break;
            }
        }

        // Save back to JSON
        try
        {
            nlohmann::json j;
            if (std::filesystem::exists(configPath))
            {
                std::ifstream f(configPath);
                if (f.is_open())
                {
                    f >> j;
                }
            }

            j["recentRobots"] = updated;
            j["lastRobotPath"] = resolvedPath;

            std::ofstream f(configPath);
            if (f.is_open())
            {
                f << j.dump(2);
            }
        }
        catch (...) {}
    }
}
