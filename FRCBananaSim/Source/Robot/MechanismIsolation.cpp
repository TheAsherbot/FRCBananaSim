/**
 * @file MechanismIsolation.cpp
 * @brief Extracts an isolated RobotManifest and RobotSidecar subset for testing 1..N mechanisms independently.
 */

#include "Robot/MechanismIsolation.h"

#include <algorithm>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace FRCBananaSim::Robot
{
    namespace
    {
        bool IsImuSensorType(const std::string& type)
        {
            return type == "imu_pigeon2" || type == "imu_navx";
        }
    }

    bool BuildIsolatedManifestAndSidecar(
        const Schema::RobotManifest& fullManifest,
        const Schema::RobotSidecar& fullSidecar,
        const MechanismIsolationOptions& options,
        Schema::RobotManifest& outManifest,
        Schema::RobotSidecar& outSidecar,
        MechanismIsolationReport& outReport)
    {
        outManifest = Schema::RobotManifest{};
        outSidecar = Schema::RobotSidecar{};
        outReport = MechanismIsolationReport{};

        if (fullManifest.links.empty())
        {
            outReport.errorMessage = "Manifest defines no links.";
            return false;
        }

        if (options.selectedMechanisms.empty() && options.extraIncludedLinks.empty())
        {
            outReport.errorMessage = "Select at least one mechanism (or link) to isolate.";
            return false;
        }

        // Identify root link
        std::string rootLinkName = fullManifest.links.front().name;
        if (const auto* rootPtr = fullManifest.GetRootLink())
        {
            rootLinkName = rootPtr->name;
        }

        std::unordered_set<std::string> includedMechs;
        std::unordered_set<std::string> includedJoints;
        std::unordered_set<std::string> includedLinks;
        std::unordered_set<std::string> mechOwnedLinks;

        includedLinks.insert(rootLinkName);

        for (const auto& extraLink : options.extraIncludedLinks)
        {
            if (fullManifest.FindLink(extraLink))
            {
                includedLinks.insert(extraLink);
                mechOwnedLinks.insert(extraLink);
            }
        }

        // Seed from explicitly selected mechanisms
        for (const auto& selName : options.selectedMechanisms)
        {
            const auto* mech = fullSidecar.FindMechanism(selName);
            if (!mech)
            {
                outReport.errorMessage = "Selected mechanism '" + selName + "' not found in sidecar.";
                return false;
            }
            includedMechs.insert(mech->name);
        }

        auto addMechRefs = [&](const Schema::MechanismConfig& mech)
        {
            if (!mech.targetJoint.empty())
            {
                includedJoints.insert(mech.targetJoint);
                if (const auto* j = fullManifest.FindJoint(mech.targetJoint))
                {
                    const std::string effParent = fullSidecar.GetEffectiveJointParent(j->name, fullManifest);
                    if (!effParent.empty()) includedLinks.insert(effParent);
                    if (!j->childLink.empty())
                    {
                        includedLinks.insert(j->childLink);
                        mechOwnedLinks.insert(j->childLink);
                    }
                }
            }
            for (const auto& tj : mech.targetJoints)
            {
                if (tj.empty()) continue;
                includedJoints.insert(tj);
                if (const auto* j = fullManifest.FindJoint(tj))
                {
                    const std::string effParent = fullSidecar.GetEffectiveJointParent(j->name, fullManifest);
                    if (!effParent.empty()) includedLinks.insert(effParent);
                    if (!j->childLink.empty())
                    {
                        includedLinks.insert(j->childLink);
                        mechOwnedLinks.insert(j->childLink);
                    }
                }
            }
            if (!mech.parentLink.empty())
            {
                includedLinks.insert(mech.parentLink);
                if (mech.parentLink != rootLinkName)
                {
                    mechOwnedLinks.insert(mech.parentLink);
                }
            }
            if (!mech.visualLink.empty())
            {
                includedLinks.insert(mech.visualLink);
                mechOwnedLinks.insert(mech.visualLink);
            }
        };

        for (const auto& mech : fullSidecar.mechanisms)
        {
            if (includedMechs.count(mech.name))
            {
                addMechRefs(mech);
            }
        }

        // Helper: check if a mechanism uses a given joint
        auto mechTargetsJoint = [](const Schema::MechanismConfig& mech, const std::string& jointName) -> bool
        {
            if (mech.targetJoint == jointName) return true;
            return std::find(mech.targetJoints.begin(), mech.targetJoints.end(), jointName) != mech.targetJoints.end();
        };

        // Transitive expansion across couplings and child-link mechanisms
        if (options.includeCoupledAndChildMechanisms)
        {
            bool changed = true;
            while (changed)
            {
                changed = false;
                const size_t prevMechs = includedMechs.size();
                const size_t prevJoints = includedJoints.size();
                const size_t prevLinks = includedLinks.size();

                // 1. Couplings
                for (const auto& coup : fullSidecar.couplings)
                {
                    if (coup.type == "power_coupling")
                    {
                        if (includedJoints.count(coup.powerCoupling.masterJoint) ||
                            includedJoints.count(coup.powerCoupling.slaveJoint))
                        {
                            if (!coup.powerCoupling.masterJoint.empty()) includedJoints.insert(coup.powerCoupling.masterJoint);
                            if (!coup.powerCoupling.slaveJoint.empty()) includedJoints.insert(coup.powerCoupling.slaveJoint);
                        }
                    }
                    else if (coup.type == "elevator_cascade")
                    {
                        bool anyHit = false;
                        for (const auto& st : coup.cascadeStages)
                        {
                            if (includedJoints.count(st.joint)) { anyHit = true; break; }
                        }
                        if (anyHit)
                        {
                            for (const auto& st : coup.cascadeStages)
                            {
                                if (!st.joint.empty()) includedJoints.insert(st.joint);
                            }
                        }
                    }
                    else if (coup.type == "four_bar_loop")
                    {
                        if (includedJoints.count(coup.fourBar.crankJoint) ||
                            includedJoints.count(coup.fourBar.couplerJoint) ||
                            includedJoints.count(coup.fourBar.followerJoint))
                        {
                            if (!coup.fourBar.crankJoint.empty()) includedJoints.insert(coup.fourBar.crankJoint);
                            if (!coup.fourBar.couplerJoint.empty()) includedJoints.insert(coup.fourBar.couplerJoint);
                            if (!coup.fourBar.followerJoint.empty()) includedJoints.insert(coup.fourBar.followerJoint);
                            if (!coup.fourBar.closureParentLink.empty()) includedLinks.insert(coup.fourBar.closureParentLink);
                            if (!coup.fourBar.closureChildLink.empty())
                            {
                                includedLinks.insert(coup.fourBar.closureChildLink);
                                mechOwnedLinks.insert(coup.fourBar.closureChildLink);
                            }
                        }
                    }
                }

                // 2. Child joints hanging off any non-root included link
                for (const auto& j : fullManifest.joints)
                {
                    const std::string effParent = fullSidecar.GetEffectiveJointParent(j.name, fullManifest);
                    if (includedJoints.count(j.name))
                    {
                        if (!effParent.empty()) includedLinks.insert(effParent);
                        if (!j.childLink.empty())
                        {
                            includedLinks.insert(j.childLink);
                            mechOwnedLinks.insert(j.childLink);
                        }
                    }
                    else if (!effParent.empty() && effParent != rootLinkName && mechOwnedLinks.count(effParent))
                    {
                        includedJoints.insert(j.name);
                        if (!j.childLink.empty())
                        {
                            includedLinks.insert(j.childLink);
                            mechOwnedLinks.insert(j.childLink);
                        }
                    }
                }

                // 3. Mechanisms targeting any included joint or mounted on a non-root mechanism-owned link
                for (const auto& mech : fullSidecar.mechanisms)
                {
                    if (includedMechs.count(mech.name)) continue;
                    bool shouldInclude = false;
                    if (!mech.targetJoint.empty() && includedJoints.count(mech.targetJoint))
                    {
                        shouldInclude = true;
                    }
                    for (const auto& tj : mech.targetJoints)
                    {
                        if (!tj.empty() && includedJoints.count(tj))
                        {
                            shouldInclude = true;
                            break;
                        }
                    }
                    if (!shouldInclude && !mech.parentLink.empty() &&
                        mech.parentLink != rootLinkName && mechOwnedLinks.count(mech.parentLink))
                    {
                        shouldInclude = true;
                    }
                    if (shouldInclude)
                    {
                        includedMechs.insert(mech.name);
                        addMechRefs(mech);
                    }
                }

                if (includedMechs.size() != prevMechs ||
                    includedJoints.size() != prevJoints ||
                    includedLinks.size() != prevLinks)
                {
                    changed = true;
                }
            }
        }

        // Walk ancestor joints back to rootLinkName for every included link
        std::unordered_map<std::string, const Schema::JointDefinition*> childToJoint;
        for (const auto& j : fullManifest.joints)
        {
            childToJoint[j.childLink] = &j;
        }

        std::vector<std::string> linkQueue(includedLinks.begin(), includedLinks.end());
        for (size_t qi = 0; qi < linkQueue.size(); ++qi)
        {
            std::string cur = linkQueue[qi];
            std::unordered_set<std::string> visited;
            while (!cur.empty() && cur != rootLinkName && visited.insert(cur).second)
            {
                auto it = childToJoint.find(cur);
                if (it == childToJoint.end()) break;
                const auto* j = it->second;
                includedJoints.insert(j->name);
                const std::string effParent = fullSidecar.GetEffectiveJointParent(j->name, fullManifest);
                if (!effParent.empty())
                {
                    if (includedLinks.insert(effParent).second)
                    {
                        linkQueue.push_back(effParent);
                    }
                }
                cur = effParent;
            }
        }

        // Also ensure joints referenced by included couplings/ancestor chain bring in their endpoints
        for (const auto& j : fullManifest.joints)
        {
            if (!includedJoints.count(j.name)) continue;
            const std::string effParent = fullSidecar.GetEffectiveJointParent(j.name, fullManifest);
            if (!effParent.empty()) includedLinks.insert(effParent);
            if (!j.childLink.empty()) includedLinks.insert(j.childLink);
        }

        // Assemble outManifest preserving original link/joint order
        outManifest.schemaVersion = fullManifest.schemaVersion;
        outManifest.robotName = fullManifest.robotName;
        outManifest.units = fullManifest.units;
        outManifest.coordinateSystem = fullManifest.coordinateSystem;

        double keptMassKg = 0.0;
        for (const auto& link : fullManifest.links)
        {
            if (!includedLinks.count(link.name)) continue;
            Schema::LinkDefinition copy = link;
            const bool isRoot = (link.name == rootLinkName) || link.isRoot;
            if (isRoot && !options.includeRootLinkColliders)
            {
                const bool explicitExtra = std::find(options.extraIncludedLinks.begin(),
                    options.extraIncludedLinks.end(), link.name) != options.extraIncludedLinks.end();
                if (!explicitExtra)
                {
                    copy.colliders.clear();
                    copy.visualMesh.clear();
                }
            }
            keptMassKg += std::max(0.0, copy.massKg);
            outManifest.links.push_back(std::move(copy));
            outReport.includedLinks.push_back(link.name);
        }

        outManifest.massSummary = fullManifest.massSummary;
        if (keptMassKg > 1e-6)
        {
            outManifest.massSummary.totalMassKg = keptMassKg;
        }

        for (const auto& joint : fullManifest.joints)
        {
            if (!includedJoints.count(joint.name)) continue;
            const std::string effParent = fullSidecar.GetEffectiveJointParent(joint.name, fullManifest);
            if (includedLinks.count(effParent) && includedLinks.count(joint.childLink))
            {
                outManifest.joints.push_back(joint);
                outReport.includedJoints.push_back(joint.name);
            }
        }

        // Assemble outSidecar preserving original order & original CAN/PWM IDs
        outSidecar.schemaVersion = fullSidecar.schemaVersion;
        outSidecar.targetManifest = fullSidecar.targetManifest;
        outSidecar.electrical = fullSidecar.electrical;

        // Swerve disabled for isolated mechanism bench
        outSidecar.swerve = fullSidecar.swerve;
        outSidecar.swerve.chassisLink = rootLinkName;
        if (!fullSidecar.swerve.modules.empty())
        {
            outReport.ignoredDeviceDescriptions.push_back(
                "Swerve drivetrain (" + std::to_string(fullSidecar.swerve.modules.size()) + " modules)");
        }
        outSidecar.swerve.modules.clear();

        // Mechanisms & tracked controller CAN IDs
        std::unordered_set<uint32_t> activeControllerCanIds;
        for (const auto& mech : fullSidecar.mechanisms)
        {
            if (includedMechs.count(mech.name))
            {
                outSidecar.mechanisms.push_back(mech);
                outReport.includedMechanisms.push_back(mech.name);
                for (const auto& ctrl : mech.controllers)
                {
                    if (ctrl.canId > 0) activeControllerCanIds.insert(ctrl.canId);
                }
            }
            else
            {
                std::string desc = "Mechanism '" + mech.name + "'";
                if (!mech.controllers.empty())
                {
                    desc += " (CAN " + std::to_string(mech.controllers.front().canId) + ")";
                }
                else if (mech.actuatorType == "servo")
                {
                    desc += " (PWM " + std::to_string(mech.servo.pwmChannel) + ")";
                }
                outReport.ignoredDeviceDescriptions.push_back(desc);
            }
        }

        // Couplings
        for (const auto& coup : fullSidecar.couplings)
        {
            bool keep = false;
            if (coup.type == "power_coupling")
            {
                keep = includedJoints.count(coup.powerCoupling.masterJoint) &&
                       includedJoints.count(coup.powerCoupling.slaveJoint);
            }
            else if (coup.type == "elevator_cascade")
            {
                keep = !coup.cascadeStages.empty();
                for (const auto& st : coup.cascadeStages)
                {
                    if (!includedJoints.count(st.joint)) { keep = false; break; }
                }
            }
            else if (coup.type == "four_bar_loop")
            {
                keep = includedJoints.count(coup.fourBar.crankJoint) &&
                       includedJoints.count(coup.fourBar.couplerJoint) &&
                       includedJoints.count(coup.fourBar.followerJoint) &&
                       (coup.fourBar.closureParentLink.empty() || includedLinks.count(coup.fourBar.closureParentLink)) &&
                       (coup.fourBar.closureChildLink.empty() || includedLinks.count(coup.fourBar.closureChildLink));
            }
            if (keep)
            {
                outSidecar.couplings.push_back(coup);
            }
        }

        // Rollers
        for (const auto& roller : fullSidecar.rollers)
        {
            if (includedMechs.count(roller.mechanism))
            {
                outSidecar.rollers.push_back(roller);
                outReport.includedRollers.push_back(roller.name);
            }
        }

        // Sensors
        for (const auto& sensor : fullSidecar.sensors)
        {
            // Prevent DeviceSlotMap failure if limit switch/sensor attaches to an excluded motor CAN ID
            if (sensor.attachToControllerCanId != 0 &&
                !activeControllerCanIds.count(sensor.attachToControllerCanId))
            {
                outReport.ignoredDeviceDescriptions.push_back(
                    "Sensor '" + sensor.name + "' (attached to excluded CAN " +
                    std::to_string(sensor.attachToControllerCanId) + ")");
                continue;
            }

            const bool onIncludedJoint = !sensor.targetJoint.empty() && includedJoints.count(sensor.targetJoint);
            const bool onIncludedNonRootLink = !sensor.parentLink.empty() &&
                sensor.parentLink != rootLinkName && includedLinks.count(sensor.parentLink);
            const bool isRootImu = options.includeRootImu && IsImuSensorType(sensor.type) &&
                (sensor.parentLink.empty() || sensor.parentLink == rootLinkName);

            if (onIncludedJoint || onIncludedNonRootLink || isRootImu)
            {
                outSidecar.sensors.push_back(sensor);
                outReport.includedSensors.push_back(sensor.name);
            }
            else
            {
                outReport.ignoredDeviceDescriptions.push_back("Sensor '" + sensor.name + "'");
            }
        }

        // Joint overrides
        for (const auto& [jointName, ov] : fullSidecar.jointOverrides)
        {
            if (includedJoints.count(jointName))
            {
                outSidecar.jointOverrides[jointName] = ov;
            }
        }

        // Mass reconciliation
        outSidecar.massReconciliation.enabled = fullSidecar.massReconciliation.enabled;
        outSidecar.massReconciliation.linkMassMultiplier = fullSidecar.massReconciliation.linkMassMultiplier;
        for (const auto& [linkName, massKg] : fullSidecar.massReconciliation.linkMassOverrides)
        {
            if (includedLinks.count(linkName))
            {
                outSidecar.massReconciliation.linkMassOverrides[linkName] = massKg;
            }
        }
        if (options.includeRootLinkColliders)
        {
            outSidecar.massReconciliation.unmodeledBallast = fullSidecar.massReconciliation.unmodeledBallast;
        }

        // Bumpers
        outSidecar.bumpers = fullSidecar.bumpers;
        outSidecar.bumpers.enabled = options.includeBumpers && fullSidecar.bumpers.enabled;

        // Collision overrides & manifest overrides (filtered to kept links; root stripped if !includeRootLinkColliders)
        for (const auto& co : fullSidecar.collisionOverrides)
        {
            if (!includedLinks.count(co.link)) continue;
            if (co.link == rootLinkName && !options.includeRootLinkColliders) continue;
            outSidecar.collisionOverrides.push_back(co);
        }
        for (const auto& lo : fullSidecar.manifestOverrides.links)
        {
            if (!includedLinks.count(lo.name)) continue;
            if (lo.name == rootLinkName && !options.includeRootLinkColliders) continue;
            outSidecar.manifestOverrides.links.push_back(lo);
        }

        // Nets: keep if enabled in options and all station anchors live on included links (and root colliders or explicit net selection)
        std::unordered_set<std::string> requestedNets(options.enabledNets.begin(), options.enabledNets.end());
        for (const auto& net : fullSidecar.nets)
        {
            if (!net.enabled) continue;
            const bool netRequested = requestedNets.empty() ? false : requestedNets.count(net.name) > 0;
            bool touchesNonRootIncluded = false;
            bool allAnchorsValid = !net.stations.empty();
            for (const auto& st : net.stations)
            {
                const std::string leftLink = st.left.link.empty() ? rootLinkName : st.left.link;
                const std::string rightLink = st.right.link.empty() ? rootLinkName : st.right.link;
                if (!includedLinks.count(leftLink) || !includedLinks.count(rightLink))
                {
                    allAnchorsValid = false;
                    break;
                }
                if (leftLink != rootLinkName || rightLink != rootLinkName)
                {
                    touchesNonRootIncluded = true;
                }
            }
            if (allAnchorsValid && (netRequested || (requestedNets.empty() && touchesNonRootIncluded)))
            {
                outSidecar.nets.push_back(net);
                outReport.includedNets.push_back(net.name);
            }
        }

        // Cameras: keep only those mounted on non-root included links
        for (const auto& cam : fullSidecar.cameras)
        {
            if (!cam.parentLink.empty() && cam.parentLink != rootLinkName && includedLinks.count(cam.parentLink))
            {
                outSidecar.cameras.push_back(cam);
            }
        }

        outReport.ok = true;
        return true;
    }
}
