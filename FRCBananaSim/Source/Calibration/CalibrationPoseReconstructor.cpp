#include "Calibration/CalibrationPoseReconstructor.h"

#include "Robot/Schema/RobotSchemaLoader.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        constexpr double PI = 3.14159265358979323846;
        constexpr double TWO_PI = 2.0 * PI;

        double LerpAngle(double a, double b, double alpha)
        {
            double diff = std::fmod(b - a + PI, TWO_PI);
            if (diff < 0.0) diff += TWO_PI;
            diff -= PI;
            return a + alpha * diff;
        }

        double Lerp(double a, double b, double alpha)
        {
            return a + alpha * (b - a);
        }

        std::string ToLower(std::string s)
        {
            for (char& c : s)
            {
                c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            }
            return s;
        }

        bool ContainsAny(const std::string& hayLower, std::initializer_list<const char*> needles)
        {
            for (const char* n : needles)
            {
                if (hayLower.find(n) != std::string::npos)
                {
                    return true;
                }
            }
            return false;
        }

        glm::quat AlignYAxisToVector(const glm::vec3& dirRaw)
        {
            const float len = glm::length(dirRaw);
            if (len < 1e-6f)
            {
                return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            }
            const glm::vec3 target = dirRaw / len;
            const glm::vec3 yAxis(0.0f, 1.0f, 0.0f);
            const float d = glm::clamp(glm::dot(yAxis, target), -1.0f, 1.0f);
            if (d > 0.9999f)
            {
                return glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
            }
            if (d < -0.9999f)
            {
                return glm::angleAxis(static_cast<float>(PI), glm::vec3(1.0f, 0.0f, 0.0f));
            }
            const glm::vec3 axis = glm::normalize(glm::cross(yAxis, target));
            return glm::angleAxis(std::acos(d), axis);
        }
    } // namespace

    CalibrationLogBundle CalibrationPoseReconstructor::ReplayResultToBundle(
        const CalibrationLogBundle& referenceBundle,
        const ReplayResult& replay)
    {
        CalibrationLogBundle out = referenceBundle;
        const size_t n = std::min(referenceBundle.samples.size(), replay.predicted.size());
        out.samples.resize(n);
        for (size_t i = 0; i < n; ++i)
        {
            const auto& pred = replay.predicted[i];
            auto& dst = out.samples[i];
            dst.timestampS = pred.timestampS;
            dst.batteryVoltageV = pred.batteryVoltageV;
            dst.steerPosRad = pred.steerPosRad;
            dst.steerVelRadps = pred.steerVelRadps;
            dst.steerCurrentA = pred.steerCurrentA;
            dst.drivePosRad = pred.drivePosRad;
            dst.driveVelRadps = pred.driveVelRadps;
            dst.driveCurrentA = pred.driveCurrentA;
            dst.chassisX_m = pred.chassisX_m;
            dst.chassisY_m = pred.chassisY_m;
            dst.chassisYawRad = pred.chassisYawRad;
            dst.chassisVxMps = pred.chassisVxMps;
            dst.chassisVyMps = pred.chassisVyMps;
            dst.chassisOmegaRadps = pred.chassisOmegaRadps;
            dst.mechPosSI = pred.mechPosSI;
            dst.mechVelSI = pred.mechVelSI;
            dst.mechCurrentA = pred.mechCurrentA;
            dst.mechPosBSI = pred.mechPosBSI;
            dst.mechVelBSI = pred.mechVelBSI;
            dst.mechCurrentBA = pred.mechCurrentBA;
        }
        return out;
    }

    CalibrationLogSample CalibrationPoseReconstructor::SampleBundleAtTime(
        const CalibrationLogBundle& bundle,
        double timeS)
    {
        if (bundle.samples.empty())
        {
            return CalibrationLogSample{};
        }
        if (bundle.samples.size() == 1 || timeS <= bundle.samples.front().timestampS)
        {
            return bundle.samples.front();
        }
        if (timeS >= bundle.samples.back().timestampS)
        {
            return bundle.samples.back();
        }

        auto it = std::lower_bound(
            bundle.samples.begin(),
            bundle.samples.end(),
            timeS,
            [](const CalibrationLogSample& s, double t) { return s.timestampS < t; });

        if (it == bundle.samples.begin())
        {
            return *it;
        }
        const auto& b = *it;
        const auto& a = *(it - 1);
        const double dt = std::max(1e-9, b.timestampS - a.timestampS);
        const double alpha = std::clamp((timeS - a.timestampS) / dt, 0.0, 1.0);

        CalibrationLogSample out = a;
        out.timestampS = timeS;
        out.batteryVoltageV = Lerp(a.batteryVoltageV, b.batteryVoltageV, alpha);
        out.totalCurrentA = Lerp(a.totalCurrentA, b.totalCurrentA, alpha);

        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            out.steerPosRad[i] = LerpAngle(a.steerPosRad[i], b.steerPosRad[i], alpha);
            out.steerVelRadps[i] = Lerp(a.steerVelRadps[i], b.steerVelRadps[i], alpha);
            out.steerCurrentA[i] = Lerp(a.steerCurrentA[i], b.steerCurrentA[i], alpha);
            out.drivePosRad[i] = Lerp(a.drivePosRad[i], b.drivePosRad[i], alpha);
            out.driveVelRadps[i] = Lerp(a.driveVelRadps[i], b.driveVelRadps[i], alpha);
            out.driveCurrentA[i] = Lerp(a.driveCurrentA[i], b.driveCurrentA[i], alpha);
        }

        out.chassisX_m = Lerp(a.chassisX_m, b.chassisX_m, alpha);
        out.chassisY_m = Lerp(a.chassisY_m, b.chassisY_m, alpha);
        out.chassisYawRad = LerpAngle(a.chassisYawRad, b.chassisYawRad, alpha);
        out.chassisVxMps = Lerp(a.chassisVxMps, b.chassisVxMps, alpha);
        out.chassisVyMps = Lerp(a.chassisVyMps, b.chassisVyMps, alpha);
        out.chassisOmegaRadps = Lerp(a.chassisOmegaRadps, b.chassisOmegaRadps, alpha);

        out.mechPosSI = Lerp(a.mechPosSI, b.mechPosSI, alpha);
        out.mechVelSI = Lerp(a.mechVelSI, b.mechVelSI, alpha);
        out.mechCurrentA = Lerp(a.mechCurrentA, b.mechCurrentA, alpha);
        return out;
    }

    ReconstructedRobotScene CalibrationPoseReconstructor::ReconstructScene(
        const Robot::Schema::RobotManifest* manifest,
        const Robot::Schema::RobotSidecar* sidecar,
        const CalibrationLogSample& sample,
        LogTestType testType,
        bool onGround,
        float chassisHeightOffsetM)
    {
        ReconstructedRobotScene scene;

        const double wheelRadius = (sidecar && sidecar->swerve.wheelRadiusM > 0.01)
            ? sidecar->swerve.wheelRadiusM
            : 0.0508;
        const double wheelWidth = 0.0381;

        // Resolve root link name and ground-reference offset matching RobotAssembler (floor-origin CAD has groundShiftZ = 0)
        std::string rootName = "base_link";
        double groundShiftZ = wheelRadius;
        if (manifest && !manifest->links.empty())
        {
            groundShiftZ = 0.0;
            const Robot::Schema::LinkDefinition* rootLink = nullptr;
            for (const auto& l : manifest->links)
            {
                if (l.isRoot)
                {
                    rootName = l.name;
                    rootLink = &l;
                    break;
                }
            }
            if (!rootLink)
            {
                rootName = manifest->links.front().name;
                rootLink = &manifest->links.front();
            }
            if (rootLink && !rootLink->bodies.empty())
            {
                double minBodyZ = std::numeric_limits<double>::infinity();
                for (const auto& b : rootLink->bodies)
                {
                    minBodyZ = std::min(minBodyZ, std::min(b.aabbM.first.z, b.aabbM.second.z));
                }
                if (std::isfinite(minBodyZ) && minBodyZ < -0.02)
                {
                    groundShiftZ = -minBodyZ;
                }
            }
        }

        const float liftY = onGround ? 0.0f : 0.14f;
        const glm::dvec3 chassisPosNWU(sample.chassisX_m, sample.chassisY_m, groundShiftZ + liftY + chassisHeightOffsetM);
        const glm::dquat chassisRotNWU = glm::angleAxis(sample.chassisYawRad, glm::dvec3(0.0, 0.0, 1.0));

        const glm::vec3 worldPosRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(chassisPosNWU));
        const glm::quat worldRotRob = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(chassisRotNWU));
        scene.chassisPosWorld = worldPosRob;
        scene.chassisRotWorld = worldRotRob;

        // Helper to push a primitive relative to robot frame into world GL Y-Up frame
        auto addLocalPrimitive = [&](
            PrimitiveShapeType type,
            const glm::vec3& localCenterRob,
            const glm::quat& localRotRob,
            const glm::vec3& sizeParam,
            const glm::vec4& rgba,
            std::string tag,
            std::string ownerLink = "") {
            ReconstructedPrimitive p;
            p.type = type;
            p.centerWorld = worldPosRob + (worldRotRob * localCenterRob);
            p.rotWorld = worldRotRob * localRotRob;
            p.sizeParam = sizeParam;
            p.rgba = rgba;
            p.roleTag = std::move(tag);
            p.ownerLinkName = std::move(ownerLink);
            scene.primitives.push_back(std::move(p));
        };

        // 1. Reconstruct articulated Swerve Modules (steering pod + rolling tire + spoke indicator)
        const float hubLocalY = static_cast<float>(wheelRadius - groundShiftZ);
        std::array<glm::vec3, 4> modPositionsRob = {{
            glm::vec3(-0.28f, hubLocalY,  0.28f),
            glm::vec3( 0.28f, hubLocalY,  0.28f),
            glm::vec3(-0.28f, hubLocalY, -0.28f),
            glm::vec3( 0.28f, hubLocalY, -0.28f)
        }};
        if (sidecar && !sidecar->swerve.modules.empty())
        {
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < sidecar->swerve.modules.size(); ++i)
            {
                const glm::dvec2 locNWU = Robot::Schema::ModuleLocationNWU(sidecar->swerve.modules[i].posM);
                modPositionsRob[i] = glm::vec3(
                    static_cast<float>(-locNWU.y),
                    hubLocalY,
                    static_cast<float>(locNWU.x));
            }
        }

        const std::string wheelOwnerLink = (manifest && !manifest->links.empty()) ? rootName : std::string();

        for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT; ++i)
        {
            const float steerRad = static_cast<float>(sample.steerPosRad[i]);
            const float rollRad = static_cast<float>(sample.drivePosRad[i]);
            const glm::quat steerLocalRot = glm::angleAxis(steerRad, glm::vec3(0.0f, 1.0f, 0.0f));
            const glm::quat wheelLocalRot = steerLocalRot *
                                            glm::angleAxis(rollRad, glm::vec3(1.0f, 0.0f, 0.0f)) *
                                            AlignYAxisToVector(glm::vec3(1.0f, 0.0f, 0.0f));

            auto& mp = scene.modules[i];
            mp.valid = true;
            mp.hubWorld = worldPosRob + (worldRotRob * modPositionsRob[i]);
            mp.steerRotWorld = worldRotRob * steerLocalRot;
            mp.steerAngleRad = sample.steerPosRad[i];
            mp.wheelRollRad = sample.drivePosRad[i];
            mp.wheelRadiusM = wheelRadius;
            mp.wheelWidthM = wheelWidth;

            // Tire cylinder (hidden automatically in DualViewport3D when base_link .glb CAD mesh is active)
            addLocalPrimitive(
                PrimitiveShapeType::Cylinder,
                modPositionsRob[i],
                wheelLocalRot,
                glm::vec3(static_cast<float>(wheelRadius), static_cast<float>(wheelWidth * 0.5), static_cast<float>(wheelRadius)),
                glm::vec4(0.16f, 0.17f, 0.20f, 1.0f),
                "wheel",
                wheelOwnerLink);

            // High-contrast spoke indicator bar rotating with wheel + heading notch on steer pod
            const glm::quat spinBarRot = steerLocalRot * glm::angleAxis(rollRad, glm::vec3(1.0f, 0.0f, 0.0f));
            addLocalPrimitive(
                PrimitiveShapeType::Box,
                modPositionsRob[i],
                spinBarRot,
                glm::vec3(static_cast<float>(wheelWidth * 0.54), static_cast<float>(wheelRadius * 0.85), 0.009f),
                glm::vec4(0.95f, 0.78f, 0.15f, 1.0f),
                "spoke",
                wheelOwnerLink);

            // Forward steer direction pointer on top of pod
            const glm::vec3 podCapOffset = modPositionsRob[i] + steerLocalRot * glm::vec3(0.0f, static_cast<float>(wheelRadius + 0.025), 0.03f);
            addLocalPrimitive(
                PrimitiveShapeType::Box,
                podCapOffset,
                steerLocalRot,
                glm::vec3(0.022f, 0.012f, 0.045f),
                glm::vec4(0.25f, 0.80f, 0.95f, 1.0f),
                "swerve_pod",
                wheelOwnerLink);
        }

        // Support jack blocks when lifted (off-ground test preview)
        if (!onGround)
        {
            for (int sx : {-1, 1})
            {
                for (int sz : {-1, 1})
                {
                    ReconstructedPrimitive blk;
                    blk.type = PrimitiveShapeType::Box;
                    blk.centerWorld = worldPosRob + worldRotRob * glm::vec3(0.22f * sx, -0.08f, 0.22f * sz);
                    blk.centerWorld.y = 0.05f;
                    blk.rotWorld = worldRotRob;
                    blk.sizeParam = glm::vec3(0.04f, 0.05f, 0.04f);
                    blk.rgba = glm::vec4(0.55f, 0.35f, 0.15f, 0.85f);
                    blk.roleTag = "jack_block";
                    scene.primitives.push_back(blk);
                }
            }
        }

        // 2. Reconstruct CAD Manifest Links + Articulation if available, or fallback frame
        bool renderedCustomMech = false;
        if (manifest && !manifest->links.empty())
        {
            struct LinkPoseNWU
            {
                glm::dvec3 pos{0.0};
                glm::dquat rot{1.0, 0.0, 0.0, 0.0};
            };
            std::unordered_map<std::string, LinkPoseNWU> posesNWU;
            posesNWU[rootName] = {chassisPosNWU, chassisRotNWU};

            // Count how many prismatic elevator joints share displacement
            int elevatorStageCount = 0;
            for (const auto& j : manifest->joints)
            {
                if (j.type == "prismatic")
                {
                    ++elevatorStageCount;
                }
            }

            // Build quick joint -> mechanism role lookup from sidecar
            auto roleForJoint = [&](const std::string& jointName, const std::string& childLink) -> std::string {
                if (sidecar)
                {
                    for (const auto& m : sidecar->mechanisms)
                    {
                        if (m.targetJoint == jointName || m.visualLink == childLink)
                        {
                            return m.role;
                        }
                    }
                }
                const std::string lower = ToLower(jointName + "_" + childLink);
                if (ContainsAny(lower, {"elev", "stage", "carriage", "lift"})) return "elevator";
                if (ContainsAny(lower, {"flywheel", "shooter", "wheel", "roller"})) return "flywheel";
                if (ContainsAny(lower, {"arm", "pivot", "wrist", "shoulder", "hood"})) return "arm";
                return "";
            };

            bool expanded = true;
            int guard = 0;
            while (expanded && guard++ < 32)
            {
                expanded = false;
                for (const auto& j : manifest->joints)
                {
                    auto pIt = posesNWU.find(j.parentLink);
                    if (pIt != posesNWU.end() && posesNWU.find(j.childLink) == posesNWU.end())
                    {
                        glm::dvec3 childPos = pIt->second.pos + (pIt->second.rot * j.originM);
                        glm::dquat childRot = pIt->second.rot;
                        const glm::dvec3 axis = (glm::length(j.axis) > 1e-6) ? glm::normalize(j.axis) : glm::dvec3(0.0, 0.0, 1.0);
                        const std::string role = roleForJoint(j.name, j.childLink);

                        if (j.type == "prismatic" && (testType == LogTestType::Elevator || role == "elevator"))
                        {
                            const double disp = sample.mechPosSI / std::max(1, elevatorStageCount);
                            childPos += pIt->second.rot * (axis * disp);
                            renderedCustomMech = true;
                        }
                        else if ((j.type == "revolute" || j.type == "continuous"))
                        {
                            if ((testType == LogTestType::Arm && role == "arm") ||
                                (testType == LogTestType::Flywheel && (role == "flywheel" || role == "shooter")) ||
                                (testType == LogTestType::Intake && role == "intake"))
                            {
                                childRot = pIt->second.rot * glm::angleAxis(sample.mechPosSI, axis);
                                renderedCustomMech = true;
                            }
                            else if (testType == LogTestType::Differential || testType == LogTestType::Coupled)
                            {
                                const double angle = (role == "flywheel" || role == "shooter" || role == "intake")
                                    ? sample.mechPosBSI
                                    : sample.mechPosSI;
                                childRot = pIt->second.rot * glm::angleAxis(angle, axis);
                                renderedCustomMech = true;
                            }
                        }

                        posesNWU[j.childLink] = {childPos, childRot};
                        expanded = true;
                    }
                }
            }

            for (const auto& link : manifest->links)
            {
                auto pIt = posesNWU.find(link.name);
                if (pIt == posesNWU.end())
                {
                    continue;
                }
                const auto& lp = pIt->second;
                const glm::vec3 linkPosGL = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(lp.pos));
                const glm::quat linkRotGL = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(lp.rot));
                scene.linkWorldPosesGL[link.name] = {linkPosGL, linkRotGL};

                const std::string lowName = ToLower(link.name);
                glm::vec4 color(0.42f, 0.49f, 0.58f, 1.0f);
                std::string tag = "chassis";
                if (ContainsAny(lowName, {"elev", "stage", "carriage"}))
                {
                    color = glm::vec4(0.18f, 0.72f, 0.76f, 1.0f);
                    tag = "elevator";
                }
                else if (ContainsAny(lowName, {"arm", "wrist", "shoulder"}))
                {
                    color = glm::vec4(0.92f, 0.70f, 0.22f, 1.0f);
                    tag = "arm";
                }
                else if (ContainsAny(lowName, {"shooter", "flywheel", "hood"}))
                {
                    color = glm::vec4(0.92f, 0.42f, 0.20f, 1.0f);
                    tag = "flywheel";
                }

                const Robot::Schema::CollisionOverrideConfig* colOverride = nullptr;
                bool isBumperTarget = false;
                if (sidecar)
                {
                    for (const auto& co : sidecar->collisionOverrides)
                    {
                        if (co.link == link.name) { colOverride = &co; break; }
                    }
                    if (sidecar->bumpers.enabled &&
                        ((sidecar->bumpers.targetLink.empty() && link.isRoot) ||
                         sidecar->bumpers.targetLink == link.name))
                    {
                        isBumperTarget = true;
                    }
                }

                std::vector<Robot::Schema::ColliderDefinition> effColliders;
                for (const auto& rawCol : link.colliders)
                {
                    if (sidecar && sidecar->manifestOverrides.IsColliderRemoved(link.name, rawCol.name)) continue;
                    if (isBumperTarget && (rawCol.HasRoleFlag("bumper") || rawCol.material == "bumper_fabric")) continue;
                    if (colOverride)
                    {
                        if (!Robot::Schema::CollisionModeUsesManifestColliders(colOverride->mode)) continue;
                        bool excluded = false;
                        for (const auto& eb : colOverride->excludeBodies)
                        {
                            if (rawCol.name.find(eb) != std::string::npos) { excluded = true; break; }
                        }
                        if (excluded) continue;
                    }
                    const auto* modCol = sidecar ? sidecar->manifestOverrides.FindModifiedCollider(link.name, rawCol.name) : nullptr;
                    effColliders.push_back(modCol ? *modCol : rawCol);
                }
                if (colOverride && Robot::Schema::CollisionModeUsesExtraColliders(colOverride->mode))
                {
                    for (const auto& extraCol : colOverride->extra) effColliders.push_back(extraCol);
                }

                for (const auto& col : effColliders)
                {
                    glm::vec4 primCol = color;
                    const std::string matLow = ToLower(col.material.empty() ? link.material : col.material);
                    if (col.HasRoleFlag("ball_guide") || col.type == "arc_ramp" || matLow.find("polycarbonate") != std::string::npos)
                        primCol = glm::vec4(0.18f, 0.65f, 0.88f, 1.0f);
                    else if (matLow.find("aluminum") != std::string::npos)
                        primCol = glm::vec4(0.74f, 0.77f, 0.82f, 1.0f);
                    else if (matLow.find("steel") != std::string::npos)
                        primCol = glm::vec4(0.42f, 0.45f, 0.50f, 1.0f);

                    const glm::dvec3 colCenterNWU = lp.pos + (lp.rot * col.originM);
                    const glm::dquat colRotNWU = lp.rot * col.rotationQuat;
                    const glm::vec3 centerRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(colCenterNWU));
                    const glm::quat rotRob = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(colRotNWU));

                    if (col.type == "arc_ramp")
                    {
                        const float arcRadius = static_cast<float>(col.radiusM > 0.0 ? col.radiusM : col.dimensionsM.x);
                        const float arcSweepDeg = static_cast<float>(col.sweepAngleDeg);
                        const float arcStartDeg = static_cast<float>(col.startAngleDeg);
                        const float arcWidth = static_cast<float>(col.widthM > 0.0 ? col.widthM : col.dimensionsM.y);
                        const float arcThickness = static_cast<float>(col.thicknessM > 0.0 ? col.thicknessM : 0.00635);
                        if (arcRadius > 1e-4f && arcSweepDeg > 1e-4f && arcWidth > 1e-4f)
                        {
                            constexpr int N = 12;
                            const float sweepRad = glm::radians(arcSweepDeg);
                            const float startRad = glm::radians(arcStartDeg);
                            const float stepRad = sweepRad / static_cast<float>(N);
                            const bool isQuatId = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                                   std::abs(col.rotationQuat.x) < 1e-4 &&
                                                   std::abs(col.rotationQuat.y) < 1e-4 &&
                                                   std::abs(col.rotationQuat.z) < 1e-4);
                            glm::vec3 axis = (isQuatId && glm::length(col.axis) > 1e-4)
                                ? Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.axis))
                                : glm::vec3(1.0f, 0.0f, 0.0f);
                            axis = glm::length(axis) > 1e-5f ? glm::normalize(axis) : glm::vec3(0.0f, 1.0f, 0.0f);
                            const glm::vec3 ref = (std::abs(axis.x) < 0.9f) ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
                            const glm::vec3 u = glm::normalize(ref - glm::dot(ref, axis) * axis);
                            const glm::vec3 v = glm::cross(axis, u);
                            const float midRadius = arcRadius + arcThickness * 0.5f;
                            const float chordHalf = (midRadius + arcThickness * 0.5f) * std::tan(stepRad * 0.5f) * 1.02f;

                            for (int k = 0; k < N; ++k)
                            {
                                const float theta = startRad + (static_cast<float>(k) + 0.5f) * stepRad;
                                const glm::vec3 r_k = std::cos(theta) * u + std::sin(theta) * v;
                                const glm::vec3 t_k = -std::sin(theta) * u + std::cos(theta) * v;
                                const glm::mat3 rotMat(t_k, axis, r_k);
                                const glm::quat qSeg = glm::quat_cast(rotMat);

                                ReconstructedPrimitive seg;
                                seg.type = PrimitiveShapeType::Box;
                                seg.centerWorld = centerRob + (rotRob * (midRadius * r_k));
                                seg.rotWorld = rotRob * qSeg;
                                seg.sizeParam = glm::vec3(chordHalf, arcWidth * 0.5f, arcThickness * 0.5f);
                                seg.rgba = primCol;
                                seg.roleTag = tag;
                                seg.ownerLinkName = link.name;
                                scene.primitives.push_back(std::move(seg));
                            }
                        }
                        continue;
                    }

                    ReconstructedPrimitive prim;
                    prim.centerWorld = centerRob;
                    prim.rgba = primCol;
                    prim.roleTag = tag;
                    prim.ownerLinkName = link.name;

                    if (col.type == "cylinder" || col.type == "capsule")
                    {
                        prim.type = PrimitiveShapeType::Cylinder;
                        const bool isQuatId = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                               std::abs(col.rotationQuat.x) < 1e-4 &&
                                               std::abs(col.rotationQuat.y) < 1e-4 &&
                                               std::abs(col.rotationQuat.z) < 1e-4);
                        if (isQuatId && glm::length(col.axis) > 1e-5)
                        {
                            const glm::vec3 axisRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.axis));
                            prim.rotWorld = rotRob * AlignYAxisToVector(axisRob);
                        }
                        else
                        {
                            prim.rotWorld = rotRob * glm::angleAxis(glm::radians(90.0f), glm::vec3(0.0f, 0.0f, 1.0f));
                        }
                        const float r = std::max(0.008f, static_cast<float>(col.dimensionsM.x));
                        const float hh = std::max(0.008f, static_cast<float>(col.dimensionsM.y * 0.5));
                        prim.sizeParam = glm::vec3(r, hh, r);
                    }
                    else if (col.type == "sphere")
                    {
                        prim.type = PrimitiveShapeType::Sphere;
                        prim.rotWorld = rotRob;
                        const float r = std::max(0.008f, static_cast<float>(col.dimensionsM.x));
                        prim.sizeParam = glm::vec3(r);
                    }
                    else
                    {
                        prim.type = PrimitiveShapeType::Box;
                        prim.rotWorld = rotRob;
                        const glm::vec3 dims = glm::abs(Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.dimensionsM)));
                        prim.sizeParam = glm::max(dims * 0.5f, glm::vec3(0.008f));
                    }
                    scene.primitives.push_back(std::move(prim));
                }
            }

            // 2b. Emit all declared/explicit rollers matching RobotAssembler + Main.cpp
            if (sidecar)
            {
                const auto resolvedRollers = Robot::Schema::ResolveDeclaredRollers(*sidecar);
                for (const auto& rConfig : resolvedRollers.rollers)
                {
                    std::string linkName = rConfig.link;
                    if (linkName.empty() && !rConfig.targetJoint.empty())
                    {
                        for (const auto& j : manifest->joints)
                        {
                            if (j.name == rConfig.targetJoint)
                            {
                                linkName = j.parentLink;
                                break;
                            }
                        }
                    }
                    if (linkName.empty() && !rConfig.mechanism.empty())
                    {
                        if (const auto* mech = sidecar->FindMechanism(rConfig.mechanism))
                        {
                            linkName = mech->parentLink;
                        }
                    }
                    if (linkName.empty()) linkName = rootName;

                    auto lpIt = posesNWU.find(linkName);
                    if (lpIt == posesNWU.end()) lpIt = posesNWU.find(rootName);
                    if (lpIt == posesNWU.end()) continue;
                    const auto& lp = lpIt->second;

                    glm::dvec3 centerLocalNWU = rConfig.centerLocalM;
                    if (!rConfig.targetJoint.empty())
                    {
                        glm::dvec3 jointOrigin(0.0);
                        for (const auto& j : manifest->joints)
                        {
                            if (j.name == rConfig.targetJoint)
                            {
                                jointOrigin = j.originM;
                                break;
                            }
                        }
                        centerLocalNWU = jointOrigin + rConfig.mountOffsetM;
                    }

                    const glm::dvec3 centerWorldNWU = lp.pos + (lp.rot * centerLocalNWU);
                    const glm::vec3 centerRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(centerWorldNWU));
                    const glm::quat linkRotRob = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(lp.rot));
                    const glm::vec3 axisRob = (glm::length(rConfig.axisLocal) > 1e-4)
                        ? glm::normalize(Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(rConfig.axisLocal)))
                        : glm::vec3(1.0f, 0.0f, 0.0f);

                    const float rad = static_cast<float>(rConfig.radiusM > 0.001 ? rConfig.radiusM : 0.0508);
                    const float len = static_cast<float>(rConfig.lengthM > 0.001 ? rConfig.lengthM : 0.300);
                    const glm::vec4 rCol = rConfig.rigid
                        ? glm::vec4(0.92f, 0.72f, 0.15f, 1.0f)
                        : (rConfig.surface == "silicone_green"
                            ? glm::vec4(0.12f, 0.85f, 0.28f, 1.0f)
                            : glm::vec4(0.25f, 0.72f, 0.85f, 1.0f));

                    ReconstructedPrimitive rp;
                    rp.type = PrimitiveShapeType::Cylinder;
                    rp.centerWorld = centerRob;
                    rp.rotWorld = linkRotRob * AlignYAxisToVector(axisRob);
                    rp.sizeParam = glm::vec3(rad, len * 0.5f, rad);
                    rp.rgba = rCol;
                    rp.roleTag = "roller";
                    rp.ownerLinkName = linkName;
                    scene.primitives.push_back(std::move(rp));
                }
            }
        }
        else
        {
            // Clean standalone chassis bellypan + frame rails when no CAD manifest is loaded
            addLocalPrimitive(
                PrimitiveShapeType::Box,
                glm::vec3(0.0f, static_cast<float>(wheelRadius + 0.035), 0.0f),
                glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                glm::vec3(0.32f, 0.035f, 0.34f),
                glm::vec4(0.32f, 0.39f, 0.48f, 1.0f),
                "chassis");

            // Bumpers around standalone chassis
            const glm::vec4 bumperCol(0.75f, 0.18f, 0.20f, 0.92f);
            addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3(0.0f, static_cast<float>(wheelRadius + 0.05),  0.37f), glm::quat(1,0,0,0), glm::vec3(0.38f, 0.055f, 0.03f), bumperCol, "bumper");
            addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3(0.0f, static_cast<float>(wheelRadius + 0.05), -0.37f), glm::quat(1,0,0,0), glm::vec3(0.38f, 0.055f, 0.03f), bumperCol, "bumper");
            addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3(-0.35f, static_cast<float>(wheelRadius + 0.05), 0.0f), glm::quat(1,0,0,0), glm::vec3(0.03f, 0.055f, 0.34f), bumperCol, "bumper");
            addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3( 0.35f, static_cast<float>(wheelRadius + 0.05), 0.0f), glm::quat(1,0,0,0), glm::vec3(0.03f, 0.055f, 0.34f), bumperCol, "bumper");
        }

        // Virtual bumpers from sidecar if enabled
        if (sidecar && sidecar->bumpers.enabled)
        {
            const auto& b = sidecar->bumpers;
            const glm::vec4 bCol = (b.color == "blue")
                ? glm::vec4(0.18f, 0.45f, 0.90f, 0.92f)
                : glm::vec4(0.84f, 0.18f, 0.20f, 0.92f);
            const float bh = static_cast<float>(b.heightM * 0.5);
            const float bt = static_cast<float>(b.thicknessM * 0.5);
            const float bw = static_cast<float>(b.widthM * 0.5);
            const float bl = static_cast<float>(b.lengthM * 0.5);
            const glm::vec3 off(b.offsetM);
            addLocalPrimitive(PrimitiveShapeType::Box, off + glm::vec3(0, 0,  bl - bt), glm::quat(1,0,0,0), glm::vec3(bw, bh, bt), bCol, "bumper");
            addLocalPrimitive(PrimitiveShapeType::Box, off + glm::vec3(0, 0, -bl + bt), glm::quat(1,0,0,0), glm::vec3(bw, bh, bt), bCol, "bumper");
            addLocalPrimitive(PrimitiveShapeType::Box, off + glm::vec3(-bw + bt, 0, 0), glm::quat(1,0,0,0), glm::vec3(bt, bh, std::max(0.01f, bl - 2.0f * bt)), bCol, "bumper");
            addLocalPrimitive(PrimitiveShapeType::Box, off + glm::vec3( bw - bt, 0, 0), glm::quat(1,0,0,0), glm::vec3(bt, bh, std::max(0.01f, bl - 2.0f * bt)), bCol, "bumper");
        }

        // If standalone or manifest didn't have explicit mechanism joint, render an unmistakable visual actuator indicator for mech tests!
        if (!renderedCustomMech)
        {
            if (testType == LogTestType::Elevator)
            {
                const float yBase = static_cast<float>(wheelRadius + 0.08);
                // Fixed upright mast
                addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3(-0.18f, yBase + 0.45f, 0.0f), glm::quat(1,0,0,0), glm::vec3(0.025f, 0.45f, 0.03f), glm::vec4(0.55f, 0.58f, 0.65f, 1.0f), "elevator_mast");
                addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3( 0.18f, yBase + 0.45f, 0.0f), glm::quat(1,0,0,0), glm::vec3(0.025f, 0.45f, 0.03f), glm::vec4(0.55f, 0.58f, 0.65f, 1.0f), "elevator_mast");
                // Sliding carriage at mechPosSI
                const float elevY = yBase + 0.08f + static_cast<float>(sample.mechPosSI);
                addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3(0.0f, elevY, 0.04f), glm::quat(1,0,0,0), glm::vec3(0.20f, 0.05f, 0.08f), glm::vec4(0.18f, 0.78f, 0.82f, 1.0f), "elevator");
            }
            else if (testType == LogTestType::Arm)
            {
                const glm::vec3 pivot(0.0f, static_cast<float>(wheelRadius + 0.28), 0.0f);
                addLocalPrimitive(PrimitiveShapeType::Box, glm::vec3(0.0f, static_cast<float>(wheelRadius + 0.16), -0.05f), glm::quat(1,0,0,0), glm::vec3(0.06f, 0.12f, 0.04f), glm::vec4(0.45f, 0.50f, 0.58f, 1.0f), "arm_tower");
                const float angle = static_cast<float>(sample.mechPosSI);
                const glm::quat armRot = glm::angleAxis(angle, glm::vec3(1.0f, 0.0f, 0.0f));
                const glm::vec3 armCenter = pivot + armRot * glm::vec3(0.0f, 0.0f, 0.22f);
                addLocalPrimitive(PrimitiveShapeType::Box, armCenter, armRot, glm::vec3(0.035f, 0.035f, 0.24f), glm::vec4(0.95f, 0.72f, 0.18f, 1.0f), "arm");
            }
            else if (testType == LogTestType::Flywheel)
            {
                const glm::vec3 fwCenter(0.0f, static_cast<float>(wheelRadius + 0.24), 0.10f);
                const float spin = static_cast<float>(sample.mechPosSI);
                const glm::quat spinRot = glm::angleAxis(spin, glm::vec3(1.0f, 0.0f, 0.0f));
                addLocalPrimitive(PrimitiveShapeType::Cylinder, fwCenter, spinRot * AlignYAxisToVector(glm::vec3(1, 0, 0)), glm::vec3(0.09f, 0.025f, 0.09f), glm::vec4(0.92f, 0.42f, 0.18f, 1.0f), "flywheel");
                addLocalPrimitive(PrimitiveShapeType::Box, fwCenter, spinRot, glm::vec3(0.03f, 0.085f, 0.012f), glm::vec4(0.98f, 0.95f, 0.85f, 1.0f), "spoke");
            }
        }

        return scene;
    }
}
