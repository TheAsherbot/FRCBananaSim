#include "Calibration/CalibrationPoseReconstructor.h"

#include "Robot/Schema/RobotSchemaLoader.h"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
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

        // World chassis pose in NWU -> GL Y-Up
        const float liftY = onGround ? 0.0f : 0.14f;
        const double groundShiftZ = (sidecar && !sidecar->swerve.modules.empty())
            ? std::max(wheelRadius, wheelRadius - sidecar->swerve.modules[0].posM.y)
            : wheelRadius;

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
            std::string tag) {
            ReconstructedPrimitive p;
            p.type = type;
            p.centerWorld = worldPosRob + (worldRotRob * localCenterRob);
            p.rotWorld = worldRotRob * localRotRob;
            p.sizeParam = sizeParam;
            p.rgba = rgba;
            p.roleTag = std::move(tag);
            scene.primitives.push_back(std::move(p));
        };

        // 1. Reconstruct articulated Swerve Modules (steering pod + rolling tire + spoke indicator)
        std::array<glm::vec3, 4> modPositionsRob = {{
            glm::vec3(-0.28f, 0.0508f,  0.28f),
            glm::vec3( 0.28f, 0.0508f,  0.28f),
            glm::vec3(-0.28f, 0.0508f, -0.28f),
            glm::vec3( 0.28f, 0.0508f, -0.28f)
        }};
        if (sidecar && !sidecar->swerve.modules.empty())
        {
            for (size_t i = 0; i < Control::SWERVE_MODULE_COUNT && i < sidecar->swerve.modules.size(); ++i)
            {
                modPositionsRob[i] = glm::vec3(sidecar->swerve.modules[i].posM);
            }
        }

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

            // Tire cylinder
            addLocalPrimitive(
                PrimitiveShapeType::Cylinder,
                modPositionsRob[i],
                wheelLocalRot,
                glm::vec3(static_cast<float>(wheelRadius), static_cast<float>(wheelWidth * 0.5), static_cast<float>(wheelRadius)),
                glm::vec4(0.16f, 0.17f, 0.20f, 1.0f),
                "wheel");

            // High-contrast spoke indicator bar rotating with wheel + heading notch on steer pod
            const glm::quat spinBarRot = steerLocalRot * glm::angleAxis(rollRad, glm::vec3(1.0f, 0.0f, 0.0f));
            addLocalPrimitive(
                PrimitiveShapeType::Box,
                modPositionsRob[i],
                spinBarRot,
                glm::vec3(static_cast<float>(wheelWidth * 0.54), static_cast<float>(wheelRadius * 0.85), 0.009f),
                glm::vec4(0.95f, 0.78f, 0.15f, 1.0f),
                "spoke");

            // Forward steer direction pointer on top of pod
            const glm::vec3 podCapOffset = modPositionsRob[i] + steerLocalRot * glm::vec3(0.0f, static_cast<float>(wheelRadius + 0.025), 0.03f);
            addLocalPrimitive(
                PrimitiveShapeType::Box,
                podCapOffset,
                steerLocalRot,
                glm::vec3(0.022f, 0.012f, 0.045f),
                glm::vec4(0.25f, 0.80f, 0.95f, 1.0f),
                "swerve_pod");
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
            std::string rootName = "base_link";
            for (const auto& l : manifest->links)
            {
                if (l.isRoot)
                {
                    rootName = l.name;
                    break;
                }
            }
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
                        else if ((j.type == "revolute" || j.type == "continuous") &&
                                 ((testType == LogTestType::Arm && role == "arm") ||
                                  (testType == LogTestType::Flywheel && role == "flywheel")))
                        {
                            childRot = pIt->second.rot * glm::angleAxis(sample.mechPosSI, axis);
                            renderedCustomMech = true;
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

                for (const auto& rawCol : link.colliders)
                {
                    if (sidecar && sidecar->manifestOverrides.IsColliderRemoved(link.name, rawCol.name))
                    {
                        continue;
                    }
                    const auto* modCol = sidecar ? sidecar->manifestOverrides.FindModifiedCollider(link.name, rawCol.name) : nullptr;
                    const auto& col = modCol ? *modCol : rawCol;

                    const glm::dvec3 colCenterNWU = lp.pos + (lp.rot * col.originM);
                    const glm::dquat colRotNWU = lp.rot * col.rotationQuat;
                    const glm::vec3 centerRob = Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(colCenterNWU));
                    const glm::quat rotRob = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToRobotFrame(glm::quat(colRotNWU));

                    ReconstructedPrimitive prim;
                    prim.centerWorld = centerRob;
                    prim.rgba = color;
                    prim.roleTag = tag;

                    if (col.type == "cylinder" || col.type == "capsule")
                    {
                        prim.type = PrimitiveShapeType::Cylinder;
                        const bool isQuatId = (std::abs(col.rotationQuat.w - 1.0) < 1e-4 &&
                                               std::abs(col.rotationQuat.x) < 1e-4 &&
                                               std::abs(col.rotationQuat.y) < 1e-4 &&
                                               std::abs(col.rotationQuat.z) < 1e-4);
                        const glm::vec3 axisRob = (isQuatId && glm::length(col.axis) > 1e-5)
                            ? Robot::Schema::RobotSchemaLoader::ConvertNWUToRobotFrame(glm::vec3(col.axis))
                            : glm::vec3(0.0f, 1.0f, 0.0f);
                        prim.rotWorld = rotRob * AlignYAxisToVector(axisRob);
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
