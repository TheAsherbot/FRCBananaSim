/**
 * @file VrStationRig.cpp
 * @brief Implementation of 1:1 Alliance Driver Station VR anchoring, 6-DOF walking math, and OpenXR projections.
 */

#include "VR/VrStationRig.h"

#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::VR
{
    namespace
    {
        constexpr float kPi = 3.14159265358979323846f;
        constexpr float kDegToRad = kPi / 180.0f;
        constexpr float kRadToDeg = 180.0f / kPi;

        std::string StationToKey(Control::AllianceStation station)
        {
            switch (station)
            {
            case Control::AllianceStation::Red1: return "Red1";
            case Control::AllianceStation::Red2: return "Red2";
            case Control::AllianceStation::Red3: return "Red3";
            case Control::AllianceStation::Blue1: return "Blue1";
            case Control::AllianceStation::Blue2: return "Blue2";
            case Control::AllianceStation::Blue3: return "Blue3";
            default: return "Blue1";
            }
        }
    } // namespace

    glm::mat4 CreateOpenXrProjection(const VrFov& fov, float nearPlane, float farPlane)
    {
        const float n = std::max(0.005f, nearPlane);
        const float f = std::max(n + 0.1f, farPlane);

        const float tanLeft = std::tan(fov.angleLeft);
        const float tanRight = std::tan(fov.angleRight);
        const float tanDown = std::tan(fov.angleDown);
        const float tanUp = std::tan(fov.angleUp);

        const float tanWidth = std::max(1e-5f, tanRight - tanLeft);
        const float tanHeight = std::max(1e-5f, tanUp - tanDown);

        // Standard OpenGL NDC [-1, 1] depth, right-handed view space (-Z forward).
        glm::mat4 m(0.0f);
        m[0][0] = 2.0f / tanWidth;
        m[1][1] = 2.0f / tanHeight;
        m[2][0] = (tanRight + tanLeft) / tanWidth;
        m[2][1] = (tanUp + tanDown) / tanHeight;
        m[2][2] = -(f + n) / (f - n);
        m[2][3] = -1.0f;
        m[3][2] = -(2.0f * f * n) / (f - n);
        return m;
    }

    VrStageAnchor ComputeStationStageAnchor(
        const Field::FieldManifest& manifest,
        Control::AllianceStation station,
        bool seatedMode)
    {
        VrStageAnchor anchor{};
        anchor.seatedMode = seatedMode;
        anchor.stationLabel = StationToKey(station);

        auto it = manifest.allianceStations.find(anchor.stationLabel);
        if (it == manifest.allianceStations.end() && !manifest.allianceStations.empty())
        {
            it = manifest.allianceStations.begin();
            anchor.stationLabel = it->first;
        }

        double camXM = -1.1;
        double camYM = manifest.fieldWidthM * 0.5;
        double camZM = 1.65;
        double camHeadingDeg = 0.0;

        if (it != manifest.allianceStations.end())
        {
            camXM = it->second.camXM;
            camYM = it->second.camYM;
            camZM = (it->second.camZM > 0.4) ? it->second.camZM : 1.65;
            camHeadingDeg = it->second.camHeadingDeg;
        }

        // Place stage floor origin at Z_nwu = 0 so real-world floor height matches field floor (Y_eng = 0).
        const glm::dvec3 floorEng = Field::FieldCoords::WpiNwuToEngine(
            glm::dvec3(camXM, camYM, 0.0),
            manifest.fieldLengthM,
            manifest.fieldWidthM);

        anchor.floorOriginEngine = glm::vec3(
            static_cast<float>(floorEng.x),
            static_cast<float>(floorEng.y),
            static_cast<float>(floorEng.z));
        anchor.defaultEyeHeightM = static_cast<float>(camZM);

        // WPILib NWU heading h (0 = +X_nwu -> +Z_eng, +90 = +Y_nwu -> +X_eng):
        // Forward direction in Engine space is (sin(h), 0, cos(h)).
        // OpenXR stage forward is (0, 0, -1). Rotating (0, 0, -1) by R_y(theta) gives
        // (-sin(theta), 0, -cos(theta)). Setting theta = h + pi aligns -Z_stage to (sin(h), 0, cos(h)).
        anchor.stageYawRad = static_cast<float>(camHeadingDeg) * kDegToRad + kPi;
        return anchor;
    }

    VrStageAnchor CreateCustomStageAnchor(
        const glm::vec3& floorPosEngine,
        float headingYawEngineRad,
        float defaultEyeHeightM,
        bool seatedMode,
        const std::string& label)
    {
        VrStageAnchor anchor{};
        anchor.floorOriginEngine = floorPosEngine;
        anchor.stageYawRad = headingYawEngineRad;
        anchor.defaultEyeHeightM = std::max(0.5f, defaultEyeHeightM);
        anchor.seatedMode = seatedMode;
        anchor.stationLabel = label;
        return anchor;
    }

    void RecenterStageAnchor(VrStageAnchor& anchor, const VrPose& currentHeadPoseStage)
    {
        // Forward direction of head in stage XZ plane.
        const glm::vec3 headFwd = currentHeadPoseStage.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
        const float horizLen = std::hypot(headFwd.x, headFwd.z);
        float headYaw = 0.0f;
        if (horizLen > 1e-4f)
        {
            // Angle around +Y rotating (0,0,-1) to (headFwd.x, 0, headFwd.z):
            // (-sin(yaw), -cos(yaw)) = (headFwd.x, headFwd.z) / horizLen
            headYaw = std::atan2(-headFwd.x / horizLen, -headFwd.z / horizLen);
        }

        // Undo current head yaw so driver faces straight down stage -Z (into the field).
        anchor.recenterYawRad = -headYaw;
        const glm::quat qRec = glm::angleAxis(anchor.recenterYawRad, glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::vec3 rotatedHeadPos = qRec * currentHeadPoseStage.position;

        // Zero XZ translation; preserve physical standing height unless seatedMode is enabled.
        const float yOffset = anchor.seatedMode
            ? (anchor.defaultEyeHeightM - currentHeadPoseStage.position.y)
            : 0.0f;
        anchor.recenterOffsetStage = glm::vec3(-rotatedHeadPos.x, yOffset, -rotatedHeadPos.z);
    }

    glm::mat4 BuildWorldFromStageMatrix(const VrStageAnchor& anchor)
    {
        const glm::mat4 worldFromAnchor =
            glm::translate(glm::mat4(1.0f), anchor.floorOriginEngine) *
            glm::rotate(glm::mat4(1.0f), anchor.stageYawRad, glm::vec3(0.0f, 1.0f, 0.0f));

        const glm::mat4 anchorFromStage =
            glm::translate(glm::mat4(1.0f), anchor.recenterOffsetStage) *
            glm::rotate(glm::mat4(1.0f), anchor.recenterYawRad, glm::vec3(0.0f, 1.0f, 0.0f));

        return worldFromAnchor * anchorFromStage;
    }

    VrPose TransformStagePoseToWorld(const VrStageAnchor& anchor, const VrPose& stagePose)
    {
        const glm::mat4 worldFromStage = BuildWorldFromStageMatrix(anchor);
        const glm::quat stageRot = glm::normalize(
            glm::angleAxis(anchor.stageYawRad + anchor.recenterYawRad, glm::vec3(0.0f, 1.0f, 0.0f)));

        VrPose out{};
        out.position = glm::vec3(worldFromStage * glm::vec4(stagePose.position, 1.0f));
        out.orientation = glm::normalize(stageRot * stagePose.orientation);
        return out;
    }

    void BuildStereoEyeViews(
        const VrStageAnchor& anchor,
        const std::array<VrPose, 2>& stageEyePoses,
        const std::array<VrFov, 2>& eyeFovs,
        float nearPlane,
        float farPlane,
        std::array<VrEyeView, 2>& outEyes,
        glm::mat4& outCyclopeanView,
        float& outUnionFovDeg,
        float& outUnionAspect)
    {
        for (int i = 0; i < 2; ++i)
        {
            const VrPose worldPose = TransformStagePoseToWorld(anchor, stageEyePoses[i]);
            const glm::mat4 worldFromEye =
                glm::translate(glm::mat4(1.0f), worldPose.position) *
                glm::mat4_cast(worldPose.orientation);

            outEyes[i].eyePosWorld = worldPose.position;
            outEyes[i].eyeRotWorld = worldPose.orientation;
            outEyes[i].viewMat = glm::inverse(worldFromEye);
            outEyes[i].projMat = CreateOpenXrProjection(eyeFovs[i], nearPlane, farPlane);
            outEyes[i].fov = eyeFovs[i];
        }

        // Cyclopean head view (midpoint between eyes) for single-pass shared shadow rendering.
        const glm::vec3 midPos = 0.5f * (outEyes[0].eyePosWorld + outEyes[1].eyePosWorld);
        const glm::quat midRot = glm::normalize(glm::slerp(outEyes[0].eyeRotWorld, outEyes[1].eyeRotWorld, 0.5f));
        const glm::mat4 worldFromMid =
            glm::translate(glm::mat4(1.0f), midPos) * glm::mat4_cast(midRot);
        outCyclopeanView = glm::inverse(worldFromMid);

        const float minLeft = std::min(eyeFovs[0].angleLeft, eyeFovs[1].angleLeft);
        const float maxRight = std::max(eyeFovs[0].angleRight, eyeFovs[1].angleRight);
        const float minDown = std::min(eyeFovs[0].angleDown, eyeFovs[1].angleDown);
        const float maxUp = std::max(eyeFovs[0].angleUp, eyeFovs[1].angleUp);

        const float vertSpanRad = std::clamp(maxUp - minDown, 0.5f, 2.6f);
        const float horizSpanRad = std::clamp(maxRight - minLeft, 0.5f, 2.8f);
        outUnionFovDeg = vertSpanRad * kRadToDeg;
        outUnionAspect = std::tan(0.5f * horizSpanRad) / std::max(1e-4f, std::tan(0.5f * vertSpanRad));
    }

    VrHudQuadTransform MakeDefaultDriverStationHudQuad()
    {
        VrHudQuadTransform q{};
        // Positioned like a real Driver Station laptop shelf: 0.85 m forward, 1.10 m high,
        // tilted 28 degrees upward toward the standing driver's eyes.
        q.posInStage = glm::vec3(0.0f, 1.10f, -0.85f);
        q.rotInStage = glm::angleAxis(-28.0f * kDegToRad, glm::vec3(1.0f, 0.0f, 0.0f));
        q.sizeMeters = glm::vec2(0.76f, 0.48f);
        return q;
    }
}
