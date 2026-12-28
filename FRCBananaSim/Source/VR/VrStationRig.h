/**
 * @file VrStationRig.h
 * @brief 1:1 human-scale Driver Station floor anchoring, 6-DOF walking transforms, recenter, and OpenXR projection math.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Field/FieldSchema.h"
#include "VR/VrTypes.h"

#include <array>
#include <glm/mat4x4.hpp>

namespace FRCBananaSim::VR
{
    /**
     * @brief Builds an asymmetric OpenGL NDC [-1, 1] perspective projection matrix from OpenXR FOV angles.
     */
    glm::mat4 CreateOpenXrProjection(const VrFov& fov, float nearPlane, float farPlane);

    /**
     * @brief Computes the 1:1 floor-anchored stage transform for a field's AllianceStationPose.
     *
     * Floor origin sits at (camXM, camYM, 0) in WPILib NWU converted to Engine meters,
     * with OpenXR -Z forward aligned to camHeadingDeg into the field.
     */
    VrStageAnchor ComputeStationStageAnchor(
        const Field::FieldManifest& manifest,
        Control::AllianceStation station,
        bool seatedMode = false);

    /**
     * @brief Creates a custom stage anchor anywhere in Engine world space (for spectator/free-spawn placement).
     */
    VrStageAnchor CreateCustomStageAnchor(
        const glm::vec3& floorPosEngine,
        float headingYawEngineRad,
        float defaultEyeHeightM = 1.65f,
        bool seatedMode = false,
        const std::string& label = "Custom");

    /**
     * @brief Updates anchor.recenterOffsetStage and anchor.recenterYawRad so the driver's
     *        current room pose snaps cleanly to the station center facing into the field.
     */
    void RecenterStageAnchor(VrStageAnchor& anchor, const VrPose& currentHeadPoseStage);

    /**
     * @brief Computes the full rigid transform mapping OpenXR Stage space -> FRCBananaSim Engine world space.
     */
    glm::mat4 BuildWorldFromStageMatrix(const VrStageAnchor& anchor);

    /**
     * @brief Transforms a 6-DOF pose from OpenXR Stage space into Engine world space.
     */
    VrPose TransformStagePoseToWorld(const VrStageAnchor& anchor, const VrPose& stagePose);

    /**
     * @brief Converts left/right OpenXR stage poses + FOVs into world-space eye views and a cyclopean
     *        view/FOV suitable for single-pass shared shadow rendering.
     */
    void BuildStereoEyeViews(
        const VrStageAnchor& anchor,
        const std::array<VrPose, 2>& stageEyePoses,
        const std::array<VrFov, 2>& eyeFovs,
        float nearPlane,
        float farPlane,
        std::array<VrEyeView, 2>& outEyes,
        glm::mat4& outCyclopeanView,
        float& outUnionFovDeg,
        float& outUnionAspect);

    /**
     * @brief Returns the default virtual Driver Station HUD quad transform (tilted like a DS laptop at the shelf).
     */
    VrHudQuadTransform MakeDefaultDriverStationHudQuad();
}
