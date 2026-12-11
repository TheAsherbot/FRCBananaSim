#pragma once
// Headless 3D preview geometry + orbit camera for FieldBuilder.
// No GL/ImGui here so the projection and scene-building logic is
// unit-testable; FieldBuilderApplication only uploads/draws this.
//
// Scene space is the engine frame (+X right/north, +Y up, +Z toward
// Red, field center at origin) via Field::FieldCoords, matching Main.
#include "Field/FieldSchema.h"
#include "Field/FieldLoader.h"
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>
#include <string>
#include <utility>
#include <vector>
namespace FRCBananaSim::Tools::FieldBuilder {

struct PreviewBox {
    glm::vec3 center{0,0,0};       // engine frame, meters
    glm::vec3 halfExtents{0.5f,0.5f,0.5f};
    float yawDeg=0;                // around engine +Y
    glm::vec4 color{0.7f,0.7f,0.75f,1.0f};
    bool overlay=false;            // drawn even over a GLB visual
};
struct PreviewCylinder {
    glm::vec3 center{0,0,0};
    float radius=0.5f, halfHeight=0.5f;
    glm::vec4 color{0.3f,0.4f,0.9f,0.45f};
    bool overlay=true;
};
struct PreviewScene {
    std::vector<PreviewBox> boxes;
    std::vector<PreviewCylinder> cylinders;
    std::vector<std::pair<glm::vec3,std::string>> labels; // world pos, text
};

// Field plane + center line + alliance walls, colliders as boxes with
// real height/yaw, scoring zones (cylinder or box), piece spawns,
// alliance stations with heading tick, AprilTag plates when loaded.
PreviewScene BuildPreviewScene(const Field::FieldManifest& m,
                               const std::vector<Field::AprilTag>& tags);

// Model matrix placing a field visual.glb flat on the carpet, centered.
// Onshape GLB is Z-up (x=length,y=width,z=height); glTF-standard is
// Y-up (x=length,y=height,z=width). Engine is x=width,y=up,z=length.
// Detected from bounds extents (smallest extent = height axis).
glm::mat4 GlbPreviewModelMatrix(glm::vec3 boundsMin, glm::vec3 boundsMax);

// Orbit camera around a target, same convention family as
// Renderer::Camera orbit mode (yaw/pitch/distance), panel-local so it
// can be driven by ImGui drag/wheel over the preview image.
struct OrbitCamera {
    glm::vec3 target{0,0,0};
    float yawDeg=-35.0f;    // 0 = eye on +Z (Red side), looking to center
    float pitchDeg=38.0f;   // elevation above horizon, clamped [5,85]
    float distance=20.0f;   // meters, clamped [3,80]
    float fovDeg=45.0f;
    glm::vec3 Eye() const;
    glm::mat4 View() const;
    glm::mat4 Projection(float aspect) const;
    void Drag(float dxPixels,float dyPixels);
    void Zoom(float wheelSteps);
    void FrameField(double lengthM,double widthM);
};

// World -> ImGui screen pixels inside a viewport rect. False when the
// point is behind the camera (labels must not wrap around).
bool ProjectToScreen(const glm::vec3& world,const glm::mat4& viewProj,
                     glm::vec2 viewportMin,glm::vec2 viewportSize,
                     glm::vec2& outScreen);
}
