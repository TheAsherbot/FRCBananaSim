
#pragma once
#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>
#include <cstdint>
#include <filesystem>
#include <vector>
namespace FRCBananaSim::Renderer {
// CPU-side binary glTF 2.0 parser shared by Renderer, DualViewport3D,
// FieldBuilder, and headless bounds validation. No GL dependency.
struct GlbSubMesh {
    std::vector<glm::vec3> positions, normals;
    std::vector<uint32_t> indices;
    glm::vec4 baseColor{0.62f,0.66f,0.72f,1.0f};
};
struct LoadedGlbModel {
    std::vector<GlbSubMesh> subMeshes;
    glm::vec3 boundsMin{0,0,0}, boundsMax{0,0,0};
    bool Empty() const { return subMeshes.empty(); }
};
bool LoadGlbModel(const std::filesystem::path& path, LoadedGlbModel& out);
// Fast render-only loader: simplifies dense CAD assemblies (>= 25k tris) via
// per-mesh normal-preserving vertex clustering while leaving small GLBs lossless.
bool LoadGlbForRender(const std::filesystem::path& path, LoadedGlbModel& out);

// Dense-cluster bounds of a GLB triangle sample: excludes detached outlier
// tables/geometry so centering aligns on the main field rectangle.
struct GlbRobustBounds { glm::vec3 mn{0,0,0}, mx{0,0,0}; bool valid=false; };
struct GlbSamplePoint { glm::vec3 pos{0,0,0}; float weight=1.0f; };
GlbRobustBounds ComputeRobustGlbBounds(const std::vector<GlbSamplePoint>& samples);
GlbRobustBounds ComputeRobustGlbBounds(const LoadedGlbModel& model);

// Engine-frame model matrix placing a field visual.glb flat on y=0,
// rotated from GLB axis convention, centered by bounds, and shifted by
// FieldManifest::visualOffsetM / visualYawDeg.
glm::mat4 GlbFieldModelMatrix(glm::vec3 boundsMin, glm::vec3 boundsMax);
glm::mat4 GlbFieldModelMatrix(glm::vec3 boundsMin, glm::vec3 boundsMax,
                              const GlbRobustBounds& robust,
                              glm::dvec3 visualOffsetM, double visualYawDeg);
}
