
#pragma once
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
}
