/**
 * @file GlbMeshLoader.h
 * @brief CPU-side binary glTF 2.0 (.glb) parser with full PBR, KHR extensions, stb_image decoding, and instanced scene graph.
 */

#pragma once

#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace FRCBananaSim::Renderer
{
    // Legacy flat submesh representation kept for FieldBuilder, DualViewport3D, and bounds tests.
    struct GlbSubMesh
    {
        std::vector<glm::vec3> positions, normals;
        std::vector<uint32_t> indices;
        glm::vec4 baseColor{ 0.62f, 0.66f, 0.72f, 1.0f };
    };

    struct LoadedGlbModel
    {
        std::vector<GlbSubMesh> subMeshes;
        glm::vec3 boundsMin{ 0.0f }, boundsMax{ 0.0f };
        bool Empty() const { return subMeshes.empty(); }
    };

    bool LoadGlbModel(const std::filesystem::path& path, LoadedGlbModel& out);
    bool LoadGlbForRender(const std::filesystem::path& path, LoadedGlbModel& out);

    // Dense-cluster bounds of a GLB triangle sample: excludes detached outlier
    // tables/geometry so centering aligns on the main field rectangle.
    struct GlbRobustBounds { glm::vec3 mn{ 0, 0, 0 }, mx{ 0, 0, 0 }; bool valid = false; };
    struct GlbSamplePoint { glm::vec3 pos{ 0, 0, 0 }; float weight = 1.0f; };
    GlbRobustBounds ComputeRobustGlbBounds(const std::vector<GlbSamplePoint>& samples);
    GlbRobustBounds ComputeRobustGlbBounds(const LoadedGlbModel& model);

    // Engine-frame model matrix placing a field visual.glb flat on y=0,
    // rotated from GLB axis convention, centered by bounds, and shifted by
    // FieldManifest::visualOffsetM / visualYawDeg.
    glm::mat4 GlbFieldModelMatrix(glm::vec3 boundsMin, glm::vec3 boundsMax);
    glm::mat4 GlbFieldModelMatrix(glm::vec3 boundsMin, glm::vec3 boundsMax,
        const GlbRobustBounds& robust,
        glm::dvec3 visualOffsetM, double visualYawDeg);

    // -------------------------------------------------------------------------
    // Block 9: Full glTF 2.0 + KHR Extensions + GPU-Instanced Scene Structures
    // -------------------------------------------------------------------------

    enum class GlbAlphaMode : uint8_t
    {
        Opaque = 0,
        Mask = 1,
        Blend = 2
    };

    struct GlbSamplerDesc
    {
        int minFilter = 9987; // GL_LINEAR_MIPMAP_LINEAR
        int magFilter = 9729; // GL_LINEAR
        int wrapS = 10497;    // GL_REPEAT
        int wrapT = 10497;    // GL_REPEAT
    };

    struct GlbTextureData
    {
        std::string name;
        int width = 0;
        int height = 0;
        bool srgb = true;
        std::vector<uint8_t> rgba8;
        GlbSamplerDesc sampler;
    };

    struct GlbTextureBinding
    {
        int textureIndex = -1;
        int texCoord = 0;
        bool hasTransform = false;
        glm::vec2 offset{ 0.0f, 0.0f };
        glm::vec2 scale{ 1.0f, 1.0f };
        float rotationRad = 0.0f;

        bool IsBound() const { return textureIndex >= 0; }
    };

    struct GlbMaterialDesc
    {
        std::string name;
        glm::vec4 baseColorFactor{ 0.62f, 0.66f, 0.72f, 1.0f };
        float metallicFactor = 0.0f;
        float roughnessFactor = 1.0f;
        glm::vec3 emissiveFactor{ 0.0f, 0.0f, 0.0f };
        GlbAlphaMode alphaMode = GlbAlphaMode::Opaque;
        float alphaCutoff = 0.5f;
        bool doubleSided = false;

        // Standard glTF 2.0 textures
        GlbTextureBinding baseColorTexture;
        GlbTextureBinding metallicRoughnessTexture;
        GlbTextureBinding normalTexture;
        float normalScale = 1.0f;
        GlbTextureBinding occlusionTexture;
        float occlusionStrength = 1.0f;
        GlbTextureBinding emissiveTexture;

        // KHR_materials_clearcoat
        bool hasClearcoat = false;
        float clearcoatFactor = 0.0f;
        float clearcoatRoughnessFactor = 0.0f;
        GlbTextureBinding clearcoatTexture;
        GlbTextureBinding clearcoatRoughnessTexture;
        GlbTextureBinding clearcoatNormalTexture;

        // KHR_materials_emissive_strength
        float emissiveStrength = 1.0f;

        // KHR_materials_unlit
        bool unlit = false;

        // KHR_materials_specular & KHR_materials_ior
        float ior = 1.5f;
        float specularFactor = 1.0f;
        glm::vec3 specularColorFactor{ 1.0f, 1.0f, 1.0f };
        GlbTextureBinding specularTexture;
        GlbTextureBinding specularColorTexture;

        bool isInvisibleHelper = false;

        bool HasAnyTexture() const
        {
            return baseColorTexture.IsBound()
                || metallicRoughnessTexture.IsBound()
                || normalTexture.IsBound()
                || occlusionTexture.IsBound()
                || emissiveTexture.IsBound()
                || clearcoatTexture.IsBound()
                || clearcoatRoughnessTexture.IsBound()
                || clearcoatNormalTexture.IsBound()
                || specularTexture.IsBound()
                || specularColorTexture.IsBound();
        }
    };

    struct GlbVertex
    {
        glm::vec3 position{ 0.0f };
        glm::vec3 normal{ 0.0f, 1.0f, 0.0f };
        glm::vec2 texCoord0{ 0.0f, 0.0f };
        glm::vec2 texCoord1{ 0.0f, 0.0f };
        glm::vec4 tangent{ 1.0f, 0.0f, 0.0f, 1.0f };
        glm::vec4 color0{ 1.0f, 1.0f, 1.0f, 1.0f };
    };

    struct GlbMeshPrimitive
    {
        std::vector<GlbVertex> vertices;
        std::vector<uint32_t> indices;
        int materialIndex = -1;
        glm::vec3 boundsMin{ 0.0f };
        glm::vec3 boundsMax{ 0.0f };
        size_t sourceTriangleCount = 0;
        bool hasTexCoord0 = false;
        bool hasVertexColors = false;
    };

    struct GlbMeshData
    {
        std::string name;
        std::vector<GlbMeshPrimitive> primitives;
    };

    struct GlbMeshInstance
    {
        std::string nodeName;
        std::string parentName;
        glm::mat4 worldTransform{ 1.0f };
        int meshIndex = -1;
        int primitiveIndex = -1;
        int materialIndex = -1;
        bool isOnshapeBody = false;
    };

    struct GlbPbrScene
    {
        std::string sourcePath;
        std::string generator;
        bool isOnshape = false;
        bool flippedX = false;

        std::vector<GlbTextureData> textures;
        std::vector<GlbMaterialDesc> materials;
        std::vector<GlbMeshData> meshes;
        std::vector<GlbMeshInstance> instances;

        glm::vec3 boundsMin{ 0.0f };
        glm::vec3 boundsMax{ 0.0f };
        GlbRobustBounds robustBounds;
        size_t totalUniqueTriangles = 0;
        size_t totalInstancedTriangles = 0;

        bool Empty() const { return meshes.empty() || instances.empty(); }
    };

    /**
     * @brief Loads a binary glTF 2.0 (.glb) into an instanced PBR scene with full material, texture, and KHR extension support.
     * @param path Path to the .glb file.
     * @param outScene Populated instanced PBR scene.
     * @param enableRenderLod When true, simplifies ultra-dense meshes while preserving instancing, UVs, normals, and materials.
     */
    bool LoadGlbPbrScene(const std::filesystem::path& path, GlbPbrScene& outScene, bool enableRenderLod = true);
}
