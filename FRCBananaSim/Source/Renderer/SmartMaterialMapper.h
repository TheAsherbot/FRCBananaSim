/**
 * @file SmartMaterialMapper.h
 * @brief Semantic PBR inference for raw CAD .glb exports (Onshape / Fusion) and non-destructive material override resolution.
 */

#pragma once

#include "Renderer/GlbMeshLoader.h"
#include "Renderer/RenderSettings.h"

#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <string>
#include <vector>

namespace FRCBananaSim::Renderer
{
    enum class MaterialArchetype : int
    {
        Default = 0,
        Polycarbonate = 1,
        Carpet = 2,
        AluminumMetal = 3,
        DarkSteel = 4,
        TapeFabric = 5,
        RubberUrethane = 6,
        PlasticComposite = 7,
        AllianceEmissive = 8
    };

    enum class WearCategory : int
    {
        None = 0,
        Plastic = 1,
        Metal = 2,
        Carpet = 3,
        Matte = 4
    };

    struct ResolvedMaterial
    {
        std::string materialKey;
        std::string displayName;
        std::string sourceTag;
        std::string sampleNodeName;

        int sourceMaterialIndex = -1;
        size_t nodeUsageCount = 0;

        MaterialArchetype archetype = MaterialArchetype::Default;
        WearCategory wearCategory = WearCategory::Matte;

        glm::vec4 baseColorFactor{ 0.65f, 0.68f, 0.72f, 1.0f };
        float metallicFactor = 0.0f;
        float roughnessFactor = 0.55f;
        float clearcoatFactor = 0.0f;
        float clearcoatRoughnessFactor = 0.1f;
        float ior = 1.5f;
        float specularFactor = 1.0f;
        glm::vec3 specularColorFactor{ 1.0f };

        glm::vec3 emissiveFactor{ 0.0f };
        float emissiveStrength = 1.0f;

        GlbAlphaMode alphaMode = GlbAlphaMode::Opaque;
        float alphaCutoff = 0.5f;
        bool doubleSided = false;
        bool unlit = false;
        bool isInvisibleHelper = false;

        float scratchMultiplier = 1.0f;
        float carpetWeaveStrength = 0.0f;
        AllianceLinkType allianceLink = AllianceLinkType::None;
        bool hasUserOverride = false;

        // Bound texture indices into GlbPbrScene::textures (-1 = unbound)
        GlbTextureBinding baseColorTexture;
        GlbTextureBinding metallicRoughnessTexture;
        GlbTextureBinding normalTexture;
        float normalScale = 1.0f;
        GlbTextureBinding occlusionTexture;
        float occlusionStrength = 1.0f;
        GlbTextureBinding emissiveTexture;
        GlbTextureBinding clearcoatTexture;
        GlbTextureBinding clearcoatRoughnessTexture;
        GlbTextureBinding clearcoatNormalTexture;
        GlbTextureBinding specularTexture;
        GlbTextureBinding specularColorTexture;
    };

    class SmartMaterialMapper
    {
    public:
        /**
         * @brief Infers semantic archetype from material metadata, node hierarchy hints, and baseColorFactor.
         */
        static MaterialArchetype ClassifyArchetype(
            const std::string& materialName,
            const std::string& nodeNameHint,
            const glm::vec4& baseColor,
            GlbAlphaMode alphaMode);

        /**
         * @brief Resolves materials for a loaded GlbPbrScene, splitting shared Onshape RGBA materials by semantic archetype when needed.
         * @param assetScopePrefix Optional prefix (e.g., "field:" or "robot:base_link:") for unique material keys.
         */
        static void ResolveSceneMaterials(
            const GlbPbrScene& scene,
            const SmartPbrSettings& smartSettings,
            const RenderProfileStore* store,
            const std::string& fieldKey,
            const std::string& robotKey,
            const std::string& assetScopePrefix,
            std::vector<ResolvedMaterial>& outMaterials,
            std::vector<int>& outInstanceMaterialIndices);

        static const char* ArchetypeName(MaterialArchetype arch);
        static WearCategory ArchetypeWearCategory(MaterialArchetype arch);
    };
}
