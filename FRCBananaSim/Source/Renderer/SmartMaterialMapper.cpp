/**
 * @file SmartMaterialMapper.cpp
 * @brief Implementation of semantic PBR inference for raw CAD .glb exports and override resolution.
 */

#include "Renderer/SmartMaterialMapper.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <unordered_map>

namespace FRCBananaSim::Renderer
{
namespace
{
    std::string ToLowerAscii(const std::string& s)
    {
        std::string out = s;
        for (char& c : out)
        {
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        return out;
    }

    bool ContainsAny(const std::string& haystack, std::initializer_list<const char*> needles)
    {
        for (const char* n : needles)
        {
            if (haystack.find(n) != std::string::npos) return true;
        }
        return false;
    }

    bool IsNeutralGreyMetalColor(const glm::vec4& c)
    {
        const float mx = std::max({ c.r, c.g, c.b });
        const float mn = std::min({ c.r, c.g, c.b });
        const float sat = mx - mn;
        return sat < 0.08f && mx >= 0.25f && mx <= 0.85f;
    }

    bool IsBrightAllianceColor(const glm::vec4& c)
    {
        const bool brightRed = (c.r > 0.72f && c.g < 0.28f && c.b < 0.28f);
        const bool brightBlue = (c.b > 0.72f && c.r < 0.28f && c.g < 0.45f);
        return brightRed || brightBlue;
    }

    AllianceLinkType DetectAllianceLinkFromHint(const std::string& lowerHint, const glm::vec4& c)
    {
        if (lowerHint.find("red") != std::string::npos || (c.r > 0.65f && c.b < 0.30f))
        {
            return AllianceLinkType::ForceRed;
        }
        if (lowerHint.find("blue") != std::string::npos || (c.b > 0.65f && c.r < 0.30f))
        {
            return AllianceLinkType::ForceBlue;
        }
        return AllianceLinkType::MatchSync;
    }

    void ApplyArchetypeDefaults(MaterialArchetype arch, ResolvedMaterial& mat)
    {
        mat.archetype = arch;
        mat.wearCategory = SmartMaterialMapper::ArchetypeWearCategory(arch);

        switch (arch)
        {
        case MaterialArchetype::Polycarbonate:
            mat.metallicFactor = 0.0f;
            mat.roughnessFactor = 0.08f;
            mat.clearcoatFactor = 0.90f;
            mat.clearcoatRoughnessFactor = 0.05f;
            mat.ior = 1.58f;
            mat.specularFactor = 1.0f;
            mat.scratchMultiplier = 1.35f;
            break;

        case MaterialArchetype::Carpet:
            mat.metallicFactor = 0.0f;
            mat.roughnessFactor = 0.92f;
            mat.clearcoatFactor = 0.0f;
            mat.specularFactor = 0.22f;
            mat.carpetWeaveStrength = 0.65f;
            mat.scratchMultiplier = 0.35f;
            break;

        case MaterialArchetype::AluminumMetal:
            mat.metallicFactor = 0.88f;
            mat.roughnessFactor = 0.30f;
            mat.clearcoatFactor = 0.0f;
            mat.scratchMultiplier = 1.15f;
            break;

        case MaterialArchetype::DarkSteel:
            mat.metallicFactor = 0.82f;
            mat.roughnessFactor = 0.38f;
            mat.clearcoatFactor = 0.0f;
            mat.scratchMultiplier = 1.0f;
            break;

        case MaterialArchetype::TapeFabric:
            mat.metallicFactor = 0.0f;
            mat.roughnessFactor = 0.62f;
            mat.clearcoatFactor = 0.0f;
            mat.specularFactor = 0.45f;
            mat.scratchMultiplier = 0.45f;
            break;

        case MaterialArchetype::RubberUrethane:
            mat.metallicFactor = 0.0f;
            mat.roughnessFactor = 0.68f;
            mat.clearcoatFactor = 0.0f;
            mat.specularFactor = 0.42f;
            mat.scratchMultiplier = 0.40f;
            break;

        case MaterialArchetype::PlasticComposite:
            mat.metallicFactor = 0.0f;
            mat.roughnessFactor = 0.42f;
            mat.clearcoatFactor = 0.12f;
            mat.clearcoatRoughnessFactor = 0.22f;
            mat.scratchMultiplier = 0.90f;
            break;

        case MaterialArchetype::AllianceEmissive:
            mat.metallicFactor = 0.05f;
            mat.roughnessFactor = 0.22f;
            mat.clearcoatFactor = 0.65f;
            mat.clearcoatRoughnessFactor = 0.08f;
            mat.emissiveFactor = glm::vec3(mat.baseColorFactor);
            mat.emissiveStrength = 2.2f;
            mat.scratchMultiplier = 0.35f;
            break;

        case MaterialArchetype::Default:
            mat.metallicFactor = 0.08f;
            mat.roughnessFactor = 0.55f;
            mat.scratchMultiplier = 0.75f;
            break;
        }
    }
} // namespace

MaterialArchetype SmartMaterialMapper::ClassifyArchetype(
    const std::string& materialName,
    const std::string& nodeNameHint,
    const glm::vec4& baseColor,
    GlbAlphaMode alphaMode)
{
    const std::string hint = ToLowerAscii(materialName + " " + nodeNameHint);

    if (alphaMode == GlbAlphaMode::Blend || baseColor.a < 0.985f ||
        ContainsAny(hint, { "polycarb", "lexan", "window", "shield", "acrylic", "glass", "clear", "hood" }))
    {
        if (ContainsAny(hint, { "polycarb", "lexan", "window", "shield", "acrylic", "glass", "clear" }) ||
            alphaMode == GlbAlphaMode::Blend || baseColor.a < 0.985f)
        {
            return MaterialArchetype::Polycarbonate;
        }
    }

    if (ContainsAny(hint, { "alliance", "led", "light", "emissive", "strip", "beacon", "indicator", "neon" }))
    {
        if (IsBrightAllianceColor(baseColor) || ContainsAny(hint, { "led", "beacon", "emissive", "indicator" }))
        {
            return MaterialArchetype::AllianceEmissive;
        }
    }

    if (ContainsAny(hint, { "carpet", "turf", "floor", "matting" }))
    {
        return MaterialArchetype::Carpet;
    }

    if (ContainsAny(hint, { "tape", "gaffer", "bumper", "cordura", "fabric", "vinyl", "nylon", "net" }))
    {
        return MaterialArchetype::TapeFabric;
    }

    if (ContainsAny(hint, { "rubber", "wheel", "tread", "colson", "urethane", "roller", "silicone", "grip", "belt" }))
    {
        return MaterialArchetype::RubberUrethane;
    }

    if (ContainsAny(hint, { "steel", "iron", "bolt", "screw", "fastener", "bearing", "axle", "shaft" }))
    {
        return MaterialArchetype::DarkSteel;
    }

    if (ContainsAny(hint, { "aluminum", "al ", "alum", "frame", "extrusion", "gusset", "plate", "bracket",
        "gear", "sprocket", "hub", "channel", "tube", "truss", "rail", "base_link", "side_plate", "mount", "metal" }))
    {
        return MaterialArchetype::AluminumMetal;
    }

    if (ContainsAny(hint, { "plastic", "abs", "petg", "pla", "hdpe", "delrin", "acetal", "print", "3d", "cover" }))
    {
        return MaterialArchetype::PlasticComposite;
    }

    if (IsNeutralGreyMetalColor(baseColor))
    {
        return (baseColor.r < 0.34f) ? MaterialArchetype::DarkSteel : MaterialArchetype::AluminumMetal;
    }

    return MaterialArchetype::PlasticComposite;
}

const char* SmartMaterialMapper::ArchetypeName(MaterialArchetype arch)
{
    switch (arch)
    {
    case MaterialArchetype::Default: return "Default";
    case MaterialArchetype::Polycarbonate: return "Polycarbonate";
    case MaterialArchetype::Carpet: return "FRC Carpet";
    case MaterialArchetype::AluminumMetal: return "Aluminum / Metal";
    case MaterialArchetype::DarkSteel: return "Steel / Hardware";
    case MaterialArchetype::TapeFabric: return "Gaffer Tape / Fabric";
    case MaterialArchetype::RubberUrethane: return "Rubber / Urethane";
    case MaterialArchetype::PlasticComposite: return "Plastic / Polymer";
    case MaterialArchetype::AllianceEmissive: return "Alliance LED";
    }
    return "Default";
}

WearCategory SmartMaterialMapper::ArchetypeWearCategory(MaterialArchetype arch)
{
    switch (arch)
    {
    case MaterialArchetype::Polycarbonate: return WearCategory::Plastic;
    case MaterialArchetype::AluminumMetal:
    case MaterialArchetype::DarkSteel: return WearCategory::Metal;
    case MaterialArchetype::Carpet: return WearCategory::Carpet;
    case MaterialArchetype::Default:
    case MaterialArchetype::TapeFabric:
    case MaterialArchetype::RubberUrethane:
    case MaterialArchetype::PlasticComposite:
    case MaterialArchetype::AllianceEmissive: return WearCategory::Matte;
    }
    return WearCategory::Matte;
}

void SmartMaterialMapper::ResolveSceneMaterials(
    const GlbPbrScene& scene,
    const SmartPbrSettings& smartSettings,
    const RenderProfileStore* store,
    const std::string& fieldKey,
    const std::string& robotKey,
    const std::string& assetScopePrefix,
    std::vector<ResolvedMaterial>& outMaterials,
    std::vector<int>& outInstanceMaterialIndices)
{
    outMaterials.clear();
    outInstanceMaterialIndices.assign(scene.instances.size(), 0);

    if (scene.materials.empty()) return;

    struct BucketKey
    {
        int srcMatIdx = 0;
        int archetypeInt = 0;
        bool operator==(const BucketKey& o) const
        {
            return srcMatIdx == o.srcMatIdx && archetypeInt == o.archetypeInt;
        }
    };
    struct BucketHash
    {
        size_t operator()(const BucketKey& k) const
        {
            return (static_cast<size_t>(k.srcMatIdx) * 1315423911u) ^ static_cast<size_t>(k.archetypeInt * 2654435761u);
        }
    };

    std::unordered_map<BucketKey, int, BucketHash> bucketToResolved;

    for (size_t instIdx = 0; instIdx < scene.instances.size(); ++instIdx)
    {
        const auto& inst = scene.instances[instIdx];
        const int srcIdx = std::clamp(inst.materialIndex, 0, static_cast<int>(scene.materials.size()) - 1);
        const GlbMaterialDesc& srcMat = scene.materials[srcIdx];

        const bool hasTextures = srcMat.HasAnyTexture();
        const bool isUnconfiguredCad = !hasTextures
            && srcMat.metallicFactor <= 0.001f
            && srcMat.roughnessFactor >= 0.99f;
        const bool useInference = smartSettings.enabled && (isUnconfiguredCad || scene.isOnshape || !hasTextures);

        MaterialArchetype arch = MaterialArchetype::Default;
        const std::string nodeHint = inst.nodeName + " " + inst.parentName;
        if (useInference && !srcMat.isInvisibleHelper)
        {
            arch = ClassifyArchetype(srcMat.name, nodeHint, srcMat.baseColorFactor, srcMat.alphaMode);
        }

        // Textured or explicit glTF PBR materials stay 1:1 with sourceMaterialIndex
        const int archBucket = (useInference && !hasTextures) ? static_cast<int>(arch) : 0;
        const BucketKey bkey{ srcIdx, archBucket };

        auto it = bucketToResolved.find(bkey);
        int resolvedIdx = -1;
        if (it == bucketToResolved.end())
        {
            resolvedIdx = static_cast<int>(outMaterials.size());
            bucketToResolved[bkey] = resolvedIdx;

            ResolvedMaterial rm;
            rm.sourceMaterialIndex = srcIdx;
            rm.sampleNodeName = inst.nodeName;
            rm.baseColorFactor = srcMat.baseColorFactor;
            rm.metallicFactor = srcMat.metallicFactor;
            rm.roughnessFactor = srcMat.roughnessFactor;
            rm.clearcoatFactor = srcMat.clearcoatFactor;
            rm.clearcoatRoughnessFactor = srcMat.clearcoatRoughnessFactor;
            rm.ior = srcMat.ior;
            rm.specularFactor = srcMat.specularFactor;
            rm.specularColorFactor = srcMat.specularColorFactor;
            rm.emissiveFactor = srcMat.emissiveFactor;
            rm.emissiveStrength = srcMat.emissiveStrength;
            rm.alphaMode = srcMat.alphaMode;
            rm.alphaCutoff = srcMat.alphaCutoff;
            // CAD exports mark everything double-sided; only transparent
            // (BLEND / alpha<1) sheets need back faces. Opaque solids cull.
            // Per-material studio overrides below can still force it back on.
            rm.doubleSided = (srcMat.alphaMode == GlbAlphaMode::Blend || srcMat.baseColorFactor.a < 0.999f)
                && (srcMat.doubleSided || smartSettings.doubleSidedFallback);
            rm.unlit = srcMat.unlit;
            rm.isInvisibleHelper = srcMat.isInvisibleHelper;

            rm.baseColorTexture = srcMat.baseColorTexture;
            rm.metallicRoughnessTexture = srcMat.metallicRoughnessTexture;
            rm.normalTexture = srcMat.normalTexture;
            rm.normalScale = srcMat.normalScale;
            rm.occlusionTexture = srcMat.occlusionTexture;
            rm.occlusionStrength = srcMat.occlusionStrength;
            rm.emissiveTexture = srcMat.emissiveTexture;
            rm.clearcoatTexture = srcMat.clearcoatTexture;
            rm.clearcoatRoughnessTexture = srcMat.clearcoatRoughnessTexture;
            rm.clearcoatNormalTexture = srcMat.clearcoatNormalTexture;
            rm.specularTexture = srcMat.specularTexture;
            rm.specularColorTexture = srcMat.specularColorTexture;

            if (hasTextures)
            {
                rm.sourceTag = "[glTF Texture]";
                rm.archetype = arch;
                rm.wearCategory = WearCategory::Matte;
            }
            else if (useInference)
            {
                rm.sourceTag = scene.isOnshape ? "[Onshape Inferred]" : "[CAD Inferred]";
                ApplyArchetypeDefaults(arch, rm);
                if (arch == MaterialArchetype::AllianceEmissive)
                {
                    rm.allianceLink = DetectAllianceLinkFromHint(ToLowerAscii(nodeHint), srcMat.baseColorFactor);
                }
            }
            else
            {
                rm.sourceTag = "[glTF PBR]";
                rm.wearCategory = WearCategory::Matte;
            }

            if (useInference && !hasTextures)
            {
                rm.materialKey = assetScopePrefix + "[" + std::to_string(srcIdx) + "] " + ArchetypeName(arch);
                rm.displayName = std::string(ArchetypeName(arch)) + " (#" + std::to_string(srcIdx) + ")";
            }
            else
            {
                rm.materialKey = assetScopePrefix + "[" + std::to_string(srcIdx) + "] " + srcMat.name;
                rm.displayName = srcMat.name + " (#" + std::to_string(srcIdx) + ")";
            }

            if (store)
            {
                if (const MaterialOverrideEntry* ov = store->FindEffectiveMaterialOverride(rm.materialKey, fieldKey, robotKey))
                {
                    rm.hasUserOverride = true;
                    rm.baseColorFactor = ov->baseColorFactor;
                    rm.metallicFactor = ov->metallicFactor;
                    rm.roughnessFactor = ov->roughnessFactor;
                    rm.clearcoatFactor = ov->clearcoatFactor;
                    rm.clearcoatRoughnessFactor = ov->clearcoatRoughnessFactor;
                    rm.emissiveFactor = ov->emissiveFactor;
                    rm.emissiveStrength = ov->emissiveStrength;
                    rm.baseColorFactor.a *= ov->alphaFactor;
                    rm.scratchMultiplier = ov->scratchMultiplier;
                    rm.doubleSided = ov->doubleSided;
                    rm.allianceLink = ov->allianceLink;
                    rm.isInvisibleHelper = (rm.alphaMode == GlbAlphaMode::Blend && rm.baseColorFactor.a <= 0.001f);
                }
            }

            outMaterials.push_back(std::move(rm));
        }
        else
        {
            resolvedIdx = it->second;
        }

        outMaterials[resolvedIdx].nodeUsageCount += 1;
        if (outMaterials[resolvedIdx].sampleNodeName.empty() && !inst.nodeName.empty())
        {
            outMaterials[resolvedIdx].sampleNodeName = inst.nodeName;
        }
        outInstanceMaterialIndices[instIdx] = resolvedIdx;
    }
}
} // namespace FRCBananaSim::Renderer
