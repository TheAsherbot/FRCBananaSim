/**
 * @file Block9RenderTests.cpp
 * @brief Automated verification for Block 9 rendering, glTF 2.0 PBR, smart material mapping, lighting rig, and OpenGL 3.3 pipeline.
 */

#include "Renderer/Block9RenderTests.h"

#include "Renderer/ArenaLightingRig.h"
#include "Renderer/GlbMeshLoader.h"
#include "Renderer/RenderSettings.h"
#include "Renderer/Renderer.h"
#include "Renderer/ShaderLibrary.h"
#include "Renderer/SmartMaterialMapper.h"

#include <glad/glad.h>
#include <glm/gtc/matrix_transform.hpp>
#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>

namespace FRCBananaSim::Tests
{
namespace
{
    // Valid 1x1 RGBA (255, 128, 64, 255) PNG (70 bytes)
    const uint8_t kMinimal1x1Png[] = {
        0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A,
        0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
        0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
        0x08, 0x06, 0x00, 0x00, 0x00, 0x1F, 0x15, 0xC4,
        0x89, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x44, 0x41,
        0x54, 0x78, 0x9C, 0x63, 0xF8, 0xDF, 0xE0, 0xF0,
        0x1F, 0x00, 0x07, 0x00, 0x02, 0xBF, 0x2B, 0xD7,
        0xC7, 0xE2, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45,
        0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82
    };

    std::filesystem::path WriteSyntheticKhrGlb(const std::filesystem::path& outPath)
    {
        std::vector<uint8_t> bin;
        auto appendBytes = [&](const void* data, size_t sz) -> std::pair<uint32_t, uint32_t>
        {
            while (bin.size() % 4 != 0) bin.push_back(0);
            const uint32_t off = static_cast<uint32_t>(bin.size());
            const auto* p = static_cast<const uint8_t*>(data);
            bin.insert(bin.end(), p, p + sz);
            return { off, static_cast<uint32_t>(sz) };
        };

        const float positions[9] = { 0.0f, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f,  0.0f, 1.0f, 0.0f };
        const float normals[9]   = { 0.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f };
        const float uvs[6]       = { 0.0f, 0.0f,  1.0f, 0.0f,  0.0f, 1.0f };
        const float colors[12]   = { 1,1,1,1,  0.9f,0.9f,0.9f,1,  0.8f,0.8f,0.8f,1 };
        const uint16_t indices[3] = { 0, 1, 2 };

        const auto bvPos = appendBytes(positions, sizeof(positions));
        const auto bvNrm = appendBytes(normals, sizeof(normals));
        const auto bvUv  = appendBytes(uvs, sizeof(uvs));
        const auto bvCol = appendBytes(colors, sizeof(colors));
        const auto bvIdx = appendBytes(indices, sizeof(indices));
        const auto bvImg = appendBytes(kMinimal1x1Png, sizeof(kMinimal1x1Png));
        while (bin.size() % 4 != 0) bin.push_back(0);

        nlohmann::json gltf = {
            { "asset", { { "version", "2.0" }, { "generator", "Block9Test" } } },
            { "buffers", { { { "byteLength", bin.size() } } } },
            { "bufferViews", {
                { { "buffer", 0 }, { "byteOffset", bvPos.first }, { "byteLength", bvPos.second } },
                { { "buffer", 0 }, { "byteOffset", bvNrm.first }, { "byteLength", bvNrm.second } },
                { { "buffer", 0 }, { "byteOffset", bvUv.first },  { "byteLength", bvUv.second } },
                { { "buffer", 0 }, { "byteOffset", bvCol.first }, { "byteLength", bvCol.second } },
                { { "buffer", 0 }, { "byteOffset", bvIdx.first }, { "byteLength", bvIdx.second } },
                { { "buffer", 0 }, { "byteOffset", bvImg.first }, { "byteLength", bvImg.second } }
            } },
            { "accessors", {
                { { "bufferView", 0 }, { "componentType", 5126 }, { "count", 3 }, { "type", "VEC3" } },
                { { "bufferView", 1 }, { "componentType", 5126 }, { "count", 3 }, { "type", "VEC3" } },
                { { "bufferView", 2 }, { "componentType", 5126 }, { "count", 3 }, { "type", "VEC2" } },
                { { "bufferView", 3 }, { "componentType", 5126 }, { "count", 3 }, { "type", "VEC4" } },
                { { "bufferView", 4 }, { "componentType", 5123 }, { "count", 3 }, { "type", "SCALAR" } }
            } },
            { "images", { { { "bufferView", 5 }, { "mimeType", "image/png" }, { "name", "tex1x1" } } } },
            { "samplers", { { { "magFilter", 9729 }, { "minFilter", 9987 }, { "wrapS", 10497 }, { "wrapT", 10497 } } } },
            { "textures", { { { "sampler", 0 }, { "source", 0 } } } },
            { "materials", {
                {
                    { "name", "ClearcoatTexMat" },
                    { "alphaMode", "MASK" },
                    { "alphaCutoff", 0.35f },
                    { "doubleSided", true },
                    { "pbrMetallicRoughness", {
                        { "baseColorFactor", { 0.9f, 0.2f, 0.1f, 1.0f } },
                        { "metallicFactor", 0.75f },
                        { "roughnessFactor", 0.25f },
                        { "baseColorTexture", {
                            { "index", 0 },
                            { "texCoord", 0 },
                            { "extensions", {
                                { "KHR_texture_transform", {
                                    { "offset", { 0.1f, 0.2f } },
                                    { "scale", { 2.0f, 3.0f } },
                                    { "rotation", 0.25f }
                                } }
                            } }
                        } }
                    } },
                    { "emissiveFactor", { 0.5f, 0.1f, 0.1f } },
                    { "extensions", {
                        { "KHR_materials_clearcoat", { { "clearcoatFactor", 0.85f }, { "clearcoatRoughnessFactor", 0.08f } } },
                        { "KHR_materials_emissive_strength", { { "emissiveStrength", 3.5f } } },
                        { "KHR_materials_ior", { { "ior", 1.58f } } },
                        { "KHR_materials_specular", { { "specularFactor", 0.9f }, { "specularColorFactor", { 0.9f, 0.95f, 1.0f } } } }
                    } }
                },
                {
                    { "name", "HelperZeroAlpha" },
                    { "alphaMode", "BLEND" },
                    { "pbrMetallicRoughness", { { "baseColorFactor", { 0.8f, 0.8f, 0.8f, 0.0f } } } }
                }
            } },
            { "meshes", {
                {
                    { "name", "TriMesh" },
                    { "primitives", {
                        {
                            { "attributes", { { "POSITION", 0 }, { "NORMAL", 1 }, { "TEXCOORD_0", 2 }, { "COLOR_0", 3 } } },
                            { "indices", 4 },
                            { "material", 0 }
                        }
                    } }
                }
            } },
            { "nodes", {
                { { "name", "InstA" }, { "mesh", 0 }, { "translation", { 1.0f, 0.0f, 0.0f } } },
                { { "name", "InstB" }, { "mesh", 0 }, { "translation", { -1.0f, 0.0f, 0.0f } } }
            } },
            { "scenes", { { { "nodes", { 0, 1 } } } } },
            { "scene", 0 }
        };

        std::string jsonStr = gltf.dump();
        while (jsonStr.size() % 4 != 0) jsonStr.push_back(' ');

        const uint32_t totalBytes = static_cast<uint32_t>(12 + 8 + jsonStr.size() + 8 + bin.size());
        std::ofstream ofs(outPath, std::ios::binary);
        auto writeU32 = [&](uint32_t v) { ofs.write(reinterpret_cast<const char*>(&v), 4); };
        writeU32(0x46546C67u);
        writeU32(2u);
        writeU32(totalBytes);
        writeU32(static_cast<uint32_t>(jsonStr.size()));
        writeU32(0x4E4F534Au);
        ofs.write(jsonStr.data(), jsonStr.size());
        writeU32(static_cast<uint32_t>(bin.size()));
        writeU32(0x004E4942u);
        ofs.write(reinterpret_cast<const char*>(bin.data()), bin.size());
        return outPath;
    }

    std::filesystem::path FindMaxQualityFieldGlb()
    {
        std::error_code ec;
        for (const auto* dir : { "FRCBananaSim/Resources/Fields", "Resources/Fields" })
        {
            if (!std::filesystem::exists(dir, ec)) continue;
            for (const auto& entry : std::filesystem::directory_iterator(dir, ec))
            {
                const std::string name = entry.path().filename().string();
                if (name.find("MAX QUALITY") != std::string::npos && entry.path().extension() == ".glb")
                {
                    return entry.path();
                }
            }
        }
        return {};
    }

    void TestGlbLoaderAndKhrExtensions(TestContext& ctx)
    {
        const std::filesystem::path tempGlb = std::filesystem::temp_directory_path() / "block9_synthetic_khr.glb";
        WriteSyntheticKhrGlb(tempGlb);

        Renderer::GlbPbrScene scene;
        TEST_EXPECT_TRUE(ctx, Renderer::LoadGlbPbrScene(tempGlb, scene, false));
        TEST_EXPECT_EQ(ctx, scene.meshes.size(), size_t(1));
        TEST_EXPECT_EQ(ctx, scene.instances.size(), size_t(2));
        TEST_EXPECT_EQ(ctx, scene.textures.size(), size_t(1));
        TEST_EXPECT_EQ(ctx, scene.textures[0].width, 1);
        TEST_EXPECT_EQ(ctx, scene.textures[0].height, 1);
        TEST_EXPECT_EQ(ctx, scene.textures[0].rgba8.size(), size_t(4));
        TEST_EXPECT_EQ(ctx, scene.materials.size(), size_t(2));

        const auto& m0 = scene.materials[0];
        TEST_EXPECT_EQ(ctx, static_cast<int>(m0.alphaMode), static_cast<int>(Renderer::GlbAlphaMode::Mask));
        TEST_EXPECT_TRUE(ctx, m0.doubleSided);
        TEST_EXPECT_TRUE(ctx, m0.hasClearcoat);
        TEST_EXPECT_NEAR(ctx, m0.clearcoatFactor, 0.85f, 1e-4f);
        TEST_EXPECT_NEAR(ctx, m0.emissiveStrength, 3.5f, 1e-4f);
        TEST_EXPECT_NEAR(ctx, m0.ior, 1.58f, 1e-4f);
        TEST_EXPECT_TRUE(ctx, m0.baseColorTexture.IsBound());
        TEST_EXPECT_TRUE(ctx, m0.baseColorTexture.hasTransform);
        TEST_EXPECT_NEAR(ctx, m0.baseColorTexture.scale.x, 2.0f, 1e-4f);

        TEST_EXPECT_TRUE(ctx, scene.materials[1].isInvisibleHelper);

        // Verify tangent synthesis populated finite unit tangents
        const auto& verts = scene.meshes[0].primitives[0].vertices;
        TEST_EXPECT_EQ(ctx, verts.size(), size_t(3));
        for (const auto& v : verts)
        {
            const float tlen = std::sqrt(v.tangent.x * v.tangent.x + v.tangent.y * v.tangent.y + v.tangent.z * v.tangent.z);
            TEST_EXPECT_NEAR(ctx, tlen, 1.0f, 1e-3f);
        }

        std::error_code ec;
        std::filesystem::remove(tempGlb, ec);

        // Inspect real 239.5 MB Onshape Field GLB if present in Resources
        const std::filesystem::path fieldGlb = FindMaxQualityFieldGlb();
        if (!fieldGlb.empty())
        {
            Renderer::GlbPbrScene fieldScene;
            TEST_EXPECT_TRUE(ctx, Renderer::LoadGlbPbrScene(fieldGlb, fieldScene, true));
            TEST_EXPECT_TRUE(ctx, fieldScene.isOnshape);
            TEST_EXPECT_EQ(ctx, fieldScene.meshes.size(), size_t(429));
            TEST_EXPECT_EQ(ctx, fieldScene.materials.size(), size_t(41));
            TEST_EXPECT_TRUE(ctx, fieldScene.instances.size() > 4000);
            TEST_EXPECT_TRUE(ctx, fieldScene.materials[26].isInvisibleHelper);
        }

        // Verify FRCBananaSim Fusion 360 Exporter robot GLBs preserve +X span without mirroring
        const std::filesystem::path shaftGlb = "FRCBananaSim/Resources/Robots/Robot Comp 2/Meshes/2_hex_shaft_36_length_v2_2.glb";
        if (std::filesystem::exists(shaftGlb, ec))
        {
            Renderer::GlbPbrScene shaftScene;
            TEST_EXPECT_TRUE(ctx, Renderer::LoadGlbPbrScene(shaftGlb, shaftScene, true));
            TEST_EXPECT_FALSE(ctx, shaftScene.flippedX);
            TEST_EXPECT_TRUE(ctx, shaftScene.boundsMin.x >= -0.01f);
            TEST_EXPECT_TRUE(ctx, shaftScene.boundsMax.x > 0.45f);
        }
    }

    void TestSmartMaterialMapper(TestContext& ctx)
    {
        using namespace Renderer;

        TEST_EXPECT_EQ(ctx,
            static_cast<int>(SmartMaterialMapper::ClassifyArchetype("0.9_0.9_0.9", "Polycarbonate Shield", { 0.9f,0.9f,0.9f,0.2f }, GlbAlphaMode::Blend)),
            static_cast<int>(MaterialArchetype::Polycarbonate));
        TEST_EXPECT_EQ(ctx,
            static_cast<int>(SmartMaterialMapper::ClassifyArchetype("0.3_0.3_0.3", "FE-2026-01: Playing Field Carpet", { 0.3f,0.3f,0.3f,1.0f }, GlbAlphaMode::Opaque)),
            static_cast<int>(MaterialArchetype::Carpet));
        TEST_EXPECT_EQ(ctx,
            static_cast<int>(SmartMaterialMapper::ClassifyArchetype("0.7_0.7_0.7", "Aluminum Extrusion 2x1", { 0.7f,0.7f,0.7f,1.0f }, GlbAlphaMode::Opaque)),
            static_cast<int>(MaterialArchetype::AluminumMetal));
        TEST_EXPECT_EQ(ctx,
            static_cast<int>(SmartMaterialMapper::ClassifyArchetype("1.0_1.0_1.0", "Gaffer Tape, White", { 1.0f,1.0f,1.0f,1.0f }, GlbAlphaMode::Opaque)),
            static_cast<int>(MaterialArchetype::TapeFabric));
        TEST_EXPECT_EQ(ctx,
            static_cast<int>(SmartMaterialMapper::ClassifyArchetype("0.1_0.1_0.1", "Colson Performa Wheel", { 0.1f,0.1f,0.1f,1.0f }, GlbAlphaMode::Opaque)),
            static_cast<int>(MaterialArchetype::RubberUrethane));

        // Build a synthetic Onshape scene sharing material 0 across Carpet & Aluminum nodes
        GlbPbrScene scene;
        scene.isOnshape = true;
        GlbMaterialDesc mat0;
        mat0.name = "0.5_0.5_0.5";
        mat0.baseColorFactor = { 0.5f, 0.5f, 0.5f, 1.0f };
        mat0.metallicFactor = 0.0f;
        mat0.roughnessFactor = 1.0f;
        scene.materials.push_back(mat0);

        GlbMeshInstance iCarpet;
        iCarpet.nodeName = "Playing Field Carpet";
        iCarpet.materialIndex = 0;
        GlbMeshInstance iAlum;
        iAlum.nodeName = "Aluminum Frame Rail";
        iAlum.materialIndex = 0;
        scene.instances = { iCarpet, iAlum };

        SmartPbrSettings smart;
        smart.enabled = true;
        std::vector<ResolvedMaterial> resolved;
        std::vector<int> instMatIdx;
        SmartMaterialMapper::ResolveSceneMaterials(scene, smart, nullptr, "", "", "field:", resolved, instMatIdx);

        TEST_EXPECT_EQ(ctx, resolved.size(), size_t(2));
        TEST_EXPECT_TRUE(ctx, instMatIdx[0] != instMatIdx[1]);
        const auto& rmCarpet = resolved[instMatIdx[0]];
        const auto& rmAlum = resolved[instMatIdx[1]];
        TEST_EXPECT_TRUE(ctx, rmCarpet.roughnessFactor > 0.85f);
        TEST_EXPECT_NEAR(ctx, rmCarpet.metallicFactor, 0.0f, 1e-4f);
        TEST_EXPECT_TRUE(ctx, rmAlum.metallicFactor > 0.75f);
        TEST_EXPECT_TRUE(ctx, rmAlum.roughnessFactor < 0.45f);
    }

    void TestArenaLightingRig(TestContext& ctx)
    {
        using namespace Renderer;

        const glm::vec3 warm = ArenaLightingRig::KelvinToLinearRgb(2700.0f);
        const glm::vec3 cool = ArenaLightingRig::KelvinToLinearRgb(6500.0f);
        TEST_EXPECT_TRUE(ctx, warm.r > warm.b * 1.8f);
        TEST_EXPECT_TRUE(ctx, cool.b > warm.b);

        for (int arr = 0; arr <= 4; ++arr)
        {
            for (int count : { 1, 4, 8, 12, 24 })
            {
                ArenaRigParams params;
                params.arrangement = static_cast<RigArrangement>(arr);
                params.lightCount = count;
                params.ceilingHeightM = 10.5f;
                const auto lights = ArenaLightingRig::GenerateArenaLights(params);
                TEST_EXPECT_EQ(ctx, lights.size(), static_cast<size_t>(count));
                for (const auto& l : lights)
                {
                    TEST_EXPECT_TRUE(ctx, std::isfinite(l.position.x) && std::isfinite(l.position.y) && std::isfinite(l.position.z));
                    const float dlen = std::sqrt(l.direction.x * l.direction.x + l.direction.y * l.direction.y + l.direction.z * l.direction.z);
                    TEST_EXPECT_NEAR(ctx, dlen, 1.0f, 1e-3f);
                    TEST_EXPECT_TRUE(ctx, l.intensity > 0.0f);
                }
            }
        }

        // Individual override merge check
        ArenaRigParams p;
        p.lightCount = 4;
        LightIndividualOverride ov;
        ov.index = 2;
        ov.enabled = false;
        ov.posOffset = { 1.25f, -0.5f, 0.0f };
        ov.intensityScale = 0.5f;
        p.individualOverrides.push_back(ov);

        const auto lights = ArenaLightingRig::GenerateArenaLights(p);
        TEST_EXPECT_FALSE(ctx, lights[2].enabled);
        TEST_EXPECT_TRUE(ctx, lights[0].enabled);
    }

    void TestRenderSettingsPersistence(TestContext& ctx)
    {
        using namespace Renderer;

        RenderProfileStore store;
        store.globalProfile = CreateVenuePreset(VenuePresetId::BroadcastStudio);
        store.activePresetName = store.globalProfile.profileName;
        store.globalProfile.rig.lightCount = 14;
        store.globalProfile.smartPbr.renderBumpersOnGlb = false;

        MaterialOverrideEntry fieldOv;
        fieldOv.baseColorFactor = { 0.2f, 0.4f, 0.8f, 1.0f };
        fieldOv.metallicFactor = 0.9f;
        fieldOv.roughnessFactor = 0.15f;
        store.fieldOverrides["Block_Field"]["field:[0] Aluminum / Metal"] = fieldOv;

        MaterialOverrideEntry robotOv;
        robotOv.clearcoatFactor = 0.95f;
        robotOv.allianceLink = AllianceLinkType::MatchSync;
        store.robotOverrides["Robot Comp 2"]["robot:base_link:[0] Aluminum / Metal"] = robotOv;

        const std::filesystem::path tmpJson = std::filesystem::temp_directory_path() / "block9_render_profiles_test.json";
        std::string err;
        TEST_EXPECT_TRUE(ctx, SaveRenderProfileStore(tmpJson, store, &err));

        RenderProfileStore reloaded;
        TEST_EXPECT_TRUE(ctx, LoadRenderProfileStore(tmpJson, reloaded, &err));
        TEST_EXPECT_EQ(ctx, reloaded.activePresetName, std::string("Broadcast Studio"));
        TEST_EXPECT_EQ(ctx, reloaded.globalProfile.rig.lightCount, 14);
        TEST_EXPECT_FALSE(ctx, reloaded.globalProfile.smartPbr.renderBumpersOnGlb);
        TEST_EXPECT_EQ(ctx, static_cast<int>(reloaded.globalProfile.fidelityTier), static_cast<int>(RenderFidelityTier::Ultra));

        const auto* effRobot = reloaded.FindEffectiveMaterialOverride(
            "robot:base_link:[0] Aluminum / Metal", "Block_Field", "Robot Comp 2");
        TEST_EXPECT_TRUE(ctx, effRobot != nullptr);
        if (effRobot)
        {
            TEST_EXPECT_NEAR(ctx, effRobot->clearcoatFactor, 0.95f, 1e-4f);
            TEST_EXPECT_EQ(ctx, static_cast<int>(effRobot->allianceLink), static_cast<int>(AllianceLinkType::MatchSync));
        }

        // Verify default first-launch preset is LowLegacy (Performance / Legacy Fast)
        {
            RenderProfileStore defStore;
            LoadRenderProfileStore(std::filesystem::temp_directory_path() / "nonexistent_block9_profiles.json", defStore);
            TEST_EXPECT_EQ(ctx, static_cast<int>(defStore.globalProfile.fidelityTier), static_cast<int>(RenderFidelityTier::LowLegacy));
            TEST_EXPECT_EQ(ctx, static_cast<int>(defStore.globalProfile.shadows.projectionMode), static_cast<int>(ShadowProjectionMode::Off));
        }

        std::error_code ec;
        std::filesystem::remove(tmpJson, ec);
    }

    void TestGpuShaderAndPipelineSmoke(TestContext& ctx)
    {
        using namespace Renderer;

        FRCBananaSim::Renderer::Renderer renderer(1600, 900, "Block9GpuSmokeTest", true);
        if (!renderer.IsValid())
        {
            // Headless environment without OpenGL 3.3 display driver: skip GPU check cleanly
            return;
        }

        std::cout << "  [Stage] Precompiling shaders..." << std::endl;
        TEST_EXPECT_TRUE(ctx, renderer.GetShaderLibrary().PrecompileAllPbrPermutations(true));
        TEST_EXPECT_EQ(ctx, renderer.GetShaderLibrary().CachedPbrProgramCount(), size_t(5 * 5 * 6));
        std::cout << "  [Stage] Shaders compiled." << std::endl;

        PrimitiveInstance cube{};
        cube.model = glm::mat4(1.0f);
        cube.normalMatrix = glm::mat3(1.0f);
        cube.color = glm::vec4(0.8f, 0.2f, 0.2f, 1.0f);

        PrimitiveInstance plane{};
        plane.model = glm::scale(glm::mat4(1.0f), glm::vec3(10.0f, 1.0f, 10.0f));
        plane.normalMatrix = glm::mat3(1.0f);
        plane.color = glm::vec4(0.3f, 0.4f, 0.3f, 1.0f);

        PrimitiveInstance glassCube{};
        glassCube.model = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.5f, 1.5f));
        glassCube.normalMatrix = glm::mat3(1.0f);
        glassCube.color = glm::vec4(0.7f, 0.9f, 1.0f, 0.35f);

        RenderFrameSubmission sub;
        sub.opaquePrimitives.push_back({ Components::PrimitiveShape::Cube, &cube, 1 });
        sub.opaquePrimitives.push_back({ Components::PrimitiveShape::Plane, &plane, 1 });
        sub.translucentPrimitives.push_back({ Components::PrimitiveShape::Cube, &glassCube, 1 });

        std::error_code ec;
        const std::filesystem::path blockFieldGlb = "FRCBananaSim/Resources/Fields/Block_Field/visual.glb";
        if (std::filesystem::exists(blockFieldGlb, ec))
        {
            LoadedGlbModel rawModel;
            TEST_EXPECT_TRUE(ctx, LoadGlbModel(blockFieldGlb, rawModel));
            const auto rawRobust = ComputeRobustGlbBounds(rawModel);
            const glm::dvec3 testOffset(3.653, -0.146, 0.0);
            const glm::mat4 expectedMat = GlbFieldModelMatrix(
                rawModel.boundsMin, rawModel.boundsMax, rawRobust, testOffset, 0.0);
            glm::vec3 gotPos(0.0f);
            glm::quat gotRot(1.0f, 0.0f, 0.0f, 0.0f);
            TEST_EXPECT_TRUE(ctx, renderer.GetGlbFieldTransform(blockFieldGlb.string(), testOffset, 0.0, gotPos, gotRot));
            TEST_EXPECT_NEAR(ctx, gotPos.x, expectedMat[3].x, 1e-4f);
            TEST_EXPECT_NEAR(ctx, gotPos.y, expectedMat[3].y, 1e-4f);
            TEST_EXPECT_NEAR(ctx, gotPos.z, expectedMat[3].z, 1e-4f);

            sub.opaqueGlbs.push_back({
                blockFieldGlb.string(),
                "field",
                glm::vec3(0.0f),
                glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                glm::vec3(1.0f),
                glm::vec4(1.0f)
            });
        }
        if (std::filesystem::exists("FRCBananaSim/Resources/Robots/Robot Comp 2/Meshes/base_link.glb", ec))
        {
            sub.opaqueGlbs.push_back({
                "FRCBananaSim/Resources/Robots/Robot Comp 2/Meshes/base_link.glb",
                "robot:base_link",
                glm::vec3(0.0f, 0.1f, 0.0f),
                glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                glm::vec3(1.0f),
                glm::vec4(1.0f)
            });
        }

        struct Combo { const char* label; VenuePresetId preset; };
        const Combo combos[] = {
            { "LowLegacy", VenuePresetId::PerformanceLegacyFast },
            { "ChampionshipArena(High)", VenuePresetId::ChampionshipArena },
            { "BroadcastStudio(Ultra)", VenuePresetId::BroadcastStudio }
        };

        for (const auto& c : combos)
        {
            std::cout << "  [Stage] Running " << c.label << "..." << std::endl;
            renderer.ApplyVenuePreset(c.preset);
            // Warm-up frame (uploads/caches GLB + IBL)
            const auto tw0 = std::chrono::high_resolution_clock::now();
            renderer.BeginFrame();
            renderer.RenderSceneFrame(sub);
            renderer.FlushDebugDraw();
            renderer.EndFrame();
            const auto tw1 = std::chrono::high_resolution_clock::now();
            std::cout << "  [Warmup] " << c.label << " took "
                      << std::chrono::duration<double, std::milli>(tw1 - tw0).count() << " ms" << std::endl;

            // Timed 10 steady-state frames + glFinish() to measure true GPU execution time
            glFinish();
            const auto t0 = std::chrono::high_resolution_clock::now();
            for (int f = 0; f < 10; ++f)
            {
                renderer.BeginFrame();
                renderer.RenderSceneFrame(sub);
                renderer.FlushDebugDraw();
                renderer.EndFrame();
            }
            glFinish();
            const auto t1 = std::chrono::high_resolution_clock::now();
            const double avgFrameMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / 10.0;

            const auto& stats = renderer.GetGpuFrameStats();
            std::cout << "  [Benchmark] " << c.label
                      << " | avgFrameMs=" << avgFrameMs
                      << " drawCalls=" << stats.drawCalls
                      << " tris=" << stats.trianglesSubmitted
                      << " shadowPasses=" << stats.shadowPasses
                      << " shadowMs=" << stats.shadowMs
                      << " mainMs=" << stats.mainPassMs
                      << " postMs=" << stats.postMs << std::endl;

            std::string glErr;
            TEST_EXPECT_TRUE(ctx, renderer.CheckGlErrors(&glErr));
        }
    }
} // namespace

void RunBlock9RenderTests(TestContext& ctx)
{
    TestGlbLoaderAndKhrExtensions(ctx);
    TestSmartMaterialMapper(ctx);
    TestArenaLightingRig(ctx);
    TestRenderSettingsPersistence(ctx);
    TestGpuShaderAndPipelineSmoke(ctx);
}
} // namespace FRCBananaSim::Tests
