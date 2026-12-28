/**
 * @file VrRemoteSceneBuilder.cpp
 * @brief Builds full PBR/GLB RenderFrameSubmission from streamed VR net manifest and 90 Hz entity deltas.
 */

#include "VR/VrRemoteSceneBuilder.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cmath>

namespace FRCBananaSim::VR::Net
{
    void VrRemoteSceneBuilder::ConfigureFromManifest(
        const SessionManifestPacket& manifest,
        const std::unordered_map<std::string, std::string>& logicalToLocalAssetPath)
    {
        visualMap_.clear();
        for (const auto& v : manifest.entityVisuals)
        {
            visualMap_[v.entityId] = v;
        }
        assetPaths_ = logicalToLocalAssetPath;
        indicatorLights_ = manifest.indicatorLights;
    }

    void VrRemoteSceneBuilder::BuildSubmission(
        const WorldDeltaPacket& delta,
        Renderer::RenderFrameSubmission& outSubmission)
    {
        for (auto& b : opaqueBuckets_) b.clear();
        for (auto& b : translucentBuckets_) b.clear();
        outSubmission.opaquePrimitives.clear();
        outSubmission.translucentPrimitives.clear();
        outSubmission.opaqueGlbs.clear();
        outSubmission.translucentGlbs.clear();
        outSubmission.extraTriangles = nullptr;
        outSubmission.aprilTagQuads = nullptr;

        auto pushPrimitive = [&](Renderer::Components::PrimitiveShape shape,
                                 const glm::vec3& pos,
                                 const glm::quat& rot,
                                 const glm::vec3& scale,
                                 const glm::vec4& color)
        {
            const size_t idx = static_cast<size_t>(shape);
            if (idx >= opaqueBuckets_.size()) return;
            const glm::mat3 rotMat = glm::mat3_cast(rot);
            Renderer::PrimitiveInstance inst{};
            inst.model[0] = glm::vec4(rotMat[0] * scale.x, 0.0f);
            inst.model[1] = glm::vec4(rotMat[1] * scale.y, 0.0f);
            inst.model[2] = glm::vec4(rotMat[2] * scale.z, 0.0f);
            inst.model[3] = glm::vec4(pos, 1.0f);

            const glm::vec3 invS(
                std::abs(scale.x) > 1e-6f ? 1.0f / scale.x : 1.0f,
                std::abs(scale.y) > 1e-6f ? 1.0f / scale.y : 1.0f,
                std::abs(scale.z) > 1e-6f ? 1.0f / scale.z : 1.0f);
            inst.normalMatrix[0] = rotMat[0] * invS.x;
            inst.normalMatrix[1] = rotMat[1] * invS.y;
            inst.normalMatrix[2] = rotMat[2] * invS.z;
            inst.color = color;

            if (color.a < 0.999f)
                translucentBuckets_[idx].push_back(inst);
            else
                opaqueBuckets_[idx].push_back(inst);
        };

        for (const auto& ep : delta.entities)
        {
            if ((ep.flags & 1u) == 0) continue;
            const glm::vec3 pos(ep.pos[0], ep.pos[1], ep.pos[2]);
            const glm::quat rot = glm::normalize(glm::quat(ep.quat[0], ep.quat[1], ep.quat[2], ep.quat[3]));

            auto vit = visualMap_.find(ep.entityId);
            if (vit != visualMap_.end())
            {
                const auto& vis = vit->second;
                const glm::vec3 sc(vis.scale[0], vis.scale[1], vis.scale[2]);
                const glm::vec4 col(vis.colorRgba[0], vis.colorRgba[1], vis.colorRgba[2], vis.colorRgba[3]);

                if (vis.visualKind == 1) // GlbMesh
                {
                    auto pit = assetPaths_.find(vis.assetLogicalId);
                    if (pit != assetPaths_.end() && !pit->second.empty())
                    {
                        Renderer::GlbSubmission gs{};
                        gs.path = pit->second;
                        gs.scopeKey = vis.assetScopeKey;
                        gs.position = pos;
                        gs.rotation = rot;
                        gs.scale = sc;
                        gs.tint = col;
                        if (col.a < 0.999f)
                            outSubmission.translucentGlbs.push_back(std::move(gs));
                        else
                            outSubmission.opaqueGlbs.push_back(std::move(gs));
                        continue;
                    }
                }

                const auto shape = static_cast<Renderer::Components::PrimitiveShape>(vis.primitiveShape);
                pushPrimitive(shape, pos, rot, sc, col);
            }
            else
            {
                // Fallback for dynamically spawned pieces not yet in manifest
                if (ep.kind == 1)
                {
                    pushPrimitive(Renderer::Components::PrimitiveShape::Sphere,
                        pos, rot, glm::vec3(0.15f), glm::vec4(0.98f, 0.78f, 0.12f, 1.0f));
                }
                else
                {
                    pushPrimitive(Renderer::Components::PrimitiveShape::Cube,
                        pos, rot, glm::vec3(0.75f, 0.35f, 0.75f), glm::vec4(0.25f, 0.55f, 0.95f, 1.0f));
                }
            }
        }

        // Field indicator lights (bright while bit set in delta.indicatorLitMask, dim otherwise)
        for (size_t i = 0; i < indicatorLights_.size() && i < 64; ++i)
        {
            const auto& ind = indicatorLights_[i];
            const bool lit = ((delta.indicatorLitMask >> i) & 1ULL) != 0ULL;
            const glm::vec3 base = ind.allianceIsRed
                ? glm::vec3(1.0f, 0.15f, 0.15f)
                : glm::vec3(0.15f, 0.35f, 1.0f);
            const glm::vec4 col(lit ? base : base * 0.12f, lit ? 1.0f : 0.55f);
            const glm::vec3 pos(ind.centerEngine[0], ind.centerEngine[1], ind.centerEngine[2]);
            const glm::vec3 sc(ind.halfExtentsEngine[0] * 2.0f,
                               ind.halfExtentsEngine[1] * 2.0f,
                               ind.halfExtentsEngine[2] * 2.0f);
            const glm::quat rot = glm::normalize(glm::quat(
                ind.quatEngine[0], ind.quatEngine[1], ind.quatEngine[2], ind.quatEngine[3]));
            pushPrimitive(Renderer::Components::PrimitiveShape::Cube, pos, rot, sc, col);
        }

        for (size_t i = 0; i < opaqueBuckets_.size(); ++i)
        {
            if (!opaqueBuckets_[i].empty())
            {
                outSubmission.opaquePrimitives.push_back({
                    static_cast<Renderer::Components::PrimitiveShape>(i),
                    opaqueBuckets_[i].data(),
                    opaqueBuckets_[i].size()
                });
            }
            if (!translucentBuckets_[i].empty())
            {
                outSubmission.translucentPrimitives.push_back({
                    static_cast<Renderer::Components::PrimitiveShape>(i),
                    translucentBuckets_[i].data(),
                    translucentBuckets_[i].size()
                });
            }
        }
    }
}
