/**
 * @file VrRemoteSceneBuilder.h
 * @brief Converts synced PC Host SessionManifestPacket + 90 Hz WorldDeltaPacket + VrAssetCache
 *        into a full FRCBananaRender RenderFrameSubmission (GLBs, primitives, indicator lights)
 *        for native 90/120 Hz rendering on Standalone Meta Quest.
 */

#pragma once

#include "Renderer/Renderer.h"
#include "VR/VrNetProtocol.h"

#include <array>
#include <string>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::VR::Net
{
    class VrRemoteSceneBuilder
    {
    public:
        void ConfigureFromManifest(
            const SessionManifestPacket& manifest,
            const std::unordered_map<std::string, std::string>& logicalToLocalAssetPath);

        /// Builds a complete RenderFrameSubmission from the latest WorldDeltaPacket.
        /// Returned submission borrows buffers owned by this builder until the next BuildSubmission() call.
        void BuildSubmission(
            const WorldDeltaPacket& delta,
            Renderer::RenderFrameSubmission& outSubmission);

    private:
        std::unordered_map<uint16_t, EntityVisualDescriptor> visualMap_;
        std::unordered_map<std::string, std::string> assetPaths_;
        std::vector<IndicatorLightDescriptor> indicatorLights_;

        std::array<std::vector<Renderer::PrimitiveInstance>, 7> opaqueBuckets_;
        std::array<std::vector<Renderer::PrimitiveInstance>, 7> translucentBuckets_;
    };
}
