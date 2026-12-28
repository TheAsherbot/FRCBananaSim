/**
 * @file AprilTagTextureAtlas.h
 * @brief Mipmap-safe PBR AprilTag texture generator and cache for all apriltag families and IDs.
 */

#pragma once

#include "Renderer/GlApi.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct apriltag_family;

namespace FRCBananaSim::Renderer
{
    struct AprilTagTextureEntry
    {
        GLuint textureId = 0;
        int widthAtBorder = 8;
        int totalWidth = 10;
        int baseSizePx = 320;
        int mipLevels = 1;
    };

    class AprilTagTextureAtlas
    {
    public:
        AprilTagTextureAtlas() = default;
        ~AprilTagTextureAtlas();

        AprilTagTextureAtlas(const AprilTagTextureAtlas&) = delete;
        AprilTagTextureAtlas& operator=(const AprilTagTextureAtlas&) = delete;

        /** Clears all cached OpenGL textures and apriltag family descriptors. */
        void Clear();

        /**
         * @brief Lazily generates (or returns cached) a zero-bleed mipmapped GL_RGBA8 texture
         *        for the given apriltag family and tag ID (e.g. tag36h11 0..586).
         */
        const AprilTagTextureEntry* GetOrCreateTexture(const std::string& family, int tagId);

        /**
         * @brief Generates the CPU RGBA8 mipmap chain for a tag ID (exposed for unit testing & GPU upload).
         * @param outMips Vector of mip levels [0..N], each RGBA8 bottom-to-top for OpenGL texture upload.
         */
        bool BuildTagMipChain(
            const std::string& family,
            int tagId,
            std::vector<std::vector<uint8_t>>& outMips,
            std::vector<int>& outMipDims,
            int& outWidthAtBorder,
            int& outTotalWidth);

    private:
        apriltag_family* GetOrCreateFamily(const std::string& family);

        std::unordered_map<std::string, apriltag_family*> families_;
        std::unordered_map<std::string, AprilTagTextureEntry> textures_;
    };
}
