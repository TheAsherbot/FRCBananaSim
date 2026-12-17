/**
 * @file AprilTagTextureAtlas.cpp
 * @brief Generates zero-bleed integer-aligned mipmapped GL_RGBA8 textures for all AprilTag families & IDs.
 */

#include "Renderer/AprilTagTextureAtlas.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#endif

extern "C"
{
#include <apriltag.h>
#include <tag16h5.h>
#include <tag25h9.h>
#include <tag36h11.h>
#include <tagCircle21h7.h>
#include <tagCircle49h12.h>
#include <tagCustom48h12.h>
#include <tagStandard41h12.h>
#include <tagStandard52h13.h>
}

#include <algorithm>
#include <cmath>
#include <cstring>

namespace FRCBananaSim::Renderer
{
    namespace
    {
        uint8_t LinearToSrgbByte(float lin)
        {
            const float c = std::clamp(lin, 0.0f, 1.0f);
            const float s = (c <= 0.0031308f) ? (12.92f * c) : (1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f);
            return static_cast<uint8_t>(std::lround(std::clamp(s, 0.0f, 1.0f) * 255.0f));
        }

        float SrgbByteToLinear(uint8_t b)
        {
            const float c = static_cast<float>(b) / 255.0f;
            return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
        }

        constexpr uint8_t kPrintedWhiteRgb = 242;
        constexpr uint8_t kPrintedBlackRgb = 18;

        struct FamilyDeleter
        {
            std::string name;
            apriltag_family* ptr = nullptr;
        };

        void DestroyFamily(const std::string& name, apriltag_family* fam)
        {
            if (!fam) return;
            if (name == "tag16h5") tag16h5_destroy(fam);
            else if (name == "tag25h9") tag25h9_destroy(fam);
            else if (name == "tagCircle21h7") tagCircle21h7_destroy(fam);
            else if (name == "tagCircle49h12") tagCircle49h12_destroy(fam);
            else if (name == "tagCustom48h12") tagCustom48h12_destroy(fam);
            else if (name == "tagStandard41h12") tagStandard41h12_destroy(fam);
            else if (name == "tagStandard52h13") tagStandard52h13_destroy(fam);
            else tag36h11_destroy(fam);
        }

        std::string NormalizeFamilyName(const std::string& family)
        {
            if (family == "tag16h5" || family == "tag25h9" || family == "tag36h11"
                || family == "tagCircle21h7" || family == "tagCircle49h12"
                || family == "tagCustom48h12" || family == "tagStandard41h12"
                || family == "tagStandard52h13")
            {
                return family;
            }
            return "tag36h11";
        }
    } // namespace

    AprilTagTextureAtlas::~AprilTagTextureAtlas()
    {
        Clear();
    }

    void AprilTagTextureAtlas::Clear()
    {
        for (auto& [k, entry] : textures_)
        {
            if (entry.textureId != 0)
            {
                glDeleteTextures(1, &entry.textureId);
                entry.textureId = 0;
            }
        }
        textures_.clear();

        for (auto& [name, fam] : families_)
        {
            DestroyFamily(name, fam);
        }
        families_.clear();
    }

    apriltag_family* AprilTagTextureAtlas::GetOrCreateFamily(const std::string& family)
    {
        const std::string norm = NormalizeFamilyName(family);
        auto it = families_.find(norm);
        if (it != families_.end()) return it->second;

        apriltag_family* fam = nullptr;
        if (norm == "tag16h5") fam = tag16h5_create();
        else if (norm == "tag25h9") fam = tag25h9_create();
        else if (norm == "tagCircle21h7") fam = tagCircle21h7_create();
        else if (norm == "tagCircle49h12") fam = tagCircle49h12_create();
        else if (norm == "tagCustom48h12") fam = tagCustom48h12_create();
        else if (norm == "tagStandard41h12") fam = tagStandard41h12_create();
        else if (norm == "tagStandard52h13") fam = tagStandard52h13_create();
        else fam = tag36h11_create();

        families_[norm] = fam;
        return fam;
    }

    bool AprilTagTextureAtlas::BuildTagMipChain(
        const std::string& family,
        int tagId,
        std::vector<std::vector<uint8_t>>& outMips,
        std::vector<int>& outMipDims,
        int& outWidthAtBorder,
        int& outTotalWidth)
    {
        outMips.clear();
        outMipDims.clear();

        apriltag_family* fam = GetOrCreateFamily(family);
        if (!fam || tagId < 0 || static_cast<uint32_t>(tagId) >= fam->ncodes)
        {
            return false;
        }

        image_u8_t* img = apriltag_to_image(fam, static_cast<uint32_t>(tagId));
        if (!img || img->width <= 0 || img->height <= 0)
        {
            if (img) image_u8_destroy(img);
            return false;
        }

        outWidthAtBorder = std::max(1, fam->width_at_border);
        outTotalWidth = std::max(1, fam->total_width);
        const int cells = img->width;
        constexpr int kTexelsPerCell = 32; // 10 * 32 = 320x320 for tag36h11
        const int baseDim = cells * kTexelsPerCell;

        // Level 0: exact texel-per-cell blocks, flipped vertically for OpenGL bottom-to-top upload
        // so uv=(0,1) corresponds to top-left of apriltag_to_image (x=0, y=0).
        std::vector<uint8_t> level0(static_cast<size_t>(baseDim) * static_cast<size_t>(baseDim) * 4u);
        for (int cy = 0; cy < cells; ++cy)
        {
            const int srcY = cells - 1 - cy; // OpenGL row 0 = bottom of tag
            for (int cx = 0; cx < cells; ++cx)
            {
                const uint8_t bit = img->buf[srcY * img->stride + cx];
                const uint8_t val = (bit >= 128) ? kPrintedWhiteRgb : kPrintedBlackRgb;
                for (int sy = 0; sy < kTexelsPerCell; ++sy)
                {
                    const int py = cy * kTexelsPerCell + sy;
                    uint8_t* rowPtr = level0.data() + (static_cast<size_t>(py) * static_cast<size_t>(baseDim) + static_cast<size_t>(cx) * kTexelsPerCell) * 4u;
                    for (int sx = 0; sx < kTexelsPerCell; ++sx)
                    {
                        rowPtr[sx * 4u + 0u] = val;
                        rowPtr[sx * 4u + 1u] = val;
                        rowPtr[sx * 4u + 2u] = val;
                        rowPtr[sx * 4u + 3u] = 255u;
                    }
                }
            }
        }
        image_u8_destroy(img);

        outMips.push_back(std::move(level0));
        outMipDims.push_back(baseDim);

        // Generate mip chain: 320 -> 160 -> 80 -> 40 -> 20 -> 10 (exact integer-aligned, zero bleed)
        // followed by 5 -> 2 -> 1 standard energy-preserving box filter.
        int curDim = baseDim;
        while (curDim > 1)
        {
            const int nextDim = std::max(1, curDim / 2);
            const auto& prev = outMips.back();
            std::vector<uint8_t> next(static_cast<size_t>(nextDim) * static_cast<size_t>(nextDim) * 4u);

            for (int y = 0; y < nextDim; ++y)
            {
                const int sy0 = std::min(curDim - 1, y * 2);
                const int sy1 = std::min(curDim - 1, y * 2 + 1);
                for (int x = 0; x < nextDim; ++x)
                {
                    const int sx0 = std::min(curDim - 1, x * 2);
                    const int sx1 = std::min(curDim - 1, x * 2 + 1);

                    const size_t i00 = (static_cast<size_t>(sy0) * curDim + sx0) * 4u;
                    const size_t i10 = (static_cast<size_t>(sy0) * curDim + sx1) * 4u;
                    const size_t i01 = (static_cast<size_t>(sy1) * curDim + sx0) * 4u;
                    const size_t i11 = (static_cast<size_t>(sy1) * curDim + sx1) * 4u;

                    const size_t dst = (static_cast<size_t>(y) * nextDim + x) * 4u;
                    for (int c = 0; c < 3; ++c)
                    {
                        if (curDim > cells)
                        {
                            // Exact integer-aligned mips (>= 10x10): all 4 sub-texels belong to the same bit cell
                            const uint32_t sum = static_cast<uint32_t>(prev[i00 + c])
                                + static_cast<uint32_t>(prev[i10 + c])
                                + static_cast<uint32_t>(prev[i01 + c])
                                + static_cast<uint32_t>(prev[i11 + c]);
                            next[dst + c] = static_cast<uint8_t>((sum + 2u) / 4u);
                        }
                        else
                        {
                            // Sub-cell mips (< 10x10): average in linear light for energy-preserving sRGB
                            const float linAvg = 0.25f * (
                                SrgbByteToLinear(prev[i00 + c])
                                + SrgbByteToLinear(prev[i10 + c])
                                + SrgbByteToLinear(prev[i01 + c])
                                + SrgbByteToLinear(prev[i11 + c]));
                            next[dst + c] = LinearToSrgbByte(linAvg);
                        }
                    }
                    next[dst + 3u] = 255u;
                }
            }

            outMips.push_back(std::move(next));
            outMipDims.push_back(nextDim);
            curDim = nextDim;
        }

        return true;
    }

    const AprilTagTextureEntry* AprilTagTextureAtlas::GetOrCreateTexture(const std::string& family, int tagId)
    {
        const std::string normFam = NormalizeFamilyName(family);
        const std::string key = normFam + ":" + std::to_string(tagId);
        auto it = textures_.find(key);
        if (it != textures_.end())
        {
            return &it->second;
        }

        std::vector<std::vector<uint8_t>> mips;
        std::vector<int> dims;
        int widthAtBorder = 8;
        int totalWidth = 10;
        if (!BuildTagMipChain(normFam, tagId, mips, dims, widthAtBorder, totalWidth) || mips.empty())
        {
            return nullptr;
        }

        GLuint tex = 0;
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

        for (size_t level = 0; level < mips.size(); ++level)
        {
            const int d = dims[level];
            glTexImage2D(GL_TEXTURE_2D, static_cast<GLint>(level), GL_SRGB8_ALPHA8, d, d, 0,
                GL_RGBA, GL_UNSIGNED_BYTE, mips[level].data());
        }

        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, static_cast<GLint>(mips.size() - 1));
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

        // Apply anisotropic filtering when supported by OpenGL 4.6 / ARB/EXT extension
        while (glGetError() != GL_NO_ERROR) {}
        GLfloat maxAniso = 1.0f;
        glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY, &maxAniso);
        if (glGetError() == GL_NO_ERROR && maxAniso > 1.0f)
        {
            glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY, std::min(maxAniso, 8.0f));
        }

        glBindTexture(GL_TEXTURE_2D, 0);

        AprilTagTextureEntry entry;
        entry.textureId = tex;
        entry.widthAtBorder = widthAtBorder;
        entry.totalWidth = totalWidth;
        entry.baseSizePx = dims[0];
        entry.mipLevels = static_cast<int>(mips.size());

        return &textures_.emplace(key, entry).first->second;
    }
}
