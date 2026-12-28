/**
 * @file VrAssetCache.cpp
 * @brief SHA-256 verified disk cache for syncing .glb field & robot CAD meshes to Standalone Quest.
 */

#include "VR/VrAssetCache.h"
#include "Calibration/Sha256.h"
#include "Utils/Log.h"

#include <filesystem>
#include <fstream>
#include <vector>

namespace FRCBananaSim::VR::Net
{
    namespace
    {
        std::string SanitizeFilename(const std::string& s)
        {
            std::string out;
            out.reserve(s.size());
            for (char c : s)
            {
                if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                    (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.')
                {
                    out.push_back(c);
                }
                else
                {
                    out.push_back('_');
                }
            }
            return out.empty() ? "asset.bin" : out;
        }
    } // namespace

    std::string VrAssetCache::ResolveCacheFilePath(
        const std::string& cacheDir,
        const AssetDescriptor& desc)
    {
        namespace fs = std::filesystem;
        std::string ext = fs::path(desc.relativePath).extension().string();
        if (ext.empty()) ext = ".bin";
        const std::string stem = !desc.sha256.empty()
            ? desc.sha256.substr(0, 24)
            : SanitizeFilename(desc.logicalId);
        return (fs::path(cacheDir) / (stem + ext)).string();
    }

    VrAssetSyncReport VrAssetCache::SyncManifestAssets(
        VrClientSession& client,
        const SessionManifestPacket& manifest,
        const std::string& cacheDir,
        std::unordered_map<std::string, std::string>& outLogicalToLocalPath)
    {
        namespace fs = std::filesystem;
        VrAssetSyncReport rep{};
        rep.totalAssets = manifest.assets.size();
        outLogicalToLocalPath.clear();

        std::error_code ec;
        fs::create_directories(cacheDir, ec);

        for (const auto& desc : manifest.assets)
        {
            const std::string targetPath = ResolveCacheFilePath(cacheDir, desc);

            // 1. Check local cache hit (size + SHA-256 match)
            bool cachedOk = false;
            if (fs::is_regular_file(targetPath, ec))
            {
                const auto fsz = fs::file_size(targetPath, ec);
                if (!ec && (desc.byteSize == 0 || fsz == desc.byteSize))
                {
                    if (desc.sha256.empty())
                    {
                        cachedOk = true;
                    }
                    else
                    {
                        const std::string diskSha = Calibration::ComputeFileRawSha256(targetPath);
                        cachedOk = (diskSha == desc.sha256);
                    }
                }
            }

            if (cachedOk)
            {
                outLogicalToLocalPath[desc.logicalId] = targetPath;
                ++rep.cacheHits;
                continue;
            }

            // 2. Download over TCP from PC VrHostServer and write atomically
            std::vector<uint8_t> bytes;
            if (!client.FetchAsset(desc.logicalId, bytes) || bytes.empty())
            {
                SIM_LOG_WARN("VrAssetCache: failed to fetch asset '" << desc.logicalId << "'");
                ++rep.failed;
                continue;
            }

            if (!desc.sha256.empty())
            {
                const std::string rxSha = Calibration::ComputeSha256Hex(bytes.data(), bytes.size());
                if (rxSha != desc.sha256)
                {
                    SIM_LOG_WARN("VrAssetCache: SHA-256 mismatch for '" << desc.logicalId << "'");
                    ++rep.failed;
                    continue;
                }
            }

            const std::string tmpPath = targetPath + ".tmp";
            {
                std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
                if (!out)
                {
                    ++rep.failed;
                    continue;
                }
                out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            }
            fs::rename(tmpPath, targetPath, ec);
            if (ec)
            {
                fs::remove(targetPath, ec);
                ec.clear();
                fs::rename(tmpPath, targetPath, ec);
            }
            if (ec)
            {
                ++rep.failed;
                continue;
            }

            outLogicalToLocalPath[desc.logicalId] = targetPath;
            ++rep.downloaded;
            rep.bytesDownloaded += bytes.size();
        }
        return rep;
    }
}
