/**
 * @file VrAssetCache.h
 * @brief Content-addressed SHA-256 disk cache syncing .glb / field assets from PC VrHostServer to Standalone Quest.
 */

#pragma once

#include "VR/VrClientSession.h"
#include "VR/VrNetProtocol.h"

#include <string>
#include <unordered_map>

namespace FRCBananaSim::VR::Net
{
    struct VrAssetSyncReport
    {
        size_t totalAssets = 0;
        size_t cacheHits = 0;
        size_t downloaded = 0;
        size_t failed = 0;
        uint64_t bytesDownloaded = 0;
    };

    class VrAssetCache
    {
    public:
        /// Ensures every asset listed in manifest.assets exists locally in cacheDir (verified by SHA-256).
        /// Downloads missing or mismatched files once over TCP from client and populates outLogicalToLocalPath.
        static VrAssetSyncReport SyncManifestAssets(
            VrClientSession& client,
            const SessionManifestPacket& manifest,
            const std::string& cacheDir,
            std::unordered_map<std::string, std::string>& outLogicalToLocalPath);

        /// Computes deterministic cache file path inside cacheDir for a given AssetDescriptor.
        static std::string ResolveCacheFilePath(
            const std::string& cacheDir,
            const AssetDescriptor& desc);
    };
}
