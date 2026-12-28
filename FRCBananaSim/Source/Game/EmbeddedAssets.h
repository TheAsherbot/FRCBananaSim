#pragma once
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace FRCBananaSim::Game
{
    // Single-exe assets: Tools/embed_game_assets.py embeds the baked
    // field/robot packs as RCDATA resources (index = id 999). First run
    // outside a bundle/repo extracts them to %LOCALAPPDATA%/BananaGame/assets-<hash>/Resources/
    // and reuses them while file sizes match. Returns empty when nothing is embedded.
    inline std::filesystem::path ExtractEmbeddedResources()
    {
#ifndef _WIN32
        return {};
#else
        namespace fs = std::filesystem;
        auto loadResource = [](int id, const void*& data, size_t& size) {
            HRSRC res = FindResourceW(nullptr, MAKEINTRESOURCEW(id),
                                      MAKEINTRESOURCEW(10)); // RT_RCDATA
            if (!res) return false;
            HGLOBAL handle = LoadResource(nullptr, res);
            if (!handle) return false;
            data = LockResource(handle);
            size = SizeofResource(nullptr, res);
            return data != nullptr && size > 0;
        };
        const void* indexData = nullptr;
        size_t indexSize = 0;
        if (!loadResource(999, indexData, indexSize)) return {};
        const std::string index(static_cast<const char*>(indexData), indexSize);

        struct Entry { int id; std::string rel; uintmax_t size; };
        std::vector<Entry> entries;
        std::istringstream lines(index);
        std::string line;
        while (std::getline(lines, line))
        {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            std::istringstream fields(line);
            Entry e{};
            std::string sizeText;
            if (std::getline(fields, sizeText, '\t'))
            {
                e.id = std::stoi(sizeText);
                std::getline(fields, e.rel, '\t');
                std::getline(fields, sizeText);
                e.size = std::stoull(sizeText);
                if (!e.rel.empty()) entries.push_back(e);
            }
        }
        if (entries.empty()) return {};

        uint64_t hash = 1469598103934665603ull;
        for (unsigned char ch : index)
            hash = (hash ^ ch) * 1099511628211ull;
        std::ostringstream dirName;
        dirName << "assets-" << std::hex << hash;

        fs::path cacheRoot;
        char* localEnv = nullptr;
        size_t localLen = 0;
        if (_dupenv_s(&localEnv, &localLen, "LOCALAPPDATA") == 0 && localEnv && localEnv[0])
        {
            cacheRoot = fs::path(localEnv) / "BananaGame" / dirName.str();
        }
        if (localEnv) free(localEnv);
        if (cacheRoot.empty())
        {
            std::error_code ec;
            cacheRoot = fs::temp_directory_path(ec) / "BananaGame" / dirName.str();
        }

        for (const auto& e : entries)
        {
            const fs::path dest = cacheRoot / e.rel;
            std::error_code ec;
            if (fs::is_regular_file(dest, ec) &&
                fs::file_size(dest, ec) == e.size)
                continue;
            const void* data = nullptr;
            size_t size = 0;
            if (!loadResource(e.id, data, size) || size != e.size)
                return {};
            fs::create_directories(dest.parent_path(), ec);
            const fs::path tmp = dest.string() + ".tmp";
            {
                std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
                if (!out) return {};
                out.write(static_cast<const char*>(data),
                          static_cast<std::streamsize>(size));
                if (!out.good()) return {};
            }
            fs::rename(tmp, dest, ec);
            if (ec)
            {
                fs::remove(dest, ec);
                fs::rename(tmp, dest, ec);
                if (ec) return {};
            }
        }
        const fs::path resources = cacheRoot / "Resources";
        std::error_code ec;
        return fs::is_directory(resources, ec) ? resources : fs::path{};
#endif
    }
}
