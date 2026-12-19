#pragma once
#include <filesystem>
#include <vector>

namespace FRCBananaSim::Game
{
    // A Resources dir is the game's asset root only if it carries all
    // three baked pieces; a stray/empty Resources folder higher up
    // must not shadow the real one.
    inline bool IsGameResourcesDir(const std::filesystem::path& dir)
    {
        namespace fs = std::filesystem;
        std::error_code ec;
        if (!fs::is_regular_file(dir / "banana_sim.cfg", ec)) return false;
        bool hasField = false, hasRobot = false;
        for (const auto& e : fs::directory_iterator(dir / "Fields", ec))
            if (e.is_directory(ec) &&
                fs::is_regular_file(e.path() / "field.json", ec))
                hasField = true;
        ec.clear();
        for (const auto& e : fs::directory_iterator(dir / "Robots", ec))
            if (e.is_directory(ec) &&
                fs::is_regular_file(e.path() / "sidecar.json", ec))
                hasRobot = true;
        return hasField && hasRobot;
    }

    // Bundle layout first (Resources next to the exe), then walk up
    // from each start dir (exe dir, then launch cwd) checking
    // <ancestor>/Resources and <ancestor>/FRCBananaSim/Resources.
    // VS puts the exe at FRCBananaSim/Builds/x64/Release, three
    // levels below the Resources folder; CMake build dirs and the
    // repo root are shallower. Returns empty when nothing qualifies.
    inline std::filesystem::path FindGameResourcesDir(
        const std::vector<std::filesystem::path>& starts)
    {
        namespace fs = std::filesystem;
        for (const auto& start : starts)
        {
            if (start.empty()) continue;
            std::error_code ec;
            fs::path dir = fs::absolute(start, ec);
            if (ec) dir = start;
            for (int depth = 0; depth < 12; ++depth)
            {
                for (const fs::path candidate :
                     { dir / "Resources",
                       dir / "FRCBananaSim" / "Resources" })
                    if (IsGameResourcesDir(candidate)) return candidate;
                if (!dir.has_parent_path() || dir.parent_path() == dir)
                    break;
                dir = dir.parent_path();
            }
        }
        return {};
    }
}
