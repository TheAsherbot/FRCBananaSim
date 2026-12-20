#pragma once
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <string>

namespace FRCBananaSim::Game
{
    // Player settings persisted next to BananaGame.exe
    // (banana_game_settings.txt in the bundle folder; GameApp owns
    // the file IO, this header owns the format so it can be tested
    // without a window). Plain key=value lines: hand-editable, and a
    // corrupt or partial file falls back per-key to the defaults
    // instead of failing the launch.
    struct GameSettings
    {
        // Quality menu index: 0 Low, 1 Medium, 2 High, 3 Ultra.
        // First-run default is Medium: the plan's default preset has
        // to hold 60 FPS on a typical gaming PC with the full field
        // GLB loaded, and Medium is the tier chosen for that; the
        // menu can raise it and the choice persists.
        int qualityIndex = 1;
        bool fieldCentric = true; // plan Q5: field-centric default
        int cameraIndex = 4;      // follow blue-to-red (GameCameras)
        // Measured ball-exit / flywheel-surface speed ratio, fitted
        // in game from actual shots (GameApp shot measurement).
        // 0 = never measured; the ShooterModule estimate is used
        // until the first measured shot replaces it.
        double exitSpeedRatio = 0.0;

        void Clamp()
        {
            qualityIndex = std::clamp(qualityIndex, 0, 3);
            cameraIndex = std::clamp(cameraIndex, 0, 4);
            if (exitSpeedRatio != 0.0)
                exitSpeedRatio = std::clamp(exitSpeedRatio, 0.15, 0.90);
        }
    };

    inline std::string SerializeGameSettings(const GameSettings& s)
    {
        GameSettings clamped = s;
        clamped.Clamp();
        std::string out =
            "# BananaGame settings (saved next to BananaGame.exe)\n"
            "# quality: 0=Low 1=Medium 2=High 3=Ultra\n";
        out += "quality=" + std::to_string(clamped.qualityIndex) + "\n";
        out += std::string("field_centric=") +
               (clamped.fieldCentric ? "1" : "0") + "\n";
        out += "camera=" + std::to_string(clamped.cameraIndex) + "\n";
        if (clamped.exitSpeedRatio > 0.0)
        {
            char buf[64];
            std::snprintf(buf, sizeof(buf),
                          "exit_speed_ratio=%.4f\n",
                          clamped.exitSpeedRatio);
            out += buf;
        }
        return out;
    }

    // Parse key=value text over the defaults. Unknown keys and
    // malformed values are ignored (that key keeps its default);
    // out-of-range numbers clamp. Never fails.
    inline GameSettings ParseGameSettings(const std::string& text)
    {
        GameSettings s;
        auto trim = [](std::string v)
        {
            const auto first = v.find_first_not_of(" \t\r\n");
            if (first == std::string::npos) return std::string();
            const auto last = v.find_last_not_of(" \t\r\n");
            return v.substr(first, last - first + 1);
        };
        auto lower = [](std::string v)
        {
            std::transform(v.begin(), v.end(), v.begin(),
                [](unsigned char ch)
                { return static_cast<char>(std::tolower(ch)); });
            return v;
        };
        auto parseInt = [](const std::string& v, int& out)
        {
            try
            {
                size_t used = 0;
                const int value = std::stoi(v, &used);
                if (used != v.size()) return false;
                out = value;
                return true;
            }
            catch (...) { return false; }
        };

        size_t pos = 0;
        while (pos <= text.size())
        {
            const size_t eol = text.find('\n', pos);
            const std::string line = trim(text.substr(
                pos, eol == std::string::npos ? std::string::npos
                                              : eol - pos));
            pos = eol == std::string::npos ? text.size() + 1 : eol + 1;
            if (line.empty() || line[0] == '#') continue;
            const size_t eq = line.find('=');
            if (eq == std::string::npos) continue;
            const std::string key = lower(trim(line.substr(0, eq)));
            const std::string value = trim(line.substr(eq + 1));
            int number = 0;
            if (key == "quality" && parseInt(value, number))
                s.qualityIndex = number;
            else if (key == "camera" && parseInt(value, number))
                s.cameraIndex = number;
            else if (key == "field_centric")
            {
                const std::string v = lower(value);
                if (v == "1" || v == "true") s.fieldCentric = true;
                else if (v == "0" || v == "false") s.fieldCentric = false;
            }
            else if (key == "exit_speed_ratio")
            {
                try
                {
                    size_t used = 0;
                    const double ratio = std::stod(value, &used);
                    if (used == value.size() && ratio > 0.0)
                        s.exitSpeedRatio = ratio;
                }
                catch (...) {}
            }
        }
        s.Clamp();
        return s;
    }
}
