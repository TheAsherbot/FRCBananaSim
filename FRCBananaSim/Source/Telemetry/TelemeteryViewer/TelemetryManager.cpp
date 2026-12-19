/**
 * @file TelemetryManager.cpp
 * @brief Implementation of the central telemetry coordinator and trace serializer.
 */

#include "Telemetry/TelemeteryViewer/TelemetryManager.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <sstream>

namespace FRCBananaSim::Telemetry
{
    TelemetryManager& TelemetryManager::Get()
    {
        static TelemetryManager instance;
        return instance;
    }

    TelemetryManager::TelemetryManager()
        : profileCount(0),
        isInitialized(false),
        isRecordingEnabled(false), // opt-in: user clicks Start Recording
        currentMode(TelemetryMode::Off)
    {}

    TelemetryManager::~TelemetryManager()
    {
        if (isInitialized)
        {
            Shutdown();
        }
    }

    void TelemetryManager::SetMode(TelemetryMode mode)
    {
        currentMode = mode;
        // Full mode is the flame-graph window: it must actually
        // capture. Recording was opt-in via SetRecordingEnabled,
        // but nothing in Main/Game ever called it, so the flame
        // graph always showed "No profiling data captured yet".
        isRecordingEnabled = (mode == TelemetryMode::Full);
    }

    TelemetryMode TelemetryManager::GetMode() const
    {
        return currentMode;
    }

    void TelemetryManager::SetRecordingEnabled(bool enabled)
    {
        isRecordingEnabled = enabled;
    }

    bool TelemetryManager::IsRecordingEnabled() const
    {
        return isRecordingEnabled;
    }

    void TelemetryManager::Initialize()
    {
        if (isInitialized)
        {
            return;
        }

        namespace fs = std::filesystem;
        fs::path logDir = "telemetry_logs";
        if (!fs::exists(logDir))
        {
            fs::create_directories(logDir);
        }

        auto now = std::chrono::system_clock::now();
        std::time_t nowTime = std::chrono::system_clock::to_time_t(now);
        std::tm timeInfo;

#if defined(_WIN32)
        localtime_s(&timeInfo, &nowTime);
#else
        localtime_r(&nowTime, &timeInfo);
#endif

        std::stringstream ss;
        ss << std::put_time(&timeInfo, "%Y-%m-%d_%H-%M-%S");

        std::string filepath = (logDir / ("run_" + ss.str() + ".json")).string();

        outputStream.open(filepath);
        WriteHeader();
        liveResults.reserve(32768);
        frameHistory.reserve(128);
        isInitialized = true;
    }

    void TelemetryManager::Shutdown()
    {
        if (!isInitialized)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(mutex);

        if (outputStream.is_open())
        {
            for (const auto& result : liveResults)
            {
                if (profileCount++ > 0)
                {
                    outputStream << ",";
                }

                const char* safeName = result.name ? result.name : "Unknown";
                outputStream << "{\"cat\":\"function\",\"dur\":" << (result.endTimestamp - result.startTimestamp)
                    << ",\"name\":\"" << safeName << "\",\"ph\":\"X\",\"pid\":0,\"tid\":" << result.threadId
                    << ",\"ts\":" << result.startTimestamp;

                if (result.memoryCurrentBytes > 0 || result.memoryPeakBytes > 0)
                {
                    outputStream << ",\"memory_current\":" << result.memoryCurrentBytes
                        << ",\"memory_peak\":" << result.memoryPeakBytes
                        << ",\"memory_allocs\":" << result.memoryAllocations;
                }

                outputStream << "}";
            }

            WriteFooter();
            outputStream.close();
        }

        isInitialized = false;
        profileCount = 0;
    }

    void TelemetryManager::WriteProfile(const ProfileResult& result)
    {
        if (!isInitialized || !isRecordingEnabled)
        {
            return;
        }

        std::lock_guard<std::mutex> lock(mutex);

        if (liveResults.size() >= 32768)
        {
            liveResults.erase(liveResults.begin(), liveResults.begin() + 8192);
        }
        liveResults.push_back(result);

        const long long durUs =
            std::max<long long>(0, result.endTimestamp - result.startTimestamp);
        ScopeStats& stats = scopeStats[result.name ? result.name : "Unknown"];
        ++stats.count;
        stats.totalUs += durUs;
        stats.maxUs = std::max(stats.maxUs, durUs);
        int bucket = 0;
        while (bucket < 31 && (durUs >> (bucket + 1)) > 0) ++bucket;
        ++stats.buckets[static_cast<std::size_t>(bucket)];
    }

    bool TelemetryManager::DumpProfileLog(const std::string& path,
                                          const std::string& contextLines)
    {
        return DumpProfileLog(std::vector<std::string>{path}, contextLines);
    }

    bool TelemetryManager::DumpProfileLog(
        const std::vector<std::string>& paths,
        const std::string& contextLines)
    {
        std::lock_guard<std::mutex> lock(mutex);
        // Build the dump once, append it to every path. Never skip
        // an empty dump: "no scopes recorded" in the file is the
        // evidence that distinguishes recording-off from a lost file.
        std::ostringstream body;
        auto now = std::chrono::system_clock::now();
        std::time_t nowTime = std::chrono::system_clock::to_time_t(now);
        std::tm timeInfo;
#if defined(_WIN32)
        localtime_s(&timeInfo, &nowTime);
#else
        localtime_r(&nowTime, &timeInfo);
#endif
        body << "\n=== BananaGame profile dump "
            << std::put_time(&timeInfo, "%Y-%m-%d %H:%M:%S")
            << " (scopes since last dump) ===\n";
        if (!contextLines.empty())
            body << contextLines;
        if (scopeStats.empty())
        {
            body << "(no scopes recorded since last dump - "
                    "profiler recording was off or scopes are "
                    "compiled out)\n";
        }
        else
        {
            body << "scope | count | avg ms | p95 ms (approx) | max ms | total ms\n";
            std::vector<std::pair<std::string, ScopeStats>> rows(
                scopeStats.begin(), scopeStats.end());
            std::sort(rows.begin(), rows.end(),
                [](const auto& a, const auto& b)
                { return a.second.totalUs > b.second.totalUs; });
            for (const auto& [name, stats] : rows)
            {
                const long long p95Target =
                    (stats.count * 95 + 99) / 100;
                long long seen = 0;
                long long p95Us = stats.maxUs;
                for (int b = 0; b < 32; ++b)
                {
                    seen += stats.buckets[static_cast<std::size_t>(b)];
                    if (seen >= p95Target)
                    {
                        p95Us = std::min(stats.maxUs, 2LL << b);
                        break;
                    }
                }
                body << name << " | " << stats.count << " | "
                    << std::fixed << std::setprecision(3)
                    << (stats.count ? stats.totalUs / 1000.0 / stats.count : 0.0)
                    << " | " << p95Us / 1000.0
                    << " | " << stats.maxUs / 1000.0
                    << " | " << stats.totalUs / 1000.0 << "\n";
            }
        }
        scopeStats.clear();
        bool wroteAny = false;
        for (const auto& path : paths)
        {
            std::ofstream out(path, std::ios::app);
            if (!out) continue;
            out << body.str();
            out.flush();
            wroteAny = wroteAny || static_cast<bool>(out);
        }
        return wroteAny;
    }

    void TelemetryManager::WriteHeader()
    {
        outputStream << "{\"traceEvents\":[";
    }

    void TelemetryManager::WriteFooter()
    {
        outputStream << "]}";
        outputStream.flush();
    }

    void TelemetryManager::PushFrameSummary(const FrameSummary& summary)
    {
        std::lock_guard<std::mutex> lock(mutex);

        frameHistory.push_back(summary);
        if (frameHistory.size() > 120)
        {
            frameHistory.erase(frameHistory.begin());
        }
    }

    const std::vector<FrameSummary>& TelemetryManager::GetFrameHistory() const
    {
        return frameHistory;
    }

    const std::vector<ProfileResult>& TelemetryManager::GetLiveResults() const
    {
        return liveResults;
    }

    void TelemetryManager::ClearLiveResults()
    {
        std::lock_guard<std::mutex> lock(mutex);
        liveResults.clear();
    }
}
