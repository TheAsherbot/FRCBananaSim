/**
 * @file TelemetryTimer.cpp
 * @brief Implementation of the RAII-based execution scope timer.
 */

#include "Telemetry/TelemeteryViewer/TelemetryTimer.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"
#include "Telemetry/TelemeteryViewer/MemoryTracker.h"

#include <chrono>
#include <cstring>
#include <thread>

namespace FRCBananaSim::Telemetry
{
    TelemetryTimer::TelemetryTimer(const char* name)
        : name(name), isStopped(!TelemetryManager::Get().IsRecordingEnabled())
    {
        if (!isStopped)
        {
            startTimepoint = std::chrono::high_resolution_clock::now();
        }
    }

    TelemetryTimer::~TelemetryTimer()
    {
        if (!isStopped)
        {
            Stop();
        }
    }

    void TelemetryTimer::Stop()
    {
        if (!TelemetryManager::Get().IsRecordingEnabled())
        {
            isStopped = true;
            return;
        }

        auto endTimepoint = std::chrono::high_resolution_clock::now();

        long long start = std::chrono::time_point_cast<std::chrono::microseconds>(startTimepoint).time_since_epoch().count();
        long long end = std::chrono::time_point_cast<std::chrono::microseconds>(endTimepoint).time_since_epoch().count();

        static thread_local uint32_t cachedThreadId =
            static_cast<uint32_t>(std::hash<std::thread::id>{}(std::this_thread::get_id()));

        ProfileResult result;
        result.name = name;
        result.startTimestamp = start;
        result.endTimestamp = end;
        result.threadId = cachedThreadId;

        // Take a memory snapshot precisely at the end of the frame using fast strcmp
        if (name && std::strcmp(name, "Frame") == 0)
        {
            result.memoryCurrentBytes = MemoryTracker::GetCurrentBytes();
            result.memoryPeakBytes = MemoryTracker::GetPeakBytes();
            result.memoryAllocations = MemoryTracker::GetActiveAllocationCount();
        }

        TelemetryManager::Get().WriteProfile(result);

        isStopped = true;
    }
}
