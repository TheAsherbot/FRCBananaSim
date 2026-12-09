/**
 * @file ProfilerUI.cpp
 * @brief Implementation of the flame graph and profiler statistics rendering.
 */

#include "Telemetry/TelemeteryViewer/ProfilerUI.h"
#include "Telemetry/TelemeteryViewer/MemoryTracker.h"
#include "Telemetry/TelemeteryViewer/TelemetryManager.h"

#include <imgui/imgui.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <unordered_map>

namespace FRCBananaSim::Telemetry
{
    ProfilerUI::ProfilerUI()
        : scrollOffsetX(0.0f),
        zoomLevel(1.0f),
        selectedFrameIndex(-1),
        lastIndexedResultCount(0)
    {}

    ProfilerUI::~ProfilerUI()
    {}

    void ProfilerUI::Render(const std::vector<ProfileResult>& results, const std::vector<FrameSummary>& history)
    {
        // Recording is opt-in; it does not run until Start is clicked.
        TelemetryManager& manager = TelemetryManager::Get();
        if (ImGui::Button(manager.IsRecordingEnabled() ? "Stop Recording" : "Start Recording"))
        {
            if (manager.IsRecordingEnabled())
            {
                manager.SetRecordingEnabled(false);
            }
            else
            {
                manager.ClearLiveResults();
                manager.SetRecordingEnabled(true);
            }
        }
        ImGui::SameLine();
        ImGui::Text("%s, %zu samples", manager.IsRecordingEnabled() ? "recording" : "stopped", results.size());
        ImGui::Separator();
        // --- Frame History Timeline ---
        if (ImGui::CollapsingHeader("Frame Timeline", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (!history.empty())
            {
                int count = static_cast<int>(history.size());

                // Dynamically size the timeline array instead of hardcapping at 120
                std::vector<float> frameTimes(count);
                for (int i = 0; i < count; ++i)
                {
                    frameTimes[i] = static_cast<float>(history[i].totalFrameMs);
                }

                float maxVal = *std::max_element(frameTimes.begin(), frameTimes.end());
                if (maxVal < 1.0f)
                {
                    maxVal = 1.0f;
                }
                char overlay[64];
                snprintf(overlay, sizeof(overlay), "%.2f ms", frameTimes.back());
                ImGui::PlotLines("##FrameGraph", frameTimes.data(), count, 0, overlay, 0.0f, maxVal * 1.2f, ImVec2(0, 80));
            }
        }

        // --- Incremental Frame Indexing O(1) ---
        int previousFrameCount = static_cast<int>(frameIndices.size());
        bool wasAtLatest = (previousFrameCount == 0) || (selectedFrameIndex >= previousFrameCount - 1);

        if (results.size() < lastIndexedResultCount ||
            (!frameIndices.empty() && (frameIndices.back() >= results.size() ||
                !results[frameIndices.back()].name ||
                std::strcmp(results[frameIndices.back()].name, "Frame") != 0)))
        {
            frameIndices.clear();
            lastIndexedResultCount = 0;
        }

        // Only scan new scopes appended since the previous frame
        for (std::size_t i = lastIndexedResultCount; i < results.size(); ++i)
        {
            if (results[i].name && std::strcmp(results[i].name, "Frame") == 0)
            {
                frameIndices.push_back(i);
            }
        }
        lastIndexedResultCount = results.size();

        if (!frameIndices.empty())
        {
            if (wasAtLatest || selectedFrameIndex < 0 || selectedFrameIndex >= static_cast<int>(frameIndices.size()))
            {
                selectedFrameIndex = static_cast<int>(frameIndices.size()) - 1;
            }
        }

        // --- Memory Stats ---
        std::size_t currentBytes = MemoryTracker::GetCurrentBytes();
        std::size_t peakBytes = MemoryTracker::GetPeakBytes();
        std::size_t allocCount = MemoryTracker::GetActiveAllocationCount();
        bool isLiveMemory = true;

        if (!frameIndices.empty() && selectedFrameIndex >= 0 && selectedFrameIndex < static_cast<int>(frameIndices.size()))
        {
            const ProfileResult& r = results[frameIndices[selectedFrameIndex]];
            if (r.memoryCurrentBytes > 0 || r.memoryPeakBytes > 0)
            {
                currentBytes = r.memoryCurrentBytes;
                peakBytes = r.memoryPeakBytes;
                allocCount = r.memoryAllocations;
                isLiveMemory = false;
            }
        }

        if (ImGui::CollapsingHeader(isLiveMemory ? "Live App Memory" : "Recorded Frame Memory", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Text("Current:     %.2f MB", static_cast<double>(currentBytes) / (1024.0 * 1024.0));
            ImGui::Text("Peak:        %.2f MB", static_cast<double>(peakBytes) / (1024.0 * 1024.0));
            ImGui::Text("Allocations: %zu", allocCount);
        }

        // --- Flame Graph ---
        if (ImGui::CollapsingHeader("Flame Graph", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (results.empty())
            {
                ImGui::TextDisabled("No profiling data captured yet.");
                return;
            }

            long long frameStart = results.front().startTimestamp;
            long long frameEnd = results.back().endTimestamp;
            std::size_t frameSliceStart = 0;
            std::size_t frameSliceEnd = results.size() - 1;

            if (!frameIndices.empty())
            {
                ImGui::SliderInt("Scrub Frame", &selectedFrameIndex, 0, static_cast<int>(frameIndices.size()) - 1);
                ImGui::SameLine();
                if (ImGui::Button("Go to Latest"))
                {
                    selectedFrameIndex = static_cast<int>(frameIndices.size()) - 1;
                }

                std::size_t frameEndIdx = frameIndices[selectedFrameIndex];
                std::size_t frameStartIdx = (selectedFrameIndex == 0) ? 0 : (frameIndices[selectedFrameIndex - 1] + 1);

                frameSliceStart = frameStartIdx;
                frameSliceEnd = frameEndIdx;
                frameStart = results[frameEndIdx].startTimestamp;
                frameEnd = results[frameEndIdx].endTimestamp;
            }

            // Zoom controls
            ImGui::SliderFloat("Zoom", &zoomLevel, 0.1f, 50.0f, "%.1fx");
            if (ImGui::Button("Reset Zoom"))
            {
                zoomLevel = 1.0f;
                scrollOffsetX = 0.0f;
            }

            long long frameRange = frameEnd - frameStart;
            if (frameRange <= 0)
            {
                frameRange = 1;
            }

            // Sort frame scopes by startTimestamp ASC, duration DESC so outer parent scopes are at top depth 0
            struct ScopeEntry
            {
                const ProfileResult* result;
                int depth;
            };

            std::vector<const ProfileResult*> sortedSlice;
            sortedSlice.reserve(frameSliceEnd - frameSliceStart + 1);
            for (std::size_t i = frameSliceStart; i <= frameSliceEnd; ++i)
            {
                const ProfileResult& r = results[i];
                if (r.startTimestamp < frameStart || r.endTimestamp > frameEnd + 1)
                {
                    continue;
                }
                sortedSlice.push_back(&r);
            }

            std::sort(sortedSlice.begin(), sortedSlice.end(),
                [](const ProfileResult* a, const ProfileResult* b)
                {
                    if (a->startTimestamp != b->startTimestamp)
                    {
                        return a->startTimestamp < b->startTimestamp;
                    }
                    return (a->endTimestamp - a->startTimestamp) > (b->endTimestamp - b->startTimestamp);
                });

            std::vector<ScopeEntry> visibleScopes;
            visibleScopes.reserve(sortedSlice.size());
            std::vector<long long> depthEndStack;

            for (const ProfileResult* rPtr : sortedSlice)
            {
                const ProfileResult& r = *rPtr;

                // Pop scopes that have ended
                while (!depthEndStack.empty() && r.startTimestamp >= depthEndStack.back())
                {
                    depthEndStack.pop_back();
                }

                int depth = static_cast<int>(depthEndStack.size());
                depthEndStack.push_back(r.endTimestamp);

                visibleScopes.push_back({ &r, depth });
            }

            // Draw
            const float barHeight = 22.0f;
            const float padding = 2.0f;

            int maxDepth = 0;
            for (const ScopeEntry& entry : visibleScopes)
            {
                if (entry.depth > maxDepth)
                {
                    maxDepth = entry.depth;
                }
            }

            float canvasHeight = (maxDepth + 1) * (barHeight + padding) + padding;
            ImVec2 canvasSize = ImVec2(ImGui::GetContentRegionAvail().x, canvasHeight);

            ImGui::BeginChild("FlameCanvas", canvasSize, true, ImGuiWindowFlags_HorizontalScrollbar);

            ImVec2 canvasPos = ImGui::GetCursorScreenPos();
            float canvasWidth = ImGui::GetContentRegionAvail().x * zoomLevel;

            ImDrawList* drawList = ImGui::GetWindowDrawList();
            bool isWindowHovered = ImGui::IsWindowHovered();
            const ProfileResult* hoveredResult = nullptr;

            // Color palette based on scope name hash
            auto hashColor = [](const char* name) -> ImU32
                {
                    unsigned int hash = 2166136261u;
                    if (name)
                    {
                        for (const char* c = name; *c; ++c)
                        {
                            hash ^= static_cast<unsigned int>(*c);
                            hash *= 16777619u;
                        }
                    }
                    float h = static_cast<float>(hash % 360) / 360.0f;
                    return ImGui::ColorConvertFloat4ToU32(ImVec4(
                        0.5f + 0.5f * std::cos(6.2831853f * (h + 0.0f)),
                        0.5f + 0.5f * std::cos(6.2831853f * (h + 0.333f)),
                        0.5f + 0.5f * std::cos(6.2831853f * (h + 0.666f)),
                        0.85f));
                };

            for (const ScopeEntry& entry : visibleScopes)
            {
                const ProfileResult& r = *entry.result;

                float normalizedStart = static_cast<float>(r.startTimestamp - frameStart) / static_cast<float>(frameRange);
                float normalizedEnd = static_cast<float>(r.endTimestamp - frameStart) / static_cast<float>(frameRange);

                float x0 = canvasPos.x + normalizedStart * canvasWidth;
                float x1 = canvasPos.x + normalizedEnd * canvasWidth;
                float y0 = canvasPos.y + entry.depth * (barHeight + padding);
                float y1 = y0 + barHeight;

                // Skip bars that are too narrow to see
                if ((x1 - x0) < 1.0f)
                {
                    continue;
                }

                ImU32 color = hashColor(r.name);
                drawList->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), color, 2.0f);
                drawList->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), IM_COL32(0, 0, 0, 80), 2.0f);

                // Label if the bar is wide enough
                float barWidth = x1 - x0;
                if (barWidth > 40.0f)
                {
                    float durationUs = static_cast<float>(r.endTimestamp - r.startTimestamp);
                    char label[128];
                    if (durationUs >= 1000.0f)
                    {
                        snprintf(label, sizeof(label), "%s (%.2f ms)", r.name ? r.name : "?", durationUs / 1000.0f);
                    }
                    else
                    {
                        snprintf(label, sizeof(label), "%s (%.0f us)", r.name ? r.name : "?", durationUs);
                    }

                    ImVec2 textSize = ImGui::CalcTextSize(label);
                    if (textSize.x < barWidth - 4.0f)
                    {
                        drawList->AddText(ImVec2(x0 + 2.0f, y0 + 2.0f), IM_COL32(255, 255, 255, 255), label);
                    }
                    else
                    {
                        drawList->AddText(ImVec2(x0 + 2.0f, y0 + 2.0f), IM_COL32(255, 255, 255, 255), r.name ? r.name : "?");
                    }
                }

                if (isWindowHovered && ImGui::IsMouseHoveringRect(ImVec2(x0, y0), ImVec2(x1, y1)))
                {
                    hoveredResult = &r;
                }
            }

            if (hoveredResult)
            {
                ImGui::BeginTooltip();
                ImGui::Text("Scope: %s", hoveredResult->name ? hoveredResult->name : "Unknown");
                float durationUs = static_cast<float>(hoveredResult->endTimestamp - hoveredResult->startTimestamp);
                ImGui::Text("Duration: %.3f ms (%.0f us)", durationUs / 1000.0f, durationUs);
                ImGui::Text("Thread: %u", hoveredResult->threadId);
                ImGui::EndTooltip();
            }

            // Reserve space so scrollbar works properly
            ImGui::Dummy(ImVec2(canvasWidth, canvasHeight));

            ImGui::EndChild();
        }
    }
}
