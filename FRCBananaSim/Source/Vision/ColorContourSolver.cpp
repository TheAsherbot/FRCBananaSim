/**
 * @file ColorContourSolver.cpp
 * @brief Pixel-space RGB->HSV thresholding, 3x3 morphology, 8-connected components, and contour filtering.
 */

#include "Vision/ColorContourSolver.h"
#include "Vision/AprilTagPnPSolver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

namespace FRCBananaSim::Vision
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        double RadToDeg(double rad) { return rad * (180.0 / kPi); }

        // Fast integer RGB [0..255] -> OpenCV HSV (H in [0..180], S in [0..255], V in [0..255])
        inline void RgbToOpenCvHsv(uint8_t r, uint8_t g, uint8_t b, int& outH, int& outS, int& outV)
        {
            const int maxC = std::max({ static_cast<int>(r), static_cast<int>(g), static_cast<int>(b) });
            const int minC = std::min({ static_cast<int>(r), static_cast<int>(g), static_cast<int>(b) });
            const int delta = maxC - minC;

            outV = maxC;
            outS = (maxC > 0) ? ((delta * 255) / maxC) : 0;

            if (delta == 0)
            {
                outH = 0;
                return;
            }

            int h360 = 0;
            if (maxC == static_cast<int>(r))
            {
                h360 = (60 * (static_cast<int>(g) - static_cast<int>(b))) / delta;
                if (h360 < 0) h360 += 360;
            }
            else if (maxC == static_cast<int>(g))
            {
                h360 = 120 + (60 * (static_cast<int>(b) - static_cast<int>(r))) / delta;
            }
            else
            {
                h360 = 240 + (60 * (static_cast<int>(r) - static_cast<int>(g))) / delta;
            }
            outH = std::clamp(h360 / 2, 0, 180);
        }

        void MorphPass3x3(
            const std::vector<uint8_t>& src,
            std::vector<uint8_t>& dst,
            int w,
            int h,
            int u0,
            int v0,
            int u1,
            int v1,
            bool erode)
        {
            dst.assign(src.size(), 0u);
            for (int y = v0; y < v1; ++y)
            {
                for (int x = u0; x < u1; ++x)
                {
                    if (erode)
                    {
                        uint8_t ok = 1u;
                        for (int dy = -1; dy <= 1 && ok; ++dy)
                        {
                            const int ny = y + dy;
                            if (ny < v0 || ny >= v1) { ok = 0u; break; }
                            for (int dx = -1; dx <= 1; ++dx)
                            {
                                const int nx = x + dx;
                                if (nx < u0 || nx >= u1 || src[static_cast<size_t>(ny) * w + nx] == 0u)
                                {
                                    ok = 0u;
                                    break;
                                }
                            }
                        }
                        dst[static_cast<size_t>(y) * w + x] = ok;
                    }
                    else
                    {
                        uint8_t hit = 0u;
                        for (int dy = -1; dy <= 1 && !hit; ++dy)
                        {
                            const int ny = y + dy;
                            if (ny < v0 || ny >= v1) continue;
                            for (int dx = -1; dx <= 1; ++dx)
                            {
                                const int nx = x + dx;
                                if (nx >= u0 && nx < u1 && src[static_cast<size_t>(ny) * w + nx] != 0u)
                                {
                                    hit = 1u;
                                    break;
                                }
                            }
                        }
                        dst[static_cast<size_t>(y) * w + x] = hit;
                    }
                }
            }
        }
    } // namespace

    ColorContourOutput ColorContourSolver::Solve(
        const uint8_t* rgbaTopToBottom,
        int width,
        int height,
        const Renderer::CameraIntrinsics& intrinsics,
        const Robot::Schema::VisionPipelineConfig& pipe,
        const std::array<double, 4>& cropRect,
        bool generateDebugMask)
    {
        const auto tStart = std::chrono::steady_clock::now();
        ColorContourOutput out;
        if (!rgbaTopToBottom || width <= 0 || height <= 0) return out;

        const double xMinN = std::clamp(std::min(cropRect[0], cropRect[1]), -1.0, 1.0);
        const double xMaxN = std::clamp(std::max(cropRect[0], cropRect[1]), -1.0, 1.0);
        const double yMinN = std::clamp(std::min(cropRect[2], cropRect[3]), -1.0, 1.0);
        const double yMaxN = std::clamp(std::max(cropRect[2], cropRect[3]), -1.0, 1.0);

        const int u0 = std::clamp(static_cast<int>(std::floor((xMinN * 0.5 + 0.5) * width)), 0, width - 1);
        const int u1 = std::clamp(static_cast<int>(std::ceil((xMaxN * 0.5 + 0.5) * width)), u0 + 1, width);
        const int v0 = std::clamp(static_cast<int>(std::floor((0.5 - yMaxN * 0.5) * height)), 0, height - 1);
        const int v1 = std::clamp(static_cast<int>(std::ceil((0.5 - yMinN * 0.5) * height)), v0 + 1, height);

        const int hMin = std::clamp(static_cast<int>(std::lround(pipe.hsvMin[0])), 0, 180);
        const int hMax = std::clamp(static_cast<int>(std::lround(pipe.hsvMax[0])), 0, 180);
        const int sMin = std::clamp(static_cast<int>(std::lround(pipe.hsvMin[1])), 0, 255);
        const int sMax = std::clamp(static_cast<int>(std::lround(pipe.hsvMax[1])), 0, 255);
        const int vMin = std::clamp(static_cast<int>(std::lround(pipe.hsvMin[2])), 0, 255);
        const int vMax = std::clamp(static_cast<int>(std::lround(pipe.hsvMax[2])), 0, 255);
        const bool wrapHue = (hMin > hMax);

        const size_t totalPx = static_cast<size_t>(width) * static_cast<size_t>(height);
        thread_local std::vector<uint8_t> s_mask;
        thread_local std::vector<uint8_t> s_scratch;
        s_mask.assign(totalPx, 0u);
        s_scratch.assign(totalPx, 0u);
        auto& mask = s_mask;
        auto& scratch = s_scratch;

        for (int y = v0; y < v1; ++y)
        {
            for (int x = u0; x < u1; ++x)
            {
                const size_t pIdx = (static_cast<size_t>(y) * width + x) * 4u;
                int H = 0, S = 0, V = 0;
                RgbToOpenCvHsv(rgbaTopToBottom[pIdx + 0], rgbaTopToBottom[pIdx + 1], rgbaTopToBottom[pIdx + 2], H, S, V);
                const bool hOk = wrapHue ? (H >= hMin || H <= hMax) : (H >= hMin && H <= hMax);
                if (hOk && S >= sMin && S <= sMax && V >= vMin && V <= vMax)
                {
                    mask[static_cast<size_t>(y) * width + x] = 1u;
                }
            }
        }

        const int erodes = std::clamp(pipe.erosionSteps, 0, 8);
        const int dilates = std::clamp(pipe.dilationSteps, 0, 8);
        for (int i = 0; i < erodes; ++i)
        {
            MorphPass3x3(mask, scratch, width, height, u0, v0, u1, v1, true);
            mask.swap(scratch);
        }
        for (int i = 0; i < dilates; ++i)
        {
            MorphPass3x3(mask, scratch, width, height, u0, v0, u1, v1, false);
            mask.swap(scratch);
        }

        if (generateDebugMask)
        {
            out.maskWidth = width;
            out.maskHeight = height;
            out.debugMaskRgba.resize(totalPx * 4u);
            for (int y = 0; y < height; ++y)
            {
                const bool inY = (y >= v0 && y < v1);
                for (int x = 0; x < width; ++x)
                {
                    const bool inCrop = inY && (x >= u0 && x < u1);
                    const size_t i = static_cast<size_t>(y) * width + x;
                    const uint8_t val = !inCrop ? 36u : (mask[i] ? 255u : 0u);
                    out.debugMaskRgba[i * 4u + 0] = val;
                    out.debugMaskRgba[i * 4u + 1] = val;
                    out.debugMaskRgba[i * 4u + 2] = val;
                    out.debugMaskRgba[i * 4u + 3] = 255u;
                }
            }
        }

        // 8-connected component BFS extraction
        thread_local std::vector<uint8_t> s_visited;
        thread_local std::vector<int> s_queue;
        s_visited.assign(totalPx, 0u);
        auto& visited = s_visited;
        auto& queue = s_queue;
        if (queue.capacity() < 4096) queue.reserve(4096);

        const double totalImgArea = std::max(1.0, static_cast<double>(totalPx));
        int nextId = 0;

        for (int y = v0; y < v1; ++y)
        {
            for (int x = u0; x < u1; ++x)
            {
                const size_t seed = static_cast<size_t>(y) * width + x;
                if (mask[seed] == 0u || visited[seed] != 0u) continue;

                visited[seed] = 1u;
                queue.clear();
                queue.push_back(static_cast<int>(seed));

                int count = 0;
                int perim = 0;
                int minX = x, maxX = x, minY = y, maxY = y;
                double sumX = 0.0, sumY = 0.0;

                size_t head = 0;
                while (head < queue.size())
                {
                    const int cur = queue[head++];
                    const int cy = cur / width;
                    const int cx = cur % width;
                    ++count;
                    sumX += static_cast<double>(cx);
                    sumY += static_cast<double>(cy);
                    minX = std::min(minX, cx);
                    maxX = std::max(maxX, cx);
                    minY = std::min(minY, cy);
                    maxY = std::max(maxY, cy);

                    // 4-neighbor boundary count estimates perimeter cleanly
                    bool isBoundary = false;
                    const int n4x[4] = { cx - 1, cx + 1, cx, cx };
                    const int n4y[4] = { cy, cy, cy - 1, cy + 1 };
                    for (int k = 0; k < 4; ++k)
                    {
                        if (n4x[k] < u0 || n4x[k] >= u1 || n4y[k] < v0 || n4y[k] >= v1
                            || mask[static_cast<size_t>(n4y[k]) * width + n4x[k]] == 0u)
                        {
                            isBoundary = true;
                            break;
                        }
                    }
                    if (isBoundary) ++perim;

                    for (int dy = -1; dy <= 1; ++dy)
                    {
                        const int ny = cy + dy;
                        if (ny < v0 || ny >= v1) continue;
                        for (int dx = -1; dx <= 1; ++dx)
                        {
                            if (dx == 0 && dy == 0) continue;
                            const int nx = cx + dx;
                            if (nx < u0 || nx >= u1) continue;
                            const size_t ni = static_cast<size_t>(ny) * width + nx;
                            if (mask[ni] != 0u && visited[ni] == 0u)
                            {
                                visited[ni] = 1u;
                                queue.push_back(static_cast<int>(ni));
                            }
                        }
                    }
                }

                const double bw = static_cast<double>(maxX - minX + 1);
                const double bh = static_cast<double>(maxY - minY + 1);
                const double boxArea = std::max(1.0, bw * bh);
                const double taPct = (static_cast<double>(count) / totalImgArea) * 100.0;
                const double aspect = bw / std::max(1.0, bh);
                const double fullness = static_cast<double>(count) / boxArea;

                if (taPct < pipe.minAreaPct || taPct > pipe.maxAreaPct) continue;
                if (aspect < pipe.minAspectRatio || aspect > pipe.maxAspectRatio) continue;
                if (fullness < pipe.minFullness) continue;

                ColorContourBlob blob;
                blob.id = nextId++;
                blob.pixelCount = count;
                blob.perimeterPx = std::max(1, perim);
                blob.minX = minX;
                blob.minY = minY;
                blob.maxX = maxX;
                blob.maxY = maxY;
                blob.centroidX = sumX / static_cast<double>(count);
                blob.centroidY = sumY / static_cast<double>(count);
                blob.aspectRatio = aspect;
                blob.fullness = fullness;
                blob.circularity = std::clamp(
                    (4.0 * kPi * static_cast<double>(count)) / static_cast<double>(blob.perimeterPx * blob.perimeterPx),
                    0.0, 1.0);
                blob.taPct = taPct;

                const double u = blob.centroidX;
                const double v = blob.centroidY;
                blob.txDeg = RadToDeg(std::atan2(u - intrinsics.cx, intrinsics.fx));
                blob.tyDeg = RadToDeg(std::atan2(intrinsics.cy - v, intrinsics.fy));
                const glm::dvec2 undist = AprilTagPnPSolver::UndistortNormalizedNewton(
                    intrinsics,
                    glm::dvec2((u - intrinsics.cx) / intrinsics.fx, (v - intrinsics.cy) / intrinsics.fy),
                    6);
                blob.txncDeg = RadToDeg(std::atan2(undist.x, 1.0));
                blob.tyncDeg = RadToDeg(std::atan2(-undist.y, 1.0));

                blob.cornersPx = {
                    glm::dvec2(static_cast<double>(minX), static_cast<double>(minY)),
                    glm::dvec2(static_cast<double>(maxX), static_cast<double>(minY)),
                    glm::dvec2(static_cast<double>(maxX), static_cast<double>(maxY)),
                    glm::dvec2(static_cast<double>(minX), static_cast<double>(maxY))
                };
                out.blobs.push_back(std::move(blob));
            }
        }

        if (!out.blobs.empty())
        {
            const std::string& sm = pipe.sortMode;
            std::sort(out.blobs.begin(), out.blobs.end(), [&](const ColorContourBlob& a, const ColorContourBlob& b)
            {
                if (sm == "smallest") return a.pixelCount < b.pixelCount;
                if (sm == "leftmost") return a.centroidX < b.centroidX;
                if (sm == "rightmost") return a.centroidX > b.centroidX;
                if (sm == "closest") return a.maxY > b.maxY;
                return a.pixelCount > b.pixelCount; // "largest" default
            });
            out.valid = true;
        }

        const auto tEnd = std::chrono::steady_clock::now();
        out.computeMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
        return out;
    }
}
