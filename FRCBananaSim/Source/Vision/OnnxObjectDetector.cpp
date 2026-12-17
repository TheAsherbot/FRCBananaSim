/**
 * @file OnnxObjectDetector.cpp
 * @brief ONNX Runtime C++ CPU inference + pure-pixel HSV/circularity fallback detector.
 */

#include "Vision/OnnxObjectDetector.h"
#include "Vision/AprilTagPnPSolver.h"
#include "Vision/ColorContourSolver.h"

#if defined(FRCBANANASIM_HAS_ONNX) && FRCBANANASIM_HAS_ONNX
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#include <onnxruntime_cxx_api.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

namespace FRCBananaSim::Vision
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        bool CheckOnnxRuntimeDllLoadable()
        {
#if defined(FRCBANANASIM_HAS_ONNX) && FRCBANANASIM_HAS_ONNX
#ifdef _WIN32
            static const bool s_loaded = []() -> bool
            {
                if (GetModuleHandleW(L"onnxruntime.dll") != nullptr) return true;
                return LoadLibraryW(L"onnxruntime.dll") != nullptr;
            }();
            return s_loaded;
#else
            return true;
#endif
#else
            return false;
#endif
        }

        double RadToDeg(double rad) { return rad * (180.0 / kPi); }

        std::vector<std::string> LoadLabelsFile(const std::string& labelsPath)
        {
            std::vector<std::string> labels;
            if (labelsPath.empty()) return labels;
            std::ifstream ifs(labelsPath);
            if (!ifs.is_open()) return labels;
            std::string line;
            while (std::getline(ifs, line))
            {
                while (!line.empty() && (line.back() == '\r' || line.back() == '\n' || line.back() == ' '))
                {
                    line.pop_back();
                }
                if (!line.empty()) labels.push_back(line);
            }
            return labels;
        }

        double ComputeIoU(const std::array<glm::dvec2, 4>& a, const std::array<glm::dvec2, 4>& b)
        {
            const double ax0 = a[0].x, ay0 = a[0].y, ax1 = a[2].x, ay1 = a[2].y;
            const double bx0 = b[0].x, by0 = b[0].y, bx1 = b[2].x, by1 = b[2].y;
            const double ix0 = std::max(ax0, bx0);
            const double iy0 = std::max(ay0, by0);
            const double ix1 = std::min(ax1, bx1);
            const double iy1 = std::min(ay1, by1);
            const double iw = std::max(0.0, ix1 - ix0);
            const double ih = std::max(0.0, iy1 - iy0);
            const double inter = iw * ih;
            const double areaA = std::max(0.0, ax1 - ax0) * std::max(0.0, ay1 - ay0);
            const double areaB = std::max(0.0, bx1 - bx0) * std::max(0.0, by1 - by0);
            const double uni = areaA + areaB - inter;
            return (uni > 1e-6) ? (inter / uni) : 0.0;
        }
    } // namespace

    struct OnnxObjectDetector::Impl
    {
#if defined(FRCBANANASIM_HAS_ONNX) && FRCBANANASIM_HAS_ONNX
        std::unique_ptr<Ort::Env> env;
        std::unique_ptr<Ort::Session> session;
        std::string loadedModelPath;
        std::string loadedLabelsPath;
        std::string failedModelPath;
        std::string failedModelError;
        std::filesystem::file_time_type failedModelMtime{};
        bool hasFailedMtime = false;
        std::vector<std::string> labels;
        int inputW = 320;
        int inputH = 320;
        bool nhwc = false;
        std::string inputName;
        std::vector<std::string> outputNames;

        void LatchFailure(const std::string& modelPath, const std::string& err)
        {
            failedModelPath = modelPath;
            failedModelError = err;
            std::error_code ec;
            auto mtime = std::filesystem::last_write_time(modelPath, ec);
            hasFailedMtime = !ec;
            if (!ec) failedModelMtime = mtime;
        }

        bool EnsureLoaded(const std::string& modelPath, const std::string& labelsPath, std::string& outErr)
        {
            if (modelPath.empty()) return false;
            if (!CheckOnnxRuntimeDllLoadable())
            {
                outErr = "onnxruntime.dll not found (using HSV fallback)";
                return false;
            }
            std::error_code ec;
            const bool exists = std::filesystem::exists(modelPath, ec);
            if (failedModelPath == modelPath)
            {
                auto curMtime = exists ? std::filesystem::last_write_time(modelPath, ec) : std::filesystem::file_time_type{};
                const bool sameFileState = (!exists && !hasFailedMtime) || (exists && hasFailedMtime && curMtime == failedModelMtime && !ec);
                if (sameFileState)
                {
                    outErr = failedModelError;
                    return false;
                }
                failedModelPath.clear();
            }
            if (!exists)
            {
                LatchFailure(modelPath, "ONNX model not found: " + modelPath);
                outErr = failedModelError;
                return false;
            }
            if (session && loadedModelPath == modelPath)
            {
                if (loadedLabelsPath != labelsPath)
                {
                    labels = LoadLabelsFile(labelsPath);
                    loadedLabelsPath = labelsPath;
                }
                return true;
            }

            try
            {
                if (!env)
                {
                    env = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "FRCBananaVision");
                }
                Ort::SessionOptions opts;
                opts.SetIntraOpNumThreads(1);
                opts.SetInterOpNumThreads(1);
                opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_BASIC);

#ifdef _WIN32
                const std::wstring wPath = std::filesystem::path(modelPath).wstring();
                session = std::make_unique<Ort::Session>(*env, wPath.c_str(), opts);
#else
                session = std::make_unique<Ort::Session>(*env, modelPath.c_str(), opts);
#endif
                Ort::AllocatorWithDefaultOptions alloc;
                if (session->GetInputCount() > 0)
                {
                    auto inPtr = session->GetInputNameAllocated(0, alloc);
                    inputName = inPtr.get() ? inPtr.get() : "images";
                    auto typeInfo = session->GetInputTypeInfo(0);
                    auto tensorInfo = typeInfo.GetTensorTypeAndShapeInfo();
                    auto shape = tensorInfo.GetShape();
                    inputH = 320;
                    inputW = 320;
                    nhwc = false;
                    if (shape.size() == 4)
                    {
                        if (shape[1] == 3)
                        {
                            nhwc = false;
                            if (shape[2] > 0) inputH = static_cast<int>(shape[2]);
                            if (shape[3] > 0) inputW = static_cast<int>(shape[3]);
                        }
                        else if (shape[3] == 3)
                        {
                            nhwc = true;
                            if (shape[1] > 0) inputH = static_cast<int>(shape[1]);
                            if (shape[2] > 0) inputW = static_cast<int>(shape[2]);
                        }
                    }
                }

                outputNames.clear();
                const size_t outCount = session->GetOutputCount();
                for (size_t i = 0; i < outCount; ++i)
                {
                    auto outPtr = session->GetOutputNameAllocated(i, alloc);
                    if (outPtr.get()) outputNames.emplace_back(outPtr.get());
                }

                loadedModelPath = modelPath;
                loadedLabelsPath = labelsPath;
                failedModelPath.clear();
                failedModelError.clear();
                labels = LoadLabelsFile(labelsPath);
                return !outputNames.empty();
            }
            catch (const std::exception& e)
            {
                session.reset();
                loadedModelPath.clear();
                LatchFailure(modelPath, std::string("ONNX load failed: ") + e.what());
                outErr = failedModelError;
                return false;
            }
        }
#endif
    };

    OnnxObjectDetector::OnnxObjectDetector()
        : impl_(std::make_unique<Impl>())
    {
    }

    OnnxObjectDetector::~OnnxObjectDetector() = default;
    OnnxObjectDetector::OnnxObjectDetector(OnnxObjectDetector&&) noexcept = default;
    OnnxObjectDetector& OnnxObjectDetector::operator=(OnnxObjectDetector&&) noexcept = default;

    bool OnnxObjectDetector::IsOnnxRuntimeAvailable()
    {
        return CheckOnnxRuntimeDllLoadable();
    }

    ObjectDetectOutput OnnxObjectDetector::Detect(
        const uint8_t* rgbaTopToBottom,
        int width,
        int height,
        const Renderer::CameraIntrinsics& intrinsics,
        const Robot::Schema::VisionPipelineConfig& pipe,
        const std::array<double, 4>& cropRect,
        bool generateDebugMask)
    {
        const auto tStart = std::chrono::steady_clock::now();
        ObjectDetectOutput out;
        if (!rgbaTopToBottom || width <= 0 || height <= 0) return out;

        const double totalImgArea = std::max(1.0, static_cast<double>(width) * static_cast<double>(height));

        auto matchesClassFilter = [&](const std::string& cls) -> bool
        {
            if (pipe.targetClasses.empty()) return true;
            return std::find(pipe.targetClasses.begin(), pipe.targetClasses.end(), cls) != pipe.targetClasses.end();
        };

#if defined(FRCBANANASIM_HAS_ONNX) && FRCBANANASIM_HAS_ONNX
        if (!pipe.modelPath.empty())
        {
            std::string loadErr;
            if (impl_->EnsureLoaded(pipe.modelPath, pipe.labelsPath, loadErr))
            {
                try
                {
                    const int dstW = std::max(32, impl_->inputW);
                    const int dstH = std::max(32, impl_->inputH);

                    // Letterbox resize from RGBA8 to normalized float32 [0, 1]
                    const float scale = std::min(static_cast<float>(dstW) / width, static_cast<float>(dstH) / height);
                    const int scaledW = std::max(1, static_cast<int>(std::lround(width * scale)));
                    const int scaledH = std::max(1, static_cast<int>(std::lround(height * scale)));
                    const int padX = (dstW - scaledW) / 2;
                    const int padY = (dstH - scaledH) / 2;

                    std::vector<float> inputTensor(static_cast<size_t>(3) * dstH * dstW, 114.0f / 255.0f);
                    const size_t planeStride = static_cast<size_t>(dstH) * dstW;
                    for (int dy = 0; dy < scaledH; ++dy)
                    {
                        const int sy = std::clamp(static_cast<int>(dy / scale), 0, height - 1);
                        const int outY = dy + padY;
                        for (int dx = 0; dx < scaledW; ++dx)
                        {
                            const int sx = std::clamp(static_cast<int>(dx / scale), 0, width - 1);
                            const int outX = dx + padX;
                            const size_t srcIdx = (static_cast<size_t>(sy) * width + sx) * 4u;
                            const float r = rgbaTopToBottom[srcIdx + 0] / 255.0f;
                            const float g = rgbaTopToBottom[srcIdx + 1] / 255.0f;
                            const float b = rgbaTopToBottom[srcIdx + 2] / 255.0f;
                            if (impl_->nhwc)
                            {
                                const size_t idx = (static_cast<size_t>(outY) * dstW + outX) * 3u;
                                inputTensor[idx + 0] = r;
                                inputTensor[idx + 1] = g;
                                inputTensor[idx + 2] = b;
                            }
                            else
                            {
                                const size_t idx = static_cast<size_t>(outY) * dstW + outX;
                                inputTensor[0 * planeStride + idx] = r;
                                inputTensor[1 * planeStride + idx] = g;
                                inputTensor[2 * planeStride + idx] = b;
                            }
                        }
                    }

                    std::array<int64_t, 4> inShape = impl_->nhwc
                        ? std::array<int64_t, 4>{ 1, dstH, dstW, 3 }
                        : std::array<int64_t, 4>{ 1, 3, dstH, dstW };

                    Ort::MemoryInfo memInfo = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
                    Ort::Value inVal = Ort::Value::CreateTensor<float>(
                        memInfo, inputTensor.data(), inputTensor.size(), inShape.data(), inShape.size());

                    const char* inNames[1] = { impl_->inputName.c_str() };
                    std::vector<const char*> outNamesC;
                    for (const auto& s : impl_->outputNames) outNamesC.push_back(s.c_str());

                    auto outputs = impl_->session->Run(
                        Ort::RunOptions{ nullptr },
                        inNames, &inVal, 1,
                        outNamesC.data(), outNamesC.size());

                    if (!outputs.empty() && outputs[0].IsTensor())
                    {
                        auto info = outputs[0].GetTensorTypeAndShapeInfo();
                        auto shape = info.GetShape();
                        const float* data = outputs[0].GetTensorData<float>();
                        const size_t elemCount = info.GetElementCount();

                        std::vector<ObjectDetectionPixel> rawDets;
                        auto pushBox = [&](double cxL, double cyL, double wL, double hL, int clsId, double conf)
                        {
                            if (conf < pipe.confidenceThreshold) return;
                            const double x0 = std::clamp((cxL - 0.5 * wL - padX) / scale, 0.0, static_cast<double>(width));
                            const double y0 = std::clamp((cyL - 0.5 * hL - padY) / scale, 0.0, static_cast<double>(height));
                            const double x1 = std::clamp((cxL + 0.5 * wL - padX) / scale, 0.0, static_cast<double>(width));
                            const double y1 = std::clamp((cyL + 0.5 * hL - padY) / scale, 0.0, static_cast<double>(height));
                            const double bw = x1 - x0;
                            const double bh = y1 - y0;
                            if (bw <= 1.0 || bh <= 1.0) return;

                            const double u = 0.5 * (x0 + x1);
                            const double v = 0.5 * (y0 + y1);
                            const double nx = (u - width * 0.5) / (width * 0.5);
                            const double ny = (height * 0.5 - v) / (height * 0.5);
                            if (nx < cropRect[0] || nx > cropRect[1] || ny < cropRect[2] || ny > cropRect[3]) return;

                            const double taPct = (bw * bh / totalImgArea) * 100.0;
                            if (taPct < pipe.minAreaPct || taPct > pipe.maxAreaPct) return;

                            std::string clsName = (clsId >= 0 && static_cast<size_t>(clsId) < impl_->labels.size())
                                ? impl_->labels[static_cast<size_t>(clsId)]
                                : ("class_" + std::to_string(clsId));
                            if (!matchesClassFilter(clsName)) return;

                            ObjectDetectionPixel det;
                            det.classId = clsId;
                            det.className = std::move(clsName);
                            det.confidence = conf;
                            det.taPct = taPct;
                            det.txDeg = RadToDeg(std::atan2(u - intrinsics.cx, intrinsics.fx));
                            det.tyDeg = RadToDeg(std::atan2(intrinsics.cy - v, intrinsics.fy));
                            const glm::dvec2 undist = AprilTagPnPSolver::UndistortNormalizedNewton(
                                intrinsics,
                                glm::dvec2((u - intrinsics.cx) / intrinsics.fx, (v - intrinsics.cy) / intrinsics.fy),
                                6);
                            det.txncDeg = RadToDeg(std::atan2(undist.x, 1.0));
                            det.tyncDeg = RadToDeg(std::atan2(-undist.y, 1.0));
                            det.cornersPx = {
                                glm::dvec2(x0, y0), glm::dvec2(x1, y0),
                                glm::dvec2(x1, y1), glm::dvec2(x0, y1)
                            };
                            rawDets.push_back(std::move(det));
                        };

                        bool recognizedOutput = false;

                        if (outputs.size() >= 4
                            && outputs[0].IsTensor() && outputs[1].IsTensor()
                            && outputs[2].IsTensor() && outputs[3].IsTensor())
                        {
                            // Multi-output SSD layout: boxes [1,M,4], classes [1,M], scores [1,M], count [1]
                            const auto bInfo = outputs[0].GetTensorTypeAndShapeInfo();
                            const auto cInfo = outputs[1].GetTensorTypeAndShapeInfo();
                            const auto sInfo = outputs[2].GetTensorTypeAndShapeInfo();
                            const auto nInfo = outputs[3].GetTensorTypeAndShapeInfo();
                            const auto bShape = bInfo.GetShape();
                            if (bShape.size() == 3 && bShape[2] == 4
                                && cInfo.GetElementCount() > 0 && sInfo.GetElementCount() > 0 && nInfo.GetElementCount() > 0)
                            {
                                const size_t maxCap = std::min({
                                    bInfo.GetElementCount() / 4u,
                                    cInfo.GetElementCount(),
                                    sInfo.GetElementCount()
                                });
                                if (maxCap > 0)
                                {
                                    recognizedOutput = true;
                                    const float* boxes = outputs[0].GetTensorData<float>();
                                    const float* classes = outputs[1].GetTensorData<float>();
                                    const float* scores = outputs[2].GetTensorData<float>();
                                    const float* cntPtr = outputs[3].GetTensorData<float>();
                                    const int rawN = cntPtr ? static_cast<int>(std::lround(cntPtr[0])) : static_cast<int>(maxCap);
                                    const int nDet = std::clamp(rawN, 0, static_cast<int>(maxCap));
                                    for (int i = 0; i < nDet; ++i)
                                    {
                                        const double score = scores[i];
                                        const int clsId = static_cast<int>(std::lround(classes[i]));
                                        double y0 = boxes[i * 4 + 0];
                                        double x0 = boxes[i * 4 + 1];
                                        double y1 = boxes[i * 4 + 2];
                                        double x1 = boxes[i * 4 + 3];
                                        if (x1 <= 1.5 && y1 <= 1.5)
                                        {
                                            x0 *= dstW; x1 *= dstW; y0 *= dstH; y1 *= dstH;
                                        }
                                        pushBox(0.5 * (x0 + x1), 0.5 * (y0 + y1), x1 - x0, y1 - y0, clsId, score);
                                    }
                                }
                            }
                        }
                        else if (pipe.type == "classifier" && shape.size() == 2 && shape[1] >= 1)
                        {
                            recognizedOutput = true;
                            // Classifier logits/probs [1, C]
                            int bestCls = 0;
                            double bestScore = -1e9;
                            for (int c = 0; c < static_cast<int>(shape[1]); ++c)
                            {
                                if (data[c] > bestScore) { bestScore = data[c]; bestCls = c; }
                            }
                            if (bestScore >= pipe.confidenceThreshold)
                            {
                                ObjectDetectionPixel det;
                                det.classId = bestCls;
                                det.className = (bestCls >= 0 && static_cast<size_t>(bestCls) < impl_->labels.size())
                                    ? impl_->labels[static_cast<size_t>(bestCls)]
                                    : ("class_" + std::to_string(bestCls));
                                det.confidence = bestScore;
                                det.taPct = 100.0;
                                det.cornersPx = {
                                    glm::dvec2(0, 0), glm::dvec2(width, 0),
                                    glm::dvec2(width, height), glm::dvec2(0, height)
                                };
                                if (matchesClassFilter(det.className)) rawDets.push_back(std::move(det));
                            }
                        }
                        else if (shape.size() == 3 && shape[1] >= 5 && shape[2] > shape[1])
                        {
                            recognizedOutput = true;
                            // YOLOv8/v11 transposed [1, 4+C, N]
                            const int dims = static_cast<int>(shape[1]);
                            const int numCand = static_cast<int>(shape[2]);
                            const int numClasses = dims - 4;
                            for (int i = 0; i < numCand; ++i)
                            {
                                double bestConf = -1.0;
                                int bestCls = 0;
                                for (int c = 0; c < numClasses; ++c)
                                {
                                    const double sc = data[static_cast<size_t>(4 + c) * numCand + i];
                                    if (sc > bestConf) { bestConf = sc; bestCls = c; }
                                }
                                if (bestConf >= pipe.confidenceThreshold)
                                {
                                    double cx = data[0 * numCand + i];
                                    double cy = data[1 * numCand + i];
                                    double bw = data[2 * numCand + i];
                                    double bh = data[3 * numCand + i];
                                    if (bw <= 2.0 && bh <= 2.0 && dstW > 8)
                                    {
                                        cx *= dstW; cy *= dstH; bw *= dstW; bh *= dstH;
                                    }
                                    pushBox(cx, cy, bw, bh, bestCls, bestConf);
                                }
                            }
                        }
                        else if (shape.size() == 3 && shape[2] == 6 && shape[1] <= 512)
                        {
                            recognizedOutput = true;
                            // Post-NMS [1, N<=512, 6]: x0, y0, x1, y1, score, classId
                            const int numCand = static_cast<int>(shape[1]);
                            for (int i = 0; i < numCand; ++i)
                            {
                                const float* row = data + static_cast<size_t>(i) * 6u;
                                const double score = row[4];
                                const int clsId = static_cast<int>(std::lround(row[5]));
                                const double cx = 0.5 * (row[0] + row[2]);
                                const double cy = 0.5 * (row[1] + row[3]);
                                const double bw = row[2] - row[0];
                                const double bh = row[3] - row[1];
                                pushBox(cx, cy, bw, bh, clsId, score);
                            }
                        }
                        else if (shape.size() == 3 && shape[2] == 5)
                        {
                            recognizedOutput = true;
                            // Single-class 5-column [1, N, 5]: cx, cy, bw, bh, conf
                            const int numCand = static_cast<int>(shape[1]);
                            for (int i = 0; i < numCand; ++i)
                            {
                                const float* row = data + static_cast<size_t>(i) * 5u;
                                const double conf = row[4];
                                if (conf >= pipe.confidenceThreshold)
                                {
                                    pushBox(row[0], row[1], row[2], row[3], 0, conf);
                                }
                            }
                        }
                        else if (shape.size() == 3 && shape[2] >= 6)
                        {
                            recognizedOutput = true;
                            // YOLOv5/v7 [1, N, 5+C] (includes 1-class YOLOv5 [1, N>512, 6])
                            const int numCand = static_cast<int>(shape[1]);
                            const int stride = static_cast<int>(shape[2]);
                            const int numClasses = stride - 5;
                            for (int i = 0; i < numCand; ++i)
                            {
                                const float* row = data + static_cast<size_t>(i) * stride;
                                const double obj = row[4];
                                if (obj < pipe.confidenceThreshold) continue;
                                double bestConf = -1.0;
                                int bestCls = 0;
                                for (int c = 0; c < numClasses; ++c)
                                {
                                    const double sc = obj * row[5 + c];
                                    if (sc > bestConf) { bestConf = sc; bestCls = c; }
                                }
                                if (bestConf >= pipe.confidenceThreshold)
                                {
                                    pushBox(row[0], row[1], row[2], row[3], bestCls, bestConf);
                                }
                            }
                        }
                        (void)elemCount;

                        if (!recognizedOutput)
                        {
                            impl_->LatchFailure(pipe.modelPath, "Unrecognized ONNX output tensor shape (using HSV fallback)");
                            out.statusMessage = impl_->failedModelError;
                        }
                        else
                        {
                            // Non-maximum suppression
                            std::sort(rawDets.begin(), rawDets.end(), [](const ObjectDetectionPixel& a, const ObjectDetectionPixel& b)
                            {
                                return a.confidence > b.confidence;
                            });
                            std::vector<bool> suppressed(rawDets.size(), false);
                            for (size_t i = 0; i < rawDets.size(); ++i)
                            {
                                if (suppressed[i]) continue;
                                out.detections.push_back(rawDets[i]);
                                for (size_t j = i + 1; j < rawDets.size(); ++j)
                                {
                                    if (!suppressed[j] && ComputeIoU(rawDets[i].cornersPx, rawDets[j].cornersPx) > pipe.nmsIouThreshold)
                                    {
                                        suppressed[j] = true;
                                    }
                                }
                            }

                            out.usedOnnx = true;
                            out.valid = !out.detections.empty();
                            out.statusMessage = "ONNX Runtime active";
                            const auto tEnd = std::chrono::steady_clock::now();
                            out.computeMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
                            return out;
                        }
                    }
                }
                catch (const std::exception& e)
                {
                    impl_->LatchFailure(pipe.modelPath, std::string("ONNX inference error (fallback): ") + e.what());
                    out.statusMessage = impl_->failedModelError;
                }
            }
            else
            {
                out.statusMessage = loadErr;
            }
        }
#endif

        // Built-in pure-pixel HSV + circularity/solidity contour detector fallback
        const ColorContourOutput cco = ColorContourSolver::Solve(
            rgbaTopToBottom, width, height, intrinsics, pipe, cropRect, generateDebugMask);
        out.debugMaskRgba = cco.debugMaskRgba;
        out.maskWidth = cco.maskWidth;
        out.maskHeight = cco.maskHeight;

        const std::string fallbackClass = pipe.targetClasses.empty() ? "fuel" : pipe.targetClasses[0];
        for (const auto& blob : cco.blobs)
        {
            // Circularity + fullness score acts as pixel confidence for spherical/compact game pieces
            const double conf = std::clamp(0.45 * blob.circularity + 0.55 * blob.fullness, 0.0, 1.0);
            if (conf < std::min(pipe.confidenceThreshold, 0.35)) continue;

            ObjectDetectionPixel det;
            det.classId = 0;
            det.className = fallbackClass;
            det.confidence = conf;
            det.txDeg = blob.txDeg;
            det.tyDeg = blob.tyDeg;
            det.txncDeg = blob.txncDeg;
            det.tyncDeg = blob.tyncDeg;
            det.taPct = blob.taPct;
            det.cornersPx = blob.cornersPx;
            out.detections.push_back(std::move(det));
        }
        out.valid = !out.detections.empty();
        if (out.statusMessage.empty())
        {
            out.statusMessage = "Pixel HSV + circularity fallback";
        }
        const auto tEnd = std::chrono::steady_clock::now();
        out.computeMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
        return out;
    }
}
