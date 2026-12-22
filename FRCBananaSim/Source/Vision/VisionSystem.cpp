/**
 * @file VisionSystem.cpp
 * @brief Block 11 VisionSystem: 100% pixel-only vision pipelines, Pipeline FPS Cap + calibrated.json,
 *        LatencyRingBuffer, SystemCore CM5 CPU throttling, and gated headless analytical fallback.
 */

#include "Vision/VisionSystem.h"
#include "Field/FieldSchema.h"
#include "Robot/Schema/RobotSchemaLoader.h"
#include "Robot/Sensors/NoiseStream.h"
#include "Vision/AprilTagPnPSolver.h"
#include "Vision/ColorContourSolver.h"
#include "Vision/LatencyRingBuffer.h"
#include "Vision/OnnxObjectDetector.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace FRCBananaSim::Vision
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        double DegToRad(double deg) { return deg * (kPi / 180.0); }
        double RadToDeg(double rad) { return rad * (180.0 / kPi); }

        double WrapDeg180(double deg)
        {
            while (deg > 180.0) deg -= 360.0;
            while (deg < -180.0) deg += 360.0;
            return deg;
        }

        void SyncRenderConfig(CameraRuntimeState& st)
        {
            st.renderConfig = Renderer::SimCameraConfigFromSidecar(st.config);
            if (st.visual.has)
            {
                auto& o = st.renderConfig.optics;
                const auto& v = st.visual;
                o.tierOverride = v.tierOverride;
                o.autoNormalizeExposure = v.autoNormalizeExposure;
                o.referenceExposureMs = static_cast<float>(v.referenceExposureMs);
                o.exposureCompensationEv = static_cast<float>(v.exposureCompensationEv);
                o.shotNoiseStrength = static_cast<float>(v.shotNoiseStrength);
                o.monochromeNoise = v.monochromeNoise;
                o.bloomEnabled = v.bloomEnabled;
                o.bloomThreshold = static_cast<float>(v.bloomThreshold);
                o.toneMapMode = static_cast<Renderer::ToneMapMode>(std::clamp(v.toneMapMode, 0, 4));
                o.gamma = static_cast<float>(v.gamma);
                o.enableDistortion = v.enableDistortion;
                o.enableMotionBlur = v.enableMotionBlur;
                o.motionBlurSamples = v.motionBlurSamples;
            }
            if (st.hasCalibratedIntrinsics)
            {
                st.renderConfig.intrinsics = st.calibratedIntrinsics;
            }
            if (st.hasCalibratedExposure)
            {
                st.renderConfig.optics.exposureTimeMs =
                    static_cast<float>(std::max(0.01, st.calibratedExposureTimeMs));
                st.renderConfig.optics.referenceExposureMs = st.renderConfig.optics.exposureTimeMs;
            }
            if (st.hasCalibratedGain)
            {
                st.renderConfig.optics.gainDb =
                    static_cast<float>(20.0 * std::log10(std::max(0.01, st.calibratedGain)));
            }
            if (st.hasCameraPoseOverride)
            {
                st.renderConfig.mountOffsetNwuM = {
                    st.cameraPoseRobotSpaceOverride[0],
                    -st.cameraPoseRobotSpaceOverride[1],
                    st.cameraPoseRobotSpaceOverride[2]
                };
                st.renderConfig.useMountRotationQuat = true;
                st.renderConfig.mountRotationNwuQuat = glm::normalize(glm::dquat(glm::dvec3(
                    DegToRad(st.cameraPoseRobotSpaceOverride[3]),
                    DegToRad(st.cameraPoseRobotSpaceOverride[4]),
                    DegToRad(st.cameraPoseRobotSpaceOverride[5]))));
            }
        }

        void ClearResultFields(LimelightVisionResult& out, int activePipeIdx, const std::string& pipeType)
        {
            out.valid = false;
            out.tv = 0.0;
            out.tx = 0.0;
            out.ty = 0.0;
            out.txnc = 0.0;
            out.tync = 0.0;
            out.ta = 0.0;
            out.tid = -1.0;
            out.tclass.clear();
            out.activePipeline = activePipeIdx;
            out.activePipelineType = pipeType;
            out.t2d.assign(17, 0.0);
            out.tcornxy.clear();
            out.rawfiducials.clear();
            out.rawdetections.clear();
            out.botpose.assign(11, 0.0);
            out.botpose_wpiblue.assign(11, 0.0);
            out.botpose_wpired.assign(11, 0.0);
            out.botpose_orb.assign(11, 0.0);
            out.botpose_orb_wpiblue.assign(11, 0.0);
            out.botpose_orb_wpired.assign(11, 0.0);
            out.stddevs.assign(12, 999.0);
            out.camerapose_targetspace.assign(6, 0.0);
            out.targetpose_cameraspace.assign(6, 0.0);
            out.targetpose_robotspace.assign(6, 0.0);
            out.botpose_targetspace.assign(6, 0.0);
            out.overlays.clear();
            out.hasGtError = false;
            out.gtMt1ErrorPosM = 0.0;
            out.gtMt1ErrorYawDeg = 0.0;
            out.gtMt2ErrorPosM = 0.0;
            out.gtMt2ErrorYawDeg = 0.0;
        }

        std::string BuildResultsJsonInternal(const LimelightVisionResult& r)
        {
            nlohmann::json root;
            nlohmann::json res;
            res["pID"] = r.activePipeline;
            res["pTYPE"] = r.activePipelineType;
            res["tl"] = r.tl;
            res["cl"] = r.cl;
            res["v"] = r.valid ? 1 : 0;
            res["tx"] = r.tx;
            res["ty"] = r.ty;
            res["txnc"] = r.txnc;
            res["tync"] = r.tync;
            res["ta"] = r.ta;
            res["tid"] = static_cast<int>(std::lround(r.tid));
            res["tclass"] = r.tclass;
            res["botpose"] = r.botpose;
            res["botpose_wpiblue"] = r.botpose_wpiblue;
            res["botpose_wpired"] = r.botpose_wpired;
            res["botpose_orb"] = r.botpose_orb;
            res["botpose_orb_wpiblue"] = r.botpose_orb_wpiblue;
            res["botpose_orb_wpired"] = r.botpose_orb_wpired;
            res["t2d"] = r.t2d;
            res["stddevs"] = r.stddevs;

            nlohmann::json fids = nlohmann::json::array();
            for (size_t i = 0; i + 6 < r.rawfiducials.size(); i += 7)
            {
                nlohmann::json f;
                f["fID"] = static_cast<int>(std::lround(r.rawfiducials[i]));
                f["txnc"] = r.rawfiducials[i + 1];
                f["tync"] = r.rawfiducials[i + 2];
                f["ta"] = r.rawfiducials[i + 3];
                f["distToCam"] = r.rawfiducials[i + 4];
                f["distToRobot"] = r.rawfiducials[i + 5];
                f["ambiguity"] = r.rawfiducials[i + 6];
                fids.push_back(f);
            }
            res["Fiducial"] = fids;

            nlohmann::json dets = nlohmann::json::array();
            nlohmann::json retro = nlohmann::json::array();
            for (const auto& ov : r.overlays)
            {
                if (ov.kind == "detector" || ov.kind == "classifier")
                {
                    nlohmann::json d;
                    d["class"] = ov.label;
                    d["classID"] = ov.id;
                    d["conf"] = ov.confidence;
                    d["tx"] = ov.tx;
                    d["ty"] = ov.ty;
                    d["ta"] = ov.ta;
                    dets.push_back(d);
                }
                else if (ov.kind == "color")
                {
                    nlohmann::json c;
                    c["tx"] = ov.tx;
                    c["ty"] = ov.ty;
                    c["ta"] = ov.ta;
                    retro.push_back(c);
                }
            }
            res["Detector"] = dets;
            res["Retro"] = retro;
            root["Results"] = res;
            return root.dump();
        }
    } // namespace

    VisionSystem::VisionSystem() = default;
    VisionSystem::~VisionSystem()
    {
        StopAsyncWorker();
    }

    void VisionSystem::RefreshCameraFpsCap(CameraRuntimeState& st) const
    {
        st.sensorFps = std::max(1.0, st.config.targetFps);
        const auto* pipe = ResolveActivePipeline(st);
        const auto* sidecarPipe = [&]() -> const Robot::Schema::VisionPipelineConfig*
        {
            for (const auto& p : st.sidecarDefault.pipelines)
            {
                if (p.index == st.sidecarDefault.activePipeline) return &p;
            }
            return st.sidecarDefault.pipelines.empty() ? nullptr : &st.sidecarDefault.pipelines[0];
        }();

        const bool runtimeMatchesCalibratedBaseline = st.hasCalibratedFpsCap
            && st.config.activePipeline == st.sidecarDefault.activePipeline
            // (intrinsics dims excluded: calibrated lens overlay may legitimately
            //  change them without invalidating the measured FPS cap)
            && ((pipe == nullptr && sidecarPipe == nullptr)
                || (pipe && sidecarPipe && pipe->type == sidecarPipe->type
                    && std::abs(pipe->decimate - sidecarPipe->decimate) < 1e-4));

        if (runtimeMatchesCalibratedBaseline)
        {
            st.pipelineFpsCap = std::min(st.sensorFps, std::max(4.0, st.calibratedFpsCapHz));
        }
        else
        {
            st.pipelineFpsCap = Robot::Schema::EstimatePipelineFpsCap(st.config, pipe);
        }

        // Inactive cameras skip UpdateCpuBudget's effectiveFps recompute, so
        // keep it synced here or a calibrated cap never shows until turned on.
        if (!st.config.enabled || !st.runtimeActive)
            st.effectiveFps = std::min(std::max(1.0, st.config.targetFps),
                                       std::max(1.0, st.pipelineFpsCap));
    }


    void VisionSystem::ApplyCameraCalibrationOverlay(
        CameraRuntimeState& st,
        const Calibration::CalibrationOverlay& overlay,
        const Calibration::CalibrationSourceHashes& sourceHashes,
        bool allowStale) const
    {
        const std::string sub = "cameras." + st.config.name;
        auto get = [&](const char* field, double& out) {
            return overlay.TryGetValidSI(sub, sub + field, sourceHashes, out, allowStale);
        };
        double v = 0.0;
        st.hasCalibratedFpsCap = get(".pipelineFpsCap", v);
        st.calibratedFpsCapHz = st.hasCalibratedFpsCap ? v : 0.0;

        // Lens intrinsics: require fx/fy; the rest fall back to current render values.
        double fx = 0.0, fy = 0.0;
        if (get(".intrinsics.fx", fx) && get(".intrinsics.fy", fy) && fx > 0.0 && fy > 0.0)
        {
            Renderer::CameraIntrinsics intr = st.renderConfig.intrinsics;
            intr.fx = fx;
            intr.fy = fy;
            if (get(".intrinsics.widthPx", v) && v >= 16.0) intr.width = static_cast<int>(std::llround(v));
            if (get(".intrinsics.heightPx", v) && v >= 16.0) intr.height = static_cast<int>(std::llround(v));
            if (get(".intrinsics.cx", v)) intr.cx = v;
            if (get(".intrinsics.cy", v)) intr.cy = v;
            if (get(".intrinsics.k1", v)) intr.k1 = v;
            if (get(".intrinsics.k2", v)) intr.k2 = v;
            if (get(".intrinsics.k3", v)) intr.k3 = v;
            if (get(".intrinsics.p1", v)) intr.p1 = v;
            if (get(".intrinsics.p2", v)) intr.p2 = v;
            st.calibratedIntrinsics = intr;
            st.hasCalibratedIntrinsics = true;
            // Keep config intrinsics in sync for solver/FOV consumers; sidecar untouched.
            st.config.intrinsics.widthPx = static_cast<uint32_t>(intr.width);
            st.config.intrinsics.heightPx = static_cast<uint32_t>(intr.height);
            st.config.intrinsics.fx = intr.fx;
            st.config.intrinsics.fy = intr.fy;
            st.config.intrinsics.cx = intr.cx;
            st.config.intrinsics.cy = intr.cy;
            st.config.intrinsics.horizontalFovDeg = intr.HorizontalFovDeg();
            st.config.intrinsics.verticalFovDeg = intr.VerticalFovDeg();
            st.config.intrinsics.k1 = intr.k1;
            st.config.intrinsics.k2 = intr.k2;
            st.config.intrinsics.k3 = intr.k3;
            st.config.intrinsics.p1 = intr.p1;
            st.config.intrinsics.p2 = intr.p2;
        }
        else
        {
            st.hasCalibratedIntrinsics = false;
        }

        st.hasCalibratedCaptureLatency = get(".captureLatencyMs", v);
        st.calibratedCaptureLatencyMs = st.hasCalibratedCaptureLatency ? std::max(0.0, v * 1000.0) : 0.0; // overlay SI seconds -> ms
        st.hasCalibratedPipelineLatency = get(".pipelineLatencyMs", v);
        st.calibratedPipelineLatencyMs = st.hasCalibratedPipelineLatency ? std::max(0.0, v * 1000.0) : 0.0;
        st.hasCalibratedExposure = get(".exposureTimeMs", v);
        st.calibratedExposureTimeMs = st.hasCalibratedExposure ? std::max(0.01, v * 1000.0) : 0.0;
        if (st.hasCalibratedExposure) st.config.optics.exposureTimeMs = st.calibratedExposureTimeMs;
        st.hasCalibratedGain = get(".gain", v);
        st.calibratedGain = st.hasCalibratedGain ? std::clamp(v, 0.05, 32.0) : 1.0;
        if (st.hasCalibratedGain) st.config.optics.gain = st.calibratedGain;

        SyncRenderConfig(st);
    }

    void VisionSystem::ConfigureFromSidecar(
        const std::vector<Robot::Schema::RobotCameraConfig>& sidecarCameras,
        const LimelightProfileStore& profileStore,
        const std::string& robotKey,
        const Calibration::CalibrationOverlay* calibrationOverlay,
        const Calibration::CalibrationSourceHashes* sourceHashes)
    {
        WaitForAsyncIdle();
        std::lock_guard<std::mutex> lock(mutex_);
        {
            std::lock_guard<std::mutex> aLock(asyncMutex_);
            pendingAsyncJobs_.clear();
            asyncCursor_ = 0;
        }
        robotKey_ = robotKey.empty() ? "default" : robotKey;
        cameras_.clear();
        solverContexts_.clear();
        jpegBuffers_.clear();
        mjpegSubscriberCounts_.clear();
        virtualFallbackActive_ = false;

        for (size_t idx = 0; idx < sidecarCameras.size(); ++idx)
        {
            const auto& sc = sidecarCameras[idx];
            CameraRuntimeState st;
            st.sidecarDefault = sc;
            st.config = sc;
            if (st.config.pipelines.empty() && st.config.cameraKind != "driver_usb")
            {
                Robot::Schema::VisionPipelineConfig p0;
                p0.index = 0;
                p0.name = "AprilTag";
                p0.type = "apriltag";
                st.config.pipelines.push_back(p0);
            }
            profileStore.ApplyToCamera(robotKey_, st.config);
            if (const auto* ov = profileStore.FindOverride(robotKey_, st.config.name))
            {
                st.visual = ov->visual;
            }
            SyncRenderConfig(st);

            if (calibrationOverlay && sourceHashes)
            {
                ApplyCameraCalibrationOverlay(st, *calibrationOverlay, *sourceHashes, false);
            }

            RefreshCameraFpsCap(st);
            st.effectiveFps = st.pipelineFpsCap;
            st.runtimeActive = false; // Limelights start inactive; turn on individually in Studio/web UI
            st.dueThisStep = false;
            {
                const auto* pipe = ResolveActivePipeline(st);
                ClearResultFields(st.result, pipe ? pipe->index : st.config.activePipeline, pipe ? pipe->type : "apriltag");
                st.result.cl = 0.0;
                st.result.tl = 0.0;
                st.result.jsonDump = BuildResultsJsonInternal(st.result);
            }
            if (sidecarCameras.size() > 1)
            {
                // Stagger initial camera accumulators so multi-camera starts don't hitch all on frame 0
                const double periodS = 1.0 / std::max(1.0, st.effectiveFps);
                const size_t nCams = sidecarCameras.size();
                st.accumulatorS = (static_cast<double>(nCams - idx) / static_cast<double>(nCams)) * periodS;
                st.dueThisStep = false;
            }

            CameraSolverContext ctx;
            ctx.aprilTagSolver = std::make_unique<AprilTagPnPSolver>();
            ctx.onnxDetector = std::make_unique<OnnxObjectDetector>();
            ctx.latencyRing = std::make_unique<LatencyRingBuffer>();
            ctx.latencyRing->Reset(0xB11CA3u + static_cast<uint32_t>(idx * 97u));
            ctx.solveMutex = std::make_unique<std::mutex>();

            cameras_.push_back(std::move(st));
            solverContexts_.push_back(std::move(ctx));
            jpegBuffers_.emplace_back();
            mjpegSubscriberCounts_.push_back(0);
        }
        {
            std::lock_guard<std::mutex> aLock(asyncMutex_);
            pendingAsyncJobs_.resize(cameras_.size());
        }
    }

    void VisionSystem::ApplyCalibrationOverlay(
        const Calibration::CalibrationOverlay& calibrationOverlay,
        const Calibration::CalibrationSourceHashes& sourceHashes,
        bool allowStale)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& st : cameras_)
        {
            ApplyCameraCalibrationOverlay(st, calibrationOverlay, sourceHashes, allowStale);
            RefreshCameraFpsCap(st);
        }
    }

    void VisionSystem::EnableVirtualFallbackCamera(bool enable)
    {
        if (!enable) WaitForAsyncIdle();
        std::lock_guard<std::mutex> lock(mutex_);
        if (enable && cameras_.empty())
        {
            Robot::Schema::RobotCameraConfig cam;
            cam.name = "limelight";
            cam.cameraKind = "limelight_hw";
            cam.ntTableName = "limelight";
            cam.mountOffsetM = { 0.25, 0.0, 0.35 };
            cam.mountRotationQuat = glm::normalize(glm::dquat(glm::dvec3(0.0, DegToRad(-15.0), 0.0)));
            Robot::Schema::ApplyCameraHardwarePreset(cam, "limelight_3g");
            Robot::Schema::VisionPipelineConfig p0;
            p0.index = 0;
            p0.name = "AprilTag";
            p0.type = "apriltag";
            cam.pipelines.push_back(p0);

            CameraRuntimeState st;
            st.sidecarDefault = cam;
            st.config = cam;
            SyncRenderConfig(st);
            RefreshCameraFpsCap(st);
            st.effectiveFps = st.pipelineFpsCap;
            st.runtimeActive = false;
            st.dueThisStep = false;
            ClearResultFields(st.result, 0, "apriltag");
            st.result.cl = 0.0;
            st.result.tl = 0.0;
            st.result.jsonDump = BuildResultsJsonInternal(st.result);

            CameraSolverContext ctx;
            ctx.aprilTagSolver = std::make_unique<AprilTagPnPSolver>();
            ctx.onnxDetector = std::make_unique<OnnxObjectDetector>();
            ctx.latencyRing = std::make_unique<LatencyRingBuffer>();
            ctx.latencyRing->Reset(0xB11CA3u);
            ctx.solveMutex = std::make_unique<std::mutex>();

            cameras_.push_back(std::move(st));
            solverContexts_.push_back(std::move(ctx));
            jpegBuffers_.emplace_back();
            mjpegSubscriberCounts_.push_back(0);
            {
                std::lock_guard<std::mutex> aLock(asyncMutex_);
                pendingAsyncJobs_.resize(cameras_.size());
            }
            virtualFallbackActive_ = true;
        }
        else if (!enable && virtualFallbackActive_)
        {
            cameras_.clear();
            solverContexts_.clear();
            jpegBuffers_.clear();
            mjpegSubscriberCounts_.clear();
            {
                std::lock_guard<std::mutex> aLock(asyncMutex_);
                pendingAsyncJobs_.clear();
            }
            virtualFallbackActive_ = false;
        }
    }

    void VisionSystem::ClearCameraResultLocked(size_t camIndex)
    {
        auto& st = cameras_[camIndex];
        const auto* pipe = ResolveActivePipeline(st);
        const uint64_t hb = st.result.hb;
        ClearResultFields(st.result, pipe ? pipe->index : st.config.activePipeline, pipe ? pipe->type : "apriltag");
        st.result.hb = hb;
        st.result.cl = 0.0;
        st.result.tl = 0.0;
        st.result.actualPublishFps = 0.0;
        st.result.jsonDump = BuildResultsJsonInternal(st.result);
        if (camIndex < solverContexts_.size() && solverContexts_[camIndex].latencyRing)
        {
            solverContexts_[camIndex].latencyRing->Reset(0xB11CA3u + static_cast<uint32_t>(camIndex * 97u));
            solverContexts_[camIndex].debugMaskRgba.clear();
            solverContexts_[camIndex].debugMaskWidth = 0;
            solverContexts_[camIndex].debugMaskHeight = 0;
        }
        if (camIndex < jpegBuffers_.size()) jpegBuffers_[camIndex].clear();
    }

    bool VisionSystem::SetCameraActiveLocked(size_t camIndex, bool active)
    {
        if (camIndex >= cameras_.size()) return false;
        auto& st = cameras_[camIndex];
        if (st.runtimeActive == active) return true;
        st.runtimeActive = active;
        st.dueThisStep = false;
        // Both transitions start from a cleared result: turning off publishes one
        // tv=0/zeroed-botpose state (no stale pose); turning on never resurrects
        // pre-off detections still sitting in the latency ring / MJPEG buffer.
        ClearCameraResultLocked(camIndex);
        if (active)
        {
            // Due on the next UpdateCpuBudget so capture starts immediately,
            // then the pipeline FPS cap paces it from there.
            const double periodS = 1.0 / std::max(1.0, st.effectiveFps);
            st.accumulatorS = periodS;
        }
        return true;
    }

    bool VisionSystem::SetCameraActive(size_t camIndex, bool active)
    {
        bool ok = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ok = SetCameraActiveLocked(camIndex, active);
        }
        if (ok && !active)
        {
            std::lock_guard<std::mutex> aLock(asyncMutex_);
            if (camIndex < pendingAsyncJobs_.size())
            {
                pendingAsyncJobs_[camIndex].hasPending = false;
            }
        }
        return ok;
    }

    bool VisionSystem::IsCameraActive(size_t camIndex) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return camIndex < cameras_.size() && cameras_[camIndex].runtimeActive;
    }

    const Robot::Schema::VisionPipelineConfig* VisionSystem::ResolveActivePipeline(const CameraRuntimeState& cam) const
    {
        for (const auto& p : cam.config.pipelines)
        {
            if (p.index == cam.config.activePipeline) return &p;
        }
        return cam.config.pipelines.empty() ? nullptr : &cam.config.pipelines[0];
    }

    void VisionSystem::UpdateCpuBudget(double simDtS)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        int sysCount = 0;
        double loadPct = 0.0;

        for (auto& cam : cameras_)
        {
            RefreshCameraFpsCap(cam);
            if (!cam.config.enabled || !cam.runtimeActive || cam.config.cameraKind != "systemcore_usb") continue;
            ++sysCount;

            const auto* pipe = ResolveActivePipeline(cam);
            const std::string pType = pipe ? pipe->type : "apriltag";
            double baseCost = 28.0;
            if (pType == "detector") baseCost = 34.0;
            else if (pType == "classifier") baseCost = 26.0;
            else if (pType == "color") baseCost = 14.0;

            const double pxRatio = static_cast<double>(cam.config.intrinsics.widthPx * cam.config.intrinsics.heightPx) / (1280.0 * 800.0);
            const double dec = (pipe && pipe->decimate > 1.0) ? pipe->decimate : 1.0;
            const double downscaleFactor = 1.0 / (dec * dec);
            const double fpsRatio = std::clamp(cam.pipelineFpsCap / 36.0, 0.35, 2.0);
            loadPct += baseCost * std::clamp(pxRatio * downscaleFactor, 0.35, 2.0) * fpsRatio;
        }

        cpuStats_.activeSystemCoreCameras = sysCount;
        cpuStats_.totalCpuLoadPct = std::clamp(loadPct, 0.0, 100.0);
        if (loadPct > 45.0)
        {
            const double overload = loadPct - 45.0;
            cpuStats_.latencyPenaltyMs = 0.45 * overload + 0.012 * overload * overload;
            cpuStats_.fpsScale = std::clamp(100.0 / (loadPct + 35.0), 0.18, 1.0);
        }
        else
        {
            cpuStats_.latencyPenaltyMs = (sysCount > 0) ? 2.5 * sysCount : 0.0;
            cpuStats_.fpsScale = 1.0;
        }

        for (auto& cam : cameras_)
        {
            if (!cam.config.enabled || !cam.runtimeActive)
            {
                cam.dueThisStep = false;
                // Keep the camera clock advancing so orientation freshness stays
                // on the same origin when the camera is turned back on.
                cam.currentSimTimeS += std::max(0.0, simDtS);
                continue;
            }
            const double cappedBase = std::min(std::max(1.0, cam.config.targetFps), std::max(1.0, cam.pipelineFpsCap));
            cam.effectiveFps = (cam.config.cameraKind == "systemcore_usb")
                ? std::max(4.0, cappedBase * cpuStats_.fpsScale)
                : cappedBase;

            cam.currentSimTimeS += std::max(0.0, simDtS);
            if (cam.hasRobotOrientation && cam.robotOrientationSetSimTimeS >= -1e8
                && (cam.currentSimTimeS - cam.robotOrientationSetSimTimeS) > 1.0)
            {
                cam.hasRobotOrientation = false;
            }

            if (simDtS <= 1e-7)
            {
                cam.dueThisStep = false;
                continue;
            }

            const double periodS = 1.0 / cam.effectiveFps;
            cam.accumulatorS += simDtS;
            const bool forceFirstSingle = (cameras_.size() == 1 && cam.frameCounter == 0);
            if (cam.accumulatorS >= periodS || forceFirstSingle)
            {
                cam.accumulatorS = (cam.accumulatorS >= periodS) ? std::fmod(cam.accumulatorS, periodS) : 0.0;
                cam.dueThisStep = true;
            }
            else
            {
                cam.dueThisStep = false;
            }
        }
    }

    size_t VisionSystem::GetCameraCount() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return cameras_.size();
    }

    std::vector<CameraRuntimeState> VisionSystem::SnapshotCameras() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return cameras_;
    }

    void VisionSystem::NeedCameraReadbackPlanes(size_t camIndex, bool hasMjpeg, bool& outNeedRgba, bool& outNeedGray) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        outNeedRgba = false;
        outNeedGray = false;
        if (camIndex >= cameras_.size()) return;
        const auto& st = cameras_[camIndex];
        if (!st.config.enabled || !st.runtimeActive) return;
        if (st.config.cameraKind == "driver_usb")
        {
            outNeedRgba = hasMjpeg;
            return;
        }
        const auto* pipe = ResolveActivePipeline(st);
        const std::string pipeType = pipe ? pipe->type : "apriltag";
        if (pipeType == "apriltag")
        {
            outNeedGray = true;
            outNeedRgba = hasMjpeg;
        }
        else
        {
            outNeedRgba = true;
            outNeedGray = false;
        }
    }

    CameraRuntimeState* VisionSystem::FindCameraByName(const std::string& name)
    {
        for (auto& cam : cameras_)
        {
            if (cam.config.name == name) return &cam;
        }
        return nullptr;
    }

    CameraRuntimeState* VisionSystem::FindCameraByTable(const std::string& ntTable)
    {
        for (auto& cam : cameras_)
        {
            if (cam.config.ntTableName == ntTable) return &cam;
        }
        return nullptr;
    }

    std::string VisionSystem::GetPreferredAprilTagFamily() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& cam : cameras_)
        {
            if (!cam.config.enabled || cam.config.cameraKind == "driver_usb") continue;
            const auto* pipe = ResolveActivePipeline(cam);
            if (pipe && pipe->type == "apriltag" && !pipe->tagFamily.empty())
            {
                return pipe->tagFamily;
            }
        }
        return "tag36h11";
    }

    void VisionSystem::UpdateCameraPoseAndMotion(
        size_t camIndex,
        const glm::vec3& parentPosEngine,
        const glm::quat& parentRotEngine,
        const glm::vec3& parentLinVelEngine,
        const glm::vec3& parentAngVelEngine,
        const glm::dvec3& chassisPosWpiNwu,
        double chassisRollDeg,
        double chassisPitchDeg,
        double chassisYawDeg,
        double fieldLengthM,
        double fieldWidthM)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size()) return;
        auto& st = cameras_[camIndex];
        SyncRenderConfig(st);

        st.worldPose = Renderer::ComputeCameraWorldPoseAndMotion(
            st.renderConfig,
            parentPosEngine,
            parentRotEngine,
            parentLinVelEngine,
            parentAngVelEngine);

        st.hasLastGtPose = true;
        st.lastGtRobotPosBlueM = chassisPosWpiNwu;
        st.lastGtRobotYawDeg = WrapDeg180(chassisYawDeg);

        st.result.camerapose_robotspace = {
            st.renderConfig.mountOffsetNwuM.x,
            -st.renderConfig.mountOffsetNwuM.y,
            st.renderConfig.mountOffsetNwuM.z,
            st.renderConfig.rollDeg,
            st.renderConfig.pitchDeg,
            st.renderConfig.yawDeg
        };
        (void)chassisRollDeg;
        (void)chassisPitchDeg;
        (void)fieldLengthM;
        (void)fieldWidthM;
    }

    void VisionSystem::ProcessCameraPixels(
        size_t camIndex,
        const CapturedCameraFrame& frame,
        const std::vector<Field::AprilTag>& aprilTags,
        double fieldLengthM,
        double fieldWidthM,
        int detectorThreads)
    {
        thread_local std::vector<uint8_t> s_unusedRgbScratch;
        ProcessFrameImpl(
            camIndex, frame, aprilTags, fieldLengthM, fieldWidthM,
            detectorThreads, false, 80, nullptr, s_unusedRgbScratch);
    }

    void VisionSystem::SubmitAsyncCameraFrame(AsyncFrameSubmission&& job)
    {
        if (job.width <= 0 || job.height <= 0) return;
        EnsureAsyncWorkerStarted();
        {
            std::lock_guard<std::mutex> aLock(asyncMutex_);
            if (job.camIndex >= pendingAsyncJobs_.size())
            {
                pendingAsyncJobs_.resize(job.camIndex + 1);
            }
            pendingAsyncJobs_[job.camIndex].hasPending = true;
            pendingAsyncJobs_[job.camIndex].job = std::move(job);
        }
        asyncCv_.notify_one();
    }

    void VisionSystem::EnsureAsyncWorkerStarted()
    {
        std::lock_guard<std::mutex> aLock(asyncMutex_);
        if (workerStarted_) return;
        stopWorker_ = false;
        workerStarted_ = true;
        asyncWorker_ = std::thread(&VisionSystem::AsyncWorkerLoop, this);
    }

    void VisionSystem::StopAsyncWorker()
    {
        {
            std::lock_guard<std::mutex> aLock(asyncMutex_);
            if (!workerStarted_) return;
            stopWorker_ = true;
            for (auto& slot : pendingAsyncJobs_) slot.hasPending = false;
        }
        asyncCv_.notify_all();
        if (asyncWorker_.joinable()) asyncWorker_.join();
        std::lock_guard<std::mutex> aLock(asyncMutex_);
        workerStarted_ = false;
    }

    void VisionSystem::WaitForAsyncIdle()
    {
        std::unique_lock<std::mutex> aLock(asyncMutex_);
        if (!workerStarted_) return;
        asyncIdleCv_.wait(aLock, [&]()
        {
            if (workerBusy_) return false;
            for (const auto& s : pendingAsyncJobs_)
            {
                if (s.hasPending) return false;
            }
            return true;
        });
    }

    void VisionSystem::AsyncWorkerLoop()
    {
        std::vector<uint8_t> scratchRgb;
        while (true)
        {
            AsyncFrameSubmission job;
            bool gotJob = false;
            {
                std::unique_lock<std::mutex> aLock(asyncMutex_);
                asyncCv_.wait(aLock, [&]()
                {
                    if (stopWorker_) return true;
                    for (const auto& s : pendingAsyncJobs_)
                    {
                        if (s.hasPending) return true;
                    }
                    return false;
                });
                if (stopWorker_) break;

                const size_t n = pendingAsyncJobs_.size();
                for (size_t k = 0; k < n; ++k)
                {
                    const size_t idx = (asyncCursor_ + k) % n;
                    if (pendingAsyncJobs_[idx].hasPending)
                    {
                        job = std::move(pendingAsyncJobs_[idx].job);
                        pendingAsyncJobs_[idx].hasPending = false;
                        asyncCursor_ = (idx + 1) % n;
                        workerBusy_ = true;
                        gotJob = true;
                        break;
                    }
                }
            }

            if (gotJob)
            {
                CapturedCameraFrame cap;
                cap.width = job.width;
                cap.height = job.height;
                cap.captureSimTimeS = job.captureSimTimeS;
                cap.pboReadbackMs = job.pboReadbackMs;
                cap.rgbaTopToBottom = job.rgbaTopToBottom.empty() ? nullptr : job.rgbaTopToBottom.data();
                cap.grayTopToBottom = job.grayTopToBottom.empty() ? nullptr : job.grayTopToBottom.data();
                cap.rgbaSizeBytes = job.rgbaTopToBottom.size();
                cap.graySizeBytes = job.grayTopToBottom.size();
                cap.generateDebugMask = job.generateDebugMask;

                static const std::vector<Field::AprilTag> kEmptyTags;
                const std::vector<Field::AprilTag>& tags = job.aprilTags ? *job.aprilTags : kEmptyTags;
                ProcessFrameImpl(
                    job.camIndex,
                    cap,
                    tags,
                    job.fieldLengthM,
                    job.fieldWidthM,
                    job.detectorThreads,
                    job.encodeJpeg,
                    job.jpegQuality,
                    job.jpegEncoder,
                    scratchRgb);

                {
                    std::lock_guard<std::mutex> aLock(asyncMutex_);
                    workerBusy_ = false;
                }
                asyncIdleCv_.notify_all();
            }
        }
    }

    void VisionSystem::ProcessFrameImpl(
        size_t camIndex,
        const CapturedCameraFrame& frame,
        const std::vector<Field::AprilTag>& aprilTags,
        double fieldLengthM,
        double fieldWidthM,
        int detectorThreads,
        bool encodeJpeg,
        int jpegQuality,
        JpegEncodeFn jpegEncoder,
        std::vector<uint8_t>& scratchRgb)
    {
        if (frame.width <= 0 || frame.height <= 0 || (!frame.grayTopToBottom && !frame.rgbaTopToBottom))
        {
            return;
        }

        // 1. Brief lock: snapshot solver inputs & solver pointers
        Robot::Schema::RobotCameraConfig configSnap;
        Renderer::SimCameraConfig renderConfigSnap;
        Robot::Schema::VisionPipelineConfig activePipe;
        std::string pipeType = "apriltag";
        int activePipeIdx = 0;
        std::array<double, 4> crop{ -1.0, 1.0, -1.0, 1.0 };
        std::vector<int> fiducialIdFiltersSnap;
        std::vector<double> camPoseRobotSpaceSnap;
        bool freshOrientation = false;
        std::array<double, 6> robotOriSnap{};
        bool hasLastGt = false;
        glm::dvec3 lastGtPos{ 0.0 };
        double lastGtYaw = 0.0;
        double effectiveFpsSnap = 30.0;
        double pipelineFpsCapSnap = 30.0;
        bool hasCalCap = false;
        double calCapMs = 0.0;
        bool hasCalPipe = false;
        double calPipeMs = 0.0;
        double sysPenaltySnap = 0.0;
        bool wantMask = false;
        bool shouldRunVision = false;
        uint64_t nextHb = 0;

        AprilTagPnPSolver* aprilSolver = nullptr;
        OnnxObjectDetector* onnxSolver = nullptr;
        std::mutex* solveMtx = nullptr;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (camIndex >= cameras_.size() || camIndex >= solverContexts_.size()) return;
            auto& st = cameras_[camIndex];
            auto& ctx = solverContexts_[camIndex];
            if (!st.config.enabled || !st.runtimeActive) return;

            shouldRunVision = (st.config.cameraKind != "driver_usb");
            if (shouldRunVision)
            {
                const auto* pipePtr = ResolveActivePipeline(st);
                if (pipePtr) activePipe = *pipePtr;
                pipeType = activePipe.type;
                activePipeIdx = activePipe.index;
                crop = st.hasNtCrop ? st.ntCrop : activePipe.cropRect;
                fiducialIdFiltersSnap = st.fiducialIdFilters;
                camPoseRobotSpaceSnap = st.result.camerapose_robotspace;
                freshOrientation = st.hasRobotOrientation
                    && (st.robotOrientationSetSimTimeS < -1e8
                        || (st.currentSimTimeS - st.robotOrientationSetSimTimeS) <= 1.0);
                if (st.hasRobotOrientation && !freshOrientation)
                {
                    st.hasRobotOrientation = false;
                }
                robotOriSnap = st.robotOrientationSet;
                hasLastGt = st.hasLastGtPose;
                lastGtPos = st.lastGtRobotPosBlueM;
                lastGtYaw = st.lastGtRobotYawDeg;
                effectiveFpsSnap = st.effectiveFps;
                pipelineFpsCapSnap = st.pipelineFpsCap;
                hasCalCap = st.hasCalibratedCaptureLatency;
                calCapMs = st.calibratedCaptureLatencyMs;
                hasCalPipe = st.hasCalibratedPipelineLatency;
                calPipeMs = st.calibratedPipelineLatencyMs;
                sysPenaltySnap = (st.config.cameraKind == "systemcore_usb" && st.config.optics.latencyPreset != "ideal_zero")
                    ? cpuStats_.latencyPenaltyMs
                    : 0.0;
                configSnap = st.config;
                renderConfigSnap = st.renderConfig;
                wantMask = ctx.generateDebugMask || frame.generateDebugMask;
                aprilSolver = ctx.aprilTagSolver.get();
                onnxSolver = ctx.onnxDetector.get();
                solveMtx = ctx.solveMutex.get();
                ++st.frameCounter;
                nextHb = st.frameCounter;
            }
        }

        // Optional background MJPEG compression (runs without holding mutex_)
        std::vector<uint8_t> encodedJpeg;
        bool hasNewJpeg = false;
        if (encodeJpeg && jpegEncoder && frame.rgbaTopToBottom)
        {
            hasNewJpeg = jpegEncoder(
                frame.width, frame.height, frame.rgbaTopToBottom, jpegQuality, encodedJpeg, scratchRgb);
        }

        if (!shouldRunVision)
        {
            if (hasNewJpeg)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (camIndex < cameras_.size() && cameras_[camIndex].runtimeActive && camIndex < jpegBuffers_.size())
                {
                    jpegBuffers_[camIndex] = std::move(encodedJpeg);
                }
            }
            return;
        }

        // 2. Run pixel solver + JSON dump completely WITHOUT holding VisionSystem::mutex_
        LimelightVisionResult out;
        ClearResultFields(out, activePipeIdx, pipeType);
        out.camerapose_robotspace = std::move(camPoseRobotSpaceSnap);
        out.hb = nextHb;

        std::vector<uint8_t> debugMaskOut;
        int debugMaskW = 0;
        int debugMaskH = 0;
        bool updateDebugMask = false;

        {
            std::unique_lock<std::mutex> solveLock;
            if (solveMtx) solveLock = std::unique_lock<std::mutex>(*solveMtx);

            if (pipeType == "apriltag" && frame.grayTopToBottom && aprilSolver)
            {
                const AprilTagSolveOutput solve = aprilSolver->DetectAndSolve(
                    frame.grayTopToBottom,
                    frame.width,
                    frame.height,
                    renderConfigSnap,
                    activePipe,
                    crop,
                    fiducialIdFiltersSnap,
                    aprilTags,
                    fieldLengthM,
                    fieldWidthM,
                    freshOrientation,
                    robotOriSnap,
                    0.1651,
                    detectorThreads);
                if (solve.valid && !solve.detections.empty())
                {
                    const auto& best = solve.detections[0];
                    out.valid = true;
                    out.tv = 1.0;
                    out.tx = best.txDeg;
                    out.ty = best.tyDeg;
                    out.txnc = best.txncDeg;
                    out.tync = best.tyncDeg;
                    out.ta = best.taPct;
                    out.tid = static_cast<double>(best.id);

                    double avgDist = 0.0, avgArea = 0.0;
                    double minDist = std::numeric_limits<double>::max(), maxDist = 0.0;
                    for (const auto& d : solve.detections)
                    {
                        avgDist += d.distToCamM;
                        avgArea += d.taPct;
                        minDist = std::min(minDist, d.distToCamM);
                        maxDist = std::max(maxDist, d.distToCamM);

                        out.rawfiducials.push_back(static_cast<double>(d.id));
                        out.rawfiducials.push_back(d.txncDeg);
                        out.rawfiducials.push_back(d.tyncDeg);
                        out.rawfiducials.push_back(d.taPct);
                        out.rawfiducials.push_back(d.distToCamM);
                        out.rawfiducials.push_back(d.distToRobotM);
                        out.rawfiducials.push_back(d.ambiguity);

                        for (const auto& c : d.cornersDistortedPx)
                        {
                            out.tcornxy.push_back(c.x);
                            out.tcornxy.push_back(c.y);
                        }

                        VisionOverlayBox box;
                        box.label = "ID " + std::to_string(d.id);
                        box.kind = "apriltag";
                        box.id = d.id;
                        box.cornersPx = d.cornersDistortedPx;
                        box.tx = d.txDeg;
                        box.ty = d.tyDeg;
                        box.ta = d.taPct;
                        box.distM = d.distToCamM;
                        out.overlays.push_back(std::move(box));
                    }

                    const double tagCnt = static_cast<double>(solve.detections.size());
                    avgDist /= tagCnt;
                    avgArea /= tagCnt;
                    const double tagSpan = (solve.detections.size() >= 2) ? (maxDist - minDist) : 0.0;

                    auto fillPose11 = [&](std::vector<double>& vec, const glm::dvec3& posBlue, const glm::dvec3& rpyDeg)
                    {
                        vec = { posBlue.x, posBlue.y, posBlue.z, rpyDeg.x, rpyDeg.y, rpyDeg.z, 0.0, tagCnt, tagSpan, avgDist, avgArea };
                    };

                    if (solve.hasMt1)
                    {
                        fillPose11(out.botpose_wpiblue, solve.mt1RobotPosBlueM, solve.mt1RobotRpyDeg);
                        const glm::dvec3 redPos(fieldLengthM - solve.mt1RobotPosBlueM.x, fieldWidthM - solve.mt1RobotPosBlueM.y, solve.mt1RobotPosBlueM.z);
                        fillPose11(out.botpose_wpired, redPos, { solve.mt1RobotRpyDeg.x, solve.mt1RobotRpyDeg.y, WrapDeg180(solve.mt1RobotRpyDeg.z + 180.0) });
                        const glm::dvec3 ctrPos(solve.mt1RobotPosBlueM.x - fieldLengthM * 0.5, solve.mt1RobotPosBlueM.y - fieldWidthM * 0.5, solve.mt1RobotPosBlueM.z);
                        fillPose11(out.botpose, ctrPos, solve.mt1RobotRpyDeg);
                    }
                    if (solve.hasMt2)
                    {
                        fillPose11(out.botpose_orb_wpiblue, solve.mt2RobotPosBlueM, solve.mt2RobotRpyDeg);
                        const glm::dvec3 redPos(fieldLengthM - solve.mt2RobotPosBlueM.x, fieldWidthM - solve.mt2RobotPosBlueM.y, solve.mt2RobotPosBlueM.z);
                        fillPose11(out.botpose_orb_wpired, redPos, { solve.mt2RobotRpyDeg.x, solve.mt2RobotRpyDeg.y, WrapDeg180(solve.mt2RobotRpyDeg.z + 180.0) });
                        const glm::dvec3 ctrPos(solve.mt2RobotPosBlueM.x - fieldLengthM * 0.5, solve.mt2RobotPosBlueM.y - fieldWidthM * 0.5, solve.mt2RobotPosBlueM.z);
                        fillPose11(out.botpose_orb, ctrPos, solve.mt2RobotRpyDeg);
                    }

                    for (size_t k = 0; k < 12; ++k) out.stddevs[k] = solve.stddevs[k];

                    out.t2d = {
                        1.0, tagCnt, 0.0,
                        out.tx, out.ty, out.txnc, out.tync, out.ta,
                        out.tid, static_cast<double>(best.id), 0.1651, 0.1651,
                        best.cornersDistortedPx[0].x, best.cornersDistortedPx[0].y,
                        best.cornersDistortedPx[2].x, best.cornersDistortedPx[2].y,
                        best.distToCamM
                    };

                    if (hasLastGt && (solve.hasMt1 || solve.hasMt2))
                    {
                        out.hasGtError = true;
                        if (solve.hasMt1)
                        {
                            out.gtMt1ErrorPosM = glm::length(glm::dvec2(
                                solve.mt1RobotPosBlueM.x - lastGtPos.x,
                                solve.mt1RobotPosBlueM.y - lastGtPos.y));
                            out.gtMt1ErrorYawDeg = std::abs(WrapDeg180(solve.mt1RobotRpyDeg.z - lastGtYaw));
                        }
                        if (solve.hasMt2)
                        {
                            out.gtMt2ErrorPosM = glm::length(glm::dvec2(
                                solve.mt2RobotPosBlueM.x - lastGtPos.x,
                                solve.mt2RobotPosBlueM.y - lastGtPos.y));
                            out.gtMt2ErrorYawDeg = std::abs(WrapDeg180(solve.mt2RobotRpyDeg.z - lastGtYaw));
                        }
                    }
                }
            }
            else if (pipeType == "color" && frame.rgbaTopToBottom)
            {
                ColorContourOutput cco = ColorContourSolver::Solve(
                    frame.rgbaTopToBottom, frame.width, frame.height,
                    renderConfigSnap.intrinsics, activePipe, crop, wantMask);
                if (wantMask)
                {
                    debugMaskOut = std::move(cco.debugMaskRgba);
                    debugMaskW = cco.maskWidth;
                    debugMaskH = cco.maskHeight;
                    updateDebugMask = true;
                }
                if (cco.valid && !cco.blobs.empty())
                {
                    const auto& best = cco.blobs[0];
                    out.valid = true;
                    out.tv = 1.0;
                    out.tx = best.txDeg;
                    out.ty = best.tyDeg;
                    out.txnc = best.txncDeg;
                    out.tync = best.tyncDeg;
                    out.ta = best.taPct;
                    out.tclass = "color";
                    for (const auto& b : cco.blobs)
                    {
                        for (const auto& c : b.cornersPx)
                        {
                            out.tcornxy.push_back(c.x);
                            out.tcornxy.push_back(c.y);
                        }
                        VisionOverlayBox box;
                        box.label = "Color";
                        box.kind = "color";
                        box.id = b.id;
                        box.cornersPx = b.cornersPx;
                        box.tx = b.txDeg;
                        box.ty = b.tyDeg;
                        box.ta = b.taPct;
                        out.overlays.push_back(std::move(box));
                    }
                    out.t2d = {
                        1.0, static_cast<double>(cco.blobs.size()), 0.0,
                        out.tx, out.ty, out.txnc, out.tync, out.ta,
                        0.0, 0.0, 0.0, 0.0,
                        best.cornersPx[0].x, best.cornersPx[0].y, best.cornersPx[2].x, best.cornersPx[2].y, 0.0
                    };
                }
            }
            else if ((pipeType == "detector" || pipeType == "classifier") && frame.rgbaTopToBottom && onnxSolver)
            {
                ObjectDetectOutput odo = onnxSolver->Detect(
                    frame.rgbaTopToBottom, frame.width, frame.height,
                    renderConfigSnap.intrinsics, activePipe, crop, wantMask);
                if (wantMask && !odo.debugMaskRgba.empty())
                {
                    debugMaskOut = std::move(odo.debugMaskRgba);
                    debugMaskW = odo.maskWidth;
                    debugMaskH = odo.maskHeight;
                    updateDebugMask = true;
                }
                if (odo.valid && !odo.detections.empty())
                {
                    const auto& best = odo.detections[0];
                    out.valid = true;
                    out.tv = 1.0;
                    out.tx = best.txDeg;
                    out.ty = best.tyDeg;
                    out.txnc = best.txncDeg;
                    out.tync = best.tyncDeg;
                    out.ta = best.taPct;
                    out.tclass = best.className;
                    for (const auto& d : odo.detections)
                    {
                        out.rawdetections.push_back(static_cast<double>(d.classId));
                        out.rawdetections.push_back(d.txncDeg);
                        out.rawdetections.push_back(d.tyncDeg);
                        out.rawdetections.push_back(d.taPct);
                        for (const auto& c : d.cornersPx)
                        {
                            out.rawdetections.push_back(c.x);
                            out.rawdetections.push_back(c.y);
                            out.tcornxy.push_back(c.x);
                            out.tcornxy.push_back(c.y);
                        }
                        VisionOverlayBox box;
                        box.label = d.className;
                        box.kind = pipeType;
                        box.id = d.classId;
                        box.cornersPx = d.cornersPx;
                        box.tx = d.txDeg;
                        box.ty = d.tyDeg;
                        box.ta = d.taPct;
                        box.confidence = d.confidence;
                        out.overlays.push_back(std::move(box));
                    }
                    out.t2d = {
                        1.0, static_cast<double>(odo.detections.size()), 0.0,
                        out.tx, out.ty, out.txnc, out.tync, out.ta,
                        0.0, 0.0, 0.15, 0.15,
                        best.cornersPx[0].x, best.cornersPx[0].y, best.cornersPx[2].x, best.cornersPx[2].y, 0.0
                    };
                }
            }
        }

        LatencyModelConfig latCfg;
        latCfg.effectiveFpsCap = effectiveFpsSnap;
        latCfg.seedBase = 0xB11CA3u + static_cast<uint32_t>(camIndex * 1009u);
        double captureLatencyMs = 0.0;
        double detPipeCostMs = 0.0;
        if (configSnap.optics.latencyPreset == "ideal_zero")
        {
            latCfg.extraCaptureDelayMs = 0.0;
            latCfg.extraPipelineDelayMs = 0.0;
            latCfg.latencyJitterMs = 0.0;
            latCfg.frameDropPct = 0.0;
        }
        else
        {
            const double dec = std::max(1.0, activePipe.decimate);
            if (pipeType == "apriltag") detPipeCostMs = 4.0 / (dec * dec);
            else if (pipeType == "detector") detPipeCostMs = 9.0;
            else if (pipeType == "classifier") detPipeCostMs = 7.0;
            else detPipeCostMs = 2.0;

            captureLatencyMs = 0.5 * std::max(0.0, static_cast<double>(configSnap.optics.exposureTimeMs)) + 1.5;
            latCfg.extraCaptureDelayMs = (configSnap.cameraKind == "systemcore_usb") ? 5.0 : 2.5;
            const double minBudgetMs = (pipelineFpsCapSnap < 90.0) ? (0.55 * (1000.0 / std::max(4.0, effectiveFpsSnap))) : 0.0;
            latCfg.extraPipelineDelayMs = std::max(configSnap.optics.extraPipelineDelayMs, std::max(0.0, minBudgetMs - detPipeCostMs));
            if (hasCalCap)
            {
                captureLatencyMs = calCapMs;
                latCfg.extraCaptureDelayMs = 0.0;
            }
            if (hasCalPipe)
            {
                latCfg.extraPipelineDelayMs = std::max(0.0, calPipeMs - detPipeCostMs);
            }
            latCfg.latencyJitterMs = configSnap.optics.latencyJitterMs;
            latCfg.frameDropPct = configSnap.optics.frameDropPct;
        }

        if (activePipe.jsonDumpEnabled)
        {
            out.jsonDump = BuildResultsJsonInternal(out);
        }

        // 3. Brief lock: commit LatencyRingBuffer + debug mask + encoded JPEG
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size() || camIndex >= solverContexts_.size()) return;
        auto& st = cameras_[camIndex];
        auto& ctx = solverContexts_[camIndex];
        if (!st.runtimeActive) return;

        if (updateDebugMask)
        {
            ctx.debugMaskRgba = std::move(debugMaskOut);
            ctx.debugMaskWidth = debugMaskW;
            ctx.debugMaskHeight = debugMaskH;
        }
        if (hasNewJpeg && camIndex < jpegBuffers_.size())
        {
            jpegBuffers_[camIndex] = std::move(encodedJpeg);
        }
        ctx.latencyRing->PushFrame(
            std::move(out),
            frame.captureSimTimeS,
            captureLatencyMs,
            detPipeCostMs,
            sysPenaltySnap,
            latCfg);
    }

    bool VisionSystem::FlushReadyResults(double currentSimTimeS)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        bool anyUpdated = false;
        for (size_t i = 0; i < cameras_.size() && i < solverContexts_.size(); ++i)
        {
            auto& st = cameras_[i];
            auto& ctx = solverContexts_[i];
            if (!st.runtimeActive) continue;
            LimelightVisionResult ready;
            if (ctx.latencyRing->PopReadyResult(currentSimTimeS, st.effectiveFps, ready))
            {
                const auto* pipe = ResolveActivePipeline(st);
                if (!pipe || pipe->jsonDumpEnabled)
                {
                    ready.jsonDump = BuildResultsJsonInternal(ready);
                }
                st.result = std::move(ready);
                anyUpdated = true;
            }
        }
        return anyUpdated;
    }

    void VisionSystem::EvaluateCamera(
        size_t camIndex,
        const std::vector<Field::AprilTag>& aprilTags,
        double fieldLengthM,
        double fieldWidthM,
        const Field::PieceManager* pieces,
        const OcclusionRayFn& occlusionRay,
        const std::vector<LiveGamePiece>* livePieces)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (camIndex < cameras_.size() && !cameras_[camIndex].runtimeActive)
            {
                ClearCameraResultLocked(camIndex);
                return;
            }
        }
        if (!allowAnalyticalHeadless_)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (camIndex < cameras_.size())
            {
                auto& st = cameras_[camIndex];
                const auto* pipe = ResolveActivePipeline(st);
                ClearResultFields(st.result, pipe ? pipe->index : st.config.activePipeline, pipe ? pipe->type : "apriltag");
            }
            return;
        }
        EvaluateCameraAnalytical(camIndex, aprilTags, fieldLengthM, fieldWidthM, pieces, occlusionRay, livePieces);
    }

    void VisionSystem::EvaluateCameraAnalytical(
        size_t camIndex,
        const std::vector<Field::AprilTag>& aprilTags,
        double fieldLengthM,
        double fieldWidthM,
        const Field::PieceManager* pieces,
        const OcclusionRayFn& occlusionRay,
        const std::vector<LiveGamePiece>* livePieces)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size()) return;
        auto& st = cameras_[camIndex];

        if (!st.config.enabled || !st.runtimeActive || st.config.cameraKind == "driver_usb")
        {
            ClearCameraResultLocked(camIndex);
            return;
        }

        const auto* pipe = ResolveActivePipeline(st);
        const std::string pipeType = pipe ? pipe->type : "apriltag";
        const int activePipeIdx = pipe ? pipe->index : st.config.activePipeline;

        auto& out = st.result;
        ClearResultFields(out, activePipeIdx, pipeType);
        out.cl = (st.config.cameraKind == "systemcore_usb") ? 9.0 : 6.0;
        const double pipeCostMs = (pipeType == "detector") ? 9.5 : 4.5;
        out.tl = (st.config.cameraKind == "systemcore_usb") ? (pipeCostMs + cpuStats_.latencyPenaltyMs) : pipeCostMs;
        if (st.hasCalibratedCaptureLatency) out.cl = st.calibratedCaptureLatencyMs;
        if (st.hasCalibratedPipelineLatency) out.tl = st.calibratedPipelineLatencyMs;

        ++st.frameCounter;
        out.hb = st.frameCounter;

        const Renderer::CameraIntrinsics& intr = st.renderConfig.intrinsics;
        const Renderer::CameraWorldPoseAndMotion& pose = st.worldPose;
        const double imgW = std::max(1.0, static_cast<double>(intr.width));
        const double imgH = std::max(1.0, static_cast<double>(intr.height));
        const double totalArea = imgW * imgH;

        const std::array<double, 4> crop = st.hasNtCrop
            ? st.ntCrop
            : (pipe ? pipe->cropRect : std::array<double, 4>{ -1.0, 1.0, -1.0, 1.0 });

        auto inCrop = [&](double uPx, double vPx) -> bool
        {
            const double nx = (uPx - imgW * 0.5) / (imgW * 0.5);
            const double ny = (imgH * 0.5 - vPx) / (imgH * 0.5);
            return nx >= crop[0] && nx <= crop[1] && ny >= crop[2] && ny <= crop[3];
        };

        const double totalLatMs = out.tl + out.cl;
        const double angVelRadS = glm::length(pose.angularVelEngine);
        const double blurPx = angVelRadS * (st.config.optics.exposureTimeMs * 0.001) * intr.fx;
        const double blurFactor = 1.0 + (blurPx / 6.0);

        const glm::dvec3 camWpiNwu = Field::FieldCoords::EngineToWpiNwu(pose.worldPosEngine, fieldLengthM, fieldWidthM);
        const glm::dvec3 fwdWpi = glm::normalize(glm::dvec3(
            pose.forwardEngine.z, pose.forwardEngine.x, pose.forwardEngine.y));
        const double camYawDeg = RadToDeg(std::atan2(fwdWpi.y, fwdWpi.x));
        const double camPitchDeg = RadToDeg(std::asin(std::clamp(fwdWpi.z, -1.0, 1.0)));

        // Seeded analytical noise (stddev path): off by default, in which case
        // noiseAmp is 0 and every perturbation below is exactly zero, so the
        // reported pose/corners/stddevs are the clean analytical values.
        // When on, draws are pure functions of (seed, robotSlot, camera name,
        // channel, frameCounter) via NoiseStream: same seed = same stream,
        // independent of call order, other cameras/sensors, and sim speed.
        // Pixel mode never reaches this function, so optics shader noise is
        // not double-counted.
        const double noiseAmp = sensorNoiseEnabled_
            ? std::max(0.0, st.config.optics.sensorNoiseStdDev)
                  * std::clamp(sensorNoiseScale_, 0.0, 2.0)
            : 0.0;
        const uint64_t noiseSensorId = Robot::Sensors::NoiseStream::StableId(
            "limelight-analytical:" + st.config.name);
        auto gauss = [&](uint32_t channel) -> double
        {
            return Robot::Sensors::NoiseStream::Gaussian(
                sensorNoiseSeed_, sensorNoiseRobotSlot_, noiseSensorId,
                channel, static_cast<uint64_t>(st.frameCounter));
        };
        // NoiseStream channels: 1..5 = MT1 x/y/yaw, MT2 x/y; tag corners are
        // keyed by tag id (not visibility order) at 1000 + id*8 + corner*2 + axis.
        constexpr uint32_t kChMt1X = 1, kChMt1Y = 2, kChMt1Yaw = 3;
        constexpr uint32_t kChMt2X = 4, kChMt2Y = 5;
        constexpr uint32_t kChCornerBase = 1000;

        if (pipeType == "apriltag")
        {
            constexpr double kHalfTagM = 0.1651 * 0.5;
            const double dec = (pipe && pipe->decimate >= 1.0) ? pipe->decimate : 1.0;
            const double maxBlurDropoutPx = 28.0 / std::sqrt(dec);
            if (blurPx > maxBlurDropoutPx)
            {
                if (!pipe || pipe->jsonDumpEnabled) out.jsonDump = BuildResultsJsonInternal(out);
                return;
            }

            struct TagObs
            {
                int id = 0;
                double tx = 0.0, ty = 0.0, txnc = 0.0, tync = 0.0, ta = 0.0, distCam = 0.0;
                std::array<glm::dvec2, 4> corners{};
                glm::dvec3 tagPosWpi{ 0.0 };
            };
            std::vector<TagObs> visible;

            for (const auto& tag : aprilTags)
            {
                if (!st.fiducialIdFilters.empty())
                {
                    if (std::find(st.fiducialIdFilters.begin(), st.fiducialIdFilters.end(), tag.id) == st.fiducialIdFilters.end())
                    {
                        continue;
                    }
                }

                const glm::vec3 centerEng = Field::FieldCoords::WpiNwuToEngine(tag.pos, fieldLengthM, fieldWidthM);
                const float yawRad = static_cast<float>(DegToRad(tag.yawDeg));
                const glm::vec3 tagNormalEng(std::sin(yawRad), 0.0f, std::cos(yawRad));
                const glm::vec3 toCamEng = pose.worldPosEngine - centerEng;
                const double distCam = static_cast<double>(glm::length(toCamEng));
                if (distCam < 0.08 || distCam > 14.0) continue;
                if (glm::dot(tagNormalEng, toCamEng / static_cast<float>(distCam)) <= 0.08f) continue;

                const glm::vec3 tagRightEng(std::cos(yawRad), 0.0f, -std::sin(yawRad));
                const glm::vec3 tagUpEng(0.0f, 1.0f, 0.0f);
                const glm::vec3 cornerWorld[4] = {
                    centerEng + (-tagRightEng + tagUpEng) * static_cast<float>(kHalfTagM),
                    centerEng + ( tagRightEng + tagUpEng) * static_cast<float>(kHalfTagM),
                    centerEng + ( tagRightEng - tagUpEng) * static_cast<float>(kHalfTagM),
                    centerEng + (-tagRightEng - tagUpEng) * static_cast<float>(kHalfTagM)
                };

                glm::dvec2 centerPx(0.0);
                double centerDepth = 0.0;
                if (!intr.ProjectWorldPoint(pose.viewMatrix, centerEng, centerPx, centerDepth, false)) continue;
                if (!inCrop(centerPx.x, centerPx.y)) continue;
                if (occlusionRay && occlusionRay(pose.worldPosEngine, centerEng)) continue;

                std::array<glm::dvec2, 4> cornersPx{};
                bool allOk = true;
                for (int c = 0; c < 4; ++c)
                {
                    double d = 0.0;
                    if (!intr.ProjectWorldPoint(pose.viewMatrix, cornerWorld[c], cornersPx[c], d, true))
                    {
                        allOk = false;
                        break;
                    }
                    const double pxNoise = noiseAmp * (6.0 + distCam * 2.5) * blurFactor;
                    if (pxNoise > 0.0)
                    {
                        const uint32_t cornerCh = kChCornerBase
                            + static_cast<uint32_t>(std::max(0, tag.id)) * 8u
                            + static_cast<uint32_t>(c) * 2u;
                        cornersPx[c].x += gauss(cornerCh) * pxNoise;
                        cornersPx[c].y += gauss(cornerCh + 1u) * pxNoise;
                    }
                    if (cornersPx[c].x < -64.0 || cornersPx[c].x > imgW + 64.0
                        || cornersPx[c].y < -64.0 || cornersPx[c].y > imgH + 64.0)
                    {
                        allOk = false;
                        break;
                    }
                }
                if (!allOk) continue;

                double area2 = 0.0;
                for (int c = 0; c < 4; ++c)
                {
                    const int n = (c + 1) % 4;
                    area2 += (cornersPx[c].x * cornersPx[n].y) - (cornersPx[n].x * cornersPx[c].y);
                }
                const double taPct = (0.5 * std::abs(area2) / totalArea) * 100.0;
                if (pipe && (taPct < pipe->minAreaPct || taPct > pipe->maxAreaPct)) continue;

                glm::dvec2 centerDistPx(0.0);
                double cd = 0.0;
                intr.ProjectWorldPoint(pose.viewMatrix, centerEng, centerDistPx, cd, true);

                TagObs obs;
                obs.id = tag.id;
                obs.txnc = RadToDeg(std::atan2(centerPx.x - intr.cx, intr.fx));
                obs.tync = RadToDeg(std::atan2(intr.cy - centerPx.y, intr.fy));
                obs.tx = RadToDeg(std::atan2(centerDistPx.x - intr.cx, intr.fx));
                obs.ty = RadToDeg(std::atan2(intr.cy - centerDistPx.y, intr.fy));
                obs.ta = taPct;
                obs.distCam = distCam;
                obs.corners = cornersPx;
                obs.tagPosWpi = tag.pos;
                visible.push_back(obs);
            }

            if (!visible.empty())
            {
                std::sort(visible.begin(), visible.end(), [](const TagObs& a, const TagObs& b)
                {
                    return a.ta > b.ta;
                });

                const auto& best = visible[0];
                out.valid = true;
                out.tv = 1.0;
                out.tx = best.tx;
                out.ty = best.ty;
                out.txnc = best.txnc;
                out.tync = best.tync;
                out.ta = best.ta;
                out.tid = static_cast<double>(best.id);

                double avgDist = 0.0, avgArea = 0.0;
                double minDist = std::numeric_limits<double>::max(), maxDist = 0.0;
                for (const auto& t : visible)
                {
                    avgDist += t.distCam;
                    avgArea += t.ta;
                    minDist = std::min(minDist, t.distCam);
                    maxDist = std::max(maxDist, t.distCam);

                    out.rawfiducials.push_back(static_cast<double>(t.id));
                    out.rawfiducials.push_back(t.txnc);
                    out.rawfiducials.push_back(t.tync);
                    out.rawfiducials.push_back(t.ta);
                    out.rawfiducials.push_back(t.distCam);
                    out.rawfiducials.push_back(t.distCam);
                    out.rawfiducials.push_back(visible.size() >= 2 ? 0.02 : 0.12);

                    for (const auto& c : t.corners)
                    {
                        out.tcornxy.push_back(c.x);
                        out.tcornxy.push_back(c.y);
                    }

                    VisionOverlayBox box;
                    box.label = "ID " + std::to_string(t.id);
                    box.kind = "apriltag";
                    box.id = t.id;
                    box.cornersPx = t.corners;
                    box.tx = t.tx;
                    box.ty = t.ty;
                    box.ta = t.ta;
                    box.distM = t.distCam;
                    out.overlays.push_back(std::move(box));
                }
                const double tagCount = static_cast<double>(visible.size());
                avgDist /= tagCount;
                avgArea /= tagCount;
                const double tagSpan = (visible.size() >= 2) ? (maxDist - minDist) : 0.0;

                const double robotYawDeg = WrapDeg180(camYawDeg - st.renderConfig.yawDeg);
                const double rYawRad = DegToRad(robotYawDeg);
                const glm::dvec3 estRobotBlue(
                    camWpiNwu.x - st.renderConfig.mountOffsetNwuM.x * std::cos(rYawRad)
                        + st.renderConfig.mountOffsetNwuM.y * std::sin(rYawRad),
                    camWpiNwu.y - st.renderConfig.mountOffsetNwuM.x * std::sin(rYawRad)
                        - st.renderConfig.mountOffsetNwuM.y * std::cos(rYawRad),
                    std::max(0.0, camWpiNwu.z - st.renderConfig.mountOffsetNwuM.z));

                const double basePosSigmaMT1 = (noiseAmp > 0.0)
                    ? ((0.004 + noiseAmp * 0.45) * (avgDist / std::sqrt(tagCount)) * blurFactor)
                    : 0.0;
                const double baseYawSigmaMT1 = (noiseAmp > 0.0)
                    ? ((0.15 + noiseAmp * 18.0) * (avgDist / std::sqrt(tagCount)) * blurFactor)
                    : 0.0;
                const double basePosSigmaMT2 = basePosSigmaMT1 * 0.55;

                const double mt1X = estRobotBlue.x + gauss(kChMt1X) * basePosSigmaMT1;
                const double mt1Y = estRobotBlue.y + gauss(kChMt1Y) * basePosSigmaMT1;
                const double mt1Z = estRobotBlue.z;
                const double mt1Yaw = WrapDeg180(robotYawDeg + gauss(kChMt1Yaw) * baseYawSigmaMT1);

                auto fillPose11 = [&](std::vector<double>& vec, double x, double y, double z, double r, double p, double yaw)
                {
                    vec = { x, y, z, r, p, yaw, totalLatMs, tagCount, tagSpan, avgDist, avgArea };
                };

                fillPose11(out.botpose_wpiblue, mt1X, mt1Y, mt1Z, 0.0, 0.0, mt1Yaw);
                fillPose11(out.botpose_wpired, fieldLengthM - mt1X, fieldWidthM - mt1Y, mt1Z, 0.0, 0.0, WrapDeg180(mt1Yaw + 180.0));
                fillPose11(out.botpose, mt1X - fieldLengthM * 0.5, mt1Y - fieldWidthM * 0.5, mt1Z, 0.0, 0.0, mt1Yaw);

                const bool freshOri = st.hasRobotOrientation
                    && (st.robotOrientationSetSimTimeS < -1e8
                        || (st.currentSimTimeS - st.robotOrientationSetSimTimeS) <= 1.0);
                const bool mt2Enabled = (!pipe || pipe->enableMegaTag2) && freshOri;
                if (mt2Enabled)
                {
                    const double mt2Yaw = WrapDeg180(st.robotOrientationSet[0]);
                    const double mt2X = estRobotBlue.x + gauss(kChMt2X) * basePosSigmaMT2;
                    const double mt2Y = estRobotBlue.y + gauss(kChMt2Y) * basePosSigmaMT2;
                    fillPose11(out.botpose_orb_wpiblue, mt2X, mt2Y, mt1Z, 0.0, 0.0, mt2Yaw);
                    fillPose11(out.botpose_orb_wpired, fieldLengthM - mt2X, fieldWidthM - mt2Y, mt1Z, 0.0, 0.0, WrapDeg180(mt2Yaw + 180.0));
                    fillPose11(out.botpose_orb, mt2X - fieldLengthM * 0.5, mt2Y - fieldWidthM * 0.5, mt1Z, 0.0, 0.0, mt2Yaw);
                }

                out.stddevs = {
                    basePosSigmaMT1, basePosSigmaMT1, basePosSigmaMT1 * 1.5, 5.0, 5.0, baseYawSigmaMT1,
                    mt2Enabled ? basePosSigmaMT2 : 9999999.0,
                    mt2Enabled ? basePosSigmaMT2 : 9999999.0,
                    mt2Enabled ? (basePosSigmaMT2 * 1.5) : 9999999.0,
                    9999999.0, 9999999.0, 9999999.0
                };

                const glm::vec3 bestTagEng = Field::FieldCoords::WpiNwuToEngine(best.tagPosWpi, fieldLengthM, fieldWidthM);
                const glm::vec3 relCam = glm::vec3(pose.viewMatrix * glm::vec4(bestTagEng, 1.0f));
                out.targetpose_cameraspace = { relCam.x, -relCam.y, -relCam.z, 0.0, -camPitchDeg, WrapDeg180(best.tx) };
                out.camerapose_targetspace = { -relCam.x, relCam.y, -best.distCam, 0.0, camPitchDeg, WrapDeg180(-best.tx) };
                out.targetpose_robotspace = {
                    best.tagPosWpi.x - estRobotBlue.x,
                    estRobotBlue.y - best.tagPosWpi.y,
                    best.tagPosWpi.z - estRobotBlue.z,
                    0.0, 0.0, 0.0
                };
                out.botpose_targetspace = {
                    estRobotBlue.x - best.tagPosWpi.x,
                    estRobotBlue.y - best.tagPosWpi.y,
                    estRobotBlue.z - best.tagPosWpi.z,
                    0.0, 0.0, WrapDeg180(mt1Yaw)
                };

                out.t2d = {
                    1.0, tagCount, totalLatMs,
                    out.tx, out.ty, out.txnc, out.tync, out.ta,
                    out.tid, static_cast<double>(best.id), 0.1651, 0.1651,
                    best.corners[0].x, best.corners[0].y, best.corners[2].x, best.corners[2].y,
                    best.distCam
                };
            }
        }
        else if ((pipeType == "detector" || pipeType == "color") && (pieces != nullptr || livePieces != nullptr))
        {
            struct PieceInput { std::string typeId; glm::vec3 centerEng{ 0.0f }; double radiusM = 0.075; };
            std::vector<PieceInput> pieceInputs;
            if (livePieces != nullptr && !livePieces->empty())
            {
                for (const auto& lp : *livePieces)
                {
                    pieceInputs.push_back({ lp.typeId, lp.worldPosEngine, std::max(0.04, lp.diameterM * 0.5) });
                }
            }
            else if (pieces != nullptr)
            {
                for (const auto& mp : pieces->Pieces())
                {
                    if (!mp.state.active || mp.intaking || mp.stored) continue;
                    pieceInputs.push_back({
                        mp.typeId,
                        Field::FieldCoords::WpiNwuToEngine(mp.state.pos, fieldLengthM, fieldWidthM),
                        std::max(0.04, mp.config.diameterM * 0.5) });
                }
            }

            struct PieceObs
            {
                int id = 0; std::string label;
                double tx = 0.0, ty = 0.0, txnc = 0.0, tync = 0.0, ta = 0.0, dist = 0.0;
                std::array<glm::dvec2, 4> corners{};
            };
            std::vector<PieceObs> dets;

            for (size_t pi = 0; pi < pieceInputs.size(); ++pi)
            {
                const auto& mp = pieceInputs[pi];
                if (pipeType == "detector" && pipe && !pipe->targetClasses.empty())
                {
                    if (std::find(pipe->targetClasses.begin(), pipe->targetClasses.end(), mp.typeId) == pipe->targetClasses.end())
                    {
                        continue;
                    }
                }
                const double dist = static_cast<double>(glm::length(mp.centerEng - pose.worldPosEngine));
                if (dist < 0.1 || dist > 10.0) continue;
                glm::dvec2 centerPx(0.0);
                double cd = 0.0;
                if (!intr.ProjectWorldPoint(pose.viewMatrix, mp.centerEng, centerPx, cd, false)) continue;
                if (!inCrop(centerPx.x, centerPx.y)) continue;
                if (occlusionRay)
                {
                    const float pull = static_cast<float>(mp.radiusM + 0.03);
                    const glm::vec3 diff = mp.centerEng - pose.worldPosEngine;
                    const float d = glm::length(diff);
                    const glm::vec3 checkPt = (d > pull + 0.02f) ? (mp.centerEng - diff * (pull / d)) : mp.centerEng;
                    if (occlusionRay(pose.worldPosEngine, checkPt)) continue;
                }

                const double halfPxW = (mp.radiusM / std::max(0.1, cd)) * intr.fx;
                const double halfPxH = (mp.radiusM / std::max(0.1, cd)) * intr.fy;
                const double taPct = ((4.0 * halfPxW * halfPxH) / totalArea) * 100.0;
                if (pipe && (taPct < pipe->minAreaPct || taPct > pipe->maxAreaPct)) continue;

                glm::dvec2 distPx(0.0);
                intr.ProjectWorldPoint(pose.viewMatrix, mp.centerEng, distPx, cd, true);

                PieceObs obs;
                obs.id = static_cast<int>(pi);
                obs.label = mp.typeId;
                obs.txnc = RadToDeg(std::atan2(centerPx.x - intr.cx, intr.fx));
                obs.tync = RadToDeg(std::atan2(intr.cy - centerPx.y, intr.fy));
                obs.tx = RadToDeg(std::atan2(distPx.x - intr.cx, intr.fx));
                obs.ty = RadToDeg(std::atan2(intr.cy - distPx.y, intr.fy));
                obs.ta = taPct;
                obs.dist = dist;
                obs.corners = {
                    glm::dvec2(distPx.x - halfPxW, distPx.y - halfPxH),
                    glm::dvec2(distPx.x + halfPxW, distPx.y - halfPxH),
                    glm::dvec2(distPx.x + halfPxW, distPx.y + halfPxH),
                    glm::dvec2(distPx.x - halfPxW, distPx.y + halfPxH)
                };
                dets.push_back(obs);
            }

            if (!dets.empty())
            {
                std::sort(dets.begin(), dets.end(), [](const PieceObs& a, const PieceObs& b) { return a.ta > b.ta; });
                const auto& best = dets[0];
                out.valid = true; out.tv = 1.0;
                out.tx = best.tx; out.ty = best.ty;
                out.txnc = best.txnc; out.tync = best.tync;
                out.ta = best.ta; out.tclass = best.label;

                for (const auto& d : dets)
                {
                    out.rawdetections.push_back(0.0);
                    out.rawdetections.push_back(d.txnc);
                    out.rawdetections.push_back(d.tync);
                    out.rawdetections.push_back(d.ta);
                    for (const auto& c : d.corners)
                    {
                        out.rawdetections.push_back(c.x);
                        out.rawdetections.push_back(c.y);
                        out.tcornxy.push_back(c.x);
                        out.tcornxy.push_back(c.y);
                    }
                    VisionOverlayBox box;
                    box.label = d.label; box.kind = pipeType; box.id = d.id;
                    box.cornersPx = d.corners; box.tx = d.tx; box.ty = d.ty; box.ta = d.ta; box.distM = d.dist;
                    out.overlays.push_back(std::move(box));
                }
                out.t2d = {
                    1.0, static_cast<double>(dets.size()), totalLatMs,
                    out.tx, out.ty, out.txnc, out.tync, out.ta,
                    0.0, 0.0, 0.15, 0.15,
                    best.corners[0].x, best.corners[0].y, best.corners[2].x, best.corners[2].y, best.dist
                };
            }
        }

        if (!pipe || pipe->jsonDumpEnabled)
        {
            out.jsonDump = BuildResultsJsonInternal(out);
        }
    }

    void VisionSystem::SetGenerateDebugMask(size_t camIndex, bool enable)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex < solverContexts_.size())
        {
            solverContexts_[camIndex].generateDebugMask = enable;
        }
    }

    bool VisionSystem::CopyDebugMaskRgba(size_t camIndex, int& outWidth, int& outHeight, std::vector<uint8_t>& outRgba) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= solverContexts_.size()) return false;
        const auto& ctx = solverContexts_[camIndex];
        if (ctx.debugMaskRgba.empty() || ctx.debugMaskWidth <= 0 || ctx.debugMaskHeight <= 0) return false;
        outWidth = ctx.debugMaskWidth;
        outHeight = ctx.debugMaskHeight;
        outRgba = ctx.debugMaskRgba;
        return true;
    }

    void VisionSystem::SetJpegFrame(size_t camIndex, std::vector<uint8_t> jpegBytes)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size() || !cameras_[camIndex].runtimeActive) return;
        if (camIndex < jpegBuffers_.size()) jpegBuffers_[camIndex] = std::move(jpegBytes);
    }

    bool VisionSystem::CopyJpegFrame(size_t camIndex, std::vector<uint8_t>& outBytes) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= jpegBuffers_.size() || jpegBuffers_[camIndex].empty()) return false;
        outBytes = jpegBuffers_[camIndex];
        return true;
    }

    void VisionSystem::AddMjpegSubscriber(size_t camIndex, int delta)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex < mjpegSubscriberCounts_.size())
        {
            mjpegSubscriberCounts_[camIndex] = std::max(0, mjpegSubscriberCounts_[camIndex] + delta);
        }
    }

    bool VisionSystem::HasMjpegSubscribers(size_t camIndex) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return (camIndex < mjpegSubscriberCounts_.size()) && (mjpegSubscriberCounts_[camIndex] > 0);
    }

    std::string VisionSystem::BuildStatusJson(size_t camIndex) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size()) return "{}";
        const auto& st = cameras_[camIndex];
        nlohmann::json j;
        j["name"] = st.config.name;
        j["ntTableName"] = st.config.ntTableName;
        j["cameraKind"] = st.config.cameraKind;
        j["hardwarePreset"] = st.config.hardwarePreset;
        j["enabled"] = st.config.enabled;
        j["active"] = st.runtimeActive;
        j["runtimeActive"] = st.runtimeActive;
        j["sensorFps"] = st.sensorFps;
        j["pipelineFpsCap"] = st.pipelineFpsCap;
        j["calibratedFpsCap"] = st.hasCalibratedFpsCap;
        j["effectiveFps"] = st.effectiveFps;
        j["actualPublishFps"] = st.result.actualPublishFps;
        j["droppedFrames"] = st.result.droppedFramesTotal;
        j["targetFps"] = st.config.targetFps;
        j["activePipeline"] = st.config.activePipeline;
        j["cl"] = st.result.cl;
        j["tl"] = st.result.tl;
        j["hb"] = st.result.hb;
        j["gtMt1ErrorPosM"] = st.result.gtMt1ErrorPosM;
        j["gtMt1ErrorYawDeg"] = st.result.gtMt1ErrorYawDeg;
        j["gtMt2ErrorPosM"] = st.result.gtMt2ErrorPosM;
        j["systemcoreCpuLoadPct"] = cpuStats_.totalCpuLoadPct;
        j["systemcoreActiveStreams"] = cpuStats_.activeSystemCoreCameras;

        nlohmann::json camList = nlohmann::json::array();
        for (size_t i = 0; i < cameras_.size(); ++i)
        {
            nlohmann::json cj;
            cj["index"] = static_cast<int>(i);
            cj["name"] = cameras_[i].config.name;
            cj["ntTableName"] = cameras_[i].config.ntTableName;
            cj["cameraKind"] = cameras_[i].config.cameraKind;
            cj["active"] = cameras_[i].runtimeActive;
            cj["webPort"] = 5801 + 10 * static_cast<int>(i);
            cj["mjpegPort"] = 5800 + 10 * static_cast<int>(i);
            cj["restPort"] = 5807 + 10 * static_cast<int>(i);
            camList.push_back(cj);
        }
        j["cameras"] = camList;
        return j.dump();
    }

    std::string VisionSystem::BuildResultsJson(size_t camIndex) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size()) return "{}";
        return BuildResultsJsonInternal(cameras_[camIndex].result);
    }

    std::string VisionSystem::BuildConfigJson(size_t camIndex) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size()) return "{}";
        const auto& c = cameras_[camIndex].config;
        nlohmann::json j;
        j["name"] = c.name;
        j["cameraKind"] = c.cameraKind;
        j["hardwarePreset"] = c.hardwarePreset;
        j["ntTableName"] = c.ntTableName;
        j["activePipeline"] = c.activePipeline;
        j["active"] = cameras_[camIndex].runtimeActive;
        j["runtimeActive"] = cameras_[camIndex].runtimeActive;
        j["exposureTimeMs"] = c.optics.exposureTimeMs;
        j["gain"] = c.optics.gain;
        j["blackLevel"] = c.optics.blackLevel;
        j["sensorNoiseStdDev"] = c.optics.sensorNoiseStdDev;
        j["bloomIntensity"] = c.optics.bloomIntensity;
        j["shutterMode"] = c.optics.shutterMode;
        j["rollingShutterReadoutS"] = c.optics.rollingShutterReadoutS;
        j["latencyPreset"] = c.optics.latencyPreset;
        j["extraPipelineDelayMs"] = c.optics.extraPipelineDelayMs;
        j["latencyJitterMs"] = c.optics.latencyJitterMs;
        j["frameDropPct"] = c.optics.frameDropPct;
        {
            const auto& v = cameras_[camIndex].visual;
            j["visual"] = {
                { "has", v.has },
                { "tierOverride", v.tierOverride },
                { "autoNormalizeExposure", v.autoNormalizeExposure },
                { "referenceExposureMs", v.referenceExposureMs },
                { "exposureCompensationEv", v.exposureCompensationEv },
                { "shotNoiseStrength", v.shotNoiseStrength },
                { "monochromeNoise", v.monochromeNoise },
                { "bloomEnabled", v.bloomEnabled },
                { "bloomThreshold", v.bloomThreshold },
                { "toneMapMode", v.toneMapMode },
                { "gamma", v.gamma },
                { "enableDistortion", v.enableDistortion },
                { "enableMotionBlur", v.enableMotionBlur },
                { "motionBlurSamples", v.motionBlurSamples }
            };
        }
        j["mountOffset_m"] = { c.mountOffsetM.x, c.mountOffsetM.y, c.mountOffsetM.z };
        const glm::dvec3 eul = glm::eulerAngles(glm::normalize(c.mountRotationQuat));
        j["mountRpyDeg"] = { RadToDeg(eul.x), RadToDeg(eul.y), RadToDeg(eul.z) };

        nlohmann::json pipes = nlohmann::json::array();
        for (const auto& p : c.pipelines)
        {
            nlohmann::json pj;
            pj["index"] = p.index;
            pj["name"] = p.name;
            pj["type"] = p.type;
            pj["tagFamily"] = p.tagFamily;
            pj["decimate"] = p.decimate;
            pj["enableMegaTag2"] = p.enableMegaTag2;
            pj["jsonDumpEnabled"] = p.jsonDumpEnabled;
            pj["hsvMin"] = { p.hsvMin[0], p.hsvMin[1], p.hsvMin[2] };
            pj["hsvMax"] = { p.hsvMax[0], p.hsvMax[1], p.hsvMax[2] };
            pj["erosionSteps"] = p.erosionSteps;
            pj["dilationSteps"] = p.dilationSteps;
            pj["minAreaPct"] = p.minAreaPct;
            pj["maxAreaPct"] = p.maxAreaPct;
            pj["minAspectRatio"] = p.minAspectRatio;
            pj["maxAspectRatio"] = p.maxAspectRatio;
            pj["minFullness"] = p.minFullness;
            pj["sortMode"] = p.sortMode;
            pj["modelPath"] = p.modelPath;
            pj["labelsPath"] = p.labelsPath;
            pj["confidenceThreshold"] = p.confidenceThreshold;
            pj["nmsIouThreshold"] = p.nmsIouThreshold;
            pipes.push_back(pj);
        }
        j["pipelines"] = pipes;
        return j.dump();
    }

    bool VisionSystem::ApplyConfigJsonPatch(
        size_t camIndex,
        const std::string& jsonText,
        LimelightProfileStore& profileStore,
        const std::filesystem::path& storePath,
        const std::string& robotKey,
        std::string* outError)
    {
        try
        {
            nlohmann::json j = nlohmann::json::parse(jsonText);
            std::lock_guard<std::mutex> lock(mutex_);
            if (camIndex >= cameras_.size())
            {
                if (outError) *outError = "Camera index out of range";
                return false;
            }
            auto& st = cameras_[camIndex];
            // Runtime power toggle (web UI Turn On/Off): never persisted to the profile store.
            const bool hasActiveToggle = j.contains("runtimeActive") || j.contains("active");
            if (hasActiveToggle)
            {
                const bool wantActive = j.contains("runtimeActive")
                    ? j.value("runtimeActive", st.runtimeActive)
                    : j.value("active", st.runtimeActive);
                SetCameraActiveLocked(camIndex, wantActive);
            }
            const bool onlyActiveToggle = hasActiveToggle && j.size() == 1;
            LimelightCameraOverride ov;
            if (const auto* existing = profileStore.FindOverride(robotKey, st.config.name))
            {
                ov = *existing;
            }

            if (j.contains("activePipeline"))
            {
                st.config.activePipeline = std::clamp(j.value("activePipeline", st.config.activePipeline), 0, 9);
                ov.hasActivePipeline = true;
                ov.activePipeline = st.config.activePipeline;
            }
            if (j.contains("exposureTimeMs"))
            {
                st.config.optics.exposureTimeMs = std::clamp(j.value("exposureTimeMs", st.config.optics.exposureTimeMs), 0.05, 100.0);
                ov.hasExposureMs = true;
                ov.exposureTimeMs = st.config.optics.exposureTimeMs;
            }
            if (j.contains("gain"))
            {
                st.config.optics.gain = std::clamp(j.value("gain", st.config.optics.gain), 0.05, 32.0);
                ov.hasGain = true;
                ov.gain = st.config.optics.gain;
            }
            if (j.contains("blackLevel"))
            {
                st.config.optics.blackLevel = std::clamp(j.value("blackLevel", st.config.optics.blackLevel), 0.0, 0.5);
                ov.hasBlackLevel = true;
                ov.blackLevel = st.config.optics.blackLevel;
            }
            if (j.contains("sensorNoiseStdDev"))
            {
                st.config.optics.sensorNoiseStdDev = std::clamp(j.value("sensorNoiseStdDev", st.config.optics.sensorNoiseStdDev), 0.0, 0.25);
                ov.hasSensorNoise = true;
                ov.sensorNoiseStdDev = st.config.optics.sensorNoiseStdDev;
            }
            if (j.contains("bloomIntensity"))
            {
                st.config.optics.bloomIntensity = std::clamp(j.value("bloomIntensity", st.config.optics.bloomIntensity), 0.0, 2.0);
                ov.hasBloom = true;
                ov.bloomIntensity = st.config.optics.bloomIntensity;
            }
            if (j.contains("shutterMode"))
            {
                st.config.optics.shutterMode = (j.value("shutterMode", std::string("global")) == "rolling") ? "rolling" : "global";
                ov.hasShutter = true;
                ov.shutterMode = st.config.optics.shutterMode;
                ov.rollingShutterReadoutS = st.config.optics.rollingShutterReadoutS;
            }
            if (j.contains("rollingShutterReadoutS"))
            {
                st.config.optics.rollingShutterReadoutS = std::clamp(j.value("rollingShutterReadoutS", st.config.optics.rollingShutterReadoutS), 0.0, 0.1);
                ov.hasShutter = true;
                ov.shutterMode = st.config.optics.shutterMode;
                ov.rollingShutterReadoutS = st.config.optics.rollingShutterReadoutS;
            }
            if (j.contains("latencyPreset"))
            {
                const std::string lp = j.value("latencyPreset", st.config.optics.latencyPreset);
                Robot::Schema::ApplyCameraLatencyPreset(st.config.optics, lp, st.config.hardwarePreset);
                ov.hasLatency = true;
            }
            if (j.contains("extraPipelineDelayMs"))
            {
                st.config.optics.extraPipelineDelayMs = std::clamp(j.value("extraPipelineDelayMs", st.config.optics.extraPipelineDelayMs), 0.0, 200.0);
                ov.hasLatency = true;
            }
            if (j.contains("latencyJitterMs"))
            {
                st.config.optics.latencyJitterMs = std::clamp(j.value("latencyJitterMs", st.config.optics.latencyJitterMs), 0.0, 50.0);
                ov.hasLatency = true;
            }
            if (j.contains("frameDropPct"))
            {
                st.config.optics.frameDropPct = std::clamp(j.value("frameDropPct", st.config.optics.frameDropPct), 0.0, 95.0);
                ov.hasLatency = true;
            }
            if (ov.hasLatency)
            {
                ov.latencyPreset = st.config.optics.latencyPreset;
                ov.extraPipelineDelayMs = st.config.optics.extraPipelineDelayMs;
                ov.latencyJitterMs = st.config.optics.latencyJitterMs;
                ov.frameDropPct = st.config.optics.frameDropPct;
            }
            if (j.contains("mountOffset_m") && j["mountOffset_m"].is_array() && j["mountOffset_m"].size() >= 3)
            {
                st.config.mountOffsetM = {
                    j["mountOffset_m"][0].get<double>(),
                    j["mountOffset_m"][1].get<double>(),
                    j["mountOffset_m"][2].get<double>()
                };
                ov.hasRobotSpacePoseOverride = true;
                ov.mountOffsetM = st.config.mountOffsetM;
                ov.mountRotationQuat = st.config.mountRotationQuat;
            }
            if (j.contains("mountRpyDeg") && j["mountRpyDeg"].is_array() && j["mountRpyDeg"].size() >= 3)
            {
                st.config.mountRotationQuat = glm::normalize(glm::dquat(glm::dvec3(
                    DegToRad(j["mountRpyDeg"][0].get<double>()),
                    DegToRad(j["mountRpyDeg"][1].get<double>()),
                    DegToRad(j["mountRpyDeg"][2].get<double>()))));
                ov.hasRobotSpacePoseOverride = true;
                ov.mountOffsetM = st.config.mountOffsetM;
                ov.mountRotationQuat = st.config.mountRotationQuat;
            }
            if (j.contains("pipelinePatch") && j["pipelinePatch"].is_object())
            {
                const auto& pj = j["pipelinePatch"];
                const int slot = std::clamp(pj.value("index", st.config.activePipeline), 0, 9);
                Robot::Schema::VisionPipelineConfig* targetPipe = nullptr;
                for (auto& existing : st.config.pipelines)
                {
                    if (existing.index == slot) { targetPipe = &existing; break; }
                }
                if (!targetPipe)
                {
                    Robot::Schema::VisionPipelineConfig np;
                    np.index = slot;
                    st.config.pipelines.push_back(np);
                    targetPipe = &st.config.pipelines.back();
                }
                if (pj.contains("type")) targetPipe->type = pj.value("type", targetPipe->type);
                if (pj.contains("tagFamily")) targetPipe->tagFamily = pj.value("tagFamily", targetPipe->tagFamily);
                if (pj.contains("decimate")) targetPipe->decimate = std::clamp(pj.value("decimate", targetPipe->decimate), 1.0, 8.0);
                if (pj.contains("enableMegaTag2")) targetPipe->enableMegaTag2 = pj.value("enableMegaTag2", targetPipe->enableMegaTag2);
                if (pj.contains("jsonDumpEnabled")) targetPipe->jsonDumpEnabled = pj.value("jsonDumpEnabled", targetPipe->jsonDumpEnabled);
                if (pj.contains("hsvMin") && pj["hsvMin"].is_array() && pj["hsvMin"].size() >= 3)
                {
                    for (int k = 0; k < 3; ++k) targetPipe->hsvMin[k] = std::clamp(pj["hsvMin"][k].get<double>(), 0.0, 255.0);
                }
                if (pj.contains("hsvMax") && pj["hsvMax"].is_array() && pj["hsvMax"].size() >= 3)
                {
                    for (int k = 0; k < 3; ++k) targetPipe->hsvMax[k] = std::clamp(pj["hsvMax"][k].get<double>(), 0.0, 255.0);
                }
                if (pj.contains("erosionSteps")) targetPipe->erosionSteps = std::clamp(pj.value("erosionSteps", targetPipe->erosionSteps), 0, 8);
                if (pj.contains("dilationSteps")) targetPipe->dilationSteps = std::clamp(pj.value("dilationSteps", targetPipe->dilationSteps), 0, 8);
                if (pj.contains("minAreaPct")) targetPipe->minAreaPct = std::clamp(pj.value("minAreaPct", targetPipe->minAreaPct), 0.0, 100.0);
                if (pj.contains("maxAreaPct")) targetPipe->maxAreaPct = std::clamp(pj.value("maxAreaPct", targetPipe->maxAreaPct), 0.0, 100.0);
                if (pj.contains("minAspectRatio")) targetPipe->minAspectRatio = std::clamp(pj.value("minAspectRatio", targetPipe->minAspectRatio), 0.01, 50.0);
                if (pj.contains("maxAspectRatio")) targetPipe->maxAspectRatio = std::clamp(pj.value("maxAspectRatio", targetPipe->maxAspectRatio), 0.01, 50.0);
                if (pj.contains("minFullness")) targetPipe->minFullness = std::clamp(pj.value("minFullness", targetPipe->minFullness), 0.0, 1.0);
                if (pj.contains("sortMode")) targetPipe->sortMode = pj.value("sortMode", targetPipe->sortMode);
                if (pj.contains("modelPath")) targetPipe->modelPath = pj.value("modelPath", targetPipe->modelPath);
                if (pj.contains("labelsPath")) targetPipe->labelsPath = pj.value("labelsPath", targetPipe->labelsPath);
                if (pj.contains("confidenceThreshold")) targetPipe->confidenceThreshold = std::clamp(pj.value("confidenceThreshold", targetPipe->confidenceThreshold), 0.01, 0.99);
                if (pj.contains("nmsIouThreshold")) targetPipe->nmsIouThreshold = std::clamp(pj.value("nmsIouThreshold", targetPipe->nmsIouThreshold), 0.05, 0.95);
                ov.pipelineOverrides[slot] = *targetPipe;
            }

            if (j.contains("visual") && j["visual"].is_object())
            {
                const auto& vj = j["visual"];
                auto& v = st.visual;
                v.has = true;
                if (vj.contains("tierOverride")) v.tierOverride = std::clamp(vj.value("tierOverride", v.tierOverride), -1, 4);
                if (vj.contains("autoNormalizeExposure")) v.autoNormalizeExposure = vj.value("autoNormalizeExposure", v.autoNormalizeExposure);
                if (vj.contains("referenceExposureMs")) v.referenceExposureMs = std::clamp(vj.value("referenceExposureMs", v.referenceExposureMs), 0.05, 100.0);
                if (vj.contains("exposureCompensationEv")) v.exposureCompensationEv = std::clamp(vj.value("exposureCompensationEv", v.exposureCompensationEv), -8.0, 8.0);
                if (vj.contains("shotNoiseStrength")) v.shotNoiseStrength = std::clamp(vj.value("shotNoiseStrength", v.shotNoiseStrength), 0.0, 0.25);
                if (vj.contains("monochromeNoise")) v.monochromeNoise = vj.value("monochromeNoise", v.monochromeNoise);
                if (vj.contains("bloomEnabled")) v.bloomEnabled = vj.value("bloomEnabled", v.bloomEnabled);
                if (vj.contains("bloomThreshold")) v.bloomThreshold = std::clamp(vj.value("bloomThreshold", v.bloomThreshold), 0.0, 8.0);
                if (vj.contains("toneMapMode")) v.toneMapMode = std::clamp(vj.value("toneMapMode", v.toneMapMode), 0, 4);
                if (vj.contains("gamma")) v.gamma = std::clamp(vj.value("gamma", v.gamma), 0.1, 4.0);
                if (vj.contains("enableDistortion")) v.enableDistortion = vj.value("enableDistortion", v.enableDistortion);
                if (vj.contains("enableMotionBlur")) v.enableMotionBlur = vj.value("enableMotionBlur", v.enableMotionBlur);
                if (vj.contains("motionBlurSamples")) v.motionBlurSamples = std::clamp(vj.value("motionBlurSamples", v.motionBlurSamples), 1, 64);
                ov.visual = v;
            }
            if (j.value("resetVisual", false))
            {
                st.visual = LimelightVisualOverride{};
                ov.visual = st.visual;
            }

            SyncRenderConfig(st);
            RefreshCameraFpsCap(st);
            if (!onlyActiveToggle)
            {
                profileStore.SetOverride(robotKey, st.config.name, ov);
                if (!storePath.empty())
                {
                    profileStore.SaveToFile(storePath);
                }
            }
            return true;
        }
        catch (const std::exception& e)
        {
            if (outError) *outError = e.what();
            return false;
        }
    }

    bool VisionSystem::ResetCameraToSidecarDefaults(
        size_t camIndex,
        LimelightProfileStore& profileStore,
        const std::filesystem::path& storePath,
        const std::string& robotKey)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camIndex >= cameras_.size()) return false;
        auto& st = cameras_[camIndex];
        st.config = st.sidecarDefault;
        st.visual = LimelightVisualOverride{};
        SyncRenderConfig(st);
        RefreshCameraFpsCap(st);
        profileStore.ClearOverride(robotKey, st.config.name);
        if (!storePath.empty())
        {
            profileStore.SaveToFile(storePath);
        }
        return true;
    }
}
