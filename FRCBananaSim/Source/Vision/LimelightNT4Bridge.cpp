/**
 * @file LimelightNT4Bridge.cpp
 * @brief Bidirectional NT4 Limelight Client/Server implementation for FRCBananaSim Block 10.
 */

#include "Vision/LimelightNT4Bridge.h"

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Vision
{
    namespace
    {
        std::string NormalizeTableName(const std::string& name)
        {
            if (name.empty()) return "limelight";
            return (name.front() == '/') ? name.substr(1) : name;
        }
    } // namespace

    LimelightNT4Bridge::~LimelightNT4Bridge()
    {
        Stop();
    }

    bool LimelightNT4Bridge::StartClient(const std::string& host, uint16_t port)
    {
        Stop();
        inst_ = nt::NetworkTableInstance::Create();
        ownsInstance_ = true;
        running_ = true;
        isServer_ = false;
        host_ = host.empty() ? "127.0.0.1" : host;
        port_ = port ? port : 5810;
        publishedFrames_ = 0;

        inst_.StartClient4("FRCBananaSim-Limelight");
        inst_.SetServer(host_.c_str(), static_cast<unsigned int>(port_));
        sessionOriginUs_ = nt::Now();
        lastPublishTimeUs_ = sessionOriginUs_;
        wasConnected_ = false;
        return true;
    }

    bool LimelightNT4Bridge::StartServer(const std::string& listenAddress, uint16_t port)
    {
        Stop();
        inst_ = nt::NetworkTableInstance::Create();
        ownsInstance_ = true;
        running_ = true;
        isServer_ = true;
        host_ = listenAddress;
        port_ = port ? port : 5810;
        publishedFrames_ = 0;

        inst_.StartServer("", listenAddress.empty() ? "" : listenAddress.c_str(), 0, static_cast<unsigned int>(port_));
        sessionOriginUs_ = nt::Now();
        lastPublishTimeUs_ = sessionOriginUs_;
        wasConnected_ = false;
        return true;
    }

    bool LimelightNT4Bridge::AttachInstance(nt::NetworkTableInstance externalInst, bool isServerRole, uint16_t port)
    {
        Stop();
        if (!externalInst) return false;
        inst_ = externalInst;
        ownsInstance_ = false;
        running_ = true;
        isServer_ = isServerRole;
        port_ = port;
        publishedFrames_ = 0;
        sessionOriginUs_ = nt::Now();
        lastPublishTimeUs_ = sessionOriginUs_;
        wasConnected_ = false;
        return true;
    }

    void LimelightNT4Bridge::Stop()
    {
        if (!running_) return;
        tables_.clear();
        if (ownsInstance_ && inst_)
        {
            if (isServer_) inst_.StopServer();
            else inst_.StopClient();
            nt::NetworkTableInstance::Destroy(inst_);
        }
        inst_ = nt::NetworkTableInstance{};
        ownsInstance_ = false;
        running_ = false;
    }

    LimelightNT4Bridge::TableHandles& LimelightNT4Bridge::EnsureTable(const std::string& tableName)
    {
        const std::string tbl = NormalizeTableName(tableName);
        auto it = tables_.find(tbl);
        if (it != tables_.end()) return it->second;

        TableHandles h;
        const std::string p = "/" + tbl + "/";
        nt::PubSubOptions pubOpts;
        pubOpts.periodic = 0.005;
        pubOpts.sendAll = false;

        auto dPub = [&](const char* key) { return inst_.GetDoubleTopic(p + key).Publish(pubOpts); };
        auto aPub = [&](const char* key) { return inst_.GetDoubleArrayTopic(p + key).Publish(pubOpts); };
        auto sPub = [&](const char* key) { return inst_.GetStringTopic(p + key).Publish(pubOpts); };

        h.tv = dPub("tv");
        h.tx = dPub("tx");
        h.ty = dPub("ty");
        h.txnc = dPub("txnc");
        h.tync = dPub("tync");
        h.ta = dPub("ta");
        h.tid = dPub("tid");
        h.getpipe = dPub("getpipe");
        h.cl = dPub("cl");
        h.tl = dPub("tl");
        h.hb = dPub("hb");

        h.getpipetype = sPub("getpipetype");
        h.tclass = sPub("tclass");
        h.json = sPub("json");

        h.t2d = aPub("t2d");
        h.tcornxy = aPub("tcornxy");
        h.rawfiducials = aPub("rawfiducials");
        h.rawdetections = aPub("rawdetections");
        h.botpose = aPub("botpose");
        h.botposeWpiBlue = aPub("botpose_wpiblue");
        h.botposeWpiRed = aPub("botpose_wpired");
        h.botposeOrb = aPub("botpose_orb");
        h.botposeOrbWpiBlue = aPub("botpose_orb_wpiblue");
        h.botposeOrbWpiRed = aPub("botpose_orb_wpired");
        h.stddevs = aPub("stddevs");
        h.cameraposeRobotspace = aPub("camerapose_robotspace");
        h.cameraposeTargetspace = aPub("camerapose_targetspace");
        h.targetposeCameraspace = aPub("targetpose_cameraspace");
        h.targetposeRobotspace = aPub("targetpose_robotspace");
        h.botposeTargetspace = aPub("botpose_targetspace");

        nt::PubSubOptions subOpts;
        subOpts.periodic = 0.01;
        h.subPipeline = inst_.GetDoubleTopic(p + "pipeline").Subscribe(-1.0, subOpts);
        h.subLedMode = inst_.GetDoubleTopic(p + "ledMode").Subscribe(-1.0, subOpts);
        h.subCamMode = inst_.GetDoubleTopic(p + "camMode").Subscribe(-1.0, subOpts);
        h.subStream = inst_.GetDoubleTopic(p + "stream").Subscribe(-1.0, subOpts);
        h.subSnapshot = inst_.GetDoubleTopic(p + "snapshot").Subscribe(-1.0, subOpts);
        h.subFiducialDownscale = inst_.GetDoubleTopic(p + "fiducial_downscale_set").Subscribe(0.0, subOpts);
        h.subImuMode = inst_.GetDoubleTopic(p + "imu_mode_set").Subscribe(-1.0, subOpts);

        h.subCrop = inst_.GetDoubleArrayTopic(p + "crop").Subscribe({}, subOpts);
        h.subCameraPoseSet = inst_.GetDoubleArrayTopic(p + "camerapose_robotspace_set").Subscribe({}, subOpts);
        h.subRobotOrientationSet = inst_.GetDoubleArrayTopic(p + "robot_orientation_set").Subscribe({}, subOpts);
        h.subFiducialIdFilters = inst_.GetDoubleArrayTopic(p + "fiducial_id_filters_set").Subscribe({}, subOpts);

        auto [insIt, _] = tables_.emplace(tbl, std::move(h));
        return insIt->second;
    }

    void LimelightNT4Bridge::PollSubscribers(VisionSystem& visionSystem)
    {
        if (!running_ || !inst_) return;

        for (auto& cam : visionSystem.GetCameras())
        {
            if (!cam.config.enabled || cam.config.cameraKind == "driver_usb") continue;
            TableHandles& h = EnsureTable(cam.config.ntTableName);

            const auto pipeVal = h.subPipeline.GetAtomic();
            if (pipeVal.time > 0 && pipeVal.time != h.lastPipeUpdateUs && pipeVal.value >= 0.0 && pipeVal.value <= 9.0)
            {
                h.lastPipeUpdateUs = pipeVal.time;
                cam.config.activePipeline = static_cast<int>(std::lround(pipeVal.value));
            }

            if (h.subLedMode.Get(-1.0) >= 0.0) cam.ntLedMode = static_cast<int>(std::lround(h.subLedMode.Get(-1.0)));
            if (h.subCamMode.Get(-1.0) >= 0.0) cam.ntCamMode = static_cast<int>(std::lround(h.subCamMode.Get(-1.0)));
            if (h.subStream.Get(-1.0) >= 0.0) cam.ntStreamMode = static_cast<int>(std::lround(h.subStream.Get(-1.0)));

            const double ds = h.subFiducialDownscale.Get(0.0);
            if (ds >= 1.0) cam.fiducialDownscale = ds;

            const double imuM = h.subImuMode.Get(-1.0);
            if (imuM >= 0.0) cam.imuModeOverride = static_cast<int>(std::lround(imuM));

            const auto cropAtomic = h.subCrop.GetAtomic();
            if (cropAtomic.time > 0 && cropAtomic.time != h.lastCropSetUs && cropAtomic.value.size() >= 4)
            {
                h.lastCropSetUs = cropAtomic.time;
                cam.hasNtCrop = true;
                for (int k = 0; k < 4; ++k) cam.ntCrop[k] = std::clamp(cropAtomic.value[k], -1.0, 1.0);
            }

            const auto poseAtomic = h.subCameraPoseSet.GetAtomic();
            if (poseAtomic.time > 0 && poseAtomic.time != h.lastPoseSetUs && poseAtomic.value.size() >= 6)
            {
                h.lastPoseSetUs = poseAtomic.time;
                cam.hasCameraPoseOverride = true;
                for (int k = 0; k < 6; ++k) cam.cameraPoseRobotSpaceOverride[k] = poseAtomic.value[k];
            }

            const auto oriAtomic = h.subRobotOrientationSet.GetAtomic();
            if (oriAtomic.time > 0 && oriAtomic.time != h.lastOriSetUs && oriAtomic.value.size() >= 6)
            {
                h.lastOriSetUs = oriAtomic.time;
                cam.hasRobotOrientation = true;
                cam.robotOrientationSetSimTimeS = cam.currentSimTimeS;
                for (int k = 0; k < 6; ++k) cam.robotOrientationSet[k] = oriAtomic.value[k];
            }

            const auto filterAtomic = h.subFiducialIdFilters.GetAtomic();
            if (filterAtomic.time > 0 && filterAtomic.time != h.lastFilterSetUs)
            {
                h.lastFilterSetUs = filterAtomic.time;
                cam.fiducialIdFilters.clear();
                for (double v : filterAtomic.value)
                {
                    cam.fiducialIdFilters.push_back(static_cast<int>(std::lround(v)));
                }
            }
        }
    }

    void LimelightNT4Bridge::Publish(const VisionSystem& visionSystem, double monotonicSimTimeS)
    {
        if (!running_ || !inst_) return;

        const bool nowConnected = !inst_.GetConnections().empty();
        const bool justConnected = nowConnected && !wasConnected_;
        wasConnected_ = nowConnected;
        if (justConnected)
        {
            // Force a clean snapshot republish on NT4 connect/reconnect even if sim is paused
            for (auto& [_, th] : tables_)
            {
                th.hasPublishedSig = false;
            }
        }

        int64_t pubTimeUs = 0;
        if (monotonicSimTimeS >= 0.0)
        {
            const int64_t candUs = sessionOriginUs_ + static_cast<int64_t>(std::llround(monotonicSimTimeS * 1'000'000.0));
            pubTimeUs = std::max(candUs, lastPublishTimeUs_ + 1);
        }

        bool anyWritten = false;
        const auto& cams = visionSystem.GetCameras();
        for (size_t camIdx = 0; camIdx < cams.size(); ++camIdx)
        {
            const auto& cam = cams[camIdx];
            if (!cam.config.enabled || cam.config.cameraKind == "driver_usb") continue;
            const auto& r = cam.result;
            TableHandles& h = EnsureTable(cam.config.ntTableName);

            uint64_t sig = 14695981039346656037ULL;
            auto mix = [&](uint64_t v) { sig ^= v; sig *= 1099511628211ULL; };
            mix(camIdx + 1);
            mix(cam.runtimeActive ? 1ULL : 0ULL);
            mix(r.hb);
            mix(static_cast<uint64_t>(r.activePipeline));
            mix(r.valid ? 1ULL : 0ULL);
            mix(static_cast<uint64_t>(std::llround(r.tv)));
            mix(static_cast<uint64_t>(std::llround(r.tid * 100.0)));
            mix(static_cast<uint64_t>(std::llround(r.cl * 1000.0)));
            mix(static_cast<uint64_t>(std::llround(r.tl * 1000.0)));
            mix(r.botpose_orb_wpiblue.size() >= 8 ? static_cast<uint64_t>(std::llround(r.botpose_orb_wpiblue[7])) : 0ULL);
            mix(std::hash<std::string>{}(r.activePipelineType));
            mix(std::hash<std::string>{}(r.tclass));

            if (h.hasPublishedSig && h.lastPublishSig == sig)
            {
                continue;
            }
            h.hasPublishedSig = true;
            h.lastPublishSig = sig;
            anyWritten = true;

            h.tv.Set(r.tv, pubTimeUs);
            h.tx.Set(r.tx, pubTimeUs);
            h.ty.Set(r.ty, pubTimeUs);
            h.txnc.Set(r.txnc, pubTimeUs);
            h.tync.Set(r.tync, pubTimeUs);
            h.ta.Set(r.ta, pubTimeUs);
            h.tid.Set(r.tid, pubTimeUs);
            h.getpipe.Set(static_cast<double>(r.activePipeline), pubTimeUs);
            h.getpipetype.Set(r.activePipelineType, pubTimeUs);
            h.tclass.Set(r.tclass, pubTimeUs);
            h.cl.Set(r.cl, pubTimeUs);
            h.tl.Set(r.tl, pubTimeUs);
            h.hb.Set(static_cast<double>(r.hb), pubTimeUs);

            h.t2d.Set(r.t2d, pubTimeUs);
            h.tcornxy.Set(r.tcornxy, pubTimeUs);
            h.rawfiducials.Set(r.rawfiducials, pubTimeUs);
            h.rawdetections.Set(r.rawdetections, pubTimeUs);

            h.botpose.Set(r.botpose, pubTimeUs);
            h.botposeWpiBlue.Set(r.botpose_wpiblue, pubTimeUs);
            h.botposeWpiRed.Set(r.botpose_wpired, pubTimeUs);
            h.botposeOrb.Set(r.botpose_orb, pubTimeUs);
            h.botposeOrbWpiBlue.Set(r.botpose_orb_wpiblue, pubTimeUs);
            h.botposeOrbWpiRed.Set(r.botpose_orb_wpired, pubTimeUs);
            h.stddevs.Set(r.stddevs, pubTimeUs);

            h.cameraposeRobotspace.Set(r.camerapose_robotspace, pubTimeUs);
            h.cameraposeTargetspace.Set(r.camerapose_targetspace, pubTimeUs);
            h.targetposeCameraspace.Set(r.targetpose_cameraspace, pubTimeUs);
            h.targetposeRobotspace.Set(r.targetpose_robotspace, pubTimeUs);
            h.botposeTargetspace.Set(r.botpose_targetspace, pubTimeUs);

            if (!r.jsonDump.empty())
            {
                h.json.Set(r.jsonDump, pubTimeUs);
            }
            ++publishedFrames_;
        }
        if (anyWritten && pubTimeUs > 0)
        {
            lastPublishTimeUs_ = pubTimeUs;
        }
    }

    void LimelightNT4Bridge::Flush()
    {
        if (running_ && inst_) inst_.Flush();
    }

    LimelightNT4BridgeStatus LimelightNT4Bridge::GetStatus() const
    {
        LimelightNT4BridgeStatus s;
        s.running = running_;
        s.isServer = isServer_;
        s.attachedExternal = running_ && !ownsInstance_;
        s.serverHost = host_;
        s.port = port_;
        s.activeCameraTables = tables_.size();
        s.publishedFrames = publishedFrames_;
        if (running_ && inst_)
        {
            s.connected = !inst_.GetConnections().empty();
        }
        return s;
    }
}
