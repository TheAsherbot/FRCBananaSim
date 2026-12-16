/**
 * @file LimelightNT4Server.cpp
 * @brief Implementation of embedded NT4 Limelight server/client publisher and AprilTag visibility solver.
 */

#include "Bridge/LimelightNT4Server.h"
#include "Field/FieldSchema.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace FRCBananaSim::Bridge
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kTagBlackSquareM = 0.1651; // 6.5 inches (FRC standard tag36h11)

        double RadToDeg(double r) { return r * (180.0 / kPi); }
        double DegToRad(double d) { return d * (kPi / 180.0); }

        double PolygonAreaPx(const std::array<glm::dvec2, 4>& c)
        {
            double area = 0.0;
            for (int i = 0; i < 4; ++i)
            {
                const int j = (i + 1) % 4;
                area += (c[i].x * c[j].y) - (c[j].x * c[i].y);
            }
            return 0.5 * std::abs(area);
        }
    } // namespace

    LimelightMeasurement EvaluateLimelightAprilTagVisibility(
        const Renderer::SimCameraConfig& cam,
        const Renderer::CameraWorldPoseAndMotion& camPose,
        const glm::dvec3& robotPosNwu,
        const glm::dvec3& robotYprNwuDeg,
        const std::vector<Field::AprilTag>& tags,
        double fieldLengthM,
        double fieldWidthM,
        const std::function<bool(const glm::vec3&, const glm::vec3&)>& isOccludedFn)
    {
        LimelightMeasurement m;
        m.cl = cam.captureLatencyMs;
        m.tl = cam.pipelineLatencyMs;
        const double totalLatencyMs = m.cl + m.tl;
        m.botposeWpiBlue[6] = totalLatencyMs;

        const int w = cam.intrinsics.width;
        const int h = cam.intrinsics.height;
        const double imgArea = static_cast<double>(std::max(1, w) * std::max(1, h));

        const double halfTagM = kTagBlackSquareM * 0.5;
        const double cornerRightSigns[4] = { -1.0, 1.0, 1.0, -1.0 };
        const double cornerUpSigns[4] = { -1.0, -1.0, 1.0, 1.0 };

        const bool useDist = cam.optics.enableDistortion;

        glm::dvec3 minTagPosNwu(std::numeric_limits<double>::max());
        glm::dvec3 maxTagPosNwu(std::numeric_limits<double>::lowest());
        double distSumM = 0.0;
        double areaSumPct = 0.0;

        for (const auto& tag : tags)
        {
            const glm::dvec3 tagEngD = Field::FieldCoords::WpiNwuToEngine(tag.pos, fieldLengthM, fieldWidthM);
            const glm::vec3 tagEng(static_cast<float>(tagEngD.x), static_cast<float>(tagEngD.y), static_cast<float>(tagEngD.z));

            // Tag normal & viewer-right in NWU -> Engine
            const double yawRad = DegToRad(tag.yawDeg);
            const glm::dvec3 tagNormalNwu(std::cos(yawRad), std::sin(yawRad), 0.0);
            const glm::dvec3 tagRightNwu(-std::sin(yawRad), std::cos(yawRad), 0.0);
            const glm::vec3 tagNormalEng(static_cast<float>(tagNormalNwu.y), 0.0f, static_cast<float>(tagNormalNwu.x));

            const glm::vec3 toCamEng = camPose.worldPosEngine - tagEng;
            const float distM = glm::length(toCamEng);
            if (distM < 0.08f || distM > cam.intrinsics.farPlane)
            {
                continue;
            }

            // Tag must face toward the camera (dot > cos(82 deg))
            const float facingDot = glm::dot(glm::normalize(tagNormalEng), toCamEng / distM);
            if (facingDot <= 0.139f)
            {
                continue;
            }

            // Center projection check
            glm::dvec2 centerPx{};
            double centerDepthM = 0.0;
            if (!cam.intrinsics.ProjectWorldPoint(camPose.viewMatrix, tagEng, centerPx, centerDepthM, useDist))
            {
                continue;
            }
            if (centerPx.x < 0.0 || centerPx.x >= static_cast<double>(w)
                || centerPx.y < 0.0 || centerPx.y >= static_cast<double>(h))
            {
                continue;
            }

            // Project 4 tag corners
            std::array<glm::dvec2, 4> cornersPx{};
            bool allCornersValid = true;
            for (int ci = 0; ci < 4; ++ci)
            {
                const glm::dvec3 cornerNwu = tag.pos
                    + tagRightNwu * (cornerRightSigns[ci] * halfTagM)
                    + glm::dvec3(0.0, 0.0, cornerUpSigns[ci] * halfTagM);
                const glm::dvec3 cornerEngD = Field::FieldCoords::WpiNwuToEngine(cornerNwu, fieldLengthM, fieldWidthM);
                const glm::vec3 cornerEng(static_cast<float>(cornerEngD.x), static_cast<float>(cornerEngD.y), static_cast<float>(cornerEngD.z));
                double cornerDepthM = 0.0;
                if (!cam.intrinsics.ProjectWorldPoint(camPose.viewMatrix, cornerEng, cornersPx[ci], cornerDepthM, useDist))
                {
                    allCornersValid = false;
                    break;
                }
            }
            if (!allCornersValid) continue;

            const double areaPx = PolygonAreaPx(cornersPx);
            const double areaPct = (areaPx / imgArea) * 100.0;
            if (areaPx < 16.0) // Too tiny (< 4x4 px) to reliably decode
            {
                continue;
            }

            // Optional raycast occlusion test (nudged slightly off tag plane)
            if (isOccludedFn && isOccludedFn(camPose.worldPosEngine, tagEng + tagNormalEng * 0.03f))
            {
                continue;
            }

            // Compute tx, ty in degrees using undistorted ray to tag center
            glm::dvec2 undistCenterPx{};
            double dummyDepth = 0.0;
            cam.intrinsics.ProjectWorldPoint(camPose.viewMatrix, tagEng, undistCenterPx, dummyDepth, false);

            const double txDeg = RadToDeg(std::atan2(undistCenterPx.x - cam.intrinsics.cx, cam.intrinsics.fx));
            const double tyDeg = RadToDeg(std::atan2(cam.intrinsics.cy - undistCenterPx.y, cam.intrinsics.fy));

            LimelightVisibleTag vt;
            vt.id = tag.id;
            vt.txDeg = txDeg;
            vt.tyDeg = tyDeg;
            vt.taPct = areaPct;
            vt.distM = static_cast<double>(distM);
            vt.cornersPx = cornersPx;
            m.visibleTags.push_back(vt);

            minTagPosNwu = glm::min(minTagPosNwu, tag.pos);
            maxTagPosNwu = glm::max(maxTagPosNwu, tag.pos);
            distSumM += static_cast<double>(distM);
            areaSumPct += areaPct;
        }

        if (!m.visibleTags.empty())
        {
            // Sort primary target by largest apparent area (closest/most centered)
            std::sort(m.visibleTags.begin(), m.visibleTags.end(), [](const LimelightVisibleTag& a, const LimelightVisibleTag& b)
            {
                return a.taPct > b.taPct;
            });

            const LimelightVisibleTag& primary = m.visibleTags.front();
            m.tv = true;
            m.tx = primary.txDeg;
            m.ty = primary.tyDeg;
            m.ta = primary.taPct;
            m.tid = static_cast<int64_t>(primary.id);
            m.tagCount = static_cast<int>(m.visibleTags.size());
            m.avgTagDistM = distSumM / static_cast<double>(m.tagCount);
            m.avgTagAreaPct = areaSumPct / static_cast<double>(m.tagCount);
            m.tagSpanM = (m.tagCount >= 2) ? glm::length(maxTagPosNwu - minTagPosNwu) : 0.0;

            m.botposeWpiBlue = {
                robotPosNwu.x,
                robotPosNwu.y,
                robotPosNwu.z,
                robotYprNwuDeg.z, // rollDeg
                robotYprNwuDeg.y, // pitchDeg
                robotYprNwuDeg.x, // yawDeg
                totalLatencyMs,
                static_cast<double>(m.tagCount),
                m.tagSpanM,
                m.avgTagDistM,
                m.avgTagAreaPct
            };

            for (const auto& vt : m.visibleTags)
            {
                for (int ci = 0; ci < 4; ++ci)
                {
                    m.tcornxy.push_back(vt.cornersPx[ci].x);
                    m.tcornxy.push_back(vt.cornersPx[ci].y);
                }
            }
        }

        m.t2d = {
            m.tv ? 1.0 : 0.0,
            static_cast<double>(m.tagCount),
            m.tl,
            m.cl,
            m.tx,
            m.ty,
            m.tx, // txnc
            m.ty, // tync
            m.ta,
            static_cast<double>(m.tid),
            -1.0, // targetClassID
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        };

        return m;
    }

    LimelightNT4Publisher::~LimelightNT4Publisher()
    {
        Stop();
    }

    bool LimelightNT4Publisher::StartServer(const std::string& listenAddress, unsigned int port4)
    {
        Stop();
        inst_ = nt::NetworkTableInstance::Create();
        ownsInstance_ = true;
        mode_ = Renderer::LimelightNT4Mode::Server;
        port_ = static_cast<uint16_t>(port4);
        host_ = listenAddress.empty() ? "0.0.0.0" : listenAddress;
        lastError_.clear();

        inst_.StartServer("networktables_limelight.json", listenAddress.c_str(), 0, port4);
        running_ = true;
        return true;
    }

    bool LimelightNT4Publisher::StartClient(const std::string& serverHost, unsigned int port4)
    {
        Stop();
        inst_ = nt::NetworkTableInstance::Create();
        ownsInstance_ = true;
        mode_ = Renderer::LimelightNT4Mode::Client;
        port_ = static_cast<uint16_t>(port4);
        host_ = serverHost.empty() ? "127.0.0.1" : serverHost;
        lastError_.clear();

        inst_.StartClient4("FRCBananaSim-Limelight");
        inst_.SetServer(host_.c_str(), port4);
        running_ = true;
        return true;
    }

    void LimelightNT4Publisher::AttachInstance(nt::NetworkTableInstance existingInstance)
    {
        Stop();
        inst_ = existingInstance;
        ownsInstance_ = false;
        mode_ = Renderer::LimelightNT4Mode::Server;
        running_ = static_cast<bool>(inst_);
    }

    void LimelightNT4Publisher::Stop()
    {
        if (!running_ && !inst_)
        {
            mode_ = Renderer::LimelightNT4Mode::Off;
            return;
        }
        running_ = false;
        cameraTopics_.clear();
        if (ownsInstance_ && inst_)
        {
            if (mode_ == Renderer::LimelightNT4Mode::Server)
            {
                inst_.StopServer();
            }
            else if (mode_ == Renderer::LimelightNT4Mode::Client)
            {
                inst_.StopClient();
            }
            nt::NetworkTableInstance::Destroy(inst_);
            inst_ = {};
        }
        ownsInstance_ = false;
        mode_ = Renderer::LimelightNT4Mode::Off;
    }

    LimelightNT4Publisher::CameraTopicSet& LimelightNT4Publisher::EnsureCameraTopics(const std::string& cameraName)
    {
        const std::string key = cameraName.empty() ? "limelight" : cameraName;
        auto it = cameraTopics_.find(key);
        if (it != cameraTopics_.end())
        {
            return it->second;
        }

        const std::string prefix = "/" + key + "/";
        nt::PubSubOptions opts;
        opts.periodic = 0.01;
        opts.sendAll = true;
        opts.keepDuplicates = true;

        CameraTopicSet ts;
        ts.tvPub = inst_.GetDoubleTopic(prefix + "tv").Publish(opts);
        ts.txPub = inst_.GetDoubleTopic(prefix + "tx").Publish(opts);
        ts.tyPub = inst_.GetDoubleTopic(prefix + "ty").Publish(opts);
        ts.taPub = inst_.GetDoubleTopic(prefix + "ta").Publish(opts);
        ts.tidPub = inst_.GetDoubleTopic(prefix + "tid").Publish(opts);
        ts.clPub = inst_.GetDoubleTopic(prefix + "cl").Publish(opts);
        ts.tlPub = inst_.GetDoubleTopic(prefix + "tl").Publish(opts);
        ts.hbPub = inst_.GetIntegerTopic(prefix + "hb").Publish(opts);
        ts.botposeWpiBluePub = inst_.GetDoubleArrayTopic(prefix + "botpose_wpiblue").Publish(opts);
        ts.botposePub = inst_.GetDoubleArrayTopic(prefix + "botpose").Publish(opts);
        ts.botposeOrbWpiBluePub = inst_.GetDoubleArrayTopic(prefix + "botpose_orb_wpiblue").Publish(opts);
        ts.t2dPub = inst_.GetDoubleArrayTopic(prefix + "t2d").Publish(opts);
        ts.tcornxyPub = inst_.GetDoubleArrayTopic(prefix + "tcornxy").Publish(opts);

        ts.pipelineSub = inst_.GetDoubleTopic(prefix + "pipeline").Subscribe(0.0);
        ts.ledModeSub = inst_.GetDoubleTopic(prefix + "ledMode").Subscribe(0.0);
        ts.camModeSub = inst_.GetDoubleTopic(prefix + "camMode").Subscribe(0.0);
        ts.robotOrientationSub = inst_.GetDoubleArrayTopic(prefix + "robot_orientation_set").Subscribe({});

        auto [insertedIt, _] = cameraTopics_.emplace(key, std::move(ts));
        return insertedIt->second;
    }

    void LimelightNT4Publisher::PublishCameraMeasurement(const std::string& cameraName, const LimelightMeasurement& m)
    {
        if (!running_ || !inst_) return;
        CameraTopicSet& ts = EnsureCameraTopics(cameraName);

        ts.tvPub.Set(m.tv ? 1.0 : 0.0);
        ts.txPub.Set(m.tx);
        ts.tyPub.Set(m.ty);
        ts.taPub.Set(m.ta);
        ts.tidPub.Set(static_cast<double>(m.tid));
        ts.clPub.Set(m.cl);
        ts.tlPub.Set(m.tl);
        ts.hbPub.Set(++ts.heartbeat);

        ts.botposeWpiBluePub.Set(m.botposeWpiBlue);
        ts.botposePub.Set(m.botposeWpiBlue);
        ts.botposeOrbWpiBluePub.Set(m.botposeWpiBlue);
        ts.t2dPub.Set(m.t2d);
        ts.tcornxyPub.Set(m.tcornxy);
    }

    void LimelightNT4Publisher::Flush()
    {
        if (running_ && inst_)
        {
            inst_.Flush();
        }
    }

    int64_t LimelightNT4Publisher::GetRequestedPipeline(const std::string& cameraName, int64_t defaultPipeline)
    {
        if (!running_ || !inst_) return defaultPipeline;
        CameraTopicSet& ts = EnsureCameraTopics(cameraName);
        if (!ts.pipelineSub.Exists()) return defaultPipeline;
        return static_cast<int64_t>(std::llround(ts.pipelineSub.Get(static_cast<double>(defaultPipeline))));
    }

    LimelightNT4Status LimelightNT4Publisher::GetStatus() const
    {
        LimelightNT4Status st;
        st.mode = mode_;
        st.running = running_;
        st.port = port_;
        st.host = host_;
        st.lastError = lastError_;
        if (running_ && inst_)
        {
            const auto conns = inst_.GetConnections();
            st.connectionCount = conns.size();
            st.connectedToPeer = inst_.IsConnected() || !conns.empty();
        }
        return st;
    }
} // namespace FRCBananaSim::Bridge
