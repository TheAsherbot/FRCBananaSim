/**
 * @file LimelightNT4Server.h
 * @brief Embedded NetworkTables 4 (NT4) Limelight publisher/server and geometric AprilTag visibility evaluator.
 */

#pragma once

#include "Field/FieldLoader.h"
#include "Renderer/CameraOptics.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/IntegerTopic.h>
#include <networktables/NetworkTableInstance.h>

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Bridge
{
    struct LimelightVisibleTag
    {
        int id = 0;
        double txDeg = 0.0;
        double tyDeg = 0.0;
        double taPct = 0.0;
        double distM = 0.0;
        double ambiguity = 0.05;
        std::array<glm::dvec2, 4> cornersPx{};
    };

    struct LimelightMeasurement
    {
        bool tv = false;
        double tx = 0.0;
        double ty = 0.0;
        double ta = 0.0;
        int64_t tid = -1;
        double cl = 8.0;
        double tl = 6.0;
        int tagCount = 0;
        double tagSpanM = 0.0;
        double avgTagDistM = 0.0;
        double avgTagAreaPct = 0.0;

        // Standard 11-element Limelight MegaTag botpose_wpiblue:
        // [xM, yM, zM, rollDeg, pitchDeg, yawDeg, totalLatencyMs, tagCount, tagSpanM, avgTagDistM, avgTagAreaPct]
        std::array<double, 11> botposeWpiBlue{};
        std::vector<double> t2d;      // 17-element Limelight v4 targeting array
        std::vector<double> tcornxy;  // Flattened corner pixel coordinates [x0, y0, ...]
        std::vector<LimelightVisibleTag> visibleTags;
    };

    /**
     * @brief Evaluates which field AprilTags are visible to a simulated Limelight camera,
     *        computing tx, ty, ta, tid, tcornxy, t2d, and botpose_wpiblue.
     *
     * @param cam               Camera configuration (intrinsics, distortion, latency).
     * @param camPose           Camera Engine-space world pose and view matrices.
     * @param robotPosNwu       Robot chassis world origin in WPILib Blue-origin NWU (meters).
     * @param robotYprNwuDeg    Robot orientation [yawDeg, pitchDeg, rollDeg] in NWU.
     * @param tags              Loaded field AprilTags (WPILib Blue-origin NWU).
     * @param fieldLengthM      Field X length in meters.
     * @param fieldWidthM       Field Y width in meters.
     * @param isOccludedFn      Optional occlusion predicate returning true if line-of-sight
     *                          between (camWorldEngine, tagWorldEngine) is blocked.
     */
    LimelightMeasurement EvaluateLimelightAprilTagVisibility(
        const Renderer::SimCameraConfig& cam,
        const Renderer::CameraWorldPoseAndMotion& camPose,
        const glm::dvec3& robotPosNwu,
        const glm::dvec3& robotYprNwuDeg,
        const std::vector<Field::AprilTag>& tags,
        double fieldLengthM,
        double fieldWidthM,
        const std::function<bool(const glm::vec3&, const glm::vec3&)>& isOccludedFn = nullptr);

    struct LimelightNT4Status
    {
        Renderer::LimelightNT4Mode mode = Renderer::LimelightNT4Mode::Off;
        bool running = false;
        bool connectedToPeer = false;
        size_t connectionCount = 0;
        uint16_t port = 5810;
        std::string host = "127.0.0.1";
        std::string lastError;
    };

    /**
     * @class LimelightNT4Publisher
     * @brief Hosts an embedded WPILib NT4 server (or connects as an NT4 client to robot code)
     *        and publishes /<cameraName>/{tv,tx,ty,ta,tid,botpose_wpiblue,botpose,botpose_orb_wpiblue,cl,tl,t2d,tcornxy,hb}.
     */
    class LimelightNT4Publisher
    {
    public:
        LimelightNT4Publisher() = default;
        ~LimelightNT4Publisher();

        LimelightNT4Publisher(const LimelightNT4Publisher&) = delete;
        LimelightNT4Publisher& operator=(const LimelightNT4Publisher&) = delete;

        bool StartServer(const std::string& listenAddress = "", unsigned int port4 = 5810);
        bool StartClient(const std::string& serverHost = "127.0.0.1", unsigned int port4 = 5810);
        void AttachInstance(nt::NetworkTableInstance existingInstance);
        void Stop();

        void PublishCameraMeasurement(const std::string& cameraName, const LimelightMeasurement& m);
        void Flush();

        int64_t GetRequestedPipeline(const std::string& cameraName, int64_t defaultPipeline = 0);
        LimelightNT4Status GetStatus() const;
        bool IsRunning() const { return running_; }

    private:
        struct CameraTopicSet
        {
            nt::DoublePublisher tvPub;
            nt::DoublePublisher txPub;
            nt::DoublePublisher tyPub;
            nt::DoublePublisher taPub;
            nt::DoublePublisher tidPub;
            nt::DoublePublisher clPub;
            nt::DoublePublisher tlPub;
            nt::IntegerPublisher hbPub;
            nt::DoubleArrayPublisher botposeWpiBluePub;
            nt::DoubleArrayPublisher botposePub;
            nt::DoubleArrayPublisher botposeOrbWpiBluePub;
            nt::DoubleArrayPublisher t2dPub;
            nt::DoubleArrayPublisher tcornxyPub;
            nt::DoubleSubscriber pipelineSub;
            nt::DoubleSubscriber ledModeSub;
            nt::DoubleSubscriber camModeSub;
            nt::DoubleArraySubscriber robotOrientationSub;
            int64_t heartbeat = 0;
        };

        CameraTopicSet& EnsureCameraTopics(const std::string& cameraName);

        nt::NetworkTableInstance inst_;
        bool ownsInstance_ = false;
        bool running_ = false;
        Renderer::LimelightNT4Mode mode_ = Renderer::LimelightNT4Mode::Off;
        uint16_t port_ = 5810;
        std::string host_ = "127.0.0.1";
        std::string lastError_;
        std::unordered_map<std::string, CameraTopicSet> cameraTopics_;
    };
}
