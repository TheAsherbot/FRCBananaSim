/**
 * @file LimelightNT4Bridge.h
 * @brief Embedded NT4 Limelight Client (default 127.0.0.1:5810) and Standalone Server fallback.
 */

#pragma once

#include "Vision/VisionSystem.h"

#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StringTopic.h>

#include <cstdint>
#include <string>
#include <unordered_map>

namespace FRCBananaSim::Vision
{
    struct LimelightNT4BridgeStatus
    {
        bool running = false;
        bool isServer = false;
        bool attachedExternal = false;
        bool connected = false;
        std::string serverHost = "127.0.0.1";
        uint16_t port = 5810;
        size_t activeCameraTables = 0;
        uint64_t publishedFrames = 0;
    };

    class LimelightNT4Bridge
    {
    public:
        LimelightNT4Bridge() = default;
        ~LimelightNT4Bridge();

        LimelightNT4Bridge(const LimelightNT4Bridge&) = delete;
        LimelightNT4Bridge& operator=(const LimelightNT4Bridge&) = delete;

        /** Default Block 10 mode: NT4 Client connecting to robot code's NT4 server (127.0.0.1:5810). */
        bool StartClient(const std::string& host = "127.0.0.1", uint16_t port = 5810);

        /** Standalone fallback mode (--nt4-server): hosts an NT4 server on port (5810). */
        bool StartServer(const std::string& listenAddress = "", uint16_t port = 5810);

        /** Attaches to an existing caller-owned NetworkTableInstance (e.g. for deterministic unit tests). */
        bool AttachInstance(nt::NetworkTableInstance externalInst, bool isServerRole = true, uint16_t port = 5810);

        void Stop();

        /** Reads bidirectional NT4 subscribers and pushes updates into VisionSystem cameras. */
        void PollSubscribers(VisionSystem& visionSystem);

        /** Publishes all vision results for non-driver_usb cameras in VisionSystem.
         *  If monotonicSimTimeS >= 0, stamps NT4 topics on a monotonic simulation clock
         *  aligned with nt::Now() so ntTimestamp - (cl + tl) tracks sim time even under pause/speed changes.
         */
        void Publish(const VisionSystem& visionSystem, double monotonicSimTimeS = -1.0);

        void Flush();

        bool IsRunning() const { return running_; }
        LimelightNT4BridgeStatus GetStatus() const;

    private:
        struct TableHandles
        {
            // Publishers
            nt::DoublePublisher tv, tx, ty, txnc, tync, ta, tid;
            nt::DoublePublisher getpipe, cl, tl, hb;
            nt::StringPublisher getpipetype, tclass, json;
            nt::DoubleArrayPublisher t2d, tcornxy, rawfiducials, rawdetections;
            nt::DoubleArrayPublisher botpose, botposeWpiBlue, botposeWpiRed;
            nt::DoubleArrayPublisher botposeOrb, botposeOrbWpiBlue, botposeOrbWpiRed;
            nt::DoubleArrayPublisher stddevs;
            nt::DoubleArrayPublisher cameraposeRobotspace, cameraposeTargetspace;
            nt::DoubleArrayPublisher targetposeCameraspace, targetposeRobotspace, botposeTargetspace;

            // Subscribers
            nt::DoubleSubscriber subPipeline, subLedMode, subCamMode, subStream, subSnapshot;
            nt::DoubleSubscriber subFiducialDownscale, subImuMode;
            nt::DoubleArraySubscriber subCrop, subCameraPoseSet, subRobotOrientationSet, subFiducialIdFilters;
            int64_t lastPipeUpdateUs = 0;
            int64_t lastPoseSetUs = 0;
            int64_t lastOriSetUs = 0;
            int64_t lastCropSetUs = 0;
            int64_t lastFilterSetUs = 0;
            uint64_t lastPublishSig = 0;
            bool hasPublishedSig = false;
        };

        TableHandles& EnsureTable(const std::string& tableName);

        nt::NetworkTableInstance inst_;
        bool ownsInstance_ = false;
        bool running_ = false;
        bool isServer_ = false;
        std::string host_ = "127.0.0.1";
        uint16_t port_ = 5810;
        uint64_t publishedFrames_ = 0;
        int64_t sessionOriginUs_ = 0;
        int64_t lastPublishTimeUs_ = 0;
        bool wasConnected_ = false;
        std::unordered_map<std::string, TableHandles> tables_;
    };
}
