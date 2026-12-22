/**
 * @file LimelightHttpServer.h
 * @brief Lightweight WinSock2 HTTP Web UI (:5801+10*i), MJPEG (:5800+10*i), and REST JSON (:5807+10*i) server.
 */

#pragma once

#include "Vision/LimelightProfileStore.h"
#include "Vision/VisionSystem.h"

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace FRCBananaSim::Vision
{
    class LimelightHttpServer
    {
    public:
        LimelightHttpServer();
        ~LimelightHttpServer();

        LimelightHttpServer(const LimelightHttpServer&) = delete;
        LimelightHttpServer& operator=(const LimelightHttpServer&) = delete;

        /**
         * @brief Starts listening sockets on (basePort + 10*i), (basePort + 1 + 10*i), and (basePort + 7 + 10*i)
         *        for each camera in VisionSystem (default basePort = 5800).
         */
        bool Start(
            VisionSystem& visionSystem,
            LimelightProfileStore& profileStore,
            const std::filesystem::path& profileStorePath,
            const std::string& robotKey,
            int basePort = 5800);

        void Stop();
        bool IsRunning() const { return running_.load(); }
        int BasePort() const { return basePort_; }

        /** Encodes top-to-bottom RGBA8 pixel buffer into JPEG bytes using stb_image_write. */
        static bool EncodeRgbaToJpeg(
            int width,
            int height,
            const uint8_t* rgbaTopToBottom,
            int quality,
            std::vector<uint8_t>& outJpeg);

        /** Overload reusing caller-owned RGB scratch buffer to avoid heap allocation. */
        static bool EncodeRgbaToJpeg(
            int width,
            int height,
            const uint8_t* rgbaTopToBottom,
            int quality,
            std::vector<uint8_t>& outJpeg,
            std::vector<uint8_t>& scratchRgb);

    private:
        struct CameraPortsContext;
        void AcceptLoop();

        std::atomic<bool> running_{ false };
        int basePort_ = 5800;
        VisionSystem* vision_ = nullptr;
        LimelightProfileStore* profileStore_ = nullptr;
        std::filesystem::path storePath_;
        std::string robotKey_ = "default";
        bool wsaStarted_ = false;
        std::vector<std::unique_ptr<CameraPortsContext>> camContexts_;
        std::thread workerThread_;
        std::vector<std::thread> clientThreads_;
    };
}
