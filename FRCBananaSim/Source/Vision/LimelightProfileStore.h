/**
 * @file LimelightProfileStore.h
 * @brief Non-destructive runtime override store persisting browser Web UI and simulator tuning to limelight_profiles.json.
 */

#pragma once

#include "Robot/Schema/RobotSidecar.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include <filesystem>
#include <map>
#include <string>

namespace FRCBananaSim::Vision
{
    /**
     * @brief Per-camera visual tuning (render tier + post/optics) persisted in
     *        limelight_profiles.json. Defaults are exactly the historical camera
     *        pipeline defaults; `has=false` means never touched, so the camera
     *        renders exactly as before this setting existed. Exposure/gain/black
     *        level/sensor noise/bloom intensity/shutter keep their existing
     *        override fields above; this covers everything else the camera pass does.
     */
    struct LimelightVisualOverride
    {
        bool has = false;
        int tierOverride = -1; // -1 Follow Main, else RenderFidelityTier value
        bool autoNormalizeExposure = true;
        double referenceExposureMs = 4.0;
        double exposureCompensationEv = 0.0;
        double shotNoiseStrength = 0.012;
        bool monochromeNoise = false;
        bool bloomEnabled = true;
        double bloomThreshold = 1.15;
        int toneMapMode = 0; // ToneMapMode::AcesFilmic
        double gamma = 2.2;
        bool enableDistortion = true;
        bool enableMotionBlur = true;
        int motionBlurSamples = 12;
    };

    struct LimelightCameraOverride
    {
        LimelightVisualOverride visual;

        bool hasActivePipeline = false;
        int activePipeline = 0;

        bool hasExposureMs = false;
        double exposureTimeMs = 4.0;

        bool hasGain = false;
        double gain = 1.0;

        bool hasBlackLevel = false;
        double blackLevel = 0.0;

        bool hasSensorNoise = false;
        double sensorNoiseStdDev = 0.015;

        bool hasBloom = false;
        double bloomIntensity = 0.15;

        bool hasShutter = false;
        std::string shutterMode = "global";
        double rollingShutterReadoutS = 0.0;

        bool hasLatency = false;
        std::string latencyPreset = "hardware_typical";
        double extraPipelineDelayMs = 14.0;
        double latencyJitterMs = 2.5;
        double frameDropPct = 0.0;

        bool hasRobotSpacePoseOverride = false;
        glm::dvec3 mountOffsetM{ 0.0, 0.0, 0.0 };
        glm::dquat mountRotationQuat{ 1.0, 0.0, 0.0, 0.0 };

        std::map<int, Robot::Schema::VisionPipelineConfig> pipelineOverrides;
    };

    class LimelightProfileStore
    {
    public:
        static std::filesystem::path ResolveDefaultPath();

        bool LoadFromFile(const std::filesystem::path& path, std::string* outError = nullptr);
        bool SaveToFile(const std::filesystem::path& path, std::string* outError = nullptr) const;

        const LimelightCameraOverride* FindOverride(const std::string& robotKey, const std::string& cameraName) const;
        void SetOverride(const std::string& robotKey, const std::string& cameraName, const LimelightCameraOverride& ov);
        void ClearOverride(const std::string& robotKey, const std::string& cameraName);

        /** Merges any stored overrides onto sidecarCam without ever modifying sidecar.json on disk. */
        void ApplyToCamera(const std::string& robotKey, Robot::Schema::RobotCameraConfig& cam) const;

    private:
        // Key: robotKey -> (cameraName -> override)
        std::map<std::string, std::map<std::string, LimelightCameraOverride>> overrides_;
    };
}
