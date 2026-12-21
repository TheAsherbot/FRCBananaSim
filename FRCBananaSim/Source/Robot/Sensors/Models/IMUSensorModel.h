/**
 * @file IMUSensorModel.h
 * @brief High-fidelity 6-axis IMU transducer modeling gyroscope bias random walk, lever-arm acceleration, and specific force.
 */

#pragma once

#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>
#include <cstdint>
#include <string>

namespace FRCBananaSim::Robot::Sensors::Models
{
    /**
     * @struct IMUConfig
     * @brief Mounting location, orientation, and stochastic noise parameters for an IMU.
     */
    struct IMUConfig
    {
        glm::dvec3 mountOffsetM = { 0.0, 0.0, 0.0 };              ///< Translation offset from chassis center of mass (m).
        glm::dquat mountRotationQuat = { 1.0, 0.0, 0.0, 0.0 };    ///< Mounting rotation quaternion in body coordinates.
        // Legacy sidecar fields (migrated to canonical densities on load;
        // density = legacy stddev because std = density*sqrt(rate)).
        double gyroNoiseStdDevRadS = 0.0;
        double gyroBiasRandomWalkRadS2 = 0.0;
        double accelNoiseStdDevMS2 = 0.0;
        // Canonical parameters (Sensor Noise Plan v1).
        double gyroWhiteNoiseDensity = 0.0;      ///< rad/s/sqrt(Hz)
        double gyroBiasInstability = 0.0;        ///< rad/s, Gauss-Markov magnitude
        double gyroBiasCorrelationTimeS = 300.0; ///< s
        double gyroInitialBiasStdDev = 0.0;      ///< rad/s per power cycle
        double gyroScaleFactorErrorPpm = 0.0;
        double accelWhiteNoiseDensity = 0.0;     ///< m/s^2/sqrt(Hz)
        double accelBiasStdDev = 0.0;            ///< m/s^2 per axis
        double accelScaleFactorErrorPpm = 0.0;
        double noiseScale = 1.0;                 ///< 0..2 robustness multiplier
        double sampleRateHz = 200.0;             ///< modeled device update rate
        uint32_t robotSlot = 0;
        std::string sensorName = "imu";
        uint64_t randomSeed = 1337;
        bool enableNoise = true;
    };

    /**
     * @class IMUSensorModel
     * @brief Simulates 3-axis gyroscope with Gauss-Markov drift and 3-axis accelerometer measuring specific force in WPILib NWU.
     */
    class IMUSensorModel
    {
    public:
        /**
         * @brief Constructs an IMU transducer model.
         * @param config Configuration parameters and noise characteristics.
         */
        explicit IMUSensorModel(const IMUConfig& config = IMUConfig{});

        /**
         * @brief Advances IMU simulation across timestep dt.
         * @param trueAngularVelocityNWU True spatial angular velocity in chassis body NWU frame (rad/s).
         * @param cgWorldAccelerationNWU True linear acceleration of chassis center of mass in world NWU frame (m/s^2).
         * @param chassisOrientationNWU Orientation quaternion of chassis body relative to world NWU frame.
         * @param dt Timestep duration in seconds.
         */
        void Update(const glm::dvec3& trueAngularVelocityNWU,
            const glm::dvec3& cgWorldAccelerationNWU,
            const glm::dquat& chassisOrientationNWU,
            double dt);

        /**
         * @brief Resets integrated yaw, pitch, roll, orientation, and bias states.
         * @param initialOrientation Optional starting orientation quaternion.
         * @param rezeroYaw When true, resets continuous yaw readout to 0.0 at initialOrientation.
         */
        void Reset(const glm::dquat& initialOrientation = glm::dquat(1.0, 0.0, 0.0, 0.0), bool rezeroYaw = false);

        const IMUConfig& Config() const { return config; }

        /** Engine-wide sensor-noise toggle (Block 8C environment).
         *  Enabling with all-zero sidecar noise parameters fills
         *  labeled preset defaults (not measured values) so the
         *  toggle is never a silent no-op; disabling zeroes the
         *  stochastic terms for deterministic runs. Seed makes
         *  noise reproducible across workers/speeds. */
        void SetNoiseEnabled(bool enabled, uint64_t seed, double scale = 1.0);
        void PowerCycle(); ///< redraw initial bias (real device behavior)
        glm::dvec3 GetGyroBiasRadPerSec() const { return gyroBias; }
        double GetHeadingErrorRad() const { return headingErrorRad; }

        // Gyroscope Accessors (WPILib NWU Standard)
        double GetYawRad() const;
        double GetPitchRad() const;
        double GetRollRad() const;
        double GetYawRateRadPerSec() const;
        glm::dvec3 GetAngularVelocityRadPerSec() const;
        glm::dquat GetOrientationQuat() const;

        // Accelerometer Accessors (Specific Force in NWU)
        glm::dvec3 GetSpecificForceMetersPerSec2() const;

    private:
        IMUConfig config;

        // Kinematic State
        glm::dquat orientationQuat = { 1.0, 0.0, 0.0, 0.0 };
        double continuousYawRad = 0.0;
        double pitchRad = 0.0;
        double rollRad = 0.0;

        glm::dvec3 measuredAngularVelocity = { 0.0, 0.0, 0.0 };
        glm::dvec3 measuredSpecificForce = { 0.0, 0.0, 9.80665 }; // +1g Z upward at rest

        glm::dvec3 previousAngularVelocity = { 0.0, 0.0, 0.0 };
        bool hasPreviousAngularVelocity = false;
        double previousOrientationYawRad = 0.0;
        bool hasPreviousOrientationYaw = false;

        glm::dvec3 gyroBias = { 0.0, 0.0, 0.0 };
        glm::dvec3 accelBias = { 0.0, 0.0, 0.0 };
        glm::dquat errorQuat = { 1.0, 0.0, 0.0, 0.0 }; ///< integrated noise/bias orientation error
        double headingErrorRad = 0.0;
        double simTimeS = 0.0;
        uint64_t powerCycleCount = 0;
        bool biasDrawn = false;
        double Gauss(uint32_t channel, uint64_t sampleIndex) const;
        void DrawInitialBias();
    };
}