/**
 * @file DrivetrainLogger.h
 * @brief High-throughput pre-allocated ring buffer and CSV exporter for drivetrain calibration and telemetry matching.
 */

#pragma once

#include "Control/SimControlBoundary.h"
#include "Physics/ContactDiagnostics.h"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace FRCBananaSim::Telemetry
{
    /**
     * @struct DrivetrainLogSample
     * @brief High-fidelity snapshot of robot motion, electromechanics, and contact patch dynamics at a single timestep.
     */
    struct DrivetrainLogSample
    {
        double timestamp = 0.0;                 ///< Elapsed simulation time (s).
        double commandedVoltage = 0.0;          ///< Mean commanded drive demand.
        double batteryVoltage = 12.60;          ///< Post-sag terminal voltage (V).
        double totalBusCurrent = 0.0;           ///< Total electrical current draw (A).
        bool dsEnabled = false;                 ///< DriverStation enabled state.
        bool dsAutonomous = false;              ///< DriverStation autonomous state.
        bool dsTest = false;                    ///< DriverStation test state.
        int ballCount = 0;                      ///< Active floor balls in the scene.

        double chassisSpeed = 0.0;              ///< Ground-plane linear speed (m/s).
        double chassisElevation = 0.0;          ///< Engine-frame vertical position (m).
        double chassisEngineXM = 0.0;           ///< Engine-frame chassis X position (m).
        double chassisEngineYM = 0.0;           ///< Engine-frame chassis Y position (m).
        double chassisEngineZM = 0.0;           ///< Engine-frame chassis Z position (m).
        double chassisVelocityNwuXMps = 0.0;    ///< NWU chassis velocity X, forward (m/s).
        double chassisVelocityNwuYMps = 0.0;    ///< NWU chassis velocity Y, left (m/s).
        double chassisVelocityNwuZMps = 0.0;    ///< NWU chassis velocity Z, up (m/s).
        double gyroYawDeg = 0.0;                ///< IMU yaw angle (deg).
        double gyroPitchDeg = 0.0;              ///< IMU pitch angle (deg).
        double gyroRollDeg = 0.0;               ///< IMU roll angle (deg).
        double gyroYawRateDegS = 0.0;           ///< IMU yaw angular rate (deg/s).

        std::array<double, 4> steerAnglesDeg = { 0.0 };          ///< Steer azimuth angles for modules FL, FR, BL, BR (deg).
        std::array<double, 4> steerVelocitiesDegS = { 0.0 };     ///< Steer azimuth rates for modules FL, FR, BL, BR (deg/s).
        std::array<double, 4> steerCommandDemands = { 0.0 };     ///< Steer command demands for modules FL, FR, BL, BR.
        std::array<int, 4> steerCommandModes = { 0 };            ///< Steer MotorControlMode values for modules FL, FR, BL, BR.
        std::array<double, 4> driveCommandDemands = { 0.0 };     ///< Drive command demands for modules FL, FR, BL, BR.
        std::array<int, 4> driveCommandModes = { 0 };            ///< Drive MotorControlMode values for modules FL, FR, BL, BR.
        std::array<double, 4> steerRotorPositionsRot = { 0.0 };  ///< Physical steer rotor positions (rot).
        std::array<double, 4> steerRotorVelocitiesRps = { 0.0 }; ///< Physical steer rotor velocities (rps).
        std::array<double, 4> cancoderPositionsRot = { 0.0 };    ///< Physical CANcoder positions (rot).
        std::array<double, 4> cancoderVelocitiesRps = { 0.0 };   ///< Physical CANcoder velocities (rps).
        std::array<double, 4> driveRotorPositionsRot = { 0.0 };  ///< Physical drive rotor positions (rot).
        std::array<double, 4> driveRotorVelocitiesRps = { 0.0 }; ///< Physical drive rotor velocities (rps).
        std::array<double, 4> steerCurrentsA = { 0.0 };          ///< Steer stator currents for modules FL, FR, BL, BR (A).
        std::array<double, 4> wheelVelocitiesRadS = { 0.0 };     ///< Wheel axle angular speeds for modules FL, FR, BL, BR (rad/s).
        std::array<double, 4> driveCurrentsA = { 0.0 };          ///< Drive stator currents for modules FL, FR, BL, BR (A).
        std::array<double, 4> normalForcesN = { 0.0 };           ///< Ground normal reaction loads for modules FL, FR, BL, BR (N).
        std::array<double, 4> slipRatios = { 0.0 };              ///< Tire elliptical slip saturation ratios for modules FL, FR, BL, BR.

        // Contact-force diagnostics for the most recent Jolt step
        // (valid only while recording; see Physics/ContactDiagnostics.h
        // and Docs/ContactDiagnostics.md). Impulse values are estimates.
        Physics::ContactDiag::ContactStepSample contact;
        double plantDeltaLinNwuXMps = 0.0;  ///< Plant final-midpoint lin vel delta (m/s).
        double plantDeltaLinNwuYMps = 0.0;
        double plantDeltaLinNwuZMps = 0.0;
        double plantDeltaAngNwuXRadS = 0.0; ///< Plant final-midpoint ang vel delta (rad/s).
        double plantDeltaAngNwuYRadS = 0.0;
        double plantDeltaAngNwuZRadS = 0.0;
    };

    /**
     * @class DrivetrainLogger
     * @brief Thread-safe, zero-allocation ring buffer recorder with CSV export matching hardware calibration schemas.
     */
    class DrivetrainLogger
    {
    public:
        /// Default minimum interval between recorded samples (200 Hz max).
        /// Calibration captures may lower this via SetMinSampleIntervalS (e.g. 0.001 for 1 kHz).
        static constexpr double kMinSampleIntervalS = 0.005;

        void SetMinSampleIntervalS(double intervalS);
        double GetMinSampleIntervalS() const { return minSampleIntervalS; }

        /**
         * @brief Constructs the drivetrain logger.
         * @param capacity Maximum number of samples pre-allocated in memory (default 60,000 = 5 minutes at 200 Hz).
         */
        explicit DrivetrainLogger(size_t capacity = 60000);

        /**
         * @brief Begins a fresh active recording, clearing any earlier capture.
         */
        void StartRecording();

        /**
         * @brief Stops recording while preserving captured buffer samples.
         */
        void StopRecording();

        /**
         * @brief Checks if logging is currently active.
         * @return True if recording.
         */
        bool IsRecording() const;

        /**
         * @brief Clears all captured samples and resets ring buffer indices.
         */
        void Clear();

        /**
         * @brief Records a sample if logging is active and at least
         * kMinSampleIntervalS has elapsed since the last recorded sample.
         * Zero allocation and real-time safe.
         * @param sample Complete log frame snapshot.
         */
        void RecordSample(const DrivetrainLogSample& sample);

        /**
         * @brief Gets current number of stored samples in buffer.
         * @return Count of valid samples (up to capacity).
         */
        size_t GetSampleCount() const;

        /**
         * @brief Gets pre-allocated buffer capacity.
         * @return Maximum sample capacity.
         */
        size_t GetCapacity() const;

        /**
         * @brief Retrieves sample at logical index [0 .. SampleCount-1], where 0 is the oldest recorded sample.
         * @param logicalIndex Chronological index.
         * @return Const reference to sample.
         */
        const DrivetrainLogSample& GetSample(size_t logicalIndex) const;

        /**
         * @brief Exports all stored samples to a comprehensive multi-column CSV file.
         * @param filepath Destination filesystem path.
         * @return True if samples were written; false (without truncating the destination) when no samples exist.
         */
        bool ExportToCsv(const std::string& filepath) const;

    private:
        std::vector<DrivetrainLogSample> buffer;
        size_t bufferCapacity = 60000;
        size_t writeHead = 0;
        size_t sampleCount = 0;
        bool isActivelyRecording = false;
        bool hasRecordedSample = false;
        double lastRecordedTimestampS = 0.0;
        double minSampleIntervalS = kMinSampleIntervalS;
    };
}