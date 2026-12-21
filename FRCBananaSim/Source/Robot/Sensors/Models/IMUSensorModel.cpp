/**
 * @file IMUSensorModel.cpp
 * @brief Implementation of 6-axis IMU gyroscope bias drift and specific force lever-arm dynamics.
 */

#include "Robot/Sensors/Models/IMUSensorModel.h"
#include "Robot/Sensors/NoiseStream.h"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace FRCBananaSim::Robot::Sensors::Models
{
    IMUSensorModel::IMUSensorModel(const IMUConfig& cfg) : config(cfg)
    {
        // Canonicalize legacy fields.
        if (config.gyroWhiteNoiseDensity <= 0) config.gyroWhiteNoiseDensity = config.gyroNoiseStdDevRadS;
        if (config.accelWhiteNoiseDensity <= 0) config.accelWhiteNoiseDensity = config.accelNoiseStdDevMS2;
        DrawInitialBias();
    }
    double IMUSensorModel::Gauss(uint32_t ch, uint64_t idx) const
    {
        return NoiseStream::Gaussian(config.randomSeed, config.robotSlot,
            NoiseStream::StableId(config.sensorName), ch, idx);
    }
    void IMUSensorModel::DrawInitialBias()
    {
        biasDrawn = true;
        if (!config.enableNoise) { gyroBias = glm::dvec3(0.0); accelBias = glm::dvec3(0.0); return; }
        double sc = config.noiseScale;
        gyroBias = glm::dvec3(
            sc * config.gyroInitialBiasStdDev * Gauss(100, powerCycleCount),
            sc * config.gyroInitialBiasStdDev * Gauss(101, powerCycleCount),
            sc * config.gyroInitialBiasStdDev * Gauss(102, powerCycleCount));
        accelBias = glm::dvec3(
            sc * config.accelBiasStdDev * Gauss(110, powerCycleCount),
            sc * config.accelBiasStdDev * Gauss(111, powerCycleCount),
            sc * config.accelBiasStdDev * Gauss(112, powerCycleCount));
    }
    void IMUSensorModel::PowerCycle() { ++powerCycleCount; errorQuat = glm::dquat(1,0,0,0); DrawInitialBias(); }
    void IMUSensorModel::SetNoiseEnabled(bool enabled, uint64_t seed, double scale)
    {
        config.enableNoise = enabled; config.randomSeed = seed;
        config.noiseScale = std::clamp(scale, 0.0, 2.0);
        if (enabled)
        {
            // Labeled preset priors (not measured) so toggle is never a no-op.
            if (config.gyroWhiteNoiseDensity <= 0) config.gyroWhiteNoiseDensity = 0.001;
            if (config.gyroBiasInstability <= 0 && config.gyroBiasRandomWalkRadS2 <= 0)
                config.gyroBiasInstability = 0.0001;
            if (config.accelWhiteNoiseDensity <= 0) config.accelWhiteNoiseDensity = 0.01;
        }
        errorQuat = glm::dquat(1,0,0,0); simTimeS = 0.0; DrawInitialBias();
    }

    void IMUSensorModel::Update(const glm::dvec3& trueAngularVelocityNWU,
        const glm::dvec3& cgWorldAccelerationNWU,
        const glm::dquat& chassisOrientationNWU,
        double dt)
    {
        if (dt <= 1e-7)
        {
            return;
        }

        // 1. Angular Acceleration Evaluation (Finite Difference)
        glm::dvec3 angularAcceleration(0.0);
        if (hasPreviousAngularVelocity)
        {
            angularAcceleration = (trueAngularVelocityNWU - previousAngularVelocity) / dt;
        }
        previousAngularVelocity = trueAngularVelocityNWU;
        hasPreviousAngularVelocity = true;

        // 2. Gyro bias (Gauss-Markov OU) + white noise, counter-based.
        simTimeS += dt;
        const uint64_t sampleIndex = static_cast<uint64_t>(
            simTimeS * std::max(1.0, config.sampleRateHz));
        const double sc = config.enableNoise ? config.noiseScale : 0.0;
        if (sc > 0)
        {
            double tau = std::max(1.0, config.gyroBiasCorrelationTimeS);
            double decay = std::exp(-dt / tau);
            double sigma;
            if (config.gyroBiasInstability > 0)
                sigma = sc * config.gyroBiasInstability * std::sqrt(std::max(0.0, 1.0 - decay*decay));
            else
                sigma = sc * config.gyroBiasRandomWalkRadS2 * std::sqrt(dt);
            if (sigma > 0)
            {
                gyroBias.x = decay*gyroBias.x + sigma*Gauss(10, sampleIndex);
                gyroBias.y = decay*gyroBias.y + sigma*Gauss(11, sampleIndex);
                gyroBias.z = decay*gyroBias.z + sigma*Gauss(12, sampleIndex);
            }
        }
        glm::dvec3 gyroNoise(0.0);
        if (sc > 0 && config.gyroWhiteNoiseDensity > 0)
        {
            double stddev = sc * config.gyroWhiteNoiseDensity *
                            std::sqrt(std::max(1.0, config.sampleRateHz));
            gyroNoise = glm::dvec3(stddev*Gauss(0,sampleIndex),
                                   stddev*Gauss(1,sampleIndex),
                                   stddev*Gauss(2,sampleIndex));
        }
        const double scaleErr = 1.0 + sc * config.gyroScaleFactorErrorPpm * 1e-6;
        glm::dvec3 noisyBodyOmega = trueAngularVelocityNWU * scaleErr + gyroBias + gyroNoise;

        // Transform angular velocity from body frame to sensor mounting frame
        glm::dmat3 mountRotInv = glm::transpose(glm::mat3_cast(config.mountRotationQuat));
        measuredAngularVelocity = mountRotInv * noisyBodyOmega;

        // 3. Yaw anchored to true chassis orientation, unwrapped for
        // continuity. Open-loop integration of angular velocity diverges
        // permanently from plant heading whenever the kinematic chassis
        // body and the swerve plant disagree (settle spin, contact torque,
        // velocity handoff), which field-centric control then chases. The
        // orientation passed in is ground truth (SensorSystem feeds the
        // swerve plant orientation when a drivetrain is present); gyro
        // rate/noise above still model the transducer output.
        // Sensor-frame orientation: yaw/pitch/roll, rates, and accel all
        // describe the same mounted sensor, so the mount rotation applies
        // here exactly as it does to rates/accel above/below.
        // Reported heading integrates noisy rate via error quaternion:
        // bias/noise/scale error accumulate as real heading drift.
        // Noise off => error identity => identical to true orientation.
        if (sc > 0)
        {
            glm::dvec3 errRate = gyroBias + gyroNoise +
                trueAngularVelocityNWU * (scaleErr - 1.0);
            glm::dquat omegaQ(0.0, errRate.x, errRate.y, errRate.z);
            glm::dquat dq = errorQuat * omegaQ;
            errorQuat = glm::normalize(glm::dquat(
                errorQuat.w + 0.5*dt*dq.w, errorQuat.x + 0.5*dt*dq.x,
                errorQuat.y + 0.5*dt*dq.y, errorQuat.z + 0.5*dt*dq.z));
        }
        orientationQuat = glm::normalize(chassisOrientationNWU * config.mountRotationQuat * errorQuat);
        {
            glm::dmat3 eMat = glm::mat3_cast(errorQuat);
            headingErrorRad = std::atan2(eMat[0][1], eMat[0][0]);
        }
        {
            glm::dmat3 oMat = glm::mat3_cast(orientationQuat);
            const double orientationYawRad = std::atan2(oMat[0][1], oMat[0][0]);
            if (hasPreviousOrientationYaw)
            {
                double deltaYaw = orientationYawRad - previousOrientationYawRad;
                deltaYaw = std::atan2(std::sin(deltaYaw), std::cos(deltaYaw));
                continuousYawRad += deltaYaw;
            }
            else
            {
                continuousYawRad = orientationYawRad;
                hasPreviousOrientationYaw = true;
            }
            previousOrientationYawRad = orientationYawRad;
        }

        // Extract continuous Euler angles (Yaw, Pitch, Roll)
        glm::dmat3 rMat = glm::mat3_cast(orientationQuat);
        pitchRad = std::asin(std::clamp(-rMat[0][2], -1.0, 1.0));
        rollRad = std::atan2(rMat[1][2], rMat[2][2]);

        // 4. Accelerometer Specific Force Calculation
        // World gravity vector in NWU (+Z is Up): g = (0, 0, -9.80665 m/s^2)
        const glm::dvec3 worldGravity(0.0, 0.0, -9.80665);

        // Specific force at CG in world frame: a_spec_world = a_CG - g_world
        glm::dvec3 specForceWorld = cgWorldAccelerationNWU - worldGravity;

        // Rotate into chassis body frame: a_spec_body = R_world_to_body * a_spec_world
        glm::dmat3 chassisRotInv = glm::transpose(glm::mat3_cast(chassisOrientationNWU));
        glm::dvec3 specForceBodyCG = chassisRotInv * specForceWorld;

        // Lever-arm tangential acceleration: a_tan = alpha x r
        glm::dvec3 aTangential = glm::cross(angularAcceleration, config.mountOffsetM);

        // Lever-arm centripetal acceleration: a_cent = omega x (omega x r)
        glm::dvec3 aCentripetal = glm::cross(trueAngularVelocityNWU,
            glm::cross(trueAngularVelocityNWU, config.mountOffsetM));

        glm::dvec3 totalBodySpecificForce = specForceBodyCG + aTangential + aCentripetal;

        // Transform into IMU mounting frame
        glm::dvec3 mountSpecificForce = mountRotInv * totalBodySpecificForce;

        // Accelerometer white noise injection
        mountSpecificForce *= (1.0 + sc * config.accelScaleFactorErrorPpm * 1e-6);
        mountSpecificForce += accelBias;
        if (sc > 0 && config.accelWhiteNoiseDensity > 0)
        {
            double stddev = sc * config.accelWhiteNoiseDensity *
                            std::sqrt(std::max(1.0, config.sampleRateHz));
            mountSpecificForce.x += stddev * Gauss(20, sampleIndex);
            mountSpecificForce.y += stddev * Gauss(21, sampleIndex);
            mountSpecificForce.z += stddev * Gauss(22, sampleIndex);
        }

        measuredSpecificForce = mountSpecificForce;
    }

    void IMUSensorModel::Reset(const glm::dquat& initialOrientation, bool rezeroYaw)
    {
        // initialOrientation is the chassis orientation; store sensor frame.
        orientationQuat = glm::normalize(initialOrientation * config.mountRotationQuat);
        glm::dmat3 rMat = glm::mat3_cast(orientationQuat);
        const double orientationYawRad = std::atan2(rMat[0][1], rMat[0][0]);
        continuousYawRad = rezeroYaw ? 0.0 : orientationYawRad;
        pitchRad = std::asin(std::clamp(-rMat[0][2], -1.0, 1.0));
        rollRad = std::atan2(rMat[1][2], rMat[2][2]);
        measuredAngularVelocity = glm::dvec3(0.0);
        measuredSpecificForce = glm::dvec3(0.0, 0.0, 9.80665);
        previousAngularVelocity = glm::dvec3(0.0);
        hasPreviousAngularVelocity = false;
        previousOrientationYawRad = orientationYawRad;
        hasPreviousOrientationYaw = true;
        if (rezeroYaw) { errorQuat = glm::dquat(1,0,0,0); headingErrorRad = 0.0; }
        // Bias persists across re-zero (real device); PowerCycle redraws.
    }

    double IMUSensorModel::GetYawRad() const { return continuousYawRad; }
    double IMUSensorModel::GetPitchRad() const { return pitchRad; }
    double IMUSensorModel::GetRollRad() const { return rollRad; }
    double IMUSensorModel::GetYawRateRadPerSec() const { return measuredAngularVelocity.z; }
    glm::dvec3 IMUSensorModel::GetAngularVelocityRadPerSec() const { return measuredAngularVelocity; }
    glm::dquat IMUSensorModel::GetOrientationQuat() const { return orientationQuat; }
    glm::dvec3 IMUSensorModel::GetSpecificForceMetersPerSec2() const { return measuredSpecificForce; }
}