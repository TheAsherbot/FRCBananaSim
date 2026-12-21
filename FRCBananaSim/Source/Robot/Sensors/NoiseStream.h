#pragma once
#include <cstdint>
#include <string>
namespace FRCBananaSim::Robot::Sensors
{
    // Counter-based deterministic noise: pure function of
    // (seed, robotSlot, sensorStableId, channel, sampleIndex).
    // splitmix64 hashing + Box-Muller Gaussian. Immune to thread
    // scheduling, call order, sim speed, and other sensors.
    struct NoiseStream
    {
        static uint64_t Hash64(uint64_t x);
        static uint64_t StableId(const std::string& name);
        static double Uniform01(uint64_t seed, uint32_t slot, uint64_t sensorId,
                                uint32_t channel, uint64_t sampleIndex);
        static double Gaussian(uint64_t seed, uint32_t slot, uint64_t sensorId,
                               uint32_t channel, uint64_t sampleIndex);
    };
}
