#include "Robot/Sensors/NoiseStream.h"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace FRCBananaSim::Robot::Sensors
{
    uint64_t NoiseStream::Hash64(uint64_t x)
    {
        x += 0x9e3779b97f4a7c15ULL;
        x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
        x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
        return x ^ (x >> 31);
    }
    uint64_t NoiseStream::StableId(const std::string& name)
    {
        uint64_t h = 1469598103934665603ULL; // FNV-1a
        for (unsigned char c : name) { h ^= c; h *= 1099511628211ULL; }
        return h;
    }
    static uint64_t Key(uint64_t seed, uint32_t slot, uint64_t id,
                        uint32_t ch, uint64_t idx, uint64_t salt)
    {
        uint64_t h = NoiseStream::Hash64(seed ^ salt);
        h = NoiseStream::Hash64(h ^ (uint64_t(slot) + 0x9e3779b97f4a7c15ULL));
        h = NoiseStream::Hash64(h ^ id);
        h = NoiseStream::Hash64(h ^ (uint64_t(ch) * 0xbf58476d1ce4e5b9ULL));
        h = NoiseStream::Hash64(h ^ idx);
        return h;
    }
    double NoiseStream::Uniform01(uint64_t seed, uint32_t slot, uint64_t id,
                                  uint32_t ch, uint64_t idx)
    {
        uint64_t h = Key(seed, slot, id, ch, idx, 0xA0761D6478BD642FULL);
        return double(h >> 11) * (1.0 / 9007199254740992.0); // [0,1)
    }
    double NoiseStream::Gaussian(uint64_t seed, uint32_t slot, uint64_t id,
                                 uint32_t ch, uint64_t idx)
    {
        double u1 = std::max(1e-12, Uniform01(seed, slot, id, ch, idx));
        uint64_t h = Key(seed, slot, id, ch, idx, 0xE7037ED1A0B428DBULL);
        double u2 = double(h >> 11) * (1.0 / 9007199254740992.0);
        return std::sqrt(-2.0 * std::log(u1)) *
               std::cos(2.0 * std::numbers::pi * u2);
    }
}
