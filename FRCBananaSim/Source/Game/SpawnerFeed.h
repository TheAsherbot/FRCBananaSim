#pragma once
#include <cmath>
namespace FRCBananaSim::Game
{
    // Human-player outpost feed. The field pack's piece spawners hold
    // starting stock (24 per side in Block_Field) released by named
    // events, but nothing in any app ever fired those events, so the
    // stock could never reach the field. In the game the human player
    // feeds ONLY on request: F (or controller X) releases one ball.
    // No auto cadence -- balls raining out of the depot on a timer
    // read as an endless spawner; stock is finite (startingStock)
    // and PieceManager stops releasing at zero.
    class SpawnerFeed
    {
    public:
        // Chute exit speed along the spawner's yaw/pitch (m/s).
        // Estimate: enough to roll down the outpost chute into the
        // field without launching the ball across it.
        double exitSpeedMpsEstimate = 1.5;

        void Reset() { m_sinceFeedS = kManualCooldownS; }

        // Call once per plant step. Returns true on the step a ball
        // should be released: manual request only, never on a timer.
        bool Update(double dt, bool playing, bool manualFeed)
        {
            if (!playing || dt <= 0.0) return false;
            m_sinceFeedS += dt;
            if (manualFeed && m_sinceFeedS >= kManualCooldownS)
            {
                m_sinceFeedS = 0.0;
                return true;
            }
            return false;
        }

    private:
        // Manual feeds still respect a short cooldown after the last
        // release so one press (or a held key) releases one ball,
        // not the whole stock. The first press always fires.
        static constexpr double kManualCooldownS = 0.5;
        double m_sinceFeedS = kManualCooldownS;
    };

    struct FeedVelocity { double x = 0.0, y = 0.0, z = 0.0; };

    // Release velocity in field NWU from a spawner's yaw/pitch.
    // Spawner convention (PieceManager): yaw around +Z, pitch raises
    // +X, so the blue outpost (yaw 0, pitch -15) releases toward +X
    // and down its chute.
    inline FeedVelocity SpawnerFeedVelocity(double yawDeg, double pitchDeg,
                                            double speedMps)
    {
        constexpr double kDeg = 3.14159265358979323846 / 180.0;
        const double yaw = yawDeg * kDeg;
        const double pitch = pitchDeg * kDeg;
        return { speedMps * std::cos(pitch) * std::cos(yaw),
                 speedMps * std::cos(pitch) * std::sin(yaw),
                 speedMps * std::sin(pitch) };
    }
}
