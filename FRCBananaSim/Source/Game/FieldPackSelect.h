#pragma once
#include <vector>
namespace FRCBananaSim::Game
{
    // Zero-setup field pack choice. The game used to load packs[0] of
    // an unsorted directory listing, so whether the bump/depot existed
    // at all depended on filesystem order when a stub pack (few
    // colliders, no spawners/grids, missing visual) sat next to the
    // real match pack. An explicit selection (BANANASIM_FIELD /
    // banana_sim.cfg field=, via Field::DiscoverFieldPack) always
    // wins; with none configured, load the most complete pack.
    struct PackCompleteness
    {
        int colliders = 0;
        int spawners = 0;
        int spawnGrids = 0;
        int scoringZones = 0;
        int timelineSegments = 0;
        bool hasVisualGlb = false;
        bool hasAprilTags = false;
    };

    inline int PackCompletenessScore(const PackCompleteness& p)
    {
        // Weighted so a playable match pack (field geometry, balls to
        // intake, scoring, timeline, visuals) always outranks a stub,
        // without naming any specific pack.
        return p.colliders
             + 10 * p.spawners
             + 10 * p.spawnGrids
             + 5 * p.scoringZones
             + 2 * p.timelineSegments
             + (p.hasVisualGlb ? 25 : 0)
             + (p.hasAprilTags ? 10 : 0);
    }

    // Index of the most complete pack, or -1 when there are none.
    // Ties keep the earliest index (callers pass the sorted pack list,
    // so the choice is deterministic).
    inline int ChooseBestPackIndex(
        const std::vector<PackCompleteness>& packs)
    {
        int best = -1;
        int bestScore = 0;
        for (int i = 0; i < static_cast<int>(packs.size()); ++i)
        {
            const int score = PackCompletenessScore(packs[i]);
            if (best < 0 || score > bestScore)
            {
                best = i;
                bestScore = score;
            }
        }
        return best;
    }
}
