
#pragma once
#include <string>
namespace FRCBananaSim::Field {
class ScoringEngine;
// Optional per-season hook beyond rule primitives (tiebreakers, RP).
struct IGameRulesHook {
    virtual ~IGameRulesHook()=default;
    virtual std::string GameRulesId() const=0;
    // Return "Blue", "Red", or "" for no override of auto winner.
    virtual std::string AutoWinnerOverride(const ScoringEngine&) const { return ""; }
};
}
