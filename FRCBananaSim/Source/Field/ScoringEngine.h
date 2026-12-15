
#pragma once
#include "Field/FieldSchema.h"
#include "Field/GameRules.h"
#include <glm/vec3.hpp>
#include <map>
#include <memory>
#include <string>
#include <vector>
namespace FRCBananaSim::Field {
struct PieceState { int id=0; glm::dvec3 pos{0,0,0}, prevPos{0,0,0}; bool active=true; };
struct RobotState { std::string alliance; glm::dvec3 center{0,0,0}; double lowestZ=0; };
struct ScoreEvent { double timeS=0; std::string zoneId, alliance, phase; int points=0, pieceId=-1; };
enum class Mode { Practice, Match };
class ScoringEngine {
public:
    explicit ScoringEngine(const FieldManifest& m): manifest_(m) {}
    void SetMode(Mode m){ mode_=m; }
    void SetHook(std::shared_ptr<IGameRulesHook> h){ hook_=std::move(h); }
    void ClearScore(){ blue_=red_=0; events_.clear(); zonePoints_.clear(); cooldowns_.clear(); autoBlue_=autoRed_=0; }
    int BlueScore() const { return blue_; } int RedScore() const { return red_; }
    const std::vector<ScoreEvent>& Events() const { return events_; }
    const std::map<std::string,int>& ZonePoints() const { return zonePoints_; }
    std::string AutoWinner() const;
    bool ZoneActive(const ScoringZone& z, double matchTimeS) const;
    // Seconds until this zone next deactivates (inf if it
    // never does / Practice / ungated). Drives indicator
    // flash-before-shift-end.
    double SecondsUntilZoneInactive(const ScoringZone& z,
                                    double matchTimeS) const;
    // Indicator light state at match time: lit while its
    // bound zone is active; flashing (square wave at
    // flashHz) during the last flashLastS seconds before
    // deactivation. Unbound (empty zoneId) = always lit.
    bool IndicatorLit(const IndicatorLight& o,
                      double matchTimeS) const;
    // Product of pointsMultiplier over all overlapping
    // segments covering t that apply to this zone.
    double PointsMultiplierAt(const ScoringZone& z,
                              double t) const;
    const TimelineSegment* SegmentAt(double t) const;
    // Evaluate one tick. dsAuto used in Practice for point values.
    // Returns events scored this tick; piece actions applied to pieces.
    std::vector<ScoreEvent> Update(double timeS, double matchTimeS, bool dsAuto,
        std::vector<PieceState>& pieces, const std::vector<RobotState>& robots, bool phaseEnding=false);
    static bool InsideZone(const ScoringZone& z, glm::dvec3 p);
private:
    FieldManifest manifest_; Mode mode_=Mode::Practice;
    std::shared_ptr<IGameRulesHook> hook_;
    int blue_=0, red_=0, autoBlue_=0, autoRed_=0;
    std::vector<ScoreEvent> events_;
    std::map<std::string,int> zonePoints_;
    std::map<std::pair<int,std::string>,double> cooldowns_;
    std::map<std::string,bool> robotZoneLatched_;
};
}
