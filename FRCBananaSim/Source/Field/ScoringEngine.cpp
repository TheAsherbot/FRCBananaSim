
#include "Field/ScoringEngine.h"
#include <cmath>
namespace FRCBananaSim::Field {
bool ScoringEngine::InsideZone(const ScoringZone& z, glm::dvec3 p){
    // Local frame: rotate point by -yaw around Z up.
    double dx=p.x-z.centerM.x, dy=p.y-z.centerM.y, dz=p.z-z.centerM.z;
    double yaw=z.yawDeg*3.141592653589793/180.0;
    double c=std::cos(yaw), sn=std::sin(yaw);
    double lx=c*dx+sn*dy, ly=-sn*dx+c*dy;
    glm::dvec3 h=z.halfExtentsM;
    if (z.shape=="Cylinder") {
        double r=z.radiusM>0?z.radiusM:std::max(h.x,h.y);
        double hh=z.halfHeightM>0?z.halfHeightM:h.z;
        return lx*lx+ly*ly<=r*r && std::abs(dz)<=hh;
    }
    if (z.shape=="Sphere") {
        double r=z.radiusM>0?z.radiusM:h.x;
        return dx*dx+dy*dy+dz*dz<=r*r;
    }
    if (std::abs(lx)>h.x||std::abs(ly)>h.y) return false;
    if (z.shape=="Wedge"||z.shape=="Ramp") {
        // High edge local +X (full height), slope to zero height
        // at local -X; bottom is flat at center.z-half.z.
        double top=h.z*(h.x>0?(lx/h.x):0.0); // dz ceiling: -h.z..+h.z
        return dz>=-h.z && dz<=top;
    }
    return std::abs(dz)<=h.z; // Box / Cube
}
const TimelineSegment* ScoringEngine::SegmentAt(double t) const {
    for (auto& s: manifest_.matchTiming.segments) if (t>=s.startS && t<s.endS) return &s;
    return nullptr;
}
std::string ScoringEngine::AutoWinner() const {
    if (hook_) { auto o=hook_->AutoWinnerOverride(*this); if(!o.empty()) return o; }
    if (autoBlue_>autoRed_) return "Blue";
    if (autoRed_>autoBlue_) return "Red";
    return "Blue"; // seeded tiebreak: deterministic
}
bool ScoringEngine::ZoneActive(const ScoringZone& z, double t) const {
    if (mode_==Mode::Practice || !z.gatedByTimeline) return true;
    const auto* seg=SegmentAt(t); if(!seg) return false;
    if (!seg->zoneTypeFilter.empty()&&
        seg->zoneTypeFilter!=z.type) return true;
    const std::string& a=seg->activeAlliance;
    if (a=="Both") return true;
    if (a=="None") return false;
    if (a=="Blue"||a=="Red") return z.alliance==a;
    std::string winner=AutoWinner();
    if (a=="AutoWinner") return z.alliance==winner;
    if (a=="AutoLoser") return z.alliance!=winner;
    return true;
}
std::vector<ScoreEvent> ScoringEngine::Update(double timeS,double matchTimeS,bool dsAuto,
    std::vector<PieceState>& pieces,const std::vector<RobotState>& robots,bool phaseEnding){
    std::vector<ScoreEvent> scored;
    const auto* seg = mode_==Mode::Match ? SegmentAt(matchTimeS) : nullptr;
    std::string phase = seg?seg->phase:(dsAuto?"Auto":"Teleop");
    auto pointsFor=[&](const ScoringZone& z){
        if (phase=="Auto"||phase=="AutoGrace") return z.pointsAuto;
        if (phase=="Endgame") return z.pointsEndgame;
        return z.pointsTeleop; };
    auto award=[&](const ScoringZone& z,int pieceId){
        int pts=pointsFor(z);
        if (seg&&z.gatedByTimeline&&
            (seg->zoneTypeFilter.empty()||
             seg->zoneTypeFilter==z.type))
            pts=(int)std::lround(pts*seg->pointsMultiplier);
        if(pts==0) return;
        ScoreEvent ev{timeS,z.id,z.alliance,phase,pts,pieceId};
        events_.push_back(ev); scored.push_back(ev); zonePoints_[z.id]+=pts;
        if (z.alliance=="Blue"){ blue_+=pts; if(phase=="Auto") autoBlue_+=pts; }
        else if (z.alliance=="Red"){ red_+=pts; if(phase=="Auto") autoRed_+=pts; }
    };
    for (auto& z: manifest_.scoringZones) {
        if (!ZoneActive(z,matchTimeS)) continue;
        if (z.type=="PieceEntersZone") {
            for (auto& p: pieces) {
                if (!p.active || !InsideZone(z,p.pos) || InsideZone(z,p.prevPos)) continue;
                if (z.requireEntryDirection) {
                    glm::dvec3 d=p.pos-p.prevPos;
                    double dot=d.x*z.entryPlaneNormal.x+d.y*z.entryPlaneNormal.y+d.z*z.entryPlaneNormal.z;
                    if (dot<=0) continue;
                }
                auto key=std::make_pair(p.id,z.id);
                if (cooldowns_.count(key) && timeS-cooldowns_[key]<z.cooldownS) continue;
                cooldowns_[key]=timeS; award(z,p.id);
                if (z.onScorePieceAction=="Despawn") p.active=false;
                else if (z.onScorePieceAction=="TeleportToExit"){ p.pos=z.exitPositionM; p.prevPos=z.exitPositionM; }
            }
        } else { // RobotInZone
            if (z.evalAtEndOfPhase && !phaseEnding && mode_==Mode::Match) continue;
            for (auto& r: robots) {
                if (r.alliance!=z.alliance) continue;
                bool in=InsideZone(z,r.center) && r.lowestZ>=z.minRobotZHeightM;
                std::string key=z.id+":"+r.alliance;
                if (in && !robotZoneLatched_[key]) award(z,-1);
                robotZoneLatched_[key]=in;
            }
        }
    }
    return scored;
}
}
