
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
    // Segments may overlap (e.g. a multiplier window on
    // top of a shift): every applicable covering segment
    // must allow this alliance.
    bool anyCovering=false, anyApplicable=false;
    for (auto& seg: manifest_.matchTiming.segments) {
        if (t<seg.startS||t>=seg.endS) continue;
        anyCovering=true;
        if (!seg.zoneTypeFilter.empty()&&
            seg.zoneTypeFilter!=z.type) continue;
        anyApplicable=true;
        const std::string& a=seg.activeAlliance;
        bool ok = a=="Both" ? true
            : a=="None" ? false
            : (a=="Blue"||a=="Red") ? z.alliance==a
            : a=="AutoWinner" ? z.alliance==AutoWinner()
            : a=="AutoLoser" ? z.alliance!=AutoWinner()
            : true;
        if (!ok) return false;
    }
    if (!anyCovering) return false;
    (void)anyApplicable; // covered only by other-type
    return true;         // segments: not governed, active
}
double ScoringEngine::SecondsUntilZoneInactive(
        const ScoringZone& z, double t) const {
    if (mode_==Mode::Practice || !z.gatedByTimeline)
        return 1e30;
    if (!ZoneActive(z,t)) return 0.0;
    double best=1e30;
    for (auto& seg: manifest_.matchTiming.segments) {
        for (double edge: {seg.startS, seg.endS}) {
            if (edge>t && edge-t<best && !ZoneActive(z,edge))
                best=edge-t;
        }
    }
    return best;
}
bool ScoringEngine::IndicatorLit(const IndicatorLight& o,
                                 double t) const {
    if (!o.enabled) return false;
    if (!o.segmentNames.empty()) {
        // Timeframe mode: lit during any selected segment
        // (Practice = lit), flashing in the last seconds
        // of whichever selected segment is ending.
        if (mode_==Mode::Practice) return true;
        bool inAny=false;
        for (auto& seg: manifest_.matchTiming.segments) {
            bool selected=false;
            for (auto& sn: o.segmentNames)
                if (sn==seg.name) selected=true;
            if (!selected) continue;
            if (t<seg.startS||t>=seg.endS) continue;
            inAny=true;
            if (o.flashLastS>0 && o.flashHz>0 &&
                seg.endS-t<=o.flashLastS) {
                double phase=t*o.flashHz;
                return (phase-std::floor(phase))<0.5;
            }
        }
        return inAny;
    }
    if (o.zoneId.empty()) return true;
    const ScoringZone* zone=nullptr;
    for (auto& z: manifest_.scoringZones)
        if (z.id==o.zoneId) zone=&z;
    if (!zone) return false;
    if (!ZoneActive(*zone,t)) return false;
    if (o.flashLastS>0 && o.flashHz>0 &&
        SecondsUntilZoneInactive(*zone,t)<=o.flashLastS) {
        double phase=t*o.flashHz;
        return (phase-std::floor(phase))<0.5;
    }
    return true;
}
double ScoringEngine::PointsMultiplierAt(
        const ScoringZone& z, double t) const {
    double mult=1.0;
    for (auto& seg: manifest_.matchTiming.segments) {
        if (t<seg.startS||t>=seg.endS) continue;
        if (!seg.zoneTypeFilter.empty()&&
            seg.zoneTypeFilter!=z.type) continue;
        mult*=seg.pointsMultiplier;
    }
    return mult;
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
        if (mode_==Mode::Match&&z.gatedByTimeline)
            pts=(int)std::lround(pts*
                PointsMultiplierAt(z,matchTimeS));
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
