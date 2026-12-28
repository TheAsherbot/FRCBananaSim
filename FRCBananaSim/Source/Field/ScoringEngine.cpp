
#include "Field/ScoringEngine.h"
#include <algorithm>
#include <cmath>
#include <string_view>
namespace FRCBananaSim::Field {
ScoringEngine::ScoringEngine(const FieldManifest& m) : manifest_(m) {
    compiledZones_.reserve(manifest_.scoringZones.size());
    for (const auto& z : manifest_.scoringZones) {
        CompiledZone cz;
        const double yaw = z.yawDeg * 3.141592653589793 / 180.0;
        cz.cosYaw = std::cos(yaw);
        cz.sinYaw = std::sin(yaw);
        const glm::dvec3 h = z.halfExtentsM;
        cz.halfX = h.x;
        cz.halfY = h.y;
        cz.halfZ = h.z;
        if (z.shape == "Cylinder") {
            cz.shape = CompiledZone::ShapeKind::Cylinder;
            const double r = z.radiusM > 0 ? z.radiusM : std::max(h.x, h.y);
            cz.radiusSq = r * r;
            cz.halfHeight = z.halfHeightM > 0 ? z.halfHeightM : h.z;
            cz.boundMaxX = r + 1e-12;
            cz.boundMaxY = r + 1e-12;
            cz.boundHalfZ = cz.halfHeight + 1e-12;
        } else if (z.shape == "Sphere") {
            cz.shape = CompiledZone::ShapeKind::Sphere;
            const double r = z.radiusM > 0 ? z.radiusM : h.x;
            cz.radiusSq = r * r;
            cz.boundMaxX = r + 1e-12;
            cz.boundMaxY = r + 1e-12;
            cz.boundHalfZ = r + 1e-12;
        } else if (z.shape == "Wedge" || z.shape == "Ramp") {
            cz.shape = CompiledZone::ShapeKind::Wedge;
            cz.boundMaxX = std::abs(cz.cosYaw) * h.x + std::abs(cz.sinYaw) * h.y + 1e-12;
            cz.boundMaxY = std::abs(cz.sinYaw) * h.x + std::abs(cz.cosYaw) * h.y + 1e-12;
            cz.boundHalfZ = h.z + 1e-12;
        } else {
            cz.shape = CompiledZone::ShapeKind::Box;
            cz.boundMaxX = std::abs(cz.cosYaw) * h.x + std::abs(cz.sinYaw) * h.y + 1e-12;
            cz.boundMaxY = std::abs(cz.sinYaw) * h.x + std::abs(cz.cosYaw) * h.y + 1e-12;
            cz.boundHalfZ = h.z + 1e-12;
        }
        if (z.type == "PieceEntersZone") {
            cz.type = CompiledZone::TypeKind::PieceEntersZone;
        } else {
            cz.type = CompiledZone::TypeKind::RobotInZone;
            hasRobotZones_ = true;
            cz.robotLatchKey = z.id + ":" + z.alliance;
        }
        if (z.onScorePieceAction == "Despawn") {
            cz.action = CompiledZone::ActionKind::Despawn;
        } else if (z.onScorePieceAction == "TeleportToExit") {
            cz.action = CompiledZone::ActionKind::TeleportToExit;
        }
        compiledZones_.push_back(std::move(cz));
    }
}
bool ScoringEngine::CompiledZone::Contains(const ScoringZone& z, const glm::dvec3& p) const {
    const double dz = p.z - z.centerM.z;
    if (std::abs(dz) > boundHalfZ) return false;
    const double dx = p.x - z.centerM.x;
    const double dy = p.y - z.centerM.y;
    if (std::abs(dx) > boundMaxX || std::abs(dy) > boundMaxY) return false;
    if (shape == ShapeKind::Sphere) {
        return dx * dx + dy * dy + dz * dz <= radiusSq;
    }
    const double lx = cosYaw * dx + sinYaw * dy;
    const double ly = -sinYaw * dx + cosYaw * dy;
    if (shape == ShapeKind::Cylinder) {
        return lx * lx + ly * ly <= radiusSq && std::abs(dz) <= halfHeight;
    }
    if (std::abs(lx) > halfX || std::abs(ly) > halfY) return false;
    if (shape == ShapeKind::Wedge) {
        const double top = halfZ * (halfX > 0 ? (lx / halfX) : 0.0);
        return dz >= -halfZ && dz <= top;
    }
    return std::abs(dz) <= halfZ;
}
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
    if (mode_==Mode::Practice) return true;
    // Lit only while BOTH conditions hold (each optional):
    // during any picked timeframe, AND while the bound
    // gated zone is active. Flashes in the last seconds
    // before either condition ends.
    double secondsLeft=1e30;
    bool suppressAutoOrGraceFlash = false;
    if (!o.segmentNames.empty()) {
        bool inAny=false;
        for (auto& seg: manifest_.matchTiming.segments) {
            bool selected=false;
            for (auto& sn: o.segmentNames)
                if (sn==seg.name) selected=true;
            if (!selected) continue;
            if (t<seg.startS||t>=seg.endS) continue;
            inAny=true;
            if (seg.phase == "Auto" || seg.phase == "AutoGrace") {
                suppressAutoOrGraceFlash = true;
            } else {
                secondsLeft=std::min(secondsLeft,seg.endS-t);
            }
        }
        if (!inAny) return false;
    }
    if (!o.zoneId.empty()) {
        const ScoringZone* zone=nullptr;
        for (auto& z: manifest_.scoringZones)
            if (z.id==o.zoneId) zone=&z;
        if (!zone||!ZoneActive(*zone,t)) return false;
        if (!suppressAutoOrGraceFlash) {
            secondsLeft=std::min(secondsLeft,
                SecondsUntilZoneInactive(*zone,t));
        }
    }
    if (o.flashLastS>0 && o.flashHz>0 &&
        secondsLeft<=o.flashLastS) {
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
bool ScoringEngine::UpdateNoAlloc(double timeS, double matchTimeS, bool dsAuto,
    std::vector<PieceState>& pieces, const std::vector<RobotState>& robots,
    bool phaseEnding, std::vector<ScoreEvent>* outEvents){
    bool anyPieceModified = false;
    const auto* seg = mode_==Mode::Match ? SegmentAt(matchTimeS) : nullptr;
    const std::string_view phase = seg ? std::string_view(seg->phase)
                                       : std::string_view(dsAuto ? "Auto" : "Teleop");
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
        ScoreEvent ev{timeS,z.id,z.alliance,std::string(phase),pts,pieceId};
        events_.push_back(ev);
        if (outEvents) outEvents->push_back(std::move(ev));
        zonePoints_[z.id]+=pts;
        if (z.alliance=="Blue"){ blue_+=pts; if(phase=="Auto") autoBlue_+=pts; }
        else if (z.alliance=="Red"){ red_+=pts; if(phase=="Auto") autoRed_+=pts; }
    };
    for (size_t zIdx = 0; zIdx < manifest_.scoringZones.size(); ++zIdx) {
        const auto& z = manifest_.scoringZones[zIdx];
        const auto& cz = compiledZones_[zIdx];
        if (!ZoneActive(z,matchTimeS)) continue;
        if (cz.type == CompiledZone::TypeKind::PieceEntersZone) {
            if (pieces.empty()) continue;
            for (auto& p: pieces) {
                if (!p.active || !cz.Contains(z, p.pos) || cz.Contains(z, p.prevPos)) continue;
                if (z.requireEntryDirection) {
                    glm::dvec3 d=p.pos-p.prevPos;
                    double dot=d.x*z.entryPlaneNormal.x+d.y*z.entryPlaneNormal.y+d.z*z.entryPlaneNormal.z;
                    if (dot<=0) continue;
                }
                auto key=std::make_pair(p.id,z.id);
                if (cooldowns_.count(key) && timeS-cooldowns_[key]<z.cooldownS) continue;
                cooldowns_[key]=timeS; award(z,p.id);
                if (cz.action == CompiledZone::ActionKind::Despawn) {
                    p.active=false;
                    anyPieceModified = true;
                } else if (cz.action == CompiledZone::ActionKind::TeleportToExit) {
                    p.pos=z.exitPositionM; p.prevPos=z.exitPositionM;
                    anyPieceModified = true;
                }
            }
        } else { // RobotInZone
            if (z.evalAtEndOfPhase && !phaseEnding && mode_==Mode::Match) continue;
            for (auto& r: robots) {
                if (r.alliance!=z.alliance) continue;
                bool in=cz.Contains(z, r.center) && r.lowestZ>=z.minRobotZHeightM;
                const std::string& key = cz.robotLatchKey;
                if (in && !robotZoneLatched_[key]) award(z,-1);
                robotZoneLatched_[key]=in;
            }
        }
    }
    return anyPieceModified;
}
std::vector<ScoreEvent> ScoringEngine::Update(double timeS,double matchTimeS,bool dsAuto,
    std::vector<PieceState>& pieces,const std::vector<RobotState>& robots,bool phaseEnding){
    std::vector<ScoreEvent> scored;
    (void)UpdateNoAlloc(timeS, matchTimeS, dsAuto, pieces, robots, phaseEnding, &scored);
    return scored;
}
}
