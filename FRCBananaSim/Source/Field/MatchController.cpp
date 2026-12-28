
#include "Field/MatchController.h"
#include <cmath>
namespace FRCBananaSim::Field {
std::string MatchController::Phase() const {
    if (mode_==Mode::Practice) return "Practice";
    const auto* s=scoring_.SegmentAt(matchElapsed_);
    return s?s->phase:"Finished";
}
double MatchController::ScoringMatchTimeS() const {
    if (IsPostMatchGrace()) {
        const auto& segs = manifest_.matchTiming.segments;
        if (!segs.empty()) return std::max(0.0, segs.back().endS - 1e-4);
    }
    return matchElapsed_;
}
void MatchController::Update(double dtS,const DsState& ds){
    if (mode_==Mode::Practice){ practiceElapsed_+=dtS; return; }
    bool autoEnabled=ds.enabled&&ds.autonomous&&!ds.eStopped;
    if (autoEnabled&&!wasAutoEnabled_&&!matchRunning_){
        matchRunning_=true; sawAuto_=true; matchElapsed_=0; postMatchGraceRemaining_=0.0;
        if (ds.matchTimeValid) {
            // DS match time counts down in auto; infer configured duration.
            double inferred=ds.matchTime;
            if (inferred>0 && std::abs(inferred-manifest_.matchTiming.autoDurationS)>1.0)
                warning_="DS auto duration differs from season pack; check DS Practice/Match timing settings.";
            else warning_.clear();
        }
    }
    wasAutoEnabled_=autoEnabled;
    // A-Stop: enabled drops mid-auto but clock keeps running.
    if (matchRunning_) {
        matchElapsed_+=dtS;
        if (ds.matchTimeValid && sawAuto_) {
            double total=manifest_.matchTiming.autoDurationS+manifest_.matchTiming.postAutoGraceS
                        +manifest_.matchTiming.teleopDurationS;
            double fromDs=total-ds.matchTime;
            if (fromDs>=0 && fromDs<=total && std::abs(fromDs-matchElapsed_)<5.0)
                matchElapsed_=fromDs; // sync, never fight DS
        }
        const auto& segs=manifest_.matchTiming.segments;
        if (!segs.empty() && matchElapsed_>=segs.back().endS) {
            matchElapsed_=segs.back().endS;
            matchRunning_=false;
            if (postMatchSettleDuration_ > 0.0) {
                postMatchGraceRemaining_ = postMatchSettleDuration_;
            }
        }
    } else if (postMatchGraceRemaining_ > 0.0) {
        postMatchGraceRemaining_ = std::max(0.0, postMatchGraceRemaining_ - dtS);
    }
}
}
