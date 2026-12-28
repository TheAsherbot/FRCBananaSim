
#pragma once
#include "Field/FieldSchema.h"
#include "Field/ScoringEngine.h"
#include <functional>
#include <string>
namespace FRCBananaSim::Field {
struct PoseConfig { double xM=0,yM=0,headingDeg=0; std::string gyroBehavior="RezeroAtPose"; };
struct DsState { bool enabled=false, autonomous=false, test=false, eStopped=false;
    bool matchTimeValid=false; double matchTime=-1; };
class MatchController {
public:
    explicit MatchController(const FieldManifest& m): manifest_(m), scoring_(m) {}
    ScoringEngine& Scoring(){ return scoring_; }
    Mode GetMode() const { return mode_; }
    void SetMode(Mode m){ mode_=m; scoring_.SetMode(m); }
    double PracticeElapsedS() const { return practiceElapsed_; }
    double MatchElapsedS() const { return matchElapsed_; }
    bool MatchRunning() const { return matchRunning_; }
    void SetPostMatchSettleDuration(double seconds) { postMatchSettleDuration_ = seconds > 0.0 ? seconds : 0.0; }
    bool IsPostMatchGrace() const { return mode_ == Mode::Match && !matchRunning_ && postMatchGraceRemaining_ > 0.0; }
    double PostMatchGraceRemainingS() const { return postMatchGraceRemaining_; }
    double ScoringMatchTimeS() const;
    // Manual start from Main's Start Match button: clock
    // runs from 0 without waiting for DS auto enable.
    void StartMatch(){ mode_=Mode::Match;
        scoring_.SetMode(Mode::Match);
        matchRunning_=true; sawAuto_=true; matchElapsed_=0; postMatchGraceRemaining_=0.0; }
    void StopMatch(){ matchRunning_=false; postMatchGraceRemaining_=0.0; }
    std::string Phase() const;
    const std::string& TimingWarning() const { return warning_; }
    PoseConfig& PracticePose(){ return practicePose_; }
    // Callbacks wired by host (Main): teleport robot, reset pieces, NT4 publish.
    std::function<void(const PoseConfig&)> onTeleport;
    std::function<void()> onResetPieces;
    std::function<void(uint64_t,const PoseConfig&)> onPoseResetNotify;
    void TeleportRobot(){ if(onTeleport) onTeleport(practicePose_);
        if(onPoseResetNotify) onPoseResetNotify(++poseResetSeq_,practicePose_); }
    void ResetField(){ if(onResetPieces) onResetPieces(); TeleportRobot(); } // score preserved
    void ClearScore(){ scoring_.ClearScore(); }
    void Update(double dtS, const DsState& ds);
private:
    FieldManifest manifest_; ScoringEngine scoring_; Mode mode_=Mode::Practice;
    PoseConfig practicePose_; double practiceElapsed_=0, matchElapsed_=0;
    double postMatchSettleDuration_=0.0, postMatchGraceRemaining_=0.0;
    bool wasAutoEnabled_=false, matchRunning_=false, sawAuto_=false;
    std::string warning_; uint64_t poseResetSeq_=0;
};
}
