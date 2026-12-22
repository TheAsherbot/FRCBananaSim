#include "Telemetry/SliceProfileStats.h"

#include <iomanip>
#include <ostream>

namespace FRCBananaSim::Telemetry
{
    SliceProfileStats SliceProfiler::s_stats{};

    void SliceProfiler::Reset() noexcept
    {
        s_stats.sliceCount = 0;
        s_stats.worldStepCalls = 0;
        s_stats.substepCount = 0;
        s_stats.physicsStepCalls = 0;

        s_stats.lockstepWaitNs = 0;
        s_stats.stepSliceNs = 0;
        s_stats.visionAnalyticalNs = 0;

        s_stats.worldStepTotalNs = 0;
        s_stats.transportPollNs = 0;
        s_stats.shmReadNs = 0;
        s_stats.dispatcherApplyCmdsNs = 0;
        s_stats.transportSendNs = 0;
        s_stats.dispatcherBuildFeedbackNs = 0;
        s_stats.shmPublishNs = 0;
        s_stats.syncManagedPiecesNs = 0;

        s_stats.closedLoopNs = 0;
        s_stats.applyInputsNs = 0;
        s_stats.prePhysicsNs = 0;
        s_stats.rollerBeginTickNs = 0;
        s_stats.flightAeroCcdNs = 0;
        s_stats.physicsFixedUpdateNs = 0;
        s_stats.postPhysicsNs = 0;
        s_stats.assembleOutputsNs = 0;

        s_stats.preElevMechDiffNs = 0;
        s_stats.preJointKinematics1Ns = 0;
        s_stats.preNetTransforms1Ns = 0;
        s_stats.preAttachedSubShapesNs = 0;
        s_stats.preRollerUpdateNs = 0;
        s_stats.preFlywheelNs = 0;
        s_stats.preCompositeMassNs = 0;
        s_stats.preSwerveNs = 0;
        s_stats.swerveTerrainProbeNs = 0;
        s_stats.swerveTerrainProbeCalls = 0;
        s_stats.preElectricalNs = 0;

        s_stats.physicsCreateBodiesNs = 0;
        s_stats.physicsPushKinematicNs = 0;
        s_stats.joltStepNs = 0;
        s_stats.joltUpdateNs = 0;
        s_stats.joltCompliantNs = 0;
        s_stats.physicsPullSimulatedNs = 0;

        s_stats.contactValidateNs.store(0, std::memory_order_relaxed);
        s_stats.contactValidateCalls.store(0, std::memory_order_relaxed);
        s_stats.contactAddedNs.store(0, std::memory_order_relaxed);
        s_stats.contactAddedCalls.store(0, std::memory_order_relaxed);
        s_stats.contactPersistedNs.store(0, std::memory_order_relaxed);
        s_stats.contactPersistedCalls.store(0, std::memory_order_relaxed);
        s_stats.contactApplyMaterialNs.store(0, std::memory_order_relaxed);

        s_stats.postRollerFinalizeNs = 0;
        s_stats.postJointKinematics2Ns = 0;
        s_stats.postNetTransforms2Ns = 0;
        s_stats.postSensorsNs = 0;
        s_stats.beamBreakRaycastNs = 0;
        s_stats.beamBreakRaycastCalls = 0;

        s_stats.frameCount = 0;
        s_stats.frameTotalNs = 0;
        s_stats.framePhysicsNs = 0;
        s_stats.frameUpdateNs = 0;
        s_stats.frameRenderNs = 0;
        s_stats.framePresentNs = 0;
        s_stats.frameWaitNs = 0;

        s_stats.renderPreSyncNs = 0;
        s_stats.renderSceneSystemsNs = 0;
        s_stats.renderBuildSubmission1Ns = 0;
        s_stats.renderSceneFrameNs = 0;
        s_stats.rendererPrepNs = 0;
        s_stats.rendererShadowNs = 0;
        s_stats.rendererMainPassNs = 0;
        s_stats.rendererPostNs = 0;

        s_stats.renderLimelightNs = 0;
        s_stats.limelightReadbackNs = 0;
        s_stats.limelightBuildSubmission2Ns = 0;
        s_stats.limelightRenderSimCamNs = 0;
        s_stats.limelightCameraRenderCalls = 0;

        s_stats.renderDebugDrawNs = 0;
        s_stats.renderImGuiBuildNs = 0;
        s_stats.presentEndFrameNs = 0;
    }

    void SliceProfiler::MergeThreadStats(const SliceProfileStats& src) noexcept
    {
        s_stats.closedLoopNs += src.closedLoopNs;
        s_stats.applyInputsNs += src.applyInputsNs;
        s_stats.prePhysicsNs += src.prePhysicsNs;
        s_stats.postPhysicsNs += src.postPhysicsNs;
        s_stats.assembleOutputsNs += src.assembleOutputsNs;
        s_stats.preElevMechDiffNs += src.preElevMechDiffNs;
        s_stats.preJointKinematics1Ns += src.preJointKinematics1Ns;
        s_stats.preNetTransforms1Ns += src.preNetTransforms1Ns;
        s_stats.preAttachedSubShapesNs += src.preAttachedSubShapesNs;
        s_stats.preRollerUpdateNs += src.preRollerUpdateNs;
        s_stats.preFlywheelNs += src.preFlywheelNs;
        s_stats.preCompositeMassNs += src.preCompositeMassNs;
        s_stats.preSwerveNs += src.preSwerveNs;
        s_stats.swerveTerrainProbeNs += src.swerveTerrainProbeNs;
        s_stats.swerveTerrainProbeCalls += src.swerveTerrainProbeCalls;
        s_stats.preElectricalNs += src.preElectricalNs;
        s_stats.postRollerFinalizeNs += src.postRollerFinalizeNs;
        s_stats.postJointKinematics2Ns += src.postJointKinematics2Ns;
        s_stats.postNetTransforms2Ns += src.postNetTransforms2Ns;
        s_stats.postSensorsNs += src.postSensorsNs;
        s_stats.beamBreakRaycastNs += src.beamBreakRaycastNs;
        s_stats.beamBreakRaycastCalls += src.beamBreakRaycastCalls;
    }

    namespace
    {
        double NsToMs(uint64_t ns) noexcept
        {
            return static_cast<double>(ns) * 1e-6;
        }

        double Pct(uint64_t partNs, uint64_t totalNs) noexcept
        {
            if (totalNs == 0) return 0.0;
            return 100.0 * static_cast<double>(partNs) / static_cast<double>(totalNs);
        }

        void PrintRow(std::ostream& os, const char* label, uint64_t ns,
                      uint64_t refNs, uint64_t sliceDenom)
        {
            const double totalMs = NsToMs(ns);
            const double perSliceMs = sliceDenom > 0 ? (totalMs / static_cast<double>(sliceDenom)) : 0.0;
            os << "  " << std::left << std::setw(36) << label
               << std::right << std::setw(10) << std::fixed << std::setprecision(2) << totalMs << " ms"
               << std::setw(10) << std::setprecision(4) << perSliceMs << " ms/slice"
               << std::setw(8) << std::setprecision(1) << Pct(ns, refNs) << "%\n";
        }
    }

    void SliceProfiler::PrintSliceReport(std::ostream& os, double simTimeS, double wallTimeS)
    {
        const auto& s = s_stats;
        const uint64_t slices = s.sliceCount > 0 ? s.sliceCount : (s.worldStepCalls / 4);
        const uint64_t denom = slices > 0 ? slices : 1;
        const uint64_t activeNs = (s.stepSliceNs > 0 ? s.stepSliceNs : s.worldStepTotalNs) + s.lockstepWaitNs;

        const uint64_t robot1kHzNs = s.closedLoopNs + s.applyInputsNs + s.prePhysicsNs +
                                     s.postPhysicsNs + s.assembleOutputsNs;
        const uint64_t shmDispatchNs = s.transportPollNs + s.transportSendNs;
        const uint64_t joltAllNs = s.physicsFixedUpdateNs;
        const uint64_t simOverhead200HzNs = s.rollerBeginTickNs + s.flightAeroCcdNs + s.syncManagedPiecesNs;

        const uint64_t contactValNs = s.contactValidateNs.load(std::memory_order_relaxed);
        const uint64_t contactAddNs = s.contactAddedNs.load(std::memory_order_relaxed);
        const uint64_t contactPerNs = s.contactPersistedNs.load(std::memory_order_relaxed);
        const uint64_t contactMatNs = s.contactApplyMaterialNs.load(std::memory_order_relaxed);
        const uint64_t contactTotalCpuNs = contactValNs + contactAddNs + contactPerNs;

        const uint64_t contactValCalls = s.contactValidateCalls.load(std::memory_order_relaxed);
        const uint64_t contactAddCalls = s.contactAddedCalls.load(std::memory_order_relaxed);
        const uint64_t contactPerCalls = s.contactPersistedCalls.load(std::memory_order_relaxed);

        const double speedX = (wallTimeS > 1e-9) ? (simTimeS / wallTimeS) : 0.0;

        os << "\n[SliceProfile] simTimeS=" << std::fixed << std::setprecision(3) << simTimeS
           << " wallTimeS=" << wallTimeS << " achievedSpeedX=" << speedX
           << " slices=" << slices
           << " worldSteps=" << s.worldStepCalls
           << " substeps=" << s.substepCount
           << " physicsSteps=" << s.physicsStepCalls << "\n";

        os << "--- Top-Level Slice Breakdown (ref = active slice + lockstep wait) ---\n";
        PrintRow(os, "Lockstep wait", s.lockstepWaitNs, activeNs, denom);
        PrintRow(os, "PhysicsFixedUpdate (Jolt + sync)", joltAllNs, activeNs, denom);
        PrintRow(os, "1 kHz Robot Pipeline (total)", robot1kHzNs, activeNs, denom);
        PrintRow(os, "SHM / Dispatcher (poll + send)", shmDispatchNs, activeNs, denom);
        PrintRow(os, "200 Hz Sim Overhead (aero/CCD/sync)", simOverhead200HzNs, activeNs, denom);
        PrintRow(os, "Analytical Vision", s.visionAnalyticalNs, activeNs, denom);

        os << "--- Physics & Contact Listener Breakdown (ref = PhysicsFixedUpdate) ---\n";
        PrintRow(os, "CreatePendingBodies", s.physicsCreateBodiesNs, joltAllNs, denom);
        PrintRow(os, "PushKinematicTransforms", s.physicsPushKinematicNs, joltAllNs, denom);
        PrintRow(os, "JoltContext::Step (total)", s.joltStepNs, joltAllNs, denom);
        PrintRow(os, "  physicsSystem->Update", s.joltUpdateNs, joltAllNs, denom);
        PrintRow(os, "  ResolveCompliantContacts", s.joltCompliantNs, joltAllNs, denom);
        PrintRow(os, "PullSimulatedTransforms", s.physicsPullSimulatedNs, joltAllNs, denom);
        os << "  ContactListener CPU-sum (note: inside Jolt::Update across Jolt thread(s)):\n";
        PrintRow(os, "    OnContactValidate", contactValNs, s.joltUpdateNs, denom);
        PrintRow(os, "    OnContactAdded", contactAddNs, s.joltUpdateNs, denom);
        PrintRow(os, "    OnContactPersisted", contactPerNs, s.joltUpdateNs, denom);
        PrintRow(os, "    [subset] ApplyMaterialPair", contactMatNs, s.joltUpdateNs, denom);
        PrintRow(os, "    ContactListener TOTAL CPU-sum", contactTotalCpuNs, s.joltUpdateNs, denom);
        os << "  ContactListener Calls: validate=" << contactValCalls
           << " added=" << contactAddCalls
           << " persisted=" << contactPerCalls << "\n";

        os << "--- 1 kHz Robot Pipeline Breakdown (ref = Robot Pipeline total) ---\n";
        PrintRow(os, "StepClosedLoopControllers", s.closedLoopNs, robot1kHzNs, denom);
        PrintRow(os, "ApplyInputs", s.applyInputsNs, robot1kHzNs, denom);
        PrintRow(os, "StepPrePhysicsPipeline", s.prePhysicsNs, robot1kHzNs, denom);
        PrintRow(os, "  Elev/Mech/Diff", s.preElevMechDiffNs, robot1kHzNs, denom);
        PrintRow(os, "  JointKinematics #1", s.preJointKinematics1Ns, robot1kHzNs, denom);
        PrintRow(os, "  UpdateNetTransforms #1", s.preNetTransforms1Ns, robot1kHzNs, denom);
        PrintRow(os, "  AttachedChassisSubShapes", s.preAttachedSubShapesNs, robot1kHzNs, denom);
        PrintRow(os, "  RollerContactUpdate (200Hz)", s.preRollerUpdateNs, robot1kHzNs, denom);
        PrintRow(os, "  FlywheelSystem", s.preFlywheelNs, robot1kHzNs, denom);
        PrintRow(os, "  CompositeMassSystem", s.preCompositeMassNs, robot1kHzNs, denom);
        PrintRow(os, "  SwerveDriveSystem", s.preSwerveNs, robot1kHzNs, denom);
        PrintRow(os, "    [subset] SwerveTerrainProbe", s.swerveTerrainProbeNs, robot1kHzNs, denom);
        PrintRow(os, "  ElectricalSystem", s.preElectricalNs, robot1kHzNs, denom);
        PrintRow(os, "StepPostPhysicsPipeline", s.postPhysicsNs, robot1kHzNs, denom);
        PrintRow(os, "  RollerFinalize (200Hz)", s.postRollerFinalizeNs, robot1kHzNs, denom);
        PrintRow(os, "  JointKinematics #2", s.postJointKinematics2Ns, robot1kHzNs, denom);
        PrintRow(os, "  UpdateNetTransforms #2", s.postNetTransforms2Ns, robot1kHzNs, denom);
        PrintRow(os, "  SensorSystem", s.postSensorsNs, robot1kHzNs, denom);
        PrintRow(os, "    [subset] BeamBreak CastRay", s.beamBreakRaycastNs, robot1kHzNs, denom);
        PrintRow(os, "AssembleOutputs", s.assembleOutputsNs, robot1kHzNs, denom);
        os << "  Query Counts: SwerveTerrainProbe=" << s.swerveTerrainProbeCalls
           << " BeamBreakCastRay=" << s.beamBreakRaycastCalls << "\n";

        os << "--- SHM / Dispatcher & 200 Hz Overhead (ref = active slice) ---\n";
        PrintRow(os, "TransportPoll (total)", s.transportPollNs, activeNs, denom);
        PrintRow(os, "  SHM Read+Unpack", s.shmReadNs, activeNs, denom);
        PrintRow(os, "  Dispatcher::ApplySharedCmds", s.dispatcherApplyCmdsNs, activeNs, denom);
        PrintRow(os, "TransportSend (total)", s.transportSendNs, activeNs, denom);
        PrintRow(os, "  Dispatcher::BuildFeedback", s.dispatcherBuildFeedbackNs, activeNs, denom);
        PrintRow(os, "  SHM Publish", s.shmPublishNs, activeNs, denom);
        PrintRow(os, "RollerBeginTick (200Hz)", s.rollerBeginTickNs, activeNs, denom);
        PrintRow(os, "FlightAero + CCD Check (200Hz)", s.flightAeroCcdNs, activeNs, denom);
        PrintRow(os, "SyncManagedPieceStates (200Hz)", s.syncManagedPiecesNs, activeNs, denom);
    }

    void SliceProfiler::PrintFrameReport(std::ostream& os)
    {
        const auto& s = s_stats;
        const uint64_t frames = s.frameCount > 0 ? s.frameCount : 1;
        const double totalSec = static_cast<double>(s.frameTotalNs) * 1e-9;
        const double avgFps = totalSec > 1e-9 ? static_cast<double>(frames) / totalSec : 0.0;

        auto printFrameRow = [&](const char* label, uint64_t ns, uint64_t refNs)
        {
            const double totalMs = NsToMs(ns);
            const double perFrameMs = totalMs / static_cast<double>(frames);
            os << "  " << std::left << std::setw(36) << label
               << std::right << std::setw(10) << std::fixed << std::setprecision(2) << totalMs << " ms"
               << std::setw(10) << std::setprecision(3) << perFrameMs << " ms/frame"
               << std::setw(8) << std::setprecision(1) << Pct(ns, refNs) << "%\n";
        };

        os << "\n[FrameProfile] frames=" << s.frameCount
           << " avgFps=" << std::fixed << std::setprecision(2) << avgFps
           << " avgFrameMs=" << (NsToMs(s.frameTotalNs) / static_cast<double>(frames)) << "\n";
        os << "--- Interactive Frame Breakdown (ref = totalFrame) ---\n";
        printFrameRow("Physics (FixedUpdate)", s.framePhysicsNs, s.frameTotalNs);
        printFrameRow("Update (BeginFrame + inputs)", s.frameUpdateNs, s.frameTotalNs);
        printFrameRow("Render (total)", s.frameRenderNs, s.frameTotalNs);
        printFrameRow("  PreSync (mesh/tris/tags)", s.renderPreSyncNs, s.frameTotalNs);
        printFrameRow("  SceneRenderSystems", s.renderSceneSystemsNs, s.frameTotalNs);
        printFrameRow("    BuildSubmission #1", s.renderBuildSubmission1Ns, s.frameTotalNs);
        printFrameRow("    RenderSceneFrame", s.renderSceneFrameNs, s.frameTotalNs);
        printFrameRow("      [sub] CPU Prep (lights/GLB/inst)", s.rendererPrepNs, s.frameTotalNs);
        printFrameRow("      [sub] Shadow Pass", s.rendererShadowNs, s.frameTotalNs);
        printFrameRow("      [sub] Main Pass", s.rendererMainPassNs, s.frameTotalNs);
        printFrameRow("      [sub] Post Process", s.rendererPostNs, s.frameTotalNs);
        printFrameRow("  Limelight Vision (total)", s.renderLimelightNs, s.frameTotalNs);
        printFrameRow("    ConsumeReadback + Pixels", s.limelightReadbackNs, s.frameTotalNs);
        printFrameRow("      [sub] PBO Map+Flip+Copy", s.limelightPboConsumeNs, s.frameTotalNs);
        printFrameRow("      [sub] ProcessCameraPixels", s.limelightProcessPixelsNs, s.frameTotalNs);
        printFrameRow("      [sub] JPEG Encode", s.limelightJpegNs, s.frameTotalNs);
        printFrameRow("    NT4 Flush + Publish", s.limelightNt4Ns, s.frameTotalNs);
        printFrameRow("    BuildSubmission #2", s.limelightBuildSubmission2Ns, s.frameTotalNs);
        printFrameRow("    RenderSimCamera + AsyncDMA", s.limelightRenderSimCamNs, s.frameTotalNs);
        printFrameRow("  DebugDraw + Flush", s.renderDebugDrawNs, s.frameTotalNs);
        printFrameRow("  ImGui Build", s.renderImGuiBuildNs, s.frameTotalNs);
        printFrameRow("Present (EndFrame + Swap)", s.framePresentNs, s.frameTotalNs);
        printFrameRow("  [sub] EndFrame", s.presentEndFrameNs, s.frameTotalNs);
        printFrameRow("    [sub] ImGui RenderDrawData", s.presentImGuiDrawNs, s.frameTotalNs);
        printFrameRow("    [sub] glfwSwapBuffers", s.presentSwapBuffersNs, s.frameTotalNs);
        printFrameRow("Wait (FrameLimiter)", s.frameWaitNs, s.frameTotalNs);
        os << "  Limelight RenderSimCamera calls=" << s.limelightCameraRenderCalls
           << " PBO frames=" << s.limelightPboFrames << "\n";
    }
}
