/**
 * @file FitGates.h
 * @brief Fit data-quality gates and clock alignment helpers.
 *
 * Auto-fit never fits garbage silently: EvaluateFitGates checks one
 * mechanism of a recording before fitting. Failing a gate flags the
 * recording with the reason(s) and excludes it from auto-fit; the user can
 * override per recording. Thresholds (deliberately lenient; they catch
 * "nothing happened / everything saturated / half the data is missing",
 * not borderline-but-usable tests):
 *
 *   Size:       >= 20 frames spanning >= 0.5 s.
 *   Excitation: the mechanism actually moved AND was actually driven.
 *               Movement: position range or velocity range above the
 *               per-kind floor (elevator 0.05 m / 0.05 m/s; flywheel
 *               velocity range 5 rad/s; swerve steer range 0.1 rad or
 *               drive velocity range 1 rad/s; other rotary 0.05 rad /
 *               0.5 rad/s; battery: totalA range 10 A). Drive: appliedV
 *               range > 1.0 V when appliedV data exists, else cmdDemand
 *               range > 0.05 (mode units). Differential/coupling: either
 *               axis may provide the excitation.
 *   Saturation: fails when > 70% of samples sit at a limit proxy:
 *               |appliedV| >= 11.8 V (near bus), or |statorA| within 2%
 *               of its peak with peak > 20 A (current-limit plateau).
 *               (No sidecar is passed in, so exact configured limits are
 *               unknown here; these are proxies.)
 *   Gaps:       fails when recorded GapSpans drop > 2% of the seq span or
 *               any single gap exceeds 25 frames (~0.5 s at 50 Hz); when
 *               a timestamp jump exceeds both 5x the median dt and 0.1 s;
 *               or when > 20% of position samples are NaN.
 *
 * Clock alignment: all alignment is in robot FPGA sample time. Pose and
 * botpose samples carry their own capture timestamps and are interpolated
 * to frame time, never snapped to arrival time, so network jitter does
 * not move the aligned pose.
 */

#pragma once

#include "Recording/RecordingTypes.h"
#include "Robot/Schema/RobotSidecar.h"

#include <array>
#include <string>
#include <vector>

namespace FRCBananaSim::Recording
{
    struct FitGateResult
    {
        bool pass = false;
        std::vector<std::string> reasons; ///< Empty when pass is true.
    };

    /// Evaluates the excitation/saturation/gap gates for one mechanism.
    /// Thresholds are mechanism SI; motor-rotation channels are NOT
    /// converted by this overload (prefer the sidecar overload).
    FitGateResult EvaluateFitGates(const Recording& recording, const std::string& mechanismName);

    /// Sidecar overload: converts motor-rotation channels to mechanism
    /// SI first; a conversion error fails the gate with that reason.
    FitGateResult EvaluateFitGates(const Recording& recording, const std::string& mechanismName,
                                   const Robot::Schema::RobotSidecar& sidecar);

    /**
     * @brief Linearly interpolates one channel to an FPGA time.
     *        Frames must be sorted by fpgaTimeS. NaN-aware: interpolation
     *        runs between the nearest finite samples surrounding the time;
     *        outside the finite range it clamps to the nearest finite
     *        sample; with no finite samples (or an invalid channel index)
     *        it returns NaN. Use this for pose/botpose channels sampled at
     *        their own capture times.
     */
    double InterpolateChannel(const Recording& recording, int channelIdx, double fpgaTimeS);

    /**
     * @brief Interpolates the Pose mechanism (x, y, z, roll, pitch, yaw) to
     *        an FPGA time. Returns false when the schema has no pose.
     */
    bool InterpolatePose(const Recording& recording, double fpgaTimeS,
                         std::array<double, 6>& outPose);
}
