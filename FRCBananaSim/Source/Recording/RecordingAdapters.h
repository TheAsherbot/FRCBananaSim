/**
 * @file RecordingAdapters.h
 * @brief Projects a v3 Recording onto the existing CalibrationLogBundle so
 *        StagedCalibrator and ReplayRunner need no changes in Phase 1.
 *
 * Replay input policy (plan Q15):
 *   - AppliedVoltage: mechCmd = {Voltage, recorded appliedV}. The recorded
 *     voltage already contains real battery sag, so it must not be sagged
 *     again. No extra bundle flag is needed for this: in ReplayRunner's
 *     mechanism replay the battery model only produces the bus voltage used
 *     to clamp a Voltage demand to +/-vBus (MechanismPlantModels'
 *     ComputeCommandVoltage), and the swerve model does the same against
 *     its internal bus. A Voltage demand is never scaled by the bus, so
 *     driving with the measured voltage as-is is exactly "no re-sag" apart
 *     from that sanity clamp, which the plan explicitly allows. The
 *     recorded totalCurrentA is therefore kept honest (not zeroed) so the
 *     same bundle remains usable for battery fitting.
 *   - Command: the recorded cmdMode/cmdDemand pass through. Closed-loop
 *     modes (PositionVoltage/VelocityVoltage/MotionMagic) replay as 0 V in
 *     the plant models, so choosing Command for such a recording produces
 *     a warning.
 *   - Auto: AppliedVoltage when an appliedV channel exists and is not all
 *     NaN, or when the command mode is closed-loop; otherwise Command.
 *     (Resolved per motor/axis, so a differential can mix.)
 *
 * cmdMode channel encoding (recorder ControlMode): 0 Disabled, 1 DutyCycle,
 * 2 Voltage, 3 TorqueCurrent, 4 PositionVoltage, 5 VelocityVoltage,
 * 6 MotionMagic (mapped to PositionVoltage; closed-loop), 7 Other (mapped
 * to Disabled). NaN cmdMode reads as Disabled.
 *
 * Motor-rotation channels (vendor adapters) are converted to
 * mechanism SI from the sidecar first (Recording/UnitConversion.h);
 * the conversion is named in the warning string, and a conversion
 * error (mechanism not in sidecar, missing gearRatio/drumRadius_m)
 * yields an empty bundle plus that error -- never a silent assumption.
 *
 * The legacy bundle cannot represent missing data (its validation rejects
 * NaN), so missing/NaN channels project to 0 (battery voltage to 12.6 V).
 * Sample timestamps are seconds relative to the first frame, matching the
 * legacy bundle convention. Current limits come from the sidecar (the
 * recording does not carry them); neutral mode comes from the optional
 * "brake" channel when present, else Brake (Coast for drive motors of an
 * inferred DriveCoast test, where coasting is the point of the test).
 */

#pragma once

#include "Calibration/LogBundleImporter.h"
#include "Recording/RecordingTypes.h"
#include "Robot/Schema/RobotSidecar.h"

#include <string>

namespace FRCBananaSim::Recording
{
    enum class ReplayInputPolicy
    {
        Auto,
        AppliedVoltage,
        Command
    };

    /// Recorder cmdMode channel codes (see file header).
    enum RecorderCmdMode : int
    {
        kCmdDisabled = 0,
        kCmdDutyCycle = 1,
        kCmdVoltage = 2,
        kCmdTorqueCurrent = 3,
        kCmdPositionVoltage = 4,
        kCmdVelocityVoltage = 5,
        kCmdMotionMagic = 6,
        kCmdOther = 7
    };

    /**
     * @brief Maps a sidecar mechanism role to the legacy LogTestType:
     *        elevator->Elevator; arm/hood/wrist/turret/four_bar->Arm;
     *        flywheel/shooter->Flywheel; intake/roller->Intake;
     *        differential->Differential; coupling/coaxial/power_coupling/
     *        elevator_cascade/four_bar_loop->Coupled; battery/electrical->
     *        BatteryLoad. Swerve roles return FullSwerve here; the sub-type
     *        (SteerScrub/DriveCoast/FullSwerve) is inferred from the data
     *        in ToLegacyBundle. Unknown roles return Unknown.
     */
    Calibration::LogTestType TestTypeForRole(const std::string& role);

    /**
     * @brief Builds the legacy bundle for one mechanism of a recording.
     *        The fitter is chosen from the mechanism's sidecar role (schema
     *        kind is the fallback when the name is not in the sidecar).
     *        Warnings (closed-loop Command replay, missing appliedV,
     *        unknown mechanism/role, ...) are joined into *outWarning when
     *        given; it is set to "" when there is nothing to warn about.
     *        An unknown mechanism name yields a bundle with no samples and
     *        testType Unknown, plus a warning.
     */
    Calibration::CalibrationLogBundle ToLegacyBundle(
        const Recording& recording,
        const std::string& mechanismName,
        const Robot::Schema::RobotSidecar& sidecar,
        ReplayInputPolicy policy,
        std::string* outWarning);
}
