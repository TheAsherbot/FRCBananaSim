/**
 * @file UnitConversion.h
 * @brief Desktop conversion of motor-rotation channels to mechanism SI.
 *
 * The CTRE/REV recorder adapters stream raw motor rotations
 * (ChannelDef::unitKind == "motorRotations") so season code carries no
 * gearing/drum numbers. The sidecar is the single source of truth for
 * that geometry: conversion divides by the mechanism's sidecar
 * gearRatio (differential/coupling axes use gearRatios[0]/[1] when
 * present; swerve steer/drive use steerGearRatio/driveGearRatio) and,
 * for linear mechanisms (role/kind "elevator"), multiplies by the
 * sidecar drumRadius_m. Rotary output is rad / rad/s; linear output is
 * m / m/s. Position/velocity-mode cmdDemand converts with the same
 * factor; voltage/duty/current demands pass through untouched.
 *
 * Hand-written MechSample getters stream mechanism SI already
 * (unitKind "mechanismSI") and are never converted.
 *
 * Missing sidecar data is an error, never a silent assumption: a
 * motor-unit mechanism that is not in the sidecar, a non-positive
 * gearRatio, or a linear mechanism with no drumRadius_m produces an
 * error naming the mechanism and the configurator field to set, and
 * its channels are left unconverted (callers must not fit them).
 */

#pragma once

#include "Recording/RecordingTypes.h"
#include "Robot/Schema/RobotSidecar.h"

#include <string>
#include <vector>

namespace FRCBananaSim::Recording
{
    struct UnitConversionResult
    {
        Recording recording;              ///< Converted copy (input untouched).
        std::vector<std::string> errors;  ///< Conversion impossible; do not fit.
        std::vector<std::string> notes;   ///< What was converted, with factors.

        bool Ok() const { return errors.empty(); }
    };

    /// True when any channel of the mechanism (or of any mechanism when
    /// mechanismName is empty) is tagged motorRotations.
    bool HasMotorUnitChannels(const RecordingSchema& schema,
                              const std::string& mechanismName = "");

    /**
     * @brief Returns a copy of `recording` with motor-rotation channels
     *        converted to mechanism SI using the sidecar. When
     *        `onlyMechanism` is non-empty, only that mechanism converts
     *        (other mechanisms' errors are not reported). Converted
     *        channels are re-tagged mechanismSI with SI unit strings.
     */
    UnitConversionResult ConvertMotorUnitsToSI(
        const Recording& recording,
        const Robot::Schema::RobotSidecar& sidecar,
        const std::string& onlyMechanism = "");
}
