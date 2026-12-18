/**
 * @file UnitConversion.cpp
 * @brief Motor rotations -> mechanism SI via the sidecar (see header).
 */

#include "Recording/UnitConversion.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <map>

namespace FRCBananaSim::Recording
{
    namespace
    {
        constexpr double kTwoPi = 6.283185307179586;

        // Recorder ControlMode codes whose demand is a position/velocity
        // setpoint (see RecordingAdapters.h).
        bool DemandIsPositionLike(float cmdMode)
        {
            if (!std::isfinite(cmdMode)) return false;
            const int code = static_cast<int>(std::lround(cmdMode));
            return code == 4 || code == 5 || code == 6; // Position/Velocity/MotionMagic
        }

        std::string Fmt(double v)
        {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "%.6g", v);
            return buf;
        }

        // "A.pos" -> "A", "FL.steer.vel" -> "FL.steer", "pos" -> "".
        std::string AxisPrefix(const std::string& channelKey)
        {
            const size_t dot = channelKey.rfind('.');
            return dot == std::string::npos ? "" : channelKey.substr(0, dot);
        }

        std::string LeafKey(const std::string& channelKey)
        {
            const size_t dot = channelKey.rfind('.');
            return dot == std::string::npos ? channelKey : channelKey.substr(dot + 1);
        }
    }

    bool HasMotorUnitChannels(const RecordingSchema& schema, const std::string& mechanismName)
    {
        for (const auto& mech : schema.mechanisms)
        {
            if (!mechanismName.empty() && mech.name != mechanismName) continue;
            for (const auto& ch : mech.channels)
            {
                if (ch.IsMotorRotations()) return true;
            }
        }
        return false;
    }

    UnitConversionResult ConvertMotorUnitsToSI(
        const Recording& recording,
        const Robot::Schema::RobotSidecar& sidecar,
        const std::string& onlyMechanism)
    {
        UnitConversionResult result;
        result.recording = recording;
        Recording& rec = result.recording;

        // Frame-value offset of each mechanism, in schema order.
        std::vector<size_t> mechOffsets;
        {
            size_t offset = 0;
            for (const auto& mech : rec.schema.mechanisms)
            {
                mechOffsets.push_back(offset);
                offset += mech.channels.size();
            }
        }

        for (size_t mi = 0; mi < rec.schema.mechanisms.size(); ++mi)
        {
            MechanismChannels& mech = rec.schema.mechanisms[mi];
            if (!onlyMechanism.empty() && mech.name != onlyMechanism) continue;

            bool anyMotor = false;
            for (const auto& ch : mech.channels) anyMotor = anyMotor || ch.IsMotorRotations();
            if (!anyMotor) continue;

            const Robot::Schema::MechanismConfig* sidecarMech = sidecar.FindMechanism(mech.name);
            const bool isSwerve = mech.kind == "swerve";
            if (!sidecarMech && !isSwerve)
            {
                result.errors.push_back(
                    "mechanism '" + mech.name + "' streams motor rotations but is not in the "
                    "sidecar, so there is no gearRatio to convert with; add it in the Sidecar "
                    "Configurator (name must match the recorder registration)");
                continue;
            }

            const std::string role = sidecarMech ? sidecarMech->role : "";
            const bool linear = role == "elevator" || mech.kind == "elevator";
            const double drumRadiusM = sidecarMech ? sidecarMech->drumRadiusM : 0.0;
            if (linear && !(drumRadiusM > 0.0 && std::isfinite(drumRadiusM)))
            {
                result.errors.push_back(
                    "mechanism '" + mech.name + "' is linear and streams motor rotations, but "
                    "the sidecar has no drumRadius_m for it; set Spool Radius in the Sidecar "
                    "Configurator mechanism panel");
                continue;
            }

            // Per-axis conversion factor (SI per motor rotation) + cmdMode index.
            struct AxisConv
            {
                double factor = 0.0;
                double gearRatio = 0.0;
                int cmdModeIdx = -1;
                bool ok = false;
            };
            std::map<std::string, AxisConv> axes;
            bool mechOk = true;
            for (size_t ci = 0; ci < mech.channels.size(); ++ci)
            {
                const ChannelDef& ch = mech.channels[ci];
                const std::string prefix = AxisPrefix(ch.key);
                if (LeafKey(ch.key) == "cmdMode")
                {
                    axes[prefix].cmdModeIdx = static_cast<int>(mechOffsets[mi] + ci);
                }
                if (!ch.IsMotorRotations() || axes[prefix].ok) continue;

                double gear = 0.0;
                if (isSwerve)
                {
                    if (prefix.find(".steer") != std::string::npos ||
                        prefix.find("Steer") != std::string::npos)
                        gear = sidecar.swerve.steerGearRatio;
                    else if (prefix.find(".drive") != std::string::npos ||
                             prefix.find("Drive") != std::string::npos)
                        gear = sidecar.swerve.driveGearRatio;
                }
                else if ((prefix == "A" || prefix == "a") && sidecarMech->gearRatios.size() >= 1)
                {
                    gear = sidecarMech->gearRatios[0];
                }
                else if ((prefix == "B" || prefix == "b") && sidecarMech->gearRatios.size() >= 2)
                {
                    gear = sidecarMech->gearRatios[1];
                }
                else if (sidecarMech)
                {
                    gear = sidecarMech->gearRatio;
                }

                if (!(gear > 0.0 && std::isfinite(gear)))
                {
                    result.errors.push_back(
                        "mechanism '" + mech.name + "' streams motor rotations but the sidecar "
                        "gearRatio for it is missing or not positive; set Gear Ratio in the "
                        "Sidecar Configurator mechanism panel");
                    mechOk = false;
                    break;
                }
                AxisConv& axis = axes[prefix];
                axis.gearRatio = gear;
                axis.factor = kTwoPi / gear * (linear ? drumRadiusM : 1.0);
                axis.ok = true;
            }
            if (!mechOk) continue;

            // Convert values in place on the copy.
            for (size_t ci = 0; ci < mech.channels.size(); ++ci)
            {
                ChannelDef& ch = mech.channels[ci];
                if (!ch.IsMotorRotations()) continue;
                const std::string prefix = AxisPrefix(ch.key);
                const std::string leaf = LeafKey(ch.key);
                const AxisConv& axis = axes[prefix];
                const size_t idx = mechOffsets[mi] + ci;
                for (Frame& frame : rec.frames)
                {
                    if (idx >= frame.values.size()) continue;
                    float& v = frame.values[idx];
                    if (!std::isfinite(v)) continue;
                    if (leaf == "cmdDemand")
                    {
                        const float mode = (axis.cmdModeIdx >= 0 &&
                                            static_cast<size_t>(axis.cmdModeIdx) < frame.values.size())
                                               ? frame.values[static_cast<size_t>(axis.cmdModeIdx)]
                                               : std::numeric_limits<float>::quiet_NaN();
                        if (!DemandIsPositionLike(mode)) continue;
                    }
                    v = static_cast<float>(static_cast<double>(v) * axis.factor);
                }
                ch.unitKind = kUnitKindMechanismSI;
                if (leaf == "pos") ch.unit = linear ? "m" : "rad";
                else if (leaf == "vel") ch.unit = linear ? "m/s" : "rad/s";
                else if (leaf == "cmdDemand") ch.unit = "demand";
            }

            std::string note = mech.name + ": motor rotations converted to " +
                               (linear ? "m" : "rad") + " using sidecar gearRatio";
            bool first = true;
            for (const auto& [prefix, axis] : axes)
            {
                if (!axis.ok) continue;
                note += first ? "=" : ", ";
                first = false;
                if (!prefix.empty()) note += prefix + ":";
                note += Fmt(axis.gearRatio);
            }
            if (linear) note += ", drumRadius_m=" + Fmt(drumRadiusM);
            result.notes.push_back(note);
        }
        return result;
    }
}
