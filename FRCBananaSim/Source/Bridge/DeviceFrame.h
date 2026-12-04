/**
 * @file DeviceFrame.h
 * @brief The single physical<->device frame transform for wire feedback.
 *
 * SimOutputs fields are physical-frame. Inversion sign, CANcoder offset/wrap,
 * current signing, and limit-switch swapping happen exactly here; wire
 * encoders contain only type/device/key names.
 */
#pragma once

#include "Control/SimControlBoundary.h"

#include <cmath>

namespace FRCBananaSim::Bridge
{
    struct MotorFeedback
    {
        double rotorPositionRot = 0.0; ///< Continuous multi-turn, device frame.
        double rotorVelocityRps = 0.0;
        double torqueCurrentA = 0.0;   ///< Signed stator current, device frame.
        bool forwardLimit = false;
        bool reverseLimit = false;
    };

    struct MotorDeviceFrame
    {
        bool inverted = false;
        double Sign() const { return inverted ? -1.0 : 1.0; }
        double CommandToPhysical(double deviceDemand) const { return Sign() * deviceDemand; }

        MotorFeedback Feedback(const Control::SimOutputs& out, uint32_t slot) const
        {
            MotorFeedback fb;
            const double s = Sign();
            fb.rotorPositionRot = s * out.rotorPositionsRot[slot];
            fb.rotorVelocityRps = s * out.rotorVelocitiesRps[slot];
            fb.torqueCurrentA = s * out.motorCurrents[slot];
            fb.forwardLimit = inverted ? out.reverseLimitTriggered[slot]
                                       : out.forwardLimitTriggered[slot];
            fb.reverseLimit = inverted ? out.forwardLimitTriggered[slot]
                                       : out.reverseLimitTriggered[slot];
            return fb;
        }
    };

    struct CancoderDeviceFrame
    {
        bool inverted = false;
        double offsetRot = 0.0; ///< Device-frame: raw = wrap(sign*physical - offset).
        double Sign() const { return inverted ? -1.0 : 1.0; }

        static double WrapPosition(double rotations)
        {
            return rotations - std::floor(rotations + 0.5); // [-0.5, +0.5)
        }
        double PositionRot(double physicalRot) const
        {
            return WrapPosition(Sign() * physicalRot - offsetRot);
        }
        double VelocityRps(double physicalRps) const { return Sign() * physicalRps; }
    };
}
