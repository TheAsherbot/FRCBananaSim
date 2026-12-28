/**
 * @file BatteryBus.h
 * @brief The robot's single battery: parameters plus live bus state.
 *
 * One real robot has one battery, so exactly one BatteryBus exists per
 * robot. ElectricalSystem owns it and is the only writer of terminal
 * voltage/brownout (once per pipeline step, from aggregated swerve +
 * mechanism + servo + idle current). Swerve and mechanism code only read
 * TerminalVoltage()/IsBrownedOut() and report their supply current.
 * Standalone calibration replay creates its own bus and updates it from
 * the replayed drivetrain current, since no ElectricalSystem exists there.
 */

#pragma once

#include "Actuation/BatteryModel.h"

#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Actuation
{
    class BatteryBus
    {
    public:
        explicit BatteryBus(BatteryModel model = BatteryModel::FRCStandard())
            : model_(model),
              terminalVoltage_(model.GetNominalVoltage()),
              totalCurrentA_(model.GetQuiescentCurrent())
        {
        }

        /**
         * @brief Advance bus voltage one step from total motor supply
         * current (excluding quiescent, which the model adds). RC filter
         * tau = 5 ms, matching the previous per-system filters.
         */
        void Update(double dt, double totalMotorSupplyCurrentA)
        {
            if (dt <= 1e-7)
            {
                return;
            }
            const double motorA = std::max(0.0, totalMotorSupplyCurrentA);
            const double target = model_.CalculateTerminalVoltage(motorA);
            if (dt != lastAlphaDt_)
            {
                lastAlpha_ = 1.0 - std::exp(-dt / 0.005);
                lastAlphaDt_ = dt;
            }
            terminalVoltage_ += lastAlpha_ * (target - terminalVoltage_);
            totalCurrentA_ = motorA + model_.GetQuiescentCurrent();
            brownedOut_ = model_.IsBrownoutCritical(terminalVoltage_);
        }

        const BatteryModel& Model() const { return model_; }

        /** Swap battery parameters (e.g. fresh vs sagging test
         *  condition) without touching the shared bus identity;
         *  terminal voltage clamps to the new nominal. */
        void SetModel(BatteryModel model)
        {
            model_ = model;
            terminalVoltage_ = std::min(terminalVoltage_,
                                        model_.GetNominalVoltage());
            brownedOut_ = model_.IsBrownoutCritical(terminalVoltage_);
        }
        double TerminalVoltage() const { return terminalVoltage_; }
        double TotalCurrentA() const { return totalCurrentA_; }
        bool IsBrownedOut() const { return brownedOut_; }
        bool IsBrownoutWarning() const { return model_.IsBrownoutWarning(terminalVoltage_); }

        void RestoreState(double terminalVoltage, bool brownedOut)
        {
            terminalVoltage_ = terminalVoltage;
            brownedOut_ = brownedOut;
        }

    private:
        BatteryModel model_;
        double terminalVoltage_;
        double totalCurrentA_;
        double lastAlphaDt_ = -1.0;
        double lastAlpha_ = 0.0;
        bool brownedOut_ = false;
    };
}
