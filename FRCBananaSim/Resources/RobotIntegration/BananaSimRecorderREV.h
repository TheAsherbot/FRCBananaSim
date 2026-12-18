/**
 * @file BananaSimRecorderREV.h
 * @brief Optional REVLib one-liner adapters for BananaSimRecorder.
 *
 * Example:
 *   bs::rev::AddRoller(rec, "Intake", spark, {.gearing = 3.0});
 *
 * Each adapter registers the mechanism with the recorder plus a main-thread
 * refresh hook: motor/encoder/closed-loop values are snapshotted in
 * Update() (main thread), and the sampled getter only copies that snapshot,
 * so EnableHighRate() getters never touch REVLib APIs off the main thread.
 * Consequence: at high rate, REV channels update at the main-loop rate and
 * repeat between refreshes; their frame timestamp is still the sample time.
 *
 * Applied volts are GetAppliedOutput() * GetBusVoltage(). Stator current is
 * GetOutputCurrent(). REV controllers do not report a direct supply-current
 * measurement, so supplyA streams NaN rather than an estimate dressed up as
 * a measurement. Encoder position is rotations and velocity is RPM before
 * conversion; gearing is motor rotations per mechanism rotation and
 * drumRadiusM (when > 0) turns mechanism radians into meters. If your
 * encoder conversion factors already report mechanism units, leave gearing
 * at 1.0 and set the options to match what the encoder actually returns.
 * Position/velocity setpoint demands are converted with the same factors.
 *
 * Requires REVLib 2026 (2027 alpha from Phase 1.5). Register before Start(),
 * exactly like the core Add* calls.
 */

#pragma once

#include "BananaSimRecorder.h"
#include "BananaSimRecorderVersion.h"

// BANANASIM-2027-ALPHA: revlib-headers — recheck REVLib SparkMax/SparkFlex header paths and rev::spark namespace on the REVLib 2027 alpha/release.
#include <rev/SparkFlex.h>
#include <rev/SparkMax.h>

#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace FRCBananaSim::RobotIntegration::rev
{
    struct MotorOptions
    {
        double gearing = 1.0;      ///< motor rotations per mechanism rotation
        double drumRadiusM = 0.0;  ///< >0: linear output, pos/vel in m, m/s
        double positionOffset = 0.0; ///< added after conversion, mechanism SI
        bool invertPosition = false;
    };

    namespace detail
    {
        inline double RotationsToSI(double rotations, const MotorOptions& opt)
        {
            const double gearing = opt.gearing != 0.0 ? opt.gearing : 1.0;
            double mechRad = rotations / gearing * 6.283185307179586;
            if (opt.invertPosition)
            {
                mechRad = -mechRad;
            }
            return opt.drumRadiusM > 0.0 ? mechRad * opt.drumRadiusM : mechRad;
        }

        inline double RpmToSI(double rpm, const MotorOptions& opt)
        {
            const double gearing = opt.gearing != 0.0 ? opt.gearing : 1.0;
            double mechRadPerSec = rpm / 60.0 / gearing * 6.283185307179586;
            if (opt.invertPosition)
            {
                mechRadPerSec = -mechRadPerSec;
            }
            return opt.drumRadiusM > 0.0 ? mechRadPerSec * opt.drumRadiusM : mechRadPerSec;
        }

        /// Main-thread-refreshed snapshot of one REV motor. The recorder
        /// getter copies the snapshot under a mutex; Refresh() is the only
        /// place REVLib APIs are called, and it runs from Update().
        template <typename MotorT>
        class CachedMotor
        {
        public:
            CachedMotor(MotorT& motor, MotorOptions options)
                : m_motor(motor), m_options(options)
            {
            }

            void Refresh()
            {
                MechSample sample;
                // BANANASIM-2027-ALPHA: revlib-motor-getters — recheck GetAppliedOutput/GetBusVoltage/GetOutputCurrent on the REVLib 2027 alpha/release.
                sample.appliedVolts = m_motor.GetAppliedOutput() * m_motor.GetBusVoltage();
                sample.statorCurrentA = m_motor.GetOutputCurrent();
                sample.supplyCurrentA = std::numeric_limits<double>::quiet_NaN();
                // BANANASIM-2027-ALPHA: revlib-encoder-getters — recheck GetEncoder().GetPosition() rotations / GetVelocity() RPM on the REVLib 2027 alpha/release.
                auto& encoder = m_motor.GetEncoder();
                sample.position = RotationsToSI(encoder.GetPosition(), m_options) +
                                  m_options.positionOffset;
                sample.velocity = RpmToSI(encoder.GetVelocity(), m_options);
                sample.command = ReadAppliedCommand(sample.appliedVolts);
                std::lock_guard<std::mutex> lock(m_mutex);
                m_snapshot = sample;
            }

            MechSample Snapshot() const
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                return m_snapshot;
            }

        private:
            MotorCommand ReadAppliedCommand(double appliedVolts) const
            {
                // BANANASIM-2027-ALPHA: revlib-closed-loop — recheck GetClosedLoopController().GetSetpoint()/GetControlType() and ControlType enumerators on the REVLib 2027 alpha/release.
                auto& controller = m_motor.GetClosedLoopController();
                const double setpoint = controller.GetSetpoint();
                const auto controlType = controller.GetControlType();
                using ControlType = decltype(controlType);
                if (controlType == ControlType::kDutyCycle)
                {
                    return {ControlMode::DutyCycle, setpoint};
                }
                if (controlType == ControlType::kVoltage)
                {
                    return {ControlMode::Voltage, setpoint};
                }
                if (controlType == ControlType::kCurrent)
                {
                    return {ControlMode::TorqueCurrent, setpoint};
                }
                if (controlType == ControlType::kPosition)
                {
                    return {ControlMode::PositionVoltage,
                            RotationsToSI(setpoint, m_options) + m_options.positionOffset};
                }
                if (controlType == ControlType::kVelocity)
                {
                    return {ControlMode::VelocityVoltage, RpmToSI(setpoint, m_options)};
                }
                if (controlType == ControlType::kMAXMotionPositionControl)
                {
                    return {ControlMode::MotionMagic,
                            RotationsToSI(setpoint, m_options) + m_options.positionOffset};
                }
                if (controlType == ControlType::kMAXMotionVelocityControl)
                {
                    return {ControlMode::VelocityVoltage, RpmToSI(setpoint, m_options)};
                }
                (void)appliedVolts;
                return {ControlMode::Other, setpoint};
            }

            MotorT& m_motor;
            MotorOptions m_options;
            mutable std::mutex m_mutex;
            MechSample m_snapshot{};
        };

        template <typename MotorT, typename AddFn>
        void AddSingle(BananaSimRecorder& rec, std::string name, MotorT& motor,
                       MotorOptions options, AddFn&& addFn)
        {
            auto cached = std::make_shared<CachedMotor<MotorT>>(motor, options);
            addFn(rec, name, [cached] { return cached->Snapshot(); });
            if (!rec.IsStarted())
            {
                rec.AddMainThreadUpdateHook([cached] { cached->Refresh(); });
            }
        }

        template <typename MotorT, typename AddFn>
        void AddPair(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                     MotorOptions optionsA, MotorOptions optionsB, AddFn&& addFn)
        {
            auto cachedA = std::make_shared<CachedMotor<MotorT>>(motorA, optionsA);
            auto cachedB = std::make_shared<CachedMotor<MotorT>>(motorB, optionsB);
            addFn(rec, name, [cachedA, cachedB] {
                return std::array<MechSample, 2>{cachedA->Snapshot(), cachedB->Snapshot()};
            });
            if (!rec.IsStarted())
            {
                rec.AddMainThreadUpdateHook([cachedA, cachedB] {
                    cachedA->Refresh();
                    cachedB->Refresh();
                });
            }
        }
    } // namespace detail

    template <typename MotorT>
    void AddElevator(BananaSimRecorder& rec, std::string name, MotorT& motor,
                     MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddElevator(std::move(n), std::move(fn));
                          });
    }

    template <typename MotorT>
    void AddArm(BananaSimRecorder& rec, std::string name, MotorT& motor,
                MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddArm(std::move(n), std::move(fn));
                          });
    }

    template <typename MotorT>
    void AddFlywheel(BananaSimRecorder& rec, std::string name, MotorT& motor,
                     MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddFlywheel(std::move(n), std::move(fn));
                          });
    }

    template <typename MotorT>
    void AddRoller(BananaSimRecorder& rec, std::string name, MotorT& motor,
                   MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddRoller(std::move(n), std::move(fn));
                          });
    }

    template <typename MotorT>
    void AddDifferential(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                         MotorOptions optionsA = {}, MotorOptions optionsB = {})
    {
        detail::AddPair(rec, std::move(name), motorA, motorB, optionsA, optionsB,
                        [](BananaSimRecorder& r, std::string n, auto fn) {
                            r.AddDifferential(std::move(n), std::move(fn));
                        });
    }

    template <typename MotorT>
    void AddCoupling(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                     MotorOptions optionsA = {}, MotorOptions optionsB = {})
    {
        detail::AddPair(rec, std::move(name), motorA, motorB, optionsA, optionsB,
                        [](BananaSimRecorder& r, std::string n, auto fn) {
                            r.AddCoupling(std::move(n), std::move(fn));
                        });
    }
} // namespace FRCBananaSim::RobotIntegration::rev
