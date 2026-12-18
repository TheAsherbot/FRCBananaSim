/**
 * @file BananaSimRecorderREV.h
 * @brief Optional REVLib one-liner adapters for BananaSimRecorder.
 *
 * Example:
 *   bs::rev::AddRoller(rec, "Intake", spark);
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
 * a measurement. Units: encoder position streams as raw MOTOR rotations
 * and velocity as motor rotations/s (RPM / 60), tagged
 * unitKind="motorRotations" in the schema; position setpoints stream in
 * motor rotations and velocity setpoints in motor rotations/s. There
 * are no gearing/drum numbers to type here: CalibrationConfigurator
 * converts to mechanism SI using the sidecar gearRatio (and
 * drumRadius_m for elevators). That means the encoder must report motor
 * rotations: leave position/velocity conversion factors at 1, or the
 * desktop would divide by the gear ratio a second time.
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
    /// No gearing/drum options on purpose: the adapter streams raw motor
    /// rotations and the desktop converts to mechanism SI from the
    /// sidecar (gearRatio, drumRadius_m). The two options left are
    /// robot-side wiring/zero knowledge the sidecar mechanism does not
    /// carry: where the encoder zero sits, and its sign.
    struct MotorOptions
    {
        double positionOffsetRot = 0.0; ///< added to streamed position, motor rotations
        bool invertPosition = false;    ///< flip position/velocity/setpoint sign
    };

    namespace detail
    {
        inline double MotorPosition(double rotations, const MotorOptions& opt)
        {
            return (opt.invertPosition ? -rotations : rotations) + opt.positionOffsetRot;
        }

        inline double MotorVelocityFromRpm(double rpm, const MotorOptions& opt)
        {
            const double rps = rpm / 60.0;
            return opt.invertPosition ? -rps : rps;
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
                sample.position = MotorPosition(encoder.GetPosition(), m_options);
                sample.velocity = MotorVelocityFromRpm(encoder.GetVelocity(), m_options);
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
                            MotorPosition(setpoint, m_options)};
                }
                if (controlType == ControlType::kVelocity)
                {
                    return {ControlMode::VelocityVoltage, MotorVelocityFromRpm(setpoint, m_options)};
                }
                if (controlType == ControlType::kMAXMotionPositionControl)
                {
                    return {ControlMode::MotionMagic,
                            MotorPosition(setpoint, m_options)};
                }
                if (controlType == ControlType::kMAXMotionVelocityControl)
                {
                    return {ControlMode::VelocityVoltage, MotorVelocityFromRpm(setpoint, m_options)};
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
                              r.AddElevator(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          });
    }

    template <typename MotorT>
    void AddArm(BananaSimRecorder& rec, std::string name, MotorT& motor,
                MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddArm(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          });
    }

    template <typename MotorT>
    void AddFlywheel(BananaSimRecorder& rec, std::string name, MotorT& motor,
                     MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddFlywheel(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          });
    }

    template <typename MotorT>
    void AddRoller(BananaSimRecorder& rec, std::string name, MotorT& motor,
                   MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddRoller(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          });
    }

    template <typename MotorT>
    void AddDifferential(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                         MotorOptions optionsA = {}, MotorOptions optionsB = {})
    {
        detail::AddPair(rec, std::move(name), motorA, motorB, optionsA, optionsB,
                        [](BananaSimRecorder& r, std::string n, auto fn) {
                            r.AddDifferential(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                        });
    }

    template <typename MotorT>
    void AddCoupling(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                     MotorOptions optionsA = {}, MotorOptions optionsB = {})
    {
        detail::AddPair(rec, std::move(name), motorA, motorB, optionsA, optionsB,
                        [](BananaSimRecorder& r, std::string n, auto fn) {
                            r.AddCoupling(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                        });
    }
} // namespace FRCBananaSim::RobotIntegration::rev
