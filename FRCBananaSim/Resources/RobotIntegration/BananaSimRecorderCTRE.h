/**
 * @file BananaSimRecorderCTRE.h
 * @brief Optional Phoenix 6 one-liner adapters for BananaSimRecorder.
 *
 * Example:
 *   bs::ctre::AddElevator(rec, "Elevator", talon, {.gearing = 9.0, .drumRadiusM = 0.0254});
 *
 * Each adapter registers the mechanism with the recorder plus a main-thread
 * refresh hook: status signals are refreshed and the applied control request
 * is snapshotted in Update() (main thread), and the sampled getter only
 * copies that snapshot, so EnableHighRate() getters never touch Phoenix APIs
 * off the main thread. Consequence: at high rate, CTRE channels update at
 * the main-loop rate and repeat between refreshes; their frame timestamp is
 * still the sample time.
 *
 * Conversions: gearing is motor rotations per mechanism rotation and
 * drumRadiusM (when > 0) turns mechanism radians into meters. If your Talon
 * config already applies SensorToMechanismRatio so GetPosition() reports
 * mechanism rotations, leave gearing at 1.0. Position/velocity setpoint
 * demands are converted with the same factors as measured position/velocity.
 * Duty-cycle closed-loop requests (PositionDutyCycle etc.) report as the
 * matching PositionVoltage/VelocityVoltage/MotionMagic mode, since the
 * demand units are the same; open-loop duty cycle reports DutyCycle.
 *
 * Requires Phoenix 6 2026 (2027 alpha from Phase 1.5). Register before
 * Start(), exactly like the core Add* calls.
 */

#pragma once

#include "BananaSimRecorder.h"
#include "BananaSimRecorderVersion.h"

// BANANASIM-2027-ALPHA: phoenix-headers — recheck Phoenix 6 TalonFX/control-request/status-signal header paths on the Phoenix 2027 alpha/release.
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/controls/MotionMagicDutyCycle.hpp>
#include <ctre/phoenix6/controls/MotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/PositionDutyCycle.hpp>
#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityDutyCycle.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>

#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace FRCBananaSim::RobotIntegration::ctre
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

        inline double RotationsPerSecToSI(double rps, const MotorOptions& opt)
        {
            const double gearing = opt.gearing != 0.0 ? opt.gearing : 1.0;
            double mechRadPerSec = rps / gearing * 6.283185307179586;
            if (opt.invertPosition)
            {
                mechRadPerSec = -mechRadPerSec;
            }
            return opt.drumRadiusM > 0.0 ? mechRadPerSec * opt.drumRadiusM : mechRadPerSec;
        }

        /// Main-thread-refreshed snapshot of one Phoenix motor. The recorder
        /// getter copies the snapshot under a mutex; Refresh() is the only
        /// place Phoenix APIs are called, and it runs from Update().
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
                // BANANASIM-2027-ALPHA: phoenix-status-signals — recheck GetMotorVoltage/GetStatorCurrent/GetSupplyCurrent/GetPosition/GetVelocity signal accessors, Refresh(), and GetValueAsDouble() on the Phoenix 2027 alpha/release.
                auto& voltage = m_motor.GetMotorVoltage();
                auto& stator = m_motor.GetStatorCurrent();
                auto& supply = m_motor.GetSupplyCurrent();
                auto& position = m_motor.GetPosition();
                auto& velocity = m_motor.GetVelocity();
                voltage.Refresh();
                stator.Refresh();
                supply.Refresh();
                position.Refresh();
                velocity.Refresh();
                sample.appliedVolts = voltage.GetValueAsDouble();
                sample.statorCurrentA = stator.GetValueAsDouble();
                sample.supplyCurrentA = supply.GetValueAsDouble();
                sample.position = RotationsToSI(position.GetValueAsDouble(), m_options) +
                                  m_options.positionOffset;
                sample.velocity = RotationsPerSecToSI(velocity.GetValueAsDouble(), m_options);
                sample.command = ReadAppliedCommand();
                std::lock_guard<std::mutex> lock(m_mutex);
                m_snapshot = sample;
            }

            MechSample Snapshot() const
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                return m_snapshot;
            }

        private:
            MotorCommand ReadAppliedCommand() const
            {
                using namespace ::ctre::phoenix6::controls;
                // BANANASIM-2027-ALPHA: phoenix-applied-control — recheck GetAppliedControl() and control-request types/fields (Output/Position/Velocity) on the Phoenix 2027 alpha/release.
                const ControlRequest& request = m_motor.GetAppliedControl();
                if (const auto* req = dynamic_cast<const VoltageOut*>(&request))
                {
                    return {ControlMode::Voltage, req->Output.value()};
                }
                if (const auto* req = dynamic_cast<const DutyCycleOut*>(&request))
                {
                    return {ControlMode::DutyCycle, req->Output};
                }
                if (const auto* req = dynamic_cast<const TorqueCurrentFOC*>(&request))
                {
                    return {ControlMode::TorqueCurrent, req->Output.value()};
                }
                if (const auto* req = dynamic_cast<const PositionVoltage*>(&request))
                {
                    return {ControlMode::PositionVoltage,
                            RotationsToSI(req->Position.value(), m_options) + m_options.positionOffset};
                }
                if (const auto* req = dynamic_cast<const PositionDutyCycle*>(&request))
                {
                    return {ControlMode::PositionVoltage,
                            RotationsToSI(req->Position.value(), m_options) + m_options.positionOffset};
                }
                if (const auto* req = dynamic_cast<const VelocityVoltage*>(&request))
                {
                    return {ControlMode::VelocityVoltage,
                            RotationsPerSecToSI(req->Velocity.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const VelocityDutyCycle*>(&request))
                {
                    return {ControlMode::VelocityVoltage,
                            RotationsPerSecToSI(req->Velocity.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const MotionMagicVoltage*>(&request))
                {
                    return {ControlMode::MotionMagic,
                            RotationsToSI(req->Position.value(), m_options) + m_options.positionOffset};
                }
                if (const auto* req = dynamic_cast<const MotionMagicDutyCycle*>(&request))
                {
                    return {ControlMode::MotionMagic,
                            RotationsToSI(req->Position.value(), m_options) + m_options.positionOffset};
                }
                return {ControlMode::Other, 0.0};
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
} // namespace FRCBananaSim::RobotIntegration::ctre
