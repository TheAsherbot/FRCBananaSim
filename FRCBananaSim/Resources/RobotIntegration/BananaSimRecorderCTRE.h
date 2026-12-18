/**
 * @file BananaSimRecorderCTRE.h
 * @brief Optional Phoenix 6 one-liner adapters for BananaSimRecorder.
 *
 * Example:
 *   bs::ctre::AddElevator(rec, "Elevator", talon);
 *
 * Each adapter registers the mechanism with the recorder plus a main-thread
 * refresh hook: status signals are refreshed and the applied control request
 * is snapshotted in Update() (main thread), and the sampled getter only
 * copies that snapshot, so EnableHighRate() getters never touch Phoenix APIs
 * off the main thread. Consequence: at high rate, CTRE channels update at
 * the main-loop rate and repeat between refreshes; their frame timestamp is
 * still the sample time.
 *
 * Units: position/velocity and position/velocity setpoint demands stream
 * as raw MOTOR rotations (rotations/s for velocity), tagged
 * unitKind="motorRotations" in the schema. There are no gearing/drum
 * numbers to type here: CalibrationConfigurator converts to mechanism
 * SI using the sidecar gearRatio (and drumRadius_m for elevators).
 * That means GetPosition() must report motor rotations: do NOT set
 * SensorToMechanismRatio (or set it to 1), or the desktop would divide
 * by the gear ratio a second time.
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

        inline double MotorVelocity(double rps, const MotorOptions& opt)
        {
            return opt.invertPosition ? -rps : rps;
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
                sample.position = MotorPosition(position.GetValueAsDouble(), m_options);
                sample.velocity = MotorVelocity(velocity.GetValueAsDouble(), m_options);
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
                            MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const PositionDutyCycle*>(&request))
                {
                    return {ControlMode::PositionVoltage,
                            MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const VelocityVoltage*>(&request))
                {
                    return {ControlMode::VelocityVoltage,
                            MotorVelocity(req->Velocity.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const VelocityDutyCycle*>(&request))
                {
                    return {ControlMode::VelocityVoltage,
                            MotorVelocity(req->Velocity.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const MotionMagicVoltage*>(&request))
                {
                    return {ControlMode::MotionMagic,
                            MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const MotionMagicDutyCycle*>(&request))
                {
                    return {ControlMode::MotionMagic,
                            MotorPosition(req->Position.value(), m_options)};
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
} // namespace FRCBananaSim::RobotIntegration::ctre
