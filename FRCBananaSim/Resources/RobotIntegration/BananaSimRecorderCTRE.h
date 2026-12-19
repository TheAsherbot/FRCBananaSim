/**
 * @file BananaSimRecorderCTRE.h
 * @brief Optional Phoenix 6 one-liner adapters for BananaSimRecorder.
 *
 * Example:
 *   bs::ctre::AddSwerve(rec, "Swerve", drivetrain);  // CTRE SwerveDrivetrain
 *   bs::ctre::AddElevator(rec, "Elevator", talon);
 *   // Two motors on one mechanism: leader + follower(s), registered once.
 *   bs::ctre::AddArm(rec, "IntakePivot", leftPivot, {&rightPivot});
 *   // Follower mounted opposed (inverted vs leader): mark it opposed so
 *   // its signed stator current adds instead of cancelling the leader's.
 *   bs::ctre::AddArm(rec, "IntakePivot", leftPivot, {{&rightPivot, true}});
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
 * by the gear ratio a second time. AddSwerve is the exception: the CTRE
 * swerve API configures SensorToMechanismRatio itself, so it reads the
 * rotor signals (GetRotorPosition/GetRotorVelocity) instead -- see its
 * comment for the setpoint-demand consequence.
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
#include <ctre/phoenix6/controls/MotionMagicExpoDutyCycle.hpp>
#include <ctre/phoenix6/controls/MotionMagicExpoVoltage.hpp>
#include <ctre/phoenix6/controls/MotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/PositionDutyCycle.hpp>
#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityDutyCycle.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>

#include <array>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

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

    /// One follower motor on the same mechanism as the leader passed to
    /// Add*. Register the mechanism ONCE under its sidecar name with the
    /// leader plus every follower -- never register a follower as its own
    /// mechanism. Position/velocity/appliedVolts/command come from the
    /// leader only (followers receive the same command; averaging opposed
    /// encoders would cancel). Stator and supply current are SUMMED over
    /// leader + followers (total mechanism draw; NaN samples are skipped,
    /// all-NaN stays NaN). Set `opposed` when the follower is mounted /
    /// inverted opposite the leader so its signed stator current is
    /// flipped before summing; supply current (battery draw) is never
    /// flipped. The sidecar mechanism should list every controller, so
    /// the desktop plant knows the motor count behind the summed current.
    template <typename MotorT>
    struct FollowerMotor
    {
        MotorT* motor = nullptr;
        bool opposed = false;

        FollowerMotor() = default;
        FollowerMotor(MotorT* followerMotor, bool opposedToLeader = false)
            : motor(followerMotor), opposed(opposedToLeader)
        {
        }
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
            // rotorUnits: stream GetRotorPosition/GetRotorVelocity (true
            // motor rotations) instead of GetPosition/GetVelocity
            // (mechanism rotations when SensorToMechanismRatio is set,
            // as the CTRE swerve API sets it). Position/velocity
            // setpoint demands are mechanism rotations in that case and
            // cannot be re-tagged as motor rotations without the ratio,
            // so they stream NaN (mode still streams); voltage/duty/
            // current demands are unit-free and stream normally.
            CachedMotor(MotorT& motor, MotorOptions options, bool rotorUnits = false)
                : m_motor(motor), m_options(options), m_rotorUnits(rotorUnits)
            {
            }

            void Refresh()
            {
                MechSample sample;
                // BANANASIM-2027-ALPHA: phoenix-status-signals — recheck GetMotorVoltage/GetStatorCurrent/GetSupplyCurrent/GetPosition/GetVelocity signal accessors, Refresh(), and GetValueAsDouble() on the Phoenix 2027 alpha/release.
                auto& voltage = m_motor.GetMotorVoltage();
                auto& stator = m_motor.GetStatorCurrent();
                auto& supply = m_motor.GetSupplyCurrent();
                // BANANASIM-2027-ALPHA: phoenix-rotor-signals — recheck GetRotorPosition/GetRotorVelocity signal accessors on the Phoenix 2027 alpha/release.
                auto& position = m_rotorUnits ? m_motor.GetRotorPosition() : m_motor.GetPosition();
                auto& velocity = m_rotorUnits ? m_motor.GetRotorVelocity() : m_motor.GetVelocity();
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
                MergeFollowerCurrents(sample);
                std::lock_guard<std::mutex> lock(m_mutex);
                m_snapshot = sample;
            }

            MechSample Snapshot() const
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                return m_snapshot;
            }

            void AddFollower(std::shared_ptr<CachedMotor> follower, bool opposed)
            {
                m_followers.emplace_back(std::move(follower), opposed);
            }

        private:
            // Leader keeps position/velocity/volts/command; currents sum
            // over every motor on the mechanism (see FollowerMotor).
            void MergeFollowerCurrents(MechSample& sample)
            {
                const auto addFinite = [](double& total, double value) {
                    if (std::isfinite(value))
                    {
                        total = std::isfinite(total) ? total + value : value;
                    }
                };
                for (auto& [follower, opposed] : m_followers)
                {
                    follower->Refresh();
                    const MechSample f = follower->Snapshot();
                    addFinite(sample.statorCurrentA,
                              opposed ? -f.statorCurrentA : f.statorCurrentA);
                    addFinite(sample.supplyCurrentA, f.supplyCurrentA);
                }
            }

            MotorCommand ReadAppliedCommand() const
            {
                using namespace ::ctre::phoenix6::controls;
                // BANANASIM-2027-ALPHA: phoenix-applied-control — recheck GetAppliedControl() and control-request types/fields (Output/Position/Velocity) on the Phoenix 2027 alpha/release.
                // C++ Phoenix returns shared_ptr<ControlRequest const> (Java
                // returns it directly); keep the shared_ptr alive for the
                // casts — dereferencing the temporary can dangle.
                const auto request = m_motor.GetAppliedControl();
                if (const auto* req = dynamic_cast<const VoltageOut*>(request.get()))
                {
                    return {ControlMode::Voltage, req->Output.value()};
                }
                if (const auto* req = dynamic_cast<const DutyCycleOut*>(request.get()))
                {
                    return {ControlMode::DutyCycle, req->Output.value()};
                }
                if (const auto* req = dynamic_cast<const TorqueCurrentFOC*>(request.get()))
                {
                    return {ControlMode::TorqueCurrent, req->Output.value()};
                }
                const double nan = std::numeric_limits<double>::quiet_NaN();
                if (const auto* req = dynamic_cast<const PositionVoltage*>(request.get()))
                {
                    return {ControlMode::PositionVoltage,
                            m_rotorUnits ? nan : MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const PositionDutyCycle*>(request.get()))
                {
                    return {ControlMode::PositionVoltage,
                            m_rotorUnits ? nan : MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const VelocityVoltage*>(request.get()))
                {
                    return {ControlMode::VelocityVoltage,
                            m_rotorUnits ? nan : MotorVelocity(req->Velocity.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const VelocityDutyCycle*>(request.get()))
                {
                    return {ControlMode::VelocityVoltage,
                            m_rotorUnits ? nan : MotorVelocity(req->Velocity.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const MotionMagicVoltage*>(request.get()))
                {
                    return {ControlMode::MotionMagic,
                            m_rotorUnits ? nan : MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const MotionMagicDutyCycle*>(request.get()))
                {
                    return {ControlMode::MotionMagic,
                            m_rotorUnits ? nan : MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const MotionMagicExpoVoltage*>(request.get()))
                {
                    return {ControlMode::MotionMagic,
                            m_rotorUnits ? nan : MotorPosition(req->Position.value(), m_options)};
                }
                if (const auto* req = dynamic_cast<const MotionMagicExpoDutyCycle*>(request.get()))
                {
                    return {ControlMode::MotionMagic,
                            m_rotorUnits ? nan : MotorPosition(req->Position.value(), m_options)};
                }
                return {ControlMode::Other, 0.0};
            }

            MotorT& m_motor;
            MotorOptions m_options;
            bool m_rotorUnits = false;
            std::vector<std::pair<std::shared_ptr<CachedMotor>, bool>> m_followers;
            mutable std::mutex m_mutex;
            MechSample m_snapshot{};
        };

        template <typename MotorT>
        std::shared_ptr<CachedMotor<MotorT>> MakeCached(
            MotorT& motor, MotorOptions options,
            std::initializer_list<FollowerMotor<MotorT>> followers)
        {
            auto cached = std::make_shared<CachedMotor<MotorT>>(motor, options);
            for (const auto& follower : followers)
            {
                if (follower.motor != nullptr && follower.motor != &motor)
                {
                    cached->AddFollower(
                        std::make_shared<CachedMotor<MotorT>>(*follower.motor, MotorOptions{}),
                        follower.opposed);
                }
            }
            return cached;
        }

        template <typename MotorT, typename AddFn>
        void AddSingle(BananaSimRecorder& rec, std::string name, MotorT& motor,
                       MotorOptions options, AddFn&& addFn,
                       std::initializer_list<FollowerMotor<MotorT>> followers = {})
        {
            auto cached = MakeCached(motor, options, followers);
            addFn(rec, name, [cached] { return cached->Snapshot(); });
            if (!rec.IsStarted())
            {
                rec.AddMainThreadUpdateHook([cached] { cached->Refresh(); });
            }
        }

        template <typename MotorT, typename AddFn>
        void AddPair(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                     MotorOptions optionsA, MotorOptions optionsB, AddFn&& addFn,
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followersA = {},
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followersB = {})
        {
            auto cachedA = MakeCached(motorA, optionsA, followersA);
            auto cachedB = MakeCached(motorB, optionsB, followersB);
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
    void AddElevator(BananaSimRecorder& rec, std::string name, MotorT& motor,
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followers,
                     MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddElevator(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          }, followers);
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
    void AddArm(BananaSimRecorder& rec, std::string name, MotorT& motor,
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followers,
                MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddArm(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          }, followers);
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
    void AddFlywheel(BananaSimRecorder& rec, std::string name, MotorT& motor,
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followers,
                     MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddFlywheel(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          }, followers);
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
    void AddRoller(BananaSimRecorder& rec, std::string name, MotorT& motor,
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followers,
                   MotorOptions options = {})
    {
        detail::AddSingle(rec, std::move(name), motor, options,
                          [](BananaSimRecorder& r, std::string n, auto fn) {
                              r.AddRoller(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                          }, followers);
    }

    template <typename MotorT>
    void AddDifferential(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                         MotorOptions optionsA = {}, MotorOptions optionsB = {},
                         std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followersA = {},
                         std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followersB = {})
    {
        detail::AddPair(rec, std::move(name), motorA, motorB, optionsA, optionsB,
                        [](BananaSimRecorder& r, std::string n, auto fn) {
                            r.AddDifferential(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                        }, followersA, followersB);
    }

    template <typename MotorT>
    void AddCoupling(BananaSimRecorder& rec, std::string name, MotorT& motorA, MotorT& motorB,
                     MotorOptions optionsA = {}, MotorOptions optionsB = {},
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followersA = {},
                     std::type_identity_t<std::initializer_list<FollowerMotor<MotorT>>> followersB = {})
    {
        detail::AddPair(rec, std::move(name), motorA, motorB, optionsA, optionsB,
                        [](BananaSimRecorder& r, std::string n, auto fn) {
                            r.AddCoupling(std::move(n), std::move(fn), SampleUnits::MotorRotations);
                        }, followersA, followersB);
    }

    namespace detail
    {
        /// Main-thread-refreshed snapshot of a CTRE SwerveDrivetrain.
        /// Duck-typed on the drivetrain type (the generated
        /// TunerSwerveDrivetrain / CommandSwerveDrivetrain subclass works):
        /// GetModule(i).GetDriveMotor()/GetSteerMotor(), GetState().Speeds,
        /// GetPigeon2().GetYaw(). No SwerveDrivetrain header is included
        /// here; your TunerConstants include provides the type.
        template <typename DrivetrainT>
        class CachedSwerve
        {
        public:
            using DriveMotorT = std::remove_reference_t<
                decltype(std::declval<DrivetrainT&>().GetModule(0).GetDriveMotor())>;
            using SteerMotorT = std::remove_reference_t<
                decltype(std::declval<DrivetrainT&>().GetModule(0).GetSteerMotor())>;

            explicit CachedSwerve(DrivetrainT& drivetrain)
                : m_drivetrain(drivetrain),
                  m_drive{MakeRotor(drivetrain, 0, DriveTag{}), MakeRotor(drivetrain, 1, DriveTag{}),
                          MakeRotor(drivetrain, 2, DriveTag{}), MakeRotor(drivetrain, 3, DriveTag{})},
                  m_steer{MakeRotor(drivetrain, 0, SteerTag{}), MakeRotor(drivetrain, 1, SteerTag{}),
                          MakeRotor(drivetrain, 2, SteerTag{}), MakeRotor(drivetrain, 3, SteerTag{})}
            {
            }

            void Refresh()
            {
                SwerveSample sample;
                for (size_t i = 0; i < 4; ++i)
                {
                    m_steer[i]->Refresh();
                    m_drive[i]->Refresh();
                    sample.modules[i].steer = m_steer[i]->Snapshot();
                    sample.modules[i].drive = m_drive[i]->Snapshot();
                }
                // BANANASIM-2027-ALPHA: phoenix-swerve-drivetrain — recheck SwerveDrivetrain GetModule/GetModules/GetState().Speeds/GetPigeon2 and SwerveModule GetDriveMotor/GetSteerMotor on the Phoenix 2027 alpha/release.
                sample.measuredSpeeds = m_drivetrain.GetState().Speeds;
                // BANANASIM-2027-ALPHA: phoenix-pigeon2-yaw — recheck CorePigeon2 GetYaw() degree signal, Refresh(), and GetValueAsDouble() on the Phoenix 2027 alpha/release.
                auto& yaw = m_drivetrain.GetPigeon2().GetYaw();
                yaw.Refresh();
                constexpr double kDegToRad = 3.141592653589793 / 180.0;
                sample.gyroYawRad = yaw.GetValueAsDouble() * kDegToRad;
                std::lock_guard<std::mutex> lock(m_mutex);
                m_snapshot = sample;
            }

            SwerveSample Snapshot() const
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                return m_snapshot;
            }

        private:
            struct DriveTag {};
            struct SteerTag {};
            static std::shared_ptr<CachedMotor<DriveMotorT>> MakeRotor(
                DrivetrainT& drivetrain, size_t index, DriveTag)
            {
                return std::make_shared<CachedMotor<DriveMotorT>>(
                    drivetrain.GetModule(index).GetDriveMotor(), MotorOptions{}, true);
            }
            static std::shared_ptr<CachedMotor<SteerMotorT>> MakeRotor(
                DrivetrainT& drivetrain, size_t index, SteerTag)
            {
                return std::make_shared<CachedMotor<SteerMotorT>>(
                    drivetrain.GetModule(index).GetSteerMotor(), MotorOptions{}, true);
            }

            DrivetrainT& m_drivetrain;
            std::array<std::shared_ptr<CachedMotor<DriveMotorT>>, 4> m_drive;
            std::array<std::shared_ptr<CachedMotor<SteerMotorT>>, 4> m_steer;
            mutable std::mutex m_mutex;
            SwerveSample m_snapshot{};
        };
    } // namespace detail

    /// Register a CTRE Phoenix 6 SwerveDrivetrain (including the generated
    /// TunerSwerveDrivetrain subclass) in one line:
    ///   bs::ctre::AddSwerve(m_recorder, "Swerve", drivetrain);
    /// There is no GetRecorderSample() to write -- this reads the four
    /// modules' drive/steer TalonFXs (applied volts, stator/supply
    /// current, control mode), chassis speeds from GetState().Speeds, and
    /// gyro yaw from the Pigeon 2, snapshotted on the main thread in
    /// Update() like the other adapters.
    ///
    /// Module order is the order modules were passed to the drivetrain
    /// constructor, streamed as FL, FR, BL, BR -- it MUST match the
    /// sidecar module order or every module's data lands on the wrong
    /// corner. (Tuner X generated code passes FL, FR, BL, BR.)
    ///
    /// Units: drive/steer position/velocity stream as raw MOTOR (rotor)
    /// rotations, tagged unitKind="motorRotations"; the desktop converts
    /// to wheel/azimuth radians from the sidecar steerGearRatio /
    /// driveGearRatio. Rotor signals are used because the CTRE swerve
    /// API sets SensorToMechanismRatio on both motors, so
    /// GetPosition()/GetVelocity() already report mechanism rotations
    /// and tagging those as motor rotations would divide by the gear
    /// ratio twice. The one casualty: position/velocity setpoint
    /// demands are mechanism rotations on a swerve Talon and cannot be
    /// re-tagged without the ratio, so cmdDemand streams NaN for
    /// closed-loop position/velocity/MotionMagic modes (cmdMode still
    /// streams; voltage/duty/current demands stream normally).
    /// appliedVolts -- the primary replay input -- is unaffected.
    template <typename DrivetrainT>
    void AddSwerve(BananaSimRecorder& rec, std::string name, DrivetrainT& drivetrain)
    {
        if (drivetrain.GetModules().size() != 4)
        {
            // Recorder schema is fixed at 4 modules (FL/FR/BL/BR).
            return;
        }
        auto cached = std::make_shared<detail::CachedSwerve<DrivetrainT>>(drivetrain);
        rec.AddSwerve(std::move(name), [cached] { return cached->Snapshot(); },
                      SampleUnits::MotorRotations);
        if (!rec.IsStarted())
        {
            rec.AddMainThreadUpdateHook([cached] { cached->Refresh(); });
        }
    }
} // namespace FRCBananaSim::RobotIntegration::ctre
