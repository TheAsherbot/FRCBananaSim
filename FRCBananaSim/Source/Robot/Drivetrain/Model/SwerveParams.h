/**
 * @file SwerveParams.h
 * @brief Configuration parameters and explicit preset for 6-DOF swerve drivetrain mechanics, tire contacts, motors, and servos.
 */

#pragma once

#include "Actuation/DCMotorModel.h"
#include "Actuation/ServoModel.h"
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/mat3x3.hpp>
#include <array>
#include <cstdint>
#include <string>

namespace FRCBananaSim::Robot::Drivetrain::Model
{
    /**
     * @enum ModuleActuatorType
     * @brief Actuator source for swerve steer or drive (DC motor or PWM servo).
     */
    enum class ModuleActuatorType : uint8_t
    {
        DCMotor = 0, ///< High-power 12V brushless DC motor (Kraken, Falcon, NEO, etc.)
        Servo = 1    ///< 5V/6V smart servo or continuous gearmotor (goBILDA, Swyft, Axon)
    };

    /**
     * @struct ChassisParams
     * @brief Mass properties and geometric dimensions of the complete robot.
     */
    struct ChassisParams
    {
        double mass = 0.0;                                            ///< Total nominal robot mass (kg).
        glm::vec3 dimensions{ 0.0, 0.0, 0.0 };                      ///< Width, Length, Height in meters (X=forward, Y=left, Z=up).
        glm::vec3 centerOfMassOffset{ 0.0, 0.0, 0.0 };                 ///< Center of mass offset from geometric hub center (m).
        double centerOfMassHeight = 0.0;                              ///< Height of CG above ground plane (m).
        glm::mat3 inertiaTensor{ 0.0 };                                ///< 3x3 rotational inertia tensor about CG in NWU frame (kg*m^2).

        /**
         * @brief Converts the NWU rotational inertia tensor to Jolt engine coordinate frame (+X Right, +Y Up, +Z Forward).
         * @return 3x3 inertia tensor mapped to Jolt body coordinates.
         */
        glm::mat3 GetJoltInertiaTensor() const;
    };

    /**
     * @struct TireParams
     * @brief Radial compliance, bristle contact stiffness, and friction envelope parameters.
     */
    struct TireParams
    {
        double wheelRadius = 0.0;          ///< Standard 4-inch wheel radius (0.0508 m).
        double wheelWidth = 0.0;           ///< Wheel tread width (0.0381 m = 1.5 inch).
        double wheelMass = 0.0;              ///< Wheel rim + tread mass (kg).
        double wheelAxleInertia = 0.0;    ///< Rotational inertia about drive axle (kg*m^2).
        double radialStiffness = 0.0;       ///< Radial spring stiffness kt (N/m).
        double radialDamping = 0.0;        ///< Radial viscous damping ct (N*s/m).
        double preSlideDisplacement = 0.0;  ///< Bristle elastic deflection limit z_max (m).
        double muStatic = 0.0;               ///< Peak static carpet-wheel friction coefficient.
        double muKinetic = 0.0;              ///< Dynamic sliding friction coefficient.
        double stribeckVelocity = 0.0;       ///< Stribeck transition slip velocity (m/s).
        double loadSensitivityBeta = 0.0;    ///< Normal load sensitivity exponent mu(N) = mu0 * (N/Nref)^(-beta).
        double rollingResistance = 0.0;     ///< Rolling resistance coefficient Crr.
        double lateralFrictionRatio = 0.0;    ///< Anisotropic carpet ratio mu_y / mu_x (1.0 = isotropic).
        double referenceNormalLoad = 125.0;   ///< Nominal per-wheel static normal load N_ref = m*g/4 (N).
        double effectiveQuarterMass = 12.5;   ///< Quarter-chassis effective mass m/4 for bristle damping (kg).
    };

    /**
     * @struct SteerModuleParams
     * @brief Steer azimuth assembly electromechanics and friction.
     */
    struct SteerModuleParams
    {
        ModuleActuatorType actuatorType = ModuleActuatorType::DCMotor;
        Actuation::DCMotorModel motor; ///< MK5n steering motor.
        Actuation::ServoModel servo; ///< Steer smart servo.
        uint32_t pwmChannel = 0;                                                            ///< Steer PWM channel.
        double steerHousingInertia = 0.0;                                               ///< Physical azimuth housing inertia (kg*m^2).
        double coulombFrictionTorque = 0.0;                                                ///< Bearing and bevel gear static friction (N*m).
        double viscousDamping = 0.0;                                                      ///< Viscous drag (N*m / (rad/s)).
        double scrubEffectiveRadius = 0.012;                                              ///< Contact patch effective scrub arm radius (m).
        double scrubStaticToKineticRatio = 1.15;                                          ///< Static-to-kinetic Stribeck multiplier for steer scrub.
        double coupleRatio = 0.0;                                                         ///< Coaxial bevel gear coupling ratio (drive rotor rev / azimuth rev, CTRE kCoupleRatio).
        double voltageDeadbandV = 0.0;                                                    ///< ESC inverter dead-time / static voltage drop (V).
        double statorCurrentLimitA = 0.0;                                                 ///< Replay torque cap; 0 = logged limit.
    };

    /**
     * @struct DriveModuleParams
     * @brief Drive wheel gearbox electromechanics and axle friction.
     */
    struct DriveModuleParams
    {
        ModuleActuatorType actuatorType = ModuleActuatorType::DCMotor;
        Actuation::DCMotorModel motor; ///< MK5n R3 drive motor.
        Actuation::ServoModel servo; ///< Continuous drive servo.
        uint32_t pwmChannel = 0;                                                         ///< Drive PWM channel.
        double coulombFrictionTorque = 0.0;                                              ///< Drive train static Coulomb friction at wheel axle (N*m).
        double viscousDamping = 0.0;                                                     ///< Drive train viscous damping at wheel axle (N*m*s/rad).
        double voltageDeadbandV = 0.0;                                                   ///< ESC inverter dead-time / static voltage drop (V).
        double statorCurrentLimitA = 0.0; ///< Replay torque cap; 0 = logged limit.
    };

    /**
     * @struct ModulePlacement
     * @brief Spatial location and hardware IDs of an individual swerve module.
     * Expressed in WPILib NWU frame relative to robot center (+X Forward, +Y Left).
     */
    struct ModulePlacement
    {
        std::string name;
        uint32_t moduleIndex = 0;
        glm::vec2 locationOnChassis{ 0.0f, 0.0f }; ///< Offset from chassis center: (X = Forward, Y = Left).
        uint32_t driveCANId = 0;
        uint32_t steerCANId = 0;
        uint32_t canCoderId = 0;
        uint32_t drivePwmChannel = 0;
        uint32_t steerPwmChannel = 0;
        bool driveMotorInverted = false; ///< Determines per-module coaxial bevel coupling sign (+1 uninverted, -1 inverted).
    };

    /**
     * @struct SwerveDrivetrainConfig
     * @brief Complete configuration blueprint for the 4-module swerve drivetrain.
     */
    struct SwerveDrivetrainConfig
    {
        ChassisParams chassis;
        TireParams tire;
        SteerModuleParams steer;
        DriveModuleParams drive;
        std::array<ModulePlacement, 4> modules;

        /**
         * @brief Factory creating reference SDS MK5n R3 swerve configuration (Kraken X60 / X44).
         * @return Standard MK5n R3 configuration configured with reference mass and gearboxes.
         */
        static SwerveDrivetrainConfig CreateMK5nR3Reference();

    };
}
