/**
 * @file RobotSidecar.h
 * @brief Formal data structures for Robot Data Schema v1 sidecar.json (Electromechanics & Sensors).
 */

#pragma once

#include "Robot/Schema/RobotManifest.h"
#include "Control/SimControlBoundary.h"

#include <array>
#include <string>
#include <vector>
#include <unordered_map>
#include <cmath>
#include <optional>
#include <glm/vec3.hpp>
#include <glm/geometric.hpp>
#include <glm/gtc/quaternion.hpp>

namespace FRCBananaSim::Robot::Schema
{
    struct RobotManifest;

    /**
     * @struct ElectricalConfig
     * @brief Lumped battery, bus resistance, brownout threshold, and regulated servo rail parameters.
     */
    struct ElectricalConfig
    {
        double openCircuitVoltageV = 12.6;
        double internalResistanceOhm = 0.023;
        double quiescentCurrentA = 1.5;
        double brownoutWarningV = 6.8;
        double brownoutShutoffV = 6.3;
        double brownoutRecoveryV = 7.5;

        // Regulated 6V / 5V Power Rail (RoboRIO 6V, REV SPM 6V, or FTC Hub)
        double regulatedRailVoltageV = 6.0;      ///< Default 6.0V
        double regulatedRailCurrentLimitA = 2.2;  ///< Default RoboRIO 2.2A limit
        double regulatedRailEfficiency = 0.88;    ///< Buck regulator efficiency
    };

    /**
     * @struct SwerveModuleConfig
     * @brief Electromechanical identification and CAN/PWM mapping for one swerve module.
     */
    /** Single module-location frame conversion shared by assembler and
     * playground: CAD XZ-plane positions (y~0) map to NWU (z, -x);
     * otherwise posM is already NWU XY. */
    inline glm::dvec2 ModuleLocationNWU(const glm::dvec3& posM)
    {
        if (std::abs(posM.y) < 1e-4 && (std::abs(posM.x) > 1e-4 || std::abs(posM.z) > 1e-4))
            return {posM.z, -posM.x};
        return {posM.x, posM.y};
    }

    struct SwerveModuleConfig
    {
        std::string name;
        glm::dvec3 posM = { 0.0, 0.0, 0.0 };
        uint32_t driveCanId = 0;
        uint32_t steerCanId = 0;
        uint32_t cancoderId = 0;
        std::string canBus = "rio";
        uint32_t drivePwmChannel = 0; ///< For servo-driven drive wheel
        uint32_t steerPwmChannel = 0; ///< For servo-driven steer azimuth
        bool driveMotorInverted = false; ///< Effective drive inversion for this module (no global XOR).
        bool steerMotorInverted = false; ///< Effective steer inversion for this module (command + rotor sign).
        bool cancoderInverted = false;   ///< Independent CANcoder direction (not coupled to steer inversion).
        double cancoderOffsetRot = 0.0;  ///< Device-frame offset: raw = wrap(sign*physical - offset). Equals robot-code magnet offset.
    };

    /**
     * @struct CustomMotorSpec
     * @brief Parametric electromechanical parameters for custom non-catalog DC motors.
     */
    struct CustomMotorSpec
    {
        double nominalVoltageV = 12.0;
        double stallTorqueNm = 5.0;
        double freeSpeedRpm = 6000.0;
        double stallCurrentA = 250.0;
        double freeCurrentA = 2.0;
    };

    /**
     * @struct CustomServoSpec
     * @brief Parametric electromechanical parameters for custom non-catalog PWM servos.
     */
    struct CustomServoSpec
    {
        double nominalVoltageV = 6.0;
        double stallTorqueKgCm = 20.0;
        double speedSecPer60Deg = 0.10;
        double stallCurrentA = 2.5;
        double freeCurrentA = 0.15;
        double travelRangeDeg = 300.0;
    };

    /**
     * @struct SwerveConfig
     * @brief Drivetrain chassis link, swerve module layout, and actuator configurations.
     */
    struct SwerveConfig
    {
        std::string chassisLink = "base_link";
        std::string driveActuatorType = "motor"; ///< "motor" or "servo"
        std::string steerActuatorType = "motor"; ///< "motor" or "servo"
        std::string driveMotorPreset = "KrakenX60";
        std::string steerMotorPreset = "KrakenX44";
        std::string driveServoPreset = "GoBildaSpeed";
        std::string steerServoPreset = "GoBildaTorque";
        CustomMotorSpec customDriveMotor;
        CustomMotorSpec customSteerMotor;
        CustomServoSpec customDriveServo;
        CustomServoSpec customSteerServo;
        double driveGearRatio = 5.27;
        double steerGearRatio = 26.0909;
        double driveEfficiency = 0.96;
        double steerEfficiency = 0.92;
        double wheelRadiusM = 0.0508;
        double driveStatorLimitA = 60.0;
        double driveSupplyLimitA = 40.0;
        double steerStatorLimitA = 40.0;
        double steerSupplyLimitA = 30.0;
        std::vector<SwerveModuleConfig> modules;
    };

    /**
     * @struct SpringAssistConfig
     * @brief Mechanical counterbalance spring configuration (e.g., constant-force elevator spring).
     */
    struct SpringAssistConfig
    {
        std::string type = "constant_force";
        double forceN = 0.0;
    };

    /**
     * @struct ControllerConfig
     * @brief Hardware motor controller specification (TalonFX, SparkMax, etc.).
     */
    struct ControllerConfig
    {
        std::string vendor = "CTRE_TalonFX";
        uint32_t canId = 0;
        std::string canBus = "rio";
        bool inverted = false;
        std::string role = "leader"; ///< "leader" or "follower"
    };

    /**
     * @struct ServoConfig
     * @brief Electromechanical parameters and PWM channel mapping for smart/hobby servos.
     */
    struct ServoConfig
    {
        std::string preset = "GoBildaTorque"; ///< e.g. "GoBildaTorque", "GoBildaSpeed", "SwyftSpeed"
        std::string mode = "positional";       ///< "positional" or "continuous"
        uint32_t pwmChannel = 0;               ///< PWM channel [0..15]
        double supplyVoltageV = 6.0;           ///< Regulated operating voltage (V)
        double travelRangeDeg = 300.0;         ///< Total rotational travel range (deg)
    };

    /**
     * @struct MechanismConfig
     * @brief High-level mechanism actuator parameters (elevators, arms, wrists, flywheels, intakes, differentials).
     */
    struct MechanismConfig
    {
        std::vector<std::string> targetJoints; ///< Array of 2 joint names (e.g. [pitch_joint, roll_joint]).
        std::string differentialType = "symmetric_bevel"; ///< "symmetric_bevel", "core_xy", "coupled_arm", "custom_matrix".
        std::vector<double> gearRatios;        ///< [Gp, Gr] for symmetric bevel.
        std::vector<std::vector<double>> couplingMatrix; ///< 2x2 matrix for custom_matrix.
        std::vector<double> coulombFrictions;  ///< [frictionJointA, frictionJointB].
        std::vector<double> viscousDampings;   ///< [dampingJointA, dampingJointB].
        std::vector<std::string> motorPresets; ///< For differential: [motorPresetA, motorPresetB].
        std::vector<CustomMotorSpec> customMotors; ///< For differential: [customMotorA, customMotorB].
        std::vector<CustomServoSpec> customServos; ///< For differential: [customServoA, customServoB].
        std::vector<std::string> actuatorTypes;    ///< For differential: [actuatorTypeA, actuatorTypeB].
        std::vector<double> statorCurrentLimits;   ///< For differential: [statorLimitA, statorLimitB].
        std::vector<double> supplyCurrentLimits;   ///< For differential: [supplyLimitA, supplyLimitB].

        std::string name;
        std::string role; ///< "elevator", "arm", "wrist", "turret", "four_bar", "flywheel", "intake", "differential"
        std::string actuatorType = "motor"; ///< "motor" (CAN motor) or "servo" (PWM servo)
        ServoConfig servo;                  ///< Primary servo configuration (for arm, elevator, wrist)
        std::vector<ServoConfig> servos;    ///< Multiple servo configs (for differential mechanisms)

        std::string targetJoint;
        std::string parentLink;
        std::string motorPreset = "KrakenX60";
        double gearRatio = 1.0;
        double efficiency = 1.0;
        double drumRadiusM = 0.0;            ///< Pitch radius for linear spool/sprocket (elevators)
        double rollerRadiusM = 0.0;          ///< Declared single-roller radius; see ResolveDeclaredRollers
        double rollerLengthM = 0.0;          ///< Declared single-roller length; see ResolveDeclaredRollers
        double maxDiameterExpansionM = 0.0;  ///< Max centrifugal diameter growth (m) for declared roller at >= expansionRefRpm
        double expansionRefRpm = 0.0;        ///< Roller shaft RPM where declared roller reaches maxDiameterExpansionM
        double flywheelInertiaKgm2 = 0.0;    ///< Flywheel rotor mass moment of inertia (flywheels)
        glm::dvec3 spinAxis = { 0.0, 1.0, 0.0 }; ///< Local spin axis (flywheels)
        std::string visualLink;              ///< Visual mesh entity name to rotate with flywheel
        glm::dvec3 mountOffsetM = { 0.0, 0.0, 0.0 }; ///< Mount translation offset relative to joint/parent (flywheels/intakes)
        double statorCurrentLimitA = 60.0;
        double supplyCurrentLimitA = 40.0;
        double coulombFriction = 0.0;
        double viscousDamping = 0.0;
        CustomMotorSpec customMotor;
        CustomServoSpec customServo;
        SpringAssistConfig springAssist;
        std::vector<ControllerConfig> controllers;
    };

    /**
     * @struct StageCouplingConfig
     * @brief Cascade elevator stage kinematic relation (x_k = multiplier * x_1).
     */
    struct StageCouplingConfig
    {
        std::string joint;
        double multiplier = 1.0;
    };

    /**
     * @struct FourBarCouplingConfig
     * @brief Four-bar kinematic loop closure parameters.
     */
    struct FourBarCouplingConfig
    {
        std::string crankJoint;
        std::string couplerJoint;
        std::string followerJoint;
        std::string closureParentLink;
        std::string closureChildLink;
        glm::dvec3 closureParentAnchorM = { 0.0, 0.0, 0.0 };
        glm::dvec3 closureChildAnchorM = { 0.0, 0.0, 0.0 };
        glm::dvec3 closureAxis = { 0.0, 1.0, 0.0 };
    };

    /**
     * @struct PowerCouplingConfig
     * @brief Unified mechanical power transmission coupling between two joints (gears, timing belts, chains, cables).
     */
    struct PowerCouplingConfig
    {
        std::string masterJoint;
        std::string slaveJoint;
        std::string transmissionType = "gear"; ///< "gear", "belt", "chain", "cable", "virtual_fourbar"
        double ratio = 1.0;                    ///< Kinematic velocity ratio (omega_slave / omega_master)
        bool inverted = false;                 ///< Inverts direction of slave relative to master
        double efficiency = 0.95;              ///< Mechanical torque transmission efficiency (0.0 to 1.0)
        double backlashRad = 0.0;              ///< Mechanical backlash / deadband play (rad or meters)
    };

    /**
     * @struct CouplingConfig
     * @brief Generic mechanical coupling entry in sidecar.json.
     */
    struct CouplingConfig
    {
        std::string name;
        std::string type; ///< "power_coupling", "elevator_cascade", "four_bar_loop"

        PowerCouplingConfig powerCoupling;
        std::vector<StageCouplingConfig> cascadeStages;
        FourBarCouplingConfig fourBar;
    };

    /**
     * @struct SensorConfig
     * @brief Sensory transducer specification (IMUs, CANcoders, analog sensors, I2C/SPI devices, limit switches).
     */
    struct SensorConfig
    {
        std::string name;
        std::string type; ///< "imu_pigeon2", "imu_navx", "cancoder", "beam_break", "limit_switch", "analog_input", "laser_can", "color_sensor", "rev_through_bore", "andymark_lidar3", "custom"
        std::string bus = "rio"; ///< "rio", "canivore", "i2c_onboard", "i2c_mxp", "spi", "analog", "dio_pwm"
        uint32_t canId = 0;
        uint32_t dioChannel = 0;
        uint32_t secondaryDioChannel = 0;     ///< Secondary DIO channel (e.g. Quadrature Channel B for REV Through Bore)
        uint32_t analogChannel = 0;     ///< AnalogIn channel [0..7] for potentiometers / pressure transducers
        uint32_t i2cAddress = 0;        ///< 7-bit I2C device address
        uint32_t attachToControllerCanId = 0; ///< Motor controller CAN ID for hard-wired limit switches or SPARK data port sensors
        std::string parentLink;
        std::string targetJoint;
        glm::dvec3 emitterM = { 0.0, 0.0, 0.0 };        ///< Beam break optical emitter point in parentLink frame (NWU).
        glm::dvec3 receiverM = { 0.0, 0.0, 0.0 };       ///< Beam break optical receiver point in parentLink frame (NWU).
        std::string limitDirection;     ///< "forward" or "reverse"
        double triggerMin = 0.0;
        double triggerMax = 0.0;
        bool normallyClosed = false;
        double debounceTimeS = 0.010;
        bool inverted = false;
        glm::dvec3 mountOffsetM = { 0.0, 0.0, 0.0 };
        glm::dquat mountRotationQuat = { 1.0, 0.0, 0.0, 0.0 };
        double gyroNoiseStdDevRadS = 0.0; // legacy, migrated
        double gyroBiasRandomWalkRadS2 = 0.0;
        double accelNoiseStdDevMS2 = 0.0;
        // Canonical sensor-noise parameters (Sensor Noise Plan v1)
        double gyroWhiteNoiseDensity = 0.0;
        double gyroBiasInstability = 0.0;
        double gyroBiasCorrelationTimeS = 300.0;
        double gyroInitialBiasStdDev = 0.0;
        double gyroScaleFactorErrorPpm = 0.0;
        double accelWhiteNoiseDensity = 0.0;
        double accelBiasStdDev = 0.0;
        double accelScaleFactorErrorPpm = 0.0;
        double encoderPositionNoiseStdDevRot = 0.0;
        double encoderVelocityNoiseStdDevRps = 0.0;
        double sensorToMechanismRatio = 1.0;
        uint32_t cpr = 4096;
        double offsetRad = 0.0;

        // Custom / vendor-specific metadata for arbitrary sensors
        std::unordered_map<std::string, double> customNumericParams;
        std::unordered_map<std::string, std::string> customStringParams;

        /**
         * @brief Clears REV Through Bore fields that do not belong to its
         * explicit encoder mode / hardware route.
         *
         * The configurator and serializer share this rule so switching
         * routes cannot leave stale I2C, quadrature, DIO, or SPARK-attach
         * fields behind. Missing/unknown modes are left untouched: strict
         * validation reports them instead of this helper inferring a mode.
         */
        void NormalizeRevThroughBoreFields()
        {
            if (type != "rev_through_bore") return;
            auto it = customStringParams.find("encoderMode");
            if (it == customStringParams.end()) return;
            if (it->second == "quadrature")
            {
                bus = "rio";
                i2cAddress = 0;
                attachToControllerCanId = 0;
            }
            else if (it->second == "duty_cycle")
            {
                secondaryDioChannel = 0;
                if (bus == "i2c_onboard" || bus == "i2c_mxp")
                {
                    dioChannel = 0;
                    attachToControllerCanId = 0;
                }
                else if (attachToControllerCanId > 0)
                {
                    bus = "rio";
                    dioChannel = 0;
                    i2cAddress = 0;
                }
                else
                {
                    bus = "rio";
                    i2cAddress = 0;
                }
            }
        }
    };

    /**
     * @struct UnmodeledBallastConfig
     * @brief Point-mass inertial ballast offset applied to a target link without a physical collision shape.
     */
    struct UnmodeledBallastConfig
    {
        std::string targetLink = "base_link";
        double massKg = 0.0;
        glm::dvec3 offsetM = { 0.0, 0.0, 0.0 };
    };

    /**
     * @struct MassReconciliationConfig
     * @brief Non-destructive physical bench scale adjustments and unmodeled ballast calibration.
     */
    struct MassReconciliationConfig
    {
        bool enabled = false;
        double linkMassMultiplier = 1.0;
        UnmodeledBallastConfig unmodeledBallast;
        std::unordered_map<std::string, double> linkMassOverrides; ///< Per-link mass override in kg
    };

    /**
     * @struct JointLimitOverride
     * @brief Override parameters for joint physical hardstops, compliance springs, parenting, and anchor origin.
     */
    struct JointLimitOverride
    {
        bool hasLimitOverride = true;
        bool hasLimits = true;
        double lower = 0.0;
        double upper = 0.0;
        std::string unit = "rad"; ///< "rad", "deg", "m"

        std::string parentLink;   ///< Optional parent link override (empty = inherit CAD manifest / mechanism).
        bool hasOriginOverride = false;
        glm::dvec3 originM = { 0.0, 0.0, 0.0 }; ///< Optional anchor origin override in effective parent-link NWU frame (m).
    };

    /**
     * @struct BumperConfig
     * @brief Parametric FRC bumper configuration for robots without CAD-modeled bumpers.
     */
    struct BumperConfig
    {
        bool enabled = false;                           ///< When true, physical bumper colliders and mass are injected.
        std::string targetLink = "";                    ///< Link to attach bumpers to (defaults to root/chassis).
        std::string shape = "box";                      ///< "box" (solid cuboid), "perimeter" (4 hollow sides), or "u_shape" (front cutout)
        double lengthM = 0.85;                          ///< Outer X length in meters (~33.5 in)
        double widthM = 0.85;                           ///< Outer Y width in meters (~33.5 in)
        double heightM = 0.127;                         ///< Bumper vertical height in meters (standard 5.0 in)
        double thicknessM = 0.0825;                     ///< Perimeter bumper thickness in meters (plywood + noodles, ~3.25 in)
        glm::dvec3 offsetM = { 0.0, 0.0, 0.09 };        ///< Center offset relative to targetLink NWU (default 0.09m above ground)
        double massKg = 6.0;                            ///< Total mass of the bumper set in kg (~13.2 lbs)
        std::string material = "bumper_fabric";         ///< Material for friction & restitution
        std::string color = "red";                      ///< "red", "blue", or custom hex

        // Cutout settings for "u_shape" (e.g. front ground intake opening)
        double cutoutWidthM = 0.40;                     ///< Width of the front opening cutout in meters (~15.7 in)
    };

    /**
     * @struct RollerConfig
     * @brief Declarative dynamic roller specification (Schema v1.1).
     */
    struct RollerConfig
    {
        std::string name;
        std::string link;
        std::string mechanism;
        std::string targetJoint;
        glm::dvec3 axisLocal = { 0.0, 1.0, 0.0 };
        glm::dvec3 centerLocalM = { 0.0, 0.0, 0.0 };
        glm::dvec3 mountOffsetM = { 0.0, 0.0, 0.0 };
        double radiusM = 0.0508;
        double lengthM = 0.3000;
        double maxDiameterExpansionM = 0.0;  ///< Max centrifugal diameter growth (m) at >= expansionRefRpm (0 = disabled)
        double expansionRefRpm = 0.0;        ///< Roller shaft RPM where maxDiameterExpansionM is reached (0 = default 1500 RPM)
        double coreRadiusM = 0.0;            ///< Solid inner hub/core radius (m) for compliant rollers (0 = auto)
        std::string surface = "silicone_green";
        bool rigid = false;
        double complianceK = 25000.0;
        double speedRatio = 1.0;
        bool inverted = false;
    };

    /**
     * @struct CollisionOverrideConfig
     * @brief Per-link collision geometry override (Schema v1.1).
     */
    struct CollisionOverrideConfig
    {
        std::string link;
        /// "auto_hulls" (manifest CAD colliders + extra), "custom_proxy"
        /// (extra only, manifest ignored; legacy alias "manual"), "none"
        /// (no collision), "box"/unknown (treated as auto_hulls).
        std::string mode = "auto_hulls";
        std::vector<std::string> excludeBodies;
        std::vector<ColliderDefinition> extra;
    };

    /// True when the mode keeps the manifest (CAD) colliders for the link.
    /// custom_proxy/manual and none drop them; every other mode (including
    /// unknown/absent) keeps them. Single source of truth for assembler,
    /// calibration reconstruction, and configurator preview/picking.
    inline bool CollisionModeUsesManifestColliders(const std::string& mode)
    {
        return mode != "custom_proxy" && mode != "manual" && mode != "none";
    }

    /// True when the mode keeps the sidecar extra colliders for the link.
    inline bool CollisionModeUsesExtraColliders(const std::string& mode)
    {
        return mode != "none";
    }

    /**
     * @struct BallPathConfig
     * @brief Intake-to-flywheel passage path for geometric clearance validation (Schema v1.1).
     */
    struct BallPathConfig
    {
        std::string pieceSpec = "Ball6Inch";
        std::vector<glm::dvec3> waypointsM;
        std::vector<std::string> expectedBeamBreaks;
        std::string exitMechanism = "Flywheel";
    };

    /**
     * @struct NetAnchorConfig
     * @brief One end of a net station cross-edge: a point rigidly attached to a link.
     *
     * pointM is in the named link's local NWU frame (same convention as roller
     * mount offsets), so the anchor follows that link wherever its joint takes
     * it. The two anchors of a station may sit on different links.
     */
    struct NetAnchorConfig
    {
        std::string link;
        glm::dvec3 pointM = { 0.0, 0.0, 0.0 }; ///< Link-local NWU (m)
    };

    /**
     * @struct NetStationConfig
     * @brief One ordered cross-edge of a net: the left-to-right line the fabric
     * is pinned along at this point of its run.
     *
     * A net is a strip through its stations in order: station 0 to station 1
     * is the first span, station 1 to station 2 the second, and so on. Any
     * number of stations >= 2 works, so a cover can start on one mechanism,
     * dip past another, and end on a third (e.g. basket side panels -> low
     * point before the shooter -> top of the intake).
     */
    struct NetStationConfig
    {
        std::string name;
        NetAnchorConfig left;
        NetAnchorConfig right;
    };

    /**
     * @struct NetConfig
     * @brief A flexible cover/net stretched between ordered anchor stations.
     *
     * Runtime model: each span between consecutive stations is subdivided
     * into segmentsPerSpan thin kinematic box colliders whose transforms are
     * recomputed from the live anchor world positions every physics step
     * (with a parabolic sag between stations). No cloth solver: the net is
     * a kinematic surface balls collide with, cheap enough for many robots.
     */
    struct NetConfig
    {
        std::string name;
        bool enabled = true;
        int segmentsPerSpan = 4;              ///< Box segments per span (1..32)
        double thicknessM = 0.01;             ///< Collider thickness (m)
        double sagM = 0.0;                    ///< Max mid-span droop below the station-to-station line (m)
        std::string material = "bumper_fabric";
        std::vector<NetStationConfig> stations;
    };

    /**
     * @brief Pure net strip geometry shared by the assembler, the
     * configurator preview, and tests.
     *
     * All inputs/outputs are in one caller-chosen frame (engine frame at
     * runtime, robot frame in the configurator) as long as `down` matches
     * that frame's gravity direction. Segment local axes: X = across the
     * strip (left -> right), Y = surface normal (thickness), Z = along the
     * strip (station i -> station i+1).
     */
    namespace NetGeometry
    {
        /** One station cross-edge in world space. */
        struct StationEdge
        {
            glm::dvec3 left{ 0.0 };
            glm::dvec3 right{ 0.0 };
        };

        /** Interpolated cross-edge at t in [0,1] across a span, drooped by
         * the parabolic sag profile sagM * 4t(1-t) along `down`. Sag is zero
         * at both stations and maximal at mid-span. */
        inline StationEdge EdgeAt(const StationEdge& a, const StationEdge& b,
                                  double t, double sagM, const glm::dvec3& down)
        {
            const double droop = sagM * 4.0 * t * (1.0 - t);
            StationEdge e;
            e.left = a.left + (b.left - a.left) * t + down * droop;
            e.right = a.right + (b.right - a.right) * t + down * droop;
            return e;
        }

        /** Pose of one segment box: center plus the orthonormal basis above.
         * Degenerate edges (zero width / zero span) fall back to axis-aligned
         * directions instead of producing NaNs. */
        struct SegmentPose
        {
            glm::dvec3 center{ 0.0 };
            glm::dquat rotation{ 1.0, 0.0, 0.0, 0.0 };
            double widthM = 0.0; ///< Live left-right distance at the segment center
        };

        inline SegmentPose PoseBetweenEdges(const StationEdge& e0, const StationEdge& e1)
        {
            const glm::dvec3 c0 = (e0.left + e0.right) * 0.5;
            const glm::dvec3 c1 = (e1.left + e1.right) * 0.5;
            const glm::dvec3 midLeft = (e0.left + e1.left) * 0.5;
            const glm::dvec3 midRight = (e0.right + e1.right) * 0.5;

            SegmentPose pose;
            pose.center = (c0 + c1) * 0.5;
            pose.widthM = glm::length(midRight - midLeft);

            glm::dvec3 xAxis = midRight - midLeft;
            glm::dvec3 zAxis = c1 - c0;
            const double xLen = glm::length(xAxis);
            const double zLen = glm::length(zAxis);
            xAxis = (xLen > 1e-9) ? xAxis / xLen : glm::dvec3(1.0, 0.0, 0.0);
            zAxis = (zLen > 1e-9) ? zAxis / zLen : glm::dvec3(0.0, 0.0, 1.0);

            // Orthonormalize: normal from width x span, then re-derive span
            // so the basis is exact even when the strip twists.
            glm::dvec3 yAxis = glm::cross(zAxis, xAxis);
            const double yLen = glm::length(yAxis);
            if (yLen > 1e-9)
            {
                yAxis /= yLen;
                zAxis = glm::cross(xAxis, yAxis);
            }
            else
            {
                // Width parallel to span (fully twisted strip): keep width,
                // pick any perpendicular normal.
                const glm::dvec3 ref = (std::abs(xAxis.y) < 0.9)
                    ? glm::dvec3(0.0, 1.0, 0.0) : glm::dvec3(0.0, 0.0, 1.0);
                yAxis = glm::normalize(glm::cross(ref, xAxis));
                zAxis = glm::cross(xAxis, yAxis);
            }

            const glm::dmat3 basis(xAxis, yAxis, zAxis); // columns
            pose.rotation = glm::normalize(glm::quat_cast(basis));
            return pose;
        }

        /** Pose of segment `index` (0-based) of `segmentsPerSpan` in the span
         * from station edge a to station edge b. */
        inline SegmentPose SegmentPoseAt(const StationEdge& a, const StationEdge& b,
                                         int index, int segmentsPerSpan,
                                         double sagM, const glm::dvec3& down)
        {
            const double n = static_cast<double>(segmentsPerSpan > 0 ? segmentsPerSpan : 1);
            const StationEdge e0 = EdgeAt(a, b, static_cast<double>(index) / n, sagM, down);
            const StationEdge e1 = EdgeAt(a, b, static_cast<double>(index + 1) / n, sagM, down);
            return PoseBetweenEdges(e0, e1);
        }

        /** Strand quads for rendering a segment as netting instead of a
         * solid slab: longitudinal strands along Z spaced across the width
         * plus cross strands along X spaced along the span, each a flat
         * quad in the segment local frame (X across, Y normal, Z along).
         * Returns 4 corners per quad, wound consistently. Spacing and
         * strand half-width are meters; edges always get a strand. */
        inline std::vector<std::array<glm::dvec3, 4>> StrandQuadsLocal(
            const glm::dvec3& halfExtents, double spacingM, double strandHalfWidthM)
        {
            std::vector<std::array<glm::dvec3, 4>> quads;
            const double spacing = std::max(spacingM, 0.01);
            const double hw = std::max(strandHalfWidthM, 0.0005);
            const double hx = std::abs(halfExtents.x);
            const double hz = std::abs(halfExtents.z);
            auto strandPositions = [&](double half) {
                std::vector<double> pos;
                if (half <= hw) { pos.push_back(0.0); return pos; }
                const int count = std::max(2, static_cast<int>(std::lround(2.0 * half / spacing)) + 1);
                const double edge = half - hw; // edge strands stay inside the segment
                for (int i = 0; i < count; ++i)
                    pos.push_back(-edge + 2.0 * edge * static_cast<double>(i) / static_cast<double>(count - 1));
                return pos;
            };
            for (double x : strandPositions(hx))
                quads.push_back({ glm::dvec3(x - hw, 0.0, -hz), glm::dvec3(x + hw, 0.0, -hz),
                                  glm::dvec3(x + hw, 0.0, hz), glm::dvec3(x - hw, 0.0, hz) });
            for (double z : strandPositions(hz))
                quads.push_back({ glm::dvec3(-hx, 0.0, z - hw), glm::dvec3(hx, 0.0, z - hw),
                                  glm::dvec3(hx, 0.0, z + hw), glm::dvec3(-hx, 0.0, z + hw) });
            return quads;
        }

        /** World position of an anchor point given its link's world pose.
         * Frame-agnostic: point, linkPos, and the result share one frame
         * (NWU in the sidecar/configurator). */
        inline glm::dvec3 AnchorWorldPoint(const glm::dvec3& pointLocal,
                                           const glm::dvec3& linkPos,
                                           const glm::dquat& linkRot)
        {
            return linkPos + (linkRot * pointLocal);
        }

        /** Inverse of AnchorWorldPoint: express a world point in a link's
         * local frame. Used by configurator vertex picking to snapshot a
         * collider vertex into an anchor's EXISTING link frame: the anchor
         * keeps its link, only its point moves, and nothing stays attached
         * to the picked collider afterwards. */
        inline glm::dvec3 AnchorPointFromWorld(const glm::dvec3& worldPoint,
                                               const glm::dvec3& linkPos,
                                               const glm::dquat& linkRot)
        {
            return glm::inverse(glm::normalize(linkRot)) * (worldPoint - linkPos);
        }
    }

    /**
     * @brief Validates one net against the manifest, appending a clear error
     * per problem. Shared by the loader and the assembler so a sidecar built
     * in memory (configurator) fails the same way as one loaded from disk.
     * @return True when the net is spawnable.
     */
    bool ValidateNetConfig(const NetConfig& net, const RobotManifest& manifest,
                           std::vector<std::string>& errors);

    /**
     * @struct CameraIntrinsicsConfig
     * @brief Optical calibration & distortion model (Brown-Conrady) for a simulated camera.
     */
    struct CameraIntrinsicsConfig
    {
        uint32_t widthPx = 1280;
        uint32_t heightPx = 800;
        double fx = 0.0; ///< Focal length X (px); derived from horizontalFovDeg when <= 0
        double fy = 0.0; ///< Focal length Y (px); derived from verticalFovDeg when <= 0
        double cx = 0.0; ///< Principal point X (px); defaults to widthPx * 0.5 when <= 0
        double cy = 0.0; ///< Principal point Y (px); defaults to heightPx * 0.5 when <= 0
        double horizontalFovDeg = 82.0;
        double verticalFovDeg = 56.2;
        double k1 = -0.11;
        double k2 = 0.03;
        double k3 = 0.0;
        double p1 = 0.0;
        double p2 = 0.0;
    };

    /**
     * @struct CameraOpticsConfig
     * @brief Shutter, exposure, sensor noise, black level, and bloom parameters.
     */
    struct CameraOpticsConfig
    {
        std::string shutterMode = "global"; ///< "global" or "rolling"
        double rollingShutterReadoutS = 0.0; ///< Total sensor readout duration for rolling shutter (s)
        double exposureTimeMs = 4.0;
        double gain = 1.0;
        double blackLevel = 0.0;
        double sensorNoiseStdDev = 0.015;
        double bloomIntensity = 0.15;

        // Block 11 Latency & Jitter Model
        std::string latencyPreset = "hardware_typical"; ///< "ideal_zero", "hardware_typical", "systemcore_loaded", "custom"
        double extraPipelineDelayMs = 14.0;
        double latencyJitterMs = 2.5;
        double frameDropPct = 0.0;
    };

    /// AprilTag families offered by Limelight/PhotonVision pipelines (FRC uses tag36h11).
    inline constexpr const char* kAprilTagFamilies[] = {
        "tag36h11", "tag16h5", "tag25h9",
        "tagCircle21h7", "tagCircle49h12", "tagCustom48h12",
        "tagStandard41h12", "tagStandard52h13"
    };
    inline bool IsKnownAprilTagFamily(const std::string& family)
    {
        for (const char* f : kAprilTagFamilies)
        {
            if (family == f) return true;
        }
        return false;
    }

    /**
     * @struct VisionPipelineConfig
     * @brief Configuration for one Limelight-compatible vision pipeline slot (0..9).
     */
    struct VisionPipelineConfig
    {
        int index = 0;
        std::string name = "AprilTag";
        std::string type = "apriltag"; ///< "apriltag", "detector", "color", "classifier", "python_snapscript"
        bool jsonDumpEnabled = false;
        std::string tagFamily = "tag36h11";
        double decimate = 1.0;
        bool enableMegaTag2 = true;
        int imuMode = 0;
        std::vector<std::string> targetClasses;
        double minAreaPct = 0.02;
        double maxAreaPct = 100.0;
        std::array<double, 3> hsvMin{ 20.0, 100.0, 100.0 };
        std::array<double, 3> hsvMax{ 38.0, 255.0, 255.0 };
        std::array<double, 4> cropRect{ -1.0, 1.0, -1.0, 1.0 };

        // Block 11 ONNX Neural Detector / Classifier & Color Contour Filters
        std::string modelPath;
        std::string labelsPath;
        double confidenceThreshold = 0.5;
        double nmsIouThreshold = 0.45;
        int erosionSteps = 1;
        int dilationSteps = 1;
        double minAspectRatio = 0.1;
        double maxAspectRatio = 10.0;
        double minFullness = 0.1;
        std::string sortMode = "largest"; ///< "largest", "smallest", "leftmost", "rightmost", "closest"
    };

    /**
     * @struct RobotCameraConfig
     * @brief Sidecar specification for an onboard dedicated Limelight, SystemCore USB, or driver camera.
     */
    struct RobotCameraConfig
    {
        std::string name = "limelight";
        bool enabled = true;
        std::string cameraKind = "limelight_hw"; ///< "limelight_hw", "systemcore_usb", "driver_usb"
        std::string hardwarePreset = "limelight_3g"; ///< "limelight_2_plus", "limelight_3", "limelight_3a", "limelight_3g", "limelight_4", "arducam_ov9281", "arducam_ov9782", "arducam_ov2311", "innomaker_ov9281", "generic_usb_webcam", "custom"
        int systemcoreUsbPort = -1; ///< [0..3] when cameraKind == "systemcore_usb" (maps to limelightsc0..3)
        std::string ntTableName = "limelight";
        std::string parentLink; ///< NWU link frame (empty defaults to chassis/root link)
        glm::dvec3 mountOffsetM{ 0.0, 0.0, 0.0 }; ///< NWU meters in parentLink frame
        glm::dquat mountRotationQuat{ 1.0, 0.0, 0.0, 0.0 }; ///< NWU orientation
        double targetFps = 90.0;
        int activePipeline = 0;
        CameraIntrinsicsConfig intrinsics;
        CameraOpticsConfig optics;
        std::vector<VisionPipelineConfig> pipelines;
    };

    /**
     * @brief Populates sensor resolution, FOVs, shutter mode, baseline latency, and default FPS for a hardware preset.
     */
    void ApplyCameraHardwarePreset(RobotCameraConfig& cam, const std::string& preset);

    /**
     * @brief Applies a named latency/jitter preset ("ideal_zero", "hardware_typical", "systemcore_loaded", "custom").
     */
    void ApplyCameraLatencyPreset(CameraOpticsConfig& optics, const std::string& latencyPreset, const std::string& hardwarePreset);

    /**
     * @brief Estimates realistic hardware pipeline throughput FPS cap (Hz) from preset, resolution, pipeline type, and decimate.
     */
    double EstimatePipelineFpsCap(const RobotCameraConfig& cam, const VisionPipelineConfig* pipe);

    /**
     * @brief Validates camera configurations against the manifest and uniqueness constraints.
     * @return True if zero errors were encountered.
     */
    bool ValidateCameraConfigs(
        const std::vector<RobotCameraConfig>& cameras,
        const RobotManifest& manifest,
        std::vector<std::string>& errors);

    /**
     * @struct LinkManifestOverride
     * @brief CAD collider modifications and exclusions for a link (Schema v1.1).
     */
    struct LinkManifestOverride
    {
        std::string name;
        std::vector<std::string> removedColliders;
        std::vector<ColliderDefinition> modifiedColliders;
    };

    /**
     * @struct ManifestOverrides
     * @brief Manifest change list stored in sidecar.json (keeps raw manifest.json untouched).
     */
    struct ManifestOverrides
    {
        std::vector<LinkManifestOverride> links;

        const LinkManifestOverride* FindLinkOverride(const std::string& linkName) const;
        LinkManifestOverride* FindLinkOverride(const std::string& linkName);

        bool IsColliderRemoved(const std::string& linkName, const std::string& colliderName) const;
        const ColliderDefinition* FindModifiedCollider(const std::string& linkName, const std::string& colliderName) const;
        ColliderDefinition* FindModifiedCollider(const std::string& linkName, const std::string& colliderName);

        void RemoveCADCollider(const std::string& linkName, const std::string& colliderName);
        void RestoreCADCollider(const std::string& linkName, const std::string& colliderName);
        void ModifyCADCollider(const std::string& linkName, const ColliderDefinition& col);
        void RevertCADCollider(const std::string& linkName, const std::string& colliderName);
        void RevertLinkCADColliders(const std::string& linkName);
        bool IsLinkModified(const std::string& linkName) const;
    };

    /**
     * @struct RobotSidecar
     * @brief Complete parsed sidecar.json electromechanical and sensor specification.
     */
    struct RobotSidecar
    {
        std::string schemaVersion = "1.0.0";
        std::string targetManifest = "manifest.json";
        ElectricalConfig electrical;
        SwerveConfig swerve;
        std::vector<MechanismConfig> mechanisms;
        std::vector<CouplingConfig> couplings;
        std::vector<SensorConfig> sensors;
        MassReconciliationConfig massReconciliation;
        std::unordered_map<std::string, JointLimitOverride> jointOverrides;
        BumperConfig bumpers;
        std::vector<RollerConfig> rollers;
        std::vector<CollisionOverrideConfig> collisionOverrides;
        BallPathConfig ballPath;
        ManifestOverrides manifestOverrides;
        std::vector<NetConfig> nets;
        std::vector<RobotCameraConfig> cameras;

        /**
         * @brief Looks up a mechanism configuration by name.
         * @param mechanismName Unique mechanism identifier.
         * @return Pointer to mechanism config, or nullptr if not found.
         */
        const MechanismConfig* FindMechanism(const std::string& mechanismName) const;
        MechanismConfig* FindMechanism(const std::string& mechanismName);

        /**
         * @brief Looks up a sensor configuration by name.
         * @param sensorName Unique sensor identifier.
         * @return Pointer to sensor config, or nullptr if not found.
         */
        const SensorConfig* FindSensor(const std::string& sensorName) const;
        SensorConfig* FindSensor(const std::string& sensorName);

        /**
         * @brief Looks up a joint coupling by name.
         * @param couplingName Unique coupling identifier.
         * @return Pointer to coupling config, or nullptr if not found.
         */
        const CouplingConfig* FindCoupling(const std::string& couplingName) const;
        CouplingConfig* FindCoupling(const std::string& couplingName);

        /**
         * @brief Looks up a joint limit override by joint name.
         * @param jointName Unique joint identifier.
         * @return Pointer to override config, or nullptr if not found.
         */
        const JointLimitOverride* FindJointOverride(const std::string& jointName) const;
        JointLimitOverride* FindJointOverride(const std::string& jointName);

        /**
         * @brief Looks up a net/cover configuration by name.
         * @param netName Unique net identifier.
         * @return Pointer to net config, or nullptr if not found.
         */
        const NetConfig* FindNet(const std::string& netName) const;
        NetConfig* FindNet(const std::string& netName);

        const RobotCameraConfig* FindCamera(const std::string& cameraName) const;
        RobotCameraConfig* FindCamera(const std::string& cameraName);

        /**
         * @brief Computes effective limits for a joint, factoring in sidecar overrides over CAD defaults.
         * @param jointName Unique joint identifier.
         * @param manifest Loaded robot CAD manifest.
         * @return Active effective physical limits.
         */
        JointLimitOverride GetEffectiveLimits(const std::string& jointName, const RobotManifest& manifest) const;

        /**
         * @brief Resolves effective parent link for a joint from jointOverrides, then CAD manifest default.
         */
        std::string GetEffectiveJointParent(const std::string& jointName, const RobotManifest& manifest) const;

        /**
         * @brief Resolves effective joint anchor origin in NWU coordinates from jointOverrides, then CAD manifest default.
         */
        glm::dvec3 GetEffectiveJointOrigin(const std::string& jointName, const RobotManifest& manifest) const;
    };

    /**
     * @struct DeclaredRollerResolution
     * @brief Effective explicit roller list after declared-mechanism resolution.
     */
    struct DeclaredRollerResolution
    {
        std::vector<RollerConfig> rollers;        ///< Top-level rollers plus generated declared rollers
        std::vector<std::string> generatedNames;  ///< Names generated from mechanism fields (not top-level)
        std::vector<std::string> warnings;        ///< Partial/invalid declarations that generated nothing
    };

    /**
     * @brief Materializes declared mechanism roller geometry as explicit rollers.
     *
     * Two explicit declaration forms exist, and only these two:
     *  - Detailed: top-level sidecar.rollers entries (multi-shaft, per-shaft
     *    surface/compliance/speedRatio). If a mechanism has any top-level
     *    roller, that list is canonical for it and its mechanism roller
     *    fields generate nothing (deduplication).
     *  - Single-roller shorthand: a flywheel/intake mechanism declaring
     *    rollerRadius_m + rollerLength_m (with spinAxis/mountOffset_m/
     *    targetJoint/parentLink) generates exactly one explicit RollerConfig
     *    named "<mechanism>_DeclaredRoller" copying those declared values.
     *
     * No geometry is invented: a partial declaration (only one of
     * radius/length, or a zero spinAxis) generates nothing and warns.
     * Surface/compliance are not mechanism fields, so a generated roller
     * uses the same creation policy as the configurator's "Add Explicit
     * Roller" action (flywheel: neoprene_black/rigid; intake:
     * silicone_green, complianceK 25000); add a top-level roller to
     * customize them. Idempotent: resolving a sidecar whose generated
     * rollers were already materialized (e.g. by the loader migration, or
     * persisted by a configurator save) generates nothing further.
     */
    DeclaredRollerResolution ResolveDeclaredRollers(const RobotSidecar& sidecar);
}
