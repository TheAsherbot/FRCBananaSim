/**
 * @file RobotManifest.h
 * @brief Formal data structures for Robot Data Schema v1 manifest.json (Physical CAD hierarchy).
 */

#pragma once

#include <string>
#include <string_view>
#include <vector>
#include <glm/vec3.hpp>
#include <glm/mat3x3.hpp>
#include <glm/gtc/quaternion.hpp>

namespace FRCBananaSim::Robot::Schema
{
    /**
     * @struct MassSummary
     * @brief Overall robot mass and center-of-mass summary in WPILib NWU frame.
     */
    struct MassSummary
    {
        double totalMassKg = 0.0;
        glm::dvec3 centerOfMassM = { 0.0, 0.0, 0.0 };
    };

    /**
     * @struct InertiaTensor
     * @brief 3x3 symmetric rotational mass moments of inertia in link body frame (kg*m^2).
     */
    struct InertiaTensor
    {
        double ixx = 0.0;
        double iyy = 0.0;
        double izz = 0.0;
        double ixy = 0.0;
        double ixz = 0.0;
        double iyz = 0.0;

        /**
         * @brief Converts the inertia components into a standard symmetric 3x3 matrix.
         * @return 3x3 inertia matrix.
         */
        glm::dmat3 ToMatrix() const;

        /**
         * @brief Verifies whether the inertia tensor is strictly positive-definite via Sylvester's criterion.
         * @return True if all leading principal minors are strictly positive (> 1e-9).
         */
        bool IsPositiveDefinite() const;
    };

    /**
     * @struct ColliderDefinition
     * @brief Collision proxy geometry definition attached to a rigid link.
     */
    struct ColliderDefinition
    {
        std::string name;
        std::string type; ///< "box", "cylinder", "sphere", "capsule", "convex_hull", "mesh", "arc_ramp"
        glm::dvec3 originM = { 0.0, 0.0, 0.0 };
        glm::dquat rotationQuat = { 1.0, 0.0, 0.0, 0.0 };
        glm::dvec3 dimensionsM = { 0.0, 0.0, 0.0 }; ///< Box (dx, dy, dz), Cylinder/Sphere (r, h, 0)
        std::string material;
        std::string role = "structure"; ///< Legacy primary role ("structure", "ball_guide", "roller_housing", "ignore_ball", "bumper")
        std::vector<std::string> roles; ///< Combinable role/collision flags ("ball_guide", "structure", "roller_housing", "ignore_ball", "bumper", "ignore_ground", "ignore_field")
        bool ignoreGround = false;      ///< When true, collider ignores static Ground floor contacts while keeping field/dynamic collisions
        bool ignoreField = false;       ///< When true, collider ignores static NonMoving field wall/obstacle contacts while keeping floor/dynamic collisions
        std::string source;             ///< Schema v1.1: "cad_proxy", "auto_hulls", "manual"
        std::vector<glm::dvec3> pointsM; ///< Schema v1.1: vertex points for convex_hull

        // Arc ramp parameters (Schema v1.2 / type == "arc_ramp")
        double radiusM = 0.0;           ///< Arc curvature radius in meters
        double sweepAngleDeg = 0.0;     ///< Angular sweep span in degrees
        double startAngleDeg = 0.0;     ///< Starting angular offset in degrees
        double widthM = 0.0;            ///< Extrusion width along arc cylinder axis in meters
        double thicknessM = 0.00635;    ///< Material thickness of ramp plate in meters (default ~1/4 inch)
        glm::dvec3 axis = { 0.0, 1.0, 0.0 }; ///< Local cylinder axis direction (default +Y in NWU)

        /// Returns normalized active collider flags in canonical order.
        std::vector<std::string> GetNormalizedFlags() const;
        /// Returns true if the specified flag (e.g. "ball_guide", "structure", "ignore_ground") is active.
        bool HasRoleFlag(std::string_view flag) const;
        /// Enables or disables a collider flag and synchronizes role, roles, and ignoreGround.
        void SetRoleFlag(const std::string& flag, bool enabled);
        /// Synchronizes role and ignoreGround from active flags.
        void SyncRoleFields();
    };

    /**
     * @struct BodyDefinition
     * @brief Schema v1.1 per-body record from CAD exporter.
     */
    struct BodyDefinition
    {
        std::string name;
        std::string occurrence;
        std::string material;
        double massKg = 0.0;
        std::pair<glm::dvec3, glm::dvec3> aabbM;
        std::string meshNode;
        bool isProxy = false;
    };

    /**
     * @struct LinkDefinition
     * @brief Physical link in the robot kinematic tree.
     */
    struct LinkDefinition
    {
        std::string name;
        bool isRoot = false;
        double massKg = 0.0;
        glm::dvec3 centerOfMassM = { 0.0, 0.0, 0.0 };
        InertiaTensor inertiaTensor;
        std::string material;
        std::string visualMesh;
        std::vector<BodyDefinition> bodies;       ///< Schema v1.1 per-body records
        std::vector<ColliderDefinition> colliders; ///< Collision shapes / collisionGeometry
    };

    /**
     * @struct JointLimits
     * @brief Hard stop limits and compliance spring parameters for a joint.
     */
    struct JointLimits
    {
        bool hasLimits = false;
        double lower = 0.0;
        double upper = 0.0;
        std::string unit = "rad"; ///< "rad", "deg", "m"
        double springFrequencyHz = 40.0;
        double springDampingRatio = 1.0;
    };

    /**
     * @struct JointDefinition
     * @brief Kinematic joint connecting two links.
     */
    struct JointDefinition
    {
        std::string name;
        std::string type; ///< "prismatic", "revolute", "fixed"
        std::string parentLink;
        std::string childLink;
        glm::dvec3 originM = { 0.0, 0.0, 0.0 };
        glm::dvec3 axis = { 0.0, 0.0, 1.0 };
        JointLimits limits;
    };

    /**
     * @struct RobotManifest
     * @brief Complete parsed manifest.json physical specification.
     */
    struct RobotManifest
    {
        std::string schemaVersion = "1.0.0";
        std::string robotName;
        std::string units = "SI";
        std::string coordinateSystem = "NWU";
        MassSummary massSummary;
        std::vector<LinkDefinition> links;
        std::vector<JointDefinition> joints;

        /**
         * @brief Looks up a link definition by name.
         * @param linkName Unique link identifier.
         * @return Pointer to link definition, or nullptr if not found.
         */
        const LinkDefinition* FindLink(const std::string& linkName) const;
        LinkDefinition* FindLink(const std::string& linkName);

        /**
         * @brief Looks up a joint definition by name.
         * @param jointName Unique joint identifier.
         * @return Pointer to joint definition, or nullptr if not found.
         */
        const JointDefinition* FindJoint(const std::string& jointName) const;

        /**
         * @brief Returns the designated root link (base_link).
         * @return Pointer to the root link definition, or nullptr if none marked isRoot.
         */
        const LinkDefinition* GetRootLink() const;
    };
}