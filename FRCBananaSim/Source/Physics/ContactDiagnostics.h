/**
 * @file ContactDiagnostics.h
 * @brief Pure (Jolt-free) types and math for opt-in contact-force
 *        diagnostics: body identity, contact categorization, per-step
 *        aggregates, worst-contact tracking, and impulse estimates.
 *
 * Purpose: when the robot is pushed around by something that should not
 * be able to push it (e.g. balls trapped in the basket under the net),
 * one recording run should identify the exact force source, magnitude,
 * direction, and colliders involved. Jolt does not expose solver
 * impulses through the contact listener, so impulse columns are
 * ESTIMATES derived from manifold penetration, relative velocity, and
 * effective mass; they are labeled as estimates everywhere they appear.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace FRCBananaSim::Physics::ContactDiag
{
    /** What a registered Jolt body represents, for contact categorization. */
    enum class BodyKind : uint8_t
    {
        Unknown = 0,
        GamePiece,   ///< Dynamic game piece (ball).
        Chassis,     ///< A robot's dynamic root/chassis body.
        RobotLink,   ///< Kinematic mechanism link of a robot.
        NetSegment,  ///< Kinematic net/cover segment of a robot.
        Field,       ///< Static field collider.
        Ground,      ///< Static ground/floor body.
    };

    inline const char* BodyKindName(BodyKind kind)
    {
        switch (kind)
        {
        case BodyKind::GamePiece:  return "game_piece";
        case BodyKind::Chassis:    return "chassis";
        case BodyKind::RobotLink:  return "robot_link";
        case BodyKind::NetSegment: return "net_segment";
        case BodyKind::Field:      return "field";
        case BodyKind::Ground:     return "ground";
        default:                   return "unknown";
        }
    }

    /** Debug identity registered for a Jolt body. */
    struct BodyDebugInfo
    {
        BodyKind kind = BodyKind::Unknown;
        int robotSlot = -1;      ///< Owning robot slot, -1 = none.
        std::string name;        ///< Link / net / field collider name.
    };

    /**
     * Contact categories relative to the focus robot (slot 0 in Main).
     * The split that matters for the trapped-ball investigation:
     * PieceChassis is the only piece category whose reaction reaches the
     * swerve plant directly; PieceOwnLink/PieceOwnNet reactions are
     * absorbed by kinematic bodies (infinite mass) and never reach the
     * plant, so a large PieceOwnLink/PieceOwnNet penetration load with a
     * matching PieceChassis load is the squeeze-ejection signature.
     */
    enum class Category : uint8_t
    {
        PieceChassis = 0,   ///< Game piece vs focus chassis (reaction reaches plant).
        PieceOwnLink,       ///< Game piece vs focus kinematic link (reaction absorbed).
        PieceOwnNet,        ///< Game piece vs focus net segment (reaction absorbed).
        PieceOtherRobot,    ///< Game piece vs another robot's chassis/link/net.
        PieceField,         ///< Game piece vs field collider.
        PieceGround,        ///< Game piece vs ground.
        PiecePiece,         ///< Game piece vs game piece.
        ChassisField,       ///< Focus chassis vs field collider (wedging suspect).
        ChassisGround,      ///< Focus chassis vs ground.
        ChassisOtherRobot,  ///< Focus chassis vs another robot.
        Other,              ///< Everything else.
        Count
    };

    inline constexpr size_t kCategoryCount =
        static_cast<size_t>(Category::Count);

    inline const char* CategoryName(Category category)
    {
        switch (category)
        {
        case Category::PieceChassis:      return "piece_chassis";
        case Category::PieceOwnLink:      return "piece_own_link";
        case Category::PieceOwnNet:       return "piece_own_net";
        case Category::PieceOtherRobot:   return "piece_other_robot";
        case Category::PieceField:        return "piece_field";
        case Category::PieceGround:       return "piece_ground";
        case Category::PiecePiece:        return "piece_piece";
        case Category::ChassisField:      return "chassis_field";
        case Category::ChassisGround:     return "chassis_ground";
        case Category::ChassisOtherRobot: return "chassis_other_robot";
        default:                          return "other";
        }
    }

    inline bool IsRobotKind(BodyKind kind)
    {
        return kind == BodyKind::Chassis || kind == BodyKind::RobotLink ||
               kind == BodyKind::NetSegment;
    }

    /**
     * Interior piece-vs-chassis contact rejection.
     *
     * The chassis (root link) collider is built from convex hulls
     * (auto_hulls), so it fills the basket cavity solid: a ball resting
     * in the basket is deep inside the chassis hull even though the
     * kinematic link/net/roller colliders contain it correctly. The
     * solver then ejects the ball every step and the reaction shoves
     * the chassis/plant (Playground log 2026-12-15: 24 balls, no drive
     * input, robot crept 73 mm; piece_chassis worst penetration mean
     * 36.6 mm, max 72.1 mm, while piece_own_net penetration max was
     * 1.9 mm and piece_own_link ~0).
     *
     * A genuine surface contact (ball on bumper/structure) penetrates
     * only a few mm; an interior hull contact penetrates tens of mm.
     * 12 mm sits >6x above the observed surface maximum and ~1/3 of
     * the observed interior mean, so it separates the two populations
     * with margin on both sides. Surface contacts at or below the
     * threshold keep full two-way reaction.
     */
    inline constexpr double kInteriorPieceChassisPenetrationM = 0.012;

    /**
     * Closing-speed gate for the rejection above. A fast ball shot at
     * the robot can penetrate past the threshold in one 5 ms step
     * (10 m/s = 50 mm/step) and must still collide, or it would tunnel
     * into the robot. Interior/resting balls close slowly, so only
     * reject when the closing speed along the normal is below this.
     * Separating contacts (positive relative normal velocity) are
     * always rejected when deep: the ball is already leaving.
     */
    inline constexpr double kInteriorPieceChassisMaxClosingSpeedMps = 1.5;

    /**
     * Supporting-contact exemption: a deep contact whose piece-out
     * normal points mostly up (y component above this) is the basket
     * floor hull facet carrying the ball, not a wall/ceiling squeeze.
     * Sensoring those removed the only floor support (declared
     * rollers are analytic-only and the ball can sit between them),
     * and bottom-layer balls fell through the hull to the carpet
     * (log 2026-12-15: piece_ground mean 10.29 of 19 balls, creep
     * fixed but basket empty). Floor contacts stay solid and settle
     * to static equilibrium; the continuous ejection came from the
     * stack being squeezed between floor, walls and net, and the
     * wall/ceiling half (normal.y <= 0.5, e.g. worst-contact mean
     * -0.44) is still rejected. Observed floor-facet normals:
     * mean y +0.66/+0.72/+0.64.
     */
    inline constexpr double kInteriorPieceChassisSupportNormalY = 0.5;

    /**
     * True when a contact is a game piece deep inside a robot chassis
     * hull and should be rejected/sensored instead of solved.
     * relativeNormalVelocityMps follows the manifold convention:
     * (v2 - v1) . normal, closing is negative.
     * pieceOutNormalY is the y component of the direction that moves
     * the game piece out of the chassis shape (+normal if the piece
     * is body2, -normal if body1); mostly-up means floor support.
     */
    inline bool ShouldRejectInteriorPieceChassisContact(
        BodyKind kind1, BodyKind kind2, double penetrationM,
        double relativeNormalVelocityMps, double pieceOutNormalY = 0.0)
    {
        const bool pieceChassisPair =
            (kind1 == BodyKind::GamePiece && kind2 == BodyKind::Chassis) ||
            (kind1 == BodyKind::Chassis && kind2 == BodyKind::GamePiece);
        if (!pieceChassisPair) return false;
        if (!(penetrationM > kInteriorPieceChassisPenetrationM))
            return false;
        if (pieceOutNormalY > kInteriorPieceChassisSupportNormalY)
            return false; // basket floor support: keep solid
        return relativeNormalVelocityMps >
               -kInteriorPieceChassisMaxClosingSpeedMps;
    }

    /** Classify a contact pair relative to the focus robot slot. */
    inline Category Classify(const BodyDebugInfo& a, const BodyDebugInfo& b,
                             int focusSlot)
    {
        const bool aPiece = a.kind == BodyKind::GamePiece;
        const bool bPiece = b.kind == BodyKind::GamePiece;
        if (aPiece && bPiece) return Category::PiecePiece;
        if (aPiece || bPiece)
        {
            const BodyDebugInfo& other = aPiece ? b : a;
            switch (other.kind)
            {
            case BodyKind::Chassis:
                return other.robotSlot == focusSlot
                    ? Category::PieceChassis : Category::PieceOtherRobot;
            case BodyKind::RobotLink:
                return other.robotSlot == focusSlot
                    ? Category::PieceOwnLink : Category::PieceOtherRobot;
            case BodyKind::NetSegment:
                return other.robotSlot == focusSlot
                    ? Category::PieceOwnNet : Category::PieceOtherRobot;
            case BodyKind::Field:  return Category::PieceField;
            case BodyKind::Ground: return Category::PieceGround;
            default:               return Category::Other;
            }
        }
        const bool aFocusChassis =
            a.kind == BodyKind::Chassis && a.robotSlot == focusSlot;
        const bool bFocusChassis =
            b.kind == BodyKind::Chassis && b.robotSlot == focusSlot;
        if (aFocusChassis || bFocusChassis)
        {
            const BodyDebugInfo& other = aFocusChassis ? b : a;
            if (other.kind == BodyKind::Field)  return Category::ChassisField;
            if (other.kind == BodyKind::Ground) return Category::ChassisGround;
            if (IsRobotKind(other.kind) && other.robotSlot != focusSlot)
                return Category::ChassisOtherRobot;
        }
        return Category::Other;
    }

    /** Minimal 3-vector for diagnostics (engine frame unless noted). */
    struct Vec3d
    {
        double x = 0.0, y = 0.0, z = 0.0;
        Vec3d operator+(const Vec3d& o) const { return {x + o.x, y + o.y, z + o.z}; }
        Vec3d operator*(double s) const { return {x * s, y * s, z * s}; }
        double Length() const { return std::sqrt(x * x + y * y + z * z); }
    };

    /**
     * Impulse estimates for one contact manifold.
     *
     * approachImpulse: reduced-mass * closing speed along the normal
     * (the velocity-change part of the solver impulse).
     * penetrationImpulse: reduced-mass * penetration / dt (the
     * positional-correction part, upper-bound style: Jolt's Baumgarte
     * factor makes the real value a fraction of this, but a contact
     * that re-penetrates every step pays it every step, which is
     * exactly the continuous-force signature we are hunting).
     * frictionImpulse: combined friction coefficient * total normal.
     */
    struct ImpulseEstimate
    {
        double approachNs = 0.0;
        double penetrationNs = 0.0;
        double frictionNs = 0.0;
        double TotalNormalNs() const { return approachNs + penetrationNs; }
    };

    inline ImpulseEstimate EstimateImpulse(double penetrationM,
                                          double relativeNormalVelocityMps,
                                          double invMass1, double invMass2,
                                          double combinedFriction,
                                          double dtS)
    {
        ImpulseEstimate est;
        const double invMassSum = invMass1 + invMass2;
        if (invMassSum <= 0.0 || dtS <= 0.0) return est;
        const double reducedMass = 1.0 / invMassSum;
        const double closingSpeed = std::max(0.0, -relativeNormalVelocityMps);
        est.approachNs = reducedMass * closingSpeed;
        est.penetrationNs =
            reducedMass * std::max(0.0, penetrationM) / dtS;
        est.frictionNs =
            std::max(0.0, combinedFriction) * est.TotalNormalNs();
        return est;
    }

    /** Per-category aggregate over one physics step. */
    struct CategoryAggregate
    {
        uint32_t contactCount = 0;          ///< Manifolds seen this step.
        uint32_t contactPointCount = 0;     ///< Manifold points this step.
        double penetrationSumM = 0.0;       ///< Sum of manifold penetration depths.
        double penetrationMaxM = 0.0;       ///< Deepest manifold penetration.
        double approachImpulseEstNs = 0.0;  ///< Sum of approach impulse estimates.
        double penetrationImpulseEstNs = 0.0; ///< Sum of penetration impulse estimates.
        double frictionImpulseEstNs = 0.0;  ///< Sum of friction impulse estimates.
        /**
         * Vector sum of estimated normal impulse ON the focus chassis
         * for chassis categories; on the game piece for piece
         * categories; zero otherwise. Direction shows which way the
         * category is shoving the robot/ball.
         */
        Vec3d netImpulseEstNs{};

        void Add(double penetrationM, uint32_t pointCount,
                 const ImpulseEstimate& est, const Vec3d& impulseOnFocusNs)
        {
            ++contactCount;
            contactPointCount += pointCount;
            penetrationSumM += std::max(0.0, penetrationM);
            penetrationMaxM = std::max(penetrationMaxM, penetrationM);
            approachImpulseEstNs += est.approachNs;
            penetrationImpulseEstNs += est.penetrationNs;
            frictionImpulseEstNs += est.frictionNs;
            netImpulseEstNs = netImpulseEstNs + impulseOnFocusNs;
        }
    };

    /** One of the deepest contacts of the step, fully identified. */
    struct WorstContact
    {
        bool valid = false;
        Category category = Category::Other;
        double penetrationM = 0.0;
        Vec3d normalEngine{};          ///< Manifold normal (move body2 out).
        Vec3d pointEngine{};           ///< Contact point, engine frame.
        Vec3d pointRobotFrame{};       ///< Contact point in focus chassis frame.
        std::string body1Name;         ///< "kind:name" of manifold body 1.
        std::string body2Name;         ///< "kind:name" of manifold body 2.
        std::string subShapeRole;      ///< Role flags of the non-piece subshape.
        double ballSpeedMps = 0.0;     ///< Game-piece speed (0 if no piece).
        Vec3d ballVelocityEngine{};    ///< Game-piece velocity, engine frame.
        double relativeNormalVelocityMps = 0.0; ///< Closing speed is negative.
        double normalImpulseEstNs = 0.0;
    };

    inline constexpr size_t kWorstContactCount = 4;

    /**
     * Insert a candidate into the worst list (deepest penetration
     * first). Only chassis-involving and piece-vs-own-robot contacts
     * are candidates; the caller filters.
     */
    inline void ConsiderWorst(
        std::array<WorstContact, kWorstContactCount>& worst,
        const WorstContact& candidate)
    {
        if (!candidate.valid) return;
        for (size_t i = 0; i < worst.size(); ++i)
        {
            if (!worst[i].valid ||
                candidate.penetrationM > worst[i].penetrationM)
            {
                for (size_t j = worst.size() - 1; j > i; --j)
                    worst[j] = worst[j - 1];
                worst[i] = candidate;
                return;
            }
        }
    }

    /**
     * Everything captured for one Jolt physics step (200 Hz).
     * Chassis velocities are the Jolt body COM velocity in engine
     * frame: "before" is the velocity the swerve plant commanded
     * (midpoint handoff), "after" is post-contact, so the delta is
     * what contacts (plus gravity/damping, both zero for the chassis)
     * did to the robot this step.
     */
    struct ContactStepSample
    {
        bool valid = false;
        uint64_t stepIndex = 0;
        double dtS = 0.0;
        Vec3d chassisVelBeforeEngineMps{};
        Vec3d chassisVelAfterEngineMps{};
        Vec3d chassisAngVelBeforeEngineRadS{};
        Vec3d chassisAngVelAfterEngineRadS{};
        std::array<CategoryAggregate, kCategoryCount> categories{};
        std::array<WorstContact, kWorstContactCount> worst{};
        uint32_t ballsInsideRobot = 0;       ///< Piece centers inside own-robot bounds.
        double ballsInsideMaxSpeedMps = 0.0; ///< Fastest inside piece.
        double ballsInsideMaxPenetrationM = 0.0; ///< Deepest inside-piece vs own robot.
        /// Piece-vs-chassis contacts rejected/sensored this step as
        /// interior-hull contacts (see ShouldRejectInterior...).
        uint32_t pieceChassisRejectedInteriorCount = 0;
    };
}
