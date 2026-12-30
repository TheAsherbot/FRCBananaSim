/**
 * @file TireContactModel.cpp
 * @brief Implementation of tire radial compliance, Stribeck friction, and radial return plasticity.
 */

#include "Robot/Drivetrain/Model/TireContactModel.h"
#include <algorithm>
#include <cmath>

namespace FRCBananaSim::Robot::Drivetrain::Model
{
    TireContactModel::TireContactModel(const TireParams& params)
        : params(params)
    {}

    TireContactModel::TireContactModel()
        : params(TireParams{})
    {}

    double TireContactModel::CalculateNormalForce(double penetrationDepth, double penetrationVelocity, double deltaTime) const
    {
        if (penetrationDepth <= 1e-6)
        {
            return 0.0;
        }

        // Implicit normal force: N' = max(0.0, kt * d + ct * v_pen)
        double springForce = params.radialStiffness * penetrationDepth;
        double damperForce = params.radialDamping * penetrationVelocity;

        double normalForce = springForce + damperForce;
        return std::max(0.0, normalForce);
    }

    double TireContactModel::ComputeLoadFactor(double normalForce) const
    {
        if (std::abs(params.loadSensitivityBeta) <= 1e-9)
        {
            return 1.0;
        }
        const double referenceLoad = std::max(1.0, params.referenceNormalLoad);
        const double normalizedLoad = std::max(1.0, normalForce) / referenceLoad;
        return std::pow(normalizedLoad, -params.loadSensitivityBeta);
    }

    double TireContactModel::CalculateEffectiveFrictionWithLoadFactor(double slipSpeed, double loadFactor) const
    {
        double muVelocity;
        if (std::abs(params.muStatic - params.muKinetic) <= 1e-9)
        {
            muVelocity = params.muKinetic;
        }
        else if (slipSpeed == 0.0)
        {
            muVelocity = params.muStatic;
        }
        else
        {
            const double stribeckRatio = std::abs(slipSpeed) / std::max(1e-4, params.stribeckVelocity);
            const double srSq = stribeckRatio * stribeckRatio;
            const double decay = (srSq > 64.0) ? 0.0 : std::exp(-srSq);
            muVelocity = params.muKinetic + (params.muStatic - params.muKinetic) * decay;
        }
        return std::clamp(muVelocity * loadFactor, 0.1, 2.5);
    }

    double TireContactModel::CalculateEffectiveFrictionCoefficient(double slipSpeed, double normalForce) const
    {
        return CalculateEffectiveFrictionWithLoadFactor(slipSpeed, ComputeLoadFactor(normalForce));
    }

    EffectiveTireStiffness TireContactModel::CalculateEffectiveTangentialStiffnessWithMu(double normalForce, double mu,
        double wheelAxleInertia, double driveElectricalDamping, double driveStallTorqueOffset,
        double currentWheelSpin, const glm::vec2& bristleDeflection, double deltaTime) const
    {
        EffectiveTireStiffness result;

        if (normalForce <= 1e-3 || deltaTime <= 1e-7)
        {
            return result;
        }

        double kBristle = (mu * normalForce) / std::max(1e-5, params.preSlideDisplacement);

        // Critical damping for bristle: c = 2 * zeta * sqrt(k * m_eff)
        const double effectiveQuarterMass = std::max(0.5, params.effectiveQuarterMass);
        constexpr double bristleZeta = 0.707;
        double cBristle = 2.0 * bristleZeta * std::sqrt(kBristle * effectiveQuarterMass);
        double kEff = (kBristle * deltaTime) + cBristle;

        // Drive motor affine coupling elimination:
        // Lambda = J_w / dt + D + R^2 * k_eff
        double r = params.wheelRadius;
        double lambda = (wheelAxleInertia / deltaTime) + driveElectricalDamping + (r * r * kEff);

        // a = (J_w * omega / dt + tau0 + k * R * zx) / Lambda
        double numeratorA = (wheelAxleInertia * currentWheelSpin / deltaTime) + driveStallTorqueOffset + (kBristle * r * bristleDeflection.x);
        double a = numeratorA / lambda;

        // Longitudinal (X): Kx = kEff * (J_w / dt + D) / Lambda
        const double axleDenom = (wheelAxleInertia / deltaTime) + driveElectricalDamping;
        result.stiffnessX = kEff * axleDenom / lambda;
        result.interceptForce.x = (kEff * r * a) - (kBristle * bristleDeflection.x);

        // Raw tire & free-axle terms for exact saturated slip-direction projection
        result.rawStiffnessX = kEff;
        result.bristleForceX = -kBristle * bristleDeflection.x;
        result.wheelRadius = r;
        result.wheelAxleDenom = axleDenom;
        result.freeWheelLinearSpeed = (axleDenom > 1e-9)
            ? (r * (((wheelAxleInertia * currentWheelSpin / deltaTime) + driveStallTorqueOffset) / axleDenom))
            : (r * currentWheelSpin);
        result.isAxleLocked = false;

        // Lateral (Y): match UpdateFrictionAndState's kBristleY = lateralFrictionRatio * kBristle
        // and cBristleY = sqrt(lateralFrictionRatio) * cBristle.
        const double latRatio = std::max(1e-3, params.lateralFrictionRatio);
        if (std::abs(latRatio - 1.0) <= 1e-12)
        {
            result.stiffnessY = kEff;
            result.interceptForce.y = -kBristle * bristleDeflection.y;
        }
        else
        {
            const double kBristleY = kBristle * latRatio;
            const double cBristleY = 2.0 * bristleZeta * std::sqrt(kBristleY * effectiveQuarterMass);
            result.stiffnessY = (kBristleY * deltaTime) + cBristleY;
            result.interceptForce.y = -kBristleY * bristleDeflection.y;
        }

        return result;
    }

    EffectiveTireStiffness TireContactModel::CalculateEffectiveTangentialStiffness(double normalForce,
        double wheelAxleInertia, double driveElectricalDamping, double driveStallTorqueOffset,
        double currentWheelSpin, const glm::vec2& bristleDeflection, double deltaTime) const
    {
        if (normalForce <= 1e-3 || deltaTime <= 1e-7)
        {
            return EffectiveTireStiffness{};
        }
        return CalculateEffectiveTangentialStiffnessWithMu(normalForce,
            CalculateEffectiveFrictionCoefficient(0.0, normalForce),
            wheelAxleInertia, driveElectricalDamping, driveStallTorqueOffset,
            currentWheelSpin, bristleDeflection, deltaTime);
    }

    EffectiveTireStiffness TireContactModel::CalculateLockedTangentialStiffnessWithMu(double normalForce, double mu,
        const glm::vec2& bristleDeflection, double deltaTime) const
    {
        EffectiveTireStiffness result;

        if (normalForce <= 1e-3 || deltaTime <= 1e-7)
        {
            return result;
        }

        double kBristle = (mu * normalForce) / std::max(1e-5, params.preSlideDisplacement);

        const double effectiveQuarterMass = std::max(0.5, params.effectiveQuarterMass);
        constexpr double bristleZeta = 0.707;
        double cBristle = 2.0 * bristleZeta * std::sqrt(kBristle * effectiveQuarterMass);
        double kEff = (kBristle * deltaTime) + cBristle;

        result.stiffnessX = kEff;
        result.interceptForce.x = -kBristle * bristleDeflection.x;
        result.rawStiffnessX = kEff;
        result.bristleForceX = -kBristle * bristleDeflection.x;
        result.wheelRadius = params.wheelRadius;
        result.wheelAxleDenom = 0.0;
        result.freeWheelLinearSpeed = 0.0;
        result.isAxleLocked = true;

        const double latRatio = std::max(1e-3, params.lateralFrictionRatio);
        if (std::abs(latRatio - 1.0) <= 1e-12)
        {
            result.stiffnessY = kEff;
            result.interceptForce.y = -kBristle * bristleDeflection.y;
        }
        else
        {
            const double kBristleY = kBristle * latRatio;
            const double cBristleY = 2.0 * bristleZeta * std::sqrt(kBristleY * effectiveQuarterMass);
            result.stiffnessY = (kBristleY * deltaTime) + cBristleY;
            result.interceptForce.y = -kBristleY * bristleDeflection.y;
        }

        return result;
    }

    EffectiveTireStiffness TireContactModel::CalculateLockedTangentialStiffness(double normalForce,
        const glm::vec2& bristleDeflection, double deltaTime) const
    {
        if (normalForce <= 1e-3 || deltaTime <= 1e-7)
        {
            return EffectiveTireStiffness{};
        }
        return CalculateLockedTangentialStiffnessWithMu(normalForce,
            CalculateEffectiveFrictionCoefficient(0.0, normalForce),
            bristleDeflection, deltaTime);
    }

    glm::vec2 TireContactModel::UpdateFrictionAndStateWithPrecomputed(double normalForce, double loadFactor,
        const glm::vec2& slipVelocity, double deltaTime, TireContactState& inOutState,
        double* outSlipSpeed) const
    {
        if (normalForce <= 1e-3 || deltaTime <= 1e-7)
        {
            inOutState.normalForce = 0.0;
            inOutState.isGrounded = false;
            inOutState.saturationRatio = 0.0;
            inOutState.bristleDeflection = glm::vec2(0.0);
            if (outSlipSpeed) *outSlipSpeed = 0.0;
            return glm::vec2(0.0);
        }

        inOutState.normalForce = normalForce;
        inOutState.isGrounded = true;

        const bool zeroSlip = (slipVelocity.x == 0.0f && slipVelocity.y == 0.0f);
        if (zeroSlip && inOutState.bristleDeflection.x == 0.0f && inOutState.bristleDeflection.y == 0.0f)
        {
            inOutState.saturationRatio = 0.0;
            if (outSlipSpeed) *outSlipSpeed = 0.0;
            return glm::vec2(0.0f);
        }

        const double slipSpeed = zeroSlip ? 0.0 : glm::length(slipVelocity);
        if (outSlipSpeed) *outSlipSpeed = slipSpeed;
        const double muX = CalculateEffectiveFrictionWithLoadFactor(slipSpeed, loadFactor);
        const double invPreSlide = 1.0 / std::max(1e-5, params.preSlideDisplacement);

        // Bristle dynamic parameters
        const double kBristleX = (muX * normalForce) * invPreSlide;
        const double effectiveQuarterMass = std::max(0.5, params.effectiveQuarterMass);
        constexpr double bristleZeta = 0.707;
        const double cBristleX = 2.0 * bristleZeta * std::sqrt(kBristleX * effectiveQuarterMass);
        const double kEffX = (kBristleX * deltaTime) + cBristleX;

        const double latRatio = params.lateralFrictionRatio;
        const bool isotropic = (std::abs(latRatio - 1.0) <= 1e-12);
        const double muY = isotropic ? muX : (muX * latRatio);
        const double kBristleY = isotropic ? kBristleX : ((muY * normalForce) * invPreSlide);
        const double cBristleY = isotropic ? cBristleX : (2.0 * bristleZeta * std::sqrt(kBristleY * effectiveQuarterMass));
        const double kEffY = isotropic ? kEffX : ((kBristleY * deltaTime) + cBristleY);

        // Trial elastic force (reaction force on robot, opposing slip)
        glm::vec2 trialForce;
        trialForce.x = -((kBristleX * inOutState.bristleDeflection.x) + (kEffX * slipVelocity.x));
        trialForce.y = -((kBristleY * inOutState.bristleDeflection.y) + (kEffY * slipVelocity.y));

        // Elliptical yield surface evaluation
        const double limitX = std::max(1e-3, muX * normalForce);
        const double limitY = isotropic ? limitX : std::max(1e-3, muY * normalForce);

        double normX = trialForce.x / limitX;
        double normY = trialForce.y / limitY;
        double saturationNorm = std::sqrt((normX * normX) + (normY * normY));
        inOutState.saturationRatio = saturationNorm;

        glm::vec2 finalForce = trialForce;

        if (saturationNorm > 1.0)
        {
            // Radial return plasticity projection
            finalForce.x /= saturationNorm;
            finalForce.y /= saturationNorm;

            // Radial return applies to the elastic bristle state only.
            // The damper term is instantaneous, not stored state: inverting
            // it into deflection makes |z| grow with slip velocity, and the
            // implicit wheel update then feeds k*z back as unbounded torque
            // (wheel-speed explosion under sustained wheelspin). Projecting
            // z = -F/k keeps |z| within the pre-slide displacement ellipse.
            inOutState.bristleDeflection.x = -finalForce.x / kBristleX;
            inOutState.bristleDeflection.y = -finalForce.y / kBristleY;
        }
        else
        {
            // Elastic stick phase: step bristle deflection
            inOutState.bristleDeflection.x += deltaTime * slipVelocity.x;
            inOutState.bristleDeflection.y += deltaTime * slipVelocity.y;
        }

        return finalForce;
    }

    glm::vec2 TireContactModel::UpdateFrictionAndState(double normalForce, const glm::vec2& slipVelocity,
        double deltaTime, TireContactState& inOutState) const
    {
        return UpdateFrictionAndStateWithPrecomputed(
            normalForce,
            (normalForce > 1e-3) ? ComputeLoadFactor(normalForce) : 1.0,
            slipVelocity, deltaTime, inOutState, nullptr);
    }

    const TireParams& TireContactModel::GetParams() const
    {
        return params;
    }

    void TireContactModel::SetMassReference(double referenceNormalLoadN, double effectiveQuarterMassKg)
    {
        params.referenceNormalLoad = std::max(1.0, referenceNormalLoadN);
        params.effectiveQuarterMass = std::max(0.5, effectiveQuarterMassKg);
    }
}