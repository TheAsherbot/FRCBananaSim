/**
 * @file StagedCalibrator.cpp
 * @brief Bounded Levenberg-Marquardt optimizer, Jacobi covariance estimator, and staged battery/swerve fitters.
 */

#include "Calibration/StagedCalibrator.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <numeric>
#include <thread>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
        constexpr double kPi = 3.14159265358979323846;

        double WrapAngleDiffRad(double a, double b)
        {
            double d = a - b;
            while (d > kPi) d -= 2.0 * kPi;
            while (d < -kPi) d += 2.0 * kPi;
            return d;
        }

        // Dense symmetric linear solver (Gaussian elimination with partial pivoting) for small N <= 16
        bool SolveLinearSystem(std::vector<std::vector<double>> A, std::vector<double> b, std::vector<double>& outX)
        {
            const size_t n = b.size();
            if (n == 0) return true;
            for (size_t i = 0; i < n; ++i)
            {
                size_t pivot = i;
                double maxAbs = std::abs(A[i][i]);
                for (size_t r = i + 1; r < n; ++r)
                {
                    if (std::abs(A[r][i]) > maxAbs)
                    {
                        maxAbs = std::abs(A[r][i]);
                        pivot = r;
                    }
                }
                if (maxAbs < 1e-18) return false;
                if (pivot != i)
                {
                    std::swap(A[i], A[pivot]);
                    std::swap(b[i], b[pivot]);
                }
                const double invDiag = 1.0 / A[i][i];
                for (size_t r = i + 1; r < n; ++r)
                {
                    const double factor = A[r][i] * invDiag;
                    if (factor == 0.0) continue;
                    for (size_t c = i; c < n; ++c)
                    {
                        A[r][c] -= factor * A[i][c];
                    }
                    b[r] -= factor * b[i];
                }
            }
            outX.assign(n, 0.0);
            for (size_t i = n; i-- > 0;)
            {
                double sum = b[i];
                for (size_t c = i + 1; c < n; ++c)
                {
                    sum -= A[i][c] * outX[c];
                }
                outX[i] = sum / A[i][i];
            }
            return true;
        }

        // Classic cyclic Jacobi eigendecomposition of an N x N real symmetric matrix
        void JacobiEigenSymmetric(
            std::vector<std::vector<double>> M,
            std::vector<double>& outEigenvalues,
            std::vector<std::vector<double>>& outEigenvectors)
        {
            const size_t n = M.size();
            outEigenvectors.assign(n, std::vector<double>(n, 0.0));
            for (size_t i = 0; i < n; ++i) outEigenvectors[i][i] = 1.0;

            for (int sweep = 0; sweep < 60; ++sweep)
            {
                double offDiagMax = 0.0;
                size_t p = 0, q = 0;
                for (size_t i = 0; i < n; ++i)
                {
                    for (size_t j = i + 1; j < n; ++j)
                    {
                        const double v = std::abs(M[i][j]);
                        if (v > offDiagMax)
                        {
                            offDiagMax = v;
                            p = i;
                            q = j;
                        }
                    }
                }
                if (offDiagMax < 1e-14) break;

                const double app = M[p][p];
                const double aqq = M[q][q];
                const double apq = M[p][q];
                const double tau = (aqq - app) / (2.0 * apq);
                const double t = (tau >= 0.0)
                    ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                    : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;

                M[p][p] = app - t * apq;
                M[q][q] = aqq + t * apq;
                M[p][q] = 0.0;
                M[q][p] = 0.0;

                for (size_t r = 0; r < n; ++r)
                {
                    if (r == p || r == q) continue;
                    const double mrp = M[r][p];
                    const double mrq = M[r][q];
                    M[r][p] = c * mrp - s * mrq;
                    M[p][r] = M[r][p];
                    M[r][q] = s * mrp + c * mrq;
                    M[q][r] = M[r][q];
                }
                for (size_t r = 0; r < n; ++r)
                {
                    const double vrp = outEigenvectors[r][p];
                    const double vrq = outEigenvectors[r][q];
                    outEigenvectors[r][p] = c * vrp - s * vrq;
                    outEigenvectors[r][q] = s * vrp + c * vrq;
                }
            }

            outEigenvalues.resize(n);
            for (size_t i = 0; i < n; ++i) outEigenvalues[i] = M[i][i];
        }

        double ComputeWeightedHuberCost(
            const std::vector<double>& measResiduals,
            const std::vector<double>& paramsSI,
            const std::vector<CalibratedParamSpec>& specs,
            const SolverOptions& opts,
            std::vector<double>& outIRLSWeights)
        {
            const size_t m = measResiduals.size();
            outIRLSWeights.assign(m, 1.0);
            double cost = 0.0;
            for (size_t i = 0; i < m; ++i)
            {
                const double r = measResiduals[i];
                const double ar = std::abs(r);
                if (ar <= opts.huberDelta)
                {
                    cost += 0.5 * r * r;
                    outIRLSWeights[i] = 1.0;
                }
                else
                {
                    cost += opts.huberDelta * (ar - 0.5 * opts.huberDelta);
                    outIRLSWeights[i] = opts.huberDelta / std::max(ar, 1e-12);
                }
            }
            for (size_t j = 0; j < paramsSI.size(); ++j)
            {
                const double sigmaP = std::max(specs[j].priorStd, 1e-6);
                const double diff = opts.priorWeight * (paramsSI[j] - specs[j].priorMean) / sigmaP;
                cost += 0.5 * diff * diff;
            }
            return cost;
        }

        void SetSwerveParamByKey(
            Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
            std::string_view key,
            double valSI)
        {
            if (key == "swerve.steer.coulombFrictionTorqueNm") cfg.steer.coulombFrictionTorque = valSI;
            else if (key == "swerve.steer.viscousDampingNmsPerRad") cfg.steer.viscousDamping = valSI;
            else if (key == "swerve.steer.housingInertiaKgM2") cfg.steer.steerHousingInertia = valSI;
            else if (key == "swerve.steer.scrubEffectiveRadiusM") cfg.steer.scrubEffectiveRadius = valSI;
            else if (key == "swerve.steer.scrubStaticToKineticRatio") cfg.steer.scrubStaticToKineticRatio = valSI;
            else if (key == "swerve.steer.coupleRatio") cfg.steer.coupleRatio = valSI;
            else if (key == "swerve.steer.voltageDeadbandV") cfg.steer.voltageDeadbandV = valSI;
            else if (key == "swerve.drive.coulombFrictionTorqueNm") cfg.drive.coulombFrictionTorque = valSI;
            else if (key == "swerve.drive.viscousDampingNmsPerRad") cfg.drive.viscousDamping = valSI;
            else if (key == "swerve.drive.voltageDeadbandV") cfg.drive.voltageDeadbandV = valSI;
            else if (key == "swerve.tire.rollingResistanceCoeff") cfg.tire.rollingResistance = valSI;
            else if (key == "swerve.tire.muStatic") cfg.tire.muStatic = valSI;
            else if (key == "swerve.tire.muKinetic") cfg.tire.muKinetic = valSI;
            else if (key == "swerve.tire.lateralFrictionRatio") cfg.tire.lateralFrictionRatio = valSI;
        }

        double GetSwerveParamByKey(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
            std::string_view key)
        {
            if (key == "swerve.steer.coulombFrictionTorqueNm") return cfg.steer.coulombFrictionTorque;
            if (key == "swerve.steer.viscousDampingNmsPerRad") return cfg.steer.viscousDamping;
            if (key == "swerve.steer.housingInertiaKgM2") return cfg.steer.steerHousingInertia;
            if (key == "swerve.steer.scrubEffectiveRadiusM") return cfg.steer.scrubEffectiveRadius;
            if (key == "swerve.steer.scrubStaticToKineticRatio") return cfg.steer.scrubStaticToKineticRatio;
            if (key == "swerve.steer.coupleRatio") return cfg.steer.coupleRatio;
            if (key == "swerve.steer.voltageDeadbandV") return cfg.steer.voltageDeadbandV;
            if (key == "swerve.drive.coulombFrictionTorqueNm") return cfg.drive.coulombFrictionTorque;
            if (key == "swerve.drive.viscousDampingNmsPerRad") return cfg.drive.viscousDamping;
            if (key == "swerve.drive.voltageDeadbandV") return cfg.drive.voltageDeadbandV;
            if (key == "swerve.tire.rollingResistanceCoeff") return cfg.tire.rollingResistance;
            if (key == "swerve.tire.muStatic") return cfg.tire.muStatic;
            if (key == "swerve.tire.muKinetic") return cfg.tire.muKinetic;
            if (key == "swerve.tire.lateralFrictionRatio") return cfg.tire.lateralFrictionRatio;
            return 0.0;
        }

        std::vector<CalibratedParamSpec> CollectSpecsForKeys(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
            const std::vector<std::string>& keys)
        {
            std::vector<CalibratedParamSpec> specs;
            specs.reserve(keys.size());
            for (const auto& k : keys)
            {
                if (const auto* s = CalibrationParameterRegistry::FindSpec(k))
                {
                    CalibratedParamSpec copy = *s;
                    copy.priorMean = GetSwerveParamByKey(baseCfg, k);
                    specs.push_back(copy);
                }
            }
            return specs;
        }

        void PopulateSubsystemCal(
            FitReport& report,
            const std::string& subsystemName,
            const CalibrationSourceHashes& currentHashes)
        {
            SubsystemCalibration sc;
            sc.enabled = true;
            sc.fitMode = "staged_lm_map";
            sc.sourceSha256 = currentHashes.GetSubsystemHash(subsystemName);
            for (const auto& p : report.parameters)
            {
                sc.parameters[p.key] = { p.valueSI, p.unit, p.valueSI, p.posteriorSigmaSI };
            }
            sc.residualRms["battery_V"] = report.afterHoldoutRms.batteryVoltageRmsV;
            sc.residualRms["steer_deg"] = report.afterHoldoutRms.steerPosRmsDeg;
            sc.residualRms["steer_degps"] = report.afterHoldoutRms.steerVelRmsDegps;
            sc.residualRms["chassis_mps"] = report.afterHoldoutRms.chassisSpeedRmsMps;
            sc.residualRms["mech_pos_SI"] = report.afterHoldoutRms.mechPosRmsSI;
            sc.residualRms["mech_vel_SI"] = report.afterHoldoutRms.mechVelRmsSI;
            report.toSubsystemCalibration = std::move(sc);
        }
    }

    FitReport BoundedLMOptimizer::Solve(
        const std::vector<CalibratedParamSpec>& activeSpecs,
        const std::vector<double>& initialParamsSI,
        const ResidualFn& residualFn,
        const SolverOptions& opts)
    {
        FitReport report;
        const size_t n = activeSpecs.size();
        if (n == 0 || initialParamsSI.size() != n)
        {
            report.warnings.push_back("Empty or mismatched parameter vector passed to BoundedLMOptimizer.");
            return report;
        }

        std::vector<double> theta(n);
        std::vector<double> scale(n);
        for (size_t j = 0; j < n; ++j)
        {
            theta[j] = std::clamp(initialParamsSI[j], activeSpecs[j].minBound, activeSpecs[j].maxBound);
            scale[j] = std::max(activeSpecs[j].priorStd, 1e-4 * std::max(1.0, std::abs(activeSpecs[j].priorMean)));
        }

        std::vector<double> r = residualFn(theta);
        const size_t m = r.size();
        std::vector<double> irlsWeights;
        double curCost = ComputeWeightedHuberCost(r, theta, activeSpecs, opts, irlsWeights);
        report.initialCost = curCost;

        double lambda = opts.initialLambda;

        for (int iter = 0; iter < opts.maxIterations; ++iter)
        {
            report.iterations = iter + 1;

            // Helper: evaluate all 2*n central-difference perturbations in parallel
            auto computeJacobian = [&](const std::vector<double>& baseTheta, bool normalizedScale,
                                       std::vector<std::vector<double>>& outJ)
            {
                outJ.assign(m, std::vector<double>(n, 0.0));
                struct PerturbJob
                {
                    size_t col = 0;
                    bool isPlus = true;
                    std::vector<double> params;
                };
                std::vector<PerturbJob> jobs;
                jobs.reserve(2 * n);
                std::vector<double> spans(n, 0.0);
                for (size_t j = 0; j < n; ++j)
                {
                    const double hNom = opts.finiteDiffRelEps * scale[j];
                    std::vector<double> tp = baseTheta;
                    std::vector<double> tm = baseTheta;
                    tp[j] = std::min(activeSpecs[j].maxBound, baseTheta[j] + hNom);
                    tm[j] = std::max(activeSpecs[j].minBound, baseTheta[j] - hNom);
                    spans[j] = tp[j] - tm[j];
                    if (spans[j] <= 1e-15) continue;
                    jobs.push_back({ j, true, std::move(tp) });
                    jobs.push_back({ j, false, std::move(tm) });
                }

                std::vector<std::vector<double>> plusRes(n);
                std::vector<std::vector<double>> minusRes(n);
                const unsigned int hw = std::thread::hardware_concurrency();
                const size_t numWorkers = (jobs.size() > 1 && hw > 1)
                    ? std::min<size_t>(jobs.size(), static_cast<size_t>(hw))
                    : 1;

                if (numWorkers <= 1)
                {
                    for (const auto& job : jobs)
                    {
                        auto res = residualFn(job.params);
                        if (job.isPlus) plusRes[job.col] = std::move(res);
                        else minusRes[job.col] = std::move(res);
                    }
                }
                else
                {
                    std::atomic<size_t> nextJob{ 0 };
                    std::vector<std::thread> workers;
                    workers.reserve(numWorkers);
                    for (size_t w = 0; w < numWorkers; ++w)
                    {
                        workers.emplace_back([&]()
                        {
                            while (true)
                            {
                                const size_t idx = nextJob.fetch_add(1, std::memory_order_relaxed);
                                if (idx >= jobs.size()) break;
                                const auto& job = jobs[idx];
                                auto res = residualFn(job.params);
                                if (job.isPlus) plusRes[job.col] = std::move(res);
                                else minusRes[job.col] = std::move(res);
                            }
                        });
                    }
                    for (auto& t : workers) t.join();
                }

                for (size_t j = 0; j < n; ++j)
                {
                    if (spans[j] <= 1e-15) continue;
                    const auto& rp = plusRes[j];
                    const auto& rm = minusRes[j];
                    const size_t lim = std::min(m, std::min(rp.size(), rm.size()));
                    const double invSpan = normalizedScale ? (scale[j] / spans[j]) : (1.0 / spans[j]);
                    for (size_t i = 0; i < lim; ++i)
                    {
                        outJ[i][j] = (rp[i] - rm[i]) * invSpan;
                    }
                }
            };

            // Compute M x N central-difference Jacobian in normalized scale coordinates
            std::vector<std::vector<double>> J;
            computeJacobian(theta, true, J);

            // Build Normal Equations H = J^T * W * J + P_prior and g = J^T * W * r + g_prior
            std::vector<std::vector<double>> H(n, std::vector<double>(n, 0.0));
            std::vector<double> g(n, 0.0);
            for (size_t i = 0; i < m; ++i)
            {
                const double wi = irlsWeights[i];
                const double ri = r[i];
                for (size_t a = 0; a < n; ++a)
                {
                    const double jia = J[i][a];
                    g[a] += wi * jia * ri;
                    for (size_t b = a; b < n; ++b)
                    {
                        H[a][b] += wi * jia * J[i][b];
                    }
                }
            }
            for (size_t a = 0; a < n; ++a)
            {
                for (size_t b = 0; b < a; ++b) H[a][b] = H[b][a];
                const double sigmaP = std::max(activeSpecs[a].priorStd, 1e-6);
                const double jp = opts.priorWeight * (scale[a] / sigmaP);
                const double rpPrior = opts.priorWeight * (theta[a] - activeSpecs[a].priorMean) / sigmaP;
                H[a][a] += jp * jp;
                g[a] += jp * rpPrior;
            }

            // Try trust-region steps
            bool accepted = false;
            for (int trial = 0; trial < 12; ++trial)
            {
                std::vector<std::vector<double>> dampedH = H;
                std::vector<double> negG(n);
                for (size_t a = 0; a < n; ++a)
                {
                    dampedH[a][a] += lambda * std::max(1.0, H[a][a]);
                    negG[a] = -g[a];
                }

                std::vector<double> stepU;
                if (!SolveLinearSystem(dampedH, negG, stepU))
                {
                    lambda *= 10.0;
                    continue;
                }

                std::vector<double> cand(n);
                double maxRelStep = 0.0;
                for (size_t j = 0; j < n; ++j)
                {
                    cand[j] = std::clamp(theta[j] + stepU[j] * scale[j],
                        activeSpecs[j].minBound, activeSpecs[j].maxBound);
                    maxRelStep = std::max(maxRelStep, std::abs(cand[j] - theta[j]) / scale[j]);
                }

                if (maxRelStep < opts.stepTol)
                {
                    report.converged = true;
                    accepted = true;
                    break;
                }

                std::vector<double> candR = residualFn(cand);
                std::vector<double> candW;
                const double candCost = ComputeWeightedHuberCost(candR, cand, activeSpecs, opts, candW);
                if (candCost < curCost)
                {
                    const double relGain = (curCost - candCost) / std::max(1e-12, curCost);
                    theta = std::move(cand);
                    r = std::move(candR);
                    irlsWeights = std::move(candW);
                    curCost = candCost;
                    lambda = std::max(1e-8, lambda * 0.3);
                    accepted = true;
                    if (relGain < opts.costRelTol)
                    {
                        report.converged = true;
                    }
                    break;
                }
                else
                {
                    lambda = std::min(1e9, lambda * 4.0);
                }
            }

            if (report.converged || !accepted)
            {
                if (!accepted && iter == 0) report.warnings.push_back("LM stalled at initial point.");
                else report.converged = true;
                break;
            }
        }

        report.finalCost = curCost;

        // Posterior covariance & Jacobi identifiability analysis in physical SI coordinates
        std::vector<std::vector<double>> Jsi(m, std::vector<double>(n, 0.0));
        {
            struct CovJob { size_t col; bool isPlus; std::vector<double> params; };
            std::vector<CovJob> jobs;
            jobs.reserve(2 * n);
            std::vector<double> spans(n, 0.0);
            for (size_t j = 0; j < n; ++j)
            {
                const double hNom = opts.finiteDiffRelEps * scale[j];
                std::vector<double> tp = theta;
                std::vector<double> tm = theta;
                tp[j] = std::min(activeSpecs[j].maxBound, theta[j] + hNom);
                tm[j] = std::max(activeSpecs[j].minBound, theta[j] - hNom);
                spans[j] = tp[j] - tm[j];
                if (spans[j] <= 1e-15) continue;
                jobs.push_back({ j, true, std::move(tp) });
                jobs.push_back({ j, false, std::move(tm) });
            }
            std::vector<std::vector<double>> plusRes(n), minusRes(n);
            const unsigned int hw = std::thread::hardware_concurrency();
            const size_t numWorkers = (jobs.size() > 1 && hw > 1)
                ? std::min<size_t>(jobs.size(), static_cast<size_t>(hw))
                : 1;
            if (numWorkers <= 1)
            {
                for (const auto& job : jobs)
                {
                    auto res = residualFn(job.params);
                    if (job.isPlus) plusRes[job.col] = std::move(res);
                    else minusRes[job.col] = std::move(res);
                }
            }
            else
            {
                std::atomic<size_t> nextJob{ 0 };
                std::vector<std::thread> workers;
                workers.reserve(numWorkers);
                for (size_t w = 0; w < numWorkers; ++w)
                {
                    workers.emplace_back([&]()
                    {
                        while (true)
                        {
                            const size_t idx = nextJob.fetch_add(1, std::memory_order_relaxed);
                            if (idx >= jobs.size()) break;
                            const auto& job = jobs[idx];
                            auto res = residualFn(job.params);
                            if (job.isPlus) plusRes[job.col] = std::move(res);
                            else minusRes[job.col] = std::move(res);
                        }
                    });
                }
                for (auto& t : workers) t.join();
            }
            for (size_t j = 0; j < n; ++j)
            {
                if (spans[j] <= 1e-15) continue;
                const auto& rp = plusRes[j];
                const auto& rm = minusRes[j];
                const size_t lim = std::min(m, std::min(rp.size(), rm.size()));
                for (size_t i = 0; i < lim; ++i)
                {
                    Jsi[i][j] = (rp[i] - rm[i]) / spans[j];
                }
            }
        }

        // Normalized Gramian for condition number + SI Fisher information for covariance
        std::vector<std::vector<double>> Gnorm(n, std::vector<double>(n, 0.0));
        std::vector<std::vector<double>> FisherSI(n, std::vector<double>(n, 0.0));
        double rss = 0.0;
        for (size_t i = 0; i < m; ++i) rss += irlsWeights[i] * r[i] * r[i];
        const double sigmaHatSq = rss / static_cast<double>(std::max<size_t>(1, m > n ? (m - n) : 1));

        for (size_t a = 0; a < n; ++a)
        {
            for (size_t b = 0; b < n; ++b)
            {
                double sumSI = 0.0;
                for (size_t i = 0; i < m; ++i)
                {
                    sumSI += irlsWeights[i] * Jsi[i][a] * Jsi[i][b];
                }
                FisherSI[a][b] = sumSI / std::max(1e-12, sigmaHatSq);
                Gnorm[a][b] = sumSI * scale[a] * scale[b];
            }
            const double sp = std::max(activeSpecs[a].priorStd, 1e-6);
            FisherSI[a][a] += 1.0 / (sp * sp);
        }

        std::vector<double> eVals;
        std::vector<std::vector<double>> eVecs;
        JacobiEigenSymmetric(Gnorm, eVals, eVecs);
        double eigMin = std::numeric_limits<double>::infinity();
        double eigMax = 0.0;
        for (double ev : eVals)
        {
            eigMax = std::max(eigMax, ev);
            eigMin = std::min(eigMin, std::max(0.0, ev));
        }
        report.conditionNumber = (eigMin > 1e-14) ? std::sqrt(eigMax / eigMin) : 1e8;

        report.parameters.reserve(n);
        for (size_t j = 0; j < n; ++j)
        {
            std::vector<double> ej(n, 0.0);
            ej[j] = 1.0;
            std::vector<double> covCol;
            double postSigma = activeSpecs[j].priorStd;
            if (SolveLinearSystem(FisherSI, ej, covCol) && covCol[j] > 0.0)
            {
                postSigma = std::sqrt(covCol[j]);
            }
            const double priorStd = std::max(activeSpecs[j].priorStd, 1e-6);
            const double infoRatio = 1.0 - std::min(1.0, postSigma / priorStd);
            const bool identifiable = (postSigma < 0.85 * priorStd);

            ParameterFitResult pf;
            pf.key = activeSpecs[j].canonicalKey;
            pf.unit = activeSpecs[j].unit;
            pf.valueSI = theta[j];
            pf.posteriorSigmaSI = postSigma;
            pf.priorStdSI = priorStd;
            pf.identifiable = identifiable;
            pf.informationRatio = infoRatio;
            if (!identifiable)
            {
                report.warnings.push_back("Low identifiability for '" + pf.key + "' (posterior sigma ~ prior).");
            }
            report.parameters.push_back(std::move(pf));
        }

        return report;
    }

    FitReport StagedCalibrator::FitBattery(
        const Robot::Schema::ElectricalConfig& baseElectrical,
        const CalibrationLogBundle& bundle,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        return FitBattery(baseElectrical, std::vector<CalibrationLogBundle>{bundle}, currentHashes, opts);
    }

    namespace
    {
        void FinalizeRunSpread(FitReport& report)
        {
            report.runCount = report.runBreakdowns.size();
            if (report.runBreakdowns.empty())
            {
                report.perRunPrimaryRmsMin = 0.0;
                report.perRunPrimaryRmsMax = 0.0;
                report.perRunPrimaryRmsStdDev = 0.0;
                return;
            }
            double sum = 0.0;
            double lo = std::numeric_limits<double>::infinity();
            double hi = 0.0;
            for (const auto& rb : report.runBreakdowns)
            {
                sum += rb.afterPrimaryRms;
                lo = std::min(lo, rb.afterPrimaryRms);
                hi = std::max(hi, rb.afterPrimaryRms);
            }
            const double mean = sum / static_cast<double>(report.runBreakdowns.size());
            double var = 0.0;
            for (const auto& rb : report.runBreakdowns)
            {
                const double d = rb.afterPrimaryRms - mean;
                var += d * d;
            }
            report.perRunPrimaryRmsMin = lo;
            report.perRunPrimaryRmsMax = hi;
            report.perRunPrimaryRmsStdDev = std::sqrt(var / static_cast<double>(report.runBreakdowns.size()));
        }
    } // namespace

    FitReport StagedCalibrator::FitBattery(
        const Robot::Schema::ElectricalConfig& baseElectrical,
        const std::vector<CalibrationLogBundle>& bundles,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        if (bundles.empty()) return FitReport{};

        std::vector<CalibratedParamSpec> specs;
        for (const char* key : { "electrical.openCircuitVoltageV", "electrical.internalResistanceOhm" })
        {
            if (const auto* s = CalibrationParameterRegistry::FindSpec(key))
            {
                CalibratedParamSpec c = *s;
                c.priorMean = (std::string_view(key) == "electrical.openCircuitVoltageV")
                    ? baseElectrical.openCircuitVoltageV
                    : baseElectrical.internalResistanceOhm;
                specs.push_back(c);
            }
        }

        // Closed-form linear least squares warm start V = V_oc - I * R_int on training data across all runs
        double sumI = 0.0, sumV = 0.0, sumII = 0.0, sumIV = 0.0;
        size_t totalTrain = 0;
        for (const auto& bundle : bundles)
        {
            const size_t trainEnd = bundle.GetTrainEndIndex();
            for (size_t k = 0; k < trainEnd; ++k)
            {
                const double ik = bundle.samples[k].totalCurrentA + baseElectrical.quiescentCurrentA;
                const double vk = bundle.samples[k].batteryVoltageV;
                sumI += ik;
                sumV += vk;
                sumII += ik * ik;
                sumIV += ik * vk;
                ++totalTrain;
            }
        }
        const double cnt = static_cast<double>(std::max<size_t>(1, totalTrain));
        const double denom = cnt * sumII - sumI * sumI;
        double vOcInit = baseElectrical.openCircuitVoltageV;
        double rIntInit = baseElectrical.internalResistanceOhm;
        if (std::abs(denom) > 1e-6)
        {
            const double slope = (cnt * sumIV - sumI * sumV) / denom;
            rIntInit = -slope;
            vOcInit = (sumV - slope * sumI) / cnt;
        }

        auto evalResiduals = [&](const std::vector<double>& p) -> std::vector<double>
        {
            Actuation::BatteryModel bat(
                p[0], p[1], baseElectrical.quiescentCurrentA,
                60.0, 40.0,
                baseElectrical.brownoutWarningV, baseElectrical.brownoutShutoffV, baseElectrical.brownoutRecoveryV);
            std::vector<double> res;
            constexpr double kSigmaBattV = 0.05;
            for (const auto& bundle : bundles)
            {
                const size_t trainEnd = bundle.GetTrainEndIndex();
                const auto rep = ReplayRunner::ReplayBattery(bat, bundle, 0, trainEnd);
                const size_t dsStart = res.size();
                for (size_t i = 0; i < rep.predicted.size(); ++i)
                {
                    res.push_back((rep.predicted[i].batteryVoltageV - bundle.samples[i].batteryVoltageV) / kSigmaBattV);
                }
                const size_t dsRes = res.size() - dsStart;
                if (dsRes > 0)
                {
                    const double scale = std::sqrt(100.0 / static_cast<double>(dsRes));
                    for (size_t i = dsStart; i < res.size(); ++i) res[i] *= scale;
                }
            }
            return res;
        };

        auto evalSummary = [&](const Actuation::BatteryModel& bat, bool trainSplit) -> ReplayRmsMetrics
        {
            ReplayRmsMetrics out;
            double sumSq = 0.0;
            size_t totalN = 0;
            for (const auto& bundle : bundles)
            {
                const size_t splitIdx = bundle.GetTrainEndIndex();
                const size_t lo = trainSplit ? 0 : splitIdx;
                const size_t hi = trainSplit ? splitIdx : bundle.samples.size();
                const auto full = ReplayRunner::ReplayBattery(bat, bundle, 0, ReplayRunner::kNoLimit);
                if (hi > lo && hi <= full.predicted.size())
                {
                    std::vector<ReplayPredictedPoint> slice(full.predicted.begin() + lo, full.predicted.begin() + hi);
                    const auto m = ReplayRunner::ComputeRms(bundle, slice, lo, hi);
                    sumSq += static_cast<double>(m.sampleCount) * m.batteryVoltageRmsV * m.batteryVoltageRmsV;
                    totalN += m.sampleCount;
                }
            }
            out.sampleCount = totalN;
            out.batteryVoltageRmsV = (totalN > 0) ? std::sqrt(sumSq / static_cast<double>(totalN)) : 0.0;
            return out;
        };

        Actuation::BatteryModel baseBat(
            baseElectrical.openCircuitVoltageV, baseElectrical.internalResistanceOhm, baseElectrical.quiescentCurrentA,
            60.0, 40.0,
            baseElectrical.brownoutWarningV, baseElectrical.brownoutShutoffV, baseElectrical.brownoutRecoveryV);

        FitReport report = BoundedLMOptimizer::Solve(specs, { vOcInit, rIntInit }, evalResiduals, opts);
        report.beforeTrainRms = evalSummary(baseBat, true);
        report.beforeHoldoutRms = evalSummary(baseBat, false);

        Actuation::BatteryModel fittedBat(
            report.parameters[0].valueSI, report.parameters[1].valueSI, baseElectrical.quiescentCurrentA,
            60.0, 40.0,
            baseElectrical.brownoutWarningV, baseElectrical.brownoutShutoffV, baseElectrical.brownoutRecoveryV);
        report.afterTrainRms = evalSummary(fittedBat, true);
        report.afterHoldoutRms = evalSummary(fittedBat, false);

        for (size_t i = 0; i < bundles.size(); ++i)
        {
            const auto bFull = ReplayRunner::ReplayBattery(baseBat, bundles[i], 0, ReplayRunner::kNoLimit);
            const auto aFull = ReplayRunner::ReplayBattery(fittedBat, bundles[i], 0, ReplayRunner::kNoLimit);
            RunFitBreakdown rb;
            rb.runId = bundles[i].testId.empty() ? ("run_" + std::to_string(i + 1)) : bundles[i].testId;
            rb.beforeRms = bFull.metrics;
            rb.afterRms = aFull.metrics;
            rb.beforePrimaryRms = bFull.metrics.batteryVoltageRmsV;
            rb.afterPrimaryRms = aFull.metrics.batteryVoltageRmsV;
            report.runBreakdowns.push_back(std::move(rb));
        }
        FinalizeRunSpread(report);

        PopulateSubsystemCal(report, "electrical", currentHashes);
        return report;
    }

    namespace
    {
        FitReport FitSwerveSubset(
            const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
            const Actuation::BatteryModel& battery,
            const std::vector<SwerveDatasetEntry>& datasets,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            bool includeSteerChannels,
            bool includeDriveChassisChannels,
            const SolverOptions& opts)
        {
            const auto specs = CollectSpecsForKeys(baseCfg, paramKeysToFit);
            std::vector<double> initParams;
            initParams.reserve(specs.size());
            for (const auto& s : specs) initParams.push_back(s.priorMean);

            // Precompute per-dataset validity & steer velocity scale checks once
            std::vector<size_t> dsFirstValid(datasets.size(), 0);
            std::vector<bool> dsSteerVelMismatch(datasets.size(), false);
            std::vector<double> dsSteerVelScale(datasets.size(), 1.0);
            std::vector<std::string> diagnosticWarnings;
            bool warnedSteerVelScale = false;
            bool warnedDriveStatorCap = false;
            bool warnedSteerStatorCap = false;
            for (size_t di = 0; di < datasets.size(); ++di)
            {
                const auto& b = datasets[di].bundle;
                dsFirstValid[di] = ReplayRunner::FindFirstValidSampleIndex(b, 0, b.samples.size());
                double medRatio = 1.0;
                dsSteerVelMismatch[di] = ReplayRunner::DetectSteerVelocityScaleMismatch(b, &medRatio);
                dsSteerVelScale[di] = medRatio;
                if (dsSteerVelMismatch[di] && !warnedSteerVelScale)
                {
                    warnedSteerVelScale = true;
                    char buf[256];
                    std::snprintf(buf, sizeof(buf),
                        "Logged steerVelRadps is scaled by %.2fx vs d(steerPosRad)/dt (likely double-divided by steerGearRatio on FusedCANcoder); rescaling steer velocity consistently for fitting and RMS.",
                        medRatio);
                    diagnosticWarnings.emplace_back(buf);
                }

                double maxDriveI = 0.0;
                double maxSteerI = 0.0;
                for (size_t k = dsFirstValid[di]; k < b.samples.size(); ++k)
                {
                    for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                    {
                        maxDriveI = std::max(maxDriveI, std::abs(b.samples[k].driveCurrentA[m]));
                        maxSteerI = std::max(maxSteerI, std::abs(b.samples[k].steerCurrentA[m]));
                    }
                }
                if (!warnedDriveStatorCap && baseCfg.drive.statorCurrentLimitA > 0.0 &&
                    maxDriveI > baseCfg.drive.statorCurrentLimitA * 1.15)
                {
                    warnedDriveStatorCap = true;
                    char buf[256];
                    std::snprintf(buf, sizeof(buf),
                        "Real log drive stator current peaks at %.1f A, exceeding sidecar driveStatorLimit_A (%.1f A). Check sidecar.json stator limit.",
                        maxDriveI, baseCfg.drive.statorCurrentLimitA);
                    diagnosticWarnings.emplace_back(buf);
                }
                if (!warnedSteerStatorCap && baseCfg.steer.statorCurrentLimitA > 0.0 &&
                    maxSteerI > baseCfg.steer.statorCurrentLimitA * 1.15)
                {
                    warnedSteerStatorCap = true;
                    char buf[256];
                    std::snprintf(buf, sizeof(buf),
                        "Real log steer stator current peaks at %.1f A, exceeding sidecar steerStatorLimit_A (%.1f A). Check sidecar.json stator limit.",
                        maxSteerI, baseCfg.steer.statorCurrentLimitA);
                    diagnosticWarnings.emplace_back(buf);
                }
            }

            auto evaluateDatasets = [&](
                const Robot::Drivetrain::Model::SwerveDrivetrainConfig& cfg,
                bool trainSplit,
                ReplayRmsMetrics& outMetrics) -> std::vector<double>
            {
                std::vector<double> res;
                double sumSteerPos = 0.0, sumSteerVel = 0.0, sumDriveVel = 0.0, sumSpeed = 0.0, sumYaw = 0.0;
                size_t totalN = 0;

                for (size_t di = 0; di < datasets.size(); ++di)
                {
                    const auto& ds = datasets[di];
                    const size_t splitIdx = ds.bundle.GetTrainEndIndex();
                    const size_t lo = trainSplit ? dsFirstValid[di] : splitIdx;
                    const size_t hi = trainSplit ? splitIdx : ds.bundle.samples.size();
                    const auto rep = ReplayRunner::ReplaySwerve(
                        cfg, battery, ds.bundle, ds.onGround, nullptr, 0, trainSplit ? splitIdx : ReplayRunner::kNoLimit);

                    const size_t nDs = ds.bundle.samples.size();
                    const size_t actualLo = std::min(lo, nDs);
                    const size_t actualHi = std::min(hi, std::min(nDs, rep.predicted.size()));
                    const size_t count = (actualHi > actualLo) ? (actualHi - actualLo) : 0;
                    const size_t resStart = res.size();

                    for (size_t i = actualLo; i < actualHi; ++i)
                    {
                        const auto& ref = ds.bundle.samples[i];
                        const auto& pred = rep.predicted[i];

                        if (includeSteerChannels)
                        {
                            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                            {
                                if ((ds.bundle.activeModuleMask & (1u << m)) == 0u) continue;
                                const double refSteerVel = ReplayRunner::GetConsistentSteerVelRadps(
                                    ds.bundle, i, m, dsSteerVelMismatch[di], dsSteerVelScale[di], dsFirstValid[di]);
                                const double errPosDeg = WrapAngleDiffRad(pred.steerPosRad[m], ref.steerPosRad[m]) * kRadToDeg;
                                const double errVelDegps = (pred.steerVelRadps[m] - refSteerVel) * kRadToDeg;
                                res.push_back(errPosDeg / 0.5);
                                res.push_back(errVelDegps / 15.0);
                            }
                        }

                        if (includeDriveChassisChannels)
                        {
                            for (uint32_t m = 0; m < Control::SWERVE_MODULE_COUNT; ++m)
                            {
                                if ((ds.bundle.activeModuleMask & (1u << m)) == 0u) continue;
                                res.push_back((pred.driveVelRadps[m] - ref.driveVelRadps[m]) / 1.5);
                            }
                            if (ds.onGround)
                            {
                                res.push_back((pred.chassisVxMps - ref.chassisVxMps) / 0.04);
                                res.push_back((pred.chassisVyMps - ref.chassisVyMps) / 0.04);
                                res.push_back(((pred.chassisOmegaRadps - ref.chassisOmegaRadps) * kRadToDeg) / 5.0);
                                res.push_back((WrapAngleDiffRad(pred.chassisYawRad, ref.chassisYawRad) * kRadToDeg) / 3.0);
                            }
                        }
                    }

                    // Normalize each dataset block to unit expected variance per 100 observations
                    // so single-module air wheelstand logs are not drowned out 10:1 by 4-module runs.
                    const size_t dsResCount = res.size() - resStart;
                    if (dsResCount > 0)
                    {
                        const double dsScale = std::sqrt(100.0 / static_cast<double>(dsResCount));
                        for (size_t idx = resStart; idx < res.size(); ++idx)
                        {
                            res[idx] *= dsScale;
                        }
                    }

                    if (count > 0)
                    {
                        std::vector<ReplayPredictedPoint> slice(
                            rep.predicted.begin() + actualLo, rep.predicted.begin() + actualHi);
                        const auto sliceM = ReplayRunner::ComputeRms(ds.bundle, slice, actualLo, actualHi);
                        const double w = static_cast<double>(sliceM.sampleCount);
                        sumSteerPos += w * sliceM.steerPosRmsDeg * sliceM.steerPosRmsDeg;
                        sumSteerVel += w * sliceM.steerVelRmsDegps * sliceM.steerVelRmsDegps;
                        sumDriveVel += w * sliceM.driveVelRmsRadps * sliceM.driveVelRmsRadps;
                        sumSpeed += w * sliceM.chassisSpeedRmsMps * sliceM.chassisSpeedRmsMps;
                        sumYaw += w * sliceM.chassisYawRateRmsDegps * sliceM.chassisYawRateRmsDegps;
                        totalN += sliceM.sampleCount;
                    }
                }

                if (totalN > 0)
                {
                    const double invN = 1.0 / static_cast<double>(totalN);
                    outMetrics.sampleCount = totalN;
                    outMetrics.steerPosRmsDeg = std::sqrt(sumSteerPos * invN);
                    outMetrics.steerVelRmsDegps = std::sqrt(sumSteerVel * invN);
                    outMetrics.driveVelRmsRadps = std::sqrt(sumDriveVel * invN);
                    outMetrics.chassisSpeedRmsMps = std::sqrt(sumSpeed * invN);
                    outMetrics.chassisYawRateRmsDegps = std::sqrt(sumYaw * invN);
                }
                return res;
            };

            ReplayRmsMetrics beforeTrain, beforeHold;
            evaluateDatasets(baseCfg, true, beforeTrain);
            evaluateDatasets(baseCfg, false, beforeHold);

            // If both muStatic and muKinetic are fitted, reparameterize muStatic as
            // deltaMu = muStatic - muKinetic >= 0 so muStatic >= muKinetic holds smoothly
            // by box constraint without creating a penalty wall along muStatic == muKinetic.
            int idxMuStatic = -1;
            int idxMuKinetic = -1;
            for (size_t j = 0; j < paramKeysToFit.size(); ++j)
            {
                if (paramKeysToFit[j] == "swerve.tire.muStatic") idxMuStatic = static_cast<int>(j);
                else if (paramKeysToFit[j] == "swerve.tire.muKinetic") idxMuKinetic = static_cast<int>(j);
            }
            const bool reparamStribeck = (idxMuStatic >= 0 && idxMuKinetic >= 0);
            std::vector<CalibratedParamSpec> solveSpecs = specs;
            std::vector<double> solveInit = initParams;
            double muStaticMaxBound = 2.0;
            if (reparamStribeck)
            {
                muStaticMaxBound = specs[idxMuStatic].maxBound;
                const double initDelta = std::max(0.0, initParams[idxMuStatic] - initParams[idxMuKinetic]);
                solveSpecs[idxMuStatic].priorMean = initDelta;
                solveSpecs[idxMuStatic].priorStd = 0.20;
                solveSpecs[idxMuStatic].minBound = 0.0;
                solveSpecs[idxMuStatic].maxBound = 0.80;
                solveInit[idxMuStatic] = std::clamp(initDelta, 0.0, 0.80);
            }

            auto residualFn = [&](const std::vector<double>& p) -> std::vector<double>
            {
                Robot::Drivetrain::Model::SwerveDrivetrainConfig cfg = baseCfg;
                for (size_t j = 0; j < paramKeysToFit.size(); ++j)
                {
                    if (reparamStribeck && static_cast<int>(j) == idxMuStatic) continue;
                    SetSwerveParamByKey(cfg, paramKeysToFit[j], p[j]);
                }
                if (reparamStribeck)
                {
                    cfg.tire.muStatic = std::min(muStaticMaxBound, cfg.tire.muKinetic + std::max(0.0, p[idxMuStatic]));
                }
                ReplayRmsMetrics dummy;
                return evaluateDatasets(cfg, true, dummy);
            };

            FitReport report = BoundedLMOptimizer::Solve(solveSpecs, solveInit, residualFn, opts);
            if (reparamStribeck && static_cast<size_t>(idxMuStatic) < report.parameters.size() &&
                static_cast<size_t>(idxMuKinetic) < report.parameters.size())
            {
                const double deltaMu = std::max(0.0, report.parameters[idxMuStatic].valueSI);
                const double muK = report.parameters[idxMuKinetic].valueSI;
                report.parameters[idxMuStatic].valueSI = std::min(muStaticMaxBound, muK + deltaMu);
                report.parameters[idxMuStatic].priorStdSI = specs[idxMuStatic].priorStd;
                report.parameters[idxMuStatic].posteriorSigmaSI = std::hypot(
                    report.parameters[idxMuKinetic].posteriorSigmaSI,
                    report.parameters[idxMuStatic].posteriorSigmaSI);
                report.parameters[idxMuStatic].identifiable =
                    (report.parameters[idxMuStatic].posteriorSigmaSI < 0.85 * specs[idxMuStatic].priorStd);
            }
            report.warnings.insert(report.warnings.begin(), diagnosticWarnings.begin(), diagnosticWarnings.end());
            report.beforeTrainRms = beforeTrain;
            report.beforeHoldoutRms = beforeHold;

            Robot::Drivetrain::Model::SwerveDrivetrainConfig fittedCfg = baseCfg;
            for (const auto& pf : report.parameters)
            {
                SetSwerveParamByKey(fittedCfg, pf.key, pf.valueSI);
            }
            evaluateDatasets(fittedCfg, true, report.afterTrainRms);
            evaluateDatasets(fittedCfg, false, report.afterHoldoutRms);

            for (size_t i = 0; i < datasets.size(); ++i)
            {
                const auto bFull = ReplayRunner::ReplaySwerve(baseCfg, battery, datasets[i].bundle, datasets[i].onGround, nullptr, 0, ReplayRunner::kNoLimit);
                const auto aFull = ReplayRunner::ReplaySwerve(fittedCfg, battery, datasets[i].bundle, datasets[i].onGround, nullptr, 0, ReplayRunner::kNoLimit);
                RunFitBreakdown rb;
                rb.runId = datasets[i].bundle.testId.empty() ? ("run_" + std::to_string(i + 1)) : datasets[i].bundle.testId;
                rb.beforeRms = bFull.metrics;
                rb.afterRms = aFull.metrics;
                rb.beforePrimaryRms = includeSteerChannels ? bFull.metrics.steerVelRmsDegps : bFull.metrics.driveVelRmsRadps;
                rb.afterPrimaryRms = includeSteerChannels ? aFull.metrics.steerVelRmsDegps : aFull.metrics.driveVelRmsRadps;
                report.runBreakdowns.push_back(std::move(rb));
            }
            FinalizeRunSpread(report);

            PopulateSubsystemCal(report, "swerve", currentHashes);
            return report;
        }
    }

    FitReport StagedCalibrator::FitSwerveSteerAndScrub(
        const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
        const Actuation::BatteryModel& battery,
        const std::vector<SwerveDatasetEntry>& datasets,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        // Warm-start core steer dynamics (Coulomb, viscous, bevel coupling) before releasing
        // contact-patch scrub parameters so LM does not dump bearing friction into an unphysical
        // scrub radius when starting far from the true friction/coupling operating point.
        std::vector<std::string> coreKeys;
        bool hasScrubKeys = false;
        for (const auto& k : paramKeysToFit)
        {
            if (k == "swerve.steer.coulombFrictionTorqueNm" ||
                k == "swerve.steer.viscousDampingNmsPerRad" ||
                k == "swerve.steer.coupleRatio" ||
                k == "swerve.steer.voltageDeadbandV")
            {
                coreKeys.push_back(k);
            }
            else if (k == "swerve.steer.scrubEffectiveRadiusM" ||
                     k == "swerve.steer.scrubStaticToKineticRatio")
            {
                hasScrubKeys = true;
            }
        }

        Robot::Drivetrain::Model::SwerveDrivetrainConfig warmCfg = baseCfg;
        if (hasScrubKeys && !coreKeys.empty())
        {
            SolverOptions warmOpts = opts;
            warmOpts.maxIterations = std::min(opts.maxIterations, 20);
            const auto stageCore = FitSwerveSubset(baseCfg, battery, datasets, coreKeys, currentHashes, true, false, warmOpts);
            for (const auto& p : stageCore.parameters)
            {
                SetSwerveParamByKey(warmCfg, p.key, p.valueSI);
            }
        }
        return FitSwerveSubset(warmCfg, battery, datasets, paramKeysToFit, currentHashes, true, false, opts);
    }

    FitReport StagedCalibrator::FitSwerveDriveAndTire(
        const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
        const Actuation::BatteryModel& battery,
        const std::vector<SwerveDatasetEntry>& datasets,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        // Staged warm-start: if both off-ground and on-ground datasets exist, isolate drive axle
        // friction/damping on off-ground runs first to break collinearity with carpet rolling resistance.
        std::vector<SwerveDatasetEntry> airOnly;
        std::vector<std::string> airKeys;
        bool hasGround = false;
        for (const auto& ds : datasets)
        {
            if (!ds.onGround) airOnly.push_back(ds);
            else hasGround = true;
        }
        for (const auto& k : paramKeysToFit)
        {
            if (k.rfind("swerve.drive.", 0) == 0) airKeys.push_back(k);
        }

        Robot::Drivetrain::Model::SwerveDrivetrainConfig warmCfg = baseCfg;
        if (!airOnly.empty() && hasGround && !airKeys.empty())
        {
            const auto stageAir = FitSwerveSubset(baseCfg, battery, airOnly, airKeys, currentHashes, false, true, opts);
            for (const auto& p : stageAir.parameters)
            {
                SetSwerveParamByKey(warmCfg, p.key, p.valueSI);
            }
        }
        return FitSwerveSubset(warmCfg, battery, datasets, paramKeysToFit, currentHashes, false, true, opts);
    }

    FitReport StagedCalibrator::FitSwerveJoint(
        const Robot::Drivetrain::Model::SwerveDrivetrainConfig& baseCfg,
        const Actuation::BatteryModel& battery,
        const std::vector<SwerveDatasetEntry>& datasets,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        // Phase 1: Warm-start core steer dynamics (coulomb, viscous, coupleRatio, voltageDeadband)
        // on steer residuals so wheels point closely along the real trajectory before fitting drive/tire.
        std::vector<std::string> coreSteerKeys;
        std::vector<std::string> driveTireKeys;
        for (const auto& k : paramKeysToFit)
        {
            if (k == "swerve.steer.coulombFrictionTorqueNm" ||
                k == "swerve.steer.viscousDampingNmsPerRad" ||
                k == "swerve.steer.coupleRatio" ||
                k == "swerve.steer.voltageDeadbandV")
            {
                coreSteerKeys.push_back(k);
            }
            else if (k.rfind("swerve.drive.", 0) == 0 || k.rfind("swerve.tire.", 0) == 0)
            {
                driveTireKeys.push_back(k);
            }
        }

        Robot::Drivetrain::Model::SwerveDrivetrainConfig warmCfg = baseCfg;
        SolverOptions warmOpts = opts;
        warmOpts.maxIterations = std::min(opts.maxIterations, 18);

        if (!coreSteerKeys.empty())
        {
            const auto s1 = FitSwerveSubset(warmCfg, battery, datasets, coreSteerKeys, currentHashes, true, false, warmOpts);
            for (const auto& p : s1.parameters) SetSwerveParamByKey(warmCfg, p.key, p.valueSI);
        }

        // Phase 2: Warm-start drive & tire traction with aligned steer angles so drive velocities
        // and bevel-coupling reaction torque match reality before the joint polish.
        if (!driveTireKeys.empty())
        {
            const auto s2 = FitSwerveSubset(warmCfg, battery, datasets, driveTireKeys, currentHashes, false, true, warmOpts);
            for (const auto& p : s2.parameters) SetSwerveParamByKey(warmCfg, p.key, p.valueSI);
        }

        // Phase 3: Joint optimization over all requested steer + drive + tire parameters against
        // all steer, drive, chassis velocity, and chassis yaw residuals simultaneously.
        SolverOptions jointOpts = opts;
        jointOpts.maxIterations = std::min(opts.maxIterations, 45);
        return FitSwerveSubset(warmCfg, battery, datasets, paramKeysToFit, currentHashes, true, true, jointOpts);
    }

    namespace
    {
        std::string MechFieldName(std::string_view fullKey)
        {
            const size_t lastDot = fullKey.rfind('.');
            return (lastDot != std::string_view::npos) ? std::string(fullKey.substr(lastDot + 1)) : std::string(fullKey);
        }

        template <typename ParamsT, typename ReplayFn, typename SetParamFn, typename GetParamFn, typename ResidualSampleFn>
        FitReport FitMechanismGeneric(
            const std::string& subsystemPrefix,
            const std::string& mechanismName,
            const std::string& mechanismRole,
            const ParamsT& baseParams,
            const std::vector<CalibrationLogBundle>& bundles,
            const std::vector<std::string>& paramKeysToFit,
            const CalibrationSourceHashes& currentHashes,
            const SolverOptions& opts,
            ReplayFn&& replayFn,
            SetParamFn&& setParamFn,
            GetParamFn&& getParamFn,
            ResidualSampleFn&& resSampleFn)
        {
            const std::string subsystemName = subsystemPrefix + mechanismName;
            std::vector<CalibratedParamSpec> specs;
            std::vector<double> initParams;
            for (const auto& rawKey : paramKeysToFit)
            {
                const std::string fullKey = (rawKey.rfind(subsystemPrefix, 0) == 0)
                    ? rawKey
                    : (subsystemName + "." + rawKey);
                if (const auto* found = CalibrationParameterRegistry::FindSpec(fullKey, mechanismRole))
                {
                    CalibratedParamSpec copy = *found;
                    copy.canonicalKey = fullKey;
                    copy.subsystem = subsystemName;
                    const std::string field = MechFieldName(fullKey);
                    copy.priorMean = getParamFn(baseParams, field);
                    initParams.push_back(copy.priorMean);
                    specs.push_back(std::move(copy));
                }
            }

            auto evalBundles = [&](const ParamsT& params, bool trainSplit, ReplayRmsMetrics& outRms) -> std::vector<double>
            {
                std::vector<double> res;
                double sumPos = 0.0, sumVel = 0.0;
                size_t totalN = 0;

                for (const auto& b : bundles)
                {
                    const size_t firstValid = ReplayRunner::FindFirstValidSampleIndex(b, 0, b.samples.size());
                    const size_t splitIdx = b.GetTrainEndIndex();
                    const size_t lo = trainSplit ? firstValid : splitIdx;
                    const size_t hi = trainSplit ? splitIdx : b.samples.size();
                    const auto rep = replayFn(params, b, 0, trainSplit ? splitIdx : ReplayRunner::kNoLimit);

                    const size_t actualLo = std::min(lo, b.samples.size());
                    const size_t actualHi = std::min(hi, std::min(b.samples.size(), rep.predicted.size()));
                    const size_t count = (actualHi > actualLo) ? (actualHi - actualLo) : 0;
                    const size_t resStart = res.size();

                    for (size_t i = actualLo; i < actualHi; ++i)
                    {
                        resSampleFn(b.samples[i], rep.predicted[i], res);
                    }
                    const size_t dsRes = res.size() - resStart;
                    if (dsRes > 0)
                    {
                        const double dsScale = std::sqrt(100.0 / static_cast<double>(dsRes));
                        for (size_t idx = resStart; idx < res.size(); ++idx) res[idx] *= dsScale;
                    }

                    if (count > 0)
                    {
                        std::vector<ReplayPredictedPoint> slice(
                            rep.predicted.begin() + actualLo, rep.predicted.begin() + actualHi);
                        const auto sliceM = ReplayRunner::ComputeRms(b, slice, actualLo, actualHi);
                        const double w = static_cast<double>(sliceM.sampleCount);
                        sumPos += w * sliceM.mechPosRmsSI * sliceM.mechPosRmsSI;
                        sumVel += w * sliceM.mechVelRmsSI * sliceM.mechVelRmsSI;
                        totalN += sliceM.sampleCount;
                    }
                }
                if (totalN > 0)
                {
                    const double invN = 1.0 / static_cast<double>(totalN);
                    outRms.sampleCount = totalN;
                    outRms.mechPosRmsSI = std::sqrt(sumPos * invN);
                    outRms.mechVelRmsSI = std::sqrt(sumVel * invN);
                }
                return res;
            };

            ReplayRmsMetrics beforeTrain, beforeHold;
            evalBundles(baseParams, true, beforeTrain);
            evalBundles(baseParams, false, beforeHold);

            auto resFn = [&](const std::vector<double>& p) -> std::vector<double>
            {
                ParamsT trial = baseParams;
                for (size_t j = 0; j < specs.size(); ++j)
                {
                    setParamFn(trial, MechFieldName(specs[j].canonicalKey), p[j]);
                }
                ReplayRmsMetrics dummy;
                return evalBundles(trial, true, dummy);
            };

            FitReport report = BoundedLMOptimizer::Solve(specs, initParams, resFn, opts);
            report.beforeTrainRms = beforeTrain;
            report.beforeHoldoutRms = beforeHold;

            ParamsT fitted = baseParams;
            for (const auto& pf : report.parameters)
            {
                setParamFn(fitted, MechFieldName(pf.key), pf.valueSI);
            }
            evalBundles(fitted, true, report.afterTrainRms);
            evalBundles(fitted, false, report.afterHoldoutRms);

            for (size_t i = 0; i < bundles.size(); ++i)
            {
                const auto bFull = replayFn(baseParams, bundles[i], 0, ReplayRunner::kNoLimit);
                const auto aFull = replayFn(fitted, bundles[i], 0, ReplayRunner::kNoLimit);
                RunFitBreakdown rb;
                rb.runId = bundles[i].testId.empty() ? ("run_" + std::to_string(i + 1)) : bundles[i].testId;
                rb.beforeRms = bFull.metrics;
                rb.afterRms = aFull.metrics;
                rb.beforePrimaryRms = (bFull.metrics.mechVelRmsSI > 1e-6) ? bFull.metrics.mechVelRmsSI : bFull.metrics.mechPosRmsSI;
                rb.afterPrimaryRms = (aFull.metrics.mechVelRmsSI > 1e-6) ? aFull.metrics.mechVelRmsSI : aFull.metrics.mechPosRmsSI;
                report.runBreakdowns.push_back(std::move(rb));
            }
            FinalizeRunSpread(report);

            PopulateSubsystemCal(report, subsystemName, currentHashes);
            return report;
        }
    }

    FitReport StagedCalibrator::FitFlywheel(
        const std::string& mechanismName,
        const Robot::Mechanisms::Model::FlywheelPlantParams& baseParams,
        const Actuation::BatteryModel& battery,
        const std::vector<CalibrationLogBundle>& bundles,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        return FitMechanismGeneric(
            "mechanisms.", mechanismName, "flywheel", baseParams, bundles, paramKeysToFit, currentHashes, opts,
            [&](const Robot::Mechanisms::Model::FlywheelPlantParams& p, const CalibrationLogBundle& b, size_t lo, size_t hi)
            {
                return ReplayRunner::ReplayFlywheel(p, battery, b, lo, hi);
            },
            [](Robot::Mechanisms::Model::FlywheelPlantParams& p, std::string_view field, double v)
            {
                if (field == "momentOfInertiaKgM2") p.flywheelInertiaKgm2 = v;
                else if (field == "coulombFrictionTorqueNm") p.coulombFrictionNm = v;
                else if (field == "viscousDampingNmsPerRad") p.viscousDampingNms = v;
                else if (field == "efficiency") p.efficiency = v;
                else if (field == "rollerInertiaKgM2") p.rollerInertiaKgm2 = v;
            },
            [](const Robot::Mechanisms::Model::FlywheelPlantParams& p, std::string_view field) -> double
            {
                if (field == "momentOfInertiaKgM2") return p.flywheelInertiaKgm2;
                if (field == "coulombFrictionTorqueNm") return p.coulombFrictionNm;
                if (field == "viscousDampingNmsPerRad") return p.viscousDampingNms;
                if (field == "efficiency") return p.efficiency;
                if (field == "rollerInertiaKgM2") return p.rollerInertiaKgm2;
                return 0.0;
            },
            [](const CalibrationLogSample& ref, const ReplayPredictedPoint& pred, std::vector<double>& outRes)
            {
                outRes.push_back((pred.mechVelSI - ref.mechVelSI) / 5.0);
            });
    }

    FitReport StagedCalibrator::FitArm(
        const std::string& mechanismName,
        const Robot::Mechanisms::Model::ArmPlantParams& baseParams,
        const Actuation::BatteryModel& battery,
        const std::vector<CalibrationLogBundle>& bundles,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        return FitMechanismGeneric(
            "mechanisms.", mechanismName, "arm", baseParams, bundles, paramKeysToFit, currentHashes, opts,
            [&](const Robot::Mechanisms::Model::ArmPlantParams& p, const CalibrationLogBundle& b, size_t lo, size_t hi)
            {
                return ReplayRunner::ReplayArm(p, battery, b, lo, hi);
            },
            [](Robot::Mechanisms::Model::ArmPlantParams& p, std::string_view field, double v)
            {
                if (field == "effectiveInertiaKgM2") p.effectiveInertiaKgm2 = v;
                else if (field == "gravityTorquePeakNm") p.gravityTorquePeakNm = v;
                else if (field == "comAngleOffsetRad") p.comAngleOffsetRad = v;
                else if (field == "coulombFrictionTorqueNm") p.coulombFrictionNm = v;
                else if (field == "viscousDampingNmsPerRad") p.viscousDampingNms = v;
                else if (field == "springStiffnessNmPerRad") p.springStiffnessNmPerRad = v;
                else if (field == "springZeroAngleRad") p.springZeroAngleRad = v;
                else if (field == "constantSpringPreloadNm") p.constantSpringPreloadNm = v;
                else if (field == "efficiency") p.efficiency = v;
            },
            [](const Robot::Mechanisms::Model::ArmPlantParams& p, std::string_view field) -> double
            {
                if (field == "effectiveInertiaKgM2") return p.effectiveInertiaKgm2;
                if (field == "gravityTorquePeakNm") return p.gravityTorquePeakNm;
                if (field == "comAngleOffsetRad") return p.comAngleOffsetRad;
                if (field == "coulombFrictionTorqueNm") return p.coulombFrictionNm;
                if (field == "viscousDampingNmsPerRad") return p.viscousDampingNms;
                if (field == "springStiffnessNmPerRad") return p.springStiffnessNmPerRad;
                if (field == "springZeroAngleRad") return p.springZeroAngleRad;
                if (field == "constantSpringPreloadNm") return p.constantSpringPreloadNm;
                if (field == "efficiency") return p.efficiency;
                return 0.0;
            },
            [](const CalibrationLogSample& ref, const ReplayPredictedPoint& pred, std::vector<double>& outRes)
            {
                outRes.push_back((pred.mechPosSI - ref.mechPosSI) / 0.02);
                outRes.push_back((pred.mechVelSI - ref.mechVelSI) / 0.25);
            });
    }

    FitReport StagedCalibrator::FitElevator(
        const std::string& mechanismName,
        const Robot::Mechanisms::Model::ElevatorPlantParams& baseParams,
        const Actuation::BatteryModel& battery,
        const std::vector<CalibrationLogBundle>& bundles,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        return FitMechanismGeneric(
            "mechanisms.", mechanismName, "elevator", baseParams, bundles, paramKeysToFit, currentHashes, opts,
            [&](const Robot::Mechanisms::Model::ElevatorPlantParams& p, const CalibrationLogBundle& b, size_t lo, size_t hi)
            {
                return ReplayRunner::ReplayElevator(p, battery, b, lo, hi);
            },
            [](Robot::Mechanisms::Model::ElevatorPlantParams& p, std::string_view field, double v)
            {
                if (field == "effectiveMassKg") p.effectiveMassKg = v;
                else if (field == "staticFrictionN") p.staticFrictionN = v;
                else if (field == "viscousDampingNsPerM") p.viscousDampingNspm = v;
                else if (field == "drumRadiusM") p.drumRadiusM = v;
                else if (field == "gravityScale") p.gravityScale = v;
                else if (field == "springPreloadForceN") p.springPreloadForceN = v;
                else if (field == "efficiency") p.efficiency = v;
            },
            [](const Robot::Mechanisms::Model::ElevatorPlantParams& p, std::string_view field) -> double
            {
                if (field == "effectiveMassKg") return p.effectiveMassKg;
                if (field == "staticFrictionN") return p.staticFrictionN;
                if (field == "viscousDampingNsPerM") return p.viscousDampingNspm;
                if (field == "drumRadiusM") return p.drumRadiusM;
                if (field == "gravityScale") return p.gravityScale;
                if (field == "springPreloadForceN") return p.springPreloadForceN;
                if (field == "efficiency") return p.efficiency;
                return 0.0;
            },
            [](const CalibrationLogSample& ref, const ReplayPredictedPoint& pred, std::vector<double>& outRes)
            {
                outRes.push_back((pred.mechPosSI - ref.mechPosSI) / 0.01);
                outRes.push_back((pred.mechVelSI - ref.mechVelSI) / 0.08);
            });
    }

    FitReport StagedCalibrator::FitDifferential(
        const std::string& mechanismName,
        const Robot::Mechanisms::Model::DifferentialPlantParams& baseParams,
        const Actuation::BatteryModel& battery,
        const std::vector<CalibrationLogBundle>& bundles,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        return FitMechanismGeneric(
            "mechanisms.", mechanismName, "differential", baseParams, bundles, paramKeysToFit, currentHashes, opts,
            [&](const Robot::Mechanisms::Model::DifferentialPlantParams& p, const CalibrationLogBundle& b, size_t lo, size_t hi)
            {
                return ReplayRunner::ReplayDifferential(p, battery, b, lo, hi);
            },
            [](Robot::Mechanisms::Model::DifferentialPlantParams& p, std::string_view field, double v)
            {
                if (field == "coulombFrictionANm") p.coulombFrictionANm = v;
                else if (field == "coulombFrictionBNm") p.coulombFrictionBNm = v;
                else if (field == "viscousDampingANmsPerRad") p.viscousDampingANms = v;
                else if (field == "viscousDampingBNmsPerRad") p.viscousDampingBNms = v;
                else if (field == "crossAxisFrictionCoupling") p.crossAxisFrictionCoupling = v;
                else if (field == "crossAxisViscousDragNmsPerRad") p.crossAxisViscousDragNmsPerRad = v;
                else if (field == "meshEfficiencyLoss") p.meshEfficiencyLoss = v;
                else if (field == "inertiaAKgM2") p.inertiaAKgM2 = v;
                else if (field == "inertiaBKgM2") p.inertiaBKgM2 = v;
                else if (field == "efficiency") p.efficiency = v;
                else if (field == "backlashRad") p.backlashRad = v;
            },
            [](const Robot::Mechanisms::Model::DifferentialPlantParams& p, std::string_view field) -> double
            {
                if (field == "coulombFrictionANm") return p.coulombFrictionANm;
                if (field == "coulombFrictionBNm") return p.coulombFrictionBNm;
                if (field == "viscousDampingANmsPerRad") return p.viscousDampingANms;
                if (field == "viscousDampingBNmsPerRad") return p.viscousDampingBNms;
                if (field == "crossAxisFrictionCoupling") return p.crossAxisFrictionCoupling;
                if (field == "crossAxisViscousDragNmsPerRad") return p.crossAxisViscousDragNmsPerRad;
                if (field == "meshEfficiencyLoss") return p.meshEfficiencyLoss;
                if (field == "inertiaAKgM2") return p.inertiaAKgM2;
                if (field == "inertiaBKgM2") return p.inertiaBKgM2;
                if (field == "efficiency") return p.efficiency;
                if (field == "backlashRad") return p.backlashRad;
                return 0.0;
            },
            [](const CalibrationLogSample& ref, const ReplayPredictedPoint& pred, std::vector<double>& outRes)
            {
                outRes.push_back((pred.mechPosSI - ref.mechPosSI) / 0.02);
                outRes.push_back((pred.mechVelSI - ref.mechVelSI) / 0.25);
                outRes.push_back((pred.mechPosBSI - ref.mechPosBSI) / 0.02);
                outRes.push_back((pred.mechVelBSI - ref.mechVelBSI) / 0.25);
            });
    }

    FitReport StagedCalibrator::FitCoupled(
        const std::string& couplingName,
        const Robot::Mechanisms::Model::CoupledPlantParams& baseParams,
        const Actuation::BatteryModel& battery,
        const std::vector<CalibrationLogBundle>& bundles,
        const std::vector<std::string>& paramKeysToFit,
        const CalibrationSourceHashes& currentHashes,
        const SolverOptions& opts)
    {
        return FitMechanismGeneric(
            "couplings.", couplingName, "", baseParams, bundles, paramKeysToFit, currentHashes, opts,
            [&](const Robot::Mechanisms::Model::CoupledPlantParams& p, const CalibrationLogBundle& b, size_t lo, size_t hi)
            {
                return ReplayRunner::ReplayCoupled(p, battery, b, lo, hi);
            },
            [](Robot::Mechanisms::Model::CoupledPlantParams& p, std::string_view field, double v)
            {
                if (field == "efficiency") p.transmissionEfficiency = v;
                else if (field == "couplingDampingNmsPerRad") p.couplingDampingNmsPerRad = v;
                else if (field == "coaxialBearingDragNm") p.coaxialBearingDragNm = v;
                else if (field == "coaxialViscousCouplingNmsPerRad") p.coaxialViscousCouplingNmsPerRad = v;
                else if (field == "loadTransferFrictionCoeff") p.loadTransferFrictionCoeff = v;
                else if (field == "backlashRad") p.backlashRad = v;
                else if (field == "couplingStiffnessNmPerRad") p.couplingStiffnessNmPerRad = v;
            },
            [](const Robot::Mechanisms::Model::CoupledPlantParams& p, std::string_view field) -> double
            {
                if (field == "efficiency") return p.transmissionEfficiency;
                if (field == "couplingDampingNmsPerRad") return p.couplingDampingNmsPerRad;
                if (field == "coaxialBearingDragNm") return p.coaxialBearingDragNm;
                if (field == "coaxialViscousCouplingNmsPerRad") return p.coaxialViscousCouplingNmsPerRad;
                if (field == "loadTransferFrictionCoeff") return p.loadTransferFrictionCoeff;
                if (field == "backlashRad") return p.backlashRad;
                if (field == "couplingStiffnessNmPerRad") return p.couplingStiffnessNmPerRad;
                return 0.0;
            },
            [](const CalibrationLogSample& ref, const ReplayPredictedPoint& pred, std::vector<double>& outRes)
            {
                outRes.push_back((pred.mechPosSI - ref.mechPosSI) / 0.03);
                outRes.push_back((pred.mechVelSI - ref.mechVelSI) / 0.5);
                outRes.push_back((pred.mechPosBSI - ref.mechPosBSI) / 0.03);
                outRes.push_back((pred.mechVelBSI - ref.mechVelBSI) / 0.5);
            });
    }
}
