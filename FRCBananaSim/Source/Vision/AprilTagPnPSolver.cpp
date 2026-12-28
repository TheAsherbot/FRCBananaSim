/**
 * @file AprilTagPnPSolver.cpp
 * @brief Pixel-only AprilTag detector + IPPE-Square / Multi-Tag LM / MegaTag2 PnP solver.
 */

#include "Vision/AprilTagPnPSolver.h"
#include "Field/FieldSchema.h"
#include "Robot/Schema/RobotSchemaLoader.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#endif

extern "C"
{
#include <apriltag.h>
#include <common/image_u8.h>
#include <common/zarray.h>
#include <tag16h5.h>
#include <tag25h9.h>
#include <tag36h11.h>
#include <tagCircle21h7.h>
#include <tagCircle49h12.h>
#include <tagCustom48h12.h>
#include <tagStandard41h12.h>
#include <tagStandard52h13.h>
}

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_map>

namespace FRCBananaSim::Vision
{
    namespace
    {
        constexpr double kPi = 3.14159265358979323846;

        double DegToRad(double deg) { return deg * (kPi / 180.0); }
        double RadToDeg(double rad) { return rad * (180.0 / kPi); }

        double WrapDeg180(double deg)
        {
            while (deg > 180.0) deg -= 360.0;
            while (deg < -180.0) deg += 360.0;
            return deg;
        }

        std::string NormalizeFamily(const std::string& family)
        {
            if (family == "tag16h5" || family == "tag25h9" || family == "tag36h11"
                || family == "tagCircle21h7" || family == "tagCircle49h12"
                || family == "tagCustom48h12" || family == "tagStandard41h12"
                || family == "tagStandard52h13")
            {
                return family;
            }
            return "tag36h11";
        }

        void DestroyFamilyPtr(const std::string& name, apriltag_family* fam)
        {
            if (!fam) return;
            if (name == "tag16h5") tag16h5_destroy(fam);
            else if (name == "tag25h9") tag25h9_destroy(fam);
            else if (name == "tagCircle21h7") tagCircle21h7_destroy(fam);
            else if (name == "tagCircle49h12") tagCircle49h12_destroy(fam);
            else if (name == "tagCustom48h12") tagCustom48h12_destroy(fam);
            else if (name == "tagStandard41h12") tagStandard41h12_destroy(fam);
            else if (name == "tagStandard52h13") tagStandard52h13_destroy(fam);
            else tag36h11_destroy(fam);
        }

        glm::dmat3 Skew(const glm::dvec3& v)
        {
            // GLM mat3 is column-major: m[col][row]
            glm::dmat3 m(0.0);
            m[0][1] =  v.z; m[0][2] = -v.y;
            m[1][0] = -v.z; m[1][2] =  v.x;
            m[2][0] =  v.y; m[2][1] = -v.x;
            return m;
        }

        glm::dmat3 ExpSO3(const glm::dvec3& w)
        {
            const double theta = glm::length(w);
            if (theta < 1e-12)
            {
                return glm::dmat3(1.0) + Skew(w);
            }
            const glm::dvec3 k = w / theta;
            const glm::dmat3 K = Skew(k);
            return glm::dmat3(1.0) + std::sin(theta) * K + (1.0 - std::cos(theta)) * (K * K);
        }

        // Solve symmetric positive-definite linear system A * x = b (size N <= 8) via Gaussian elimination with partial pivoting
        template <int N>
        bool SolveLinearSystem(double A[N][N], double b[N], double x[N])
        {
            double M[N][N + 1]{};
            for (int r = 0; r < N; ++r)
            {
                for (int c = 0; c < N; ++c) M[r][c] = A[r][c];
                M[r][N] = b[r];
            }

            for (int col = 0; col < N; ++col)
            {
                int pivot = col;
                double maxAbs = std::abs(M[col][col]);
                for (int r = col + 1; r < N; ++r)
                {
                    if (std::abs(M[r][col]) > maxAbs)
                    {
                        maxAbs = std::abs(M[r][col]);
                        pivot = r;
                    }
                }
                if (maxAbs < 1e-15) return false;
                if (pivot != col)
                {
                    for (int c = col; c <= N; ++c) std::swap(M[col][c], M[pivot][c]);
                }
                const double inv = 1.0 / M[col][col];
                for (int r = col + 1; r < N; ++r)
                {
                    const double factor = M[r][col] * inv;
                    for (int c = col; c <= N; ++c) M[r][c] -= factor * M[col][c];
                }
            }

            for (int r = N - 1; r >= 0; --r)
            {
                double sum = M[r][N];
                for (int c = r + 1; c < N; ++c) sum -= M[r][c] * x[c];
                x[r] = sum / M[r][r];
            }
            return true;
        }

        // Closed-form 2x2 SVD: J = U * diag(s1, s2) * V^T with s1 >= s2 >= 0, det(U)=+1, det(V)=+1 when det(J) >= 0
        void Svd2x2(const double J[2][2], double U[2][2], double& s1, double& s2, double V[2][2])
        {
            // Symmetric 2x2 G = J^T * J = [a, c; c, b]
            const double a = J[0][0] * J[0][0] + J[1][0] * J[1][0];
            const double b = J[0][1] * J[0][1] + J[1][1] * J[1][1];
            const double c = J[0][0] * J[0][1] + J[1][0] * J[1][1];

            const double theta = 0.5 * std::atan2(2.0 * c, a - b);
            const double cv = std::cos(theta);
            const double sv = std::sin(theta);
            V[0][0] = cv; V[0][1] = -sv;
            V[1][0] = sv; V[1][1] =  cv;

            // J * V = [w0, w1]
            const double w00 = J[0][0] * cv + J[0][1] * sv;
            const double w10 = J[1][0] * cv + J[1][1] * sv;
            const double w01 = -J[0][0] * sv + J[0][1] * cv;
            const double w11 = -J[1][0] * sv + J[1][1] * cv;

            double n0 = std::hypot(w00, w10);
            double n1 = std::hypot(w01, w11);

            if (n0 < n1)
            {
                // Swap columns of V and W so s1 >= s2
                std::swap(V[0][0], V[0][1]);
                std::swap(V[1][0], V[1][1]);
                V[0][1] = -V[0][1];
                V[1][1] = -V[1][1];
                s1 = n1;
                s2 = n0;
                const double u00 = (s1 > 1e-12) ? (-w01 / s1) : 1.0;
                const double u10 = (s1 > 1e-12) ? (-w11 / s1) : 0.0;
                // Wait: negate V[:,0] or W[:,0] properly: swapping columns negated det(V), negated col1 restored det(V)=1
                // Recompute directly from J*V after swap:
                const double nw00 = J[0][0] * V[0][0] + J[0][1] * V[1][0];
                const double nw10 = J[1][0] * V[0][0] + J[1][1] * V[1][0];
                const double nw01 = J[0][0] * V[0][1] + J[0][1] * V[1][1];
                const double nw11 = J[1][0] * V[0][1] + J[1][1] * V[1][1];
                s1 = std::hypot(nw00, nw10);
                s2 = std::hypot(nw01, nw11);
                U[0][0] = (s1 > 1e-12) ? (nw00 / s1) : 1.0;
                U[1][0] = (s1 > 1e-12) ? (nw10 / s1) : 0.0;
                // Choose U[:,1] orthogonal with det(U) = +1 (or sign matching det(J))
                U[0][1] = -U[1][0];
                U[1][1] =  U[0][0];
                const double dot1 = U[0][1] * nw01 + U[1][1] * nw11;
                if (dot1 < 0.0)
                {
                    U[0][1] = -U[0][1];
                    U[1][1] = -U[1][1];
                }
                (void)u00; (void)u10;
            }
            else
            {
                s1 = n0;
                s2 = n1;
                U[0][0] = (s1 > 1e-12) ? (w00 / s1) : 1.0;
                U[1][0] = (s1 > 1e-12) ? (w10 / s1) : 0.0;
                U[0][1] = -U[1][0];
                U[1][1] =  U[0][0];
                const double dot1 = U[0][1] * w01 + U[1][1] * w11;
                if (dot1 < 0.0)
                {
                    U[0][1] = -U[0][1];
                    U[1][1] = -U[1][1];
                }
            }
        }

        double EvaluatePlanarPoseErrorPx(
            const glm::dmat3& R_cam_tag,
            const glm::dvec3& t_cam_tag,
            const std::array<glm::dvec3, 4>& objPts,
            const std::array<glm::dvec2, 4>& imgNormPts,
            double fx,
            double fy)
        {
            double sqSum = 0.0;
            for (int i = 0; i < 4; ++i)
            {
                const glm::dvec3 p = R_cam_tag * objPts[i] + t_cam_tag;
                if (p.z <= 1e-5) return 1e9;
                const double dx = (p.x / p.z - imgNormPts[i].x) * fx;
                const double dy = (p.y / p.z - imgNormPts[i].y) * fy;
                sqSum += dx * dx + dy * dy;
            }
            return std::sqrt(sqSum / 4.0);
        }

        // Exact IPPE optimal translation t* for a fixed candidate rotation R (does not allow R to migrate to the mirror branch)
        void SolveTranslationForFixedRotation(
            const glm::dmat3& R_cam_tag,
            glm::dvec3& ioT,
            const std::array<glm::dvec3, 4>& objPts,
            const std::array<glm::dvec2, 4>& imgNormPts,
            double fx,
            double fy)
        {
            double AtA[3][3]{};
            double Atb[3]{};
            for (int i = 0; i < 4; ++i)
            {
                const glm::dvec3 Q = R_cam_tag * objPts[i];
                const double x = imgNormPts[i].x;
                const double y = imgNormPts[i].y;
                const double r0[3] = { 1.0, 0.0, -x };
                const double b0 = x * Q.z - Q.x;
                const double r1[3] = { 0.0, 1.0, -y };
                const double b1 = y * Q.z - Q.y;
                for (int r = 0; r < 3; ++r)
                {
                    Atb[r] += r0[r] * b0 + r1[r] * b1;
                    for (int c = 0; c < 3; ++c) AtA[r][c] += r0[r] * r0[c] + r1[r] * r1[c];
                }
            }
            double tVec[3]{};
            if (SolveLinearSystem<3>(AtA, Atb, tVec) && std::isfinite(tVec[2]) && tVec[2] > 1e-4)
            {
                const glm::dvec3 linT(tVec[0], tVec[1], tVec[2]);
                if (EvaluatePlanarPoseErrorPx(R_cam_tag, linT, objPts, imgNormPts, fx, fy)
                    < EvaluatePlanarPoseErrorPx(R_cam_tag, ioT, objPts, imgNormPts, fx, fy))
                {
                    ioT = linT;
                }
            }
            double curErr = EvaluatePlanarPoseErrorPx(R_cam_tag, ioT, objPts, imgNormPts, fx, fy);
            double lambda = 1e-3;
            for (int it = 0; it < 6; ++it)
            {
                double H[3][3]{};
                double g[3]{};
                for (int i = 0; i < 4; ++i)
                {
                    const glm::dvec3 p = R_cam_tag * objPts[i] + ioT;
                    if (p.z <= 1e-5) break;
                    const double invZ = 1.0 / p.z;
                    const double invZ2 = invZ * invZ;
                    const double rx = (p.x * invZ - imgNormPts[i].x) * fx;
                    const double ry = (p.y * invZ - imgNormPts[i].y) * fy;
                    const double jx[3] = { fx * invZ, 0.0, -fx * p.x * invZ2 };
                    const double jy[3] = { 0.0, fy * invZ, -fy * p.y * invZ2 };
                    for (int r = 0; r < 3; ++r)
                    {
                        g[r] -= jx[r] * rx + jy[r] * ry;
                        for (int c = 0; c < 3; ++c) H[r][c] += jx[r] * jx[c] + jy[r] * jy[c];
                    }
                }
                for (int r = 0; r < 3; ++r) H[r][r] += lambda * (1.0 + H[r][r]);
                double dt[3]{};
                if (!SolveLinearSystem<3>(H, g, dt)) { lambda *= 10.0; continue; }
                const glm::dvec3 candT = ioT + glm::dvec3(dt[0], dt[1], dt[2]);
                const double candErr = EvaluatePlanarPoseErrorPx(R_cam_tag, candT, objPts, imgNormPts, fx, fy);
                if (candErr < curErr)
                {
                    ioT = candT;
                    curErr = candErr;
                    lambda = std::max(1e-6, lambda * 0.3);
                }
                else
                {
                    lambda = std::min(1e6, lambda * 5.0);
                }
            }
        }

        void RefinePlanarPoseLM(
            glm::dmat3& ioR,
            glm::dvec3& ioT,
            const std::array<glm::dvec3, 4>& objPts,
            const std::array<glm::dvec2, 4>& imgNormPts,
            double fx,
            double fy,
            int maxIters = 12)
        {
            double lambda = 1e-3;
            double curErr = EvaluatePlanarPoseErrorPx(ioR, ioT, objPts, imgNormPts, fx, fy);
            for (int iter = 0; iter < maxIters; ++iter)
            {
                double H[6][6]{};
                double g[6]{};
                for (int i = 0; i < 4; ++i)
                {
                    const glm::dvec3 q = ioR * objPts[i];
                    const glm::dvec3 p = q + ioT;
                    if (p.z <= 1e-5) break;
                    const double invZ = 1.0 / p.z;
                    const double invZ2 = invZ * invZ;
                    const double rx = (p.x * invZ - imgNormPts[i].x) * fx;
                    const double ry = (p.y * invZ - imgNormPts[i].y) * fy;

                    // Jacobian of (p.x/p.z * fx, p.y/p.z * fy) wrt [w_x, w_y, w_z, dt_x, dt_y, dt_z]
                    // where p_new = exp([w]) * q + t + dt (approx q - skew(q)*w + t + dt)
                    // dp/dw = -[q]_x
                    const double dxdp[3] = { fx * invZ, 0.0, -fx * p.x * invZ2 };
                    const double dydp[3] = { 0.0, fy * invZ, -fy * p.y * invZ2 };

                    // -[q]_x columns: col0=(0, -q.z, q.y), col1=(q.z, 0, -q.x), col2=(-q.y, q.x, 0)
                    const double jx[6] = {
                        dxdp[1] * (-q.z) + dxdp[2] * ( q.y),
                        dxdp[0] * ( q.z) + dxdp[2] * (-q.x),
                        dxdp[0] * (-q.y) + dxdp[1] * ( q.x),
                        dxdp[0], dxdp[1], dxdp[2]
                    };
                    const double jy[6] = {
                        dydp[1] * (-q.z) + dydp[2] * ( q.y),
                        dydp[0] * ( q.z) + dydp[2] * (-q.x),
                        dydp[0] * (-q.y) + dydp[1] * ( q.x),
                        dydp[0], dydp[1], dydp[2]
                    };

                    for (int r = 0; r < 6; ++r)
                    {
                        g[r] -= jx[r] * rx + jy[r] * ry;
                        for (int c = 0; c < 6; ++c)
                        {
                            H[r][c] += jx[r] * jx[c] + jy[r] * jy[c];
                        }
                    }
                }

                for (int r = 0; r < 6; ++r) H[r][r] += lambda * (1.0 + H[r][r]);

                double step[6]{};
                if (!SolveLinearSystem<6>(H, g, step))
                {
                    lambda *= 10.0;
                    continue;
                }
                const glm::dvec3 dw(step[0], step[1], step[2]);
                const glm::dvec3 dt(step[3], step[4], step[5]);
                const glm::dmat3 candR = ExpSO3(dw) * ioR;
                const glm::dvec3 candT = ioT + dt;
                const double candErr = EvaluatePlanarPoseErrorPx(candR, candT, objPts, imgNormPts, fx, fy);
                if (candErr < curErr)
                {
                    ioR = candR;
                    ioT = candT;
                    const double diff = curErr - candErr;
                    curErr = candErr;
                    lambda = std::max(1e-6, lambda * 0.3);
                    if (diff < 1e-6 && glm::length(dt) < 1e-7) break;
                }
                else
                {
                    lambda = std::min(1e6, lambda * 5.0);
                }
            }
        }

        glm::dmat3 EngineCamRotFromCv(const glm::dmat3& R_world_cv)
        {
            // Columns of R_world_cv are OpenCV (+X right, +Y down, +Z forward) in Engine world
            const glm::dvec3 rightEng = R_world_cv[0];
            const glm::dvec3 downEng = R_world_cv[1];
            const glm::dvec3 fwdEng = R_world_cv[2];
            // Engine camera local axes: +X left (-right), +Y up (-down), +Z fwd
            return glm::dmat3(-rightEng, -downEng, fwdEng);
        }

        glm::dmat3 CvRotFromEngineCam(const glm::dmat3& R_world_engCam)
        {
            const glm::dvec3 leftEng = R_world_engCam[0];
            const glm::dvec3 upEng = R_world_engCam[1];
            const glm::dvec3 fwdEng = R_world_engCam[2];
            return glm::dmat3(-leftEng, -upEng, fwdEng);
        }

        void ComputeTagWorldCornersEng(
            const Field::AprilTag& tag,
            double tagSizeM,
            double fieldLengthM,
            double fieldWidthM,
            std::array<glm::dvec3, 4>& outCornersEng,
            glm::dvec3& outCenterEng,
            glm::dvec3& outRightEng,
            glm::dvec3& outUpEng,
            glm::dvec3& outNormalEng)
        {
            const double half = tagSizeM * 0.5;
            const double yawRad = DegToRad(tag.yawDeg);
            outCenterEng = Field::FieldCoords::WpiNwuToEngine(tag.pos, fieldLengthM, fieldWidthM);
            outNormalEng = glm::dvec3(std::sin(yawRad), 0.0, std::cos(yawRad));
            outRightEng = glm::dvec3(std::cos(yawRad), 0.0, -std::sin(yawRad));
            outUpEng = glm::dvec3(0.0, 1.0, 0.0);

            // Matches apriltag_pose.c corner order p[0..3]:
            // p[0]: (-half, +half, 0) = bottom-left when looking at tag
            // p[1]: (+half, +half, 0) = bottom-right
            // p[2]: (+half, -half, 0) = top-right
            // p[3]: (-half, -half, 0) = top-left
            outCornersEng[0] = outCenterEng - outRightEng * half - outUpEng * half;
            outCornersEng[1] = outCenterEng + outRightEng * half - outUpEng * half;
            outCornersEng[2] = outCenterEng + outRightEng * half + outUpEng * half;
            outCornersEng[3] = outCenterEng - outRightEng * half + outUpEng * half;
        }
    } // namespace

    AprilTagPnPSolver::~AprilTagPnPSolver()
    {
        DestroyDetector();
    }

    AprilTagPnPSolver::AprilTagPnPSolver(AprilTagPnPSolver&& other) noexcept
        : detector_(other.detector_)
        , family_(other.family_)
        , cachedImage_(other.cachedImage_)
        , activeFamilyName_(std::move(other.activeFamilyName_))
    {
        other.detector_ = nullptr;
        other.family_ = nullptr;
        other.cachedImage_ = nullptr;
    }

    AprilTagPnPSolver& AprilTagPnPSolver::operator=(AprilTagPnPSolver&& other) noexcept
    {
        if (this != &other)
        {
            DestroyDetector();
            detector_ = other.detector_;
            family_ = other.family_;
            cachedImage_ = other.cachedImage_;
            activeFamilyName_ = std::move(other.activeFamilyName_);
            other.detector_ = nullptr;
            other.family_ = nullptr;
            other.cachedImage_ = nullptr;
        }
        return *this;
    }

    void AprilTagPnPSolver::DestroyDetector()
    {
        if (cachedImage_)
        {
            image_u8_destroy(cachedImage_);
            cachedImage_ = nullptr;
        }
        if (detector_)
        {
            apriltag_detector_destroy(detector_);
            detector_ = nullptr;
        }
        if (family_)
        {
            DestroyFamilyPtr(activeFamilyName_, family_);
            family_ = nullptr;
        }
        activeFamilyName_.clear();
    }

    void AprilTagPnPSolver::EnsureDetector(const std::string& familyName, double decimate, int detectorThreads)
    {
        const int clampedThreads = std::max(1, detectorThreads);
        const std::string norm = NormalizeFamily(familyName);
        if (!detector_ || activeFamilyName_ != norm)
        {
            DestroyDetector();
            detector_ = apriltag_detector_create();
            if (norm == "tag16h5") family_ = tag16h5_create();
            else if (norm == "tag25h9") family_ = tag25h9_create();
            else if (norm == "tagCircle21h7") family_ = tagCircle21h7_create();
            else if (norm == "tagCircle49h12") family_ = tagCircle49h12_create();
            else if (norm == "tagCustom48h12") family_ = tagCustom48h12_create();
            else if (norm == "tagStandard41h12") family_ = tagStandard41h12_create();
            else if (norm == "tagStandard52h13") family_ = tagStandard52h13_create();
            else family_ = tag36h11_create();

            activeFamilyName_ = norm;
            apriltag_detector_add_family_bits(detector_, family_, 2);
            detector_->nthreads = clampedThreads;
            detector_->quad_sigma = 0.0f;
            detector_->refine_edges = true;
            detector_->decode_sharpening = 0.25;
        }

        detector_->nthreads = clampedThreads;
        detector_->quad_decimate = static_cast<float>(std::clamp(decimate, 1.0, 8.0));
    }

    glm::dvec2 AprilTagPnPSolver::UndistortNormalizedNewton(
        const Renderer::CameraIntrinsics& intr,
        const glm::dvec2& distortedNorm,
        int iterations)
    {
        if (std::abs(intr.k1) < 1e-9 && std::abs(intr.k2) < 1e-9 && std::abs(intr.k3) < 1e-9
            && std::abs(intr.p1) < 1e-9 && std::abs(intr.p2) < 1e-9)
        {
            return distortedNorm;
        }

        glm::dvec2 x = distortedNorm;
        const int iters = std::max(1, iterations);
        for (int i = 0; i < iters; ++i)
        {
            const double x2 = x.x * x.x;
            const double y2 = x.y * x.y;
            const double xy = x.x * x.y;
            const double r2 = x2 + y2;
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double radial = 1.0 + intr.k1 * r2 + intr.k2 * r4 + intr.k3 * r6;
            const double dradial_dr2 = intr.k1 + 2.0 * intr.k2 * r2 + 3.0 * intr.k3 * r4;

            const double fx = x.x * radial + 2.0 * intr.p1 * xy + intr.p2 * (r2 + 2.0 * x2) - distortedNorm.x;
            const double fy = x.y * radial + intr.p1 * (r2 + 2.0 * y2) + 2.0 * intr.p2 * xy - distortedNorm.y;
            if (std::abs(fx) + std::abs(fy) < 1e-13) break;

            const double j00 = radial + 2.0 * x2 * dradial_dr2 + 2.0 * intr.p1 * x.y + 6.0 * intr.p2 * x.x;
            const double j01 = 2.0 * xy * dradial_dr2 + 2.0 * intr.p1 * x.x + 2.0 * intr.p2 * x.y;
            const double j10 = j01;
            const double j11 = radial + 2.0 * y2 * dradial_dr2 + 6.0 * intr.p1 * x.y + 2.0 * intr.p2 * x.x;

            const double det = j00 * j11 - j01 * j10;
            if (std::abs(det) < 1e-12) break;
            const double dx = (j11 * fx - j01 * fy) / det;
            const double dy = (j00 * fy - j10 * fx) / det;
            x.x -= dx;
            x.y -= dy;
        }
        return x;
    }

    IpPeSquareResult AprilTagPnPSolver::SolvePnPIppeSquare(
        const std::array<glm::dvec2, 4>& undistortedNormCorners,
        double tagSizeM,
        double fx,
        double fy)
    {
        IpPeSquareResult res;
        const double half = tagSizeM * 0.5;
        if (half <= 1e-6 || fx <= 1e-6 || fy <= 1e-6) return res;

        // Canonical square coordinates s[0..3] matching apriltag corners (-1,+1), (+1,+1), (+1,-1), (-1,-1)
        const double sx[4] = { -1.0,  1.0,  1.0, -1.0 };
        const double sy[4] = {  1.0,  1.0, -1.0, -1.0 };

        // 1. Solve planar homography H (H[2][2] = 1) mapping (sx, sy, 1) -> (x_i, y_i, 1)
        double A[8][8]{};
        double b[8]{};
        for (int i = 0; i < 4; ++i)
        {
            const double u = undistortedNormCorners[i].x;
            const double v = undistortedNormCorners[i].y;
            const int r0 = i * 2;
            const int r1 = i * 2 + 1;

            A[r0][0] = sx[i]; A[r0][1] = sy[i]; A[r0][2] = 1.0;
            A[r0][6] = -u * sx[i]; A[r0][7] = -u * sy[i];
            b[r0] = u;

            A[r1][3] = sx[i]; A[r1][4] = sy[i]; A[r1][5] = 1.0;
            A[r1][6] = -v * sx[i]; A[r1][7] = -v * sy[i];
            b[r1] = v;
        }
        double hvec[8]{};
        if (!SolveLinearSystem<8>(A, b, hvec)) return res;

        // Refine homography with 5 Gauss-Newton iterations on normalized image points
        for (int it = 0; it < 5; ++it)
        {
            double JtJ[8][8]{};
            double Jtr[8]{};
            for (int i = 0; i < 4; ++i)
            {
                const double x = sx[i], y = sy[i];
                const double nx = hvec[0] * x + hvec[1] * y + hvec[2];
                const double ny = hvec[3] * x + hvec[4] * y + hvec[5];
                const double d = hvec[6] * x + hvec[7] * y + 1.0;
                if (std::abs(d) < 1e-9) break;
                const double invD = 1.0 / d;
                const double invD2 = invD * invD;
                const double rx = nx * invD - undistortedNormCorners[i].x;
                const double ry = ny * invD - undistortedNormCorners[i].y;

                const double jx[8] = { x * invD, y * invD, invD, 0, 0, 0, -nx * x * invD2, -nx * y * invD2 };
                const double jy[8] = { 0, 0, 0, x * invD, y * invD, invD, -ny * x * invD2, -ny * y * invD2 };
                for (int r = 0; r < 8; ++r)
                {
                    Jtr[r] -= jx[r] * rx + jy[r] * ry;
                    for (int c = 0; c < 8; ++c) JtJ[r][c] += jx[r] * jx[c] + jy[r] * jy[c];
                }
            }
            for (int r = 0; r < 8; ++r) JtJ[r][r] += 1e-9;
            double dH[8]{};
            if (!SolveLinearSystem<8>(JtJ, Jtr, dH)) break;
            double stepN = 0.0;
            for (int r = 0; r < 8; ++r) { hvec[r] += dH[r]; stepN += dH[r] * dH[r]; }
            if (stepN < 1e-18) break;
        }

        // 2. IPPE Jacobian at center (0, 0) in canonical [-1,1] units
        const glm::dvec2 v0(hvec[2], hvec[5]);
        const double J0[2][2] = {
            { hvec[0] - hvec[6] * v0.x, hvec[1] - hvec[7] * v0.x },
            { hvec[3] - hvec[6] * v0.y, hvec[4] - hvec[7] * v0.y }
        };

        // Rotation R_v aligning (0,0,1) -> normalize(v0.x, v0.y, 1)
        const double L = std::sqrt(v0.x * v0.x + v0.y * v0.y + 1.0);
        const glm::dvec3 uv(v0.x / L, v0.y / L, 1.0 / L);
        glm::dmat3 Rv(1.0);
        const double c = uv.z;
        if (c < 0.9999999)
        {
            const glm::dvec3 k(-uv.y, uv.x, 0.0);
            const glm::dmat3 K = Skew(k);
            Rv = glm::dmat3(1.0) + K + K * K * (1.0 / (1.0 + c));
        }

        // J' = (1/L) * (Rv^T)_{0..1, :} * [J0; 0, 0]
        double Jp[2][2]{};
        for (int r = 0; r < 2; ++r)
        {
            for (int col = 0; col < 2; ++col)
            {
                Jp[r][col] = (Rv[r][0] * J0[0][col] + Rv[r][1] * J0[1][col]) / L;
            }
        }

        double U[2][2]{}, V[2][2]{};
        double s1 = 0.0, s2 = 0.0;
        Svd2x2(Jp, U, s1, s2, V);
        if (s1 < 1e-9) return res;

        const double tzCanon = 1.0 / s1;
        const double ratio = std::clamp(s2 / s1, 0.0, 1.0);
        const double a = std::sqrt(std::max(0.0, 1.0 - ratio * ratio));

        // M = U * diag(1, ratio) * V^T
        double M[2][2]{};
        for (int r = 0; r < 2; ++r)
        {
            for (int col = 0; col < 2; ++col)
            {
                M[r][col] = U[r][0] * 1.0 * V[col][0] + U[r][1] * ratio * V[col][1];
            }
        }

        const std::array<glm::dvec3, 4> objPts = {
            glm::dvec3(-half,  half, 0.0),
            glm::dvec3( half,  half, 0.0),
            glm::dvec3( half, -half, 0.0),
            glm::dvec3(-half, -half, 0.0)
        };

        glm::dmat3 R_cands[2]{};
        glm::dvec3 t_cands[2]{};
        double branchErrs[2]{};

        for (int bIdx = 0; bIdx < 2; ++bIdx)
        {
            const double sgn = (bIdx == 0) ? 1.0 : -1.0;
            // For M = U * diag(1, ratio) * V^T (row-major V), V^T row 1 is (V[0][1], V[1][1])
            glm::dvec3 r1 = glm::normalize(glm::dvec3(M[0][0], M[1][0], sgn * a * V[0][1]));
            glm::dvec3 r2(M[0][1], M[1][1], sgn * a * V[1][1]);
            r2 -= glm::dot(r1, r2) * r1;
            const double r2Len = glm::length(r2);
            r2 = (r2Len > 1e-9) ? (r2 / r2Len) : glm::dvec3(-r1.y, r1.x, 0.0);
            glm::dvec3 r3 = glm::cross(r1, r2);

            R_cands[bIdx] = Rv * glm::dmat3(r1, r2, r3);
            t_cands[bIdx] = Rv * glm::dvec3(0.0, 0.0, half * tzCanon);

            SolveTranslationForFixedRotation(R_cands[bIdx], t_cands[bIdx], objPts, undistortedNormCorners, fx, fy);
            branchErrs[bIdx] = EvaluatePlanarPoseErrorPx(R_cands[bIdx], t_cands[bIdx], objPts, undistortedNormCorners, fx, fy);
        }

        int best = (branchErrs[0] <= branchErrs[1]) ? 0 : 1;
        int alt = 1 - best;
        const double branchMin = std::min(branchErrs[0], branchErrs[1]);
        const double branchMax = std::max(branchErrs[0], branchErrs[1]);

        RefinePlanarPoseLM(R_cands[best], t_cands[best], objPts, undistortedNormCorners, fx, fy, 12);
        const double finalBestErr = EvaluatePlanarPoseErrorPx(R_cands[best], t_cands[best], objPts, undistortedNormCorners, fx, fy);

        res.valid = std::isfinite(finalBestErr) && finalBestErr < 1e6;
        res.R_cam_tag = R_cands[best];
        res.t_cam_tag = t_cands[best];
        res.reprojectionRmsePx1 = finalBestErr;
        res.R_cam_tag_alt = R_cands[alt];
        res.t_cam_tag_alt = t_cands[alt];
        res.reprojectionRmsePx2 = branchErrs[alt];
        res.ambiguity = std::clamp(branchMin / std::max(branchMax, 1e-9), 0.0, 1.0);
        return res;
    }

    bool AprilTagPnPSolver::SolvePnPMultiTagLM(
        const std::vector<glm::dvec3>& cornersWorldEng,
        const std::vector<glm::dvec2>& cornersUndistortedNorm,
        const Renderer::CameraIntrinsics& intr,
        glm::dmat3& ioR_cv_world,
        glm::dvec3& ioT_cv_world,
        double& outRmsePx,
        int maxIters)
    {
        const size_t n = cornersWorldEng.size();
        if (n < 4 || n != cornersUndistortedNorm.size()) return false;

        auto evalRmse = [&](const glm::dmat3& R, const glm::dvec3& t) -> double
        {
            double sq = 0.0;
            for (size_t i = 0; i < n; ++i)
            {
                const glm::dvec3 p = R * cornersWorldEng[i] + t;
                if (p.z <= 1e-4) return 1e9;
                const double dx = (p.x / p.z - cornersUndistortedNorm[i].x) * intr.fx;
                const double dy = (p.y / p.z - cornersUndistortedNorm[i].y) * intr.fy;
                sq += dx * dx + dy * dy;
            }
            return std::sqrt(sq / static_cast<double>(n));
        };

        double curErr = evalRmse(ioR_cv_world, ioT_cv_world);
        if (!std::isfinite(curErr) || curErr >= 1e8) return false;

        double lambda = 1e-3;
        for (int iter = 0; iter < maxIters; ++iter)
        {
            double H[6][6]{};
            double g[6]{};
            for (size_t i = 0; i < n; ++i)
            {
                const glm::dvec3 q = ioR_cv_world * cornersWorldEng[i];
                const glm::dvec3 p = q + ioT_cv_world;
                if (p.z <= 1e-4) continue;
                const double invZ = 1.0 / p.z;
                const double invZ2 = invZ * invZ;
                const double rx = (p.x * invZ - cornersUndistortedNorm[i].x) * intr.fx;
                const double ry = (p.y * invZ - cornersUndistortedNorm[i].y) * intr.fy;

                const double dxdp[3] = { intr.fx * invZ, 0.0, -intr.fx * p.x * invZ2 };
                const double dydp[3] = { 0.0, intr.fy * invZ, -intr.fy * p.y * invZ2 };

                const double jx[6] = {
                    dxdp[1] * (-q.z) + dxdp[2] * ( q.y),
                    dxdp[0] * ( q.z) + dxdp[2] * (-q.x),
                    dxdp[0] * (-q.y) + dxdp[1] * ( q.x),
                    dxdp[0], dxdp[1], dxdp[2]
                };
                const double jy[6] = {
                    dydp[1] * (-q.z) + dydp[2] * ( q.y),
                    dydp[0] * ( q.z) + dydp[2] * (-q.x),
                    dydp[0] * (-q.y) + dydp[1] * ( q.x),
                    dydp[0], dydp[1], dydp[2]
                };
                for (int r = 0; r < 6; ++r)
                {
                    g[r] -= jx[r] * rx + jy[r] * ry;
                    for (int c = 0; c < 6; ++c) H[r][c] += jx[r] * jx[c] + jy[r] * jy[c];
                }
            }

            for (int r = 0; r < 6; ++r) H[r][r] += lambda * (1.0 + H[r][r]);
            double step[6]{};
            if (!SolveLinearSystem<6>(H, g, step))
            {
                lambda *= 10.0;
                continue;
            }
            const glm::dmat3 candR = ExpSO3(glm::dvec3(step[0], step[1], step[2])) * ioR_cv_world;
            const glm::dvec3 candT = ioT_cv_world + glm::dvec3(step[3], step[4], step[5]);
            const double candErr = evalRmse(candR, candT);
            if (candErr < curErr)
            {
                ioR_cv_world = candR;
                ioT_cv_world = candT;
                const double diff = curErr - candErr;
                curErr = candErr;
                lambda = std::max(1e-6, lambda * 0.3);
                if (diff < 1e-6) break;
            }
            else
            {
                lambda = std::min(1e6, lambda * 5.0);
            }
        }

        outRmsePx = curErr;
        return std::isfinite(outRmsePx) && outRmsePx < 1e6;
    }

    bool AprilTagPnPSolver::SolveMegaTag2YawConstrained(
        const std::vector<glm::dvec3>& cornersWorldEng,
        const std::vector<glm::dvec2>& cornersUndistortedNorm,
        const Renderer::CameraIntrinsics& intr,
        const glm::dmat3& fixedR_cv_world,
        glm::dvec3& outCamPosWorldEng,
        double& outRmsePx)
    {
        const size_t n = cornersWorldEng.size();
        if (n < 4 || n != cornersUndistortedNorm.size()) return false;

        // Linear least squares for t_cv_world:
        // p = Q_i + t, where Q_i = fixedR_cv_world * P_i
        // (Q_ix + tx) - x_i * (Q_iz + tz) = 0 -> tx - x_i * tz = x_i * Q_iz - Q_ix
        // (Q_iy + ty) - y_i * (Q_iz + tz) = 0 -> ty - y_i * tz = y_i * Q_iz - Q_iy
        double AtA[3][3]{};
        double Atb[3]{};
        for (size_t i = 0; i < n; ++i)
        {
            const glm::dvec3 Q = fixedR_cv_world * cornersWorldEng[i];
            const double x = cornersUndistortedNorm[i].x;
            const double y = cornersUndistortedNorm[i].y;

            const double row0[3] = { 1.0, 0.0, -x };
            const double b0 = x * Q.z - Q.x;
            const double row1[3] = { 0.0, 1.0, -y };
            const double b1 = y * Q.z - Q.y;

            for (int r = 0; r < 3; ++r)
            {
                Atb[r] += row0[r] * b0 + row1[r] * b1;
                for (int c = 0; c < 3; ++c) AtA[r][c] += row0[r] * row0[c] + row1[r] * row1[c];
            }
        }
        double tVec[3]{};
        if (!SolveLinearSystem<3>(AtA, Atb, tVec)) return false;
        glm::dvec3 t_cv(tVec[0], tVec[1], tVec[2]);

        auto evalRmse = [&](const glm::dvec3& t) -> double
        {
            double sq = 0.0;
            for (size_t i = 0; i < n; ++i)
            {
                const glm::dvec3 p = fixedR_cv_world * cornersWorldEng[i] + t;
                if (p.z <= 1e-4) return 1e9;
                const double dx = (p.x / p.z - cornersUndistortedNorm[i].x) * intr.fx;
                const double dy = (p.y / p.z - cornersUndistortedNorm[i].y) * intr.fy;
                sq += dx * dx + dy * dy;
            }
            return std::sqrt(sq / static_cast<double>(n));
        };

        double curErr = evalRmse(t_cv);
        if (!std::isfinite(curErr) || curErr >= 1e8) return false;

        // 3-DOF Levenberg-Marquardt refinement minimizing true pixel reprojection RMSE
        double lambda = 1e-3;
        for (int iter = 0; iter < 8; ++iter)
        {
            double H[3][3]{};
            double g[3]{};
            for (size_t i = 0; i < n; ++i)
            {
                const glm::dvec3 p = fixedR_cv_world * cornersWorldEng[i] + t_cv;
                if (p.z <= 1e-4) continue;
                const double invZ = 1.0 / p.z;
                const double invZ2 = invZ * invZ;
                const double rx = (p.x * invZ - cornersUndistortedNorm[i].x) * intr.fx;
                const double ry = (p.y * invZ - cornersUndistortedNorm[i].y) * intr.fy;

                const double jx[3] = { intr.fx * invZ, 0.0, -intr.fx * p.x * invZ2 };
                const double jy[3] = { 0.0, intr.fy * invZ, -intr.fy * p.y * invZ2 };
                for (int r = 0; r < 3; ++r)
                {
                    g[r] -= jx[r] * rx + jy[r] * ry;
                    for (int c = 0; c < 3; ++c) H[r][c] += jx[r] * jx[c] + jy[r] * jy[c];
                }
            }
            for (int r = 0; r < 3; ++r) H[r][r] += lambda * (1.0 + H[r][r]);
            double dt[3]{};
            if (!SolveLinearSystem<3>(H, g, dt)) { lambda *= 10.0; continue; }
            const glm::dvec3 candT = t_cv + glm::dvec3(dt[0], dt[1], dt[2]);
            const double candErr = evalRmse(candT);
            if (candErr < curErr)
            {
                t_cv = candT;
                curErr = candErr;
                lambda = std::max(1e-6, lambda * 0.3);
            }
            else
            {
                lambda = std::min(1e6, lambda * 5.0);
            }
        }

        outCamPosWorldEng = -(glm::transpose(fixedR_cv_world) * t_cv);
        outRmsePx = curErr;
        return std::isfinite(outRmsePx) && outRmsePx < 1e6;
    }

    AprilTagSolveOutput AprilTagPnPSolver::DetectAndSolve(
        const uint8_t* grayTopToBottom,
        int width,
        int height,
        const Renderer::SimCameraConfig& camConfig,
        const Robot::Schema::VisionPipelineConfig& pipe,
        const std::array<double, 4>& cropRect,
        const std::vector<int>& fiducialIdFilters,
        const std::vector<Field::AprilTag>& aprilTags,
        double fieldLengthM,
        double fieldWidthM,
        bool hasRobotOrientation,
        const std::array<double, 6>& robotOrientationSet,
        double tagSizeM,
        int detectorThreads)
    {
        const auto tStart = std::chrono::steady_clock::now();
        AprilTagSolveOutput out;
        out.stddevs.fill(999.0);

        if (!grayTopToBottom || width <= 8 || height <= 8)
        {
            return out;
        }

        EnsureDetector(pipe.tagFamily, pipe.decimate, detectorThreads);
        if (!detector_) return out;

        // Map normalized crop [-1, 1] to pixel bounding box
        const double xMinN = std::clamp(std::min(cropRect[0], cropRect[1]), -1.0, 1.0);
        const double xMaxN = std::clamp(std::max(cropRect[0], cropRect[1]), -1.0, 1.0);
        const double yMinN = std::clamp(std::min(cropRect[2], cropRect[3]), -1.0, 1.0);
        const double yMaxN = std::clamp(std::max(cropRect[2], cropRect[3]), -1.0, 1.0);

        const int u0 = std::clamp(static_cast<int>(std::floor((xMinN * 0.5 + 0.5) * width)), 0, width - 1);
        const int u1 = std::clamp(static_cast<int>(std::ceil((xMaxN * 0.5 + 0.5) * width)), u0 + 1, width);
        const int v0 = std::clamp(static_cast<int>(std::floor((0.5 - yMaxN * 0.5) * height)), 0, height - 1);
        const int v1 = std::clamp(static_cast<int>(std::ceil((0.5 - yMinN * 0.5) * height)), v0 + 1, height);

        const int roiW = u1 - u0;
        const int roiH = v1 - v0;
        if (roiW < 16 || roiH < 16) return out;

        if (!cachedImage_ || cachedImage_->width != roiW || cachedImage_->height != roiH)
        {
            if (cachedImage_) image_u8_destroy(cachedImage_);
            cachedImage_ = image_u8_create(roiW, roiH);
        }
        image_u8_t* im = cachedImage_;
        if (!im) return out;
        for (int y = 0; y < roiH; ++y)
        {
            const uint8_t* src = grayTopToBottom + static_cast<size_t>(v0 + y) * static_cast<size_t>(width) + static_cast<size_t>(u0);
            std::memcpy(im->buf + static_cast<size_t>(y) * static_cast<size_t>(im->stride), src, static_cast<size_t>(roiW));
        }

        zarray_t* detections = apriltag_detector_detect(detector_, im);

        std::array<const Field::AprilTag*, 64> flatTagLut{};
        bool anyOutOfRangeTagId = false;
        for (const auto& t : aprilTags)
        {
            if (t.id >= 0 && t.id < 64) flatTagLut[static_cast<size_t>(t.id)] = &t;
            else anyOutOfRangeTagId = true;
        }
        auto findFieldTag = [&](int id) -> const Field::AprilTag*
        {
            if (id >= 0 && id < 64) return flatTagLut[static_cast<size_t>(id)];
            if (!anyOutOfRangeTagId) return nullptr;
            for (const auto& t : aprilTags)
            {
                if (t.id == id) return &t;
            }
            return nullptr;
        };

        const Renderer::CameraIntrinsics& intr = camConfig.intrinsics;
        const double totalAreaPx = std::max(1.0, static_cast<double>(width) * static_cast<double>(height));

        // Mount transform from parent/robot frame to camera Engine frame
        const glm::dvec3 localOffsetEng(
            camConfig.mountOffsetNwuM.y,
            camConfig.mountOffsetNwuM.z,
            camConfig.mountOffsetNwuM.x);
        const glm::dquat qYaw = glm::angleAxis(DegToRad(camConfig.yawDeg), glm::dvec3(0.0, 1.0, 0.0));
        const glm::dquat qPitch = glm::angleAxis(-DegToRad(camConfig.pitchDeg), glm::dvec3(1.0, 0.0, 0.0));
        const glm::dquat qRoll = glm::angleAxis(DegToRad(camConfig.rollDeg), glm::dvec3(0.0, 0.0, 1.0));
        const glm::dquat localRotEng = camConfig.useMountRotationQuat
            ? Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(glm::normalize(camConfig.mountRotationNwuQuat))
            : glm::normalize(qYaw * qPitch * qRoll);

        struct TagPnPCandidate
        {
            DetectedTagPixel det;
            const Field::AprilTag* fieldTag = nullptr;
            std::array<glm::dvec3, 4> cornersWorldEng{};
            std::array<glm::dvec2, 4> cornersUndistNorm{};
            glm::dmat3 ippeR_cv_world{ 1.0 };
            glm::dvec3 ippeT_cv_world{ 0.0 };
            bool hasIppeWorld = false;
        };
        std::vector<TagPnPCandidate> candidates;

        const int detCount = detections ? zarray_size(detections) : 0;
        for (int i = 0; i < detCount; ++i)
        {
            apriltag_detection_t* det = nullptr;
            zarray_get(detections, i, &det);
            if (!det) continue;

            if (!fiducialIdFilters.empty())
            {
                if (std::find(fiducialIdFilters.begin(), fiducialIdFilters.end(), det->id) == fiducialIdFilters.end())
                {
                    continue;
                }
            }

            TagPnPCandidate cand;
            cand.det.id = det->id;
            cand.det.hamming = det->hamming;
            cand.det.decisionMargin = det->decision_margin;

            for (int c = 0; c < 4; ++c)
            {
                const double u = det->p[c][0] + static_cast<double>(u0);
                const double v = det->p[c][1] + static_cast<double>(v0);
                cand.det.cornersDistortedPx[c] = glm::dvec2(u, v);

                const glm::dvec2 distNorm((u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy);
                const glm::dvec2 undistNorm = UndistortNormalizedNewton(intr, distNorm, 6);
                cand.cornersUndistNorm[c] = undistNorm;
                cand.det.cornersUndistortedPx[c] = glm::dvec2(intr.fx * undistNorm.x + intr.cx, intr.fy * undistNorm.y + intr.cy);
            }

            const glm::dvec2 centerDistPx(det->c[0] + static_cast<double>(u0), det->c[1] + static_cast<double>(v0));
            const glm::dvec2 centerUndistNorm = UndistortNormalizedNewton(
                intr,
                glm::dvec2((centerDistPx.x - intr.cx) / intr.fx, (centerDistPx.y - intr.cy) / intr.fy),
                6);
            cand.det.centerDistortedPx = centerDistPx;
            cand.det.centerUndistortedPx = glm::dvec2(intr.fx * centerUndistNorm.x + intr.cx, intr.fy * centerUndistNorm.y + intr.cy);

            // Shoelace pixel area %
            double area2 = 0.0;
            for (int c = 0; c < 4; ++c)
            {
                const int n = (c + 1) % 4;
                area2 += cand.det.cornersDistortedPx[c].x * cand.det.cornersDistortedPx[n].y
                       - cand.det.cornersDistortedPx[n].x * cand.det.cornersDistortedPx[c].y;
            }
            const double taPct = (0.5 * std::abs(area2) / totalAreaPx) * 100.0;
            if (taPct < pipe.minAreaPct || taPct > pipe.maxAreaPct) continue;
            cand.det.taPct = taPct;

            cand.det.txDeg = RadToDeg(std::atan2(centerDistPx.x - intr.cx, intr.fx));
            cand.det.tyDeg = RadToDeg(std::atan2(intr.cy - centerDistPx.y, intr.fy));
            cand.det.txncDeg = RadToDeg(std::atan2(centerUndistNorm.x, 1.0));
            cand.det.tyncDeg = RadToDeg(std::atan2(-centerUndistNorm.y, 1.0));

            // Single-tag IPPE-Square pose
            const IpPeSquareResult ippe = SolvePnPIppeSquare(cand.cornersUndistNorm, tagSizeM, intr.fx, intr.fy);
            if (ippe.valid)
            {
                cand.det.distToCamM = glm::length(ippe.t_cam_tag);
                cand.det.distToRobotM = glm::length(ippe.t_cam_tag + localOffsetEng);
                cand.det.ambiguity = ippe.ambiguity;
            }

            if (const Field::AprilTag* matchedTag = findFieldTag(det->id))
            {
                cand.fieldTag = matchedTag;
                glm::dvec3 centerEng, rEng, uEng, nEng;
                ComputeTagWorldCornersEng(*cand.fieldTag, tagSizeM, fieldLengthM, fieldWidthM,
                    cand.cornersWorldEng, centerEng, rEng, uEng, nEng);

                if (ippe.valid)
                {
                    // Tag frame in IPPE: +x = rEng, +y = -uEng (down), +z = -nEng (into wall)
                    const glm::dmat3 R_world_tag(rEng, -uEng, -nEng);
                    // R_cam_tag maps p_tag -> p_cv: p_cv = R_cam_tag * (R_tag_world * (p_world - centerEng)) + t_cam_tag
                    const glm::dmat3 R_cv_world = ippe.R_cam_tag * glm::transpose(R_world_tag);
                    const glm::dvec3 t_cv_world = ippe.t_cam_tag - R_cv_world * centerEng;
                    cand.ippeR_cv_world = R_cv_world;
                    cand.ippeT_cv_world = t_cv_world;
                    cand.hasIppeWorld = true;
                }
            }

            candidates.push_back(std::move(cand));
        }

        if (detections) apriltag_detections_destroy(detections);

        if (!candidates.empty())
        {
            std::sort(candidates.begin(), candidates.end(), [](const TagPnPCandidate& a, const TagPnPCandidate& b)
            {
                return a.det.taPct > b.det.taPct;
            });

            out.valid = true;
            out.bestTagIndex = 0;
            out.detections.reserve(candidates.size());
            for (const auto& c : candidates) out.detections.push_back(c.det);

            // Gather world correspondences for known field tags
            std::vector<glm::dvec3> worldPts;
            std::vector<glm::dvec2> imgNormPts;
            const TagPnPCandidate* bestSeed = nullptr;
            double bestAreaForSeed = -1.0;
            for (const auto& c : candidates)
            {
                if (!c.fieldTag) continue;
                for (int k = 0; k < 4; ++k)
                {
                    worldPts.push_back(c.cornersWorldEng[k]);
                    imgNormPts.push_back(c.cornersUndistNorm[k]);
                }
                if (c.hasIppeWorld && c.det.taPct > bestAreaForSeed)
                {
                    bestAreaForSeed = c.det.taPct;
                    bestSeed = &c;
                }
            }

            auto cvCamPoseToRobotBlue = [&](const glm::dmat3& R_cv_world, const glm::dvec3& camPosEng,
                glm::dvec3& outRobotBluePos, glm::dvec3& outRobotRpyDeg)
            {
                const glm::dmat3 R_world_cv = glm::transpose(R_cv_world);
                const glm::dmat3 camWorldRotMat = EngineCamRotFromCv(R_world_cv);
                const glm::dquat camWorldQuat = glm::normalize(glm::quat_cast(camWorldRotMat));
                const glm::dquat robotWorldQuatEng = glm::normalize(camWorldQuat * glm::inverse(localRotEng));
                const glm::dvec3 robotPosEng = camPosEng - (robotWorldQuatEng * localOffsetEng);

                outRobotBluePos = Field::FieldCoords::EngineToWpiNwu(robotPosEng, fieldLengthM, fieldWidthM);
                outRobotBluePos.z = std::max(0.0, outRobotBluePos.z);

                const glm::dquat robotNwuQuat = Robot::Schema::RobotSchemaLoader::ConvertEngineQuatToNWU(robotWorldQuatEng);
                const glm::dvec3 eul = glm::eulerAngles(robotNwuQuat);
                outRobotRpyDeg = glm::dvec3(RadToDeg(eul.x), RadToDeg(eul.y), WrapDeg180(RadToDeg(eul.z)));
            };

            if (!worldPts.empty() && bestSeed != nullptr)
            {
                // MegaTag1: Single-tag IPPE or Multi-tag LM
                glm::dmat3 mt1R = bestSeed->ippeR_cv_world;
                glm::dvec3 mt1T = bestSeed->ippeT_cv_world;
                double mt1Rmse = 0.0;
                if (worldPts.size() > 4)
                {
                    if (SolvePnPMultiTagLM(worldPts, imgNormPts, intr, mt1R, mt1T, mt1Rmse, 20))
                    {
                        const glm::dvec3 camPosEng = -(glm::transpose(mt1R) * mt1T);
                        cvCamPoseToRobotBlue(mt1R, camPosEng, out.mt1RobotPosBlueM, out.mt1RobotRpyDeg);
                        out.mt1ReprojRmsePx = mt1Rmse;
                        out.hasMt1 = true;
                    }
                }
                else
                {
                    // Single tag: use direct IPPE-Square pose (preserving authentic planar ambiguity)
                    mt1Rmse = EvaluatePlanarPoseErrorPx(
                        mt1R, mt1T,
                        { worldPts[0], worldPts[1], worldPts[2], worldPts[3] },
                        { imgNormPts[0], imgNormPts[1], imgNormPts[2], imgNormPts[3] },
                        intr.fx, intr.fy);
                    const glm::dvec3 camPosEng = -(glm::transpose(mt1R) * mt1T);
                    cvCamPoseToRobotBlue(mt1R, camPosEng, out.mt1RobotPosBlueM, out.mt1RobotRpyDeg);
                    out.mt1ReprojRmsePx = mt1Rmse;
                    out.hasMt1 = true;
                }

                // MegaTag2: Yaw/orientation-constrained solver — ONLY active when fresh robot_orientation_set exists
                if (pipe.enableMegaTag2 && hasRobotOrientation)
                {
                    const double rYawRad = DegToRad(robotOrientationSet[0]);
                    const double rPitchRad = DegToRad(robotOrientationSet[2]);
                    const double rRollRad = DegToRad(robotOrientationSet[4]);
                    const glm::dquat robotNwuQ = glm::normalize(glm::dquat(glm::dvec3(rRollRad, rPitchRad, rYawRad)));
                    const glm::dquat robotEngQ = Robot::Schema::RobotSchemaLoader::ConvertNWUQuatToEngine(robotNwuQ);
                    const glm::dquat camWorldEngQ = glm::normalize(robotEngQ * localRotEng);
                    const glm::dmat3 R_world_cv = CvRotFromEngineCam(glm::mat3_cast(camWorldEngQ));
                    const glm::dmat3 mt2R_cv_world = glm::transpose(R_world_cv);

                    glm::dvec3 camPosMt2Eng(0.0);
                    double mt2Rmse = 0.0;
                    if (SolveMegaTag2YawConstrained(worldPts, imgNormPts, intr, mt2R_cv_world, camPosMt2Eng, mt2Rmse))
                    {
                        cvCamPoseToRobotBlue(mt2R_cv_world, camPosMt2Eng, out.mt2RobotPosBlueM, out.mt2RobotRpyDeg);
                        out.mt2ReprojRmsePx = mt2Rmse;
                        out.hasMt2 = true;
                    }
                }

                // Dynamic stddevs[12] from distance^2, tag count, reprojection RMSE, and IPPE ambiguity
                const double tagCnt = static_cast<double>(worldPts.size() / 4);
                double avgDist = 0.0;
                for (const auto& d : out.detections) avgDist += d.distToCamM;
                avgDist /= std::max<size_t>(1, out.detections.size());

                const double distSq = std::max(0.25, avgDist * avgDist);
                const double ambPenalty = (tagCnt < 1.5) ? (1.0 + 3.0 * bestSeed->det.ambiguity) : 1.0;
                const double rmseTerm1 = std::max(0.35, out.mt1ReprojRmsePx);
                const double sigmaPos1 = std::clamp((0.008 * distSq + 0.018 * avgDist) * rmseTerm1 * ambPenalty / std::sqrt(tagCnt), 0.015, 3.0);
                const double sigmaYaw1 = std::clamp((0.6 * distSq + 1.0 * avgDist) * rmseTerm1 * ambPenalty / std::sqrt(tagCnt), 0.5, 60.0);

                const double rmseTerm2 = std::max(0.30, out.mt2ReprojRmsePx);
                const double sigmaPos2 = out.hasMt2
                    ? std::clamp((0.004 * distSq + 0.010 * avgDist) * rmseTerm2 / std::sqrt(tagCnt), 0.010, 2.0)
                    : 9999999.0;
                out.stddevs = {
                    sigmaPos1, sigmaPos1, sigmaPos1 * 1.5, 5.0, 5.0, sigmaYaw1,
                    sigmaPos2, sigmaPos2, out.hasMt2 ? (sigmaPos2 * 1.5) : 9999999.0,
                    9999999.0, 9999999.0, 9999999.0
                };
            }
        }

        const auto tEnd = std::chrono::steady_clock::now();
        out.computeMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
        return out;
    }
}
