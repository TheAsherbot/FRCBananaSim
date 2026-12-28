#include "Calibration/SensorNoiseFit.h"
#include <algorithm>
#include <cmath>
#include <numeric>
namespace FRCBananaSim::Calibration
{
    std::vector<AllanPoint> OverlappingAllanDeviation(
        const std::vector<double>& y, double dt)
    {
        std::vector<AllanPoint> out;
        const size_t n = y.size();
        if (n < 16 || dt <= 0) return out;
        // Prefix sums for cluster averages.
        std::vector<double> pre(n + 1, 0.0);
        for (size_t i = 0; i < n; ++i) pre[i + 1] = pre[i] + y[i];
        for (size_t m = 1; m <= n / 4; m = (m < 8 ? m + 1 : m * 3 / 2))
        {
            double sum = 0; size_t cnt = 0;
            for (size_t i = 0; i + 2 * m <= n; ++i)
            {
                double a1 = (pre[i + m] - pre[i]) / double(m);
                double a2 = (pre[i + 2 * m] - pre[i + m]) / double(m);
                double d = a2 - a1; sum += d * d; ++cnt;
            }
            if (cnt) out.push_back({double(m) * dt,
                                    std::sqrt(sum / (2.0 * double(cnt)))});
            if (m == n / 4) break;
        }
        return out;
    }
    StationaryGyroFit FitStationaryGyro(const std::vector<double>& rate,
                                        double dt, double minDurationS)
    {
        StationaryGyroFit r;
        double dur = double(rate.size()) * dt;
        if (dt <= 0 || dur < minDurationS)
        { r.gateFailure = "too short: need >= " + std::to_string(int(minDurationS)) + " s stationary"; return r; }
        double mean = std::accumulate(rate.begin(), rate.end(), 0.0) / rate.size();
        double var = 0, maxAbs = 0;
        for (double v : rate) { var += (v-mean)*(v-mean); maxAbs = std::max(maxAbs, std::abs(v-mean)); }
        var /= rate.size();
        if (maxAbs > std::max(0.05, 8.0*std::sqrt(var))) // bumped robot excursion
        { r.gateFailure = "not stationary: rate excursion (robot bumped?)"; return r; }
        r.allan = OverlappingAllanDeviation(rate, dt);
        if (r.allan.size() < 3) { r.gateFailure = "insufficient Allan points"; return r; }
        // White density from smallest tau: density = adev * sqrt(tau)
        r.whiteNoiseDensity = r.allan.front().adev * std::sqrt(r.allan.front().tauS);
        // Bias instability from Allan floor (adev_min / 0.664)
        auto floorIt = std::min_element(r.allan.begin(), r.allan.end(),
            [](const AllanPoint& a, const AllanPoint& b){ return a.adev < b.adev; });
        r.biasInstability = floorIt->adev / 0.664;
        r.biasCorrelationTimeS = floorIt->tauS;
        r.driftSlopeRadS = mean;
        // Holdout: fit density on first half, compare adev on second.
        size_t half = rate.size() / 2;
        std::vector<double> first(rate.begin(), rate.begin()+half);
        std::vector<double> second(rate.begin()+half, rate.end());
        auto a1 = OverlappingAllanDeviation(first, dt);
        auto a2 = OverlappingAllanDeviation(second, dt);
        if (!a1.empty() && !a2.empty() && a1.front().adev > 0)
            r.holdoutAdevError = std::abs(a2.front().adev - a1.front().adev) / a1.front().adev;
        r.ok = true;
        return r;
    }
    StationaryEncoderFit FitStationaryEncoder(const std::vector<double>& pos,
        const std::vector<double>& vel, double cpr, double minSamples)
    {
        StationaryEncoderFit r;
        if (double(pos.size()) < minSamples)
        { r.gateFailure = "too few samples"; return r; }
        auto stddev = [](const std::vector<double>& v){
            if (v.empty()) return 0.0;
            double m = std::accumulate(v.begin(), v.end(), 0.0)/v.size();
            double s=0; for(double x:v) s+=(x-m)*(x-m);
            return std::sqrt(s/v.size()); };
        double posStd = stddev(pos);
        double quantVar = (cpr > 0) ? (1.0/cpr)*(1.0/cpr)/12.0 : 0.0;
        r.positionNoiseStdDevRot = std::sqrt(std::max(0.0, posStd*posStd - quantVar));
        r.velocityNoiseStdDevRps = stddev(vel);
        r.ok = true;
        return r;
    }
    double FitGyroScaleFactorPpm(double measured, double trueRot)
    {
        if (std::abs(trueRot) < 1e-9) return 0.0;
        return (measured / trueRot - 1.0) * 1e6;
    }
}
