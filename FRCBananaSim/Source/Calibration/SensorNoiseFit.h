#pragma once
#include <string>
#include <vector>
namespace FRCBananaSim::Calibration
{
    // SN-3: fit sensor-noise parameters from stationary recorder data.
    // Allan deviation separates white noise (density) from bias
    // instability (floor). Gates refuse garbage with named reasons.
    struct AllanPoint { double tauS = 0; double adev = 0; };
    struct StationaryGyroFit
    {
        bool ok = false;
        std::string gateFailure;          ///< named reason when !ok
        double whiteNoiseDensity = 0;     ///< rad/s/sqrt(Hz), measured
        double biasInstability = 0;       ///< rad/s, measured (Allan floor)
        double biasCorrelationTimeS = 0;  ///< s, from floor location
        double driftSlopeRadS = 0;        ///< mean rate (deg/min in GUI)
        double holdoutAdevError = 0;      ///< relative, fit vs holdout
        std::vector<AllanPoint> allan;    ///< for GUI log-log plot
    };
    struct StationaryEncoderFit
    {
        bool ok = false;
        std::string gateFailure;
        double positionNoiseStdDevRot = 0; ///< excess above quantization
        double velocityNoiseStdDevRps = 0;
    };
    std::vector<AllanPoint> OverlappingAllanDeviation(
        const std::vector<double>& rate, double dtS);
    StationaryGyroFit FitStationaryGyro(
        const std::vector<double>& rateRadS, double dtS,
        double minDurationS = 30.0);
    StationaryEncoderFit FitStationaryEncoder(
        const std::vector<double>& posRot,
        const std::vector<double>& velRps, double cpr,
        double minSamples = 500);
    // SN-4 rotation test: scale factor from known total rotation.
    double FitGyroScaleFactorPpm(double measuredRotationRad,
                                 double trueRotationRad);
}
