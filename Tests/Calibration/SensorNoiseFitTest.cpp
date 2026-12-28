#include "Calibration/SensorNoiseFitTest.h"
#include "Calibration/SensorNoiseFit.h"
#include "Robot/Sensors/NoiseStream.h"
#include <cmath>
namespace FRCBananaSim::Tests {
void RunSensorNoiseFitTest(TestContext& ctx) {
  using namespace Calibration;
  // Synthetic stationary: density 0.002 at 100 Hz -> sample std 0.02, bias 0.001
  std::vector<double> rate;
  for (int i=0;i<12000;i++)
    rate.push_back(0.001 + 0.02*Robot::Sensors::NoiseStream::Gaussian(3,0,42,0,i));
  auto fit = FitStationaryGyro(rate, 0.01);
  TEST_EXPECT_TRUE(ctx, fit.ok);
  TEST_EXPECT_NEAR(ctx, fit.whiteNoiseDensity, 0.002, 0.0004);
  TEST_EXPECT_NEAR(ctx, fit.driftSlopeRadS, 0.001, 0.001);
  TEST_EXPECT_TRUE(ctx, fit.holdoutAdevError < 0.3);
  // Gates
  std::vector<double> shorty(100, 0.0);
  TEST_EXPECT_TRUE(ctx, !FitStationaryGyro(shorty, 0.01).ok);
  auto bumped = rate; bumped[5000] = 1.0;
  auto bf = FitStationaryGyro(bumped, 0.01);
  TEST_EXPECT_TRUE(ctx, !bf.ok && !bf.gateFailure.empty());
  // Encoder
  std::vector<double> pos, vel;
  for (int i=0;i<2000;i++){ pos.push_back(0.001*Robot::Sensors::NoiseStream::Gaussian(4,0,43,0,i));
    vel.push_back(0.01*Robot::Sensors::NoiseStream::Gaussian(4,0,43,1,i)); }
  auto ef = FitStationaryEncoder(pos, vel, 4096);
  TEST_EXPECT_TRUE(ctx, ef.ok);
  TEST_EXPECT_NEAR(ctx, ef.positionNoiseStdDevRot, 0.001, 0.0003);
  TEST_EXPECT_NEAR(ctx, FitGyroScaleFactorPpm(6.35, 6.283185307), 10630.0, 100.0);
}}
