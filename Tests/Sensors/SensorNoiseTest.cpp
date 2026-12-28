#include "Sensors/SensorNoiseTest.h"
#include "Robot/Sensors/NoiseStream.h"
#include "Robot/Sensors/Models/IMUSensorModel.h"
#include "Robot/Sensors/Models/EncoderSensorModel.h"
#include <cmath>
namespace FRCBananaSim::Tests {
using namespace Robot::Sensors;
void RunSensorNoiseTest(TestContext& ctx) {
  // Determinism + decorrelation
  double a = NoiseStream::Gaussian(42,0,NoiseStream::StableId("imu"),0,100);
  double b = NoiseStream::Gaussian(42,0,NoiseStream::StableId("imu"),0,100);
  double c = NoiseStream::Gaussian(42,0,NoiseStream::StableId("enc"),0,100);
  TEST_EXPECT_TRUE(ctx, a==b); TEST_EXPECT_TRUE(ctx, a!=c);
  // Variance ~1
  double sum=0,sum2=0; int N=20000;
  for(int i=0;i<N;i++){double g=NoiseStream::Gaussian(7,0,123,0,i); sum+=g; sum2+=g*g;}
  TEST_EXPECT_NEAR(ctx, sum/N, 0.0, 0.05);
  TEST_EXPECT_NEAR(ctx, sum2/N, 1.0, 0.08);
  // Heading drift: constant initial bias, no white noise
  Models::IMUConfig cfg; cfg.enableNoise=true; cfg.randomSeed=99;
  cfg.gyroInitialBiasStdDev=0.01; cfg.sensorName="imu";
  Models::IMUSensorModel imu(cfg);
  double biasZ = imu.GetGyroBiasRadPerSec().z;
  for(int i=0;i<2000;i++) imu.Update({0,0,0},{0,0,0},glm::dquat(1,0,0,0),0.005);
  // 10 s * bias (approx, OU decay negligible tau=300, instability=0)
  TEST_EXPECT_NEAR(ctx, imu.GetYawRad(), biasZ*10.0, std::abs(biasZ)*0.2+0.005);
  // Noise off identity
  Models::IMUConfig off; off.enableNoise=false;
  Models::IMUSensorModel imu2(off);
  for(int i=0;i<100;i++) imu2.Update({0,0,0},{0,0,0},glm::dquat(1,0,0,0),0.005);
  TEST_EXPECT_NEAR(ctx, imu2.GetYawRad(), 0.0, 1e-12);
  // Encoder noise reproducible + variance
  Models::EncoderSensorModel e1(4096,1,false,0), e2(4096,1,false,0);
  e1.SetNoise(0.001,0.01,true,5,1,0,"enc"); e2.SetNoise(0.001,0.01,true,5,1,0,"enc");
  double es=0,es2=0; bool same=true;
  for(int i=0;i<2000;i++){e1.Update(0,0,0.005);e2.Update(0,0,0.005);
    if(e1.GetPositionRotations()!=e2.GetPositionRotations()) same=false;
    es+=e1.GetPositionRotations(); es2+=e1.GetPositionRotations()*e1.GetPositionRotations();}
  TEST_EXPECT_TRUE(ctx, same);
  double var = es2/2000 - (es/2000)*(es/2000);
  TEST_EXPECT_TRUE(ctx, var > 0.25e-6 && var < 4e-6);
}}
