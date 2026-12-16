/**
 * @file Block10CameraTests.h
 * @brief Automated verification for Block 10 camera optics, Brown-Conrady distortion, 360 deg/s motion blur, exposure/noise, and NT4 Limelight server.
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    void RunBlock10CameraTests(TestContext& ctx);
}
