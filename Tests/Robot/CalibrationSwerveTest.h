/**
 * @file CalibrationSwerveTest.h
 * @brief Synthetic ground-truth recovery & fail-closed bundle tests for Phase 7A-P3 (Battery, Steer Scrub, Drive/Tire).
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    void RunCalibrationSwerveTest(TestContext& ctx);
    void RunRealSwerveBench(TestContext& ctx);
}
