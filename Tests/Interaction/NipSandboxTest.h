/**
 * @file NipSandboxTest.h
 * @brief Phase 0 sandbox benchmark: evaluates time-stepping integration schemes (Scheme A vs B)
 *        against a 50 kHz numerical reference for a ball passing through a driven roller and rigid hood.
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    /**
     * @brief Executes Phase 0 time-stepping accuracy, stability, and convergence benchmark.
     * @param ctx Test execution context.
     */
    void RunNipSandboxTest(TestContext& ctx);
}
