/**
 * @file RollerContactSpikeTest.h
 * @brief Day 6 Contact Physics Spike: Headless comparative evaluation of Designs A, B, and C.
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    /**
     * @brief Runs the Day 6 Contact Physics Spike evaluating:
     * - Design A: Math-only (Hunt-Crossley + Coulomb traction, no Jolt roller collider)
     * - Design B: Jolt cylinder collider (rigid CCD + zeroed friction) + math compliance/traction overlay
     * - Design C: Jolt cylinder collider + ContactSettings relative surface velocity
     *
     * Evaluates all 5 selection criteria:
     * 1. Zero tunneling at 14.5 m/s
     * 2. Ingestion of 6" ball at 1.0–4.0 m/s
     * 3. Exit speed within 5% of Block 6 oracle
     * 4. Flywheel RPM sag within 10%
     * 5. Per-step cost < 5 us per roller-ball pair
     */
    void RunRollerContactSpikeTest(TestContext& ctx);
}
