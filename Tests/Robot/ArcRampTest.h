/**
 * @file ArcRampTest.h
 * @brief Test suite validating arced ramp schema serialization, compound discretization, and smooth Jolt physics contact.
 */

#pragma once

namespace FRCBananaSim::Tests
{
    struct TestContext;

    /**
     * @brief Executes the arced ramp test suite.
     * @param ctx Active test context tracking assertion successes and failures.
     */
    void RunArcRampTest(TestContext& ctx);
}
