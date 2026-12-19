/**
 * @file FmsGatingTest.h
 * @brief FMS gating: the desktop client must not send backfill/bundle
 *        requests while the robot reports FMS-enabled.
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    void RunFmsGatingTest(TestContext& ctx);
}
