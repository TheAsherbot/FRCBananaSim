/**
 * @file EngineCollisionTest.h
 * @brief Unit and integration tests for Block 6.5 Phase P2 engine collision capabilities.
 *
 * Verifies:
 *  - EC1: ConvexHull shape creation, compound hull settings, and Jolt physical dynamics.
 *  - EC2: ObjectLayers::GamePiece collision filtering against NonMoving floor and Moving bodies.
 *  - EC3: Sub-shape role contact validation (Structure accepts contact, IgnoreBall rejects contact).
 *  - EC4: Schema v1.1 manifest (bodies + collisionGeometry) and sidecar (rollers, collisionOverrides, ballPath) roundtrip.
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    /**
     * @brief Executes the EngineCollisionTest suite.
     * @param ctx Test execution context.
     */
    void RunEngineCollisionTest(TestContext& ctx);
}
