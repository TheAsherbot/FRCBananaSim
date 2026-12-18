/**
 * @file RecorderLoopbackTest.h
 * @brief Loopback tests for BananaSimStreamClient + ChunkTransfer.
 *
 * The vendored ntcore is a Windows .lib, so a real in-process NT4
 * server/client pair cannot link on Linux. These tests drive the client's
 * transport seam with a fake robot peer that speaks the exact wire formats
 * (FrameCodec frames, schema/state JSON, BSB1 bundle, ChunkFrames), which
 * is everything except ntcore's own pub/sub plumbing.
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    void RunRecorderLoopbackTest(TestContext& ctx);
}
