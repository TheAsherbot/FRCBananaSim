/**
 * @file CalibrationMechanismTest.h
 * @brief Phase 7A-P4 Gate 7A verification for Flywheel, Arm, and Elevator 1 kHz ODE plants,
 *        Assembler fixes (opt-in GasStrut & elevator_cascade), and <= 5% synthetic recovery.
 */

#pragma once

#include "TestFramework.h"

namespace FRCBananaSim::Tests
{
    void RunCalibrationMechanismTest(TestContext& ctx);
}
