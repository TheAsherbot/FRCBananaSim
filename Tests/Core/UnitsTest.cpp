/**
 * @file UnitsTest.cpp
 * @brief Implementation of unit conversion tests against canonical SI constants.
 */

#include "UnitsTest.h"
#include "TestFramework.h"
#include "Core/Units/Units.h"

#include <iostream>
#include <numbers>
#include <string>

namespace FRCBananaSim::Tests
{
    using Core::Units::Units;

    void RunUnitsTest(TestContext& ctx)
    {
        std::cout << "[RUN ] UnitsTest\n";
        constexpr double tolerance = 1e-5;

        // Length
        TEST_EXPECT_NEAR(ctx, Units::Inches(1.0), 0.0254, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::Feet(1.0), 0.3048, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::Centimeters(100.0), 1.0, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::Millimeters(1000.0), 1.0, tolerance);

        // Mass
        TEST_EXPECT_NEAR(ctx, Units::Pounds(1.0), 0.45359237, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::Grams(1000.0), 1.0, tolerance);

        // Angle
        TEST_EXPECT_NEAR(ctx, Units::Degrees(180.0), std::numbers::pi, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::Rotations(1.0), 2.0 * std::numbers::pi, tolerance);

        // Velocity & Rotational Speed
        TEST_EXPECT_NEAR(ctx, Units::RPM(60.0), 2.0 * std::numbers::pi, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::RPM(6000.0), 200.0 * std::numbers::pi, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::MilesPerHour(60.0), 26.8224, tolerance);

        // Torque & Force
        TEST_EXPECT_NEAR(ctx, Units::FootPounds(1.0), 1.3558179483314, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::PoundForce(1.0), 4.4482216152605, tolerance);

        // String parsing ToSI
        TEST_EXPECT_NEAR(ctx, Units::ToSI(10.0, "in"), 0.254, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::ToSI(50.0, "lbs"), 22.6796185, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::ToSI(6000.0, "rpm"), 200.0 * std::numbers::pi, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::ToSI(12.0, "V"), 12.0, tolerance);

        // Direct cross-conversion
        TEST_EXPECT_NEAR(ctx, Units::Convert(1.0, "in", "cm"), 2.54, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::Convert(360.0, "deg", "rot"), 1.0, tolerance);

        // Validation
        TEST_EXPECT_TRUE(ctx, Units::IsValidUnit("in"));
        TEST_EXPECT_TRUE(ctx, Units::IsValidUnit("rpm"));
        TEST_EXPECT_TRUE(ctx, Units::IsValidUnit("kg*m^2"));
        TEST_EXPECT_TRUE(ctx, Units::IsValidUnit("N*m*s/rad"));
        TEST_EXPECT_TRUE(ctx, Units::IsValidUnit("N/m"));
        TEST_EXPECT_TRUE(ctx, Units::IsValidUnit("ohm"));
        TEST_EXPECT_TRUE(ctx, Units::IsValidUnit("W"));
        TEST_EXPECT_NEAR(ctx, Units::ToSI(1.0, "kg*m^2"), 1.0, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::ToSI(1.0, "g*cm^2"), 1e-7, 1e-12);
        TEST_EXPECT_NEAR(ctx, Units::ToSI(2.5, "kN/m"), 2500.0, tolerance);
        TEST_EXPECT_NEAR(ctx, Units::ToSI(23.0, "mohm"), 0.023, tolerance);
        TEST_EXPECT_FALSE(ctx, Units::IsValidUnit("banana_units"));

        // Multi-Unit Mathematical Expressions
        double res = 0.0;
        std::string err;

        // 1. Mixed Angle Calculation: 1/4rad + 72deg -> degrees
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("1/4rad + 72deg", "deg", res, err));
        TEST_EXPECT_NEAR(ctx, res, 86.32394, tolerance);

        // 2. Mixed Length Calculation: 0.195m + 2" -> meters
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("0.195m + 2\"", "m", res, err));
        TEST_EXPECT_NEAR(ctx, res, 0.2458, tolerance);

        // 3. Parentheses, Mixed Units, and Scalar Division: (12in + 4cm)/2 -> inches
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("(12in + 4cm)/2", "in", res, err));
        TEST_EXPECT_NEAR(ctx, res, 6.78740, tolerance);

        // 4. Scalar Multiplication with Dimensional Unit: 2 * 3in -> meters
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("2 * 3in", "m", res, err));
        TEST_EXPECT_NEAR(ctx, res, 0.1524, tolerance);

        // 5. Bare Number Inherits Field Unit: 0.195 + 2" -> meters
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("0.195 + 2\"", "m", res, err));
        TEST_EXPECT_NEAR(ctx, res, 0.2458, tolerance);

        // 6. Negative Numbers and Fractions: -5deg + 1/4rad -> degrees
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("-5deg + 1/4rad", "deg", res, err));
        TEST_EXPECT_NEAR(ctx, res, 9.32394, tolerance);

        // 7. Constant Pi with Fraction and Attached Unit: pi/2 rad -> degrees
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("pi/2 rad", "deg", res, err));
        TEST_EXPECT_NEAR(ctx, res, 90.0, tolerance);

        // 8. Constant Pi with Scalar Multiplication: 2 * pi rad -> degrees
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("2 * pi rad", "deg", res, err));
        TEST_EXPECT_NEAR(ctx, res, 360.0, tolerance);

        // 9. Dimensionless Ratio via Cancellation: (10in) / (2in) -> scalar 5.0
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("(10in) / (2in)", "", res, err));
        TEST_EXPECT_NEAR(ctx, res, 5.0, tolerance);

        // 10. Fractions with Quotes: 3/8" -> inches
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("3/8\"", "in", res, err));
        TEST_EXPECT_NEAR(ctx, res, 0.375, tolerance);

        // 11. Scientific Notation with Units: 1.5e-3 m + 2mm -> mm
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("1.5e-3 m + 2mm", "mm", res, err));
        TEST_EXPECT_NEAR(ctx, res, 3.5, tolerance);

        // 12. Foot and Inch Quotes: 1' + 6" -> inches
        TEST_EXPECT_TRUE(ctx, Units::EvaluateExpression("1' + 6\"", "in", res, err));
        TEST_EXPECT_NEAR(ctx, res, 18.0, tolerance);

        // Error Handling / Rejection tests:
        // A. Incompatible Dimensions: 2m + 90deg
        TEST_EXPECT_FALSE(ctx, Units::EvaluateExpression("2m + 90deg", "m", res, err));
        TEST_EXPECT_FALSE(ctx, err.empty());

        // B. Division by Zero: 1/0 in
        TEST_EXPECT_FALSE(ctx, Units::EvaluateExpression("1/0 in", "in", res, err));
        TEST_EXPECT_FALSE(ctx, err.empty());

        // C. Syntax Error: Missing closing parenthesis
        TEST_EXPECT_FALSE(ctx, Units::EvaluateExpression("(2in + 3", "in", res, err));
        TEST_EXPECT_FALSE(ctx, err.empty());

        // D. Target Unit Dimension Mismatch: 90deg entered into meter field
        TEST_EXPECT_FALSE(ctx, Units::EvaluateExpression("90deg", "m", res, err));
        TEST_EXPECT_FALSE(ctx, err.empty());

        // E. Unrecognized Identifier
        TEST_EXPECT_FALSE(ctx, Units::EvaluateExpression("5banana", "m", res, err));
        TEST_EXPECT_FALSE(ctx, err.empty());

        std::cout << "[DONE] UnitsTest\n";
    }
}
