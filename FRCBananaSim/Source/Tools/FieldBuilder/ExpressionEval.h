#pragma once
#include <string>

namespace FRCBananaSim::Tools::FieldBuilder {

// Evaluate a small arithmetic expression typed into a numeric
// field, e.g. "0.901700 / 2", "(1.2 + 0.3) * 2", "-pi / 4".
// Supports + - * / % ^ (right-associative), parentheses, unary
// +/-, implicit multiplication ("2pi", "2(3+1)"), and the
// constants pi, tau, e. Returns false (and sets *error when
// given) for empty input, syntax errors, division/modulo by
// zero, and non-finite results; `out` is left untouched then.
bool EvaluateExpression(const std::string& text, double& out,
                        std::string* error = nullptr);

} // namespace FRCBananaSim::Tools::FieldBuilder
