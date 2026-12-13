#include "Tools/FieldBuilder/ExpressionEval.h"
#include <cctype>
#include <cmath>
#include <cstdlib>

namespace FRCBananaSim::Tools::FieldBuilder {
namespace {

struct Parser {
    const char* p;
    std::string error;

    void SkipSpaces() { while (*p == ' ' || *p == '\t') ++p; }
    bool Eat(char c) {
        SkipSpaces();
        if (*p != c) return false;
        ++p;
        return true;
    }
    bool Fail(const char* msg) {
        if (error.empty()) error = msg;
        return false;
    }

    // expr := term { ('+'|'-') term }
    bool ParseExpr(double& out) {
        if (!ParseTerm(out)) return false;
        for (;;) {
            if (Eat('+')) {
                double rhs;
                if (!ParseTerm(rhs)) return false;
                out += rhs;
            } else if (Eat('-')) {
                double rhs;
                if (!ParseTerm(rhs)) return false;
                out -= rhs;
            } else {
                return true;
            }
        }
    }
    // term := factor { ('*'|'/'|'%') factor | factor }
    // A factor directly following another is implicit
    // multiplication: "2pi", "2(3+1)", "(1+1)(2+2)".
    bool ParseTerm(double& out) {
        if (!ParseFactor(out)) return false;
        for (;;) {
            if (Eat('*')) {
                double rhs;
                if (!ParseFactor(rhs)) return false;
                out *= rhs;
            } else if (Eat('/')) {
                double rhs;
                if (!ParseFactor(rhs)) return false;
                if (rhs == 0.0) return Fail("division by zero");
                out /= rhs;
            } else if (Eat('%')) {
                double rhs;
                if (!ParseFactor(rhs)) return false;
                if (rhs == 0.0) return Fail("modulo by zero");
                out = std::fmod(out, rhs);
            } else {
                SkipSpaces();
                if (*p == '(' || std::isdigit((unsigned char)*p) ||
                    *p == '.' || std::isalpha((unsigned char)*p)) {
                    double rhs;
                    if (!ParseFactor(rhs)) return false;
                    out *= rhs;
                } else {
                    return true;
                }
            }
        }
    }
    // factor := unary [ '^' factor ]  (right-associative, so
    // 2^3^2 = 2^(3^2) = 512). Unary binds looser than ^ on the
    // left: -2^2 = -(2^2) = -4, but 2^-2 works.
    bool ParseFactor(double& out) {
        SkipSpaces();
        if (Eat('-')) {
            if (!ParseFactor(out)) return false;
            out = -out;
            return true;
        }
        if (Eat('+')) return ParseFactor(out);
        if (!ParsePrimary(out)) return false;
        if (Eat('^')) {
            double exp;
            if (!ParseFactor(exp)) return false;
            out = std::pow(out, exp);
        }
        return true;
    }
    bool ParsePrimary(double& out) {
        SkipSpaces();
        if (Eat('(')) {
            if (!ParseExpr(out)) return false;
            if (!Eat(')')) return Fail("missing closing )");
            return true;
        }
        if (std::isdigit((unsigned char)*p) || *p == '.') {
            // Scan a plain decimal number by hand so strtod
            // extras (hex, inf, nan) are not accepted.
            const char* start = p;
            bool anyDigit = false;
            while (std::isdigit((unsigned char)*p)) { ++p; anyDigit = true; }
            if (*p == '.') {
                ++p;
                while (std::isdigit((unsigned char)*p)) { ++p; anyDigit = true; }
            }
            if (!anyDigit) return Fail("expected a number");
            if (*p == 'e' || *p == 'E') {
                const char* save = p;
                ++p;
                if (*p == '+' || *p == '-') ++p;
                if (std::isdigit((unsigned char)*p)) {
                    while (std::isdigit((unsigned char)*p)) ++p;
                } else {
                    p = save; // "2e" = 2 * e (constant)
                }
            }
            out = std::strtod(std::string(start, p).c_str(), nullptr);
            return true;
        }
        if (std::isalpha((unsigned char)*p)) {
            const char* start = p;
            while (std::isalpha((unsigned char)*p)) ++p;
            std::string name(start, p);
            const double kPi = 3.14159265358979323846;
            if (name == "pi") { out = kPi; return true; }
            if (name == "tau") { out = 2.0 * kPi; return true; }
            if (name == "e") { out = 2.71828182845904523536; return true; }
            return Fail("unknown name (only pi, tau, e)");
        }
        return Fail(*p ? "unexpected character" : "unexpected end");
    }
};

} // namespace

bool EvaluateExpression(const std::string& text, double& out,
                        std::string* error) {
    Parser parser{text.c_str(), ""};
    parser.SkipSpaces();
    if (*parser.p == '\0') {
        if (error) *error = "empty";
        return false;
    }
    double value = 0.0;
    if (!parser.ParseExpr(value)) {
        if (error) *error = parser.error;
        return false;
    }
    parser.SkipSpaces();
    if (*parser.p != '\0') {
        if (error) *error = "trailing characters";
        return false;
    }
    if (!std::isfinite(value)) {
        if (error) *error = "result is not finite";
        return false;
    }
    out = value;
    return true;
}

} // namespace FRCBananaSim::Tools::FieldBuilder
