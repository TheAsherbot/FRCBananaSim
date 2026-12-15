/**
 * @file Units.cpp
 * @brief Implementation of dimensional unit conversion mathematics and string parsing.
 */

#include "Units.h"
#include "Utils/Log.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

namespace FRCBananaSim::Core::Units
{
    namespace
    {
        constexpr double pi = std::numbers::pi;

        std::string ToLower(const std::string& str)
        {
            std::string result = str;
            std::transform(result.begin(), result.end(), result.begin(), [](unsigned char c)
                {
                    return static_cast<char>(std::tolower(c));
                });
            return result;
        }

        enum class Dimension
        {
            Dimensionless,
            Length,
            Mass,
            Angle,
            Time,
            LinearVelocity,
            AngularVelocity,
            Torque,
            Force,
            ElectricalVoltage,
            ElectricalCurrent,
            ElectricalResistance,
            ElectricalPower,
            RotationalInertia,
            RotationalDamping,
            LinearDamping,
            RotationalStiffness,
            LinearStiffness,
            LinearAcceleration,
            AngularAcceleration,
            Density
        };

        const char* DimensionToString(Dimension d)
        {
            switch (d)
            {
            case Dimension::Dimensionless: return "Dimensionless";
            case Dimension::Length: return "Length";
            case Dimension::Mass: return "Mass";
            case Dimension::Angle: return "Angle";
            case Dimension::Time: return "Time";
            case Dimension::LinearVelocity: return "Linear Velocity";
            case Dimension::AngularVelocity: return "Angular Velocity";
            case Dimension::Torque: return "Torque";
            case Dimension::Force: return "Force";
            case Dimension::ElectricalVoltage: return "Voltage";
            case Dimension::ElectricalCurrent: return "Current";
            case Dimension::ElectricalResistance: return "Resistance";
            case Dimension::ElectricalPower: return "Power";
            case Dimension::RotationalInertia: return "Rotational Inertia";
            case Dimension::RotationalDamping: return "Rotational Damping";
            case Dimension::LinearDamping: return "Linear Damping";
            case Dimension::RotationalStiffness: return "Rotational Stiffness";
            case Dimension::LinearStiffness: return "Linear Stiffness";
            case Dimension::LinearAcceleration: return "Linear Acceleration";
            case Dimension::AngularAcceleration: return "Angular Acceleration";
            case Dimension::Density: return "Density";
            }
            return "Unknown";
        }

        bool ResolveUnitName(const std::string& rawUnit, Dimension& outDim, double& outFactorToSI)
        {
            std::string u = ToLower(rawUnit);

            size_t first = u.find_first_not_of(" \t\r\n");
            if (first == std::string::npos)
            {
                outDim = Dimension::Dimensionless;
                outFactorToSI = 1.0;
                return true;
            }
            size_t last = u.find_last_not_of(" \t\r\n");
            u = u.substr(first, last - first + 1);

            if (u.empty() || u == "none" || u == "scalar" || u == "ratio" || u == "count" ||
                u == "s/60" || u == "s/60deg" || u == "sec/60")
            {
                outDim = Dimension::Dimensionless;
                outFactorToSI = 1.0;
                return true;
            }

            // Length (SI: meters)
            if (u == "m" || u == "meter" || u == "meters")
            { outDim = Dimension::Length; outFactorToSI = 1.0; return true; }
            if (u == "cm" || u == "centimeter" || u == "centimeters")
            { outDim = Dimension::Length; outFactorToSI = 0.01; return true; }
            if (u == "mm" || u == "millimeter" || u == "millimeters")
            { outDim = Dimension::Length; outFactorToSI = 0.001; return true; }
            if (u == "in" || u == "inch" || u == "inches" || u == "\"")
            { outDim = Dimension::Length; outFactorToSI = 0.0254; return true; }
            if (u == "ft" || u == "foot" || u == "feet" || u == "'")
            { outDim = Dimension::Length; outFactorToSI = 0.3048; return true; }
            if (u == "yd" || u == "yard" || u == "yards")
            { outDim = Dimension::Length; outFactorToSI = 0.9144; return true; }

            // Angle (SI: radians)
            if (u == "rad" || u == "radian" || u == "radians")
            { outDim = Dimension::Angle; outFactorToSI = 1.0; return true; }
            if (u == "deg" || u == "degree" || u == "degrees" || u == "°" || u == "\xc2\xb0" || u == "\xb0")
            { outDim = Dimension::Angle; outFactorToSI = pi / 180.0; return true; }
            if (u == "rot" || u == "rev" || u == "rotation" || u == "rotations" || u == "revolution" || u == "revolutions" || u == "turn" || u == "turns")
            { outDim = Dimension::Angle; outFactorToSI = 2.0 * pi; return true; }

            // Mass (SI: kilograms)
            if (u == "kg" || u == "kilogram" || u == "kilograms")
            { outDim = Dimension::Mass; outFactorToSI = 1.0; return true; }
            if (u == "g" || u == "gram" || u == "grams")
            { outDim = Dimension::Mass; outFactorToSI = 0.001; return true; }
            if (u == "lb" || u == "lbs" || u == "pound" || u == "pounds" || u == "#")
            { outDim = Dimension::Mass; outFactorToSI = 0.45359237; return true; }
            if (u == "oz" || u == "ounce" || u == "ounces")
            { outDim = Dimension::Mass; outFactorToSI = 0.028349523125; return true; }

            // Time (SI: seconds)
            if (u == "s" || u == "sec" || u == "second" || u == "seconds")
            { outDim = Dimension::Time; outFactorToSI = 1.0; return true; }
            if (u == "ms" || u == "msec" || u == "millisecond" || u == "milliseconds")
            { outDim = Dimension::Time; outFactorToSI = 0.001; return true; }
            if (u == "min" || u == "minute" || u == "minutes")
            { outDim = Dimension::Time; outFactorToSI = 60.0; return true; }

            // Linear Velocity (SI: m/s)
            if (u == "m/s" || u == "mps")
            { outDim = Dimension::LinearVelocity; outFactorToSI = 1.0; return true; }
            if (u == "ft/s" || u == "fps")
            { outDim = Dimension::LinearVelocity; outFactorToSI = 0.3048; return true; }
            if (u == "in/s" || u == "ips")
            { outDim = Dimension::LinearVelocity; outFactorToSI = 0.0254; return true; }
            if (u == "mph")
            { outDim = Dimension::LinearVelocity; outFactorToSI = 0.44704; return true; }

            // Angular Velocity (SI: rad/s)
            if (u == "rad/s" || u == "radps")
            { outDim = Dimension::AngularVelocity; outFactorToSI = 1.0; return true; }
            if (u == "deg/s" || u == "degps")
            { outDim = Dimension::AngularVelocity; outFactorToSI = pi / 180.0; return true; }
            if (u == "rpm")
            { outDim = Dimension::AngularVelocity; outFactorToSI = 2.0 * pi / 60.0; return true; }

            // Force (SI: Newtons)
            if (u == "n" || u == "newton" || u == "newtons")
            { outDim = Dimension::Force; outFactorToSI = 1.0; return true; }
            if (u == "lbf" || u == "pound-force" || u == "pounds-force")
            { outDim = Dimension::Force; outFactorToSI = 4.4482216152605; return true; }

            // Torque (SI: N*m)
            if (u == "n*m" || u == "nm" || u == "n-m" || u == "newton-meter" || u == "newton_meter" || u == "newton-meters")
            { outDim = Dimension::Torque; outFactorToSI = 1.0; return true; }
            if (u == "ft*lb" || u == "ft*lbs" || u == "ft*lbf" || u == "ft-lb" || u == "ft-lbs" || u == "ft_lb" || u == "foot-pound" || u == "foot-pounds")
            { outDim = Dimension::Torque; outFactorToSI = 1.3558179483314; return true; }
            if (u == "in*lb" || u == "in*lbs" || u == "in-lb" || u == "in-lbs" || u == "in_lb" || u == "inch-pound" || u == "inch-pounds")
            { outDim = Dimension::Torque; outFactorToSI = 0.112984829; return true; }
            if (u == "kg*cm" || u == "kgcm" || u == "kg-cm" || u == "kg_cm")
            { outDim = Dimension::Torque; outFactorToSI = 0.0980665; return true; }

            // Electrical (SI: Volts, Amperes, Ohms, Watts)
            if (u == "v" || u == "volt" || u == "volts")
            { outDim = Dimension::ElectricalVoltage; outFactorToSI = 1.0; return true; }
            if (u == "mv" || u == "millivolt" || u == "millivolts")
            { outDim = Dimension::ElectricalVoltage; outFactorToSI = 0.001; return true; }
            if (u == "a" || u == "amp" || u == "amps" || u == "ampere" || u == "amperes")
            { outDim = Dimension::ElectricalCurrent; outFactorToSI = 1.0; return true; }
            if (u == "ma" || u == "milliamp" || u == "milliamps" || u == "milliampere")
            { outDim = Dimension::ElectricalCurrent; outFactorToSI = 0.001; return true; }
            if (u == "ohm" || u == "ohms")
            { outDim = Dimension::ElectricalResistance; outFactorToSI = 1.0; return true; }
            if (u == "mohm" || u == "mohms" || u == "milliohm" || u == "milliohms")
            { outDim = Dimension::ElectricalResistance; outFactorToSI = 0.001; return true; }
            if (u == "w" || u == "watt" || u == "watts")
            { outDim = Dimension::ElectricalPower; outFactorToSI = 1.0; return true; }

            // Rotational Inertia (SI: kg*m^2)
            if (u == "kg*m^2" || u == "kg*m2" || u == "kgm2" || u == "kg-m^2" || u == "kg_m2")
            { outDim = Dimension::RotationalInertia; outFactorToSI = 1.0; return true; }
            if (u == "g*cm^2" || u == "g*cm2" || u == "gcm2")
            { outDim = Dimension::RotationalInertia; outFactorToSI = 1e-7; return true; }
            if (u == "lb*in^2" || u == "lb*in2" || u == "lbin2")
            { outDim = Dimension::RotationalInertia; outFactorToSI = 0.45359237 * 0.0254 * 0.0254; return true; }
            if (u == "lb*ft^2" || u == "lb*ft2" || u == "lbft2")
            { outDim = Dimension::RotationalInertia; outFactorToSI = 0.45359237 * 0.3048 * 0.3048; return true; }

            // Rotational Damping (SI: N*m*s/rad)
            if (u == "n*m*s/rad" || u == "n*m/(rad/s)" || u == "nms/rad" || u == "nm*s/rad")
            { outDim = Dimension::RotationalDamping; outFactorToSI = 1.0; return true; }
            if (u == "n*m*s/deg" || u == "n*m/(deg/s)")
            { outDim = Dimension::RotationalDamping; outFactorToSI = 180.0 / pi; return true; }

            // Linear Damping (SI: N*s/m)
            if (u == "n*s/m" || u == "n/(m/s)" || u == "ns/m")
            { outDim = Dimension::LinearDamping; outFactorToSI = 1.0; return true; }

            // Rotational Stiffness (SI: N*m/rad)
            if (u == "n*m/rad" || u == "nm/rad")
            { outDim = Dimension::RotationalStiffness; outFactorToSI = 1.0; return true; }
            if (u == "n*m/deg" || u == "nm/deg")
            { outDim = Dimension::RotationalStiffness; outFactorToSI = 180.0 / pi; return true; }

            // Linear Stiffness (SI: N/m)
            if (u == "n/m")
            { outDim = Dimension::LinearStiffness; outFactorToSI = 1.0; return true; }
            if (u == "kn/m")
            { outDim = Dimension::LinearStiffness; outFactorToSI = 1000.0; return true; }
            if (u == "lbf/in")
            { outDim = Dimension::LinearStiffness; outFactorToSI = 4.4482216152605 / 0.0254; return true; }

            // Acceleration (SI: m/s^2, rad/s^2)
            if (u == "m/s^2" || u == "m/s2" || u == "mps2")
            { outDim = Dimension::LinearAcceleration; outFactorToSI = 1.0; return true; }
            if (u == "ft/s^2" || u == "ft/s2" || u == "fps2")
            { outDim = Dimension::LinearAcceleration; outFactorToSI = 0.3048; return true; }
            if (u == "rad/s^2" || u == "rad/s2" || u == "radps2")
            { outDim = Dimension::AngularAcceleration; outFactorToSI = 1.0; return true; }
            if (u == "deg/s^2" || u == "deg/s2" || u == "degps2")
            { outDim = Dimension::AngularAcceleration; outFactorToSI = pi / 180.0; return true; }

            // Density (SI: kg/m^3)
            if (u == "kg/m^3" || u == "kg/m3")
            { outDim = Dimension::Density; outFactorToSI = 1.0; return true; }
            if (u == "g/cm^3" || u == "g/cm3")
            { outDim = Dimension::Density; outFactorToSI = 1000.0; return true; }
            if (u == "lb/in^3" || u == "lb/in3")
            { outDim = Dimension::Density; outFactorToSI = 27679.90471; return true; }
            if (u == "lb/ft^3" || u == "lb/ft3")
            { outDim = Dimension::Density; outFactorToSI = 16.01846337; return true; }

            return false;
        }

        struct Quantity
        {
            double value = 0.0;
            Dimension dim = Dimension::Dimensionless;
        };

        enum class TokenType
        {
            Number,
            Identifier,
            Plus,
            Minus,
            Star,
            Slash,
            Caret,
            LParen,
            RParen,
            EndOfInput
        };

        struct Token
        {
            TokenType type = TokenType::EndOfInput;
            double numberValue = 0.0;
            std::string stringValue;
        };

        static const char* kCompoundUnits[] = {
            "n*m/(rad/s)", "n*m/(deg/s)",
            "n*m*s/rad", "n*m*s/deg", "nms/rad", "nm*s/rad",
            "n*m/rad", "n*m/deg", "nm/rad", "nm/deg",
            "n/(m/s)", "n*s/m", "ns/m", "lbf/in", "kn/m", "n/m",
            "kg*m^2", "kg-m^2", "kg*m2", "kgm2", "kg_m2",
            "g*cm^2", "g*cm2", "gcm2",
            "lb*in^2", "lb*in2", "lbin2",
            "lb*ft^2", "lb*ft2", "lbft2",
            "rad/s^2", "rad/s2", "radps2",
            "deg/s^2", "deg/s2", "degps2",
            "m/s^2", "m/s2", "mps2",
            "ft/s^2", "ft/s2", "fps2",
            "s/60deg", "s/60", "sec/60",
            "rad/s", "deg/s", "m/s", "ft/s", "in/s",
            "radps", "degps", "mps", "fps", "ips",
            "n*m", "n-m",
            "ft*lb", "ft*lbs", "ft-lb", "ft-lbs", "ft_lb",
            "in*lb", "in*lbs", "in-lb", "in-lbs", "in_lb",
            "kg*cm", "kg-cm", "kgcm", "kg_cm"
        };

        bool Tokenize(const std::string& input, std::vector<Token>& outTokens, std::string& outError)
        {
            outTokens.clear();
            size_t pos = 0;
            size_t len = input.size();

            while (pos < len)
            {
                char c = input[pos];

                // Skip whitespace
                if (std::isspace(static_cast<unsigned char>(c)))
                {
                    pos++;
                    continue;
                }

                // Parentheses and single-char operators
                if (c == '(')
                {
                    outTokens.push_back({ TokenType::LParen, 0.0, "(" });
                    pos++;
                    continue;
                }
                if (c == ')')
                {
                    outTokens.push_back({ TokenType::RParen, 0.0, ")" });
                    pos++;
                    continue;
                }
                if (c == '+')
                {
                    outTokens.push_back({ TokenType::Plus, 0.0, "+" });
                    pos++;
                    continue;
                }
                if (c == '*')
                {
                    outTokens.push_back({ TokenType::Star, 0.0, "*" });
                    pos++;
                    continue;
                }
                if (c == '^')
                {
                    outTokens.push_back({ TokenType::Caret, 0.0, "^" });
                    pos++;
                    continue;
                }

                // Check for quotes / symbols mapped to units
                if (c == '"')
                {
                    outTokens.push_back({ TokenType::Identifier, 0.0, "in" });
                    pos++;
                    continue;
                }
                if (c == '\'')
                {
                    outTokens.push_back({ TokenType::Identifier, 0.0, "ft" });
                    pos++;
                    continue;
                }
                if (c == '#')
                {
                    outTokens.push_back({ TokenType::Identifier, 0.0, "lb" });
                    pos++;
                    continue;
                }

                // Degree symbol (UTF-8 0xC2 0xB0 or extended ASCII 0xB0)
                if (static_cast<unsigned char>(c) == 0xC2 && pos + 1 < len && static_cast<unsigned char>(input[pos + 1]) == 0xB0)
                {
                    outTokens.push_back({ TokenType::Identifier, 0.0, "deg" });
                    pos += 2;
                    continue;
                }
                if (static_cast<unsigned char>(c) == 0xB0)
                {
                    outTokens.push_back({ TokenType::Identifier, 0.0, "deg" });
                    pos++;
                    continue;
                }

                // Check compound units before general slash, minus, or letters
                bool matchedCompound = false;
                for (const char* compound : kCompoundUnits)
                {
                    size_t cLen = std::strlen(compound);
                    if (pos + cLen <= len)
                    {
                        std::string sub = input.substr(pos, cLen);
                        std::transform(sub.begin(), sub.end(), sub.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                        if (sub == compound)
                        {
                            // Ensure word boundary: next char cannot be alphanumeric
                            if (pos + cLen == len || (!std::isalnum(static_cast<unsigned char>(input[pos + cLen])) && input[pos + cLen] != '_'))
                            {
                                outTokens.push_back({ TokenType::Identifier, 0.0, sub });
                                pos += cLen;
                                matchedCompound = true;
                                break;
                            }
                        }
                    }
                }
                if (matchedCompound)
                {
                    continue;
                }

                // Minus operator
                if (c == '-')
                {
                    outTokens.push_back({ TokenType::Minus, 0.0, "-" });
                    pos++;
                    continue;
                }

                // Slash operator
                if (c == '/')
                {
                    outTokens.push_back({ TokenType::Slash, 0.0, "/" });
                    pos++;
                    continue;
                }

                // Numbers: digits or leading decimal dot followed by digits
                bool isDigit = std::isdigit(static_cast<unsigned char>(c)) != 0;
                bool isDot = (c == '.');
                if (isDigit || (isDot && pos + 1 < len && std::isdigit(static_cast<unsigned char>(input[pos + 1]))))
                {
                    size_t start = pos;
                    bool hasDot = false;
                    while (pos < len)
                    {
                        char ch = input[pos];
                        if (std::isdigit(static_cast<unsigned char>(ch)))
                        {
                            pos++;
                        }
                        else if (ch == '.' && !hasDot)
                        {
                            hasDot = true;
                            pos++;
                        }
                        else
                        {
                            break;
                        }
                    }
                    // Scientific notation: e.g. 1e-3, 2.5E+4
                    if (pos < len && (input[pos] == 'e' || input[pos] == 'E'))
                    {
                        size_t next = pos + 1;
                        if (next < len && (input[next] == '+' || input[next] == '-'))
                        {
                            next++;
                        }
                        if (next < len && std::isdigit(static_cast<unsigned char>(input[next])))
                        {
                            pos = next + 1;
                            while (pos < len && std::isdigit(static_cast<unsigned char>(input[pos])))
                            {
                                pos++;
                            }
                        }
                    }
                    std::string numStr = input.substr(start, pos - start);
                    double val = 0.0;
                    try
                    {
                        val = std::stod(numStr);
                    }
                    catch (...)
                    {
                        outError = "Invalid number format: " + numStr;
                        return false;
                    }
                    outTokens.push_back({ TokenType::Number, val, numStr });
                    continue;
                }

                // Word / Identifier / Unit Name
                if (std::isalpha(static_cast<unsigned char>(c)) || c == '\\')
                {
                    size_t start = pos;
                    if (c == '\\') pos++; // e.g. \pi
                    while (pos < len && (std::isalnum(static_cast<unsigned char>(input[pos])) || input[pos] == '_'))
                    {
                        pos++;
                    }
                    std::string word = input.substr(start, pos - start);
                    if (!word.empty() && word[0] == '\\')
                    {
                        word = word.substr(1);
                    }
                    std::transform(word.begin(), word.end(), word.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                    outTokens.push_back({ TokenType::Identifier, 0.0, word });
                    continue;
                }

                outError = std::string("Unexpected character: '") + c + "'";
                return false;
            }

            outTokens.push_back({ TokenType::EndOfInput, 0.0, "" });
            return true;
        }

        class RecursiveDescentParser
        {
        public:
            RecursiveDescentParser(const std::vector<Token>& tokens, Dimension targetDim, double targetFactorToSI)
                : m_tokens(tokens), m_targetDim(targetDim), m_targetFactorToSI(targetFactorToSI)
            {
            }

            Quantity Parse(std::string& outErrorMessage)
            {
                Quantity result = ParseAdditive();
                if (HasError())
                {
                    outErrorMessage = m_errorMessage;
                    return {};
                }

                if (Peek().type != TokenType::EndOfInput)
                {
                    m_errorMessage = "Syntax error: unexpected extra token '" + Peek().stringValue + "' after expression";
                    outErrorMessage = m_errorMessage;
                    return {};
                }

                return result;
            }

        private:
            const std::vector<Token>& m_tokens;
            Dimension m_targetDim;
            double m_targetFactorToSI;
            size_t m_pos = 0;
            std::string m_errorMessage;

            bool HasError() const { return !m_errorMessage.empty(); }

            void SetError(const std::string& err)
            {
                if (m_errorMessage.empty())
                {
                    m_errorMessage = err;
                }
            }

            const Token& Peek() const
            {
                if (m_pos < m_tokens.size())
                {
                    return m_tokens[m_pos];
                }
                return m_tokens.back();
            }

            const Token& PeekNext() const
            {
                if (m_pos + 1 < m_tokens.size())
                {
                    return m_tokens[m_pos + 1];
                }
                return m_tokens.back();
            }

            Token Consume()
            {
                Token t = Peek();
                if (m_pos < m_tokens.size())
                {
                    m_pos++;
                }
                return t;
            }

            bool Match(TokenType type)
            {
                if (Peek().type == type)
                {
                    Consume();
                    return true;
                }
                return false;
            }

            Quantity ParseAdditive()
            {
                Quantity left = ParseMultiplicative();
                if (HasError()) return {};

                while (Peek().type == TokenType::Plus || Peek().type == TokenType::Minus)
                {
                    TokenType op = Consume().type;
                    Quantity right = ParseMultiplicative();
                    if (HasError()) return {};

                    // Coerce bare dimensionless numbers to target unit if one side has dimension
                    if (left.dim == Dimension::Dimensionless && right.dim != Dimension::Dimensionless)
                    {
                        if (m_targetDim != Dimension::Dimensionless && m_targetDim == right.dim)
                        {
                            left.value = left.value * m_targetFactorToSI;
                            left.dim = right.dim;
                        }
                        else
                        {
                            SetError("Cannot " + std::string(op == TokenType::Plus ? "add" : "subtract") +
                                " Dimensionless and " + DimensionToString(right.dim) +
                                ": dimension does not match target unit (" + DimensionToString(m_targetDim) + ")");
                            return {};
                        }
                    }
                    else if (left.dim != Dimension::Dimensionless && right.dim == Dimension::Dimensionless)
                    {
                        if (m_targetDim != Dimension::Dimensionless && m_targetDim == left.dim)
                        {
                            right.value = right.value * m_targetFactorToSI;
                            right.dim = left.dim;
                        }
                        else
                        {
                            SetError("Cannot " + std::string(op == TokenType::Plus ? "add" : "subtract") +
                                " " + DimensionToString(left.dim) + " and Dimensionless" +
                                ": dimension does not match target unit (" + DimensionToString(m_targetDim) + ")");
                            return {};
                        }
                    }
                    else if (left.dim != right.dim)
                    {
                        SetError("Cannot " + std::string(op == TokenType::Plus ? "add" : "subtract") +
                            " " + DimensionToString(left.dim) + " and " + DimensionToString(right.dim) +
                            ": incompatible physical dimensions");
                        return {};
                    }

                    if (op == TokenType::Plus)
                    {
                        left.value += right.value;
                    }
                    else
                    {
                        left.value -= right.value;
                    }
                }

                return left;
            }

            Quantity ParseMultiplicative()
            {
                Quantity left = ParseUnary();
                if (HasError()) return {};

                while (Peek().type == TokenType::Star || Peek().type == TokenType::Slash)
                {
                    TokenType op = Consume().type;
                    Quantity right = ParseUnary();
                    if (HasError()) return {};

                    if (op == TokenType::Star)
                    {
                        if (left.dim == Dimension::Dimensionless)
                        {
                            left.value = left.value * right.value;
                            left.dim = right.dim;
                        }
                        else if (right.dim == Dimension::Dimensionless)
                        {
                            left.value = left.value * right.value;
                        }
                        else
                        {
                            SetError("Multiplication of two dimensional quantities (" +
                                std::string(DimensionToString(left.dim)) + " * " +
                                std::string(DimensionToString(right.dim)) +
                                ") is not supported; use a scalar multiplier (e.g. 2 * 3in)");
                            return {};
                        }
                    }
                    else // Slash
                    {
                        if (std::abs(right.value) < 1e-15)
                        {
                            SetError("Division by zero");
                            return {};
                        }
                        if (right.dim == Dimension::Dimensionless)
                        {
                            left.value = left.value / right.value;
                        }
                        else if (left.dim == right.dim)
                        {
                            // Dimensions cancel: ratio e.g. 10in / 2in = 5.0
                            left.value = left.value / right.value;
                            left.dim = Dimension::Dimensionless;
                        }
                        else
                        {
                            SetError("Cannot divide " + std::string(DimensionToString(left.dim)) +
                                " by " + std::string(DimensionToString(right.dim)));
                            return {};
                        }
                    }
                }

                return left;
            }

            Quantity ParseUnary()
            {
                if (Match(TokenType::Plus))
                {
                    return ParseUnary();
                }
                if (Match(TokenType::Minus))
                {
                    Quantity q = ParseUnary();
                    q.value = -q.value;
                    return q;
                }
                return ParsePrimary();
            }

            Quantity ParsePrimary()
            {
                if (Match(TokenType::LParen))
                {
                    Quantity q = ParseAdditive();
                    if (HasError()) return {};

                    if (!Match(TokenType::RParen))
                    {
                        SetError("Syntax error: missing closing ')'");
                        return {};
                    }

                    // Check for optional unit identifier following parenthesized group: e.g. "(12 + 4) in"
                    if (Peek().type == TokenType::Identifier)
                    {
                        std::string id = Peek().stringValue;
                        Dimension uDim;
                        double uFactor = 1.0;
                        if (id != "pi" && ResolveUnitName(id, uDim, uFactor))
                        {
                            Consume();
                            if (q.dim != Dimension::Dimensionless && q.dim != uDim)
                            {
                                SetError("Cannot apply unit '" + id + "' to quantity with dimension " + DimensionToString(q.dim));
                                return {};
                            }
                            q.value = q.value * uFactor;
                            q.dim = uDim;
                        }
                    }
                    return q;
                }

                if (Peek().type == TokenType::Identifier && Peek().stringValue == "pi")
                {
                    Consume();
                    double val = pi;
                    Dimension dim = Dimension::Dimensionless;

                    // Check for fraction like pi / 2
                    if (Peek().type == TokenType::Slash && PeekNext().type == TokenType::Number)
                    {
                        Consume(); // Slash
                        double denom = Consume().numberValue;
                        if (std::abs(denom) < 1e-15)
                        {
                            SetError("Division by zero");
                            return {};
                        }
                        val = val / denom;
                    }

                    // Check for attached or following unit: e.g. "pi rad", "pi/2 rad", "pi/4 deg"
                    if (Peek().type == TokenType::Identifier)
                    {
                        std::string id = Peek().stringValue;
                        Dimension uDim;
                        double uFactor = 1.0;
                        if (id != "pi" && ResolveUnitName(id, uDim, uFactor))
                        {
                            Consume();
                            val = val * uFactor;
                            dim = uDim;
                        }
                    }

                    return Quantity{ val, dim };
                }

                if (Peek().type == TokenType::Number)
                {
                    double val = Consume().numberValue;
                    Dimension dim = Dimension::Dimensionless;

                    // Check if next token is a unit directly attached/following, e.g. "24in", "600 mm", "2\""
                    if (Peek().type == TokenType::Identifier)
                    {
                        std::string id = Peek().stringValue;
                        Dimension uDim;
                        double uFactor = 1.0;
                        if (id != "pi" && ResolveUnitName(id, uDim, uFactor))
                        {
                            Consume();
                            val = val * uFactor;
                            dim = uDim;
                            return Quantity{ val, dim };
                        }
                    }

                    // Check for fraction: e.g. 1/4rad, 3/8", 1/9
                    if (Peek().type == TokenType::Slash && PeekNext().type == TokenType::Number)
                    {
                        Consume(); // Slash
                        double denom = Consume().numberValue;
                        if (std::abs(denom) < 1e-15)
                        {
                            SetError("Division by zero");
                            return {};
                        }
                        val = val / denom;

                        // Check if fraction has an attached or following unit, e.g. "1/4rad", "3/8\"", "1/4 rad"
                        if (Peek().type == TokenType::Identifier)
                        {
                            std::string id = Peek().stringValue;
                            Dimension uDim;
                            double uFactor = 1.0;
                            if (id != "pi" && ResolveUnitName(id, uDim, uFactor))
                            {
                                Consume();
                                val = val * uFactor;
                                dim = uDim;
                            }
                        }
                        return Quantity{ val, dim };
                    }

                    return Quantity{ val, dim };
                }

                if (Peek().type == TokenType::Identifier)
                {
                    SetError("Unexpected identifier or unit without preceding number: '" + Peek().stringValue + "'");
                    return {};
                }

                if (Peek().type == TokenType::EndOfInput)
                {
                    SetError("Unexpected end of expression");
                    return {};
                }

                SetError("Syntax error: unexpected token '" + Peek().stringValue + "'");
                return {};
            }
        };
    }

    // Length
    double Units::Meters(double value) { return value; }
    double Units::Centimeters(double value) { return value * 0.01; }
    double Units::Millimeters(double value) { return value * 0.001; }
    double Units::Inches(double value) { return value * 0.0254; }
    double Units::Feet(double value) { return value * 0.3048; }

    // Mass
    double Units::Kilograms(double value) { return value; }
    double Units::Grams(double value) { return value * 0.001; }
    double Units::Pounds(double value) { return value * 0.45359237; }
    double Units::Ounces(double value) { return value * 0.028349523125; }

    // Angle
    double Units::Radians(double value) { return value; }
    double Units::Degrees(double value) { return value * (pi / 180.0); }
    double Units::Rotations(double value) { return value * (2.0 * pi); }

    // Time
    double Units::Seconds(double value) { return value; }
    double Units::Milliseconds(double value) { return value * 0.001; }
    double Units::Minutes(double value) { return value * 60.0; }

    // Linear Velocity
    double Units::MetersPerSecond(double value) { return value; }
    double Units::FeetPerSecond(double value) { return value * 0.3048; }
    double Units::InchesPerSecond(double value) { return value * 0.0254; }
    double Units::MilesPerHour(double value) { return value * 0.44704; }

    // Angular Velocity
    double Units::RadiansPerSecond(double value) { return value; }
    double Units::DegreesPerSecond(double value) { return value * (pi / 180.0); }
    double Units::RPM(double value) { return value * (2.0 * pi / 60.0); }

    // Force & Torque
    double Units::Newtons(double value) { return value; }
    double Units::PoundForce(double value) { return value * 4.4482216152605; }
    double Units::NewtonMeters(double value) { return value; }
    double Units::FootPounds(double value) { return value * 1.3558179483314; }

    // Electrical
    double Units::Volts(double value) { return value; }
    double Units::Amperes(double value) { return value; }
    double Units::Ohms(double value) { return value; }
    double Units::Watts(double value) { return value; }

    double Units::ToSI(double value, const std::string& unitString)
    {
        Dimension dim = Dimension::Dimensionless;
        double factor = 1.0;
        if (ResolveUnitName(unitString, dim, factor))
        {
            return value * factor;
        }

        SIM_LOG_WARN("Unrecognized unit string '" << unitString.c_str() << "'. Returning raw value.");
        return value;
    }

    double Units::FromSI(double siValue, const std::string& unitString)
    {
        Dimension dim = Dimension::Dimensionless;
        double factor = 1.0;
        if (ResolveUnitName(unitString, dim, factor))
        {
            if (std::abs(factor) > 1e-15)
            {
                return siValue / factor;
            }
        }

        SIM_LOG_WARN("Unrecognized unit string '" << unitString.c_str() << "' in FromSI. Returning SI value.");
        return siValue;
    }

    double Units::Convert(double value, const std::string& fromUnit, const std::string& toUnit)
    {
        double siValue = ToSI(value, fromUnit);
        return FromSI(siValue, toUnit);
    }

    bool Units::IsValidUnit(const std::string& unitString)
    {
        Dimension d = Dimension::Dimensionless;
        double f = 1.0;
        return ResolveUnitName(unitString, d, f);
    }

    bool Units::EvaluateExpression(
        const std::string& expression,
        const std::string& targetUnit,
        double& outResult,
        std::string& outErrorMessage)
    {
        outResult = 0.0;
        outErrorMessage.clear();

        // 1. Trim input
        size_t first = expression.find_first_not_of(" \t\r\n");
        if (first == std::string::npos)
        {
            outErrorMessage = "Empty expression";
            return false;
        }
        size_t last = expression.find_last_not_of(" \t\r\n");
        std::string trimmed = expression.substr(first, last - first + 1);

        // 2. Resolve target unit and dimension
        Dimension targetDim = Dimension::Dimensionless;
        double targetFactorToSI = 1.0;
        if (!targetUnit.empty())
        {
            if (!ResolveUnitName(targetUnit, targetDim, targetFactorToSI))
            {
                targetDim = Dimension::Dimensionless;
                targetFactorToSI = 1.0;
            }
        }

        // 3. Tokenize
        std::vector<Token> tokens;
        if (!Tokenize(trimmed, tokens, outErrorMessage))
        {
            return false;
        }

        // 4. Parse & Evaluate Expression
        RecursiveDescentParser parser(tokens, targetDim, targetFactorToSI);
        Quantity result = parser.Parse(outErrorMessage);
        if (!outErrorMessage.empty())
        {
            return false;
        }

        // 5. Result conversion into target unit
        if (result.dim == Dimension::Dimensionless)
        {
            // Bare number expression inherits target unit directly
            outResult = result.value;
            return true;
        }

        // Result has a physical dimension
        if (targetDim == Dimension::Dimensionless)
        {
            // Generic field with no target unit: return SI base value
            outResult = result.value;
            return true;
        }

        if (result.dim != targetDim)
        {
            outErrorMessage = "Dimension mismatch: result is " +
                std::string(DimensionToString(result.dim)) +
                ", but target field is " + std::string(DimensionToString(targetDim)) +
                " (" + targetUnit + ")";
            return false;
        }

        if (std::abs(targetFactorToSI) < 1e-15)
        {
            outErrorMessage = "Internal error: invalid target unit conversion factor";
            return false;
        }

        outResult = result.value / targetFactorToSI;
        return true;
    }
}
