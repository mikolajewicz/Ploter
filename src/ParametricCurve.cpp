#include "ParametricCurve.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace {
constexpr double Pi = 3.14159265358979323846;

const char* skipSpace(const char* p)
{
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
        ++p;
    return p;
}

bool digit(char c)
{
    return c >= '0' && c <= '9';
}

// Liczby dziesiętne, w tym 0.5, .5 i 1e-3. Bez NaN, inf i zapisu hex.
bool readNumber(const char*& p, double& value)
{
    if (!digit(*p) && !(*p == '.' && digit(p[1])))
        return false;
    if (*p == '0' && (p[1] == 'x' || p[1] == 'X'))
        return false;

    char* end = nullptr;
    value = std::strtod(p, &end);
    if (end == p || !std::isfinite(value))
        return false;
    p = end;
    return true;
}
}

class ParametricCurve::Parser
{
public:
    Parser(const char* text, Formula& result) : p(text), output(result) {}

    bool parse(char axis)
    {
        if (!p || std::strlen(p) > MaxLength)
            return false;
        p = skipSpace(p);
        if (*p == axis) {
            ++p;
            if (!take('='))
                return false;
        }
        return expression(1, 0) && *skipSpace(p) == '\0';
    }

private:
    const char* p;
    Formula& output;
    std::size_t numberCount = 0;

    bool take(char c)
    {
        p = skipSpace(p);
        if (*p != c)
            return false;
        ++p;
        return true;
    }

    bool emitOp(Op op)
    {
        if (output.count >= MaxLength)
            return false;
        output.code[output.count++] = op;
        return true;
    }

    bool operand(int depth)
    {
        p = skipSpace(p);
        if (take('('))
            return expression(1, depth + 1) && take(')');

        if (*p == '+' || *p == '-') {
            bool negative = *p++ == '-';
            // Potęgowanie ma pierwszeństwo przed minusem: -t^2 = -(t^2).
            return expression(3, depth + 1) && (!negative || emitOp(Op::Negate));
        }

        double value;
        if (readNumber(p, value)) {
            if (numberCount >= (MaxLength + 1) / 2)
                return false;
            output.numbers[numberCount++] = value;
            return emitOp(Op::Number);
        }

        const char* start = p;
        while ((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z'))
            ++p;
        const std::size_t length = p - start;
        struct Symbol { const char* name; Op op; };
        static const Symbol symbols[] = {
            {"t", Op::Time}, {"T", Op::Duration}, {"pi", Op::Pi},
            {"sin", Op::Sin}, {"cos", Op::Cos}, {"tan", Op::Tan},
            {"sqrt", Op::Sqrt}, {"abs", Op::Abs}, {"exp", Op::Exp}
        };
        for (const Symbol& symbol : symbols) {
            if (length != std::strlen(symbol.name) ||
                std::strncmp(start, symbol.name, length) != 0)
                continue;
            if (symbol.op == Op::Time || symbol.op == Op::Duration || symbol.op == Op::Pi)
                return emitOp(symbol.op);
            return take('(') && expression(1, depth + 1) && take(')') && emitOp(symbol.op);
        }
        return false;
    }

    bool expression(int minimum, int depth)
    {
        if (depth >= MaxDepth || !operand(depth))
            return false;

        while (true) {
            p = skipSpace(p);
            int priority;
            Op op;
            switch (*p) {
                case '+': priority = 1; op = Op::Add; break;
                case '-': priority = 1; op = Op::Subtract; break;
                case '*': priority = 2; op = Op::Multiply; break;
                case '/': priority = 2; op = Op::Divide; break;
                case '^': priority = 4; op = Op::Power; break;
                default: return true;
            }
            if (priority < minimum)
                return true;
            ++p;
            // Potęgi łączymy od prawej, pozostałe działania od lewej.
            int next = op == Op::Power ? priority : priority + 1;
            if (!expression(next, depth + 1) || !emitOp(op))
                return false;
        }
    }
};

bool ParametricCurve::compile(const char* xText, const char* yText, double seconds)
{
    if (!std::isfinite(seconds) || seconds <= 0) {
        error_ = "Invalid duration";
        return false;
    }

    Formula newX = {};
    Formula newY = {};
    if (!Parser(xText, newX).parse('x')) {
        error_ = "Invalid X expression";
        return false;
    }
    if (!Parser(yText, newY).parse('y')) {
        error_ = "Invalid Y expression";
        return false;
    }
    xFormula_ = newX;
    yFormula_ = newY;
    seconds_ = seconds;
    error_ = "";
    return true;
}

bool ParametricCurve::compileCommand(const char* line)
{
    error_ = "Expected CURVE seconds;x;y";
    if (!line || std::strlen(line) > MaxLength)
        return false;
    const char* p = skipSpace(line);
    if (std::strncmp(p, "CURVE", 5) != 0 || (p[5] != ' ' && p[5] != '\t'))
        return false;
    p = skipSpace(p + 5);
    double seconds;
    if (!readNumber(p, seconds))
        return false;
    p = skipSpace(p);
    if (*p != ';')
        return false;

    char formulas[MaxLength + 1];
    std::strcpy(formulas, p + 1);
    char* separator = std::strchr(formulas, ';');
    if (!separator)
        return false;
    *separator = '\0';
    return compile(formulas, separator + 1, seconds);
}

double ParametricCurve::Formula::run(double t, double duration) const
{
    if (!count || !std::isfinite(t) || t < 0 || t > duration)
        return NAN;

    double stack[MaxDepth];
    int size = 0;
    std::size_t number = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const Op op = code[i];
        if (op == Op::Number || op == Op::Time || op == Op::Duration || op == Op::Pi) {
            if (size >= MaxDepth)
                return NAN;
            switch (op) {
                case Op::Number: stack[size++] = numbers[number++]; break;
                case Op::Time: stack[size++] = t; break;
                case Op::Duration: stack[size++] = duration; break;
                default: stack[size++] = Pi; break;
            }
            continue;
        }

        if (size == 0)
            return NAN;
        double b = stack[--size];
        double value;
        switch (op) {
            case Op::Negate: value = -b; break;
            case Op::Sin: value = std::sin(b); break;
            case Op::Cos: value = std::cos(b); break;
            case Op::Tan:
                if (std::abs(std::cos(b)) < 1e-12)
                    return NAN;
                value = std::tan(b);
                break;
            case Op::Sqrt:
                if (b < 0)
                    return NAN;
                value = std::sqrt(b);
                break;
            case Op::Abs: value = std::abs(b); break;
            case Op::Exp: value = std::exp(b); break;
            default: {
                if (size == 0)
                    return NAN;
                double a = stack[--size];
                switch (op) {
                    case Op::Add: value = a + b; break;
                    case Op::Subtract: value = a - b; break;
                    case Op::Multiply: value = a * b; break;
                    case Op::Divide:
                        if (b == 0)
                            return NAN;
                        value = a / b;
                        break;
                    case Op::Power: value = std::pow(a, b); break;
                    default: return NAN;
                }
            }
        }
        if (!std::isfinite(value))
            return NAN;
        stack[size++] = value;
    }
    return size == 1 ? stack[0] : NAN;
}

double ParametricCurve::x(double t) const { return xFormula_.run(t, seconds_); }
double ParametricCurve::y(double t) const { return yFormula_.run(t, seconds_); }

bool ParametricCurve::point(double t, double& outX, double& outY) const
{
    double px = x(t);
    double py = y(t);
    if (!std::isfinite(px) || !std::isfinite(py))
        return false;
    outX = px;
    outY = py;
    return true;
}
