#pragma once

#include <cstddef>

// Jeden obiekt przechowuje jedną krzywą. Po udanym compile() można
// wielokrotnie wywoływać point() bez parsowania tekstu i alokacji pamięci.
class ParametricCurve
{
public:
    // Wzory mogą być zapisane jako "x=..." i "y=..." lub bez prefiksów.
    // Błąd kompilacji zachowuje ostatnią poprawną krzywą.
    bool compile(const char* xFormula, const char* yFormula, double seconds);

    // Format wejściowy z USB/TCP: CURVE 12;80*sin(2*pi*t/T);40*sin(4*pi*t/T)
    // Przekaż oryginalną linię, bez zamiany liter na duże lub małe.
    bool compileCommand(const char* line);

    double duration() const { return seconds_; }
    const char* error() const { return error_; }

    // Wynik w mm. Przy błędzie matematycznym lub t poza [0,T] zwracają NaN.
    double x(double t) const;
    double y(double t) const;

    // Wersja dla planera: w razie błędu nie zmienia żadnej współrzędnej.
    bool point(double t, double& outX, double& outY) const;

private:
    static constexpr std::size_t MaxLength = 111;
    static constexpr int MaxDepth = 16;

    enum class Op : unsigned char {
        Number, Time, Duration, Pi, Negate, Add, Subtract, Multiply,
        Divide, Power, Sin, Cos, Tan, Sqrt, Abs, Exp
    };

    // Zapis w odwrotnej notacji polskiej. Liczby są czytane po kolei.
    struct Formula {
        Op code[MaxLength];
        double numbers[(MaxLength + 1) / 2];
        std::size_t count;
        double run(double t, double duration) const;
    };

    class Parser;
    Formula xFormula_ = {};
    Formula yFormula_ = {};
    double seconds_ = 0;
    const char* error_ = "No curve";
};
