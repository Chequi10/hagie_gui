#pragma once

namespace height_reference
{

enum class Mode : int
{
    Foliage = 0,
    Tassels = 1,
    Mixed = 2
};

constexpr int toConfigValue(Mode mode) noexcept
{
    return static_cast<int>(mode);
}

constexpr Mode fromConfigValue(int value) noexcept
{
    switch (value)
    {
        case 1: return Mode::Tassels;
        case 2: return Mode::Mixed;
        default: return Mode::Foliage;
    }
}

// Habilitar nuevos modos solamente cuando
// sus algoritmos esten implementados y probados.
constexpr bool isImplemented(Mode mode) noexcept
{
    return mode == Mode::Foliage ||
           mode == Mode::Tassels;
}

// Permiso de salida automatica real.
// Panojas se mantiene en prueba de diagnostico.
constexpr bool allowsAutomaticOutput(Mode mode) noexcept
{
    return mode == Mode::Foliage;
}

// Compatibilidad con la version actual.
constexpr Mode modeForCurrentBuild(Mode mode) noexcept
{
    return isImplemented(mode)
        ? mode
        : Mode::Foliage;
}

}
